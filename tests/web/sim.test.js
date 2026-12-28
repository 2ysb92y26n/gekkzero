"use strict";
const test = require("node:test");
const assert = require("node:assert/strict");
const { load, newEngine } = require("./dom.js");

const GZ = load("sim.js");
const CLEAN = { kind: "highway", dur: 30, from: 1e9, to: 1e9 };

async function run(cfg, changes) {
  const drive = new GZ.Drive(await newEngine(), cfg, changes);
  drive.runTo(cfg.dur);
  return drive;
}
const states = (drive) => [...new Set(drive.sols.map((s) => GZ.STATES[s.st]))];

test("a clean drive is trusted, and the same every time", async () => {
  const first = await run(CLEAN);
  const second = await run(CLEAN);
  assert.equal(first.sols.length, CLEAN.dur + 1);
  assert.deepEqual(states(first), ["Nominal"]);
  assert.deepEqual(first.est, second.est);
});

// Regression: the engine learns the mounting while driving, so the car drives before second 0.
test("the car has driven before the timeline starts", async () => {
  const drive = await run(CLEAN);
  assert.ok(GZ.LEAD_IN_S >= 60);
  assert.equal(GZ.STATES[drive.sols[0].st], "Nominal");
  assert.ok(drive.sols[0].err < 20);
});

for (const [kind, from, to, expected] of [
  ["tunnel", 20, 80, "JammedDenied"],
  ["jammer", 20, 50, "JammedDenied"],
  ["marina", 15, 55, "DegradedMultipath"],
  ["teleport", 25, 55, "ConfirmedSpoof"],
  ["frogboil", 20, 55, "ConfirmedSpoof"]
]) {
  test(`the ${kind} drive reaches ${expected} and ends trusted or on probation`, async () => {
    const drive = await run({ kind, dur: to + 30, from, to });
    assert.ok(states(drive).includes(expected), states(drive).join());
    assert.match(drive.stateAt(drive.dur), /Nominal|RecoveryAcquisition/);
  });
}

// Regression: scrubbing or injecting a fault used to replay the whole run with the new inputs.
test("an injected fault leaves the seconds before it unchanged", async () => {
  const clean = await run(CLEAN);
  const changes = [{ t: -GZ.LEAD_IN_S, teleport: false }, { t: 15, teleport: true }];
  const injected = await run(CLEAN, changes);
  assert.deepEqual(injected.est.slice(0, 15), clean.est.slice(0, 15));
  assert.deepEqual(injected.raw.slice(0, 15), clean.raw.slice(0, 15));
  assert.ok(Math.abs(injected.raw[15][0] - clean.raw[15][0]) > 4000);
  assert.equal(clean.stateAt(20), "Nominal");
  assert.notEqual(injected.stateAt(20), "Nominal");
});

test("a slow pull and a cut signal can be injected", async () => {
  const pull = await run(CLEAN, [{ t: -GZ.LEAD_IN_S }, { t: 10, ramp: true }]);
  assert.ok(pull.raw[20][0] - pull.gt[20][0] > 30);
  const cut = await run(CLEAN, [{ t: -GZ.LEAD_IN_S }, { t: 10, drop: true }]);
  assert.equal(cut.raw[10], null);
  assert.equal(cut.stateAt(20), "JammedDenied");
});

test("fault bits are named, also unknown ones", async () => {
  const drive = await run({ kind: "teleport", dur: 40, from: 10, to: 30 });
  assert.ok(drive.faultsAt(12).includes("TELEPORT_VELOCITY"));
  drive.sols[0].fl = 1n << 40n;
  assert.deepEqual(drive.faultsAt(0), ["BIT_40"]);
  drive.sols[0].st = 99;
  assert.equal(drive.stateAt(0), "State 99");
});

test("nothing is added after the last second", async () => {
  const drive = await run(CLEAN);
  drive.stepSecond();
  assert.equal(drive.sols.length, CLEAN.dur + 1);
  assert.ok(Number.isNaN(drive.sols[CLEAN.dur].tickUs));
});

test("the road for the 3D view follows the car", () => {
  const road = GZ.truthPath({ kind: "tunnel", from: 5, to: 20 }, -2, 25);
  assert.equal(road.length, 28);
  assert.ok(road.some((p) => p.z < -5), "the tunnel goes down");
});
