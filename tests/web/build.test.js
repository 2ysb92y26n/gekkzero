"use strict";
const test = require("node:test");
const assert = require("node:assert/strict");
const fs = require("node:fs");
const os = require("node:os");
const path = require("node:path");
const { execFileSync } = require("node:child_process");
const { DEMO } = require("./dom.js");

// Regression: with CARGO_TARGET_DIR set, the script copied a missing or older engine.
test("build.sh copies the engine it has just built", { skip: process.platform === "win32" }, () => {
  const root = fs.mkdtempSync(path.join(os.tmpdir(), "gekkzero-build-"));
  fs.mkdirSync(path.join(root, "demo"));
  fs.mkdirSync(path.join(root, "bin"));
  fs.copyFileSync(path.join(DEMO, "build.sh"), path.join(root, "demo/build.sh"));
  // A stand-in for cargo that writes where --target-dir or CARGO_TARGET_DIR says.
  fs.writeFileSync(path.join(root, "bin/cargo"), `#!/usr/bin/env bash
dir="\${CARGO_TARGET_DIR:-$PWD/target}"
while [ $# -gt 0 ]; do [ "$1" = --target-dir ] && dir="$2"; shift; done
mkdir -p "$dir/wasm32-unknown-unknown/release"
echo new > "$dir/wasm32-unknown-unknown/release/gekkzero_wasm.wasm"
`, { mode: 0o755 });
  execFileSync("bash", [path.join(root, "demo/build.sh")], {
    env: { ...process.env, PATH: `${path.join(root, "bin")}:${process.env.PATH}`, CARGO_TARGET_DIR: path.join(root, "elsewhere") }
  });
  assert.equal(fs.readFileSync(path.join(root, "demo/gekkzero_wasm.wasm"), "utf8"), "new\n");
  fs.rmSync(root, { recursive: true });
});
