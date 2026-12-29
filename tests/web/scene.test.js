// The 3D view, drawn with the real three.js and a renderer that draws nothing.
"use strict";
const test = require("node:test");
const assert = require("node:assert/strict");
const { Element, install, load } = require("./dom.js");
const { openPage, ATTACKS } = require("./page.js");

const frames = [];
class Renderer {
  setPixelRatio() {}
  setClearColor() {}
  setSize(width, height) { this.size = [width, height]; }
  render(scene) { frames.push(scene); }
}
const three = () => ({ ...load("vendor/three.min.js"), WebGLRenderer: Renderer });

test("every drive is drawn", async () => {
  const page = await openPage({ three: three() });
  assert.equal(page.$("stageMsg").hidden, true);
  let ts = 0;
  for (const kind of ATTACKS) {
    frames.length = 0;
    await page.attacks[ATTACKS.indexOf(kind)].fire("click");
    for (let i = 0; i < 300; i++) page.frame((ts += 50));
    assert.ok(frames.length > 250, kind);
  }
  page.$("scene").clientWidth = 400;
  await page.$("scene").fire("pointermove", { clientX: 200 });
  await page.$("scene").fire("pointerleave");
  page.frame((ts += 50));
});

test("without three.js or WebGL there is no view", () => {
  install({ window: {} });
  load("scene.js");
  assert.equal(window.GZScene.create(new Element("canvas")), null);
  window.THREE = { ...load("vendor/three.min.js"), WebGLRenderer: class { constructor() { throw new Error("no WebGL"); } } };
  assert.equal(window.GZScene.create(new Element("canvas")), null);
});
