// Just enough of a browser to run the scripts of demo/ in Node, without any package.
"use strict";
const fs = require("node:fs");
const path = require("node:path");

const ROOT = path.resolve(__dirname, "../..");
const DEMO = path.join(ROOT, "demo");

class Element {
  constructor(tag = "div") {
    this.tagName = tag.toUpperCase();
    this.attributes = {};
    this.listeners = {};
    this.style = {};
    this.dataset = {};
    this.children = [];
    this.textContent = "";
    this.hidden = false;
    this.disabled = false;
    this.value = "";
    this.clientWidth = 800;
    this.clientHeight = 500;
    this.offsetTop = 0;
    this.offsetHeight = 30;
    const classes = new Set();
    this.classList = {
      toggle: (name, on) => (on ? classes.add(name) : classes.delete(name)),
      contains: (name) => classes.has(name)
    };
    this.queries = {};
  }
  setAttribute(name, value) { this.attributes[name] = String(value); }
  getAttribute(name) { return this.attributes[name] ?? null; }
  addEventListener(type, run) { (this.listeners[type] ||= []).push(run); }
  async fire(type, event = {}) {
    for (const run of this.listeners[type] || []) await run({ target: this, preventDefault() {}, ...event });
  }
  append(...nodes) { this.children.push(...nodes); }
  contains(node) { return node === this || this.children.some((child) => child.contains(node)); }
  replaceChildren(...nodes) { this.children = nodes; this.textContent = ""; }
  querySelector(selector) { return (this.queries[selector] || [])[0] || null; }
  querySelectorAll(selector) { return this.queries[selector] || []; }
  focus() { this.focused = true; }
  scrollIntoView() {}
  getBoundingClientRect() { return { left: 0, width: this.clientWidth }; }
}

// Records what was drawn, which is all a test can see of a canvas.
function context2d() {
  const calls = [];
  const target = { calls };
  return new Proxy(target, {
    get: (object, name) => (name in object ? object[name] : (...args) => { calls.push([name, ...args]); }),
    set: (object, name, value) => { object[name] = value; return true; }
  });
}

function install(properties) {
  for (const [name, value] of Object.entries(properties)) {
    Object.defineProperty(globalThis, name, { value, configurable: true, writable: true });
  }
}

// Loads a script of demo/ afresh. The same file every time, so coverage adds up.
function load(name) {
  const file = path.join(DEMO, name);
  delete require.cache[file];
  return require(file);
}

function wasmBytes() {
  const file = path.join(DEMO, "gekkzero_wasm.wasm");
  if (!fs.existsSync(file)) throw new Error("Build the engine first: ./demo/build.sh");
  return fs.readFileSync(file);
}

async function newEngine() {
  const { instance } = await WebAssembly.instantiate(wasmBytes(), {});
  return instance.exports;
}

module.exports = { ROOT, DEMO, Element, context2d, install, load, wasmBytes, newEngine };
