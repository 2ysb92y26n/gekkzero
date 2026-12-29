// The elements of demo/index.html that app.js looks for, and the timers it uses.
"use strict";
const { Element, context2d, install, load, wasmBytes } = require("./dom.js");

const WASM = WebAssembly; // openPage replaces the global, so keep the real one
const ATTACKS = ["teleport", "frogboil", "jammer", "tunnel", "marina", "highway"];
const MATRIX = ["teleport", "frogboil", "jammer", "marina", "tunnel"];

async function openPage(options = {}) {
  const { reducedMotion = false, fetch, three } = options;
  const webAssembly = "webAssembly" in options ? options.webAssembly : WASM;
  const elements = {};
  const byId = (id) => (elements[id] ||= new Element());
  const document = new Element("document");
  document.hidden = false;
  document.getElementById = byId;
  document.createElement = (tag) => new Element(tag);
  document.createTextNode = (text) => Object.assign(new Element("text"), { textContent: text });

  const canvas = byId("map");
  const drawn = context2d();
  canvas.getContext = () => drawn;
  canvas.parentElement = new Element();
  canvas.parentElement.queries[".legend"] = [new Element()];
  byId("hud").offsetTop = 470;
  byId("scenario").value = "tunnel";
  byId("speed").value = "4";
  byId("controls").disabled = byId("scrub").disabled = true; // as in the HTML
  byId("benchCmd").textContent = "cargo run";

  const attacks = ATTACKS.map((kind) => Object.assign(new Element("button"), { dataset: { attack: kind } }));
  const copy = Object.assign(new Element("button"), { textContent: "Copy", dataset: { copy: "benchCmd" } });
  const tabs = ["start", "rust", "c"].map((name) => {
    const tab = new Element("button");
    tab.setAttribute("aria-controls", `code-${name}`);
    return tab;
  });
  const sample = Object.assign(new Element("code"), { textContent: "# comment\n#include <stdio.h>\nint x;" });
  const benchRow = Object.assign(new Element("tr"), { dataset: { rms: "1", max: "4" } });
  benchRow.children = [new Element("th"), new Element("td")];

  const matrix = byId("matrix");
  matrix.queries["thead th[data-kind]"] = MATRIX.map((kind) => Object.assign(new Element("th"), { dataset: { kind } }));
  const rows = [0, 1, 2, 3, 4, 5].map((layer) => {
    const row = Object.assign(new Element("tr"), { dataset: { layer: String(layer) } });
    row.children = [new Element("th"), ...MATRIX.map(() => new Element("td"))];
    row.querySelector = () => row.children.some((td) => td.children.some((c) => c.className === "hit")) || null;
    matrix.queries[`tbody tr[data-layer="${layer}"]`] = [row];
    return row;
  });
  const foot = new Element("tr");
  foot.children = [new Element("th"), ...MATRIX.map(() => new Element("td"))];
  matrix.queries["tbody tr"] = rows;
  matrix.queries["tfoot tr"] = [foot];

  Object.assign(document.queries, {
    "[data-attack]": attacks,
    ".attacks button, #fool": [...attacks, byId("fool")],
    "[data-copy]": [copy],
    "[role=tab]": tabs,
    "[role=tabpanel]:not([hidden])": [sample],
    ".code pre code": [sample],
    "#bench tbody tr": [benchRow]
  });
  document.querySelector = (selector) => (document.queries[selector] || [])[0] || null;

  const frames = [];
  const observers = [];
  const clipboard = [];
  const selected = [];
  class IntersectionObserver {
    constructor(run) { this.run = run; }
    observe(element) { observers.push({ element, run: this.run, observer: this }); }
    disconnect() { this.done = true; }
  }
  class ResizeObserver {
    constructor(run) { this.run = run; }
    observe() { this.run(); }
  }
  const window = { devicePixelRatio: 2 };
  install({
    window,
    document,
    matchMedia: () => ({ matches: reducedMotion }),
    requestAnimationFrame: (run) => frames.push(run),
    cancelAnimationFrame: (id) => { frames[id - 1] = null; },
    IntersectionObserver,
    ResizeObserver,
    navigator: { clipboard: { writeText: async (text) => { clipboard.push(text); } } },
    getSelection: () => ({ selectAllChildren: (el) => selected.push(el) }),
    fetch: fetch || (async () => ({ ok: true, arrayBuffer: async () => wasmBytes() })),
    WebAssembly: webAssembly
  });

  window.GZ = load("sim.js");
  if (three) {
    window.THREE = three;
    load("scene.js");
  } else {
    window.GZScene = { create: () => null };
  }
  load("app.js");

  // Wait for boot() to finish or to report why it could not. WebAssembly compiles on another thread, so the limit is a
  // time, not a number of turns: a busy machine needs many more turns.
  const deadline = Date.now() + 10000;
  while (Date.now() < deadline && byId("controls").disabled !== false && byId("rState").textContent !== "Unavailable") {
    await new Promise((resolve) => setImmediate(resolve));
  }

  // Run the animation frames that are waiting, as a browser would at time `ts`.
  const frame = (ts) => {
    const waiting = frames.splice(0).filter(Boolean);
    for (const run of waiting) run(ts);
    return waiting.length;
  };
  const reveal = (element, isIntersecting = true) => {
    for (const o of observers) if (o.element === element && !o.observer.done) o.run([{ isIntersecting }]);
  };
  return { $: byId, document, window, frame, reveal, drawn, attacks, copy, tabs, sample, benchRow, rows, foot, clipboard, selected };
}

module.exports = { openPage, ATTACKS };
