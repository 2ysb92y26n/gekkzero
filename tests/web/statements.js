// Statement coverage of demo/*.js, without any package.
//
//   NODE_V8_COVERAGE=/tmp/v8 node --test tests/web/*.test.js
//   node --expose-internals tests/web/statements.js /tmp/v8 [minimum percentage]
//
// A statement is an ESTree statement or variable declaration, except blocks, empty
// statements and function or class declarations. It is covered when the innermost V8
// block range around its first character ran at least once. The parser is the copy of
// acorn that Node itself ships.
"use strict";
const fs = require("node:fs");
const path = require("node:path");
const { pathToFileURL } = require("node:url");
const { parse } = require("internal/deps/acorn/acorn/dist/acorn");

const DEMO = path.resolve(__dirname, "../../demo");
const SKIP = new Set(["BlockStatement", "EmptyStatement", "FunctionDeclaration", "ClassDeclaration"]);

function statements(source) {
  const starts = [];
  (function walk(node) {
    if (!node || typeof node.type !== "string") return;
    const isStatement = /(Statement|VariableDeclaration)$/.test(node.type) && !SKIP.has(node.type);
    // `for (let i = 0; ...)` declares inside the loop statement, which is already counted.
    if (isStatement && !node.inForHead && !node.directive) starts.push(node.start);
    if (node.type.startsWith("For")) {
      for (const head of [node.init, node.left]) if (head) head.inForHead = true;
    }
    for (const value of Object.values(node)) {
      if (Array.isArray(value)) value.forEach(walk);
      else if (value && typeof value === "object") walk(value);
    }
  })(parse(source, { ecmaVersion: "latest", sourceType: "script" }));
  return starts;
}

function countAt(functions, offset) {
  let best = null;
  for (const fn of functions) {
    for (const range of fn.ranges) {
      if (range.startOffset <= offset && offset < range.endOffset &&
          (!best || range.endOffset - range.startOffset < best.endOffset - best.startOffset)) best = range;
    }
  }
  return best ? best.count : 0;
}

const [directory, minimum = "0"] = process.argv.slice(2);
const runs = new Map();
for (const name of fs.readdirSync(directory)) {
  for (const script of JSON.parse(fs.readFileSync(path.join(directory, name), "utf8")).result) {
    if (!runs.has(script.url)) runs.set(script.url, []);
    runs.get(script.url).push(script.functions);
  }
}

let total = 0, covered = 0;
for (const file of fs.readdirSync(DEMO).filter((f) => f.endsWith(".js")).sort()) {
  const source = fs.readFileSync(path.join(DEMO, file), "utf8");
  const loaded = runs.get(pathToFileURL(path.join(DEMO, file)).href) || [];
  const starts = statements(source);
  const missed = starts.filter((s) => !loaded.some((functions) => countAt(functions, s) > 0));
  const lines = [...new Set(missed.map((s) => source.slice(0, s).split("\n").length))];
  total += starts.length;
  covered += starts.length - missed.length;
  console.log(`demo/${file}: ${starts.length - missed.length}/${starts.length} statements` +
    (missed.length ? `, not run on lines ${lines.join(", ")}` : ""));
}
const percent = (100 * covered) / total;
console.log(`JavaScript statements: ${covered}/${total} (${percent.toFixed(1)}%)`);
if (percent < Number(minimum)) process.exit(1);
