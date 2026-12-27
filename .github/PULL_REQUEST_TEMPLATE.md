## Summary

Describe what changed and why.

## Type of Change

- [ ] Bug fix (includes regression test)
- [ ] New feature / binding / adapter
- [ ] Math, physics, or anti-spoofing change (RFC / benchmark updated)
- [ ] Documentation / tooling / CI

## Engineering Checklist

Check only the items you verified. For documentation, preview the changes and check links. Note anything pending or inapplicable below. See [what to check](https://github.com/GekkGo/gekkzero/blob/main/CONTRIBUTING.md#what-to-check).

- [ ] `gekkzero-core`, `gekkzero-graph`, `gekkzero-anti-spoof`, and `gekkzero-fusion` remain `#![no_std]`, zero-alloc, and `#![forbid(unsafe_code)]`.
- [ ] `cargo fmt --all -- --check` passes.
- [ ] `cargo clippy --workspace --exclude gekkzero-wasm --all-targets -- -D warnings` and `wasm32` clippy pass.
- [ ] `cargo test --workspace --exclude gekkzero-wasm` passes (debug + release).
- [ ] `cargo deny check` passes (only if dependencies changed).
- [ ] `cargo run --release -p gekkzero-cli -- bench --verify-determinism` passes (paste scorecard delta below if behavior changed).
- [ ] Licensing hygiene verified: code is `Apache-2.0 OR MIT` only; no ODbL data embedded in code crates.

## Benchmark / Verification Notes

Paste any relevant scorecard output, `gekkzero replay` output, or C11/WASM verification results.
