# gekkzero-ffi

Part of [GekkZero](https://github.com/GekkGo/gekkzero), a positioning engine that checks GNSS against motion
sensors. This crate gives the engine a C interface, as a static and a shared library. It is for hosts
written in C, C++, Swift, Kotlin, Python or anything else that can call C.

Rust programs should use the crate `gekkzero`. This crate is not published on crates.io: take the header and the
library from the [GitHub releases](https://github.com/GekkGo/gekkzero/releases), or build them:

```sh
cargo build --locked --release -p gekkzero-ffi
cc -std=c11 -Icrates/gekkzero-ffi/include crates/gekkzero-ffi/examples/basic.c \
   target/release/libgekkzero_ffi.a -lm -lpthread -ldl -o basic && ./basic
```

- [`include/gekkzero.h`](https://github.com/GekkGo/gekkzero/blob/main/crates/gekkzero-ffi/include/gekkzero.h) is the reference: ownership, threads, clocks,
  units and return codes.
- [`examples/basic.c`](https://github.com/GekkGo/gekkzero/blob/main/crates/gekkzero-ffi/examples/basic.c) is a complete program.

## Versions

`gekkzero_abi_version()` returns the version of the C interface, now 2. It changes only when that interface does, and
has nothing to do with the version of the software. Compare it with `GEKKZERO_ABI_VERSION` at start.

## Limits

- A handle has no lock. Use it from one thread at a time.
- A panic never crosses into C. Built in this repository the release profile aborts the process. Built with
  `panic = "unwind"` the call returns `GEKKZERO_ERR_PANIC`.
- Map matching and `EngineConfig::mount` are not in the C interface yet.

## License

[Apache-2.0](https://github.com/GekkGo/gekkzero/blob/main/LICENSE-APACHE) or [MIT](https://github.com/GekkGo/gekkzero/blob/main/LICENSE-MIT), at your option.
