# Security assurance case

This document says what GekkZero is meant to protect, where untrusted data enters, how common weaknesses are countered and what remains open. It is the maintainers' own argument. It is not a certification, a formal verification or an independent audit.

Applies to the `main` branch. Last reviewed: 2026-12-28. Report problems as described in [SECURITY.md](../SECURITY.md).

## Claim

GekkZero can be embedded in a host application to process sensor data, traces and road tiles without memory corruption caused by their contents, and it reports how far it trusts GNSS. It does **not** claim that a position is correct or that spoofing is always detected, and it is not suitable for safety-of-life use.

## Protected assets

| Asset | Wanted property |
| --- | --- |
| The host process | Input contents cannot corrupt its memory or take control of it |
| The position solution and its trust state | A false or implausible signal is refused or flagged where the detectors can tell, and uncertainty is not understated on purpose |
| Road tiles and traces | Damage is detected before the data is used |
| Released files and crates | They come from the reviewed source |
| The website | It runs only its own code and collects nothing |

Traces contain exact positions and times. GekkZero does not send them anywhere. Protecting stored traces is the host's job ([recording advice](../CONTRIBUTING.md#recording-a-trace)).

## Threat model

| Who | Can do | Wants |
| --- | --- | --- |
| A radio attacker | Jam or forge GNSS signals near the receiver | Move or freeze the reported position |
| A faulty or hostile data source | Give the host damaged or crafted traces, sensor logs or tiles | Crash the process, exhaust it, or corrupt memory |
| A faulty host | Pass wrong values or break the C interface contract | (accidental) |
| A supply chain attacker | Change a dependency, a CI action or a release file | Ship their code to users |
| A contributor | Propose a change | Bring in a weakness, on purpose or not |

Out of scope: an attacker who already runs code in the host process or controls the operating system or the sensors' drivers, and physical tampering with the device.

## Trust boundaries

```mermaid
flowchart LR
    radio(["GNSS signals"]) -->|"untrusted"| rx["Receiver and OS"]
    files(["Traces, sensor logs, road tiles"]) -->|"B1: untrusted files"| readers["gekkzero-replay<br>gekkzero-graph"]
    rx -->|"sensor values"| host["Host application"]
    host -->|"B2: Rust, C ABI, WASM"| engine["Engine: fusion, anti-spoof, core"]
    readers --> engine
    repo(["Dependencies, CI actions,<br>contributions"]) -->|"B3: review and CI"| release["Crates, release files, website"]
```

| Boundary | What crosses it | Checks |
| --- | --- | --- |
| B1 files | MCAP and JSONL traces | Size, record, line, decompressed-size and event [limits](../crates/gekkzero-replay/src/mcap_io.rs); parsing in safe Rust |
| B1 files | `.ggtile` archives | Header and [archive validation](../crates/gekkzero-graph/src/format.rs) with checked arithmetic and bounds; a content digest |
| B2 sensor values | Every sample | [Range and finiteness checks](../crates/gekkzero-core/src/types.rs) on motion, position, pressure, speed and coarse position before they reach the filter. Raw GNSS statistics are checked where they are used, and non-finite values are not stored as baselines. The integrity layers then judge GNSS against the motion sensors |
| B2 C ABI | Pointers, enums, flags | Null pointers, unknown tiers, flags other than 0 or 1 and out-of-range band or authentication values are refused; structs are copied with unaligned reads; panics are caught in unwinding builds and poison the handle |
| B2 WASM | Numbers from JavaScript | The exports take plain numbers, not pointers to host memory; a single-threaded build is enforced at compile time |
| B3 supply chain | Code and tools | Below |

The C interface **cannot** check that a non-null pointer is valid or that a handle is used once and from one thread. The [header](../crates/gekkzero-ffi/include/gekkzero.h) states these duties, and breaking them is undefined behaviour.

## Secure design principles

| Principle | How it is applied |
| --- | --- |
| Economy of mechanism | Few, small interfaces. The engine is `no_std`, without heap allocation, networking or files |
| Fail-safe defaults | GNSS that fails checks is not used; dead reckoning continues with a growing radius. An unknown C tier creates no engine |
| Complete mediation | Every sample enters through `push_event`, which checks it |
| Open design | All code, thresholds and tests are public. No check depends on secrecy |
| Separation of privilege | Changes to `main` need a pull request, passing checks and an approval, with a documented [exception](../GOVERNANCE.md#review-and-merging) for the single maintainer |
| Least privilege | CI tokens are read-only by default; signing and publishing permissions exist only in the jobs that need them |
| Least common mechanism | Each engine owns its state. The one global state is in the single-threaded WebAssembly build, behind a re-entry guard |
| Psychological acceptability | The safe behaviour is the default and needs no configuration |
| Limited attack surface | No network code in the libraries; the website loads nothing from other hosts |
| Allowlist input validation | Values are accepted only inside stated ranges; anything else is refused and counted |

## Common implementation weaknesses

| Weakness | Countermeasure | Remaining risk |
| --- | --- | --- |
| Memory safety (CWE-119, CWE-125, CWE-787, CWE-416, CWE-476) | Rust; `#![forbid(unsafe_code)]` in the engine and map crates. `unsafe` only in the two binding crates, which check pointers for null | Pointer validity at the C boundary is the caller's duty. No memory-error detector runs routinely |
| Integer overflow (CWE-190) | Checked and saturating arithmetic on file offsets and lengths; tests run with overflow checks | Release builds do not enable overflow checks globally |
| Improper input validation (CWE-20) | See the boundaries above; [seeded random and damaged input](../CONTRIBUTING.md#full-checks) against the tile, trace and C readers, and a robustness test of the engine | Random testing does not prove absence of faults |
| Resource exhaustion (CWE-400, CWE-770) | Fixed-size buffers in the engine; limits in the trace readers | A host that accepts tiles from strangers should also limit their size and the time spent on them |
| Crashes from panics (CWE-248) | Errors are returned from readers; the C interface can contain panics | Workspace release builds use `panic = "abort"`, which ends the process. Build with `panic = "unwind"` to contain them |
| Untrusted deserialization (CWE-502) | Typed parsing into fixed structures; no code is loaded from data | |
| Data races (CWE-362) | Rust's ownership rules; the C handle is not thread-safe and says so | |
| Cross-site scripting and injection (CWE-79, CWE-94) | The website has a strict Content Security Policy, no user-supplied markup and no third-party host | The website's JavaScript is not covered by CodeQL at present |
| Broken cryptography (CWE-327) | BLAKE3 for archive digests | The digest is unkeyed: it shows damage, and shows tampering only against a digest from a trusted source. The old FNV-1a form detects accidents only |
| Leaked secrets (CWE-798) | GitHub secret scanning with push protection; no publishing token in CI | |
| Vulnerable or malicious dependencies (CWE-1104, CWE-1395) | Committed lock file, [cargo-deny](../deny.toml) for licenses, sources and advisories, dependency review, Dependabot | A new advisory does not block unrelated pull requests, so someone has to act on it |
| CI and release tampering | Actions pinned to commit IDs, read-only default token, build attestations for release files, protected `main` | An administrator can change these settings |

## Verification evidence

- [CI](../.github/workflows/ci.yml) on every pull request and push to `main`: formatting, Clippy and rustdoc with warnings as errors, tests in debug and release mode, a minimum-version check, WebAssembly and bare-metal builds, C and C++ use of the header, dependency checks.
- CodeQL for Rust, C/C++, Python and GitHub Actions.
- Property tests of the [tile](../crates/gekkzero-graphc/tests/properties.rs), [trace](../crates/gekkzero-replay/tests/properties.rs) and [C](../crates/gekkzero-ffi/tests/properties.rs) readers, and an engine [robustness test](../crates/gekkzero-fusion/tests/robustness.rs).
- Results on [recorded drives](../bench/urbannav/README.md) and against [added and recorded attacks](../bench/spoofing/README.md), including the failures.

## Limitations

- Spoofing that stays consistent with the motion of the vehicle, begins gently or starts before the engine has a trusted position can go unnoticed.
- No moving vehicle has been tested under a real attack.
- There has been no independent security review and no coverage-guided fuzzing.
- The protection levels have been checked only in simulation.

## Keeping this current

Update this document in the pull request that adds an input, a boundary, `unsafe` code or a release path, and review it at each minor release.
