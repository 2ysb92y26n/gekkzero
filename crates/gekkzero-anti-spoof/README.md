# gekkzero-anti-spoof

Part of [GekkZero](https://github.com/GekkGo/gekkzero), a positioning engine that checks GNSS against motion
sensors. This crate judges GNSS: detectors for jamming, spoofing and reflections, and the state
machine that decides from their evidence whether a signal may be used.

**To position something, use [`gekkzero`](https://crates.io/crates/gekkzero)**, which feeds these detectors. Use
this crate directly to study them or to build them into another filter, which has to supply the innovations and
reference velocities they compare with.

```toml
[dependencies]
gekkzero-anti-spoof = "0.3"
```

```rust
use gekkzero_anti_spoof::{DetectorEvidence, RecoveryConfig, TrustFsm};
use gekkzero_core::types::{IntegrityState, fault_reasons};

let mut trust = TrustFsm::new(RecoveryConfig::default());
trust.notify_initialized(0);

// The operating system says that the fix is simulated: a veto, from any state.
let action = trust.on_gnss_evidence(1_000_000_000, &DetectorEvidence {
    hard_veto: true,
    fault_reasons: fault_reasons::MOCK_LOCATION,
    ..DetectorEvidence::default()
});
assert_eq!(action.state, IntegrityState::ConfirmedSpoof);
assert!(!action.accept_gnss_pos);
```

| Module | Content |
| --- | --- |
| `detectors` | `LayerState` evaluates each fix and each raw GNSS summary |
| `fsm` | `TrustFsm` turns the evidence into a trust state |
| `track` | `AccusedTrack` remembers a false signal until it breaks off |

## Platforms and limits

`no_std`, no heap, no `unsafe`, no features. CI builds it for `thumbv7em-none-eabihf`.

These checks make spoofing harder. They cannot guarantee its detection, least of all with one antenna and a
well-matched signal, and they raise false alarms. They authenticate nothing: the crate takes the result of an
`OSNMA` check from the host, and does not do the check. Results on recorded attacks, including the misses:
[bench/spoofing](https://github.com/GekkGo/gekkzero/blob/main/bench/spoofing/README.md).

## License

[Apache-2.0](https://github.com/GekkGo/gekkzero/blob/main/LICENSE-APACHE) or [MIT](https://github.com/GekkGo/gekkzero/blob/main/LICENSE-MIT), at your option.
