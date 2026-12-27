# gekkzero-replay

Part of [GekkZero](https://github.com/GekkGo/gekkzero), a positioning engine that checks GNSS against motion
sensors. This crate records sensor events, replays them through the engine, and scores the engine on
simulated drives with known positions. Use it for tests, bug reports and research.

The command line tool for it is [`gekkzero-cli`](https://crates.io/crates/gekkzero-cli). To position something, use
[`gekkzero`](https://crates.io/crates/gekkzero).

```toml
[dependencies]
gekkzero-replay = "0.3"
```

```rust
use gekkzero_core::types::{CapabilityTier, IntegrityState};
use gekkzero_replay::{ScenarioKind, generate_scenario, replay_events};

// 60 s in a tunnel. The same seed gives the same samples.
let drive = generate_scenario(ScenarioKind::TunnelBlackout60s, 42);
let replay = replay_events(&drive.events, CapabilityTier::RawGnss);
assert_eq!((replay.refused, replay.dropped), (0, 0));
assert!(replay.solutions.iter().any(|s| s.integrity == IntegrityState::JammedDenied));
```

- `write_events_mcap` and `read_scenario_mcap` store events in an [MCAP](https://mcap.dev) file.
- `read_events_jsonl` reads one JSON object per line, for apps that cannot link this crate.
- `evaluate_scenario` compares the engine with the simulated truth.

## Platforms and limits

Needs `std` and a file system. No features. Files are limited to 5 million events and 512 MiB.

The scenarios are simulations, and their sensors are cleaner than those of a phone. Scores on them say little about
real drives: those are in the [repository](https://github.com/GekkGo/gekkzero#on-recorded-drives). A trace holds
exact positions and times, so check it before you share it.

## License

[Apache-2.0](https://github.com/GekkGo/gekkzero/blob/main/LICENSE-APACHE) or [MIT](https://github.com/GekkGo/gekkzero/blob/main/LICENSE-MIT), at your option.
