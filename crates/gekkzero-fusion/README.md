# gekkzero-fusion

Part of [GekkZero](https://github.com/GekkGo/gekkzero), a positioning engine that checks GNSS against motion
sensors. This crate is the engine itself: `GekkZeroEngine` orders the samples in time, runs the
filter, applies the GNSS checks and reports the position.

**Most hosts should use [`gekkzero`](https://crates.io/crates/gekkzero)**, which hands out the same engine
together with the types it needs. Use this crate if you also need its parts, such as the reorder queue, the
barometer tracker or the rest detector.

```toml
[dependencies]
gekkzero-core = "0.3"
gekkzero-fusion = "0.3"
```

```rust
use gekkzero_core::types::{CapabilityTier, ImuSample, NavMode, SensorEvent};
use gekkzero_fusion::{EngineConfig, GekkZeroEngine};

let mut engine = GekkZeroEngine::new(EngineConfig {
    capability_tier: CapabilityTier::PvtOnly, // this host has no raw GNSS data
    ..EngineConfig::default()
});
let accepted = engine.push_event(SensorEvent::Imu(ImuSample {
    mono_ns: 1_000_000_000,
    accel_mps2: [0.0, 0.0, 9.81], // m/s² with gravity
    gyro_rad_s: [0.0; 3],
    die_temp_c: f32::NAN,
}));
assert!(accepted);
let solution = engine.step(1_000_000_000);
assert_eq!(solution.nav_mode, NavMode::Initializing); // no fix yet, so no position
```

A whole drive is in the [documentation of `gekkzero`](https://docs.rs/gekkzero).

## Platforms and limits

`no_std`, no heap, no `unsafe` of its own, no features. CI builds it for `thumbv7em-none-eabihf`. The engine takes
about 50 kB of RAM.

The public fields of `GekkZeroEngine` are open for tests and research and may change with any minor version. What
the engine can and cannot do is in the [main README](https://github.com/GekkGo/gekkzero#status-and-limits).

## License

[Apache-2.0](https://github.com/GekkGo/gekkzero/blob/main/LICENSE-APACHE) or [MIT](https://github.com/GekkGo/gekkzero/blob/main/LICENSE-MIT), at your option.
