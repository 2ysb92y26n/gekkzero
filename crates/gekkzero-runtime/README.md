# gekkzero-runtime

Part of [GekkZero](https://github.com/GekkGo/gekkzero), a positioning engine that checks GNSS against motion
sensors. This crate connects the engine to sensor callbacks that run on other threads: one
lock-free ring buffer per sensor, and an `EngineHost` that empties them in time order.

You need it only if your callbacks do not run on the thread that owns the engine. It is also available as
`gekkzero::runtime` with the feature `runtime` of [`gekkzero`](https://crates.io/crates/gekkzero).

```toml
[dependencies]
gekkzero = { version = "0.3", features = ["runtime"] }
```

```rust
use gekkzero_core::types::{ImuSample, NavMode, SensorEvent};
use gekkzero_fusion::EngineConfig;
use gekkzero_runtime::EngineHost;

// One ring for the IMU and one for GNSS, with room for so many samples.
let (mut host, mut producers) = EngineHost::new(EngineConfig::default(), &[1_024, 16])?;

let mut imu = producers.remove(0);
std::thread::spawn(move || {
    // In the sensor callback. `false` means that the ring is full and the sample is lost.
    assert!(imu.try_push(SensorEvent::Imu(ImuSample {
        mono_ns: 1_000_000_000,
        accel_mps2: [0.0, 0.0, 9.81],
        gyro_rad_s: [0.0; 3],
        die_temp_c: f32::NAN,
    })));
})
.join()
.unwrap();

// On the engine's thread, at the output rate.
let solution = host.tick(1_000_000_000);
assert_eq!(solution.nav_mode, NavMode::Initializing);
assert_eq!(host.total_dropped(), 0);
# Ok::<(), &'static str>(())
```

## Platforms and limits

Needs `std`. No `unsafe` of its own, no features. Rings hold 16 to 65,536 samples and are allocated once, in
`EngineHost::new`. Pushing never waits and never allocates. A `tick` takes at most 64 samples per ring, so a
backlog is worked off over several ticks.

## License

[Apache-2.0](https://github.com/GekkGo/gekkzero/blob/main/LICENSE-APACHE) or [MIT](https://github.com/GekkGo/gekkzero/blob/main/LICENSE-MIT), at your option.
