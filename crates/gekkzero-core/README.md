# gekkzero-core

Part of [GekkZero](https://github.com/GekkGo/gekkzero), a positioning engine that checks GNSS against motion
sensors. This crate holds the maths: the 24-state error-state Kalman filter, WGS84 and local east/north/up
frames, barometer physics, and the statistics behind the GNSS checks.

**To position something, use [`gekkzero`](https://crates.io/crates/gekkzero).** Use this crate directly if you
build your own filter or detector, or study this one.

```toml
[dependencies]
gekkzero-core = "0.3"
```

```rust
use gekkzero_core::math::{EnuOrigin, Vec3, yaw_enu_to_bearing_true_deg};
use gekkzero_core::integrity::{Chi2Alpha, chi2_threshold};

// Degrees and metres above the ellipsoid to east, north, up and back.
let origin = EnuOrigin::new(25.2, 55.27, 0.0);
let (lat, lon, alt) = origin.enu_to_lla(Vec3::new(100.0, 50.0, 2.0));
let enu = origin.lla_to_enu(lat, lon, alt);
assert!((enu - Vec3::new(100.0, 50.0, 2.0)).norm() < 1e-3);

// Yaw is counter-clockwise from east, a bearing clockwise from north.
assert_eq!(yaw_enu_to_bearing_true_deg(0.0), 90.0);

// A three-dimensional innovation this large has a chance of 0.1 %.
assert!((chi2_threshold(3, Chi2Alpha::P1e3) - 16.27).abs() < 0.01);
```

| Module | Content |
| --- | --- |
| `types` | Sensor samples, `PositionSolution`, trust states, bit masks |
| `eskf` | `FejEskf` and `ShadowPropagator` |
| `integrity` | Chi-square limits, CUSUM, solution separation |
| `math` | Vectors, rotations, WGS84, gravity, air pressure, approximate geoid |
| `rng` | A seeded `ChaCha8` generator for repeatable simulations. Not for cryptography |

## Conventions

World axes are east, north, up. Vehicle axes are forward, left, up. Quaternions are Hamilton `{w, x, y, z}`.
Units are SI and in the field names. Time is in nanoseconds of one monotonic clock.

## Platforms and limits

`no_std`, no heap, no `unsafe`, no features. It calculates in `f64` through `libm`, so results do not depend on
the platform's maths library. CI builds it for `thumbv7em-none-eabihf` and `wasm32-unknown-unknown`. The geoid is
an approximation (2 m, 1σ). The filter's interface follows the needs of the engine and changes more often than
that of `gekkzero`.

## License

[Apache-2.0](https://github.com/GekkGo/gekkzero/blob/main/LICENSE-APACHE) or [MIT](https://github.com/GekkGo/gekkzero/blob/main/LICENSE-MIT), at your option.
