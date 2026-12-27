//! Time steady-state IMU processing on a straight drive with a fix every second.
//! cargo run --locked --release -p gekkzero-fusion --example imu_bench

use std::hint::black_box;
use std::time::{Duration, Instant};

use gekkzero_core::math::{EnuOrigin, Quat, Vec3};
use gekkzero_core::types::{CapabilityTier, GnssFix, ImuSample, IntegrityState, SensorEvent};
use gekkzero_fusion::{EngineConfig, GekkZeroEngine};

const HZ: usize = 100;
const SECOND_NS: u64 = 1_000_000_000;
const WARMUP_S: u64 = 10;
const MEASURE_S: u64 = 50;
const RUNS: usize = 15;

fn run() -> Duration {
    let mut engine = GekkZeroEngine::new(EngineConfig {
        capability_tier: CapabilityTier::PvtOnly,
        mount: Some(Quat::IDENTITY),
        ..EngineConfig::default()
    });
    let origin = EnuOrigin::new(25.2, 55.27, 0.0);
    let speed = 15.0;
    let mut total = Duration::ZERO;
    for second in 0..WARMUP_S + MEASURE_S {
        // A known heading and regular velocity fixes keep the slow-pull
        // reference running. Flush each fix before timing the next second.
        let mono_ns = (second + 1) * SECOND_NS;
        let (lat_deg, lon_deg, alt_ellipsoid_m) =
            origin.enu_to_lla(Vec3::new(speed * second as f64, 0.0, 0.0));
        assert!(engine.push_event(SensorEvent::Gnss(GnssFix {
            mono_ns,
            utc_ns: mono_ns,
            lat_deg,
            lon_deg,
            alt_ellipsoid_m,
            h_acc_m: 3.0,
            v_acc_m: 5.0,
            vel_enu_mps: [speed as f32, 0.0, 0.0],
            speed_acc_mps: 0.4,
            has_velocity: true,
            is_mock_or_simulated: false,
            is_accessory_gnss: false,
            ext_time_delta_s: f32::NAN,
        })));
        let fix = engine.flush(mono_ns);
        let east = engine.eskf.p.x;
        if second >= WARMUP_S {
            assert_eq!(fix.integrity, IntegrityState::Nominal);
            assert!(engine.eskf.initialized && engine.eskf.heading_known);
        }

        let block: [ImuSample; HZ] = std::array::from_fn(|i| ImuSample {
            mono_ns: mono_ns + (i as u64 + 1) * (SECOND_NS / HZ as u64),
            accel_mps2: [0.0, 0.0, 9.7897],
            gyro_rad_s: [0.0; 3],
            die_temp_c: f32::NAN,
        });
        let samples = black_box(&block);
        let start = Instant::now();
        for &sample in samples {
            engine.push_event(SensorEvent::Imu(sample));
            engine.drain_until(sample.mono_ns);
        }
        black_box(&engine);
        let elapsed = start.elapsed();
        if second >= WARMUP_S {
            // A duplicate timestamp is silently skipped. Check that the
            // filter actually travelled a second's distance between fixes.
            assert!((engine.eskf.p.x - east - speed).abs() < 1.0);
            total += elapsed;
        }
        assert_eq!(engine.rejected_count, 0);
        assert!(engine.reorder.is_empty());
    }
    total
}

fn main() {
    let mut times = [Duration::ZERO; RUNS];
    for time in &mut times {
        *time = run();
    }
    times.sort_unstable();
    let samples = HZ as u64 * MEASURE_S;
    let us = times[RUNS / 2].as_secs_f64() * 1e6 / samples as f64;
    println!("{RUNS} runs of {samples} IMU samples at {HZ} Hz, {WARMUP_S} s warm-up per run");
    println!("Median push_event + drain_until: {us:.3} µs/sample");
    println!("GekkZeroEngine: {} bytes", size_of::<GekkZeroEngine>());
}
