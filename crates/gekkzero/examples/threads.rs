//! Sensor callbacks on their own threads, the engine on another.
//!
//! cargo run -p gekkzero --features runtime --example threads

use std::thread;

use gekkzero::runtime::EngineHost;
use gekkzero::{CapabilityTier, EngineConfig, GnssFix, ImuSample, SensorEvent};

const START_NS: u64 = 1_000_000_000;

fn main() {
    let config = EngineConfig {
        capability_tier: CapabilityTier::PvtOnly,
        ..EngineConfig::default()
    };
    // One ring per sensor thread, with room for the samples of a stall.
    let (mut host, producers) = EngineHost::new(config, &[2_048, 16]).unwrap();
    let [mut imu, mut gnss] = <[_; 2]>::try_from(producers).ok().unwrap();

    let sensors = [
        thread::spawn(move || {
            for i in 0..1_000 {
                imu.try_push(SensorEvent::Imu(ImuSample {
                    mono_ns: START_NS + i * 10_000_000,
                    accel_mps2: [0.0, 0.0, 9.79],
                    gyro_rad_s: [0.0; 3],
                    die_temp_c: f32::NAN,
                }));
            }
        }),
        thread::spawn(move || {
            for i in 0..10 {
                gnss.try_push(SensorEvent::Gnss(GnssFix {
                    mono_ns: START_NS + i * 1_000_000_000,
                    utc_ns: 0,
                    lat_deg: 25.2,
                    lon_deg: 55.27 + 20.0 * i as f64 / 100_800.0,
                    alt_ellipsoid_m: -17.2,
                    h_acc_m: 3.0,
                    v_acc_m: 5.0,
                    vel_enu_mps: [20.0, 0.0, 0.0],
                    speed_acc_mps: 0.4,
                    has_velocity: true,
                    is_mock_or_simulated: false,
                    is_accessory_gnss: false,
                    ext_time_delta_s: f32::NAN,
                }));
            }
        }),
    ];
    for sensor in sensors {
        sensor.join().unwrap();
    }

    // A live host calls `tick(now)` at its output rate instead.
    let solution = host.flush(START_NS + 9_990_000_000);
    println!(
        "{:?} at {:.6}, {:.6} within {:.1} m, {} samples dropped",
        solution.integrity,
        solution.lat_deg,
        solution.lon_deg,
        solution.hpl_m,
        host.total_dropped()
    );
}
