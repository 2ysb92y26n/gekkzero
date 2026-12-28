//! A synthetic drive: 20 m/s east, 20 s with GNSS, 20 s without, 20 s with it again.
//! The samples have no noise, so the errors are far smaller than on a real drive.
//!
//! cargo run -p gekkzero --example drive

use gekkzero::{
    CapabilityTier, EngineConfig, GekkZeroEngine, GnssFix, ImuSample, NavMode, SensorEvent,
};

const IMU_PERIOD_NS: u64 = 10_000_000; // 100 Hz
const SECOND_NS: u64 = 1_000_000_000;
const SPEED_MPS: f64 = 20.0;
/// Metres per degree of longitude at 25.2° N.
const M_PER_DEG_LON: f64 = 100_800.0;

fn imu(mono_ns: u64) -> SensorEvent {
    SensorEvent::Imu(ImuSample {
        mono_ns,
        // The device lies flat and the car neither speeds up nor turns, so it feels only gravity.
        accel_mps2: [0.0, 0.0, 9.79],
        gyro_rad_s: [0.0; 3],
        die_temp_c: f32::NAN,
    })
}

fn fix(mono_ns: u64, east_m: f64) -> SensorEvent {
    SensorEvent::Gnss(GnssFix {
        mono_ns,
        utc_ns: 0,
        lat_deg: 25.2,
        lon_deg: 55.27 + east_m / M_PER_DEG_LON,
        alt_ellipsoid_m: -17.2,
        h_acc_m: 3.0,
        v_acc_m: 5.0,
        vel_enu_mps: [SPEED_MPS as f32, 0.0, 0.0],
        speed_acc_mps: 0.4,
        has_velocity: true,
        is_mock_or_simulated: false,
        is_accessory_gnss: false,
        ext_time_delta_s: f32::NAN,
    })
}

fn main() {
    // 1. Configure. This host has no raw GNSS data, barometer or IMU temperature.
    let config = EngineConfig {
        capability_tier: CapabilityTier::PvtOnly,
        has_raw_baro: false,
        has_die_temp: false,
        ..EngineConfig::default()
    };

    // 2. Construct.
    let mut engine = GekkZeroEngine::new(config);

    println!("  t [s]  error [m]  radius [m]  integrity            mode");
    for tick in 0..=6_000_u64 {
        let t_s = tick as f64 * 0.01;
        let mono_ns = SECOND_NS + tick * IMU_PERIOD_NS;
        let east_m = SPEED_MPS * t_s;

        // 3. Push samples as they arrive.
        let in_tunnel = (20.0..40.0).contains(&t_s);
        if tick % 100 == 0 && !in_tunnel && !engine.push_event(fix(mono_ns, east_m)) {
            eprintln!("fix refused");
        }
        if !engine.push_event(imu(mono_ns)) {
            eprintln!("IMU sample refused");
        }

        // 4. Step at the output rate.
        let solution = engine.step(mono_ns);

        // 5. Read position, radius and trust.
        if tick % 200 == 0 && solution.nav_mode != NavMode::Initializing {
            let error_m = ((solution.lon_deg - 55.27) * M_PER_DEG_LON - east_m).abs();
            println!(
                "{t_s:7.0}  {error_m:9.2}  {:10.1}  {:<19}  {:?}",
                solution.hpl_m,
                format!("{:?}", solution.integrity),
                solution.nav_mode
            );
        }
    }
}
