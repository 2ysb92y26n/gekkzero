//! The facade must hand out the types of the crates below it, and enough of them to configure the
//! engine, feed it and read the result.

use gekkzero::{
    AntiSpoofConfig, CapabilityTier, EngineConfig, EskfConfig, GekkZeroEngine, GnssFix, ImuSample,
    IntegrityState, NavMode, PositionSolution, Quat, RecoveryConfig, SensorEvent, Vec3,
    fault_reasons,
};

const START_NS: u64 = 1_000_000_000;

fn fix(mono_ns: u64, east_m: f64) -> GnssFix {
    GnssFix {
        mono_ns,
        utc_ns: 0,
        lat_deg: 25.2,
        lon_deg: 55.27 + east_m / 100_800.0,
        alt_ellipsoid_m: -17.2,
        h_acc_m: 3.0,
        v_acc_m: 5.0,
        vel_enu_mps: [20.0, 0.0, 0.0],
        speed_acc_mps: 0.4,
        has_velocity: true,
        is_mock_or_simulated: false,
        is_accessory_gnss: false,
        ext_time_delta_s: f32::NAN,
    }
}

/// 20 m/s east with a fix every second; `change` edits the fixes.
fn drive(seconds: u64, change: impl Fn(u64, &mut GnssFix)) -> PositionSolution {
    let mut engine = GekkZeroEngine::new(EngineConfig {
        capability_tier: CapabilityTier::PvtOnly,
        mount: Some(Quat::IDENTITY),
        ..EngineConfig::default()
    });
    let mut now = START_NS;
    for tick in 0..seconds * 100 {
        now = START_NS + tick * 10_000_000;
        if tick % 100 == 0 {
            let mut fix = fix(now, tick as f64 * 0.2);
            change(tick / 100, &mut fix);
            assert!(engine.push_event(SensorEvent::Gnss(fix)));
        }
        assert!(engine.push_event(SensorEvent::Imu(ImuSample {
            mono_ns: now,
            accel_mps2: [0.0, 0.0, 9.79],
            gyro_rad_s: [0.0; 3],
            die_temp_c: f32::NAN,
        })));
        engine.step(now);
    }
    engine.flush(now)
}

#[test]
fn a_clean_drive_is_nominal() {
    let sol = drive(20, |_, _| ());
    assert_eq!(sol.integrity, IntegrityState::Nominal);
    assert_eq!(sol.nav_mode, NavMode::GnssAided);
    assert!(!sol.hpl_is_overbound, "never with PvtOnly");
    let east_m = (sol.lon_deg - 55.27) * 100_800.0;
    assert!((east_m - 399.8).abs() < 2.0, "{east_m}");
}

#[test]
fn a_mock_fix_is_named_as_the_reason() {
    let sol = drive(20, |second, fix| fix.is_mock_or_simulated = second >= 10);
    assert_eq!(sol.integrity, IntegrityState::ConfirmedSpoof);
    assert_ne!(sol.active_fault_reasons & fault_reasons::MOCK_LOCATION, 0);
}

#[test]
fn impossible_values_are_refused_and_counted() {
    let mut engine = GekkZeroEngine::new(EngineConfig::default());
    let mut bad = fix(START_NS, 0.0);
    bad.lat_deg = f64::NAN;
    assert!(!engine.push_event(SensorEvent::Gnss(bad)));
    assert_eq!(engine.rejected_count, 1);
    assert_eq!(engine.step(START_NS).nav_mode, NavMode::Initializing);
}

#[test]
fn every_part_of_the_configuration_can_be_set() {
    let cfg = EngineConfig {
        eskf: EskfConfig {
            lever_arm_vp_v: Vec3::ZERO,
            ..EskfConfig::default()
        },
        anti_spoof: AntiSpoofConfig {
            max_physical_speed_mps: 100.0,
            ..AntiSpoofConfig::default()
        },
        recovery: RecoveryConfig {
            confirm_epochs: 4,
            ..RecoveryConfig::default()
        },
        ..EngineConfig::default()
    };
    assert_eq!(GekkZeroEngine::new(cfg).cfg.recovery.confirm_epochs, 4);
}

/// Code that uses the facade and code that uses the crates below have to fit together.
#[test]
fn the_types_are_those_of_the_crates_below() {
    let engine: gekkzero_fusion::GekkZeroEngine = GekkZeroEngine::new(EngineConfig::default());
    let _: &gekkzero_core::types::PositionSolution = engine.last_solution();
}

#[test]
fn the_engine_can_move_to_another_thread() {
    fn check<T: Send + Sync>() {}
    check::<GekkZeroEngine>();
}

#[cfg(feature = "runtime")]
#[test]
fn the_runtime_takes_the_same_events() {
    use gekkzero::runtime::EngineHost;
    let (mut host, mut producers) = EngineHost::new(EngineConfig::default(), &[16]).unwrap();
    assert!(producers[0].try_push(SensorEvent::Gnss(fix(START_NS, 0.0))));
    assert_ne!(host.flush(START_NS).nav_mode, NavMode::Initializing);
}
