//! What the engine has to get right in the benchmark scenarios.

use gekkzero_core::types::{CapabilityTier, IntegrityState, SensorEvent};
use gekkzero_replay::{ScenarioKind, evaluate_scenario, generate_scenario};

#[test]
fn every_scenario_ends_with_the_right_verdict() {
    for kind in ScenarioKind::ALL {
        let name = kind.name();
        let sc = generate_scenario(kind, 42);
        let (score, solutions) = evaluate_scenario(&sc, CapabilityTier::RawGnss);

        assert_eq!(score.false_confirmed_spoofs, 0, "{name}");
        assert_eq!(score.hpl_violations, 0, "{name}");
        assert_eq!(
            score.spoof_ttd_s.is_some(),
            kind.is_spoof_scenario(),
            "{name}"
        );
        match kind {
            ScenarioKind::BroadbandJammer => {
                assert!(score.saw_jammed_denied);
                assert!(
                    !solutions
                        .iter()
                        .any(|s| s.integrity == IntegrityState::SuspectSpoof),
                    "jamming reported as spoofing"
                );
            }
            ScenarioKind::TunnelBlackout60s => assert!(score.saw_jammed_denied),
            ScenarioKind::MarinaMultipathCanyon => {
                assert!(score.saw_multipath_degraded);
                assert!(score.ate_2d_rmse_m < 2.0, "{name}: {}", score.ate_2d_rmse_m);
            }
            ScenarioKind::UrbanStopAndGo
            | ScenarioKind::UrbanPortraitMount
            | ScenarioKind::UrbanAppSuspended => {
                assert!(
                    !solutions
                        .iter()
                        .any(|s| s.integrity == IntegrityState::SuspectSpoof),
                    "{name}: city driving reported as spoofing"
                );
                let last = solutions.last().unwrap();
                assert_eq!(last.integrity, IntegrityState::Nominal, "{name}");
                assert!(score.ate_2d_rmse_m < 5.0, "{name}: {}", score.ate_2d_rmse_m);
            }
            _ => {}
        }
    }
}

/// At a tunnel mouth the velocity itself may be biased for several seconds.
#[test]
fn multipath_with_a_biased_velocity_keeps_the_fade_penalty() {
    let mut sc = generate_scenario(ScenarioKind::MarinaMultipathCanyon, 42);
    let start = sc.fault_start_s.unwrap();
    for event in &mut sc.events {
        if let SensorEvent::Gnss(fix) = event {
            let t = fix.mono_ns as f64 * 1e-9 - 1.0;
            if (start..start + 10.0).contains(&t) {
                fix.vel_enu_mps[0] += 2.0;
            }
        }
    }
    let (score, _) = evaluate_scenario(&sc, CapabilityTier::RawGnss);
    assert!(score.saw_multipath_degraded);
    assert_eq!(score.false_confirmed_spoofs, 0);
    assert!(score.ate_2d_rmse_m < 5.0, "{}", score.ate_2d_rmse_m);
}

/// One clean RF epoch cannot restore velocity trust while the FSM is still degraded.
#[test]
fn flickering_multipath_does_not_turn_a_velocity_bias_into_a_spoof_alarm() {
    let mut sc = generate_scenario(ScenarioKind::MarinaMultipathCanyon, 42);
    let start = sc.fault_start_s.unwrap() as u64;
    let end = sc.fault_end_s.unwrap() as u64;
    for event in &mut sc.events {
        let t = event.mono_ns() / 1_000_000_000 - 1;
        if !(start..end).contains(&t) {
            continue;
        }
        match event {
            SensorEvent::Gnss(fix) => fix.vel_enu_mps[0] += 2.0,
            SensorEvent::RawGnss(raw) if (t - start) % 2 == 1 => {
                raw.agc_level_db = 34.0;
                raw.median_cn0_resid_dbhz = 0.0;
                raw.cn0_mad_dbhz = 4.5;
                raw.raim_t_stat = 4.5;
            }
            _ => {}
        }
    }

    let (score, solutions) = evaluate_scenario(&sc, CapabilityTier::RawGnss);
    assert!(score.saw_multipath_degraded);
    assert_eq!(score.false_confirmed_spoofs, 0);
    assert_eq!(solutions.last().unwrap().integrity, IntegrityState::Nominal);
}

/// Regression: the simulated road went down into the tunnel while the phone stayed level, and the
/// engine took the missing part of gravity for a change of speed.
#[test]
fn the_phone_pitches_with_the_road_in_the_tunnel_scenario() {
    let sc = generate_scenario(ScenarioKind::TunnelBlackout60s, 42);
    let start = sc.fault_start_s.unwrap();
    let imu: Vec<(f64, f64)> = sc
        .events
        .iter()
        .filter_map(|event| match event {
            SensorEvent::Imu(imu) => Some((imu.mono_ns as f64 * 1e-9, imu.gyro_rad_s[1])),
            _ => None,
        })
        .collect();
    // The gyro bias, read on the level road before the tunnel.
    let level: Vec<f64> = imu.iter().filter(|s| s.0 < start).map(|s| s.1).collect();
    let bias = level.iter().sum::<f64>() / level.len() as f64;
    // The largest pitch angle the gyro adds up to from then on.
    let mut pitch = 0.0_f64;
    let mut largest = 0.0_f64;
    for pair in imu.windows(2).filter(|pair| pair[0].0 >= start) {
        pitch += (pair[1].1 - bias) * (pair[1].0 - pair[0].0);
        largest = largest.max(pitch.abs());
    }
    // The road falls and rises by about one metre per second at 20 m/s.
    assert!(largest > 0.03, "largest pitch {largest} rad");
}

/// The attack is over before the engine notices: the genuine signal is what raises the alarm.
#[test]
fn an_alarm_after_the_attack_is_not_a_detection() {
    let mut sc = generate_scenario(ScenarioKind::SpoofTeleport5km, 42);
    let start = sc.fault_start_s.unwrap();
    let until_ns = ((start + 6.0) * 1e9) as u64;
    sc.events.retain(|e| e.mono_ns() < until_ns);
    sc.fault_end_s = Some(start);
    let (score, _) = evaluate_scenario(&sc, CapabilityTier::RawGnss);
    assert_eq!(score.spoof_ttd_s, None);

    // Move the attack out of the run and the same alarms are false ones.
    sc.fault_start_s = Some(sc.duration_s);
    sc.fault_end_s = Some(sc.duration_s);
    let (score, _) = evaluate_scenario(&sc, CapabilityTier::RawGnss);
    assert!(score.false_confirmed_spoofs > 0);
}

#[test]
fn urban_drives_differ_only_in_mount_and_gap() {
    let flu = generate_scenario(ScenarioKind::UrbanStopAndGo, 42);
    let portrait = generate_scenario(ScenarioKind::UrbanPortraitMount, 42);
    let suspended = generate_scenario(ScenarioKind::UrbanAppSuspended, 42);
    // One ground truth sample per whole second, or the scorecard would skip some.
    assert_eq!(flu.ground_truth.len(), flu.duration_s as usize + 1);
    assert!(
        flu.ground_truth
            .iter()
            .all(|g| g.mono_ns % 1_000_000_000 == 0)
    );

    assert_eq!(flu.events.len(), portrait.events.len());
    for (a, b) in flu.events.iter().zip(&portrait.events) {
        match (a, b) {
            (SensorEvent::Imu(a), SensorEvent::Imu(b)) => {
                let norm = |v: [f64; 3]| v.iter().map(|x| x * x).sum::<f64>().sqrt();
                assert!((norm(a.accel_mps2) - norm(b.accel_mps2)).abs() < 1e-9);
                assert_eq!(a.accel_mps2[1], -b.accel_mps2[0]);
            }
            _ => assert_eq!(format!("{a:?}"), format!("{b:?}")),
        }
    }

    let gaps_ms: Vec<u64> = suspended
        .events
        .windows(2)
        .map(|w| (w[1].mono_ns() - w[0].mono_ns()).div_ceil(1_000_000))
        .filter(|&ms| ms > 11)
        .collect();
    assert_eq!(gaps_ms, [10_010]);
}
