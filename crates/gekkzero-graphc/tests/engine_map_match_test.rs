//! End-to-end integration test: `.ggtile` v2 road graph compiled by `gekkzero-graphc`
//! wired into `GekkZeroEngine` during a 60 s GPS tunnel blackout with gyro bias drift.

use gekkzero_core::math::{EnuOrigin, Quat, Vec3};
use gekkzero_core::types::{
    GnssFix, ImuSample, IntegrityState, RawGnssSummary, SensorEvent, observability,
};
use gekkzero_fusion::{EngineConfig, GekkZeroEngine};
use gekkzero_graph::{EdgeStructure, NodeType, TileHeaderV2, TileView, edge_flags};
use gekkzero_graphc::{SourceEdge, SourceNode, compile_single_tile};

fn straight_corridor_archive(origin_lat: f64, origin_lon: f64, base_z_m: f64) -> Vec<u8> {
    let nodes = [
        SourceNode {
            x_m: 0.0,
            y_m: 0.0,
            z_m: 0.0,
            node_type: NodeType::Intersection,
            layer: 0,
        },
        SourceNode {
            x_m: 1_500.0,
            y_m: 0.0,
            z_m: 0.0,
            node_type: NodeType::Intersection,
            layer: 0,
        },
    ];
    let edges = [SourceEdge {
        u: 0,
        v: 1,
        pts: vec![[0.0, 0.0, 0.0], [750.0, 0.0, 0.0], [1_500.0, 0.0, 0.0]],
        layer: 0,
        structure: EdgeStructure::Tunnel,
        width_m: 7.0,
        speed_kph: 60,
        portal_id: 1,
        banking_deg: 0.0,
        transit_flags: edge_flags::ONEWAY_FWD,
    }];
    let (archive, _tile, _qa) =
        compile_single_tile(origin_lat, origin_lon, base_z_m, &nodes, &edges)
            .expect("corridor tile compiles cleanly");
    archive
}

struct Outcome {
    cross_track_m: f64,
    observability_mask: u32,
    matched: bool,
    /// Largest horizontal error in the tunnel, in units of `hpl_m`.
    worst_error_per_hpl: f64,
}

/// `calls_per_s` is how often the host asks for the map, 0 without one. `accel_bias` appears in the
/// tunnel, along the road.
fn drive_tunnel(calls_per_s: u64, accel_bias: f64, tile: &TileView<'_>) -> Outcome {
    let with_map = calls_per_s > 0;
    let origin = EnuOrigin::new(25.20, 55.27, 0.0);
    let cfg = EngineConfig {
        mount: Some(Quat::IDENTITY),
        has_map_graph: with_map,
        ..EngineConfig::default()
    };
    let mut engine = GekkZeroEngine::new(cfg);

    let mut matched = false;
    let mut worst_error_per_hpl = 0.0_f64;
    let speed_mps = 15.0;
    for tick in 0..9_000u64 {
        let t = tick as f64 * 0.01;
        let mono_ns = 1_000_000_000 + tick * 10_000_000;
        let east_m = speed_mps * t;
        let in_tunnel = (30.0..90.0).contains(&t);
        // Inject a constant yaw-rate bias during the tunnel so pure DR curves north.
        let gyro_z = if in_tunnel { 0.008 } else { 0.0 };
        engine.push_event(SensorEvent::Imu(ImuSample {
            mono_ns,
            accel_mps2: [if in_tunnel { accel_bias } else { 0.0 }, 0.0, 9.7897],
            gyro_rad_s: [0.0, 0.0, gyro_z],
            die_temp_c: f32::NAN,
        }));
        if tick % 100 == 0 && !in_tunnel {
            engine.push_event(SensorEvent::RawGnss(RawGnssSummary {
                mono_ns,
                time_nanos: mono_ns as i64,
                full_bias_nanos: -1_400_000_000_000_000_000,
                bias_unc_nanos: 15.0,
                has_agc: true,
                agc_level_db: 0.0,
                median_cn0_resid_dbhz: 0.0,
                cn0_mad_dbhz: 2.0,
                sv_count: 11,
                ..RawGnssSummary::default()
            }));
            let (lat_deg, lon_deg, alt_ellipsoid_m) =
                origin.enu_to_lla(Vec3::new(east_m, 0.0, 0.0));
            engine.push_event(SensorEvent::Gnss(GnssFix {
                mono_ns,
                utc_ns: mono_ns,
                lat_deg,
                lon_deg,
                alt_ellipsoid_m,
                h_acc_m: 3.0,
                v_acc_m: 5.0,
                vel_enu_mps: [speed_mps as f32, 0.0, 0.0],
                speed_acc_mps: 0.4,
                has_velocity: true,
                is_mock_or_simulated: false,
                is_accessory_gnss: false,
                ext_time_delta_s: f32::NAN,
            }));
        }
        let sol = engine.step(mono_ns);
        if in_tunnel {
            let enu = origin.lla_to_enu(sol.lat_deg, sol.lon_deg, sol.alt_ellipsoid_m);
            let error_m = (enu.x - east_m).hypot(enu.y);
            worst_error_per_hpl = worst_error_per_hpl.max(error_m / f64::from(sol.hpl_m));
        }
        if with_map && tick % (100 / calls_per_s) == 0 && tick >= 200 {
            if let Some(est) = engine.apply_map_match_tile(tile) {
                if !est.is_fork_ambiguous
                    && engine.last_solution().integrity == IntegrityState::JammedDenied
                {
                    matched = true;
                }
            }
        }
    }
    let sol = engine.last_solution();
    let enu = origin.lla_to_enu(sol.lat_deg, sol.lon_deg, sol.alt_ellipsoid_m);
    Outcome {
        cross_track_m: enu.y.abs(),
        observability_mask: sol.observability_mask,
        matched,
        worst_error_per_hpl,
    }
}

fn with_corridor_tile(check: impl FnOnce(&TileView<'_>)) {
    let archive = straight_corridor_archive(25.20, 55.27, 0.0);
    let header = TileHeaderV2::decode(&archive).expect("valid header");
    let cell = gekkzero_graph::lat_lon_to_s2_hilbert(25.20, 55.27, 13).expect("valid cell");
    let tile_slice = header
        .lookup_tile_slice(&archive, cell)
        .expect("tile found");
    let tile = TileView::parse(tile_slice).expect("valid tile");

    check(&tile);
}

#[test]
fn map_match_reduces_cross_track_drift_in_60s_tunnel() {
    with_corridor_tile(|tile| {
        let without = drive_tunnel(0, 0.0, tile);
        let with = drive_tunnel(1, 0.0, tile);
        assert_eq!(without.observability_mask & observability::HAS_MAP_GRAPH, 0);
        assert_ne!(with.observability_mask & observability::HAS_MAP_GRAPH, 0);
        assert!(
            with.matched,
            "expected unambiguous tunnel match during outage"
        );
        assert!(
            with.cross_track_m < without.cross_track_m,
            "expected map-aided cross-track drift ({:.2} m) < graph-free ({:.2} m)",
            with.cross_track_m,
            without.cross_track_m
        );
    });
}

/// The matched point is the projection of the dead reckoning, so it cannot confirm how far the car
/// has come, however often the host asks.
#[test]
fn map_match_does_not_vouch_for_the_way_along_the_road() {
    with_corridor_tile(|tile| {
        for calls_per_s in [1, 10, 100] {
            let outcome = drive_tunnel(calls_per_s, 0.03, tile);
            assert!(outcome.matched);
            let worst = outcome.worst_error_per_hpl;
            assert!(worst < 1.0, "{calls_per_s}: {worst:.2}");
        }
    });
}
