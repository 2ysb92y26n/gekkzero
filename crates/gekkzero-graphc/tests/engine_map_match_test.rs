//! End-to-end integration test: `.ggtile` v2 road graph compiled by `gekkzero-graphc`
//! wired into `GekkZeroEngine` during a 60 s GPS tunnel blackout with inertial drift.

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

#[derive(Debug)]
struct TunnelResult {
    cross_m: f64,
    along_m: f64,
    along_sigma_m: f64,
    hpl_m: f64,
    mask: u32,
    matched: bool,
}

fn drive_tunnel(
    tile: &TileView<'_>,
    match_ticks: Option<u64>,
    gyro_bias: f64,
    accel_bias: f64,
) -> TunnelResult {
    let origin = EnuOrigin::new(25.20, 55.27, 0.0);
    let cfg = EngineConfig {
        mount: Some(Quat::IDENTITY),
        has_map_graph: match_ticks.is_some(),
        ..EngineConfig::default()
    };
    let mut engine = GekkZeroEngine::new(cfg);

    let mut matched = false;
    let speed_mps = 15.0;
    for tick in 0..9_000u64 {
        let t = tick as f64 * 0.01;
        let mono_ns = 1_000_000_000 + tick * 10_000_000;
        let east_m = speed_mps * t;
        let in_tunnel = (30.0..90.0).contains(&t);
        let gyro_z = if in_tunnel { gyro_bias } else { 0.0 };
        let accel_x = if in_tunnel { accel_bias } else { 0.0 };
        engine.push_event(SensorEvent::Imu(ImuSample {
            mono_ns,
            accel_mps2: [accel_x, 0.0, 9.7897],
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
        engine.step(mono_ns);
        if tick >= 200 && match_ticks.is_some_and(|period| tick % period == 0) {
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
    let elapsed_s = (sol.mono_ns - 1_000_000_000) as f64 * 1e-9;
    TunnelResult {
        cross_m: enu.y.abs(),
        along_m: (enu.x - speed_mps * elapsed_s).abs(),
        along_sigma_m: sol.cov_enu_m2[0].sqrt(),
        hpl_m: sol.hpl_m as f64,
        mask: sol.observability_mask,
        matched,
    }
}

fn corridor(archive: &[u8]) -> TileView<'_> {
    let header = TileHeaderV2::decode(archive).expect("valid header");
    let cell = gekkzero_graph::lat_lon_to_s2_hilbert(25.20, 55.27, 13).expect("valid cell");
    let tile_slice = header.lookup_tile_slice(archive, cell).expect("tile found");
    TileView::parse(tile_slice).expect("valid tile")
}

#[test]
fn map_match_reduces_cross_track_drift_in_60s_tunnel() {
    let archive = straight_corridor_archive(25.20, 55.27, 0.0);
    let tile = corridor(&archive);
    // A constant yaw-rate bias makes pure DR curve north.
    let free = drive_tunnel(&tile, None, 0.008, 0.0);
    let aided = drive_tunnel(&tile, Some(100), 0.008, 0.0);
    let (cross_no_map, cross_with_map) = (free.cross_m, aided.cross_m);

    // Correcting lateral drift must not turn into a large speed error.
    assert!(aided.along_m <= aided.hpl_m, "{aided:?}");
    assert_eq!(free.mask & observability::HAS_MAP_GRAPH, 0);
    assert_ne!(aided.mask & observability::HAS_MAP_GRAPH, 0);
    assert!(
        aided.matched,
        "expected unambiguous tunnel match during outage"
    );
    assert!(
        cross_with_map < cross_no_map,
        "expected map-aided cross-track drift ({cross_with_map:.2} m) < graph-free ({cross_no_map:.2} m)"
    );
}

#[test]
fn a_straight_road_does_not_locate_the_car_along_it() {
    let archive = straight_corridor_archive(25.20, 55.27, 0.0);
    let tile = corridor(&archive);
    // 0.05 m/s² for 60 s gives about 90 m of free along-road drift.
    let free = drive_tunnel(&tile, None, 0.0, 0.05);
    assert!(
        free.along_m > 75.0 && free.along_m <= free.hpl_m,
        "{free:?}"
    );
    // At 100 Hz these periods are 5 s, 1 s and 0.2 s.
    for ticks in [500, 100, 20] {
        let run = drive_tunnel(&tile, Some(ticks), 0.0, 0.05);
        assert!(run.matched, "{ticks} ticks: {run:?}");
        assert!(run.along_m <= run.hpl_m, "{ticks} ticks: {run:?}");
        // Compare the east component directly. A large north variance
        // could otherwise mask an overconfident forward estimate in HPL.
        let change = (run.along_sigma_m - free.along_sigma_m).abs();
        assert!(
            change < 0.01 * free.along_sigma_m,
            "{ticks} ticks: {run:?}, free: {free:?}"
        );
    }
}

#[test]
fn straight_tunnel_with_combined_gyro_and_accel_biases() {
    let archive = straight_corridor_archive(25.20, 55.27, 0.0);
    let tile = corridor(&archive);
    for gyro in [-0.008, 0.008] {
        for accel in [-0.05, 0.05] {
            let free = drive_tunnel(&tile, None, gyro, accel);
            let aided = drive_tunnel(&tile, Some(100), gyro, accel); // 1 Hz
            let case = format!("gyro {gyro}, accel {accel}, aided {aided:?}, free {free:?}");
            assert!(aided.matched, "{case}");
            assert!(aided.cross_m < free.cross_m, "{case}");
            assert!(aided.along_m.hypot(aided.cross_m) <= aided.hpl_m, "{case}");

            // Turning the velocity with yaw can change east variance a little.
            // A straight road still gives no independent measure of progress.
            assert!(aided.along_sigma_m >= 0.9 * free.along_sigma_m, "{case}");
        }
    }
}

/// A host that holds a whole archive passes it as is: the engine finds the tile it is in.
#[test]
fn the_archive_entry_points_pick_the_tile_the_car_is_in() {
    let early = straight_corridor_archive(25.20, 55.27, 0.0);
    let cfg = EngineConfig {
        mount: Some(Quat::IDENTITY),
        has_map_graph: true,
        ..EngineConfig::default()
    };
    let mut engine = GekkZeroEngine::new(cfg);
    // Before the first fix there is no position to look up.
    assert!(engine.update_map_match_archive(&early).is_none());
    assert!(engine.apply_map_match_archive(&early).is_none());

    // Ten seconds along the corridor, long enough to know the heading.
    let origin = EnuOrigin::new(25.20, 55.27, 0.0);
    for tick in 0..1_000u64 {
        let mono_ns = 1_000_000_000 + tick * 10_000_000;
        engine.push_event(SensorEvent::Imu(ImuSample {
            mono_ns,
            accel_mps2: [0.0, 0.0, 9.7897],
            gyro_rad_s: [0.0, 0.0, 0.0],
            die_temp_c: f32::NAN,
        }));
        if tick % 100 == 0 {
            let (lat_deg, lon_deg, alt_ellipsoid_m) =
                origin.enu_to_lla(Vec3::new(15.0 * tick as f64 * 0.01, 0.0, 0.0));
            engine.push_event(SensorEvent::Gnss(GnssFix {
                mono_ns,
                utc_ns: 0,
                lat_deg,
                lon_deg,
                alt_ellipsoid_m,
                h_acc_m: 3.0,
                v_acc_m: 5.0,
                vel_enu_mps: [15.0, 0.0, 0.0],
                speed_acc_mps: 0.4,
                has_velocity: true,
                is_mock_or_simulated: false,
                is_accessory_gnss: false,
                ext_time_delta_s: f32::NAN,
            }));
        }
        engine.step(mono_ns);
    }

    // An archive is looked up by the cell of its tile's origin, so compile one for where the car is.
    let car = engine.last_solution();
    let archive = straight_corridor_archive(car.lat_deg, car.lon_deg, 0.0);

    let found = engine
        .update_map_match_archive(&archive)
        .expect("the car is on the corridor");
    assert!(found.cross_track_m.abs() < 1.0, "{found:?}");
    let applied = engine.apply_map_match_archive(&archive).expect("same tile");
    assert_eq!(applied.edge_id, found.edge_id);

    // Not an archive, or one that covers another city: nothing is matched.
    assert!(engine.update_map_match_archive(&archive[..64]).is_none());
    assert!(engine.apply_map_match_archive(&[]).is_none());
    let elsewhere = straight_corridor_archive(48.85, 2.35, 0.0);
    assert!(engine.update_map_match_archive(&elsewhere).is_none());
    assert!(engine.apply_map_match_archive(&elsewhere).is_none());
}
