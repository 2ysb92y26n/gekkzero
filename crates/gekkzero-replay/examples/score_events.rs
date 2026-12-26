//! Replays JSONL sensor logs, merged by time, and prints one CSV line per solution, thinned to 10 Hz.
//!
//! `cargo run --release -p gekkzero-replay --example score_events -- events.jsonl... > solution.csv`

use std::io::Write;

use gekkzero_core::types::{CapabilityTier, SensorEvent};
use gekkzero_fusion::{EngineConfig, GekkZeroEngine};
use gekkzero_replay::read_events_jsonl;

const OUTPUT_NS: u64 = 100_000_000;

fn main() -> Result<(), Box<dyn std::error::Error>> {
    let mut events = Vec::new();
    for path in std::env::args().skip(1) {
        events.extend(read_events_jsonl(path.as_ref())?);
    }
    if events.is_empty() {
        return Err("usage: score_events FILE...".into());
    }
    events.sort_by_key(SensorEvent::mono_ns);
    let mut engine = GekkZeroEngine::new(EngineConfig {
        capability_tier: CapabilityTier::PvtOnly,
        has_raw_baro: false,
        has_die_temp: false,
        ..EngineConfig::default()
    });
    let mut out = std::io::BufWriter::new(std::io::stdout().lock());
    writeln!(
        out,
        "mono_ns,lat_deg,lon_deg,alt_m,ve,vn,vu,hpl_m,vpl_m,integrity,nav_mode,faults,heading_known,mount_known"
    )?;
    let mut last_ns = 0;
    for ev in &events {
        engine.push_event(*ev);
        if !matches!(ev, SensorEvent::Imu(_)) {
            continue;
        }
        let s = engine.step(ev.mono_ns());
        if s.mono_ns < last_ns + OUTPUT_NS {
            continue;
        }
        last_ns = s.mono_ns;
        let [ve, vn, vu] = s.vel_enu_mps;
        writeln!(
            out,
            "{},{:.9},{:.9},{:.3},{ve:.3},{vn:.3},{vu:.3},{:.3},{:.3},{:?},{:?},{:#x},{},{}",
            s.mono_ns,
            s.lat_deg,
            s.lon_deg,
            s.alt_ellipsoid_m,
            s.hpl_m,
            s.vpl_m,
            s.integrity,
            s.nav_mode,
            s.active_fault_reasons,
            engine.eskf.heading_known,
            engine.eskf.mount_known
        )?;
    }
    eprintln!(
        "{} events, {} refused, {} dropped",
        events.len(),
        engine.rejected_count,
        engine.reorder.dropped_count
    );
    Ok(())
}
