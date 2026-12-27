//! Record bench/gsdc's JSONL, then replay the MCAP in file order. No reference positions here.
//! `cargo run --release -p gekkzero-replay --example gsdc -- EVENTS.jsonl DRIVE.mcap gsdc`

use std::io::Write;
use std::path::Path;

use gekkzero_core::types::{CapabilityTier, NavMode};
use gekkzero_replay::{read_events_jsonl, read_scenario_mcap, replay_events, write_events_mcap};

fn main() -> Result<(), Box<dyn std::error::Error>> {
    let args: Vec<_> = std::env::args_os().skip(1).collect();
    let [input, output, mode] = args.as_slice() else {
        return Err("usage: gsdc EVENTS.jsonl DRIVE.mcap gsdc|gsdc-merged".into());
    };
    let Some(name @ ("gsdc" | "gsdc-merged")) = mode.to_str() else {
        return Err("expected gsdc or gsdc-merged".into());
    };
    let path = Path::new(output);
    if path.try_exists()? {
        return Err("output already exists".into());
    }
    let events = read_events_jsonl(Path::new(input))?;
    if events.is_empty() {
        return Err("no sensor events".into());
    }
    let count = write_events_mcap(path, &events, name)?;
    let recorded = read_scenario_mcap(path)?;
    if recorded.len() != events.len()
        || events.iter().zip(&recorded).any(|(a, b)| {
            a.mono_ns() != b.mono_ns() || std::mem::discriminant(a) != std::mem::discriminant(b)
        })
    {
        return Err("event count, order or timestamps changed in MCAP".into());
    }
    drop(events);
    let replay = replay_events(&recorded, CapabilityTier::RawGnss);
    eprintln!(
        "{count} events, {} refused, {} dropped",
        replay.refused, replay.dropped
    );
    let mut out = std::io::BufWriter::new(std::io::stdout().lock());
    writeln!(out, "mono_ns,utc_ns,lat_deg,lon_deg,hpl_m,overbound")?;
    for s in replay.solutions {
        if s.nav_mode != NavMode::Initializing && s.utc_ns != 0 {
            writeln!(
                out,
                "{},{},{},{},{},{}",
                s.mono_ns, s.utc_ns, s.lat_deg, s.lon_deg, s.hpl_m, s.hpl_is_overbound
            )?;
        }
    }
    out.flush()?;
    Ok(())
}
