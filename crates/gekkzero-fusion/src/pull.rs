//! Detection of a slow pull.
//!
//! A signal that starts to drift off at 2 m/s takes the filter along within ten seconds, because the
//! filter blames its own tilt. After that nothing contradicts the signal any more. But two things give
//! it away: its velocity changed at once although the phone felt nothing, and a filter that has seen no
//! GNSS since before that moment stays behind, by the same speed for as long as the pull goes on.

use gekkzero_core::eskf::{EskfConfig, FejEskf};
use gekkzero_core::math::{Mat3, Vec3};

/// Fixes that come faster are left out.
const SPACING_NS: u64 = 900_000_000;
/// Fixes further apart cannot tell a step from a drift.
const MAX_PAUSE_NS: u64 = 3_000_000_000;
/// The step lies between so many fixes before and after it.
const BEFORE: usize = 4;
const AFTER: usize = 3;
/// A step counts from this size on (m/s) ...
const MIN_STEP: f64 = 1.2;
/// ... if it is so many times larger than the receiver's own accuracy, and than the change of speed
/// that the phone did feel: delays and a wrong heading turn part of that into a step.
const MIN_STEP_BY_STD: f64 = 1.5;
const MIN_STEP_BY_FELT: f64 = 0.6;
/// Scatter (m/s) of the fixes before a step, and of those after it as a share of the step.
const MAX_SCATTER_BEFORE: f64 = 0.35;
const MAX_SCATTER_AFTER: f64 = 0.5;
/// For so long the signal must run away before it is accused.
const PROOF_NS: u64 = 25_000_000_000;
/// While it does, its excess speed along and across the step stays within these shares of the step.
const ALONG: [f64; 2] = [0.4, 1.5];
const ACROSS: f64 = 0.8;
/// The excess speed is averaged over this time (s).
const MEAN_S: f64 = 3.0;
/// How often the reference is renewed while there is no suspicion.
const RENEWAL_NS: u64 = 8_000_000_000;
/// After this time it is renewed in any case, unless a pull is being proven.
const MAX_AGE_NS: u64 = 24_000_000_000;
/// An older one, while the filter itself is in doubt, opens no new case.
const LAST_AGE_NS: u64 = 60_000_000_000;

/// Speeds (m/s) of GNSS that mean a stop and a drive.
const STOP_AND_GO: [f64; 2] = [0.5, 4.0];
/// Who gains speed feels at least this share of it.
const MIN_FELT_SHARE: f64 = 0.5;
/// For so long since the last stop the phone can tell what it has gained.
const MAX_START_NS: u64 = 40_000_000_000;
/// So many fixes in a row must report a speed that was not felt.
const MIN_UNFELT: u8 = 3;

/// What a fix says about the horizontal velocity.
#[derive(Clone, Copy, Debug, Default)]
struct Sample {
    mono_ns: u64,
    /// GNSS velocity less the velocity that the phone has felt, and that.
    drift: Vec3,
    gained: Vec3,
    std: f64,
}

#[derive(Clone, Copy, Debug)]
struct Case {
    since_ns: u64,
    last_ns: u64,
    direction: Vec3,
    step: f64,
    /// Lead of the signal over the reference when the case was opened (m).
    lead: Vec3,
    /// Excess speed of the signal, averaged, and the same before the last fix.
    excess: Vec3,
    previous_excess: Vec3,
    proven: bool,
    retrial: Option<Retrial>,
}

/// The signal has jumped, and its next fixes decide whether it still pulls.
#[derive(Clone, Copy, Debug)]
struct Retrial {
    /// Averaged excess speed before the jump.
    before: Vec3,
    /// Sum of the excess speeds since, and their number.
    sum: Vec3,
    fixes: usize,
}

impl Case {
    fn holds(&self, excess: Vec3) -> bool {
        let along = (excess.x * self.direction.x + excess.y * self.direction.y) / self.step;
        let across = (excess.y * self.direction.x - excess.x * self.direction.y) / self.step;
        (ALONG[0]..ALONG[1]).contains(&along) && across.abs() < ACROSS
    }

    /// Whether the signal has taken back its step. This does not depend on how far the reference itself
    /// has drifted since.
    fn is_taken_back(&self, before: Vec3, after: Vec3) -> bool {
        let change = after - before;
        let along = (change.x * self.direction.x + change.y * self.direction.y) / self.step;
        1.0 + along < ALONG[0]
    }
}

/// Where the signal stands relative to a filter that does not follow it.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Pull {
    None,
    /// It has just been found to pull away.
    Found,
    /// It was found before and still pulls.
    GoesOn,
}

#[derive(Clone, Debug)]
pub struct PullWatch {
    /// The filter as it was before any present suspicion, moved on without GNSS.
    pub reference: FejEskf,
    synced_ns: Option<u64>,
    /// Oldest first.
    recent: [Sample; BEFORE + AFTER],
    len: usize,
    case: Option<Case>,
    /// Velocity that the phone has felt since an arbitrary start, as the reference sees it.
    felt: Vec3,
    /// Fixes in a row whose speed the phone did not feel.
    unfelt: u8,
}

impl PullWatch {
    pub fn new(cfg: EskfConfig) -> Self {
        Self {
            reference: FejEskf::new(cfg),
            synced_ns: None,
            recent: [Sample::default(); BEFORE + AFTER],
            len: 0,
            case: None,
            felt: Vec3::ZERO,
            unfelt: 0,
        }
    }

    fn is_active(&self) -> bool {
        self.synced_ns.is_some()
    }

    /// The reference, if it has to be moved on.
    pub fn reference(&mut self) -> Option<&mut FejEskf> {
        self.is_active().then_some(&mut self.reference)
    }

    pub fn stop(&mut self) {
        self.synced_ns = None;
        self.len = 0;
        self.case = None;
        self.unfelt = 0;
    }

    /// The phone has felt a gain of velocity, as the reference sees it.
    pub fn feel(&mut self, gained: Vec3) {
        self.felt = self.felt + gained;
    }

    /// Before the heading is known, only the size of a change of speed can be compared. That exposes a
    /// signal that drives off while the phone stands.
    pub fn observe_start(&mut self, mono_ns: u64, speed: f64, eskf: &FejEskf) -> Pull {
        let [stop, go] = STOP_AND_GO;
        let found = self.unfelt >= MIN_UNFELT;
        if speed < stop && !found {
            self.reference = eskf.clone();
            self.synced_ns = Some(mono_ns);
            self.felt = Vec3::ZERO;
        }
        let Some(since_ns) = self.synced_ns else {
            return Pull::None;
        };
        let felt = libm::hypot(self.felt.x, self.felt.y);
        let in_time = mono_ns.saturating_sub(since_ns) < MAX_START_NS;
        if found && speed > go {
            return Pull::GoesOn;
        }
        if !in_time || speed < go || felt > MIN_FELT_SHARE * speed {
            if !in_time || found {
                self.stop();
            }
            self.unfelt = 0;
            return Pull::None;
        }
        self.unfelt += 1;
        if self.unfelt == MIN_UNFELT {
            Pull::Found
        } else {
            Pull::None
        }
    }

    /// The signal has just jumped to another track. That the old one ran away says nothing about the new
    /// one, which stays accused only if it runs away by itself.
    pub fn judge_afresh(&mut self) {
        match &mut self.case {
            Some(case) if case.proven => {
                case.retrial = Some(Retrial {
                    before: case.previous_excess,
                    sum: Vec3::ZERO,
                    fixes: 0,
                });
            }
            Some(_) => {}
            None => self.forget_step(),
        }
    }

    /// Only the last fix can be the start of another step.
    fn forget_step(&mut self) {
        if let Some(last) = self.len.checked_sub(1) {
            self.recent.swap(0, last);
            self.len = 1;
        }
    }

    pub fn change_frame(&mut self, to_new_frame: impl Fn(Vec3) -> Vec3, rot: Mat3) {
        if self.is_active() {
            let p = to_new_frame(self.reference.p);
            self.reference.change_frame(p, rot);
        }
        // The frames differ by arc minutes, too little for a lead of some ten metres to notice.
    }

    /// Follow the signal to the next fix, which says `pos` and `vel` with the 1σ `std` per axis.
    pub fn observe(&mut self, mono_ns: u64, pos: Vec3, vel: Vec3, std: f64) -> Pull {
        let Some(last_ns) = self.len.checked_sub(1).map(|k| self.recent[k].mono_ns) else {
            self.push(mono_ns, vel, std);
            return Pull::None;
        };
        let pause_ns = mono_ns.saturating_sub(last_ns);
        if pause_ns < SPACING_NS {
            return match self.case {
                Some(case) if case.proven && case.retrial.is_none() => Pull::GoesOn,
                _ => Pull::None,
            };
        }
        if pause_ns > MAX_PAUSE_NS {
            self.stop();
        }
        self.push(mono_ns, vel, std);
        if !self.is_active() {
            return Pull::None;
        }
        let excess = vel - self.reference.v;
        let excess = Vec3::new(excess.x, excess.y, 0.0);
        let lead = pos - self.reference.p;
        if let Some(case) = &mut self.case {
            let dt = mono_ns.saturating_sub(case.last_ns) as f64 * 1e-9;
            case.last_ns = mono_ns;
            if let Some(mut retrial) = case.retrial.take() {
                retrial.sum = retrial.sum + excess;
                retrial.fixes += 1;
                if retrial.fixes < AFTER {
                    case.retrial = Some(retrial);
                    return Pull::None;
                }
                case.excess = retrial.sum.scale(1.0 / AFTER as f64);
                case.previous_excess = case.excess;
                if case.holds(case.excess) && !case.is_taken_back(retrial.before, case.excess) {
                    return Pull::GoesOn;
                }
                // The way back is no step away from the truth, wherever the reference has drifted.
                self.case = None;
                self.forget_step();
                return Pull::None;
            }
            case.previous_excess = case.excess;
            case.excess = case.excess + (excess - case.excess).scale((dt / MEAN_S).min(1.0));
            let age_ns = mono_ns.saturating_sub(case.since_ns);
            if !case.holds(case.excess) {
                self.case = None;
            } else if case.proven {
                return Pull::GoesOn;
            } else if age_ns >= PROOF_NS {
                let mean = (lead - case.lead).scale(1.0 / (age_ns as f64 * 1e-9));
                if case.holds(mean) {
                    case.proven = true;
                    return Pull::Found;
                }
                self.case = None;
            }
        } else if (self.synced_ns).is_some_and(|then| mono_ns.saturating_sub(then) > LAST_AGE_NS) {
            self.stop();
        } else if let Some((direction, step)) = self.step() {
            let case = Case {
                since_ns: mono_ns,
                last_ns: mono_ns,
                direction,
                step,
                lead,
                excess: direction.scale(step),
                previous_excess: direction.scale(step),
                proven: false,
                retrial: None,
            };
            // The step must lead away from the reference, not back to it.
            if case.holds(excess) {
                self.case = Some(case);
            }
        }
        Pull::None
    }

    fn push(&mut self, mono_ns: u64, vel: Vec3, std: f64) {
        if self.len == self.recent.len() {
            self.recent.rotate_left(1);
            self.len -= 1;
        }
        self.recent[self.len] = Sample {
            mono_ns,
            drift: Vec3::new(vel.x - self.felt.x, vel.y - self.felt.y, 0.0),
            gained: Vec3::new(self.felt.x, self.felt.y, 0.0),
            std,
        };
        self.len += 1;
    }

    /// Direction and size of a change of velocity that the phone did not feel.
    fn step(&self) -> Option<(Vec3, f64)> {
        if self.len < self.recent.len() {
            return None;
        }
        let (before, after) = self.recent.split_at(BEFORE);
        let (mean0, scatter0) = mean_and_scatter(before);
        let (mean1, scatter1) = mean_and_scatter(after);
        let change = mean1 - mean0;
        let step = change.norm();
        let felt = (self.recent.iter())
            .flat_map(|a| self.recent.iter().map(|b| (a.gained - b.gained).norm()))
            .fold(0.0, f64::max);
        let std = self.recent.iter().map(|s| s.std).fold(0.0, f64::max);
        (step
            > MIN_STEP
                .max(MIN_STEP_BY_STD * std)
                .max(MIN_STEP_BY_FELT * felt)
            && scatter0 < MAX_SCATTER_BEFORE
            && scatter1 < MAX_SCATTER_AFTER * step)
            .then(|| (change.scale(1.0 / step), step))
    }

    /// Take a new reference from the filter, unless a step may just be under way.
    pub fn renew(&mut self, mono_ns: u64, eskf: &FejEskf) {
        let age_ns = self
            .synced_ns
            .map_or(u64::MAX, |then| mono_ns.saturating_sub(then));
        let due = age_ns >= MAX_AGE_NS || age_ns >= RENEWAL_NS && self.is_quiet();
        if due && self.case.is_none() {
            self.reference = eskf.clone();
            self.synced_ns = Some(mono_ns);
        }
    }

    fn is_quiet(&self) -> bool {
        let known = &self.recent[..self.len];
        let Some((last, before)) = known.split_last() else {
            return true;
        };
        (before.iter()).all(|s| (last.drift - s.drift).norm() < 0.5 * MIN_STEP)
    }
}

/// Mean of the drift and the largest deviation from it.
fn mean_and_scatter(samples: &[Sample]) -> (Vec3, f64) {
    let sum = samples.iter().fold(Vec3::ZERO, |sum, s| sum + s.drift);
    let mean = sum.scale(1.0 / samples.len() as f64);
    let scatter = (samples.iter()).map(|s| (s.drift - mean).norm());
    (mean, scatter.fold(0.0, f64::max))
}
