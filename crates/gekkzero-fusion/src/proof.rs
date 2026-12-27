//! Whether anything but its own word speaks for the position that GNSS reports.
//!
//! The longer dead reckoning has to do without GNSS, the less it can object to a position. In the end it
//! accepts any, a false one as well. Such a position is used, because it is mostly right, but it must
//! not pass for a proven one: until the signal is seen to move with the phone, the radius stays what
//! it was without it.

use gekkzero_core::math::Vec3;

/// A position this close (m) to that of dead reckoning is confirmed by it, unless that was lost (m).
const MAX_DISTANCE: f64 = 50.0;
const LOST_RADIUS: f64 = 300.0;
/// Below this speed (m/s) an agreement of velocities tells nothing. Above it they agree if they differ
/// by no more than this share.
const MIN_RIDE_SPEED: f64 = 5.0;
const MAX_RIDE_ERROR: f64 = 0.25;
/// They must agree for so long.
const MIN_RIDE_NS: u64 = 4_000_000_000;
/// Without any proof a position is taken for true after this time, and after an attack not before the
/// second one. These are ways out for a genuine signal at a place without motion, not proofs.
const PATIENCE_NS: u64 = 300_000_000_000;
const PATIENCE_AFTER_ATTACK_NS: u64 = 1_800_000_000_000;

#[derive(Clone, Copy, Debug)]
struct Unproven {
    since_ns: u64,
    radius_m: f64,
    after_attack: bool,
}

/// The velocity that dead reckoning had when the signal came back, less the velocity gained since an
/// arbitrary start.
#[derive(Clone, Copy, Debug)]
struct Ride {
    since_ns: u64,
    offset: Vec3,
}

#[derive(Clone, Copy, Debug, Default)]
pub struct PositionProof {
    unproven: Option<Unproven>,
    ride: Option<Ride>,
    /// The signal has moved like the phone since it came back.
    rides_along: bool,
    attacked_ns: Option<u64>,
    /// There was no motion data for long, so dead reckoning has no say.
    slept: bool,
}

impl PositionProof {
    pub fn note_attack(&mut self, mono_ns: u64) {
        self.attacked_ns = Some(mono_ns);
    }

    /// The motion sensors were off for long, as in a phone that sleeps. The next fix is as good as a
    /// first one, unless there was an attack.
    pub fn sleep(&mut self) {
        self.slept = true;
    }

    /// The signal is back. `velocity` is that of dead reckoning, if it knows its heading.
    pub fn signal_returns(&mut self, mono_ns: u64, velocity: Option<Vec3>, gained: Vec3) {
        self.rides_along = false;
        self.ride = velocity.map(|velocity| Ride {
            since_ns: mono_ns,
            offset: velocity - gained,
        });
    }

    /// Compare a velocity reported by GNSS with that of dead reckoning.
    pub fn compare(&mut self, mono_ns: u64, velocity: Vec3, gained: Vec3) {
        let Some(ride) = self.ride else { return };
        let error = velocity - gained - ride.offset;
        let speed = libm::hypot(velocity.x, velocity.y);
        if speed < MIN_RIDE_SPEED || libm::hypot(error.x, error.y) > MAX_RIDE_ERROR * speed {
            self.ride = None;
        } else if mono_ns.saturating_sub(ride.since_ns) >= MIN_RIDE_NS {
            self.rides_along = true;
        }
    }

    /// The signal has been seen to gain speed just like the phone.
    pub fn moves_along(&mut self) {
        self.rides_along = true;
        self.unproven = None;
    }

    /// The position of the signal replaces that of dead reckoning, `distance_m` away, whose radius was
    /// `radius_m`.
    pub fn adopt(&mut self, mono_ns: u64, distance_m: f64, radius_m: f64) {
        let after_attack = (self.attacked_ns)
            .is_some_and(|then| mono_ns.saturating_sub(then) < PATIENCE_AFTER_ATTACK_NS);
        let slept = core::mem::take(&mut self.slept) && !after_attack;
        let confirmed = slept || distance_m < MAX_DISTANCE && radius_m < LOST_RADIUS;
        if self.rides_along {
            self.prove();
        } else if let Some(unproven) = &mut self.unproven {
            unproven.radius_m = unproven.radius_m.max(radius_m);
        } else if !confirmed {
            self.unproven = Some(Unproven {
                since_ns: mono_ns,
                radius_m: radius_m.max(1.5 * distance_m),
                after_attack,
            });
        }
    }

    pub fn prove(&mut self) {
        self.unproven = None;
    }

    /// The radius (m) that still holds as long as the position is not proven.
    pub fn open_radius_m(&self, mono_ns: u64) -> Option<f64> {
        self.unproven.and_then(|unproven| {
            let patience_ns = if unproven.after_attack {
                PATIENCE_AFTER_ATTACK_NS
            } else {
                PATIENCE_NS
            };
            (mono_ns.saturating_sub(unproven.since_ns) < patience_ns).then_some(unproven.radius_m)
        })
    }
}
