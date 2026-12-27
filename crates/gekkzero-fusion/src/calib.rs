//! Die-temperature bias spline `b(T_imu)`, quietness cues for standstill detection,
//! and smartphone mount-mode classifier (zero heap allocation).

use gekkzero_core::math::{Vec3, clamp};
use gekkzero_core::types::MountMode;

pub const TEMP_BINS: usize = 8; // 0°C .. 70°C (10°C spacing — covers Dubai 18°C AC to 65°C windshield!)

/// Out-of-state MEMS die-temperature bias spline updated ONLY in `Nominal` ZUPT/cruise.
#[derive(Clone, Copy, Debug)]
pub struct ThermalBiasSpline {
    accel_bins: [Vec3; TEMP_BINS],
    gyro_bins: [Vec3; TEMP_BINS],
    counts: [u32; TEMP_BINS],
}

impl Default for ThermalBiasSpline {
    fn default() -> Self {
        Self::new()
    }
}

impl ThermalBiasSpline {
    pub const fn new() -> Self {
        Self {
            accel_bins: [Vec3::ZERO; TEMP_BINS],
            gyro_bins: [Vec3::ZERO; TEMP_BINS],
            counts: [0; TEMP_BINS],
        }
    }

    #[inline]
    fn temp_to_pos(temp_c: f32) -> f64 {
        clamp((temp_c as f64) / 10.0, 0.0, (TEMP_BINS - 1) as f64)
    }

    pub fn observe(&mut self, temp_c: f32, ba_resid: Vec3, bg_resid: Vec3) {
        if !temp_c.is_finite()
            || !ba_resid.x.is_finite()
            || !ba_resid.y.is_finite()
            || !ba_resid.z.is_finite()
            || !bg_resid.x.is_finite()
            || !bg_resid.y.is_finite()
            || !bg_resid.z.is_finite()
        {
            return;
        }
        let idx = (Self::temp_to_pos(temp_c) + 0.5) as usize;
        let idx = idx.min(TEMP_BINS - 1);
        let c = self.counts[idx];
        let alpha = if c == 0 {
            1.0
        } else if c < 10 {
            0.2
        } else {
            0.02
        };
        self.accel_bins[idx] = self.accel_bins[idx] * (1.0 - alpha) + ba_resid * alpha;
        self.gyro_bins[idx] = self.gyro_bins[idx] * (1.0 - alpha) + bg_resid * alpha;
        self.counts[idx] = c.saturating_add(1);
    }

    /// Linearly interpolate `(tco_ba, tco_bg)` for current die temperature `T_imu`.
    pub fn lookup(&self, temp_c: f32) -> (Vec3, Vec3) {
        if !temp_c.is_finite() {
            return (Vec3::ZERO, Vec3::ZERO);
        }
        let pos = Self::temp_to_pos(temp_c);
        let i0 = pos as usize;
        let i1 = (i0 + 1).min(TEMP_BINS - 1);
        let f = pos - (i0 as f64);
        if self.counts[i0] == 0 && self.counts[i1] == 0 {
            // Extrapolate from nearest populated bin (never cliff-drop to ZERO on empty bins!).
            let mut best_dist = usize::MAX;
            let mut best_idx: Option<usize> = None;
            let target = (pos + 0.5) as usize;
            for (k, &c) in self.counts.iter().enumerate() {
                if c > 0 {
                    let d = k.abs_diff(target);
                    if d < best_dist {
                        best_dist = d;
                        best_idx = Some(k);
                    }
                }
            }
            return match best_idx {
                Some(k) => (self.accel_bins[k], self.gyro_bins[k]),
                None => (Vec3::ZERO, Vec3::ZERO),
            };
        }
        if self.counts[i1] == 0 {
            return (self.accel_bins[i0], self.gyro_bins[i0]);
        }
        if self.counts[i0] == 0 {
            return (self.accel_bins[i1], self.gyro_bins[i1]);
        }
        let ba = self.accel_bins[i0] * (1.0 - f) + self.accel_bins[i1] * f;
        let bg = self.gyro_bins[i0] * (1.0 - f) + self.gyro_bins[i1] * f;
        (ba, bg)
    }
}

/// What to subtract from raw IMU samples, and how sure that is.
#[derive(Clone, Copy, Debug)]
pub struct ImuBias {
    pub accel: Vec3,
    pub gyro: Vec3,
    pub gyro_std: f64,
}

/// The specific force and the turn rate of a standing car sway by less than this (1σ, m/s² and rad/s)
/// within a second. A car that creeps in a queue sways more, even while the length of the force hardly
/// changes.
const MAX_SWAY_MPS2: f64 = 0.04;
const MAX_SWAY_RAD_S: f64 = 0.0025;
const SWAY_SAMPLES: usize = 10;
const SWAY_SPACING_S: f64 = 0.1;
/// No car turns faster than this (rad/s) for a quarter of a second. A pothole shakes the phone by more,
/// but only for an instant.
const MAX_CAR_TURN_RATE: f64 = 0.9;

/// Multi-cue quietness & mount-mode detector (rejects AC/engine idle hum).
#[derive(Clone, Copy, Debug)]
pub struct MotionCueDetector {
    lp_accel: Vec3,
    lp_gyro: Vec3,
    lp_accel_norm_mean: f64,
    lp_accel_norm_var: f64,
    hp_accel_energy: f64,
    /// `lp_accel` and `lp_gyro` over the last second: a ring, the number of entries ever made, and the
    /// time since the last one.
    recent: [[Vec3; 2]; SWAY_SAMPLES],
    recorded: usize,
    since_recorded_s: f64,
    sways: bool,
    quiet: bool,
    pub mount_mode: MountMode,
    initialized: bool,
}

impl Default for MotionCueDetector {
    fn default() -> Self {
        Self::new()
    }
}

impl MotionCueDetector {
    pub const fn new() -> Self {
        Self {
            lp_accel: Vec3::ZERO,
            lp_gyro: Vec3::ZERO,
            lp_accel_norm_mean: 9.8,
            lp_accel_norm_var: 0.0,
            hp_accel_energy: 0.0,
            recent: [[Vec3::ZERO; 2]; SWAY_SAMPLES],
            recorded: 0,
            since_recorded_s: 0.0,
            sways: true,
            quiet: false,
            mount_mode: MountMode::RigidMount,
            initialized: false,
        }
    }

    /// Feed raw accelerometer and gyro samples and the local gravity `g_local`. Returns the
    /// roughness (variance, m²/s⁴).
    pub fn update(&mut self, a: Vec3, g: Vec3, bias: &ImuBias, g_local: f64, dt_s: f64) -> f64 {
        if !self.initialized {
            self.lp_accel = a;
            self.lp_gyro = g;
            self.lp_accel_norm_mean = (a - bias.accel).norm();
            self.initialized = true;
            return 0.0;
        }
        let alpha_lp = clamp(dt_s / 0.25, 0.01, 0.5); // ~0.6–3 Hz low-pass
        let alpha_fast = clamp(dt_s / 0.10, 0.01, 0.5); // rate-independent EMA!
        let prev_lp_a = self.lp_accel;
        self.lp_accel = prev_lp_a * (1.0 - alpha_lp) + a * alpha_lp;
        self.lp_gyro = self.lp_gyro * (1.0 - alpha_lp) + g * alpha_lp;

        let lp_norm = (self.lp_accel - bias.accel).norm();
        let diff_lp = lp_norm - self.lp_accel_norm_mean;
        self.lp_accel_norm_mean += alpha_lp * diff_lp;
        self.lp_accel_norm_var =
            (1.0 - alpha_lp) * self.lp_accel_norm_var + alpha_lp * diff_lp * diff_lp;

        // High-pass energy isolates engine/road vibration without corrupting standstill test
        let hp_a = a - self.lp_accel;
        self.hp_accel_energy =
            (1.0 - alpha_fast) * self.hp_accel_energy + alpha_fast * hp_a.norm_sq();

        self.since_recorded_s += dt_s;
        if self.since_recorded_s >= SWAY_SPACING_S {
            self.since_recorded_s = 0.0;
            self.recent[self.recorded % SWAY_SAMPLES] = [self.lp_accel, self.lp_gyro];
            self.recorded += 1;
            self.sways = self.recorded < SWAY_SAMPLES
                || self.sway_var(0) >= MAX_SWAY_MPS2 * MAX_SWAY_MPS2
                || self.sway_var(1) >= MAX_SWAY_RAD_S * MAX_SWAY_RAD_S;
        }

        // Band-limited accel variance, norm close to gravity, & bias-corr gyro ≈ 0
        let grav_ok = (lp_norm - g_local).abs() < 0.35;
        let turn_rate = (self.lp_gyro - bias.gyro).norm();
        self.quiet = grav_ok
            && !self.sways
            && self.lp_accel_norm_var < 0.012
            && turn_rate < 0.015 + 3.0 * bias.gyro_std;

        // Simple mount-mode classifier (protects NHC during handheld pickup!)
        self.mount_mode = if turn_rate > MAX_CAR_TURN_RATE {
            MountMode::HandheldDetached
        } else if self.hp_accel_energy > 4.0 {
            MountMode::VibratingMount
        } else {
            MountMode::RigidMount
        };

        self.hp_accel_energy
    }

    /// Variance over the last second of the smoothed specific force (0) or turn rate (1).
    fn sway_var(&self, sensor: usize) -> f64 {
        let share = 1.0 / SWAY_SAMPLES as f64;
        let readings = self.recent.iter().map(|r| r[sensor]);
        let mean = readings
            .clone()
            .fold(Vec3::ZERO, |sum, x| sum + x)
            .scale(share);
        share * readings.map(|x| (x - mean).norm_sq()).sum::<f64>()
    }

    /// Whether the phone could be in a standing car. A smoothly rolling car is as quiet.
    pub fn is_quiet(&self) -> bool {
        self.quiet
    }

    pub fn smooth_accel(&self) -> Vec3 {
        self.lp_accel
    }

    pub fn smooth_gyro(&self) -> Vec3 {
        self.lp_gyro
    }
}

/// Tells the time between two IMU samples. The sensor takes them at even intervals, but some hosts
/// stamp them on arrival, up to 30 ms late. By such stamps a rattling phone would turn by degrees.
#[derive(Clone, Copy, Debug)]
pub struct SampleClock {
    period_s: f64,
    /// Number of intervals behind `period_s`.
    samples: u32,
    /// The last stamp minus the time told so far.
    behind_s: f64,
}

impl SampleClock {
    const MAX_SAMPLES: u32 = 200;
    /// Share of the difference to the stamps that each sample makes up for.
    const CATCH_UP: f64 = 0.05;
    const MAX_ERROR_S: f64 = 0.04;

    pub const fn new() -> Self {
        Self {
            period_s: 0.0,
            samples: 0,
            behind_s: 0.0,
        }
    }

    /// Time (s) since the last sample, whose stamp differs by `stamped_s`.
    pub fn tick(&mut self, stamped_s: f64) -> f64 {
        self.samples = (self.samples + 1).min(Self::MAX_SAMPLES);
        self.period_s += (stamped_s - self.period_s) / f64::from(self.samples);
        self.behind_s += stamped_s;
        let even = self.period_s + Self::CATCH_UP * (self.behind_s - self.period_s);
        let [min, max] = [-Self::MAX_ERROR_S, Self::MAX_ERROR_S].map(|e| self.behind_s + e);
        let dt_s = even.clamp(min, max).max(0.0);
        self.behind_s -= dt_s;
        dt_s
    }
}

impl Default for SampleClock {
    fn default() -> Self {
        Self::new()
    }
}

/// How much less accurate than of late a signal is. Where it fades, as at the mouth of a tunnel, ever
/// more of it comes by reflections. Those shift its velocity by more than receivers admit, but they do
/// admit that the position gets worse.
#[derive(Clone, Copy, Debug)]
pub struct SignalFade {
    /// A signal that has been poor for longer (s) is as good as it gets here.
    memory_s: f64,
    /// Best accuracy of the position (m) of late.
    best_m: Option<f64>,
}

impl SignalFade {
    pub const fn new(memory_s: f64) -> Self {
        Self {
            memory_s,
            best_m: None,
        }
    }

    /// Feed the accuracy (m) of a position, `elapsed_s` after the last one. Returns its ratio to the
    /// best of late, at least 1.
    pub fn observe(&mut self, h_acc_m: f64, elapsed_s: f64) -> f64 {
        let h_acc_m = h_acc_m.max(1.0);
        let best_m = self.best_m.map_or(h_acc_m, |best_m| {
            let forgotten = (elapsed_s / self.memory_s).min(1.0);
            (best_m + forgotten * (h_acc_m - best_m)).min(h_acc_m)
        });
        self.best_m = Some(best_m);
        h_acc_m / best_m
    }
}

/// How far the velocity of a receiver lags behind: some smooth it over a second or more. As long as
/// the car speeds up the error stays, so it must not pass for noise that averages out.
#[derive(Clone, Copy, Debug)]
pub struct VelocityDelay {
    seconds: f64,
    var: f64,
}

impl VelocityDelay {
    /// What any receiver may do (1σ).
    const PRIOR_STD: f64 = 1.0;
    const USABLE_STD: f64 = 0.5;
    const MIN_STD: f64 = 0.1;
    const MAX_S: f64 = 1.5;

    pub const fn new() -> Self {
        Self {
            seconds: 0.0,
            var: Self::PRIOR_STD * Self::PRIOR_STD,
        }
    }

    pub fn seconds(&self) -> f64 {
        self.seconds
    }

    pub fn std(&self) -> f64 {
        libm::sqrt(self.var)
    }

    pub fn rms(&self) -> f64 {
        libm::sqrt(self.seconds * self.seconds + self.var)
    }

    /// The delay to compensate for, and the 1σ of what is left. A guess from a few noisy velocities
    /// would pull the car out of every long bend, so it does not count yet.
    pub fn correction(&self) -> (f64, f64) {
        if self.var < Self::USABLE_STD * Self::USABLE_STD {
            (self.seconds, self.std())
        } else {
            (0.0, self.rms())
        }
    }

    /// `elapsed_s` later the host may be using another receiver.
    pub fn forget(&mut self, elapsed_s: f64) {
        self.var = (self.var + 1e-4 * elapsed_s).min(Self::PRIOR_STD * Self::PRIOR_STD);
    }

    /// Learn from a velocity change of which the receiver is `missing` some (m/s, variance `var` per
    /// axis) in spite of the delay assumed so far, while the acceleration changed by `change`.
    pub fn observe(&mut self, missing: Vec3, var: f64, change: Vec3) {
        let change_sq = change.x * change.x + change.y * change.y;
        if change_sq < 0.04 {
            return;
        }
        let k = self.var / (self.var + var / change_sq);
        let missing_s = (missing.x * change.x + missing.y * change.y) / change_sq;
        self.seconds += k * missing_s;
        self.seconds = self.seconds.clamp(0.0, Self::MAX_S);
        self.var = ((1.0 - k) * self.var).max(Self::MIN_STD * Self::MIN_STD);
    }
}

impl Default for VelocityDelay {
    fn default() -> Self {
        Self::new()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const DT: f64 = 0.01;
    const NO_BIAS: ImuBias = ImuBias {
        accel: Vec3::ZERO,
        gyro: Vec3::ZERO,
        gyro_std: 0.0,
    };

    /// Feed `accel` and `gyro` (over time) for `seconds`. Returns the detector and for how long (s) it
    /// was quiet at a stretch.
    fn sense(
        seconds: f64,
        accel: impl Fn(f64) -> Vec3,
        gyro: impl Fn(f64) -> Vec3,
    ) -> (MotionCueDetector, f64) {
        let mut cue = MotionCueDetector::new();
        let (mut quiet_s, mut longest_s) = (0.0, 0.0_f64);
        for k in 0..libm::round(seconds / DT) as u32 {
            let t = f64::from(k) * DT;
            // Idling engine
            let hum = 0.05 * libm::sin(240.0 * t);
            let force = accel(t) + Vec3::new(hum, hum, hum + 9.7897);
            cue.update(force, gyro(t), &NO_BIAS, 9.7897, DT);
            quiet_s = if cue.is_quiet() { quiet_s + DT } else { 0.0 };
            longest_s = longest_s.max(quiet_s);
        }
        (cue, longest_s)
    }

    /// In a queue, clutch and brakes change the direction of the specific force, but hardly its length.
    #[test]
    fn a_creeping_car_is_not_quiet() {
        let (_, quiet_s) = sense(10.0, |_| Vec3::ZERO, |_| Vec3::ZERO);
        assert!(quiet_s > 8.0, "{quiet_s}");
        for sway in [0.15, 0.4] {
            let creep = |t| Vec3::new(sway * libm::sin(3.0 * t), 0.0, 0.0);
            let (_, quiet_s) = sense(10.0, creep, |_| Vec3::ZERO);
            assert!(quiet_s < 0.5, "{sway}: {quiet_s}");
        }
        // Nor does it steer dead straight.
        let steer = |t| Vec3::new(0.0, 0.0, 0.012 * libm::sin(2.0 * t));
        let (_, quiet_s) = sense(10.0, |_| Vec3::ZERO, steer);
        assert!(quiet_s < 1.0, "{quiet_s}");
    }

    #[test]
    fn a_pothole_is_not_a_hand() {
        let turn = |rate, seconds| {
            let gyro = move |t| Vec3::new(if t > 5.0 { rate } else { 0.0 }, 0.0, 0.0);
            sense(5.0 + seconds, |_| Vec3::ZERO, gyro).0.mount_mode
        };
        assert_eq!(turn(4.0, 0.03), MountMode::RigidMount);
        assert_eq!(turn(1.5, 0.5), MountMode::HandheldDetached);
        // The tightest bend of a car
        assert_eq!(turn(0.7, 2.0), MountMode::RigidMount);
    }

    #[test]
    fn samples_are_evenly_spaced_whenever_they_arrive() {
        const PERIOD: f64 = 0.01;
        // Up to 9 ms late
        let arrival = |k: u32| {
            let share = f64::from(k.wrapping_mul(2_654_435_761) >> 20) / 4096.0;
            PERIOD * (f64::from(k) + 0.9 * share)
        };
        let mut clock = SampleClock::new();
        let mut told = arrival(0);
        for k in 1..2_000 {
            let stamped = arrival(k) - arrival(k - 1);
            let dt = clock.tick(stamped);
            told += dt;
            assert!((told - arrival(k)).abs() < 2.0 * PERIOD, "{k}: {told}");
            assert!(k < 300 || (dt - PERIOD).abs() < 0.1 * PERIOD, "{k}: {dt}");
        }
        // The sensor may change its rate.
        for _ in 0..1_000 {
            clock.tick(0.02);
        }
        assert!((clock.tick(0.02) - 0.02).abs() < 1e-4, "{clock:?}");
    }

    #[test]
    fn a_fading_signal_is_told_from_a_poor_one() {
        let mut fade = SignalFade::new(30.0);
        for _ in 0..10 {
            assert_eq!(fade.observe(2.0, 1.0), 1.0);
        }
        assert!(fade.observe(8.0, 1.0) > 3.0);
        for _ in 0..120 {
            fade.observe(8.0, 1.0);
        }
        assert!(fade.observe(8.0, 1.0) < 1.1);
        assert_eq!(fade.observe(4.0, 1.0), 1.0);
        // Nor does anyone remember the signal before a long tunnel.
        assert_eq!(fade.observe(20.0, 60.0), 1.0);
    }

    #[test]
    fn the_delay_of_a_receiver_is_learned() {
        for delay_s in [0.0, 0.7] {
            let mut delay = VelocityDelay::new();
            for k in 0..60 {
                let t = f64::from(k);
                let change = Vec3::new(2.0 * libm::sin(0.7 * t), 2.0 * libm::cos(0.4 * t), 0.0);
                let noise = Vec3::new(0.3 * libm::sin(2.1 * t), 0.3 * libm::cos(1.7 * t), 0.0);
                let missing = change.scale(delay_s - delay.seconds());
                delay.forget(1.0);
                delay.observe(missing + noise, 0.25, change);
            }
            assert!((delay.seconds() - delay_s).abs() < 0.1, "{delay:?}");
            assert!((0.09..0.2).contains(&delay.std()), "{delay:?}");
        }
    }
}
