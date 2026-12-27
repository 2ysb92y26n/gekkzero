//! Single-owner zero-allocation `GekkZeroEngine` integrating FEJ-ESKF, baro tracker,
//! thermal spline, mount classifier, jitter buffer, and Layers 0–6 anti-spoof Trust FSM.

use gekkzero_anti_spoof::{
    AccusedTrack, AntiSpoofConfig, DetectorEvidence, LayerState, RecoveryConfig, TrackPoint,
    TrustFsm,
};
use gekkzero_core::eskf::{EskfConfig, FejEskf, ShadowPropagator, max_horizontal_std};
use gekkzero_core::integrity::Chi2Alpha;
use gekkzero_core::integrity::chi2_threshold;
use gekkzero_core::math::{
    EnuOrigin, G_STD, Mat3, Quat, Vec3, approx_geoid_undulation_m, wrap_pi,
    yaw_enu_to_bearing_true_deg,
};
use gekkzero_core::types::{
    BaroSample, CapabilityTier, CoarseAnchor, GnssFix, ImuSample, IntegrityState, MagSample,
    MountMode, NavMode, PositionSolution, RawGnssSummary, SensorEvent, SpeedSample, ThermalState,
    context_flags, fault_reasons, observability,
};
use gekkzero_graph::{
    GraphMatcher, MAX_S2_LEVEL, MIN_S2_LEVEL, MatchEstimate, TileHeaderV2, TileView,
    lat_lon_to_s2_hilbert,
};

use crate::align::{FrameStd, HeadingAligner};
use crate::baro::BaroTracker;
use crate::calib::{
    ImuBias, MotionCueDetector, SampleClock, SignalFade, ThermalBiasSpline, VelocityDelay,
};
use crate::history::{Gain, MotionHistory};
use crate::proof::PositionProof;
use crate::pull::{Pull, PullWatch};
use crate::reorder::ReorderQueue;
use crate::rest::{AGREEING_SPEED, RestDetector, Verdict};

/// Events stamped further than this ahead of `now` come from a wrong clock.
const MAX_FUTURE_SKEW_NS: u64 = 1_000_000_000;
/// Without IMU samples for longer than this, the motion in between is unknown.
const MAX_IMU_GAP_NS: u64 = 500_000_000;
/// Older fixes are leftovers, such as Android's last known location.
const MAX_FIX_AGE_NS: u64 = 10_000_000_000;
/// Below this speed (m/s) a car may be reversing, and GNSS does not tell its course well.
const MIN_COURSE_SPEED: f64 = 5.0;
/// The car may seem to move sideways by this much (rad) before its mounting is in doubt.
const MAX_YAW_ERROR: f64 = 0.26;
/// From this speed (m/s) on a bend can be felt, to this accuracy (m/s²).
const MIN_BEND_SPEED: f64 = 3.0;
const MAX_SIDEWAYS_ERROR_MPS2: f64 = 1.2;
/// So many fixes in a row must show a car that moves sideways before its mounting is dropped.
const MAX_SIDEWAYS_FIXES: u8 = 3;
/// Without GNSS for longer than this, levelling needs another reference. A new one every
/// `HABIT_WINDOW_S` assumes that a car's mean acceleration (m/s², 1σ) stays this small.
const MAX_LEVEL_AGE_NS: u64 = 3_000_000_000;
const HABIT_WINDOW_S: f64 = 4.0;
const HABITUAL_ACCEL_MPS2: f64 = 1.5;
/// GNSS speed (m/s) that a standing car may show.
const MAX_SPEED_ERROR_AT_REST: f64 = 0.8;
/// GNSS that has been trusted for so long gave dead reckoning a sound start. Before that, the first
/// fixes may have been the wrong ones, and what contradicts them gets a chance after a while.
const PROOF_NS: u64 = 30_000_000_000;
const MAX_REJECTION_NS: u64 = 300_000_000_000;
/// What it takes to blame the heading instead of a rejected signal: the motion must show for so long
/// that it is wrong by at least so much (rad), and know that to this accuracy (rad, 1σ).
const MIN_REFUTATION_NS: u64 = 10_000_000_000;
const MIN_HEADING_ERROR: f64 = 0.1;
const MAX_REFUTATION_STD: f64 = 0.1;
/// The course of a true signal follows the turns of the phone to within this angle (rad).
const MAX_TURN_ERROR: f64 = 0.35;
/// After a longer pause than this GNSS has not been contradicted all along, but absent.
const MAX_FIX_PAUSE_NS: u64 = 10_000_000_000;
/// No vehicle on the ground moves faster (m/s).
const MAX_SPEED: f64 = 100.0;
/// What is faster (m/s), or climbs more steeply at more than 60 m/s, is not a train but an aircraft.
const MAX_TRAIN_SPEED: f64 = 110.0;
const MAX_TRAIN_GRADE: f64 = 0.05;
/// Position uncertainty (m) once dead reckoning is lost.
const LOST_STD_M: f64 = 1_000.0;
/// The same once the filter has diverged: it may be anywhere.
const DIVERGED_STD_M: f32 = 1e6;
/// The local tangent plane follows the vehicle once it is this far from the plane's origin.
const RECENTRE_M: f64 = 1_000.0;
/// Assumed when a host reports an accuracy as unavailable. The accuracy of the position, if there is
/// one, also tells how good the velocity is.
const UNKNOWN_POS_ACC_M: f32 = 50.0;
const UNKNOWN_SPEED_ACC_MPS: f32 = 2.0;
const SPEED_ACC_PER_POS_ACC: f32 = 0.2;
const MIN_SPEED_ACC_MPS: f32 = 0.5;
/// The velocity errors of a receiver last for some seconds.
const VELOCITY_ERROR_S: f64 = 3.0;

/// Climbs by GNSS and by barometer are compared over one to two such intervals.
const HEIGHT_PAIR_NS: u64 = 60_000_000_000;
/// What speaks against the velocity of a signal.
const VELOCITY_REASONS: u64 = fault_reasons::NIS_VEL_GATE
    | fault_reasons::SHADOW_CUSUM_RAMP
    | fault_reasons::ZUPT_GNSS_CONFLICT;
/// Relative error (1σ) of a climb by barometer when the outside temperature is a guess.
const BARO_SCALE_ERROR: f64 = 0.05;
/// The height of GNSS stays wrong for minutes, and by more than receivers admit.
const HEIGHT_ERROR_SCALE: f64 = 1.5;

/// Heights of a trusted fix and of the barometer at the same time.
#[derive(Clone, Copy, Debug)]
struct HeightPair {
    mono_ns: u64,
    gnss_h: f64,
    gnss_var: f64,
    baro_h: f64,
}

/// Settings of a [`GekkZeroEngine`]. The defaults suit a phone in a car that has raw GNSS data.
#[derive(Clone, Copy, Debug)]
pub struct EngineConfig {
    /// [`CapabilityTier::RawGnss`] by default. Set [`CapabilityTier::PvtOnly`] if the host pushes no
    /// [`RawGnssSummary`]: the default would then claim smaller protection levels than it can support.
    pub capability_tier: CapabilityTier,
    /// `step` waits this long (60 ms by default) for samples that arrive out of order.
    pub reorder_window_ns: u64,
    /// Noise and geometry of the filter.
    pub eskf: EskfConfig,
    /// Limits of the GNSS checks.
    pub anti_spoof: AntiSpoofConfig,
    /// How long a returning signal has to prove itself.
    pub recovery: RecoveryConfig,
    /// Longest life (s) of the references without GNSS that a slow pull is compared with.
    pub shadow_max_window_s: f64,
    /// Rotation from the phone's to the car's axes (forward, left, up) if the device is fixed in
    /// the car. `None` finds it while driving, and again after the phone was moved.
    pub mount: Option<Quat>,
    /// Only reported in `observability_mask`.
    pub has_raw_baro: bool,
    /// Only reported in `observability_mask`.
    pub has_die_temp: bool,
    /// Only reported in `observability_mask`. Also set by the first vehicle speed.
    pub has_wheel_odo: bool,
    /// Lets `apply_map_match_tile` and `apply_map_match_archive` correct the filter without GNSS.
    pub has_map_graph: bool,
}

impl Default for EngineConfig {
    fn default() -> Self {
        Self {
            capability_tier: CapabilityTier::RawGnss,
            reorder_window_ns: 60_000_000, // 60 ms
            eskf: EskfConfig::default(),
            anti_spoof: AntiSpoofConfig::default(),
            recovery: RecoveryConfig::default(),
            shadow_max_window_s: 12.0, // Capped <= 15 s (RFC §5.2 M3!)
            mount: None,
            has_raw_baro: true,
            has_die_temp: true,
            has_wheel_odo: false,
            has_map_graph: false,
        }
    }
}

/// Complete single-owner positioning engine (`#![no_std]`, zero heap allocation).
///
/// Push samples with [`push_event`](Self::push_event) as they arrive and call [`step`](Self::step) at the
/// output rate. It takes about 50 kB, so think about where to keep it on a small stack.
///
/// The public fields are the parts of the engine, for tests and research. They may change with any minor
/// version, and changing them while the engine runs can break its integrity checks.
pub struct GekkZeroEngine {
    pub cfg: EngineConfig,
    pub eskf: FejEskf,
    pub shadow: ShadowPropagator,
    /// Takes over from `shadow`. Started half a window later, so a deception that begins just before
    /// the change still meets a reference from before.
    next_shadow: ShadowPropagator,
    /// Watches for slow pulls with a second filter that sees no GNSS.
    pull_watch: PullWatch,
    pub anti_spoof: LayerState,
    pub fsm: TrustFsm,
    pub reorder: ReorderQueue,
    pub baro: BaroTracker,
    pub thermal_spline: ThermalBiasSpline,
    pub motion_cue: MotionCueDetector,
    pub rest: RestDetector,
    pub map_matcher: GraphMatcher,
    last_map_match: Option<MatchEstimate>,
    last_map_match_ns: u64,
    origin: Option<EnuOrigin>,
    /// Epoch of the filter state: the last IMU sample, or the end of a bridged gap.
    state_ns: u64,
    last_advance_ns: u64,
    history: MotionHistory,
    aligner: HeadingAligner,
    /// Position (ENU) and gain at the last fix, for hosts that report no velocity.
    last_fix: Option<(Vec3, Gain)>,
    /// Velocity (ENU) and gain at the last fix, for levelling.
    last_velocity: Option<(Vec3, Gain)>,
    /// Gain when the phone was last levelled without GNSS.
    last_level: Option<(Vec3, Gain)>,
    last_handled_ns: u64,
    sideways_fixes: u8,
    /// The vehicle is an aircraft that has not been slow since it took off.
    flies: bool,
    last_gnss_ns: u64,
    velocity_delay: VelocityDelay,
    /// Tells the filter how far to trust the velocity of a fading signal.
    signal_fade: SignalFade,
    /// Once a velocity disagrees, keep the fade penalty until integrity returns to Nominal.
    multipath_velocity_disputed: bool,
    /// Tells for how long such a velocity may be off before that looks like an attack.
    patience: SignalFade,
    /// Error (m, 1σ, per horizontal axis and vertical) that the fixes behind the present position
    /// had in common. Atmosphere and reflections change over minutes, so no averaging removes it.
    common_error: [f64; 2],
    /// Since when GNSS has been arriving without being trusted.
    rejected_since_ns: Option<u64>,
    /// Dead reckoning gave way to a signal it had contradicted, and nothing told which was wrong.
    restarted_in_doubt: bool,
    /// For how long it has been trusted since the last start.
    trusted_ns: u64,
    /// Since when the rejected signal has been showing that the heading is wrong.
    refuted_since_ns: Option<u64>,
    /// Course of the rejected signal, relative to the heading.
    rejected_course: Option<f64>,
    /// `(mono_ns, utc_ns)` of the last trusted fix.
    utc_anchor: Option<(u64, u64)>,
    sample_clock: SampleClock,
    last_gyro: Vec3,
    /// Dead reckoning started before the first IMU sample, so nothing has shown which way is up.
    needs_level: bool,
    last_baro_rel_h: Option<(u64, f64)>, // (mono_ns, rel_h)
    /// Heights to compare with: the pair in use and the next one, half as old.
    height_pairs: Option<[HeightPair; 2]>,
    last_constraint_ns: u64,
    pending_raw_ev: Option<(u64, DetectorEvidence)>,
    track: AccusedTrack,
    proof: PositionProof,
    pending_continuity_break: bool,
    recovery_prev_pair: Option<(u64, Vec3, Vec3)>, // (mono_ns, meas_enu, eskf_p_post_vel)
    recovery_start: Option<(Vec3, f64)>,           // (meas_enu, h_sig)
    recovery_accum_ins_xy: [f64; 2],
    last_anchor: Option<CoarseAnchor>,
    last_solution: PositionSolution,
    thermal_state: ThermalState,
    context_flags: u16,
    last_spoof_score: f32,
    /// Events refused by [`GekkZeroEngine::push_event`].
    pub rejected_count: u64,
}

impl GekkZeroEngine {
    /// An engine without a position. The first plausible fix gives it one.
    pub fn new(cfg: EngineConfig) -> Self {
        Self {
            cfg,
            eskf: FejEskf::new(cfg.eskf),
            shadow: ShadowPropagator::new(cfg.shadow_max_window_s),
            next_shadow: ShadowPropagator::new(cfg.shadow_max_window_s),
            pull_watch: PullWatch::new(cfg.eskf),
            anti_spoof: LayerState::new(cfg.anti_spoof),
            fsm: TrustFsm::new(cfg.recovery),
            reorder: ReorderQueue::new(),
            baro: BaroTracker::new(cfg.eskf.lat_deg),
            thermal_spline: ThermalBiasSpline::new(),
            motion_cue: MotionCueDetector::new(),
            rest: RestDetector::new(),
            map_matcher: GraphMatcher::new(),
            last_map_match: None,
            last_map_match_ns: 0,
            origin: None,
            state_ns: 0,
            last_advance_ns: 0,
            history: MotionHistory::new(0),
            aligner: HeadingAligner::new(),
            last_fix: None,
            last_velocity: None,
            last_level: None,
            last_handled_ns: 0,
            sideways_fixes: 0,
            flies: false,
            last_gnss_ns: 0,
            velocity_delay: VelocityDelay::new(),
            signal_fade: SignalFade::new(30.0),
            multipath_velocity_disputed: false,
            patience: SignalFade::new(20.0),
            common_error: [0.0; 2],
            rejected_since_ns: None,
            restarted_in_doubt: false,
            trusted_ns: 0,
            refuted_since_ns: None,
            rejected_course: None,
            utc_anchor: None,
            sample_clock: SampleClock::new(),
            last_gyro: Vec3::ZERO,
            needs_level: false,
            last_baro_rel_h: None,
            height_pairs: None,
            last_constraint_ns: 0,
            pending_raw_ev: None,
            track: AccusedTrack::new(),
            proof: PositionProof::default(),
            pending_continuity_break: false,
            recovery_prev_pair: None,
            recovery_start: None,
            recovery_accum_ins_xy: [0.0; 2],
            last_anchor: None,
            last_solution: PositionSolution::default(),
            thermal_state: ThermalState::Nominal,
            context_flags: 0,
            last_spoof_score: 0.0,
            rejected_count: 0,
        }
    }

    /// Tell the engine how hot the device is. It only sets `THERMAL_SHEDDING` in `context_flags`.
    pub fn set_thermal_state(&mut self, state: ThermalState) {
        self.thermal_state = state;
        if matches!(state, ThermalState::Serious | ThermalState::Critical) {
            self.context_flags |= context_flags::THERMAL_SHEDDING;
        } else {
            self.context_flags &= !context_flags::THERMAL_SHEDDING;
        }
    }

    /// Call with `true` while the vehicle itself is carried (ferry, car train, tow truck): there the
    /// phone feels a car that stands, while GNSS sees it move. Keep it on all the time on a drone or a
    /// boat, which do not move the way they point.
    pub fn set_transit_ambiguity(&mut self, active: bool) {
        if active {
            self.context_flags |= context_flags::TRANSIT_AMBIGUITY;
        } else {
            self.context_flags &= !context_flags::TRANSIT_AMBIGUITY;
        }
    }

    /// Push any sensor event into the bounded monotonic reorder buffer.
    ///
    /// Returns `false` (and counts it in `rejected_count`) if the event carries non-finite or
    /// impossible values: a single one would turn the filter state into NaN for good.
    #[inline]
    pub fn push_event(&mut self, ev: SensorEvent) -> bool {
        if !ev.is_plausible() {
            self.rejected_count = self.rejected_count.saturating_add(1);
            return false;
        }
        self.reorder.push(ev);
        true
    }

    /// Process buffered events stamped at or before `cutoff_ns` without building a solution.
    pub fn drain_until(&mut self, cutoff_ns: u64) {
        while let Some(ev) = self.reorder.pop_ready(cutoff_ns) {
            self.process_event(ev);
            if self.eskf.initialized && !self.eskf.is_sane() {
                self.give_up_state();
            }
        }
    }

    /// Drain all events up to `now_mono_ns - reorder_window_ns` and emit updated solution.
    ///
    /// Events stamped more than 1 s after `now_mono_ns` are discarded. Without new events the solution
    /// goes on, and is [`IntegrityState::JammedDenied`] once GNSS has been missing for 2 s. If
    /// `now_mono_ns` goes back by more than 1 s, the engine starts afresh.
    pub fn step(&mut self, now_mono_ns: u64) -> PositionSolution {
        self.advance(
            now_mono_ns,
            now_mono_ns.saturating_sub(self.cfg.reorder_window_ns),
        )
    }

    /// Immediately flush every buffered event (used by deterministic batch replays).
    pub fn flush(&mut self, now_mono_ns: u64) -> PositionSolution {
        self.advance(now_mono_ns, u64::MAX)
    }

    fn advance(&mut self, now_mono_ns: u64, cutoff_ns: u64) -> PositionSolution {
        if now_mono_ns.saturating_add(MAX_FUTURE_SKEW_NS) < self.last_advance_ns {
            // The monotonic clock went back: another boot or another recording. Every timer and
            // the state itself belong to a time that is still to come.
            let host_flags = context_flags::TRANSIT_AMBIGUITY | context_flags::THERMAL_SHEDDING;
            *self = Self {
                rejected_count: self.rejected_count,
                reorder: self.reorder.clone(),
                thermal_state: self.thermal_state,
                context_flags: self.context_flags & host_flags,
                ..Self::new(self.cfg)
            };
        }
        let elapsed_s = now_mono_ns.saturating_sub(self.last_advance_ns) as f64 * 1e-9;
        self.last_advance_ns = now_mono_ns;
        self.reorder
            .discard_after(now_mono_ns.saturating_add(MAX_FUTURE_SKEW_NS));
        self.drain_until(cutoff_ns);
        self.recentre();
        self.fsm.on_tick(now_mono_ns);
        if self.fsm.state == IntegrityState::JammedDenied {
            self.anti_spoof.decay_outage(elapsed_s);
        }
        let cb = self.pending_continuity_break;
        self.pending_continuity_break = false;
        self.last_solution = self.build_solution(now_mono_ns, cb);
        self.last_solution
    }

    /// Move the local tangent plane to the vehicle.
    ///
    /// The plane parts from the ellipsoid by `d²/2R`, 8 m after 10 km. On a long drive the
    /// barometer, gravity and local GNSS velocity would all contradict it.
    fn recentre(&mut self) {
        let Some(old) = self.origin else { return };
        let p = self.eskf.p;
        if p.x * p.x + p.y * p.y < RECENTRE_M * RECENTRE_M {
            return;
        }
        let (lat, lon, _) = old.enu_to_lla(p);
        // The same height datum keeps barometric heights comparable.
        let new = EnuOrigin::new(lat, lon, old.alt_ellipsoid_m);
        let rot = old.rotation_to(&new);
        let convert = |point: Vec3| {
            let (lat, lon, alt) = old.enu_to_lla(point);
            new.lla_to_enu(lat, lon, alt)
        };
        if let Some((_, gnss, ins)) = &mut self.recovery_prev_pair {
            *gnss = convert(*gnss);
            *ins = convert(*ins);
        }
        if let Some((p, _)) = &mut self.recovery_start {
            *p = convert(*p);
        }
        if let Some((p, _)) = &mut self.last_fix {
            *p = convert(*p);
        }
        let [x, y] = self.recovery_accum_ins_xy;
        let accum = rot.mul_vec(Vec3::new(x, y, 0.0));
        self.recovery_accum_ins_xy = [accum.x, accum.y];
        self.anti_spoof.change_frame(convert);
        self.track.change_frame(convert);
        self.eskf.change_frame(convert(p), rot);
        self.shadow.change_frame(rot);
        self.next_shadow.change_frame(rot);
        self.pull_watch.change_frame(convert, rot);
        self.origin = Some(new);
        self.set_latitude(lat);
    }

    fn set_latitude(&mut self, lat_deg: f64) {
        self.eskf.cfg.lat_deg = lat_deg;
        self.baro.lat_deg = lat_deg;
    }

    /// Tie the barometer to the filter's present height.
    fn anchor_baro(&mut self, mono_ns: u64) {
        // Heights over the old reference must not be compared with later ones.
        self.last_baro_rel_h = None;
        self.height_pairs = None;
        // Only once a real unblanked sample has arrived (fixes Audit #14!).
        if self.baro.has_sample() && !self.baro.is_blanked(mono_ns) {
            self.baro
                .anchor(self.baro.last_pressure_pa(), self.eskf.p.z);
            self.eskf.anchor_baro(self.baro.m_per_pa());
        }
    }

    fn process_event(&mut self, ev: SensorEvent) {
        match ev {
            SensorEvent::Imu(s) => self.handle_imu(&s),
            SensorEvent::Baro(s) => self.handle_baro(&s),
            SensorEvent::Mag(s) => self.handle_mag(&s),
            SensorEvent::Speed(s) => self.handle_speed(&s),
            SensorEvent::CoarseAnchor(a) => self.last_anchor = Some(a),
            SensorEvent::RawGnss(r) => self.handle_raw_gnss(&r),
            SensorEvent::Gnss(g) => self.handle_gnss(&g),
        }
    }

    fn handle_imu(&mut self, s: &ImuSample) {
        // Late or duplicate sample: that interval has already been integrated or bridged.
        if s.mono_ns <= self.state_ns {
            return;
        }
        let accel = Vec3::from_array(s.accel_mps2);
        let gyro = Vec3::from_array(s.gyro_rad_s);
        let gap = s.mono_ns - self.state_ns > MAX_IMU_GAP_NS;
        let dt = if gap {
            self.bridge_gap(s.mono_ns);
            0.0
        } else {
            self.sample_clock
                .tick((s.mono_ns - self.state_ns) as f64 * 1e-9)
        };
        self.state_ns = s.mono_ns;
        self.last_gyro = gyro;

        // Atomic die-temp compensation transfer: keep `b + tco` strictly invariant across bins!
        let (new_tco_ba, new_tco_bg) = self.thermal_spline.lookup(s.die_temp_c);
        let d_ba = new_tco_ba - self.eskf.tco_ba;
        let d_bg = new_tco_bg - self.eskf.tco_bg;
        if self.eskf.initialized {
            self.eskf.b_a = self.eskf.b_a - d_ba;
            self.eskf.b_g = self.eskf.b_g - d_bg;
        }
        self.eskf.tco_ba = new_tco_ba;
        self.eskf.tco_bg = new_tco_bg;

        let g_local = gekkzero_core::math::somigliana_gravity(self.eskf.cfg.lat_deg, self.eskf.p.z);
        let bias = ImuBias {
            accel: self.eskf.b_a + self.eskf.tco_ba,
            gyro: self.eskf.b_g + self.eskf.tco_bg,
            gyro_std: self.eskf.gyro_bias_std(),
        };
        let rough_var = self
            .motion_cue
            .update(accel, gyro, &bias, g_local, dt.clamp(0.001, 0.2));
        let handled = self.motion_cue.mount_mode == MountMode::HandheldDetached;
        if handled {
            self.context_flags |= context_flags::HANDHELD_DETACHED;
        } else {
            self.context_flags &= !context_flags::HANDHELD_DETACHED;
        }

        if !self.eskf.initialized {
            return;
        }
        if self.needs_level {
            self.needs_level = false;
            self.eskf.level_by(accel);
            self.restart_history();
            self.use_course();
            self.sync_shadows();
        }

        let mount_rw_scale = match self.motion_cue.mount_mode {
            MountMode::RigidMount => 1.0,
            MountMode::DashFlat | MountMode::Cupholder => 3.0,
            MountMode::VibratingMount => 5.0,
            MountMode::PocketOrBag => 8.0,
            MountMode::HandheldDetached => 20.0,
        };
        let gained = self.eskf.propagate_imu(accel, gyro, dt, mount_rw_scale);
        self.history.advance(s.mono_ns, gained);
        self.shadow.propagate(accel, gyro, dt);
        self.next_shadow.propagate(accel, gyro, dt);
        if let Some(reference) = self.pull_watch.reference() {
            let gained = reference.propagate_imu(accel, gyro, dt, mount_rw_scale);
            self.pull_watch.feel(gained);
        }

        self.update_flight();
        self.update_rest(s.mono_ns, dt, accel);
        self.level_by_habit();
        let handled = handled || self.phone_turns_alone();
        if handled {
            self.last_handled_ns = s.mono_ns;
            self.eskf.mount_known &= self.cfg.mount.is_some();
        }
        // Decimate the updates at rest to 10 Hz (avoids 10× covariance over-tightening — Audit #11!).
        let constrain = s.mono_ns.saturating_sub(self.last_constraint_ns) >= 100_000_000;
        if constrain && self.rest.is_still() {
            self.last_constraint_ns = s.mono_ns;
            // Without GNSS nothing else holds the speed.
            let certain = !self.is_aided() || self.rest.is_certain(s.mono_ns);
            for eskf in [Some(&mut self.eskf), self.pull_watch.reference()]
                .into_iter()
                .flatten()
            {
                if certain {
                    eskf.update_zupt(0.04);
                } else {
                    eskf.update_creep(AGREEING_SPEED);
                }
                eskf.update_zaru(self.motion_cue.smooth_gyro(), 0.0015);
            }
            if !self.eskf.heading_known {
                let felt = self.eskf.level_accel(self.motion_cue.smooth_accel());
                self.update_level(felt, 0.1);
            }
            if self.fsm.state == IntegrityState::Nominal && s.die_temp_c.is_finite() {
                // Store TOTAL bias (`b + tco`), never residual `b` alone (fixes Audit #2)!
                self.thermal_spline.observe(
                    s.die_temp_c,
                    self.eskf.b_a + self.eskf.tco_ba,
                    self.eskf.b_g + self.eskf.tco_bg,
                );
            }
        } else if !self.rest.is_still() && !handled && !self.is_carried() {
            let scale_r = match self.motion_cue.mount_mode {
                MountMode::RigidMount => 1.0,
                MountMode::VibratingMount => 4.0,
                MountMode::PocketOrBag => 8.0,
                _ => 2.5,
            };
            let f_corr = accel - self.eskf.b_a - self.eskf.tco_ba;
            // Mount-invariant vertical-shock guard (avoids deadlocking portrait phones with q_vp == I).
            if (f_corr.norm() - g_local).abs() <= 4.0 {
                let f_corr = self.motion_cue.smooth_accel() - self.eskf.b_a - self.eskf.tco_ba;
                let f_v = self.eskf.q_vp.to_mat3().mul_vec(f_corr);
                self.eskf
                    .update_nhc(gyro, f_v, rough_var, scale_r, dt, 13.82);
                if let Some(reference) = self.pull_watch.reference() {
                    let f_corr = self.motion_cue.smooth_accel() - reference.b_a - reference.tco_ba;
                    let f_v = reference.q_vp.to_mat3().mul_vec(f_corr);
                    reference.update_nhc(gyro, f_v, rough_var, scale_r, dt, 13.82);
                }
            }
        }

        match self.fsm.state {
            IntegrityState::Nominal => self.renew_shadows(),
            // Fixes do this otherwise.
            IntegrityState::JammedDenied | IntegrityState::RecoveryAcquisition
                if self.eskf.heading_known && !self.eskf.mount_known =>
            {
                self.use_course();
            }
            _ => {}
        }
    }

    fn sync_shadows(&mut self) {
        self.shadow.sync_from(&self.eskf);
        self.next_shadow = self.shadow;
    }

    /// Take a new reference from the filter every half window (RFC §5.2 M3 caps its age at 12-15 s).
    /// Only if a suspicion builds up while the signal is poor, the old one stays for twice its time.
    /// The filter knows the speed of a standing car, while a reference of its own would drift.
    fn renew_shadows(&mut self) {
        let window_s = self.shadow.max_window_s;
        let hold = self.fsm.state == IntegrityState::DegradedMultipath
            && self.is_shadow_suspicious()
            && self.shadow.age_s < 2.0 * window_s;
        if !self.shadow.active || self.rest.is_still() {
            self.sync_shadows();
        } else if self.next_shadow.age_s >= 0.5 * window_s && !hold {
            self.shadow = self.next_shadow;
            self.next_shadow.sync_from(&self.eskf);
        }
    }

    fn is_shadow_suspicious(&self) -> bool {
        self.anti_spoof
            .vel_cusum_x
            .stat()
            .max(self.anti_spoof.vel_cusum_y.stat())
            > 2.5
    }

    /// A ferry or a train under the car does not move the way the car points. Nor does an aircraft: it
    /// climbs with its nose above its course and turns it into the wind. A take-off looks like a fast
    /// train at first, so at such a speed the car's constraints only serve when GNSS does not.
    fn is_carried(&self) -> bool {
        let fast = (self.context_flags & context_flags::AIRBORNE_CABIN) != 0;
        let on_ferry = (self.context_flags & context_flags::TRANSIT_AMBIGUITY) != 0;
        on_ferry || self.flies || (fast && self.is_aided())
    }

    fn is_aided(&self) -> bool {
        matches!(
            self.fsm.state,
            IntegrityState::Nominal | IntegrityState::DegradedMultipath
        )
    }

    fn update_flight(&mut self) {
        let v = self.eskf.v;
        let speed = libm::hypot(v.x, v.y);
        let no_train = speed > MAX_TRAIN_SPEED || v.z.abs() > MAX_TRAIN_GRADE * speed;
        self.flies =
            (self.context_flags & context_flags::AIRBORNE_CABIN) != 0 && (self.flies || no_train);
    }

    fn update_rest(&mut self, mono_ns: u64, dt: f64, accel: Vec3) {
        if self.is_carried() {
            // On a ferry or a car train the phone is at rest, but the position is not.
            self.rest = RestDetector::new();
            return;
        }
        let smooth_accel = self.motion_cue.smooth_accel();
        self.rest.update(
            mono_ns,
            dt,
            self.motion_cue.is_quiet(),
            accel,
            &self.eskf.horizontal_motion(smooth_accel),
        );
    }

    /// No IMU data until `mono_ns`: the vehicle moved on, so neither its position nor its
    /// uncertainty may stand still.
    fn bridge_gap(&mut self, mono_ns: u64) {
        if self.eskf.initialized {
            self.eskf
                .coast(mono_ns.saturating_sub(self.state_ns) as f64 * 1e-9);
            self.shadow.active = false;
            self.pull_watch.stop();
            self.rest = RestDetector::new();
            if mono_ns.saturating_sub(self.state_ns) > MAX_FIX_PAUSE_NS {
                self.proof.sleep();
            }
        }
        self.state_ns = mono_ns;
        self.sample_clock = SampleClock::new();
        self.restart_history();
    }

    /// The motion so far cannot be compared with what follows.
    fn restart_history(&mut self) {
        self.history = MotionHistory::new(self.state_ns);
        self.track.forget_motion();
        self.aligner = HeadingAligner::new();
        self.last_fix = None;
        self.last_velocity = None;
        self.last_level = None;
    }

    /// Horizontal acceleration that is more than GNSS sees must be a levelling error.
    fn level(&mut self, velocity: Vec3, std: f64, gain: Gain) {
        // Long enough for the noise of two velocities to matter little: only what is too much
        // counts, so noise would tilt the level towards every real acceleration.
        let noise = core::f64::consts::SQRT_2 * std;
        let window_s = (4.0 * noise / self.eskf.accel_std_mps2()).clamp(0.8, 3.8);
        let Some((last_velocity, last_gain, dt)) =
            since_last(&mut self.last_velocity, velocity, gain, window_s)
        else {
            return;
        };
        let real = (velocity - last_velocity).scale(1.0 / dt);
        let felt = (gain.velocity - last_gain.velocity).scale(1.0 / dt);
        let real = libm::hypot(real.x, real.y);
        let excess = felt.scale((1.0 - real / libm::hypot(felt.x, felt.y).max(1e-6)).max(0.0));
        let change = self.history.in_last_second(gain.mono_ns)
            - self.history.in_last_second(last_gain.mono_ns);
        let real_std = (noise + self.velocity_delay.rms() * change.norm()) / dt;
        self.update_level([excess.x, excess.y], real + real_std);
    }

    fn update_level(&mut self, accel: [f64; 2], std_mps2: f64) {
        let felt = self.motion_cue.smooth_accel();
        let ([x0, y0], bias) = (self.eskf.level_accel(felt), self.eskf.b_g);
        self.eskf.update_level(accel, std_mps2);
        let [x1, y1] = self.eskf.level_accel(felt);
        // The level turns by so much less from now on.
        let turn = self.eskf.q_np.to_mat3().mul_vec(self.eskf.b_g - bias);
        self.aligner
            .relevel([x1 - x0, y1 - y0], [-G_STD * turn.y, G_STD * turn.x]);
    }

    /// Without GNSS and heading, only their habits tell which way is up: cars do not speed up, brake
    /// or bend for long.
    fn level_by_habit(&mut self) {
        let now = self.history.now();
        if self.eskf.heading_known
            || now.mono_ns.saturating_sub(self.last_gnss_ns) < MAX_LEVEL_AGE_NS
        {
            self.last_level = None;
            return;
        }
        let Some((_, last, dt)) = since_last(&mut self.last_level, Vec3::ZERO, now, HABIT_WINDOW_S)
        else {
            return;
        };
        let felt = (now.velocity - last.velocity).scale(1.0 / dt);
        let bend = self.turn_rate() * libm::hypot(self.eskf.v.x, self.eskf.v.y);
        self.update_level([felt.x, felt.y], HABITUAL_ACCEL_MPS2 + bend.abs());
    }

    /// Compare the speed changes GNSS reports with those the car felt, to find the lag.
    fn learn_delay(&mut self, g: &GnssFix) {
        let Some(gain) = self.history.at(g.mono_ns).filter(|_| g.has_velocity) else {
            return;
        };
        let velocity = Vec3::new(g.vel_enu_mps[0] as f64, g.vel_enu_mps[1] as f64, 0.0);
        let Some((last_velocity, last_gain, dt)) =
            since_last(&mut self.last_velocity, velocity, gain, 1.8)
        else {
            return;
        };
        let change = self.history.in_last_second(gain.mono_ns)
            - self.history.in_last_second(last_gain.mono_ns);
        let missing = (gain.velocity - last_gain.velocity)
            - (velocity - last_velocity)
            - change.scale(self.velocity_delay.seconds());
        let std = g.speed_acc_mps.max(0.3) as f64;
        let tilt = self.eskf.accel_std_mps2() * dt;
        self.velocity_delay
            .observe(missing, 2.0 * std * std + tilt * tilt, change);
    }

    fn compare_motion_anew(&mut self) {
        self.aligner = HeadingAligner::new();
        self.last_fix = None;
        self.refuted_since_ns = None;
        self.rejected_course = None;
    }

    /// Compare the speed changes GNSS reports with those the phone felt. Returns the velocity, its 1σ
    /// and the gain at that instant.
    fn compare_motion(&mut self, g: &GnssFix, fix_enu: Vec3) -> Option<(Vec3, f64, Gain)> {
        let gain = self.history.at(g.mono_ns)?;
        let (velocity, std, gain, accel) = if g.has_velocity {
            let v = Vec3::new(
                g.vel_enu_mps[0] as f64,
                g.vel_enu_mps[1] as f64,
                g.vel_enu_mps[2] as f64,
            );
            let std = g.speed_acc_mps.max(0.3) as f64;
            (v, std, gain, self.history.in_last_second(g.mono_ns))
        } else {
            // Between two fixes the errors of the position mostly cancel.
            let (p0, gain0, dt) = since_last(&mut self.last_fix, fix_enu, gain, 0.8)?;
            let mean = Gain {
                mono_ns: gain0.mono_ns + (gain.mono_ns - gain0.mono_ns) / 2,
                velocity: (gain.integral - gain0.integral).scale(1.0 / dt),
                integral: Vec3::ZERO,
            };
            let std = (0.4 * g.h_acc_m.max(2.0) as f64 / dt).max(0.5);
            ((fix_enu - p0).scale(1.0 / dt), std, mean, Vec3::ZERO)
        };
        let frame = FrameStd {
            accel: self.eskf.accel_std_mps2(),
            tilt_rate: self.eskf.gyro_bias_std(),
            turn_rate: self.eskf.turn_rate_std(),
        };
        self.aligner.observe(velocity, std, &gain, accel, &frame);
        Some((velocity, std, gain))
    }

    fn find_heading(&mut self, g: &GnssFix, fix_enu: Vec3) {
        let Some((velocity, std, gain)) = self.compare_motion(g, fix_enu) else {
            return;
        };
        self.level(velocity, std, gain);
        if let Some(found) = self.aligner.solution() {
            self.eskf
                .align_heading(found.yaw, found.tilt_accel, found.cov);
            // Without a heading the velocity followed GNSS alone, and its lag.
            let change = self.history.in_last_second(self.state_ns).norm();
            let lag = change * self.velocity_delay.rms();
            self.eskf.widen_horizontal_velocity(lag);
            self.proof.moves_along();
            self.restart_history();
            self.shadow.active = false;
            self.pull_watch.stop();
        }
    }

    /// A rejected signal that turns and gains speed whenever the phone does, but in another direction,
    /// only contradicts a wrong heading.
    fn doubt_heading(&mut self, g: &GnssFix, fix_enu: Vec3) {
        if !self.eskf.heading_known {
            return;
        }
        let Some((velocity, _, _)) = self.compare_motion(g, fix_enu) else {
            return;
        };
        if libm::hypot(velocity.x, velocity.y) > MIN_COURSE_SPEED {
            let course = libm::atan2(velocity.y, velocity.x) - self.eskf.vehicle_yaw();
            let before = *self.rejected_course.get_or_insert(course);
            if wrap_pi(course - before).abs() > MAX_TURN_ERROR {
                self.compare_motion_anew();
            }
        }
        let refuted = self.aligner.solution().is_some_and(|found| {
            let own_std = libm::sqrt(found.cov.0[2][2]);
            let std = libm::hypot(own_std, self.eskf.phone_yaw_std());
            own_std < MAX_REFUTATION_STD && found.yaw.abs() > MIN_HEADING_ERROR.max(4.0 * std)
        });
        self.refuted_since_ns = if refuted {
            self.refuted_since_ns.or(Some(g.mono_ns))
        } else {
            None
        };
    }

    /// A signal that gains speed whenever and wherever the phone does is received by the phone.
    fn prove_by_motion(&mut self) {
        let found = self.aligner.solution();
        if found.is_some_and(|found| found.yaw.abs() < MAX_TURN_ERROR) {
            self.proof.moves_along();
        }
    }

    /// Turn rate about Up (rad/s).
    fn turn_rate(&self) -> f64 {
        let gyro = self.motion_cue.smooth_gyro() - self.eskf.b_g - self.eskf.tco_bg;
        self.eskf.q_np.to_mat3().mul_vec(gyro).z
    }

    /// Whoever rides through a bend is pushed sideways by speed times turn rate. If the phone turns
    /// without that, it does not turn with the car.
    fn phone_turns_alone(&self) -> bool {
        let v = self.eskf.v;
        let speed = libm::hypot(v.x, v.y);
        if !self.eskf.heading_known || speed < MIN_BEND_SPEED {
            return false;
        }
        let [east, north] = self.eskf.level_accel(self.motion_cue.smooth_accel());
        let sideways = (v.x * north - v.y * east) / speed;
        (speed * self.turn_rate() - sideways).abs() > MAX_SIDEWAYS_ERROR_MPS2
    }

    /// Cars move the way they point. On a straight road that links heading and mounting.
    fn use_course(&mut self) {
        if self.is_carried() {
            return;
        }
        let v = self.eskf.v;
        let speed = libm::hypot(v.x, v.y);
        let motion = self.eskf.horizontal_motion(self.motion_cue.smooth_accel());
        let turn_rate = self.turn_rate();
        let course = libm::atan2(v.y, v.x);
        let course_std = libm::hypot(motion.speed_std / speed.max(0.1), 0.02);
        if speed < MIN_COURSE_SPEED || turn_rate.abs() > 0.05 {
            return;
        }
        match (self.eskf.heading_known, self.eskf.mount_known) {
            (true, false) => {
                let settled_ns = self.state_ns.saturating_sub(self.last_handled_ns);
                if settled_ns >= 2_000_000_000 && motion.accel < 1.0 {
                    // Road slope and suspension make up the rest.
                    let climb_std = libm::sqrt(self.eskf.vel_cov_enu().0[2][2]) / speed;
                    let std = [0.05, libm::hypot(0.05, climb_std), course_std];
                    self.eskf
                        .set_mount_from_course(course, libm::atan2(v.z, speed), std);
                }
            }
            (false, true) => {
                self.eskf.align_heading_to_course(course, course_std);
                self.restart_history();
                self.shadow.active = false;
                self.pull_watch.stop();
            }
            (true, true) => {
                let sideways = wrap_pi(course - self.eskf.vehicle_yaw()).abs();
                let std = libm::hypot(course_std, self.eskf.yaw_std_rad());
                if sideways < MAX_YAW_ERROR.max(4.0 * std) {
                    self.sideways_fixes = 0;
                } else if self.sideways_fixes < MAX_SIDEWAYS_FIXES {
                    self.sideways_fixes += 1;
                } else if self.cfg.mount.is_none() {
                    // Someone turned the phone so gently that it did not look like handling.
                    self.sideways_fixes = 0;
                    self.eskf.mount_known = false;
                }
            }
            (false, false) => {}
        }
    }

    fn handle_baro(&mut self, s: &BaroSample) {
        let first_sample = !self.baro.has_sample();
        let reading = self.baro.update(s);
        let artifact_passed = reading.is_some() && self.baro.needs_anchor();
        if self.eskf.initialized && (first_sample || artifact_passed) {
            self.anchor_baro(s.mono_ns);
            return;
        }
        self.last_baro_rel_h = reading.map(|(rel_h, _, _)| (s.mono_ns, rel_h));
        if let Some((rel_h, z_ref, _)) = reading {
            if self.eskf.initialized && (self.context_flags & context_flags::AIRBORNE_CABIN) == 0 {
                let std_m = if self.fsm.state == IntegrityState::JammedDenied {
                    1.5
                } else {
                    2.5
                };
                self.eskf
                    .update_baro_height(rel_h, z_ref, self.baro.m_per_pa(), std_m, 15.14);
            }
        }
    }

    fn handle_mag(&mut self, _s: &MagSample) {
        // Intentionally NOT fused for raw in-car heading (chassis soft-iron + MagSafe 100-500 uT!).
        // Reserved for v0.5 opt-in .ggmag 1D scalar anomaly sequence matching inside tunnels.
    }

    fn handle_speed(&mut self, s: &SpeedSample) {
        self.cfg.has_wheel_odo = true;
        if self.eskf.initialized {
            let std_mps = if s.std_mps.is_finite() && s.std_mps > 0.0 {
                s.std_mps.max(0.2)
            } else {
                UNKNOWN_SPEED_ACC_MPS as f64
            };
            self.eskf
                .update_vehicle_speed(s.speed_mps, self.last_gyro, std_mps);
        }
    }

    fn handle_raw_gnss(&mut self, r: &RawGnssSummary) {
        // Expire stale pending raw evidence (>500 ms) so dual-band/prior epochs don't pollute.
        let mut ev = match self.pending_raw_ev {
            Some((ts, prev)) if r.mono_ns.saturating_sub(ts) <= 500_000_000 => prev,
            _ => DetectorEvidence::default(),
        };
        let adapt = self.fsm.state == IntegrityState::Nominal;
        self.anti_spoof.eval_raw_gnss(r, adapt, &mut ev);
        // Empty-measurement AGC jamming, outage, hard veto, or L1/L2 spoof report arrives with no GnssFix.
        if r.sv_count == 0
            && (ev.jamming_detected
                || ev.gnss_outage_no_agc
                || ev.hard_veto
                || ev.independent_layers_tripped() > 0)
        {
            self.fsm.on_gnss_evidence(r.mono_ns.max(self.state_ns), &ev);
            self.pending_raw_ev = None;
        } else {
            self.pending_raw_ev = Some((r.mono_ns, ev));
        }
    }

    fn handle_gnss(&mut self, g: &GnssFix) {
        // The first fix often arrives before the first IMU sample has set the epoch.
        let present_ns = if self.eskf.initialized {
            self.state_ns
        } else {
            self.state_ns.max(self.last_advance_ns)
        };
        if present_ns.saturating_sub(g.mono_ns) > MAX_FIX_AGE_NS {
            return;
        }
        let g = &with_known_accuracies(*g);
        // Fixes may keep coming while the IMU is silent.
        if g.mono_ns.saturating_sub(self.state_ns) > MAX_IMU_GAP_NS {
            self.bridge_gap(g.mono_ns);
        }
        // A receiver delivers a fix 0.1-1 s after the instant it describes. Timeouts and dwell
        // times count from the delivery, all else from that instant.
        let epoch_ns = g.mono_ns.max(self.state_ns);
        if g.is_accessory_gnss {
            self.context_flags |= context_flags::ACCESSORY_GNSS;
        } else {
            self.context_flags &= !context_flags::ACCESSORY_GNSS;
        }
        // First clean fix initializes the local ENU tangent origin & ESKF attitude.
        // Never commit a permanent origin from a mock or hard-vetoed fix!
        if !self.eskf.initialized {
            let mut ev = match self.pending_raw_ev.take() {
                Some((ts, prev)) if g.mono_ns.saturating_sub(ts) <= 500_000_000 => prev,
                _ => DetectorEvidence::default(),
            };
            if g.is_mock_or_simulated {
                ev.hard_veto = true;
            }
            if ev.hard_veto {
                self.fsm.on_gnss_evidence(epoch_ns, &ev);
                self.last_solution = self.build_solution(epoch_ns, false);
                return;
            }
            self.start_at(g, epoch_ns);
            self.update_airborne_cabin(g, epoch_ns);
            self.anchor_utc(g);
            self.fsm.notify_initialized(epoch_ns);
            self.last_solution = self.build_solution(epoch_ns, false);
            return;
        }

        if g.mono_ns.saturating_sub(self.last_gnss_ns) > MAX_FIX_PAUSE_NS {
            self.rejected_since_ns = None;
        }
        let vetoed =
            g.is_mock_or_simulated || self.pending_raw_ev.is_some_and(|(_, ev)| ev.hard_veto);
        let refuted = self.is_refuted(epoch_ns);
        if (refuted || self.is_outlasted(epoch_ns)) && !vetoed {
            self.restarted_in_doubt = !refuted;
            self.start_at(g, epoch_ns);
            // Nor is this signal proven: say so until it has served its time.
            self.eskf
                .reset_position(self.eskf.p, Mat3::IDENTITY.scale(LOST_STD_M * LOST_STD_M));
            self.fsm.notify_restarted(epoch_ns);
            self.anti_spoof.reset_cusum();
            self.anti_spoof.forget_fix();
            self.forget_recovery();
            self.rejected_since_ns = Some(epoch_ns);
            self.pending_continuity_break = true;
        }

        let origin = self.origin.unwrap();
        let fix_enu = origin.lla_to_enu(g.lat_deg, g.lon_deg, g.alt_ellipsoid_m);
        // Bring the fix to the filter's epoch.
        let (moved, dv, missing_s) = self.history.since(g.mono_ns, self.eskf.v);
        let (moved, dv, unknown_dv) = if self.eskf.heading_known {
            (moved, dv, 0.0)
        } else {
            // Negative for a fix after the last IMU sample.
            let late_s = self.state_ns as f64 * 1e-9 - g.mono_ns as f64 * 1e-9;
            (
                self.eskf.v.scale(late_s),
                Vec3::ZERO,
                libm::hypot(dv.x, dv.y),
            )
        };
        let meas_enu = fix_enu + moved;
        // The errors of successive fixes repeat: ten in one second tell no more than one, nor do three in
        // three seconds. But without a heading nothing else shows how the velocity changes.
        let since_last_s = g.mono_ns.saturating_sub(self.last_gnss_ns) as f64 * 1e-9;
        let repeating_s = if self.eskf.heading_known {
            VELOCITY_ERROR_S
        } else {
            1.0
        };
        let repeats = repeating_s / since_last_s.clamp(1e-3, repeating_s);
        self.last_gnss_ns = self.last_gnss_ns.max(g.mono_ns);
        // An unrecorded second may hide 2 m/s of acceleration.
        let h_sig = (g.h_acc_m.max(2.0)) as f64 + missing_s * missing_s;
        let v_sig = (g.v_acc_m.max(4.0)) as f64;
        let mut r_pos = Mat3([
            [h_sig * h_sig, 0.0, 0.0],
            [0.0, h_sig * h_sig, 0.0],
            [0.0, 0.0, v_sig * v_sig],
        ]);
        let vel_enu = dv
            + Vec3::new(
                g.vel_enu_mps[0] as f64,
                g.vel_enu_mps[1] as f64,
                g.vel_enu_mps[2] as f64,
            );
        let change = self.history.in_last_second(g.mono_ns);
        let change = Vec3::new(change.x, change.y, 0.0);
        let mut v_sig_g = (g.speed_acc_mps.max(0.5)) as f64 + 2.0 * missing_s + unknown_dv;
        self.velocity_delay.forget(since_last_s.min(60.0));
        let (vel_enu, lag) = if self.eskf.heading_known {
            let (delay_s, std_s) = self.velocity_delay.correction();
            (vel_enu + change.scale(delay_s), change.scale(std_s))
        } else {
            // Not even the direction of the lag is known.
            v_sig_g = libm::hypot(v_sig_g, change.norm() * self.velocity_delay.rms());
            (vel_enu, Vec3::ZERO)
        };
        let vz_sig = v_sig_g * 1.5;
        let r_vel = Mat3([
            [v_sig_g * v_sig_g + lag.x * lag.x, lag.x * lag.y, 0.0],
            [lag.x * lag.y, v_sig_g * v_sig_g + lag.y * lag.y, 0.0],
            [0.0, 0.0, vz_sig * vz_sig],
        ]);
        let claimed_std = [libm::sqrt(r_vel.0[0][0]), libm::sqrt(r_vel.0[1][1])];
        let (mut fading, mut patience) = (1.0, 1.0);
        if !vetoed {
            fading = self.signal_fade.observe(g.h_acc_m as f64, since_last_s);
            patience = self.patience.observe(g.h_acc_m as f64, since_last_s);
        }
        let nominal_r_vel = r_vel;
        let r_vel = nominal_r_vel.scale(fading * fading * fading * fading);
        let mut stands = false;
        if g.has_velocity {
            let speed = libm::hypot(g.vel_enu_mps[0] as f64, g.vel_enu_mps[1] as f64);
            let max_error = MAX_SPEED_ERROR_AT_REST.max(2.0 * v_sig_g);
            match self.rest.judge_gnss_speed(g.mono_ns, speed, max_error) {
                Verdict::Agrees => {}
                Verdict::Refuted => {
                    self.eskf.widen_horizontal_velocity(1.0);
                    self.shadow.active = false;
                    self.pull_watch.stop();
                }
                Verdict::Conflict => stands = true,
            }
            if self.is_aided() && !vetoed {
                self.rest.hear_gnss_speed(g.mono_ns, speed);
            }
        }

        let mut ev = match self.pending_raw_ev.take() {
            Some((ts, prev)) if g.mono_ns.saturating_sub(ts) <= 500_000_000 => prev,
            _ => DetectorEvidence::default(),
        };
        let raw_multipath = ev.multipath_detected;
        if raw_multipath {
            // Inflate R_k conservatively in urban multipath canyons
            r_pos = r_pos.scale(9.0);
        }

        let pull = if g.has_velocity && self.eskf.heading_known && !stands {
            (self.pull_watch).observe(epoch_ns, meas_enu, vel_enu, claimed_std[0])
        } else if g.has_velocity && !self.eskf.heading_known && !self.is_carried() {
            let speed = f64::from(libm::hypotf(g.vel_enu_mps[0], g.vel_enu_mps[1]));
            self.pull_watch.observe_start(epoch_ns, speed, &self.eskf)
        } else {
            self.pull_watch.stop();
            Pull::None
        };
        if pull == Pull::Found {
            // The signal has already taken the filter along.
            self.eskf = self.pull_watch.reference.clone();
            self.sync_shadows();
        }

        let mut pos_nis = self.eskf.gnss_pos_nis(meas_enu, r_pos);
        if let Some(radius_m) = (self.proof.open_radius_m(epoch_ns)).filter(|_| !vetoed) {
            // A position that was never proven does not speak against another one in its radius.
            let offset = meas_enu - self.eskf.p;
            if pos_nis > chi2_threshold(3, Chi2Alpha::P1e5)
                && libm::hypot(offset.x, offset.y) < radius_m
            {
                let std = radius_m / 3.0;
                let cov = Mat3::IDENTITY.scale(std * std);
                self.eskf.reset_position(self.eskf.p, cov);
                pos_nis = self.eskf.gnss_pos_nis(meas_enu, r_pos);
            }
        }
        let vel_nis = if g.has_velocity {
            Some(self.eskf.gnss_vel_nis(vel_enu, r_vel))
        } else {
            None
        };

        let gnss_h_var = HEIGHT_ERROR_SCALE * HEIGHT_ERROR_SCALE * r_pos.0[2][2];
        // Barometer cross-check of the height gained since the reference pair. Between two successive
        // fixes a slow climb would hide in their noise.
        let baro_z_score = match (self.last_baro_rel_h, self.height_pairs) {
            (Some((b_ns, baro_h)), Some([then, _]))
                if g.mono_ns.saturating_sub(b_ns) <= 2_000_000_000
                    && g.mono_ns.saturating_sub(then.mono_ns) <= MAX_REJECTION_NS =>
            {
                let baro_climb = baro_h - then.baro_h;
                let gnss_climb = g.alt_ellipsoid_m - then.gnss_h;
                let scale_error = BARO_SCALE_ERROR * baro_climb;
                let var = gnss_h_var + then.gnss_var + 1.0 + scale_error * scale_error;
                Some((gnss_climb - baro_climb) / libm::sqrt(var))
            }
            _ => None,
        };

        // Coarse Cell/Wi-Fi anchor conflict (Android only)
        let anchor_conflict = if let Some(a) = self.last_anchor {
            if a.radius_m.is_finite()
                && a.radius_m >= 0.0
                && g.mono_ns.saturating_sub(a.mono_ns) < 60_000_000_000
            {
                let a_enu = origin.lla_to_enu(a.lat_deg, a.lon_deg, g.alt_ellipsoid_m);
                let dx = meas_enu.x - a_enu.x;
                let dy = meas_enu.y - a_enu.y;
                let d_xy = libm::sqrt(dx * dx + dy * dy);
                d_xy > (a.radius_m as f64 + h_sig) * 3.0 + 500.0
            } else {
                false
            }
        } else {
            false
        };

        // Bound post-outage suppression against covariance so a 1-frame jam + 5 km hijack
        // cannot silently bypass `TELEPORT_VELOCITY` and `pos_nis` (Positioning Audit High #1!).
        let fix1_plausible = {
            let dx = meas_enu.x - self.eskf.p.x;
            let dy = meas_enu.y - self.eskf.p.y;
            let d_xy = libm::sqrt(dx * dx + dy * dy);
            let sigma_p_2d = self.eskf.hpl_m(1.0);
            // Dead reckoning errs by more than it admits, but not at once.
            let unforeseen = (2.0 + 1.5 * since_last_s).min(40.0);
            d_xy <= 4.5 * sigma_p_2d + 3.0 * h_sig + unforeseen
        };
        let suppress_teleport = self.fsm.should_suppress_raw_pos_gate() && fix1_plausible;
        let suppress_pos_nis = self.fsm.should_suppress_pos_nis_for_recovery()
            && (!self.fsm.should_suppress_raw_pos_gate() || fix1_plausible);
        if self.fsm.state == IntegrityState::JammedDenied {
            // The signal was lost again. The guard needs displacements over an unbroken recovery.
            self.forget_recovery();
        }
        // Incremental AND cumulative displacement guard during non-spoof tunnel/jam recovery (RFC §5.3).
        let mut next_accum_ins_xy = self.recovery_accum_ins_xy;
        let recovery_disp_mismatch = if suppress_pos_nis && !suppress_teleport {
            match self.recovery_prev_pair {
                Some((prev_t, prev_g, prev_p)) => {
                    let dt_s = (g.mono_ns.saturating_sub(prev_t)) as f64 * 1e-9;
                    if dt_s > 0.2 && dt_s < 5.0 {
                        let dg = meas_enu - prev_g;
                        let dp = self.eskf.p - prev_p;
                        next_accum_ins_xy[0] += dp.x;
                        next_accum_ins_xy[1] += dp.y;
                        let diff_inc = libm::sqrt(
                            (dg.x - dp.x) * (dg.x - dp.x) + (dg.y - dp.y) * (dg.y - dp.y),
                        );
                        let tol_inc = 3.0 * h_sig + 2.5 * dt_s + 5.0;
                        let cum_bad = if let Some((m0, m0_sig)) = self.recovery_start {
                            let cgx = meas_enu.x - m0.x;
                            let cgy = meas_enu.y - m0.y;
                            let diff_cum = libm::sqrt(
                                (cgx - next_accum_ins_xy[0]) * (cgx - next_accum_ins_xy[0])
                                    + (cgy - next_accum_ins_xy[1]) * (cgy - next_accum_ins_xy[1]),
                            );
                            diff_cum > 4.0 * libm::hypot(h_sig, m0_sig) + 15.0 + 3.0 * dt_s
                        } else {
                            false
                        };
                        diff_inc > tol_inc || cum_bad
                    } else {
                        false
                    }
                }
                None => false,
            }
        } else {
            false
        };
        match self.fsm.state {
            IntegrityState::Nominal => {}
            IntegrityState::DegradedMultipath => self.renew_shadows(),
            _ => self.shadow.active &= self.shadow.age_s <= self.shadow.max_window_s,
        }
        let shadow_vel = if self.shadow.active && self.shadow.age_s >= 0.5 {
            Some((self.shadow.v, self.shadow.velocity_std_mps()))
        } else {
            None
        };

        self.anti_spoof.eval_gnss_fix(
            g,
            fix_enu,
            vel_enu,
            claimed_std,
            patience,
            pos_nis,
            vel_nis,
            shadow_vel,
            pull != Pull::None,
            stands,
            self.context_flags,
            baro_z_score,
            None,
            anchor_conflict,
            suppress_teleport,
            suppress_pos_nis,
            recovery_disp_mismatch,
            &mut ev,
        );
        self.last_spoof_score = ev.spoof_score;
        // With a true velocity dead reckoning stays exact enough to refuse a false position by itself.
        let accusations = if g.has_velocity {
            VELOCITY_REASONS
        } else {
            fault_reasons::NIS_POS_GATE
        };
        let contradicted = ev.fault_reasons & accusations != 0;
        let point = self.track_point(g, fix_enu, vel_enu, r_pos, r_vel);
        ev.unresolved = if ev.hard_veto {
            self.track.is_accused(g.mono_ns)
        } else {
            let followed = self.track.follow(point, contradicted);
            if followed.left_accused {
                self.pull_watch.judge_afresh();
                self.anti_spoof.reset_cusum();
            }
            followed.unresolved
        };

        let state_before = self.fsm.state;
        let action = self.fsm.on_gnss_evidence(epoch_ns, &ev);
        self.follow_proof(
            epoch_ns,
            state_before,
            &ev,
            g.has_velocity.then_some(vel_enu),
        );
        if self.fsm.osnma_verified_epochs() >= 3
            && !ev.hard_veto
            && ev.independent_layers_tripped() == 0
        {
            self.track.clear_accusation();
            self.proof.prove();
        }
        if action.accept_gnss_pos || (!ev.hard_veto && ev.independent_layers_tripped() == 0) {
            self.update_airborne_cabin(g, epoch_ns);
        }
        if action.accept_gnss_pos {
            self.anchor_utc(g);
            self.restarted_in_doubt &= !ev.osnma_verified;
        }
        let mut continuity_break = false;

        if action.promote_reanchor {
            let drift_m = (meas_enu - self.eskf.p).norm();
            self.proof
                .adopt(epoch_ns, drift_m, f64::from(self.last_solution.hpl_m));
            if drift_m > 50.0 {
                self.eskf.reset_position(meas_enu, r_pos);
                self.common_error = common_error(g);
                self.anchor_baro(epoch_ns);
                continuity_break = drift_m > 200.0;
                if continuity_break {
                    self.pending_continuity_break = true;
                }
            }
            self.sync_shadows();
            self.anti_spoof.reset_cusum();
        } else if action.accept_gnss_pos {
            let gate = if ev.multipath_detected {
                chi2_threshold(3, Chi2Alpha::P1e2)
            } else {
                chi2_threshold(3, Chi2Alpha::P1e5)
            };
            let before = self.eskf.pos_cov_enu();
            self.eskf
                .update_gnss_pos(meas_enu, r_pos.scale(repeats), gate);
            let after = self.eskf.pos_cov_enu();
            let variances = |cov: Mat3| [cov.0[0][0] + cov.0[1][1], cov.0[2][2]];
            for (i, fix_error) in common_error(g).into_iter().enumerate() {
                let share = 1.0 - variances(after)[i] / variances(before)[i];
                self.common_error[i] += share * (fix_error - self.common_error[i]);
            }
        }

        // Reflections can move the fix while Doppler still agrees with both inertial
        // predictions. Only relax the measurement update, never the integrity checks.
        // After a disagreement the filter may start following a biased velocity, so
        // a later small innovation is no longer independent evidence. A single clean
        // raw epoch is insufficient to end a disagreement while the FSM is degraded.
        let mut update_r_vel = r_vel;
        if action.state == IntegrityState::Nominal {
            self.multipath_velocity_disputed = false;
        } else if raw_multipath && !self.multipath_velocity_disputed {
            let agrees = action.accept_gnss_vel
                && g.has_velocity
                && action.state == IntegrityState::DegradedMultipath
                && !ev.jamming_detected
                && ev.independent_layers_tripped() == 0
                && !self.is_shadow_suspicious()
                && shadow_vel.is_some_and(|(v, _)| {
                    libm::hypot(vel_enu.x - v.x, vel_enu.y - v.y) <= 2.0 * v_sig_g
                })
                && self.eskf.gnss_vel_nis(vel_enu, nominal_r_vel) <= 1.0;
            if agrees {
                update_r_vel = nominal_r_vel;
            } else {
                self.multipath_velocity_disputed = true;
            }
        }

        if action.accept_gnss_vel && g.has_velocity {
            let gate = chi2_threshold(3, Chi2Alpha::P1e5);
            self.eskf
                .update_gnss_vel(vel_enu, update_r_vel.scale(repeats), gate);
        }

        match action.state {
            IntegrityState::Nominal | IntegrityState::DegradedMultipath => {
                if self.rejected_since_ns.take().is_some() {
                    self.compare_motion_anew();
                }
                self.trusted_ns += (since_last_s.min(1.0) * 1e9) as u64;
                if self.eskf.heading_known {
                    self.learn_delay(g);
                    if self.proof.open_radius_m(epoch_ns).is_some() {
                        self.compare_motion(g, fix_enu);
                        self.prove_by_motion();
                    }
                } else {
                    self.find_heading(g, fix_enu);
                }
                self.use_course();
            }
            _ => {
                if self.rejected_since_ns.is_none() {
                    self.rejected_since_ns = Some(epoch_ns);
                    self.compare_motion_anew();
                }
                if self.eskf.heading_known {
                    self.doubt_heading(g, fix_enu);
                    self.prove_by_motion();
                } else if action.state == IntegrityState::RecoveryAcquisition {
                    self.find_heading(g, fix_enu);
                }
            }
        }

        // Snapshot `recovery_prev_pair` AFTER `update_gnss_vel` so `P_pv` position shifts never
        // pollute the next tick's `dp = eskf.p - prev_p` (fixes tunnel-exit false NIS_POS_GATE!).
        if action.state == IntegrityState::RecoveryAcquisition && !ev.hard_veto {
            if self.recovery_start.is_none() {
                self.recovery_start = Some((meas_enu, h_sig));
                self.recovery_accum_ins_xy = [0.0; 2];
            } else {
                self.recovery_accum_ins_xy = next_accum_ins_xy;
            }
            self.recovery_prev_pair = Some((g.mono_ns, meas_enu, self.eskf.p));
        } else {
            self.forget_recovery();
        }

        if action.adapt_baselines {
            if let Some((_, baro_h)) = self.last_baro_rel_h {
                let now = HeightPair {
                    mono_ns: g.mono_ns,
                    gnss_h: g.alt_ellipsoid_m,
                    gnss_var: gnss_h_var,
                    baro_h,
                };
                let [old, next] = self.height_pairs.unwrap_or([now; 2]);
                let renew = g.mono_ns.saturating_sub(next.mono_ns) >= HEIGHT_PAIR_NS;
                self.height_pairs = Some(if renew { [next, now] } else { [old, next] });
            }
            if !self.is_shadow_suspicious() && self.shadow.is_outclassed_by(&self.eskf) {
                self.sync_shadows();
            }
        }

        match action.state {
            IntegrityState::Nominal | IntegrityState::DegradedMultipath
                if self.eskf.heading_known =>
            {
                self.pull_watch.renew(epoch_ns, &self.eskf);
            }
            IntegrityState::JammedDenied => self.pull_watch.stop(),
            // Whatever raised the suspicion, a case may still be open.
            _ => {}
        }

        self.last_solution = self.build_solution(epoch_ns, continuity_break);
    }

    /// Watch whether the signal moves with the phone, and remember attacks.
    fn follow_proof(
        &mut self,
        epoch_ns: u64,
        before: IntegrityState,
        ev: &DetectorEvidence,
        vel_enu: Option<Vec3>,
    ) {
        let now = self.fsm.state;
        let suspected = now == IntegrityState::SuspectSpoof && ev.fault_reasons != 0;
        if suspected || now == IntegrityState::ConfirmedSpoof {
            self.proof.note_attack(epoch_ns);
        }
        let gained = self.history.now().velocity;
        if now == IntegrityState::RecoveryAcquisition {
            if before != now {
                let known = self.eskf.heading_known.then_some(self.eskf.v);
                self.proof.signal_returns(epoch_ns, known, gained);
            }
            if let Some(velocity) = vel_enu {
                self.proof.compare(epoch_ns, velocity, gained);
            }
        }
    }

    /// The state as far as the present position is proven.
    fn proven_state(&self, open_radius_m: Option<f64>) -> IntegrityState {
        match self.fsm.state {
            IntegrityState::Nominal | IntegrityState::DegradedMultipath
                if open_radius_m.is_some() =>
            {
                IntegrityState::RecoveryAcquisition
            }
            state => state,
        }
    }

    /// Detect pressurized aircraft cabins only from authenticated/clean fixes so spoofed
    /// velocities cannot disable barometric checks or wipe `height_pairs`.
    fn update_airborne_cabin(&mut self, g: &GnssFix, epoch_ns: u64) {
        if !g.has_velocity {
            return;
        }
        let vx = g.vel_enu_mps[0] as f64;
        let vy = g.vel_enu_mps[1] as f64;
        let spd = libm::sqrt(vx * vx + vy * vy);
        if spd > 60.0 {
            self.context_flags |= context_flags::AIRBORNE_CABIN;
        } else if spd < 45.0 && (self.context_flags & context_flags::AIRBORNE_CABIN) != 0 {
            self.context_flags &= !context_flags::AIRBORNE_CABIN;
            // The cabin pressure says nothing about the height the reference was taken at.
            self.anchor_baro(epoch_ns);
        }
    }

    /// The fix as part of its track. `vel_enu` is its velocity at the filter's epoch.
    fn track_point(
        &self,
        g: &GnssFix,
        fix_enu: Vec3,
        vel_enu: Vec3,
        r_pos: Mat3,
        r_vel: Mat3,
    ) -> TrackPoint {
        let velocity = if g.has_velocity { vel_enu } else { self.eskf.v };
        let way_since = |mono_ns| self.history.since(mono_ns, velocity).0;
        let way = self.eskf.heading_known.then(|| {
            self.track.last_fix_ns().map_or(Vec3::ZERO, |last_ns| {
                way_since(last_ns) - way_since(g.mono_ns)
            })
        });
        TrackPoint {
            mono_ns: g.mono_ns,
            pos: fix_enu,
            pos_std: libm::sqrt(r_pos.0[0][0]),
            way,
            drift: (g.has_velocity && self.eskf.heading_known)
                .then(|| vel_enu - self.history.now().velocity),
            drift_std: libm::sqrt(0.5 * (r_vel.0[0][0] + r_vel.0[1][1])),
            speed: g
                .has_velocity
                .then(|| f64::from(libm::hypotf(g.vel_enu_mps[0], g.vel_enu_mps[1]))),
            steady_s: self.rest.steady_s(),
        }
    }

    /// Start dead reckoning at a fix, with nothing else known.
    fn start_at(&mut self, g: &GnssFix, epoch_ns: u64) {
        let origin = EnuOrigin::new(g.lat_deg, g.lon_deg, g.alt_ellipsoid_m);
        if let Some(old) = self.origin.replace(origin) {
            self.anti_spoof.change_frame(|p| {
                let (lat, lon, alt) = old.enu_to_lla(p);
                origin.lla_to_enu(lat, lon, alt)
            });
        }
        let vel = if g.has_velocity {
            Vec3::new(
                g.vel_enu_mps[0] as f64,
                g.vel_enu_mps[1] as f64,
                g.vel_enu_mps[2] as f64,
            )
        } else {
            Vec3::ZERO
        };
        let felt = self.motion_cue.smooth_accel();
        self.needs_level = felt.norm() <= 1.0;
        let level = if self.needs_level {
            Vec3::new(0.0, 0.0, 1.0)
        } else {
            felt
        };
        let (tco_ba, tco_bg) = (self.eskf.tco_ba, self.eskf.tco_bg);
        self.eskf = FejEskf::new(self.eskf.cfg);
        (self.eskf.tco_ba, self.eskf.tco_bg) = (tco_ba, tco_bg);
        self.set_latitude(g.lat_deg);
        let late_s = (epoch_ns - g.mono_ns) as f64 * 1e-9;
        self.eskf.initialize(
            Vec3::ZERO,
            vel,
            Quat::from_accel_and_yaw(level, 0.0),
            self.cfg.mount.unwrap_or(Quat::IDENTITY),
        );
        self.eskf.forget_heading();
        self.eskf.mount_known = self.cfg.mount.is_some();
        self.eskf.set_initial_accuracy(
            g.h_acc_m.max(2.0) as f64,
            g.v_acc_m.max(4.0) as f64,
            g.has_velocity.then_some(g.speed_acc_mps.max(0.5) as f64),
        );
        let (p, cov) = self.eskf.predict_position(late_s);
        self.eskf.reset_position(p, cov);
        self.common_error = common_error(g);
        self.state_ns = epoch_ns;
        self.last_gnss_ns = g.mono_ns;
        self.trusted_ns = 0;
        self.refuted_since_ns = None;
        self.restart_history();
        self.track = AccusedTrack::new();
        self.map_matcher.reset();
        self.last_map_match = None;
        self.last_map_match_ns = 0;
        self.use_course();
        self.anchor_baro(epoch_ns);
        self.sync_shadows();
    }

    /// The filter has diverged numerically and knows nothing any more, until the next fix.
    fn give_up_state(&mut self) {
        let Some(origin) = self.origin else { return };
        let last_gnss_ns = self.last_gnss_ns;
        let anywhere = GnssFix {
            mono_ns: self.state_ns,
            utc_ns: 0,
            lat_deg: origin.lat_deg,
            lon_deg: origin.lon_deg,
            alt_ellipsoid_m: origin.alt_ellipsoid_m,
            h_acc_m: DIVERGED_STD_M,
            v_acc_m: DIVERGED_STD_M,
            vel_enu_mps: [0.0; 3],
            speed_acc_mps: UNKNOWN_SPEED_ACC_MPS,
            has_velocity: false,
            is_mock_or_simulated: false,
            is_accessory_gnss: false,
            ext_time_delta_s: f32::NAN,
        };
        self.start_at(&anywhere, self.state_ns);
        self.last_gnss_ns = last_gnss_ns;
        self.forget_recovery();
        self.pending_continuity_break = true;
    }

    /// Whether dead reckoning, which contradicts the signal, is itself known to be wrong. Patience
    /// proves nothing: a false signal may last for hours.
    fn is_refuted(&self, epoch_ns: u64) -> bool {
        if self.rejected_since_ns.is_none() {
            return false;
        }
        let speed = libm::hypot(self.eskf.v.x, self.eskf.v.y);
        let airborne = (self.context_flags & context_flags::AIRBORNE_CABIN) != 0;
        (speed > MAX_SPEED && !airborne)
            || (self.refuted_since_ns)
                .is_some_and(|since| epoch_ns.saturating_sub(since) > MIN_REFUTATION_NS)
    }

    /// Whether the signal has contradicted for long a track that was hardly proven itself.
    fn is_outlasted(&self, epoch_ns: u64) -> bool {
        self.trusted_ns < PROOF_NS
            && (self.rejected_since_ns)
                .is_some_and(|since| epoch_ns.saturating_sub(since) > MAX_REJECTION_NS)
    }

    fn forget_recovery(&mut self) {
        self.recovery_prev_pair = None;
        self.recovery_start = None;
        self.recovery_accum_ins_xy = [0.0; 2];
    }

    fn anchor_utc(&mut self, g: &GnssFix) {
        if g.utc_ns > 0 && self.utc_anchor.is_none_or(|(t, _)| g.mono_ns >= t) {
            self.utc_anchor = Some((g.mono_ns, g.utc_ns));
        }
    }

    fn build_solution(&self, mono_ns: u64, continuity_break: bool) -> PositionSolution {
        let open_radius_m = self.proof.open_radius_m(mono_ns);
        let integrity = self.proven_state(open_radius_m);
        let mut sol = PositionSolution {
            mono_ns,
            utc_ns: self.utc_anchor.map_or(0, |(fix_mono_ns, fix_utc_ns)| {
                fix_utc_ns.saturating_add(mono_ns.saturating_sub(fix_mono_ns))
            }),
            capability_tier: self.cfg.capability_tier,
            integrity,
            context_flags: self.context_flags,
            active_fault_reasons: self.fsm.last_fault_reasons,
            continuity_break,
            spoof_score: self.last_spoof_score,
            observability_mask: self.observability_mask(),
            ..PositionSolution::default()
        };

        let Some(origin) = self.origin else {
            return sol;
        };
        // The filter runs behind `mono_ns` by the reorder window, or more if the IMU is silent.
        let age_s = mono_ns.saturating_sub(self.state_ns) as f64 * 1e-9;
        let (p, own_cov) = self.eskf.predict_position(age_s);
        let [common_h, common_v] = self.common_error;
        let common_cov = Mat3([
            [common_h * common_h, 0.0, 0.0],
            [0.0, common_h * common_h, 0.0],
            [0.0, 0.0, common_v * common_v],
        ]);
        let (lat, lon, alt_ell) = origin.enu_to_lla(p);
        let geoid_n = approx_geoid_undulation_m(lat, lon);
        sol.lat_deg = lat;
        sol.lon_deg = lon;
        sol.alt_ellipsoid_m = alt_ell;
        sol.alt_msl_m = alt_ell - geoid_n;
        sol.cov_enu_m2 = own_cov.add_mat(common_cov).to_row_major_flat();
        sol.vel_enu_mps = [
            self.eskf.v.x as f32,
            self.eskf.v.y as f32,
            self.eskf.v.z as f32,
        ];
        let (yaw, yaw_std) = self.heading();
        sol.yaw_enu_rad = yaw as f32;
        sol.bearing_true_deg = yaw_enu_to_bearing_true_deg(yaw) as f32;
        sol.yaw_std_rad = yaw_std as f32;

        // Honest protection levels (wider on PvtOnly / multipath / degraded states; NEVER clamped!)
        // In DegradedMultipath, real urban NLOS errors routinely exceed raw filter 3.5σ because
        // reported h_acc_m is overconfident (RFC-0001 §5.2 Layer 3). Explicitly scale HPL/VPL and
        // enforce a canyon floor so the protection ring genuinely overbounds true error!
        let k_sigma = match self.cfg.capability_tier {
            CapabilityTier::PvtOnly => 4.5,
            CapabilityTier::RawGnss => 3.5,
            CapabilityTier::MultiAntOrOsnma => 3.0,
        };
        let (mp_scale, mp_floor_h_m, mp_floor_v_m) = match integrity {
            IntegrityState::DegradedMultipath => (3.5_f64, 24.0_f64, 18.0_f64),
            IntegrityState::SuspectSpoof | IntegrityState::ConfirmedSpoof => (1.5, 18.0, 15.0),
            IntegrityState::RecoveryAcquisition => (1.5, 15.0, 12.0),
            _ => (1.0, 0.0, 0.0),
        };
        let scaled_cov = own_cov.scale(mp_scale * mp_scale).add_mat(common_cov);
        let raw_hpl = k_sigma * max_horizontal_std(&scaled_cov);
        let raw_vpl = k_sigma * libm::sqrt(scaled_cov.0[2][2].max(0.0));
        sol.hpl_m = raw_hpl.max(mp_floor_h_m).max(open_radius_m.unwrap_or(0.0)) as f32;
        sol.vpl_m = raw_vpl.max(mp_floor_v_m) as f32;
        sol.hpl_is_overbound = self.cfg.capability_tier != CapabilityTier::PvtOnly
            && integrity == IntegrityState::Nominal
            && !self.restarted_in_doubt;

        sol.nav_mode = if !self.eskf.initialized {
            NavMode::Initializing
        } else if self.rest.is_resting() {
            NavMode::StationaryZupt
        } else {
            match integrity {
                IntegrityState::JammedDenied => NavMode::DeadReckoningTunnel,
                IntegrityState::SuspectSpoof
                | IntegrityState::ConfirmedSpoof
                | IntegrityState::RecoveryAcquisition => NavMode::DeadReckoningFree,
                _ => NavMode::GnssAided,
            }
        };

        sol.integrity_confidence = match self.fsm.state {
            IntegrityState::Uninit => 0.0,
            IntegrityState::Nominal => (1.0 - self.last_spoof_score).clamp(0.7, 1.0),
            IntegrityState::DegradedMultipath => 0.55,
            IntegrityState::RecoveryAcquisition => 0.35,
            IntegrityState::JammedDenied => 0.40,
            IntegrityState::SuspectSpoof => 0.20,
            IntegrityState::ConfirmedSpoof => 0.05,
        };
        sol
    }

    /// Yaw of the car and its 1σ, or its course while the mounting is unknown.
    fn heading(&self) -> (f64, f64) {
        if self.eskf.heading_known && self.eskf.mount_known {
            return (self.eskf.vehicle_yaw(), self.eskf.yaw_std_rad());
        }
        let v = self.eskf.v;
        let speed = libm::hypot(v.x, v.y);
        if speed > 1.0 {
            let std = max_horizontal_std(&self.eskf.vel_cov_enu()) / speed;
            (libm::atan2(v.y, v.x), std.min(core::f64::consts::PI))
        } else {
            let last = self.last_solution.yaw_enu_rad as f64;
            (last, core::f64::consts::PI)
        }
    }

    fn observability_mask(&self) -> u32 {
        let mut m = observability::HAS_MOCK_FLAG;
        if self.cfg.capability_tier != CapabilityTier::PvtOnly {
            m |= observability::HAS_RAW_PR
                | observability::HAS_AGC
                | observability::HAS_BASEBAND_CN0;
        }
        if self.cfg.capability_tier == CapabilityTier::MultiAntOrOsnma {
            m |= observability::HAS_OSNMA;
        }
        if self.cfg.has_raw_baro {
            m |= observability::HAS_RAW_BARO;
        }
        if self.cfg.has_die_temp {
            m |= observability::HAS_DIE_TEMP;
        }
        if self.cfg.has_wheel_odo {
            m |= observability::HAS_WHEEL_ODO;
        }
        if self.cfg.has_map_graph {
            m |= observability::HAS_MAP_GRAPH;
        }
        m
    }

    /// What the last `step` or `flush` returned.
    pub fn last_solution(&self) -> &PositionSolution {
        &self.last_solution
    }

    /// What the last map matching call found.
    pub fn last_map_match(&self) -> Option<MatchEstimate> {
        self.last_map_match
    }

    /// Run Tier 3 HMM road-graph matching against a parsed `.ggtile` v2 tile without mutating
    /// the filter state. Returns `None` until the filter is initialized with a known heading.
    pub fn update_map_match_tile(&mut self, tile: &TileView<'_>) -> Option<MatchEstimate> {
        if !self.eskf.initialized || !self.eskf.heading_known {
            return None;
        }
        let origin = self.origin?;
        let dt_s = if self.last_map_match_ns == 0 {
            1.0
        } else {
            self.state_ns.saturating_sub(self.last_map_match_ns) as f64 * 1e-9
        };
        if dt_s <= 0.0 {
            return self.last_map_match;
        }
        self.last_map_match_ns = self.state_ns;

        let tile_origin = EnuOrigin::new(
            tile.origin_lat_e7 as f64 * 1e-7,
            tile.origin_lon_e7 as f64 * 1e-7,
            tile.base_z_dm as f64 * 0.1,
        );
        let (lat, lon, alt) = origin.enu_to_lla(self.eskf.p);
        let p_tile = tile_origin.lla_to_enu(lat, lon, alt);
        let (yaw, _) = self.heading();
        let v_veh = self
            .eskf
            .q_vp
            .mul(self.eskf.q_np.conj())
            .to_mat3()
            .mul_vec(self.eskf.v);
        let omega_up = self
            .eskf
            .q_np
            .to_mat3()
            .mul_vec(self.last_gyro - self.eskf.b_g)
            .z;
        let sigma_xy_m = self.eskf.hpl_m(1.0);
        let sigma_z_m = self.eskf.vpl_m(1.0);
        let is_tunnel_dr = matches!(
            self.fsm.state,
            IntegrityState::JammedDenied
                | IntegrityState::SuspectSpoof
                | IntegrityState::ConfirmedSpoof
        );
        let est = self.map_matcher.step(
            tile,
            p_tile.x,
            p_tile.y,
            p_tile.z,
            yaw,
            v_veh.x,
            omega_up,
            dt_s,
            sigma_xy_m,
            sigma_z_m,
            is_tunnel_dr,
        );
        self.last_map_match = est;
        est
    }

    /// Look up the current vehicle S2 cell (L15 → L13) in a raw `.ggtile` v2 archive and run
    /// [`GekkZeroEngine::update_map_match_tile`]. Zero allocation.
    pub fn update_map_match_archive(&mut self, archive: &[u8]) -> Option<MatchEstimate> {
        let origin = self.origin?;
        let header = TileHeaderV2::decode(archive)?;
        let (lat, lon, _) = origin.enu_to_lla(self.eskf.p);
        for level in (MIN_S2_LEVEL..=MAX_S2_LEVEL).rev() {
            let Some(cell_id) = lat_lon_to_s2_hilbert(lat, lon, level) else {
                continue;
            };
            if let Some(slice) = header.lookup_tile_slice(archive, cell_id) {
                let tile = TileView::parse(slice)?;
                return self.update_map_match_tile(&tile);
            }
        }
        None
    }

    /// Update Tier 3 map matching and, when `cfg.has_map_graph` is enabled during a GNSS outage
    /// (`JammedDenied`), gently constrain cross-track and vertical drift to an unambiguous road.
    pub fn apply_map_match_tile(&mut self, tile: &TileView<'_>) -> Option<MatchEstimate> {
        let est = self.update_map_match_tile(tile)?;
        if self.cfg.has_map_graph
            && self.fsm.state == IntegrityState::JammedDenied
            && !est.is_fork_ambiguous
            && est.cross_track_m.abs() <= self.map_matcher.off_graph_gate_m
        {
            let origin = self.origin?;
            let tile_origin = EnuOrigin::new(
                tile.origin_lat_e7 as f64 * 1e-7,
                tile.origin_lon_e7 as f64 * 1e-7,
                tile.base_z_dm as f64 * 0.1,
            );
            let (lat, lon, alt) =
                tile_origin.enu_to_lla(Vec3::new(est.pos_m[0], est.pos_m[1], est.pos_m[2]));
            let meas_enu = origin.lla_to_enu(lat, lon, alt);
            // The matcher's progress comes from our own prediction. The road
            // supplies only a cross-track constraint and the deck height.
            let to_filter = tile_origin.rotation_to(&origin);
            let cross = to_filter.mul_vec(Vec3::new(
                -libm::sin(est.yaw_enu_rad),
                libm::cos(est.yaw_enu_rad),
                0.0,
            ));
            let up = to_filter.mul_vec(Vec3::new(0.0, 0.0, 1.0));
            self.eskf.update_road_position(
                meas_enu,
                cross,
                up,
                [4.5, 3.0],
                chi2_threshold(2, Chi2Alpha::P1e3),
            );
        }
        Some(est)
    }

    /// Archive-lookup convenience wrapper around [`GekkZeroEngine::apply_map_match_tile`].
    pub fn apply_map_match_archive(&mut self, archive: &[u8]) -> Option<MatchEstimate> {
        let origin = self.origin?;
        let header = TileHeaderV2::decode(archive)?;
        let (lat, lon, _) = origin.enu_to_lla(self.eskf.p);
        for level in (MIN_S2_LEVEL..=MAX_S2_LEVEL).rev() {
            let Some(cell_id) = lat_lon_to_s2_hilbert(lat, lon, level) else {
                continue;
            };
            if let Some(slice) = header.lookup_tile_slice(archive, cell_id) {
                let tile = TileView::parse(slice)?;
                return self.apply_map_match_tile(&tile);
            }
        }
        None
    }
}

/// Exchange the reference `(vector, gain)` for a new one once it is `min_age_s` old. Returns the old
/// one and its age in seconds, unless a change since then would say little.
fn since_last(
    reference: &mut Option<(Vec3, Gain)>,
    now: Vec3,
    gain: Gain,
    min_age_s: f64,
) -> Option<(Vec3, Gain, f64)> {
    let age_s = |then: &Gain| gain.mono_ns.saturating_sub(then.mono_ns) as f64 * 1e-9;
    if reference.is_some_and(|(_, then)| age_s(&then) < min_age_s) {
        return None;
    }
    let (last, then) = reference.replace((now, gain))?;
    (age_s(&then) <= 5.0 + min_age_s).then(|| (last, then, age_s(&then)))
}

/// See [`GekkZeroEngine::common_error`]: at worst all of the error that the receiver states, as the
/// radius of a circle and as a height that hold 68 % of the errors.
fn common_error(g: &GnssFix) -> [f64; 2] {
    [g.h_acc_m.max(2.0) as f64 / 1.515, g.v_acc_m.max(2.0) as f64]
}

/// Hosts report a missing accuracy as `0` (Android), a negative number (iOS) or NaN. Each of them
/// would be clamped to the *best* accuracy, so substitute a poor one.
fn with_known_accuracies(mut g: GnssFix) -> GnssFix {
    // Beyond 1000 km the squares overflow the single-precision protection levels.
    let known = |acc: f32| acc > 0.0 && acc <= 1e6;
    // On iOS a negative speed accuracy marks the velocity itself as invalid.
    if g.speed_acc_mps < 0.0 || !g.vel_enu_mps.iter().all(|v| v.abs() <= 1_000.0) {
        g.has_velocity = false;
        g.vel_enu_mps = [0.0; 3];
    }
    if !known(g.speed_acc_mps) {
        g.speed_acc_mps = if known(g.h_acc_m) {
            (SPEED_ACC_PER_POS_ACC * g.h_acc_m).max(MIN_SPEED_ACC_MPS)
        } else {
            UNKNOWN_SPEED_ACC_MPS
        };
    }
    if !known(g.h_acc_m) {
        g.h_acc_m = UNKNOWN_POS_ACC_M;
    }
    if !known(g.v_acc_m) {
        g.v_acc_m = UNKNOWN_POS_ACC_M;
    }
    g
}

#[cfg(test)]
mod tests {
    use super::*;
    use gekkzero_core::rng::ChaCha8Rng;

    fn clean_raw(mono_ns: u64, agc: f32, cn0: f32, mad: f32) -> RawGnssSummary {
        RawGnssSummary {
            mono_ns,
            time_nanos: mono_ns as i64,
            full_bias_nanos: -1_400_000_000_000_000_000,
            bias_nanos: 0.0,
            bias_unc_nanos: 15.0,
            drift_ns_per_s: 120.0,
            hw_clock_discontinuity_count: 1,
            band_id: 0,
            has_agc: true,
            agc_level_db: agc,
            median_cn0_resid_dbhz: cn0,
            cn0_mad_dbhz: mad,
            cross_sv_fading_corr: 0.15,
            raim_t_stat: 4.5,
            raim_dof: 6,
            sol_sep_d2: 1.2,
            sol_sep_dof: 2,
            osnma_status: 0,
            sv_count: 11,
        }
    }

    #[test]
    fn one_frame_jam_then_5km_hijack_is_rejected() {
        let mut eng = GekkZeroEngine::new(EngineConfig::default());
        let origin = EnuOrigin::new(25.20, 55.27, -17.2);
        // Clean init + 3 nominal seconds
        for s in 1..=4u64 {
            let t = s * 1_000_000_000;
            for k in 0..10u64 {
                eng.push_event(SensorEvent::Imu(ImuSample {
                    mono_ns: t - 100_000_000 + k * 10_000_000,
                    accel_mps2: [0.0, 0.0, 9.7897],
                    gyro_rad_s: [0.0, 0.0, 0.0],
                    die_temp_c: 35.0,
                }));
            }
            let (lat, lon, alt) = origin.enu_to_lla(Vec3::new((s - 1) as f64 * 20.0, 0.0, 0.0));
            eng.push_event(SensorEvent::RawGnss(clean_raw(t, 34.0, 0.0, 2.0)));
            eng.push_event(SensorEvent::Gnss(GnssFix {
                mono_ns: t,
                utc_ns: t,
                lat_deg: lat,
                lon_deg: lon,
                alt_ellipsoid_m: alt,
                h_acc_m: 3.0,
                v_acc_m: 5.0,
                vel_enu_mps: [20.0, 0.0, 0.0],
                speed_acc_mps: 0.4,
                has_velocity: true,
                is_mock_or_simulated: false,
                is_accessory_gnss: false,
                ext_time_delta_s: f32::NAN,
            }));
            eng.flush(t);
        }
        // 1-frame empty jam report
        let tj = 5_000_000_000u64;
        eng.push_event(SensorEvent::RawGnss(RawGnssSummary {
            mono_ns: tj,
            has_agc: true,
            agc_level_db: 22.0,
            median_cn0_resid_dbhz: -13.0,
            cn0_mad_dbhz: 1.5,
            sv_count: 0,
            ..RawGnssSummary::default()
        }));
        eng.flush(tj);
        assert_eq!(eng.fsm.state, IntegrityState::JammedDenied);

        // Now send +5 km teleport spoof matching true velocity & clean RF!
        for s in 6..=15u64 {
            let t = s * 1_000_000_000;
            let (lat, lon, alt) =
                origin.enu_to_lla(Vec3::new(5_000.0 + (s - 1) as f64 * 20.0, 0.0, 0.0));
            eng.push_event(SensorEvent::RawGnss(clean_raw(t, 34.0, 0.0, 2.0)));
            eng.push_event(SensorEvent::Gnss(GnssFix {
                mono_ns: t,
                utc_ns: t,
                lat_deg: lat,
                lon_deg: lon,
                alt_ellipsoid_m: alt,
                h_acc_m: 3.0,
                v_acc_m: 5.0,
                vel_enu_mps: [20.0, 0.0, 0.0],
                speed_acc_mps: 0.4,
                has_velocity: true,
                is_mock_or_simulated: false,
                is_accessory_gnss: false,
                ext_time_delta_s: f32::NAN,
            }));
            let sol = eng.flush(t);
            assert_ne!(
                sol.integrity,
                IntegrityState::Nominal,
                "1-frame jam hijack silently re-anchored at t={s}s!"
            );
        }
        assert_eq!(eng.fsm.state, IntegrityState::ConfirmedSpoof);
    }

    /// Really weak signals often err by 2 m/s. So slow a pull is not noticed, but not trusted either.
    #[test]
    fn degraded_multipath_disguised_carryoff_trips_layer4_cusum() {
        for pull_mps in [2.0, 3.0] {
            // Even driving does not reveal how the phone is mounted.
            let mut eng = GekkZeroEngine::new(EngineConfig {
                mount: Some(Quat::IDENTITY),
                ..EngineConfig::default()
            });
            let mut saw_cusum = false;
            // Nominal 60 s warm-up, then a slow ramp disguised as UrbanBlockage (ΔAGC=-0.5, ΔCN0=-4.0,
            // MAD=4.0) for 45 s
            for s in 0..105u64 {
                let t = T0 + s * 1_000_000_000;
                for k in 0..100u64 {
                    eng.push_event(SensorEvent::Imu(level_imu(t + k * TICK)));
                }
                let pulled_s = s.saturating_sub(59) as f64;
                let mut fix = east_fix(t, s as f64 * 20.0 + pulled_s * pull_mps);
                if pulled_s > 0.0 {
                    fix.h_acc_m = 12.0;
                    fix.speed_acc_mps = 0.5;
                    fix.vel_enu_mps[0] += pull_mps as f32;
                    eng.push_event(SensorEvent::RawGnss(clean_raw(t, 33.5, -4.0, 4.0)));
                } else {
                    eng.push_event(SensorEvent::RawGnss(clean_raw(t, 34.0, 0.0, 2.0)));
                }
                eng.push_event(SensorEvent::Gnss(fix));
                let sol = eng.flush(t);
                saw_cusum |= sol.active_fault_reasons & fault_reasons::SHADOW_CUSUM_RAMP != 0;
                if pulled_s > 0.0 {
                    // The motion samples reach a second further than the fix.
                    let error = east_m(&sol) - 20.0 * (s + 1) as f64;
                    assert!(error < f64::from(sol.hpl_m), "{pulled_s}: {error}, {sol:?}");
                }
            }
            assert!(saw_cusum, "{pull_mps} m/s");
        }
    }

    const T0: u64 = 1_000_000_000;
    const TICK: u64 = 10_000_000;
    /// A car body rocks on its springs one to two times a second.
    const ROCKING_RAD_S: f64 = 9.4;

    fn level_imu(mono_ns: u64) -> ImuSample {
        ImuSample {
            mono_ns,
            accel_mps2: [0.0, 0.0, 9.7897],
            gyro_rad_s: [0.0; 3],
            die_temp_c: 35.0,
        }
    }

    fn test_origin() -> EnuOrigin {
        EnuOrigin::new(25.20, 55.27, -17.2)
    }

    /// Genuine fix of a car `east_m` east of the origin, heading east at 20 m/s.
    fn east_fix(mono_ns: u64, east_m: f64) -> GnssFix {
        let (lat_deg, lon_deg, alt_ellipsoid_m) =
            test_origin().enu_to_lla(Vec3::new(east_m, 0.0, 0.0));
        GnssFix {
            mono_ns,
            utc_ns: mono_ns,
            lat_deg,
            lon_deg,
            alt_ellipsoid_m,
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

    fn east_m(sol: &PositionSolution) -> f64 {
        test_origin()
            .lla_to_enu(sol.lat_deg, sol.lon_deg, sol.alt_ellipsoid_m)
            .x
    }

    /// Drive east at 20 m/s for `ticks` × 10 ms with 1 Hz fixes; returns the last tick's time.
    fn drive_east(eng: &mut GekkZeroEngine, ticks: u64) -> u64 {
        for k in 0..ticks {
            let t = T0 + k * TICK;
            eng.push_event(SensorEvent::Imu(level_imu(t)));
            if k % 100 == 0 {
                eng.push_event(SensorEvent::Gnss(east_fix(t, k as f64 * 0.2)));
            }
            eng.step(t);
        }
        T0 + (ticks - 1) * TICK
    }

    #[test]
    fn invalid_samples_are_refused_and_never_poison_the_state() {
        let mut eng = GekkZeroEngine::new(EngineConfig::default());
        let t = drive_east(&mut eng, 500);
        let mut refused = 0;
        for bad in [f64::NAN, f64::INFINITY, 1e300] {
            let mut imu = level_imu(t);
            imu.accel_mps2[0] = bad;
            assert!(!eng.push_event(SensorEvent::Imu(imu)));
            let mut fix = east_fix(t, 100.0);
            fix.lat_deg = bad;
            assert!(!eng.push_event(SensorEvent::Gnss(fix)));
            refused += 2;
        }
        let mut fix = east_fix(t, 100.0);
        fix.h_acc_m = -1.0; // iOS: latitude and longitude are invalid
        assert!(!eng.push_event(SensorEvent::Gnss(fix)));
        assert!(!eng.push_event(SensorEvent::Baro(BaroSample {
            mono_ns: t,
            pressure_pa: 1_013.25, // hPa
            ambient_temp_c: 30.0,
            relative_humidity_pct: 50.0,
        })));
        assert_eq!(eng.rejected_count, refused + 2);

        // An invalid velocity must neither discard nor poison the position it came with.
        let mut fix = east_fix(t, 99.8);
        fix.vel_enu_mps[0] = f32::NAN;
        assert!(eng.push_event(SensorEvent::Gnss(fix)));
        let sol = eng.flush(t);
        assert!((east_m(&sol) - 99.8).abs() < 1.0);
        assert!(sol.hpl_m > 1.0);
        assert_eq!(sol.integrity, IntegrityState::Nominal);
    }

    #[test]
    fn unavailable_accuracy_is_treated_as_poor_not_perfect() {
        for missing in [0.0, f32::NAN, f32::INFINITY] {
            let mut fix = east_fix(T0, 0.0);
            fix.h_acc_m = missing;
            fix.v_acc_m = missing;
            fix.speed_acc_mps = missing;
            let g = with_known_accuracies(fix);
            assert!(g.h_acc_m >= 50.0 && g.v_acc_m >= 50.0 && g.speed_acc_mps >= 2.0);
            assert!(g.has_velocity);
        }
        let mut fix = east_fix(T0, 0.0);
        fix.speed_acc_mps = -1.0;
        assert!(!with_known_accuracies(fix).has_velocity);
        // A good position is a sign of a good velocity.
        for (h_acc_m, expected) in [(1.0, 0.5), (3.0, 0.6), (30.0, 6.0)] {
            fix.h_acc_m = h_acc_m;
            fix.speed_acc_mps = f32::NAN;
            assert_eq!(with_known_accuracies(fix).speed_acc_mps, expected);
        }

        let after_speed_sample = |std_mps| {
            let mut eng = GekkZeroEngine::new(EngineConfig::default());
            let mono_ns = drive_east(&mut eng, 200);
            eng.push_event(SensorEvent::Speed(SpeedSample {
                mono_ns,
                speed_mps: 25.0,
                std_mps,
            }));
            let sol = eng.flush(mono_ns);
            assert_ne!(sol.observability_mask & observability::HAS_WHEEL_ODO, 0);
            sol.vel_enu_mps[0]
        };
        let poor = after_speed_sample(2.0);
        assert!(poor < after_speed_sample(0.2) - 0.1);
        for missing in [0.0, -1.0, f64::NAN] {
            assert_eq!(after_speed_sample(missing), poor, "{missing}");
        }
    }

    #[test]
    fn late_imu_samples_are_not_integrated_twice() {
        let mut eng = GekkZeroEngine::new(EngineConfig::default());
        let start = drive_east(&mut eng, 501);
        for k in 1..=1_000 {
            let t = start + k * TICK;
            eng.push_event(SensorEvent::Imu(level_imu(t)));
            if k % 10 == 0 {
                eng.push_event(SensorEvent::Imu(level_imu(t - 200_000_000)));
            }
            eng.step(t);
        }
        let east = east_m(&eng.flush(start + 1_000 * TICK));
        assert!((east - 300.0).abs() < 1.0, "east={east}");
    }

    #[test]
    fn stream_on_a_wrong_clock_cannot_evict_valid_samples() {
        let mut eng = GekkZeroEngine::new(EngineConfig::default());
        for k in 0..2_000u64 {
            let t = T0 + k * TICK;
            eng.push_event(SensorEvent::Imu(level_imu(t)));
            eng.push_event(SensorEvent::Imu(level_imu(t + 3_600_000_000_000)));
            if k % 100 == 0 {
                eng.push_event(SensorEvent::Gnss(east_fix(t, k as f64 * 0.2)));
            }
            let sol = eng.step(t);
            assert_eq!(eng.last_solution().mono_ns, t);
            if k > 100 {
                assert_eq!(sol.integrity, IntegrityState::Nominal, "k={k}");
            }
        }
    }

    /// Pressure at `alt_m` above the height of the first fix, for the weather in [`baro_at`].
    fn baro_at(mono_ns: u64, alt_m: f64) -> BaroSample {
        BaroSample {
            mono_ns,
            pressure_pa: 101_000.0 * libm::exp(-alt_m / 8_900.0),
            ambient_temp_c: 30.0,
            relative_humidity_pct: 50.0,
        }
    }

    /// Level road along a parallel at 30 m/s, 20 km without a turn.
    #[test]
    fn a_long_straight_drive_is_not_an_attack() {
        let mut eng = GekkZeroEngine::new(EngineConfig::default());
        let deg_per_m = 1.0 / (111_412.0 * libm::cos(60.0 * core::f64::consts::PI / 180.0));
        for k in 0..13_400u64 {
            let t = T0 + k * 50_000_000;
            eng.push_event(SensorEvent::Imu(level_imu(t)));
            if k % 4 == 0 {
                eng.push_event(SensorEvent::Baro(baro_at(t, 0.0)));
            }
            if k % 20 == 0 {
                let mut fix = east_fix(t, 0.0);
                fix.lat_deg = 60.0;
                fix.lon_deg = 10.0 + k as f64 * 0.05 * 30.0 * deg_per_m;
                fix.alt_ellipsoid_m = 40.0;
                fix.vel_enu_mps[0] = 30.0;
                eng.push_event(SensorEvent::Gnss(fix));
            }
            let sol = eng.flush(t);
            if k > 20 {
                assert_eq!(sol.integrity, IntegrityState::Nominal, "{k}: {sol:?}");
                assert!((sol.alt_ellipsoid_m - 40.0).abs() < 1.0, "{k}: {sol:?}");
                let std_m = libm::sqrt(sol.cov_enu_m2[8]);
                assert!(std_m > 0.3, "{k}: {std_m}");
            }
        }
    }

    /// A first fix 15 m too high is an ordinary GNSS error: the barometer must not defend it.
    #[test]
    fn height_error_of_the_first_fix_is_corrected() {
        let mut eng = GekkZeroEngine::new(EngineConfig::default());
        for k in 0..6_000u64 {
            let t = T0 + k * TICK;
            eng.push_event(SensorEvent::Imu(level_imu(t)));
            if k % 10 == 0 {
                eng.push_event(SensorEvent::Baro(baro_at(t, 0.0)));
            }
            if k % 100 == 0 {
                let mut fix = east_fix(t, k as f64 * 0.2);
                fix.alt_ellipsoid_m += if k == 0 { 15.0 } else { 0.0 };
                eng.push_event(SensorEvent::Gnss(fix));
            }
            let sol = eng.flush(t);
            let error = (sol.alt_ellipsoid_m + 17.2).abs();
            assert_eq!(sol.integrity, IntegrityState::Nominal, "{k}");
            assert!(k < 100 || error <= f64::from(sol.vpl_m), "{k}: {error}");
            assert!(k < 5_000 || error < 1.5, "{k}: {error}");
        }
    }

    /// Traffic moves the air in a tunnel, so the pressure there does not only follow the road. And a
    /// drive as gentle as this one has not shown how the phone is turned.
    #[test]
    fn air_pressure_in_a_tunnel_does_not_tip_the_phone() {
        let mut rng = ChaCha8Rng::from_seed_u64(7);
        let mut eng = GekkZeroEngine::new(EngineConfig::default());
        let (mut position, mut yaw) = (Vec3::ZERO, 0.0);
        for k in 0..12_000u64 {
            let t = T0 + k * TICK;
            let s = k as f64 * 0.01;
            let (speed, turn) = (
                20.0 + 2.5 * libm::sin(0.09 * s),
                0.035 * libm::sin(0.12 * s),
            );
            yaw += turn * 0.01;
            let velocity = Vec3::new(libm::cos(yaw), libm::sin(yaw), 0.0).scale(speed);
            position = position + velocity.scale(0.01);
            let mut imu = level_imu(t);
            imu.accel_mps2[0] += 0.225 * libm::cos(0.09 * s);
            imu.accel_mps2[1] += speed * turn;
            for a in &mut imu.accel_mps2 {
                *a += 0.02 + 0.04 * rng.next_normal();
            }
            imu.gyro_rad_s = [0.001, -0.001, turn + 0.001];
            eng.push_event(SensorEvent::Imu(imu));
            let tunnel = 20.0..80.0;
            if k % 10 == 0 {
                let phase = (s.clamp(tunnel.start, tunnel.end) - tunnel.start) / 60.0;
                let swing = 9.0 * (libm::cos(core::f64::consts::TAU * phase) - 1.0);
                eng.push_event(SensorEvent::Baro(baro_at(t, swing)));
            }
            if k % 100 == 0 && !tunnel.contains(&s) {
                let mut fix = east_fix(t, 0.0);
                (fix.lat_deg, fix.lon_deg, _) = test_origin().enu_to_lla(position);
                fix.vel_enu_mps = [velocity.x as f32, velocity.y as f32, 0.0];
                eng.push_event(SensorEvent::Gnss(fix));
            }
            let sol = eng.step(t);
            let error = (sol.alt_ellipsoid_m + 17.2).abs();
            assert!(k < 10 || error < 30.0, "{k}: {error}");
        }
        // This drive is too gentle to prove the signal after the tunnel, but nothing speaks against it.
        assert_eq!(eng.fsm.state, IntegrityState::Nominal);
        assert_eq!(eng.last_solution().active_fault_reasons, 0);
    }

    /// Fans and windows may change the pressure in the car too gently for `BaroTracker` to blank it.
    #[test]
    fn swings_of_the_cabin_pressure_are_not_hills() {
        let mut trip = Trip::new(12.0);
        for k in 0..1_200u64 {
            let s = k as f64 * 0.1;
            // From 30 s on 8 m within 3 s, every 10 s
            let up = ((s - 30.0).max(0.0) % 20.0 / 3.0).min(1.0);
            let down = (((s - 30.0).max(0.0) % 20.0 - 10.0) / 3.0).clamp(0.0, 1.0);
            let t = T0 + trip.k * TICK;
            let swing = baro_at(t, 8.0 * (up - down));
            trip.eng.push_event(SensorEvent::Baro(swing));
            let accel = [0.0, 1.0, 0.0, -1.0][(k / 50 % 4) as usize];
            trip.drive(0.1, accel, |sol| {
                if s < 10.0 {
                    return;
                }
                assert_eq!(sol.integrity, IntegrityState::Nominal, "{s}: {sol:?}");
                let error = (sol.alt_ellipsoid_m + 17.2).abs();
                assert!(error < 3.0, "{s}: {error}");
            });
        }
    }

    /// A signal whose height parts from the barometer slowly, on a level road.
    #[test]
    fn a_slow_pull_upwards_is_noticed() {
        let mut eng = GekkZeroEngine::new(EngineConfig::default());
        for k in 0..12_000u64 {
            let t = T0 + k * TICK;
            eng.push_event(SensorEvent::Imu(level_imu(t)));
            if k % 10 == 0 {
                eng.push_event(SensorEvent::Baro(baro_at(t, 0.0)));
            }
            let pull = k.saturating_sub(4_000) as f64 * 0.01;
            if k % 100 == 0 {
                let mut fix = east_fix(t, k as f64 * 0.2);
                fix.alt_ellipsoid_m += pull;
                fix.vel_enu_mps[2] = if pull > 0.0 { 1.0 } else { 0.0 };
                eng.push_event(SensorEvent::Gnss(fix));
            }
            let sol = eng.flush(t);
            if pull == 0.0 {
                assert_eq!(sol.integrity, IntegrityState::Nominal, "{k}");
            } else if sol.integrity == IntegrityState::SuspectSpoof {
                assert!(sol.active_fault_reasons & fault_reasons::BARO_VERT_MISMATCH != 0);
                return;
            }
            assert!(pull < 45.0, "{k}: {sol:?}");
        }
    }

    /// Three minutes at 5 % and 72 km/h, in air warmer than the barometer formula assumes.
    #[test]
    fn a_long_climb_is_not_an_attack() {
        let mut eng = GekkZeroEngine::new(EngineConfig::default());
        for k in 0..20_000u64 {
            let t = T0 + k * TICK;
            eng.push_event(SensorEvent::Imu(level_imu(t)));
            let climb = k as f64 * 0.01;
            if k % 10 == 0 {
                eng.push_event(SensorEvent::Baro(baro_at(t, 0.92 * climb)));
            }
            if k % 100 == 0 {
                let mut fix = east_fix(t, k as f64 * 0.2);
                fix.alt_ellipsoid_m += climb;
                fix.vel_enu_mps[2] = 1.0;
                eng.push_event(SensorEvent::Gnss(fix));
            }
            let sol = eng.flush(t);
            assert_eq!(sol.integrity, IntegrityState::Nominal, "{k}: {sol:?}");
        }
    }

    /// Opening a window mid-climb shifts the pressure, not the car.
    #[test]
    fn a_pressure_step_does_not_move_the_car() {
        let mut eng = GekkZeroEngine::new(EngineConfig::default());
        for k in 0..6_000u64 {
            let t = T0 + k * TICK;
            eng.push_event(SensorEvent::Imu(level_imu(t)));
            if k % 4 == 0 {
                let mut baro = baro_at(t, 0.0);
                baro.pressure_pa -= if k > 3_000 { 60.0 } else { 0.0 };
                eng.push_event(SensorEvent::Baro(baro));
            }
            if k % 100 == 0 {
                eng.push_event(SensorEvent::Gnss(east_fix(t, k as f64 * 0.2)));
            }
            let sol = eng.flush(t);
            assert_eq!(sol.integrity, IntegrityState::Nominal, "{k}");
            assert!((sol.alt_ellipsoid_m + 17.2).abs() < 0.5, "{k}: {sol:?}");
        }
    }

    /// The app is suspended for 10 s at 20 m/s, while the car slows down to 10 m/s.
    #[test]
    fn a_sensor_gap_is_bridged_honestly() {
        let mut eng = GekkZeroEngine::new(EngineConfig::default());
        let start = drive_east(&mut eng, 2_001);
        let gap = 1_000;
        let east = |k: u64| {
            let t = k.min(gap) as f64 * 0.01;
            400.0 + 20.0 * t - 0.5 * t * t + k.saturating_sub(gap) as f64 * 0.1
        };
        let mut worst_after = 0.0_f64;
        for k in 1..=3_000 {
            let t = start + k * TICK;
            if k > gap {
                eng.push_event(SensorEvent::Imu(level_imu(t)));
                if k % 100 == 0 {
                    let mut fix = east_fix(t, east(k));
                    fix.vel_enu_mps[0] = 10.0;
                    eng.push_event(SensorEvent::Gnss(fix));
                }
            }
            let sol = eng.step(t);
            let error = (east_m(&sol) - east(k)).abs();
            assert!(error < f64::from(sol.hpl_m), "{k}: {error} {sol:?}");
            assert!(
                !matches!(
                    sol.integrity,
                    IntegrityState::SuspectSpoof | IntegrityState::ConfirmedSpoof
                ),
                "{k}: {sol:?}"
            );
            if k > gap + 1_000 {
                worst_after = worst_after.max(error);
                assert_eq!(sol.integrity, IntegrityState::Nominal, "{k}");
            }
        }
        assert!(worst_after < 1.0, "{worst_after}");
    }

    /// A phone reports where the car was, up to a second ago.
    #[test]
    fn delayed_fixes_do_not_drag_the_position_back() {
        for delay in [0, 13, 45, 90] {
            let mut eng = GekkZeroEngine::new(EngineConfig::default());
            for k in 0..3_000u64 {
                let t = T0 + k * TICK;
                eng.push_event(SensorEvent::Imu(level_imu(t)));
                if k >= delay && (k - delay) % 100 == 0 {
                    let measured = k - delay;
                    eng.push_event(SensorEvent::Gnss(east_fix(
                        T0 + measured * TICK,
                        measured as f64 * 0.2,
                    )));
                }
                let sol = eng.step(t);
                if k >= 1_000 {
                    let error = east_m(&sol) - k as f64 * 0.2;
                    assert!(error.abs() < 0.3, "delay {delay} k {k}: {error}");
                    assert_eq!(sol.integrity, IntegrityState::Nominal, "{delay} {k}");
                }
            }
        }
    }

    #[test]
    fn output_carries_the_utc_of_its_own_instant() {
        let utc = 1_766_650_000_000_000_000;
        let mut eng = GekkZeroEngine::new(EngineConfig::default());
        assert_eq!(eng.step(T0).utc_ns, 0);
        let mut fix = east_fix(T0, 0.0);
        fix.utc_ns = utc;
        eng.push_event(SensorEvent::Gnss(fix));
        assert_eq!(eng.flush(T0 + 250 * TICK).utc_ns, utc + 250 * TICK);
    }

    /// Whoever forges the position also forges the time.
    #[test]
    fn a_rejected_fix_does_not_set_the_clock() {
        let mut eng = GekkZeroEngine::new(EngineConfig::default());
        let t = drive_east(&mut eng, 1_000) + TICK;
        let mut fix = east_fix(t, 5_000.0);
        fix.utc_ns += 3_600_000_000_000;
        eng.push_event(SensorEvent::Gnss(fix));
        let sol = eng.flush(t);
        assert_ne!(sol.integrity, IntegrityState::Nominal);
        assert_eq!(sol.utc_ns, t);
    }

    /// A slow IMU leaves the filter up to one of its samples behind a fix.
    #[test]
    fn a_fix_between_two_slow_imu_samples_does_not_push_the_car_ahead() {
        let mut eng = GekkZeroEngine::new(EngineConfig::default());
        for k in 0..3_000u64 {
            let t = T0 + k * TICK;
            if k % 20 == 0 {
                eng.push_event(SensorEvent::Imu(level_imu(t)));
            }
            if k % 100 == 19 {
                eng.push_event(SensorEvent::Gnss(east_fix(t, k as f64 * 0.2)));
            }
            let error = east_m(&eng.step(t)) - k as f64 * 0.2;
            assert!(k < 1_000 || error.abs() < 0.3, "{k}: {error}");
        }
    }

    /// Without a velocity, nobody knows how far the car has come since a late first fix.
    #[test]
    fn a_late_first_fix_is_as_uncertain_as_the_way_since() {
        for has_velocity in [false, true] {
            let mut eng = GekkZeroEngine::new(EngineConfig::default());
            for k in 0..3_000u64 {
                let t = T0 + k * TICK;
                eng.push_event(SensorEvent::Imu(level_imu(t)));
                if k == 600 {
                    let mut fix = east_fix(T0, 0.0);
                    fix.has_velocity = has_velocity;
                    eng.push_event(SensorEvent::Gnss(fix));
                } else if k > 600 && k % 100 == 0 {
                    eng.push_event(SensorEvent::Gnss(east_fix(t, k as f64 * 0.2)));
                }
                let sol = eng.step(t);
                if k >= 610 {
                    let error = (east_m(&sol) - k as f64 * 0.2).abs();
                    assert!(error < f64::from(sol.hpl_m), "{k}: {error} {sol:?}");
                    assert_eq!(sol.integrity, IntegrityState::Nominal, "{k}");
                }
            }
        }
    }

    /// Android hands out its last known location when positioning starts.
    #[test]
    fn a_stale_first_fix_is_ignored() {
        let mut eng = GekkZeroEngine::new(EngineConfig::default());
        let now = T0 + 7_200_000_000_000;
        eng.push_event(SensorEvent::Imu(level_imu(now)));
        eng.step(now);
        eng.push_event(SensorEvent::Gnss(east_fix(T0, -90_000.0)));
        assert_eq!(eng.flush(now + TICK).integrity, IntegrityState::Uninit);
        eng.push_event(SensorEvent::Gnss(east_fix(now + TICK, 0.0)));
        let sol = eng.flush(now + TICK);
        assert_eq!(sol.integrity, IntegrityState::Nominal);
        assert!(east_m(&sol).abs() < 0.1);
    }

    #[test]
    fn a_coarse_first_fix_is_not_an_attack() {
        let mut eng = GekkZeroEngine::new(EngineConfig::default());
        for k in 0..3_000u64 {
            let t = T0 + k * TICK;
            eng.push_event(SensorEvent::Imu(level_imu(t)));
            if k % 100 == 0 {
                let mut fix = east_fix(t, k as f64 * 0.2);
                if k == 0 {
                    fix = east_fix(t, -800.0);
                    fix.h_acc_m = 800.0;
                }
                eng.push_event(SensorEvent::Gnss(fix));
            }
            let sol = eng.step(t);
            if k > 10 {
                assert_eq!(sol.integrity, IntegrityState::Nominal, "{k}");
            }
            assert!(k < 1_000 || (east_m(&sol) - k as f64 * 0.2).abs() < 2.0);
        }
    }

    #[test]
    fn a_restarted_clock_starts_a_new_session() {
        let mut eng = GekkZeroEngine::new(EngineConfig::default());
        eng.set_transit_ambiguity(true);
        for boot in 0..2 {
            for k in 0..500 {
                let t = T0 / 2 + k * TICK;
                eng.push_event(SensorEvent::Imu(level_imu(t)));
                if k % 100 == 0 {
                    let east = f64::from(boot) * 50_000.0 + k as f64 * 0.2;
                    eng.push_event(SensorEvent::Gnss(east_fix(t, east)));
                }
                let sol = eng.step(t);
                if k > 10 {
                    assert_eq!(sol.integrity, IntegrityState::Nominal, "{boot} {k}");
                }
                assert!(sol.context_flags & context_flags::TRANSIT_AMBIGUITY != 0);
            }
        }
    }

    /// A level road east with the speed profile `accel_at(t)` from rest or `v0`; fixes at 1 Hz.
    struct Trip {
        eng: GekkZeroEngine,
        k: u64,
        position: Vec3,
        speed: f64,
        yaw: f64,
        turn_rate: f64,
        /// From the phone's to the car's axes.
        mount: Quat,
        /// Someone moves the phone (rad/s in its own axes).
        handling: Vec3,
        /// The phone swings to and fro in its holder by so much (rad/s) about Up.
        rattle: f64,
        /// The car rocks on its springs by so much (rad) about its left side, 1.5 times a second.
        rocking: f64,
        /// The host stamps motion samples up to this much (ns) after they were taken.
        max_stamp_delay_ns: u64,
        /// Climb rate (m/s) and upward acceleration (m/s²) of a vehicle that stays level.
        climb: f64,
        lift: f64,
        /// What the receiver claims on top of the truth.
        spoofed_speed: f64,
        gnss: bool,
        /// AGC level and C/N0 residual, for a receiver that reports them.
        radio: Option<(f32, f32)>,
        fixes_per_s: u64,
        has_velocity: bool,
        /// Time constant with which the receiver smooths the velocity.
        smoothing_s: f64,
        /// Up to this much is wrong with every reported velocity.
        velocity_noise: f64,
        /// This much is wrong with every reported position.
        position_error: Vec3,
        h_acc_m: f32,
        reported_velocity: Vec3,
    }

    impl Trip {
        fn new(speed: f64) -> Self {
            Self {
                eng: GekkZeroEngine::new(Self::config()),
                k: 0,
                position: Vec3::ZERO,
                speed,
                yaw: 0.0,
                turn_rate: 0.0,
                mount: Quat::IDENTITY,
                handling: Vec3::ZERO,
                rattle: 0.0,
                rocking: 0.0,
                max_stamp_delay_ns: 0,
                climb: 0.0,
                lift: 0.0,
                spoofed_speed: 0.0,
                gnss: true,
                radio: None,
                fixes_per_s: 1,
                has_velocity: true,
                smoothing_s: 0.01,
                velocity_noise: 0.0,
                position_error: Vec3::ZERO,
                h_acc_m: 3.0,
                reported_velocity: Vec3::ZERO,
            }
        }

        /// The simulated phone rides on the rear axle.
        fn config() -> EngineConfig {
            let mut cfg = EngineConfig::default();
            cfg.eskf.lever_arm_vp_v = Vec3::ZERO;
            cfg
        }

        fn mounted(speed: f64, mount: Quat) -> Self {
            Self {
                mount,
                ..Self::new(speed)
            }
        }

        fn velocity(&self, speed: f64) -> Vec3 {
            Vec3::new(libm::cos(self.yaw), libm::sin(self.yaw), 0.0).scale(speed)
        }

        /// Drive `seconds` at a constant acceleration; `check` sees every solution.
        fn drive(&mut self, seconds: f64, accel: f64, mut check: impl FnMut(&PositionSolution)) {
            for _ in 0..libm::round(seconds * 100.0) as u64 {
                self.position =
                    self.position + self.velocity(self.speed * 0.01 + 0.5 * accel * 0.0001);
                self.position.z += self.climb * 0.01;
                self.climb += self.lift * 0.01;
                self.speed += accel * 0.01;
                self.yaw += self.turn_rate * 0.01;
                self.mount = self.mount.mul(Quat::exp(self.handling.scale(0.01)));
                let t = T0 + self.k * TICK;
                // Idling engine
                let hum = 0.05 * libm::sin(self.k as f64 * 2.4);
                let force = Vec3::new(accel, self.speed * self.turn_rate, 9.7897 + self.lift);
                let to_phone = self.mount.conj().to_mat3();
                // 13 Hz
                let rattle = self.rattle * libm::sin(self.k as f64 * 0.82);
                let phase = self.k as f64 * 0.01 * ROCKING_RAD_S;
                let (dip, dip_rate) = (
                    self.rocking * libm::sin(phase),
                    self.rocking * ROCKING_RAD_S * libm::cos(phase),
                );
                let level = Quat::exp(Vec3::new(0.0, -dip, 0.0)).to_mat3();
                let force = level.mul_vec(force);
                let turn = level.mul_vec(Vec3::new(0.0, 0.0, self.turn_rate + rattle))
                    + Vec3::new(0.0, dip_rate, 0.0);
                let turn = to_phone.mul_vec(turn);
                let delay =
                    (self.k.wrapping_mul(0x9E37_79B9_7F4A_7C15) >> 40) as f64 / 16_777_216.0;
                let mut imu = level_imu(t + (delay * self.max_stamp_delay_ns as f64) as u64);
                imu.accel_mps2 = (to_phone.mul_vec(force) + Vec3::new(hum, hum, hum)).to_array();
                imu.gyro_rad_s = (turn + self.handling).to_array();
                self.eng.push_event(SensorEvent::Imu(imu));
                let v = self.velocity(self.speed + self.spoofed_speed);
                let share = if self.k == 0 {
                    1.0
                } else {
                    0.01 / self.smoothing_s
                };
                self.reported_velocity =
                    self.reported_velocity + (v - self.reported_velocity).scale(share);
                let epoch = self.k % (100 / self.fixes_per_s) == 0;
                if let (true, Some((agc, cn0))) = (epoch, self.radio) {
                    let raw = clean_raw(t, agc, cn0, 2.0);
                    self.eng.push_event(SensorEvent::RawGnss(raw));
                }
                if epoch && self.gnss {
                    let mut fix = east_fix(t, 0.0);
                    (fix.lat_deg, fix.lon_deg, fix.alt_ellipsoid_m) =
                        test_origin().enu_to_lla(self.position + self.position_error);
                    let noise = |x: u64| {
                        let hash = (self.k + x).wrapping_mul(0x9E37_79B9_7F4A_7C15) >> 40;
                        (hash as f64 / f64::from(1 << 23) - 1.0) * self.velocity_noise
                    };
                    let v = self.reported_velocity + Vec3::new(noise(1), noise(2), 0.0);
                    fix.vel_enu_mps = [v.x as f32, v.y as f32, self.climb as f32];
                    fix.has_velocity = self.has_velocity;
                    fix.h_acc_m = self.h_acc_m;
                    self.eng.push_event(SensorEvent::Gnss(fix));
                }
                self.k += 1;
                check(&self.eng.step(t));
            }
        }

        /// Second `s` on a winding road, while the signal runs ahead at `spoofed_speed`.
        fn be_pulled(&mut self, s: usize) -> IntegrityState {
            let (accel, turn_rate) = [(-1.5, 0.0), (0.0, 0.2), (1.5, 0.0), (0.0, 0.0)][s / 7 % 4];
            self.turn_rate = turn_rate;
            self.drive(1.0, accel, |_| {});
            self.position_error = self.position_error + self.velocity(self.spoofed_speed);
            self.eng.last_solution().integrity
        }

        fn speed_error(&self, sol: &PositionSolution) -> f64 {
            f64::from(sol.vel_enu_mps[0]) - self.speed
        }

        fn heading_error(&self) -> f64 {
            wrap_pi(f64::from(self.eng.last_solution().yaw_enu_rad) - self.yaw).abs()
        }

        fn mount_error(&self) -> f64 {
            assert!(self.eng.eskf.heading_known && self.eng.eskf.mount_known);
            let q = self.mount.conj().mul(self.eng.eskf.q_vp);
            2.0 * libm::acos(q.w.abs().min(1.0))
        }

        /// Acceleration (m/s²) that the levelling error of the filter feigns.
        fn tilt_error(&self) -> f64 {
            let up = self
                .mount
                .conj()
                .to_mat3()
                .mul_vec(Vec3::new(0.0, 0.0, 9.79));
            let [x, y] = self.eng.eskf.level_accel(up);
            libm::hypot(x, y)
        }

        fn horizontal_error(&self) -> f64 {
            let sol = self.eng.last_solution();
            let p = test_origin().lla_to_enu(sol.lat_deg, sol.lon_deg, sol.alt_ellipsoid_m);
            libm::hypot(p.x - self.position.x, p.y - self.position.y)
        }
    }

    fn assert_nominal(sol: &PositionSolution) {
        assert_eq!(sol.integrity, IntegrityState::Nominal, "{sol:?}");
    }

    #[test]
    fn stops_and_smooth_pull_aways_are_not_an_attack() {
        for pull_away in [0.3, 0.6, 1.2, 2.5] {
            let mut trip = Trip::new(15.0);
            trip.drive(20.0, 0.0, |_| {});
            for _ in 0..3 {
                trip.drive(trip.speed / 2.0, -2.0, assert_nominal);
                trip.speed = 0.0;
                trip.drive(3.0, 0.0, assert_nominal);
                trip.drive(7.0, 0.0, |sol| {
                    assert_nominal(sol);
                    assert_eq!(sol.nav_mode, NavMode::StationaryZupt);
                    assert!(sol.vel_enu_mps[0].abs() < 0.1, "{sol:?}");
                });
                for _ in 0..(15.0 / pull_away) as u64 {
                    trip.drive(1.0, pull_away, assert_nominal);
                    let error = trip.speed_error(trip.eng.last_solution());
                    assert!(error.abs() < 0.4, "{pull_away}: {error}");
                }
                trip.drive(10.0, 0.0, assert_nominal);
            }
        }
    }

    /// Fixes share errors for minutes, so a hundred of them are not ten times as good as one.
    #[test]
    fn averaging_does_not_remove_common_errors() {
        let mut trip = Trip::new(15.0);
        trip.position_error = Vec3::new(4.0, 3.0, 8.0);
        // The first fixes are poor. Better ones take their place.
        trip.h_acc_m = 30.0;
        trip.drive(5.0, 0.0, |_| {});
        assert!(trip.eng.common_error[0] > 15.0);
        trip.h_acc_m = 3.0;
        trip.drive(100.0, 0.0, |_| {});
        assert!(trip.eng.common_error[0] < 2.1);
        let sol = *trip.eng.last_solution();
        assert!(trip.horizontal_error() > 4.5);
        assert!(trip.horizontal_error() < f64::from(sol.hpl_m), "{sol:?}");
        assert!(sol.vpl_m > 8.0 && sol.cov_enu_m2[8] > 25.0, "{sol:?}");
        // Dead reckoning keeps the error it starts with.
        let before = trip.eng.common_error;
        trip.gnss = false;
        trip.drive(30.0, 0.0, |_| {});
        assert_eq!(trip.eng.common_error, before);
        assert!(trip.eng.last_solution().hpl_m > sol.hpl_m);
    }

    /// Noise can suggest a lag that the receiver does not have, and in a long bend nothing refutes it.
    #[test]
    fn a_doubtful_lag_does_not_bend_the_track() {
        let mut trip = Trip::new(25.0);
        trip.drive(5.0, 0.0, |_| {});
        let change = Vec3::new(0.3, 0.0, 0.0);
        trip.eng.velocity_delay.observe(change, 0.1, change);
        assert!(trip.eng.velocity_delay.seconds() > 0.4);
        trip.turn_rate = 0.05;
        trip.drive(60.0, 0.0, |_| {});
        assert!(trip.horizontal_error() < 0.5, "{}", trip.horizontal_error());
    }

    /// Only acceleration beyond what GNSS sees counts as a tilt. Ten noisy velocities a second must
    /// not make up some on a winding road.
    #[test]
    fn velocity_noise_does_not_tilt_the_level() {
        for yaw in [0.25, 0.95, 2.35] {
            let mut trip = Trip::new(20.0);
            trip.yaw = yaw;
            trip.fixes_per_s = 10;
            trip.velocity_noise = 0.35;
            for k in 0..50 {
                let t = 0.5 * f64::from(k);
                trip.turn_rate = 0.035 * libm::sin(0.12 * t);
                trip.drive(0.5, 0.2 * libm::cos(0.09 * t), |_| {});
                assert!(trip.tilt_error() < 0.3, "{yaw}: {}", trip.tilt_error());
            }
        }
    }

    /// A reference taken from the filter after the start of the deception knows nothing of it.
    #[test]
    fn a_slow_pull_is_noticed_whenever_it_begins() {
        for wait in 0..6 {
            let mut trip = Trip::new(15.0);
            for accel in [0.0, -2.0, 0.0, 2.0, 0.0] {
                trip.drive(6.0, accel, |_| {});
            }
            trip.drive(30.0 + 2.0 * f64::from(wait), 0.0, assert_nominal);
            trip.spoofed_speed = 2.5;
            let mut noticed = false;
            trip.drive(12.0, 0.0, |sol| {
                noticed |= sol.integrity == IntegrityState::SuspectSpoof;
            });
            assert!(noticed, "{wait}");
        }
    }

    /// After a minute dead reckoning is too uncertain to contradict a slow pull, but that does not
    /// make the signal true.
    #[test]
    fn a_confirmed_accusation_lasts_as_long_as_the_track() {
        for pull in [4.0, 5.0, 6.0] {
            let mut trip = Trip::new(15.0);
            let mut confirmed_s = 0;
            for s in 0..660 {
                if s == 60 {
                    trip.spoofed_speed = pull;
                }
                let confirmed = trip.be_pulled(s) == IntegrityState::ConfirmedSpoof;
                assert!(confirmed || confirmed_s == 0, "{pull}: {confirmed_s}");
                confirmed_s += u32::from(confirmed);
            }
            assert!(confirmed_s > 580, "{pull}: {confirmed_s}");
            trip.spoofed_speed = 0.0;
            trip.position_error = Vec3::ZERO;
            trip.drive(40.0, 0.0, |_| {});
            assert_nominal(trip.eng.last_solution());
        }
    }

    /// Detectors that add up or average keep the evidence of a pull for some seconds. It must not be
    /// held against the true signal that comes back, however long the pull has lasted.
    #[test]
    fn the_true_signal_is_trusted_again_after_a_pull_of_any_length() {
        for pull in [5.0, 6.5] {
            for pulled_s in [10, 28, 35, 50] {
                let mut trip = Trip::new(15.0);
                trip.velocity_noise = 0.3;
                // Even driving, so that dead reckoning drifts as it does on a motorway.
                let second = |trip: &mut Trip| {
                    trip.drive(1.0, 0.0, |_| {});
                    trip.position_error = trip.position_error + trip.velocity(trip.spoofed_speed);
                    trip.eng.last_solution().integrity
                };
                for s in 0..60 {
                    trip.be_pulled(s);
                }
                trip.spoofed_speed = pull;
                let mut confirmed = false;
                for _ in 0..pulled_s {
                    confirmed |= second(&mut trip) == IntegrityState::ConfirmedSpoof;
                }
                assert!(confirmed, "{pull} m/s for {pulled_s} s");
                trip.spoofed_speed = 0.0;
                trip.position_error = Vec3::ZERO;
                for _ in 0..30 {
                    second(&mut trip);
                }
                let sol = trip.eng.last_solution();
                assert_eq!(
                    trip.eng.fsm.state,
                    IntegrityState::Nominal,
                    "{pull} m/s for {pulled_s} s: {sol:?}"
                );
                assert!(trip.horizontal_error() < 10.0, "{sol:?}");
            }
        }
    }

    /// A pull does not end because its position hops on, or because it slows down a little.
    #[test]
    fn a_pull_that_jumps_stays_accused() {
        for (hop, slower) in [(120.0, 5.0), (0.0, 3.5), (120.0, 3.5)] {
            let mut trip = Trip::new(15.0);
            for s in 0..60 {
                trip.be_pulled(s);
            }
            trip.spoofed_speed = 5.0;
            for s in 60..100 {
                trip.be_pulled(s);
            }
            trip.position_error = trip.position_error + trip.velocity(hop);
            trip.spoofed_speed = slower;
            for s in 100..160 {
                let state = trip.be_pulled(s);
                assert_eq!(state, IntegrityState::ConfirmedSpoof, "{hop} {slower} {s}");
            }
        }
    }

    /// Dead reckoning goes on with the velocity, and so stays exact enough to refuse the position.
    /// The filter blames its tilt for a pull this slow and follows it. It must not stay there.
    #[test]
    fn a_slow_pull_does_not_take_the_position_along() {
        for speed in [2.0, 3.0] {
            for velocity_noise in [0.0, 0.3] {
                let mut trip = Trip::new(15.0);
                trip.velocity_noise = velocity_noise;
                let second = |trip: &mut Trip, s: usize| {
                    trip.drive(1.0, [-1.0, 0.0, 1.0, 0.0][s / 7 % 4], |_| {});
                    trip.position_error.x += trip.spoofed_speed;
                    let trusted = trip.eng.last_solution().integrity == IntegrityState::Nominal;
                    (trusted, trip.horizontal_error())
                };
                for s in 0..66 {
                    second(&mut trip, s);
                }
                trip.spoofed_speed = speed;
                for s in 66..146 {
                    let (trusted, error) = second(&mut trip, s);
                    assert!(error < 100.0, "{speed} m/s, {s}: {error}");
                    assert!(!trusted || error < 80.0, "{speed} m/s, {s}: {error}");
                }
            }
        }
    }

    /// Whoever carries the phone about drives up the uncertainty of dead reckoning until any position
    /// fits. That proves none.
    #[test]
    fn a_refused_position_is_not_accepted_later() {
        for outage_s in [0.0, 60.0] {
            let mut trip = Trip::new(0.0);
            trip.rocking = 0.05;
            trip.drive(30.0, 0.0, |_| {});
            trip.position_error = Vec3::new(180.0, 0.0, 0.0);
            trip.drive(5.0, 0.0, |_| {});
            trip.gnss = false;
            trip.drive(outage_s, 0.0, |_| {});
            trip.gnss = true;
            for s in 0..600 {
                trip.drive(1.0, 0.0, |_| {});
                let sol = trip.eng.last_solution();
                let covered = trip.horizontal_error() < f64::from(sol.hpl_m).max(50.0);
                assert!(
                    covered || sol.integrity != IntegrityState::Nominal,
                    "{s}: {sol:?}"
                );
            }
            // The true position is proven once the signal drives and stops with the car.
            trip.position_error = Vec3::ZERO;
            trip.rocking = 0.0;
            for accel in [[0.0, 1.5, 0.0, -1.5]; 4].into_iter().flatten() {
                trip.drive(10.0, accel, |_| {});
            }
            assert_nominal(trip.eng.last_solution());
            assert!(trip.horizontal_error() < 5.0, "{}", trip.horizontal_error());
            assert!(trip.eng.last_solution().hpl_m < 50.0);
        }
    }

    /// Before the first drive no heading tells in which direction the phone should have felt a push,
    /// but it should have felt one.
    #[test]
    fn a_signal_that_drives_off_without_the_phone_is_noticed() {
        let mut trip = Trip::new(0.0);
        trip.rocking = 0.05;
        trip.drive(30.0, 0.0, |_| {});
        for s in 0..120 {
            trip.spoofed_speed = f64::min(0.5 * f64::from(s), 5.0);
            trip.position_error = trip.position_error + Vec3::new(trip.spoofed_speed, 0.0, 0.0);
            trip.drive(1.0, 0.0, |_| {});
            let sol = trip.eng.last_solution();
            let far = trip.horizontal_error() > 50.0;
            assert!(
                !far || sol.integrity != IntegrityState::Nominal,
                "{s}: {sol:?}"
            );
        }
        assert!(
            trip.horizontal_error() < 50.0,
            "{}",
            trip.horizontal_error()
        );
    }

    #[test]
    fn a_false_position_does_not_discredit_a_true_velocity() {
        let mut trip = Trip::new(15.0);
        trip.drive(60.0, 0.0, |_| {});
        trip.position_error = Vec3::new(0.0, 150.0, 0.0);
        for s in 0..300 {
            trip.drive(1.0, 0.0, |_| {});
            let sol = trip.eng.last_solution();
            assert_ne!(sol.integrity, IntegrityState::Nominal, "{s}");
            assert!(sol.hpl_m < 250.0, "{s}: {sol:?}");
            assert!(trip.horizontal_error() < 30.0, "{s}: {sol:?}");
        }
    }

    /// The receiver was wrong about its velocity for a while. A pull would go on at the stop.
    #[test]
    fn a_wrongly_accused_signal_is_cleared_at_the_next_stop() {
        let mut trip = Trip::new(15.0);
        trip.drive(60.0, 0.0, |_| {});
        for error in [5.0, 4.0, 3.0, 2.0, 1.0, 0.0] {
            for step in 0..5 {
                trip.spoofed_speed = f64::max(error - 0.2 * f64::from(step), 0.0);
                trip.drive(1.0, 0.0, |_| {});
            }
        }
        trip.drive(60.0, 0.0, |_| {});
        let state = trip.eng.last_solution().integrity;
        assert_eq!(state, IntegrityState::ConfirmedSpoof);
        trip.drive(10.0, -1.5, |_| {});
        trip.drive(10.0, 0.0, |_| {});
        trip.drive(10.0, 1.5, |_| {});
        trip.drive(30.0, 0.0, |_| {});
        assert_nominal(trip.eng.last_solution());
    }

    #[test]
    fn spoofed_velocity_cannot_toggle_airborne_cabin_or_wipe_height_pairs() {
        let mut trip = Trip::new(15.0);
        trip.drive(130.0, 0.0, |_| {});
        let sol = trip.eng.last_solution();
        assert_eq!(sol.context_flags & context_flags::AIRBORNE_CABIN, 0);
        let t = trip.k * 10_000_000 + 1_000_000_000;
        let mut spoof = east_fix(t, 80.0);
        spoof.is_mock_or_simulated = true;
        assert!(trip.eng.push_event(SensorEvent::Gnss(spoof)));
        let sol = trip.eng.flush(t);
        assert_eq!(sol.integrity, IntegrityState::ConfirmedSpoof);
        assert_eq!(sol.context_flags & context_flags::AIRBORNE_CABIN, 0);
    }

    #[test]
    fn vetoed_jump_does_not_clear_accused_track() {
        let mut trip = Trip::new(15.0);
        for s in 0..100 {
            if s == 60 {
                trip.spoofed_speed = 5.0;
            }
            trip.be_pulled(s);
        }
        assert_eq!(
            trip.eng.last_solution().integrity,
            IntegrityState::ConfirmedSpoof
        );
        let t = trip.k * 10_000_000 + 1_000_000_000;
        assert!(trip.eng.track.is_accused(t));
        let mut teleport = east_fix(t, 15.0);
        (teleport.lat_deg, teleport.lon_deg, teleport.alt_ellipsoid_m) =
            test_origin().enu_to_lla(trip.position + Vec3::new(5_000.0, 0.0, 0.0));
        teleport.is_mock_or_simulated = true;
        assert!(trip.eng.push_event(SensorEvent::Gnss(teleport)));
        let sol = trip.eng.flush(t);
        assert_eq!(sol.integrity, IntegrityState::ConfirmedSpoof);
        assert!(trip.eng.track.is_accused(t));
    }

    #[test]
    fn osnma_proof_clears_accused_track_without_stops() {
        let mut trip = Trip::new(15.0);
        for s in 0..100 {
            if s == 60 {
                trip.spoofed_speed = 5.0;
            }
            trip.be_pulled(s);
        }
        assert_eq!(
            trip.eng.last_solution().integrity,
            IntegrityState::ConfirmedSpoof
        );
        // Feed 4 clean OSNMA-verified epochs while continuing straight with no stops.
        let mut t = trip.k * 10_000_000 + 1_000_000_000;
        for _ in 0..4 {
            t += 1_000_000_000;
            let mut raw = clean_raw(t, 0.0, 0.0, 2.0);
            raw.osnma_status = 1;
            let mut fix = east_fix(t, 20.0);
            (fix.lat_deg, fix.lon_deg, fix.alt_ellipsoid_m) =
                test_origin().enu_to_lla(trip.position + trip.position_error);
            trip.eng.push_event(SensorEvent::RawGnss(raw));
            trip.eng.push_event(SensorEvent::Gnss(fix));
            trip.eng.flush(t);
        }
        assert!(!trip.eng.track.is_accused(t));
    }

    /// Wrong headings used to end in an accusation for good, with a car at 1000 m/s.
    #[test]
    fn a_wrong_heading_is_overcome() {
        for error in [0.3, 1.0, 2.0, 3.0] {
            let mut trip = Trip::new(15.0);
            for accel in [0.0, -2.0, 0.0, 2.0, 0.0, 0.0, 0.0] {
                trip.drive(6.0, accel, |_| {});
            }
            assert!(trip.heading_error() < 0.05, "{}", trip.heading_error());
            trip.eng.eskf.q_np = Quat::from_yaw(error).mul(trip.eng.eskf.q_np);
            let (mut accused, mut longest) = (0, 0);
            for (accel, turn_rate) in [(-1.5, 0.0), (0.0, 0.2), (1.5, 0.0), (0.0, 0.0)].repeat(10) {
                trip.turn_rate = turn_rate;
                trip.drive(7.0, accel, |sol| {
                    let trusted = sol.integrity == IntegrityState::Nominal;
                    accused = if trusted { 0 } else { accused + 1 };
                    longest = longest.max(accused);
                });
            }
            assert!(longest > 0 && longest < 8_000, "{error}: {longest}");
            assert_nominal(trip.eng.last_solution());
            assert!(trip.eng.last_solution().hpl_is_overbound);
            assert!(trip.heading_error() < 0.05, "{}", trip.heading_error());
            assert!(trip.horizontal_error() < 3.0, "{}", trip.horizontal_error());
        }
    }

    /// A reference that drifts because of a levelling error must not contradict a car that stands.
    #[test]
    fn a_standing_car_is_not_accused() {
        for error in [Vec3::new(0.03, 0.0, 0.0), Vec3::new(0.0, 0.03, 0.0)] {
            let mut trip = Trip::new(15.0);
            for accel in [0.0, -1.0, 0.0, 1.0, 0.0] {
                trip.drive(6.0, accel, |_| {});
            }
            trip.drive(10.0, -1.5, |_| {});
            trip.eng.eskf.q_np = Quat::exp(error).mul(trip.eng.eskf.q_np);
            trip.eng.sync_shadows();
            trip.drive(30.0, 0.0, assert_nominal);
        }
    }

    /// An aircraft does not move the way it points. A fast train does, which helps it in tunnels.
    #[test]
    fn a_flight_is_not_an_attack() {
        for flies in [true, false] {
            let mut trip = Trip::new(15.0);
            for accel in [0.0, -1.0, 0.0] {
                trip.drive(6.0, accel, |_| {});
            }
            trip.drive(35.0, 2.0, |_| {});
            if flies {
                trip.lift = 1.2;
            }
            trip.drive(8.0, 0.5, assert_nominal);
            trip.lift = 0.0;
            trip.drive(120.0, 0.5 * f64::from(u8::from(flies)), assert_nominal);
            assert!(trip.horizontal_error() < 5.0, "{}", trip.horizontal_error());
            trip.gnss = false;
            trip.drive(10.0, 0.0, |_| {});
            assert_eq!(trip.eng.is_carried(), flies);
        }
    }

    /// False signals last for hours in some regions.
    #[test]
    fn patience_does_not_turn_a_false_signal_into_a_true_one() {
        for moving in [0.0, 1.0] {
            let mut trip = Trip::new(15.0 * moving);
            let drive = |trip: &mut Trip, rounds: usize| {
                let mut nominal_samples = 0;
                for (accel, turn_rate) in
                    [(-1.5, 0.0), (0.0, 0.2), (1.5, 0.0), (0.0, 0.0)].repeat(rounds)
                {
                    trip.turn_rate = turn_rate * moving;
                    trip.drive(7.0, accel * moving, |sol| {
                        nominal_samples += u32::from(sol.integrity == IntegrityState::Nominal);
                    });
                }
                nominal_samples
            };
            drive(&mut trip, 2);
            assert_nominal(trip.eng.last_solution());
            trip.position_error = Vec3::new(4_000.0, -3_000.0, 0.0);
            let nominal_samples = drive(&mut trip, 25);
            assert!(
                nominal_samples < 100,
                "unexpected nominal samples during simulated offset: {nominal_samples}"
            );
            trip.position_error = Vec3::ZERO;
            drive(&mut trip, 5);
            assert_nominal(trip.eng.last_solution());
            assert!(trip.horizontal_error() < 3.0, "{}", trip.horizontal_error());
        }
    }

    /// Played back later, a drive may speed up where the car brakes, as if the heading were wrong by
    /// half a turn. But it does not turn where the car turns.
    #[test]
    fn a_recorded_signal_does_not_refute_the_heading() {
        let mut trip = Trip::new(15.0);
        let mut recorded = [(Vec3::ZERO, Vec3::ZERO); 14];
        for s in 0..400 {
            let (accel, turn_rate) = [(-1.5, 0.0), (0.0, 0.2), (1.5, 0.0), (0.0, 0.0)][s / 7 % 4];
            trip.turn_rate = turn_rate;
            let now = (trip.position, trip.velocity(trip.speed));
            let (position, velocity) = core::mem::replace(&mut recorded[s % 14], now);
            if s >= 56 {
                trip.gnss = false;
                let mut fix = east_fix(T0 + trip.k * TICK, 0.0);
                (fix.lat_deg, fix.lon_deg, _) = test_origin().enu_to_lla(position);
                fix.vel_enu_mps = [velocity.x as f32, velocity.y as f32, 0.0];
                trip.eng.push_event(SensorEvent::Gnss(fix));
            }
            trip.drive(1.0, accel, |_| {});
            let trusted = trip.eng.last_solution().integrity == IntegrityState::Nominal;
            assert!(!trusted || s < 60, "{s}");
        }
    }

    /// After minutes of dead reckoning a phone is lost itself, and GNSS may be right.
    #[test]
    fn an_accusation_does_not_last_for_ever() {
        // A car that was towed, a deception that will not end, or the end of one that placed the car
        // in another country.
        for distance_m in [3_000.0, 1_000_000.0] {
            let mut trip = Trip::new(0.0);
            trip.drive(20.0, 0.0, |_| {});
            assert!(trip.eng.last_solution().hpl_is_overbound);
            trip.position = Vec3::new(distance_m, 0.0, 0.0);
            for s in 0..350 {
                trip.drive(1.0, 0.0, |_| {});
                let sol = trip.eng.last_solution();
                assert_ne!(sol.integrity, IntegrityState::Nominal, "{s}");
                // The new start is used, but not proven yet.
                assert!(s <= 301 || sol.hpl_m > 1_000.0, "{s}: {sol:?}");
            }
            assert!(trip.horizontal_error() < 3.0, "{}", trip.horizontal_error());
            // The signal moves with the phone.
            trip.drive(10.0, 1.5, |_| {});
            trip.drive(10.0, 0.0, |_| {});
            assert_nominal(trip.eng.last_solution());
            assert!(trip.eng.last_solution().hpl_m < 50.0);
            // In the second case the position is false, so there is no bound to promise.
            assert!(!trip.eng.last_solution().hpl_is_overbound);
        }
    }

    #[test]
    fn dead_reckoning_never_starts_at_a_mock_location() {
        let mut trip = Trip::new(0.0);
        trip.drive(20.0, 0.0, |_| {});
        trip.gnss = false;
        for _ in 0..320 {
            let mut fix = east_fix(T0 + trip.k * TICK, 3_000.0);
            fix.is_mock_or_simulated = true;
            trip.eng.push_event(SensorEvent::Gnss(fix));
            trip.drive(1.0, 0.0, |_| {});
        }
        assert!(trip.horizontal_error() < 5.0, "{}", trip.horizontal_error());
    }

    /// Every outage drives the uncertainty up, but not so far that any position fits.
    #[test]
    fn a_signal_that_comes_back_elsewhere_is_refused() {
        for outage_s in [3.0, 5.0, 10.0, 60.0] {
            for offset_m in [0.0, 5_000.0] {
                let mut trip = Trip::new(15.0);
                trip.drive(30.0, 0.0, |_| {});
                trip.gnss = false;
                trip.drive(outage_s, 0.0, |_| {});
                trip.gnss = true;
                trip.position_error = Vec3::new(offset_m, 0.0, 0.0);
                let mut trusted = false;
                trip.drive(60.0, 0.0, |sol| {
                    trusted |= sol.integrity == IntegrityState::Nominal;
                });
                assert_eq!(trusted, offset_m == 0.0, "{outage_s} {offset_m}");
            }
        }
    }

    #[test]
    fn a_disputed_multipath_velocity_needs_nominal_recovery() {
        let mut eng = GekkZeroEngine::new(EngineConfig {
            mount: Some(Quat::IDENTITY),
            ..EngineConfig::default()
        });
        let clean_epochs = u64::from(eng.fsm.cfg.multipath_clear_epochs);
        // A disputed fix, one clean raw epoch, then multipath again.
        let start = 15;
        let last_bad = start + 2;
        for s in 0..=last_bad + clean_epochs {
            let t = T0 + s * 1_000_000_000;
            let mut fix = east_fix(t, s as f64 * 20.0);
            if (start..=last_bad).contains(&s) {
                fix.h_acc_m = 12.0;
                fix.vel_enu_mps[0] += 2.0;
            }
            let raw = if s == start || s == last_bad {
                clean_raw(t, 34.0, -6.5, 4.0)
            } else {
                clean_raw(t, 34.0, 0.0, 2.0)
            };
            eng.push_event(SensorEvent::Imu(level_imu(t)));
            eng.push_event(SensorEvent::RawGnss(raw));
            eng.push_event(SensorEvent::Gnss(fix));
            let sol = eng.flush(t);
            if (start..last_bad + clean_epochs).contains(&s) {
                assert_eq!(sol.integrity, IntegrityState::DegradedMultipath, "{s}");
                assert!(eng.multipath_velocity_disputed, "{s}");
            } else if s == last_bad + clean_epochs {
                assert_eq!(sol.integrity, IntegrityState::Nominal);
                assert!(!eng.multipath_velocity_disputed);
            }
            for k in 1..100 {
                let now = t + k * TICK;
                eng.push_event(SensorEvent::Imu(level_imu(now)));
                eng.step(now);
            }
        }
    }

    /// After a jam of one second the position may be a little off, but not by 25 m each time.
    #[test]
    fn short_jams_do_not_excuse_steps() {
        let mut trip = Trip::new(15.0);
        trip.radio = Some((0.0, 0.0));
        trip.drive(60.0, 0.0, |_| {});
        for _ in 0..10 {
            (trip.radio, trip.gnss) = (Some((-6.0, -13.0)), false);
            trip.drive(1.0, 0.0, |_| {});
            (trip.radio, trip.gnss) = (Some((0.0, 0.0)), true);
            trip.position_error.x += 25.0;
            trip.drive(8.0, 0.0, |_| {});
            assert!(trip.horizontal_error() < 30.0);
        }
    }

    /// The last fix before a tunnel is often a jammed one.
    #[test]
    fn a_long_tunnel_is_no_reason_to_start_again() {
        let mut trip = Trip::new(15.0);
        for accel in [0.0, -2.0, 0.0, 2.0, 0.0] {
            trip.drive(6.0, accel, |_| {});
        }
        trip.radio = Some((34.0, 0.0));
        trip.drive(3.0, 0.0, assert_nominal);
        trip.radio = Some((14.0, -15.0));
        trip.drive(2.0, 0.0, |_| {});
        assert_eq!(trip.eng.fsm.state, IntegrityState::JammedDenied);
        trip.gnss = false;
        trip.drive(310.0, 0.0, |_| {});
        trip.gnss = true;
        trip.radio = Some((34.0, 0.0));
        trip.drive(2.0, 0.0, |_| {});
        assert!(trip.eng.eskf.heading_known);
    }

    /// The app was asleep, the car drove on, stopped, or came back.
    #[test]
    fn waking_up_after_a_long_sleep_is_not_an_attack() {
        for (asleep_s, moved) in [
            (600, Vec3::new(5_000.0, 3_000.0, 0.0)),
            (3_600, Vec3::new(20_000.0, -30_000.0, 0.0)),
            (3_600, Vec3::ZERO),
            (14_400, Vec3::new(-150_000.0, 100_000.0, 0.0)),
        ] {
            let mut trip = Trip::new(12.0);
            for accel in [0.0, -1.5, 0.0, 1.5, 0.0] {
                trip.drive(6.0, accel, |_| {});
            }
            trip.k += asleep_s * 100;
            trip.position = trip.position + moved;
            trip.yaw += 2.0;
            for (accel, turn_rate) in [(1.5, 0.0), (0.0, 0.2), (-1.5, 0.0), (0.0, -0.2)] {
                trip.turn_rate = turn_rate;
                trip.drive(5.0, accel, |sol| {
                    let accused = matches!(
                        sol.integrity,
                        IntegrityState::SuspectSpoof | IntegrityState::ConfirmedSpoof
                    );
                    assert!(!accused, "{asleep_s}: {sol:?}");
                });
            }
            assert_nominal(trip.eng.last_solution());
            let error = trip.horizontal_error();
            assert!(error < 5.0, "{asleep_s}: {error}");
        }
    }

    #[test]
    fn a_diverged_filter_starts_anew() {
        let nonsense: [fn(&mut FejEskf); 4] = [
            |eskf| eskf.cov[0][3] = f64::NAN,
            |eskf| eskf.cov[2][2] = 1e20,
            |eskf| eskf.p.z = 1e9,
            |eskf| eskf.v.x = 1e6,
        ];
        for (i, diverge) in nonsense.into_iter().enumerate() {
            let mut trip = Trip::new(12.0);
            trip.drive(5.3, 0.0, |_| {});
            diverge(&mut trip.eng.eskf);
            let mut breaks = 0;
            trip.drive(0.5, 0.0, |sol| {
                breaks += u32::from(sol.continuity_break);
                let lost = sol.hpl_m > 1e6 && sol.vpl_m > 1e6;
                assert!(lost && sol.hpl_m.is_finite(), "{i}: {sol:?}");
            });
            assert_eq!(breaks, 1);
            trip.drive(5.0, 0.0, |_| {});
            let sol = trip.eng.last_solution();
            assert_nominal(sol);
            assert!(sol.hpl_m < 30.0, "{i}: {sol:?}");
            assert!(trip.horizontal_error() < 2.0, "{i}");
        }
    }

    #[test]
    fn a_new_receiver_gain_is_not_an_attack() {
        for step_db in [-1.6, -2.0, -4.0] {
            let mut trip = Trip::new(15.0);
            trip.radio = Some((34.0, 0.0));
            trip.drive(20.0, 0.0, |_| {});
            trip.radio = Some((34.0 + step_db, 0.3));
            for accel in [0.0, 1.5, 0.0, -1.5] {
                trip.drive(10.0, accel, assert_nominal);
            }
        }
    }

    #[test]
    fn a_signal_that_flickers_at_the_tunnel_exit_is_not_an_attack() {
        let mut trip = Trip::new(20.0);
        trip.drive(20.0, 0.0, |_| {});
        for (gnss, seconds) in [(false, 40.0), (true, 3.0), (false, 6.0), (true, 10.0)] {
            trip.gnss = gnss;
            trip.drive(seconds, 0.0, |sol| {
                assert!(sol.integrity != IntegrityState::SuspectSpoof, "{sol:?}");
            });
        }
        assert_nominal(trip.eng.last_solution());
    }

    /// While the car accelerates, the first fix finds a phone that seems to lean back by 12°.
    #[test]
    fn a_start_on_the_accelerator_is_not_an_attack() {
        for accel in [-2.0, 2.0] {
            let mut trip = Trip::new(20.0);
            trip.drive(1.0, accel, |_| {});
            trip.drive(5.0, accel, assert_nominal);
            trip.drive(60.0, 0.0, assert_nominal);
        }
    }

    #[test]
    fn an_evenly_creeping_car_is_not_at_rest() {
        let mut trip = Trip::new(1.5);
        trip.drive(1.0, 0.0, |_| {});
        trip.drive(60.0, 0.0, |sol| {
            assert_nominal(sol);
            assert_ne!(sol.nav_mode, NavMode::StationaryZupt);
        });
    }

    /// It feels almost like one that stands.
    #[test]
    fn a_car_that_creeps_in_a_queue_is_not_at_rest() {
        for sway in [0.4, 0.5, 0.8] {
            let mut trip = Trip::mounted(sway / 0.9, mountings()[0]);
            trip.velocity_noise = 0.1;
            for k in 0..360 {
                let accel = sway * libm::cos(0.9 * 0.25 * f64::from(k));
                trip.drive(0.25, accel, |sol| {
                    assert_ne!(sol.nav_mode, NavMode::StationaryZupt, "{sway}: {k}");
                });
            }
        }
    }

    /// At a slow walk it feels the same. GNSS can see it move, but not at a speed as low as its errors.
    #[test]
    fn a_creeping_car_is_not_certain_to_stand() {
        for (speed, seconds, rests) in [(0.25, 2.5, true), (0.35, 4.0, false), (0.4, 4.0, false)] {
            let mut trip = Trip::new(15.0 + speed);
            for accel in [0.0, -1.0, 0.0, 1.0, 0.0] {
                trip.drive(6.0, accel, |_| {});
            }
            trip.drive(10.0, -1.5, |_| {});
            trip.drive(seconds, 0.0, |_| {});
            assert_eq!(trip.eng.rest.is_resting(), rests, "{speed}");
            let error = trip.speed_error(trip.eng.last_solution());
            let std = libm::sqrt(trip.eng.eskf.cov[3][3]);
            assert!(error.abs() < 2.0 * std, "{speed}: {error} +- {std}");
        }
    }

    #[test]
    fn a_parked_car_that_is_said_to_drive_raises_the_alarm() {
        // Too slow for the velocity gate, so that the standstill has to tell.
        for spoofed_speed in [2.0, 3.0] {
            let mut trip = Trip::new(0.0);
            trip.drive(20.0, 0.0, |_| {});
            assert_eq!(trip.eng.last_solution().nav_mode, NavMode::StationaryZupt);
            trip.spoofed_speed = spoofed_speed;
            let mut reasons = 0;
            trip.drive(10.0, 0.0, |sol| reasons |= sol.active_fault_reasons);
            let sol = trip.eng.last_solution();
            assert_eq!(sol.integrity, IntegrityState::ConfirmedSpoof);
            assert!(reasons & fault_reasons::ZUPT_GNSS_CONFLICT != 0);
            assert!(sol.vel_enu_mps[0].abs() < 0.1, "{sol:?}");
        }
    }

    /// 0.12 m/s² is hard to tell from a car that sits a little askew.
    #[test]
    fn a_very_gentle_pull_away_is_noticed_in_the_end() {
        let mut trip = Trip::new(0.0);
        trip.drive(20.0, 0.0, |_| {});
        trip.drive(60.0, 0.12, assert_nominal);
        let error = trip.speed_error(trip.eng.last_solution());
        assert!(error.abs() < 0.4, "{error}");
    }

    /// 1°/s, a cheap gyro that nobody calibrated.
    #[test]
    fn a_gyro_bias_does_not_hide_a_standstill() {
        let mut eng = GekkZeroEngine::new(EngineConfig::default());
        for k in 0..2_000u64 {
            let t = T0 + k * TICK;
            let mut imu = level_imu(t);
            imu.gyro_rad_s = [0.0, 0.0, 0.0175];
            eng.push_event(SensorEvent::Imu(imu));
            if k % 100 == 0 {
                let mut fix = east_fix(t, 0.0);
                fix.vel_enu_mps = [0.0; 3];
                eng.push_event(SensorEvent::Gnss(fix));
            }
            eng.step(t);
        }
        let yaw = eng.last_solution().yaw_enu_rad;
        assert_eq!(eng.last_solution().nav_mode, NavMode::StationaryZupt);
        let bias = eng.eskf.b_g + eng.eskf.tco_bg;
        assert!((bias.z - 0.0175).abs() < 0.001, "{bias:?}");
        assert!(yaw.abs() < 0.1, "{yaw}");
    }

    /// Without a velocity in the first fix the car may do 70 km/h although all is quiet.
    #[test]
    fn a_first_fix_without_velocity_does_not_mean_rest() {
        let mut eng = GekkZeroEngine::new(EngineConfig::default());
        for k in 0..3_000u64 {
            let t = T0 + k * TICK;
            eng.push_event(SensorEvent::Imu(level_imu(t)));
            if k % 100 == 0 {
                let mut fix = east_fix(t, k as f64 * 0.2);
                fix.has_velocity = k > 0;
                eng.push_event(SensorEvent::Gnss(fix));
            }
            let sol = eng.step(t);
            if k > 10 {
                assert_nominal(&sol);
            }
            assert!(k < 1_000 || (east_m(&sol) - k as f64 * 0.2).abs() < 2.0);
        }
    }

    /// A traffic jam in a tunnel: each stop resets the speed error.
    #[test]
    fn stops_are_found_without_gnss() {
        let mut trip = Trip::new(0.0);
        trip.drive(10.0, 0.0, |_| {});
        trip.drive(10.0, 1.5, |_| {});
        trip.drive(20.0, 0.0, |_| {});
        trip.gnss = false;
        for _ in 0..8 {
            trip.drive(trip.speed / 1.5, -1.5, |_| {});
            trip.speed = 0.0;
            trip.drive(10.0, 0.0, |_| {});
            assert_eq!(trip.eng.last_solution().nav_mode, NavMode::StationaryZupt);
            trip.drive(8.0, 1.0, |_| {});
            assert!(trip.speed_error(trip.eng.last_solution()).abs() < 0.5);
        }
    }

    /// Portrait and landscape in a holder that faces the driver, flat but askew, in a cup holder.
    fn mountings() -> [Quat; 4] {
        let facing_driver = Quat::from_mat3(Mat3([
            [0.0, 0.0, -1.0], // The back of the phone points forward,
            [-1.0, 0.0, 0.0], // its right side to the right,
            [0.0, 1.0, 0.0],  // its top up.
        ]));
        let roll = |angle: f64| Quat::exp(Vec3::new(angle, 0.0, 0.0));
        [
            facing_driver,
            roll(1.5).mul(facing_driver),
            Quat::from_yaw(2.4),
            Quat::exp(Vec3::new(0.0, -0.5, 0.0)).mul(Quat::from_yaw(-1.9)),
        ]
    }

    #[test]
    fn any_mounting_is_found_and_carries_through_a_tunnel() {
        for mount in mountings() {
            let mut trip = Trip::mounted(8.0, mount);
            trip.yaw = 1.0;
            trip.drive(5.0, 0.0, |_| {});
            // Until then the course is the best guess.
            assert!(!trip.eng.eskf.mount_known);
            assert!(trip.heading_error() < 0.05, "{}", trip.heading_error());
            trip.drive(5.0, 1.5, assert_nominal);
            trip.drive(10.0, 0.0, assert_nominal);
            trip.turn_rate = -0.2;
            trip.drive(8.0, 0.0, assert_nominal);
            trip.turn_rate = 0.0;
            trip.drive(40.0, 0.0, assert_nominal);
            assert!(trip.mount_error() < 0.05, "{}", trip.mount_error());
            assert!(trip.heading_error() < 0.05, "{}", trip.heading_error());

            trip.gnss = false;
            trip.drive(5.0, 0.0, |_| {});
            trip.turn_rate = 0.2;
            trip.drive(8.0, 0.0, |_| {});
            trip.turn_rate = 0.0;
            trip.drive(17.0, 0.0, |_| {});
            // 460 m, with a bend
            assert!(trip.horizontal_error() < 5.0, "{}", trip.horizontal_error());
            assert!(trip.heading_error() < 0.05, "{}", trip.heading_error());
        }
    }

    #[test]
    fn a_parked_start_tells_nothing_until_the_car_moves() {
        for mount in mountings() {
            let mut trip = Trip::mounted(0.0, mount);
            trip.drive(1.0, 0.0, |_| {});
            trip.drive(30.0, 0.0, assert_nominal);
            assert!(!trip.eng.eskf.heading_known);
            trip.drive(8.0, 1.5, assert_nominal);
            trip.drive(5.0, 0.0, assert_nominal);
            assert!(trip.mount_error() < 0.05, "{}", trip.mount_error());
        }
    }

    #[test]
    fn the_heading_is_found_with_any_receiver() {
        for (fixes_per_s, has_velocity, smoothing_s) in [
            (1, false, 0.01),
            (1, true, 0.7),
            (5, true, 0.01),
            (10, true, 0.01),
            (10, true, 0.7),
            (10, false, 0.01),
        ] {
            let mut trip = Trip::mounted(8.0, mountings()[1]);
            trip.fixes_per_s = fixes_per_s;
            trip.has_velocity = has_velocity;
            trip.smoothing_s = smoothing_s;
            trip.yaw = -2.0;
            trip.drive(15.0, 0.0, |_| {});
            trip.drive(5.0, 2.0, assert_nominal);
            trip.drive(5.0, -2.0, assert_nominal);
            trip.drive(20.0, 0.0, assert_nominal);
            assert!(trip.tilt_error() < 0.05, "{}", trip.tilt_error());
            assert!(trip.mount_error() < 0.05, "{}", trip.mount_error());
        }
    }

    #[test]
    fn ten_fixes_a_second_do_not_feign_certainty() {
        let hpl = |fixes_per_s| {
            let mut trip = Trip::new(20.0);
            trip.fixes_per_s = fixes_per_s;
            trip.drive(30.0, 0.0, |_| {});
            trip.eng.last_solution().hpl_m
        };
        let (slow, fast) = (hpl(1), hpl(10));
        assert!((0.85..1.15).contains(&(fast / slow)), "{fast} vs {slow}");
    }

    /// A velocity that lags behind says that a car which speeds up is still slow.
    #[test]
    fn a_smoothed_velocity_is_not_an_attack() {
        for fixes_per_s in [1, 10] {
            let mut trip = Trip::new(15.0);
            trip.fixes_per_s = fixes_per_s;
            trip.smoothing_s = 0.6;
            trip.drive(20.0, 0.0, |_| {});
            for (brake_s, accel) in [(4.0, 2.0), (5.0, 2.5), (5.0, 2.5)] {
                trip.drive(brake_s, -3.0, assert_nominal);
                trip.drive(6.0, 0.0, assert_nominal);
                trip.drive(6.0, accel, assert_nominal);
                trip.drive(15.0, 0.0, assert_nominal);
                let error = trip.speed_error(trip.eng.last_solution());
                assert!(error.abs() < 0.3, "{error}");
            }
            let delay_s = trip.eng.velocity_delay.seconds();
            assert!((delay_s - 0.5).abs() < 0.15, "{delay_s}");
        }
    }

    /// An even acceleration must not pass for a levelling error.
    #[test]
    fn a_pull_away_right_after_the_first_fix_keeps_the_level() {
        for mount in mountings() {
            for (smoothing_s, max_tilt) in [(0.01, 0.05), (1.0, 0.3)] {
                let mut trip = Trip::mounted(3.0, mount);
                trip.smoothing_s = smoothing_s;
                trip.drive(4.0, 0.0, |_| {});
                for _ in 0..12 {
                    trip.drive(1.0, 1.7, assert_nominal);
                    assert!(trip.tilt_error() < max_tilt, "{}", trip.tilt_error());
                }
                assert!(trip.eng.eskf.heading_known);
            }
        }
    }

    #[test]
    fn a_phone_that_was_picked_up_or_turned_is_no_attack() {
        let picked_up = Vec3::new(0.8, -0.6, 0.5);
        let turned = Vec3::new(0.0, 0.3, 0.0);
        for (handling, seconds) in [(picked_up, 2.0), (turned, 3.0)] {
            let mut trip = Trip::mounted(5.0, mountings()[0]);
            trip.drive(10.0, 0.0, |_| {});
            trip.drive(8.0, 1.5, assert_nominal);
            trip.drive(7.0, -1.5, assert_nominal);
            trip.drive(8.0, 0.0, assert_nominal);
            let before = trip.mount;
            assert!(trip.mount_error() < 0.05, "{}", trip.mount_error());
            trip.handling = handling;
            trip.drive(seconds, 0.0, assert_nominal);
            trip.handling = Vec3::ZERO;
            // It may not lie still at once.
            trip.drive(1.0, 0.0, assert_nominal);
            if handling.norm() > 0.65 {
                assert!(!trip.eng.eskf.mount_known);
            }
            // On a curve the front of a car moves elsewhere than its axis points.
            trip.turn_rate = 0.15;
            trip.drive(5.0, 0.0, assert_nominal);
            if handling.norm() > 0.65 {
                assert!(!trip.eng.eskf.mount_known);
            }
            trip.turn_rate = 0.0;
            trip.drive(15.0, 0.0, assert_nominal);
            assert!(trip.mount.conj().mul(before).w.abs() < 0.95);
            assert!(trip.mount_error() < 0.08, "{}", trip.mount_error());
        }
    }

    #[test]
    fn a_configured_mounting_gives_the_heading_at_once() {
        for mount in mountings() {
            let mut trip = Trip::mounted(15.0, mount);
            trip.eng = GekkZeroEngine::new(EngineConfig {
                mount: Some(mount),
                ..Trip::config()
            });
            trip.yaw = 2.0;
            trip.drive(5.0, 0.0, |_| {});
            assert!(trip.mount_error() < 0.05, "{}", trip.mount_error());
            assert!(trip.heading_error() < 0.05, "{}", trip.heading_error());
            trip.drive(30.0, 0.0, assert_nominal);
        }
    }

    /// Trains, loaded trucks and careful drivers gain speed so evenly that it feels like a rest on
    /// a slope.
    #[test]
    fn an_even_pull_away_is_not_another_rest() {
        for accel in [0.3, 0.35, 0.4, 0.5, 0.6] {
            let mut trip = Trip::new(0.0);
            trip.velocity_noise = 0.3;
            trip.drive(40.0, 0.0, |_| {});
            assert!(trip.eng.rest.is_resting(), "{accel}");
            let mut elapsed_s = 0.0;
            trip.drive(12.0 / accel, accel, |sol| {
                elapsed_s += 0.01;
                assert_eq!(
                    sol.integrity,
                    IntegrityState::Nominal,
                    "{accel}: {elapsed_s}"
                );
                let rolling = elapsed_s * accel > 1.2;
                let rests = sol.nav_mode == NavMode::StationaryZupt;
                assert!(!(rolling && rests), "{accel}: {elapsed_s}");
            });
        }
    }

    /// The level taken from the first fix is wrong by the whole acceleration. Fixes level the phone
    /// and find its heading at the same time, and must not take off the same error twice.
    #[test]
    fn a_first_fix_while_gaining_speed_does_not_spoil_the_level() {
        for seconds in [3.0, 4.0, 5.0] {
            let mut trip = Trip::new(3.0);
            trip.velocity_noise = 0.2;
            trip.drive(seconds, 2.0, |_| {});
            let mut worst = 0.0_f64;
            for _ in 0..2_000 {
                trip.drive(0.01, 0.0, |sol| {
                    assert_eq!(sol.integrity, IntegrityState::Nominal, "{seconds}: {sol:?}");
                });
                let eskf = &trip.eng.eskf;
                if eskf.heading_known {
                    let [x, y] = eskf.level_accel(trip.eng.motion_cue.smooth_accel());
                    worst = worst.max(libm::hypot(x, y) / eskf.accel_std_mps2());
                }
            }
            assert!(worst > 0.0 && worst < 2.0, "{seconds}: {worst}");
        }
    }

    /// Before the first motion sample nothing shows which way is up.
    #[test]
    fn a_fix_before_the_first_motion_sample_does_not_lay_the_phone_flat() {
        for mount in mountings() {
            let mut trip = Trip::mounted(10.0, mount);
            let mut fix = east_fix(T0 - TICK, 0.0);
            fix.vel_enu_mps = [10.0, 0.0, 0.0];
            trip.eng.push_event(SensorEvent::Gnss(fix));
            trip.drive(1.0, 0.0, |_| {});
            assert!(trip.tilt_error() < 0.1, "{}", trip.tilt_error());
        }
    }

    /// At the mouth of a tunnel the last signals come by reflections, and claim a wrong speed.
    #[test]
    fn a_signal_that_fades_is_not_an_attack() {
        for error in [-3.0, 2.0] {
            let mut trip = Trip::new(20.0);
            trip.drive(1.0, 0.0, |_| {});
            trip.drive(40.0, 0.0, assert_nominal);
            for k in 0..8 {
                trip.h_acc_m = 4.0 + 1.5 * k as f32;
                trip.spoofed_speed = error * f64::from(k) / 4.0;
                trip.drive(1.0, 0.0, |sol| {
                    let accused = sol.integrity == IntegrityState::SuspectSpoof;
                    assert!(!accused, "{error} {k}: {sol:?}");
                });
            }
            let error = trip.speed_error(trip.eng.last_solution());
            assert!(error.abs() < 1.0, "{error}");
        }
    }

    /// The nose of a car swings all the time. The motion constraint must not take that for a slower car.
    #[test]
    fn a_swinging_phone_keeps_its_speed_in_a_tunnel() {
        // The holder rattles away from the rear axle, or the samples are stamped late, or the car rocks.
        for (config, rattle, max_stamp_delay_ns, rocking) in [
            (EngineConfig::default(), 0.6, 0, 0.0),
            (Trip::config(), 0.6, 9_000_000, 0.0),
            (Trip::config(), 0.0, 0, 0.004),
        ] {
            let mut trip = Trip::mounted(8.0, mountings()[0]);
            trip.eng = GekkZeroEngine::new(config);
            trip.rattle = rattle;
            trip.max_stamp_delay_ns = max_stamp_delay_ns;
            trip.rocking = rocking;
            trip.drive(5.0, 0.0, |_| {});
            trip.drive(6.0, 1.5, |_| {});
            trip.drive(40.0, 0.0, |_| {});
            trip.gnss = false;
            trip.drive(120.0, 0.0, |_| {});
            let error = trip.speed_error(trip.eng.last_solution());
            assert!(error.abs() < 2.5, "{rattle} {rocking}: {error}");
            assert!(trip.horizontal_error() < 100.0);
        }
    }

    /// The signal is lost right after the heading was found.
    #[test]
    fn the_mounting_is_found_without_fixes() {
        for mount in mountings() {
            let mut trip = Trip::mounted(8.0, mount);
            trip.drive(5.0, 0.0, |_| {});
            while !trip.eng.eskf.heading_known {
                assert!(trip.speed < 25.0);
                trip.drive(0.1, 1.5, |_| {});
            }
            assert!(!trip.eng.eskf.mount_known);
            trip.gnss = false;
            trip.drive(4.0, 1.0, |_| {});
            trip.drive(60.0, 0.0, |_| {});
            assert!(trip.mount_error() < 0.05, "{}", trip.mount_error());
            assert!(trip.horizontal_error() < 100.0);
        }
    }

    /// The first fixes after a tunnel are poor and get better by degrees.
    #[test]
    fn fixes_that_get_better_after_a_tunnel_are_not_an_attack() {
        for first_error in [40.0, 60.0] {
            let mut trip = Trip::new(15.0);
            trip.drive(30.0, 0.0, |_| {});
            trip.gnss = false;
            trip.drive(40.0, 0.0, |_| {});
            trip.gnss = true;
            for s in 0..10 {
                let error = (first_error - 10.0 * f64::from(s)).max(0.0);
                trip.position_error = Vec3::new(0.0, error, 0.0);
                trip.h_acc_m = (0.6 * error).max(3.0) as f32;
                trip.drive(1.0, 0.0, |sol| {
                    let reasons = sol.active_fault_reasons;
                    assert_eq!(reasons, 0, "{first_error} {s}: {reasons:#x}");
                });
            }
            assert_nominal(trip.eng.last_solution());
        }
    }

    /// A receiver errs in one direction for some seconds.
    #[test]
    fn a_lasting_velocity_error_is_not_an_attack() {
        for seconds in [4, 8, 12] {
            let mut trip = Trip::new(15.0);
            trip.drive(40.0, 0.0, |_| {});
            for s in 0..72 {
                trip.spoofed_speed = if s / seconds % 2 == 0 { 1.2 } else { -1.2 };
                trip.drive(1.0, 0.0, assert_nominal);
            }
        }
    }

    /// A ferry carries the car sideways, or almost straight on. Neither says anything about the way
    /// the phone is mounted.
    #[test]
    fn a_carried_car_keeps_its_heading() {
        for (angle, tolerance) in [(core::f64::consts::FRAC_PI_2, 0.15), (0.06, 0.03)] {
            let mut trip = Trip::new(16.0);
            for (seconds, accel) in [
                (10.0, 0.0),
                (4.0, -2.0),
                (10.0, 0.0),
                (4.0, -2.0),
                (10.0, 0.0),
            ] {
                trip.drive(seconds, accel, |_| {});
            }
            assert!(trip.eng.eskf.mount_known);
            trip.eng.set_transit_ambiguity(true);
            // From here on the car's axes of `Trip` are those of the ferry.
            trip.yaw = angle;
            trip.mount = Quat::from_yaw(-angle).mul(trip.mount);
            for (seconds, accel) in [(20.0, 0.4), (60.0, 0.0), (20.0, -0.4), (20.0, 0.0)] {
                trip.drive(seconds, accel, |sol| {
                    assert_eq!(sol.integrity, IntegrityState::Nominal, "{angle}: {sol:?}");
                    assert!(sol.yaw_enu_rad.abs() < tolerance, "{angle}: {sol:?}");
                });
            }
        }
    }
}
