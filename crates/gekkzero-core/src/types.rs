//! Canonical FFI-safe types, enums, bitmasks, and sensor event structs.

/// How far GNSS is trusted (independent of [`NavMode`] and `context_flags`).
///
/// The states say what the checks found, not what is true: `Nominal` does not prove that the signal is
/// genuine, and `ConfirmedSpoof` can be a false alarm.
#[repr(u8)]
#[derive(Clone, Copy, Debug, PartialEq, Eq, Default)]
pub enum IntegrityState {
    /// No fix has been judged yet.
    #[default]
    Uninit = 0,
    /// No check objects, and GNSS is used.
    Nominal = 1,
    /// Reflections are likely. GNSS is used with less weight, and the protection levels are wider.
    DegradedMultipath = 2,
    /// No usable GNSS, because of jamming or a tunnel. The position comes from dead reckoning.
    JammedDenied = 3,
    /// At least one check speaks for a false signal. GNSS is not used.
    SuspectSpoof = 4,
    /// Several checks, or one decisive check for longer, speak for a false signal. GNSS is not used.
    ConfirmedSpoof = 5,
    /// The signal is back and has to stay consistent for a while, or the position rests on a signal
    /// that nothing has proven yet.
    RecoveryAcquisition = 6,
}

/// How the position is being produced (independent of [`IntegrityState`]).
#[repr(u8)]
#[derive(Clone, Copy, Debug, PartialEq, Eq, Default)]
pub enum NavMode {
    /// There is no position yet.
    #[default]
    Initializing = 0,
    /// GNSS corrects the motion sensors.
    GnssAided = 1,
    /// Dead reckoning without GNSS, in a tunnel or anywhere else.
    DeadReckoningTunnel = 2,
    /// Dead reckoning while GNSS arrives but is not trusted.
    DeadReckoningFree = 3,
    /// Reserved: the engine does not report it yet.
    MultiHypothesisFork = 4,
    /// The vehicle stands still.
    StationaryZupt = 5,
}

/// What the host can tell about GNSS. It sets how wide the protection levels are.
///
/// Name the tier whose data you really push: the engine takes the host's word for it.
#[repr(u8)]
#[derive(Clone, Copy, Debug, PartialEq, Eq, Default)]
pub enum CapabilityTier {
    /// iOS CoreLocation / W3C Geolocation: PVT fixes only (no raw pseudoranges or AGC).
    #[default]
    PvtOnly = 0,
    /// Android API 31–37 (chip-dependent): raw pseudoranges, Doppler, clock, optional AGC.
    RawGnss = 1,
    /// Embedded / robotics / dual-antenna / Galileo OSNMA-enabled receiver.
    MultiAntOrOsnma = 2,
}

/// Thermal throttling state reported by the host OS (critical in 45–55°C windshields).
#[repr(u8)]
#[derive(Clone, Copy, Debug, PartialEq, Eq, Default)]
pub enum ThermalState {
    #[default]
    Nominal = 0,
    Fair = 1,
    Serious = 2,
    Critical = 3,
}

/// Estimated phone mounting posture inside the vehicle.
#[repr(u8)]
#[derive(Clone, Copy, Debug, PartialEq, Eq, Default)]
pub enum MountMode {
    #[default]
    RigidMount = 0,
    DashFlat = 1,
    Cupholder = 2,
    VibratingMount = 3,
    PocketOrBag = 4,
    HandheldDetached = 5,
}

/// Orthogonal context bitflags (`context_flags: u16`).
pub mod context_flags {
    pub const TRANSIT_AMBIGUITY: u16 = 1 << 0; // ferry, car-train, tow flatbed
    pub const AIRBORNE_CABIN: u16 = 1 << 1; // pressurized aircraft cabin
    pub const ELEVATOR_VERTICAL: u16 = 1 << 2;
    pub const GARAGE_MULTI_DECK: u16 = 1 << 3;
    pub const HANDHELD_DETACHED: u16 = 1 << 4;
    pub const ACCESSORY_GNSS: u16 = 1 << 5; // iOS isProducedByAccessory (CarPlay or dongle)
    pub const VALET_UNMOUNTED: u16 = 1 << 6;
    pub const THERMAL_SHEDDING: u16 = 1 << 7;
}

/// Active sensor observability bitmask (`observability_mask: u32`).
pub mod observability {
    pub const HAS_RAW_PR: u32 = 1 << 0;
    pub const HAS_ADR: u32 = 1 << 1;
    pub const HAS_AGC: u32 = 1 << 2;
    pub const HAS_BASEBAND_CN0: u32 = 1 << 3;
    pub const HAS_OSNMA: u32 = 1 << 4;
    pub const HAS_RAW_BARO: u32 = 1 << 5;
    pub const HAS_CELL_ANCHOR: u32 = 1 << 6;
    pub const HAS_WIFI_SCAN: u32 = 1 << 7;
    pub const HAS_WHEEL_ODO: u32 = 1 << 8;
    pub const HAS_MOCK_FLAG: u32 = 1 << 9;
    pub const HAS_ATTESTATION: u32 = 1 << 10;
    pub const HAS_DIE_TEMP: u32 = 1 << 11;
    pub const HAS_MAP_GRAPH: u32 = 1 << 12;
}

/// Zero-alloc fault reason bitmask (`active_fault_reasons: u64`).
pub mod fault_reasons {
    pub const MOCK_LOCATION: u64 = 1 << 0;
    pub const OSNMA_FAIL: u64 = 1 << 1;
    pub const UTC_TIME_JUMP: u64 = 1 << 2;
    pub const CLOCK_JUMP_UNEXPLAINED: u64 = 1 << 3;
    pub const RF_BROADBAND_JAMMING: u64 = 1 << 4;
    pub const RF_CW_OR_NOTCHED_JAM: u64 = 1 << 5;
    pub const RF_OVERPOWER_SPOOF: u64 = 1 << 6;
    pub const RF_CROSS_SV_CORR: u64 = 1 << 7;
    pub const RAIM_CHI2_EXCEEDED: u64 = 1 << 8;
    pub const SOL_SEP_DIVERGENCE: u64 = 1 << 9;
    pub const RAIM_SYNTHETIC_LOW: u64 = 1 << 10;
    pub const NIS_POS_GATE: u64 = 1 << 11;
    pub const NIS_VEL_GATE: u64 = 1 << 12;
    pub const SHADOW_CUSUM_RAMP: u64 = 1 << 13;
    pub const IMU_BIAS_POISON: u64 = 1 << 14;
    pub const SPECIFIC_FORCE_MISMATCH: u64 = 1 << 15;
    pub const GYRO_COURSE_MISMATCH: u64 = 1 << 16;
    pub const ZUPT_GNSS_CONFLICT: u64 = 1 << 17;
    pub const BARO_VERT_MISMATCH: u64 = 1 << 18;
    pub const TELEPORT_VELOCITY: u64 = 1 << 19;
    pub const CELL_WIFI_CONFLICT: u64 = 1 << 20;
    pub const GRAPH_IMPLAUSIBLE: u64 = 1 << 21;
}

/// What the engine knows at one instant (RFC-0001 §7.1).
///
/// Until `nav_mode` leaves [`NavMode::Initializing`] there is no position: latitude and longitude are 0
/// and both protection levels 1000 m. Check `nav_mode` for that, not `integrity`.
#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub struct PositionSolution {
    /// The time passed to `step` or `flush`.
    pub mono_ns: u64,
    /// Unix time, counted from the last trusted fix. 0 if unknown. Not a secure clock.
    pub utc_ns: u64,
    /// WGS84 latitude.
    pub lat_deg: f64,
    /// WGS84 longitude.
    pub lon_deg: f64,
    /// Height above the WGS84 ellipsoid.
    pub alt_ellipsoid_m: f64,
    /// Height above mean sea level, from an approximate geoid.
    pub alt_msl_m: f64,
    /// 3×3 row-major ENU position covariance (m²). Never clamped during DR!
    pub cov_enu_m2: [f64; 9],
    /// Velocity east, north, up.
    pub vel_enu_mps: [f32; 3],
    /// Yaw of the vehicle CCW+ from East (rad), or its course while the mounting is unknown.
    pub yaw_enu_rad: f32,
    /// Compass bearing CW+ from True North in `[0, 360)`.
    pub bearing_true_deg: f32,
    /// 1σ of the yaw, up to π while the heading is unknown.
    pub yaw_std_rad: f32,
    /// Horizontal protection level: a radius that should hold the true position. It rests on the
    /// accuracy that the receiver states, and is not a certified integrity bound.
    pub hpl_m: f32,
    /// The same for the height.
    pub vpl_m: f32,
    /// Whether the engine means `hpl_m` as a bound. Only in [`IntegrityState::Nominal`], and never on
    /// the heuristic `PvtOnly` (e.g., iOS without raw GNSS).
    pub hpl_is_overbound: bool,
    /// 0 to 1, a rating of the trust state. Not a probability.
    pub integrity_confidence: f32,
    /// 0 to 1, the evidence for a false signal. Not a probability.
    pub spoof_score: f32,
    /// Always 0 for now, like the next three: the matched road is in `MatchEstimate`.
    pub matched_tile_id: u32,
    pub matched_edge_id: u32,
    pub edge_progress_m: f32,
    pub deck_layer: i8,
    /// How far GNSS is trusted.
    pub integrity: IntegrityState,
    /// How the position is produced.
    pub nav_mode: NavMode,
    /// The tier from the configuration.
    pub capability_tier: CapabilityTier,
    /// The position jumped by more than 200 m, or the engine started afresh.
    pub continuity_break: bool,
    /// Bits of [`context_flags`].
    pub context_flags: u16,
    /// Bits of [`observability`], from the configuration.
    pub observability_mask: u32,
    /// Bits of [`fault_reasons`]: the checks that object to GNSS.
    pub active_fault_reasons: u64,
}

impl Default for PositionSolution {
    fn default() -> Self {
        Self {
            mono_ns: 0,
            utc_ns: 0,
            lat_deg: 0.0,
            lon_deg: 0.0,
            alt_ellipsoid_m: 0.0,
            alt_msl_m: 0.0,
            cov_enu_m2: [0.0; 9],
            vel_enu_mps: [0.0; 3],
            yaw_enu_rad: 0.0,
            bearing_true_deg: 0.0,
            yaw_std_rad: core::f32::consts::PI,
            hpl_m: 1_000.0,
            vpl_m: 1_000.0,
            hpl_is_overbound: false,
            integrity_confidence: 0.0,
            spoof_score: 0.0,
            matched_tile_id: 0,
            matched_edge_id: 0,
            edge_progress_m: 0.0,
            deck_layer: 0,
            integrity: IntegrityState::Uninit,
            nav_mode: NavMode::Initializing,
            capability_tier: CapabilityTier::PvtOnly,
            continuity_break: false,
            context_flags: 0,
            observability_mask: 0,
            active_fault_reasons: 0,
        }
    }
}

/// Phone-frame (`P`) IMU sample (specific force incl. gravity + angular velocity).
///
/// At rest the axis pointing up reads +9.8 m/s². iOS reports g with the opposite sign.
#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub struct ImuSample {
    pub mono_ns: u64,
    pub accel_mps2: [f64; 3],
    pub gyro_rad_s: [f64; 3],
    /// MEMS die temperature in °C (NaN if sensor doesn't expose it; never pass CPU temp!).
    pub die_temp_c: f32,
}

/// Raw barometer sample (Android `TYPE_PRESSURE` / iOS `CMAltitudeData.pressure` ONLY).
///
/// Station pressure in Pa: Android reports hPa and iOS kPa.
#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub struct BaroSample {
    pub mono_ns: u64,
    pub pressure_pa: f64,
    /// External ambient weather temperature (°C) for virtual-temp lapse rate, NaN if unknown.
    pub ambient_temp_c: f32,
    /// Ambient relative humidity `[0, 100]` (%), NaN if unknown.
    pub relative_humidity_pct: f32,
}

/// Magnetometer sample in phone frame `P` (µT). The engine accepts it, but does not use it yet.
#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub struct MagSample {
    pub mono_ns: u64,
    pub field_ut: [f32; 3],
}

/// Optional vehicle speed observation (BLE OBD-II PID `0x0D` or Android Auto `addSpeedListener`).
#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub struct SpeedSample {
    pub mono_ns: u64,
    /// Negative in reverse. Leave the sample out if the sign is unknown.
    pub speed_mps: f64,
    /// 1σ. 0 and NaN mean "not reported": 2 m/s is assumed.
    pub std_mps: f64,
}

/// GNSS PVT fix (available on all platforms).
///
/// Accuracies are 1σ. 0 and NaN mean "not reported": the engine then assumes 50 m or 2 m/s.
#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub struct GnssFix {
    /// When the position was measured, on the same monotonic clock as every other sample.
    pub mono_ns: u64,
    /// Unix time of the fix, 0 if unknown.
    pub utc_ns: u64,
    pub lat_deg: f64,
    pub lon_deg: f64,
    /// Height above the WGS84 ellipsoid, not above mean sea level.
    pub alt_ellipsoid_m: f64,
    /// A negative value (iOS: invalid coordinate) refuses the fix.
    pub h_acc_m: f32,
    pub v_acc_m: f32,
    /// Velocity east, north, up. Ignored unless `has_velocity` is set.
    pub vel_enu_mps: [f32; 3],
    /// A negative value (iOS: invalid speed) ignores the velocity.
    pub speed_acc_mps: f32,
    pub has_velocity: bool,
    pub is_mock_or_simulated: bool,
    pub is_accessory_gnss: bool,
    /// Optional external TLS/Roughtime reference delta (`gnss_utc - ext_utc`), `NaN` if unchecked.
    pub ext_time_delta_s: f32,
}

/// Summary of Android `GnssClock` + per-band RF observations (API 33+ `RawGnss` tier).
///
/// Android convention: `t_GNSS = time_nanos - (full_bias_nanos + bias_nanos)`.
/// Higher RF input power yields **more negative** `agc_level_db` under AOSP sign convention.
///
/// `time_nanos` has to advance with `mono_ns`, anything else is reported as a clock jump. Without clock
/// data set it to `mono_ns` and leave the other clock fields 0.
#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub struct RawGnssSummary {
    pub mono_ns: u64,
    pub time_nanos: i64,
    pub full_bias_nanos: i64,
    pub bias_nanos: f64,
    pub bias_unc_nanos: f64,
    pub drift_ns_per_s: f64,
    pub hw_clock_discontinuity_count: u32,
    pub band_id: u8,
    pub has_agc: bool,
    pub agc_level_db: f32,
    /// Elevation-normalized median `C/N0` residual (dB-Hz).
    pub median_cn0_resid_dbhz: f32,
    /// MAD dispersion of `C/N0` residuals across satellites (dB-Hz).
    pub cn0_mad_dbhz: f32,
    /// Mean pairwise cross-SV fading correlation `ρ̄ ∈ [-1, 1]` (`NaN` if stationary).
    pub cross_sv_fading_corr: f32,
    /// Post-fit WLS RAIM statistic `T_RAIM = vᵀ R⁻¹ v` (`NaN` if `dof < 2`).
    pub raim_t_stat: f32,
    pub raim_dof: u16,
    /// Nested or disjoint solution separation statistic `d_AB` (`NaN` if unavailable).
    pub sol_sep_d2: f32,
    pub sol_sep_dof: u16,
    /// Galileo OSNMA verdict: `0 = unavailable`, `1 = pass`, `2 = fail`.
    pub osnma_status: u8,
    pub sv_count: u16,
}

impl Default for RawGnssSummary {
    fn default() -> Self {
        Self {
            mono_ns: 0,
            time_nanos: 0,
            full_bias_nanos: 0,
            bias_nanos: 0.0,
            bias_unc_nanos: 0.0,
            drift_ns_per_s: 0.0,
            hw_clock_discontinuity_count: 0,
            band_id: 0,
            has_agc: false,
            agc_level_db: f32::NAN,
            median_cn0_resid_dbhz: 0.0,
            cn0_mad_dbhz: 4.0,
            cross_sv_fading_corr: f32::NAN,
            raim_t_stat: f32::NAN,
            raim_dof: 0,
            sol_sep_d2: f32::NAN,
            sol_sep_dof: 0,
            osnma_status: 0,
            sv_count: 0,
        }
    }
}

/// Optional coarse Cell/Wi-Fi anchor check (Android only; unavailable on iOS). Never used as a position.
#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub struct CoarseAnchor {
    pub mono_ns: u64,
    pub lat_deg: f64,
    pub lon_deg: f64,
    pub radius_m: f32,
}

/// Unified tagged sensor event pushed into the reorder buffer / engine.
///
/// All `mono_ns` must come from one monotonic clock that keeps running while the device sleeps
/// (`CLOCK_BOOTTIME`, `elapsedRealtimeNanos`, `mach_continuous_time` in ns) and say when the sample was
/// measured, not when it was delivered.
#[derive(Clone, Copy, Debug)]
pub enum SensorEvent {
    Imu(ImuSample),
    Gnss(GnssFix),
    RawGnss(RawGnssSummary),
    Baro(BaroSample),
    Mag(MagSample),
    Speed(SpeedSample),
    CoarseAnchor(CoarseAnchor),
}

impl SensorEvent {
    #[inline]
    pub fn mono_ns(&self) -> u64 {
        match self {
            Self::Imu(s) => s.mono_ns,
            Self::Gnss(s) => s.mono_ns,
            Self::RawGnss(s) => s.mono_ns,
            Self::Baro(s) => s.mono_ns,
            Self::Mag(s) => s.mono_ns,
            Self::Speed(s) => s.mono_ns,
            Self::CoarseAnchor(s) => s.mono_ns,
        }
    }

    /// `false` if a value the filter integrates is non-finite or physically impossible.
    ///
    /// Only values without which the sample is useless count. Fields that may legitimately be
    /// missing (die temperature, weather, RF statistics, accuracies, velocity) are handled where
    /// they are used. A negative `h_acc_m` is how iOS marks an invalid latitude/longitude.
    /// A pressure outside 300-1200 hPa usually means that the host sends hPa instead of Pa.
    pub fn is_plausible(&self) -> bool {
        // NaN and infinities fail every comparison.
        let within = |v: f64, limit: f64| v.abs() <= limit;
        match self {
            Self::Imu(s) => {
                s.accel_mps2.iter().all(|&a| within(a, 2_000.0))
                    && s.gyro_rad_s.iter().all(|&w| within(w, 200.0))
            }
            Self::Gnss(g) => {
                within(g.lat_deg, 90.0)
                    && within(g.lon_deg, 360.0)
                    && within(g.alt_ellipsoid_m, 100_000.0)
                    && (g.h_acc_m >= 0.0 || g.h_acc_m.is_nan())
            }
            Self::Baro(b) => (30_000.0..=120_000.0).contains(&b.pressure_pa),
            Self::Speed(s) => within(s.speed_mps, 1_000.0),
            Self::CoarseAnchor(a) => within(a.lat_deg, 90.0) && within(a.lon_deg, 360.0),
            Self::RawGnss(_) | Self::Mag(_) => true,
        }
    }
}
