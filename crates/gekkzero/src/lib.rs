#![doc = include_str!("../README.md")]
#![no_std]
#![forbid(unsafe_code)]
#![deny(clippy::all)]

#[doc(inline)]
pub use gekkzero_fusion::{EngineConfig, GekkZeroEngine};

// What goes in.
#[doc(inline)]
pub use gekkzero_core::types::{
    BaroSample, CapabilityTier, CoarseAnchor, GnssFix, ImuSample, MagSample, RawGnssSummary,
    SensorEvent, SpeedSample, ThermalState,
};

// What comes out.
#[doc(inline)]
pub use gekkzero_core::types::{
    IntegrityState, NavMode, PositionSolution, context_flags, fault_reasons, observability,
};

// The parts of `EngineConfig`.
#[doc(inline)]
pub use gekkzero_anti_spoof::{AntiSpoofConfig, RecoveryConfig};
#[doc(inline)]
pub use gekkzero_core::{EskfConfig, Quat, Vec3};

// Arguments and results of the map matching methods of `GekkZeroEngine`.
#[doc(inline)]
pub use gekkzero_graph::{MatchEstimate, TileHeaderV2, TileView};

/// Ring buffers between sensor threads and the engine. Needs the feature `runtime` and `std`.
#[cfg(feature = "runtime")]
pub mod runtime {
    #[doc(inline)]
    pub use gekkzero_runtime::{EngineHost, MAX_RING_CAP, MIN_RING_CAP, SensorProducer};
}
