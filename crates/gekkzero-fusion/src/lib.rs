//! `gekkzero-fusion` — Zero-allocation `#![no_std]` sensor-fusion orchestrator.

#![no_std]
#![forbid(unsafe_code)]
#![deny(clippy::all)]

// Compiles and runs the examples in the README.
#[cfg(doctest)]
#[doc = include_str!("../README.md")]
struct ReadmeExamples;

mod align;
pub mod baro;
pub mod calib;
pub mod engine;
mod history;
mod proof;
mod pull;
pub mod reorder;
pub mod rest;

pub use engine::{EngineConfig, GekkZeroEngine};
pub use reorder::ReorderQueue;
