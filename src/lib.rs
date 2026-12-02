//! Self-parking car / truck: the shared fuzzy engine and, per vehicle, its
//! controllers and simulation.
//!
//! Nothing in this library depends on a GUI toolkit, on threads or on the system
//! clock, so it behaves identically on desktop and on wasm32.

pub mod car;
pub mod fuzzy;
pub mod truck;
