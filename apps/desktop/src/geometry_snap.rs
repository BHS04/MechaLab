//! Compatibility re-exports for desktop callers. The snapping service lives
//! in `mecha_application` so sketch, placement, viewport, and external
//! adapters share one renderer-independent implementation.

pub use mecha_application::geometry_snap::*;
