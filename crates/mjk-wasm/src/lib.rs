//! WebAssembly bindings that run the engine in the browser
//! ([#32](https://github.com/MatthewK84/MJKPhysics/issues/32)).
//!
//! A front end, not part of the engine: it depends on [`mjk_sim`] and nothing in the engine may
//! depend on it. JavaScript makes a [`Sim`] from the text of a scenario and of the airframe it
//! names, steps it, and reads its snapshot where it lies in WebAssembly memory. The book's
//! *Browser bindings* page describes the interface, and `viewer/src/engine.ts` wraps it.
//!
//! The functions here only convert: what they return comes from [`mjk_sim::scenario::Session`],
//! which `mjk run` flies too, so both end with the same fingerprint, and from
//! [`mjk_sim::drawing`], which gives the airframe's shape. The `wasm-bindgen` macro
//! writes the unsafe code at the boundary; this crate contains none of its own.

mod drawing;
mod failure;
mod sim;

pub use drawing::{
    AirframeDrawing, FuselageDrawing, Landscape, PropellerDrawing, RotorDrawing, Scenery,
    StripDrawing, SurfaceDrawing, WingDrawing, airframe_drawing, landscape, scenery,
};
pub use failure::{Failure, FailureKind};
pub use sim::{
    Sim, airframe_file, airframe_name, loading_shape, snapshot_fields, telemetry_fields,
    terrain_file,
};
