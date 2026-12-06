//! The reference solver's settings: a `wire_weaver` API of their own, which the solver serves at the contract's
//! `settings` slot.
//!
//! A setting is configuration a real robot could have too. The simulator learns each one's name, type, doc and
//! default from this API, shows them in a form and sets them between runs; the solver reads them when a run starts.
//! The API is a crate of its own because the server is generated in the crate that serves it.
#![no_std]

use ww_api::prelude::*;

// SOURCE_BUNDLE: the API's bundle with its docs, every definition in-line, for a server built from it at run time
ww_api::source_bundle!();

/// The reference solver's settings.
#[ww_api_root]
pub trait ReferenceSettings {
    /// Brake for every cell the solver can't see past: on, it drives each cell as if it might have to stop at the
    /// end of it, and slows down a little at each cell boundary on a straight. Off, it keeps its speed through cells
    /// it knows to be open and brakes only for a turn or a wall ahead.
    #[effect(edit)]
    property!(rw per_cell_braking: bool);
}
