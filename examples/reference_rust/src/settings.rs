//! The reference solver's settings, served at the contract's `settings` slot: a server of the API in
//! `rust-reference-settings`.
//!
//! A setting is configuration a real robot could have too. The simulator learns each one's name, type, doc and
//! default from the API, shows them in a form and sets them between runs; [`Solver`](crate::Solver) reads them in
//! `init`.

use micromouse_sdk::settings::{Linked, Module};
use wire_weaver::prelude::*;

/// The values of the settings, as the solver uses them.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Values {
    /// See `ReferenceSettings::per_cell_braking`.
    pub per_cell_braking: bool,
}

impl Default for Values {
    fn default() -> Self {
        Self {
            per_cell_braking: true,
        }
    }
}

/// The settings' server: one field per setting.
pub struct SettingsServer {
    per_cell_braking: bool,
}

impl SettingsServer {
    #[expect(
        clippy::unused_self,
        reason = "the generated server calls it as a method after each write; the solver reads the value in init"
    )]
    fn changed_per_cell_braking(&mut self, _cx: &mut Context<'_, impl BlockingEventOut>) {}
}

impl WireWeaverApiBackend for SettingsServer {
    type Medium = ();

    fn process_bytes<'a>(
        &mut self,
        out: &mut impl BlockingEventOut,
        medium: (),
        data: &[u8],
        scratch: &'a mut [u8],
    ) -> Result<&'a [u8], ShrinkWrapError> {
        self.process_request_bytes(data, scratch, out, medium)
    }

    fn version(&self) -> FullVersion<'_> {
        rust_reference_settings::REFERENCE_SETTINGS_FULL_GID
    }
}

/// The served settings, starting at `values`.
pub fn served(values: Values) -> Linked<SettingsServer> {
    Linked {
        server: SettingsServer {
            per_cell_braking: values.per_cell_braking,
        },
        model: &server::WW_SELF_BYTES_NO_DOCS,
    }
}

/// The values `settings` holds now.
pub fn values(settings: &Linked<SettingsServer>) -> Values {
    Values {
        per_cell_braking: settings.server.per_cell_braking,
    }
}

/// The served settings as the SDK takes them.
pub fn module(settings: &mut Linked<SettingsServer>) -> &mut dyn Module {
    settings
}

mod server {
    wire_weaver::ww_codegen!(
        rust_reference_settings :: ReferenceSettings for super::SettingsServer,
        server = true, no_alloc = false, use_async = false,
        property_model = "_=value_on_changed",
        introspect = "with_docs"
    );
}
