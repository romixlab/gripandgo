//! A solver's settings, served at the contract's `settings` mount slot.
//!
//! A solver declares its settings as an API root of `rw` properties in its own crate and serves it with a server
//! generated for that API (`use_async = false`, one field per property with `property_model = "_=value_on_changed"`).
//! The generated server, wrapped in [Linked], is a mount [Module]: the solver hands it out from
//! [`MicromouseSolver::settings`](crate::MicromouseSolver::settings), and every connection serves it at the slot
//! through a [`ModuleSlot`] of its own.
//!
//! Settings change between runs only: the backend refuses a write between `init` and `end` with `Busy`, so a run
//! uses one set of values from its first tick to its last.

use crate::solver::SharedSolver;
use std::sync::Arc;
use std::sync::atomic::{AtomicBool, Ordering};
pub use ww_device::mount::{Linked, Module, ModuleError, Outbox};
use ww_device::mount::{LoadError, ModuleSlot};

/// The longest request or reply between the simulator and a solver's settings, in bytes.
pub(crate) const SETTINGS_MESSAGE_LEN_MAX: usize = 1024;
/// The bytes of a settings module's events per turn: its introspection data goes out in chunks of 128 bytes.
pub(crate) const SETTINGS_EVENTS_LEN_MAX: usize = 16 * 1024;

/// The slot of one connection.
pub(crate) type SettingsSlot =
    ModuleSlot<SharedSettings, SETTINGS_MESSAGE_LEN_MAX, SETTINGS_EVENTS_LEN_MAX>;

/// Whether a run is on, for every connection of one server: from `init` to `end`.
#[derive(Clone, Default)]
pub(crate) struct RunState(Arc<AtomicBool>);

impl RunState {
    pub(crate) fn start(&self) {
        self.0.store(true, Ordering::Release);
    }

    pub(crate) fn end(&self) {
        self.0.store(false, Ordering::Release);
    }

    pub(crate) fn is_on(&self) -> bool {
        self.0.load(Ordering::Acquire)
    }
}

/// The shared solver's settings module, as one connection's slot calls it.
pub(crate) struct SharedSettings {
    solver: SharedSolver,
    /// The module's model, taken when the connection opened: the same bytes while the solver lives.
    model: Vec<u8>,
}

impl SharedSettings {
    /// The settings of `solver`, `None` when it has none.
    fn of(solver: &SharedSolver) -> Option<Self> {
        let model = crate::backend::lock(solver).settings()?.model().to_vec();
        Some(Self {
            solver: solver.clone(),
            model,
        })
    }
}

impl Module for SharedSettings {
    fn model(&self) -> &[u8] {
        &self.model
    }

    fn process<'r>(
        &mut self,
        request: &[u8],
        events: &mut Outbox<'_>,
        reply: &'r mut [u8],
    ) -> Result<&'r [u8], ModuleError> {
        let mut solver = crate::backend::lock(&self.solver);
        // a solver whose settings went away fails its module, which the slot unloads
        let module = solver.settings().ok_or(ModuleError::Fault)?;
        module.process(request, events, reply)
    }

    fn poll(&mut self, events: &mut Outbox<'_>) -> Result<(), ModuleError> {
        let mut solver = crate::backend::lock(&self.solver);
        let module = solver.settings().ok_or(ModuleError::Fault)?;
        module.poll(events)
    }
}

/// The settings slot of a new connection: loaded with the solver's settings, empty without.
///
/// # Errors
///
/// The solver's settings model does not decode as an API bundle.
pub(crate) fn slot(solver: &SharedSolver) -> Result<Box<SettingsSlot>, LoadError> {
    let mut slot = Box::new(SettingsSlot::new());
    if let Some(settings) = SharedSettings::of(solver)
        && let Err((e, _)) = slot.load(settings)
    {
        return Err(e);
    }
    Ok(slot)
}
