//! The server side of one connection: the generated handlers of `mm_api::Micromouse` on a shared solver.

use crate::solver::SharedSolver;
use mm_api::{Cell, ConfigOwned, Phase, ReplyOwned, SensorFrame, SolverFault};
use std::sync::MutexGuard;
use wire_weaver::prelude::*;
use wire_weaver_server::Connection;
use ww_device::Instant;

/// One connection's backend: the shared solver, and the phase and target this client last heard of.
pub(crate) struct SolverBackend {
    solver: SharedSolver,
    phase: Phase,
    target: Cell,
    observe: api_impl::ObserveState,
    /// Updates of observed properties are built here.
    update_buf: Vec<u8>,
}

impl SolverBackend {
    pub(crate) fn new(solver: SharedSolver, _connection: &Connection) -> Self {
        let (phase, target) = {
            let solver = lock(&solver);
            (solver.phase(), solver.target())
        };
        Self {
            solver,
            phase,
            target,
            observe: api_impl::ObserveState::new(Default::default()),
            update_buf: vec![0; crate::serve::MESSAGE_LEN_MAX],
        }
    }

    fn observe_state(&mut self) -> &mut api_impl::ObserveState {
        &mut self.observe
    }

    /// Takes the solver's phase and target after a call; a change goes out to observers at the next poll.
    fn note_progress(&mut self) {
        let (phase, target) = {
            let solver = lock(&self.solver);
            (solver.phase(), solver.target())
        };
        if phase != self.phase {
            self.phase = phase;
            self.mark_changed_solver_phase();
        }
        if target != self.target {
            self.target = target;
            self.mark_changed_solver_target();
        }
    }
}

#[expect(
    clippy::unused_async,
    clippy::unused_async_trait_impl,
    reason = "ww_codegen's async server awaits every handler; these answer at once"
)]
impl SolverBackend {
    async fn init(
        &mut self,
        _cx: &mut Context<'_, impl EventOut>,
        config: ConfigOwned,
    ) -> RpcResult<Result<(), wire_weaver::Error<'_, SolverFault>>> {
        let done = lock(&self.solver).init(&config);
        self.note_progress();
        Ready(done.map_err(Into::into))
    }

    async fn step(
        &mut self,
        _cx: &mut Context<'_, impl EventOut>,
        frame: SensorFrame,
    ) -> RpcResult<Result<ReplyOwned, wire_weaver::Error<'_, SolverFault>>> {
        let reply = lock(&self.solver).step(&frame);
        self.note_progress();
        Ready(reply.map_err(Into::into))
    }

    async fn get_solver_name(
        &self,
        _cx: &mut Context<'_, impl EventOut>,
    ) -> GetResult<String, CommonError<'_>> {
        Value(lock(&self.solver).name().to_owned())
    }

    async fn get_solver_phase(
        &self,
        _cx: &mut Context<'_, impl EventOut>,
    ) -> GetResult<Phase, CommonError<'_>> {
        Value(self.phase)
    }

    async fn get_solver_target(
        &self,
        _cx: &mut Context<'_, impl EventOut>,
    ) -> GetResult<Cell, CommonError<'_>> {
        Value(self.target)
    }
}

/// The solver, for one call; a solver that panicked in an earlier call poisons it and every later call panics.
fn lock(solver: &SharedSolver) -> MutexGuard<'_, dyn crate::MicromouseSolver + 'static> {
    solver
        .lock()
        .expect("a solver that panicked is not called again")
}

impl wire_weaver_server::Backend for SolverBackend {
    /// Nothing outside a call changes the solver: no wake but the observe timers.
    async fn wait(&mut self) {
        std::future::pending::<()>().await;
    }

    fn next_wake(&mut self, now: Instant) -> Option<Instant> {
        self.observe
            .next_wake(now.as_micros())
            .map(Instant::from_micros)
    }

    async fn poll(
        &mut self,
        out: &mut EventWriter<'_, impl MessageSink>,
        medium: (),
        now: Instant,
    ) {
        let mut buf = std::mem::take(&mut self.update_buf);
        let sent = self
            .poll_properties(out, medium, now.as_micros(), &mut buf)
            .await;
        // A link going down ends the connection by itself; phase and target always fit the buffer.
        debug_assert!(
            matches!(sent, Ok(()) | Err(wire_weaver::SendError::Sink)),
            "phase and target fit the update buffer: {sent:?}"
        );
        self.update_buf = buf;
    }
}

impl WireWeaverAsyncApiBackend for SolverBackend {
    type Medium = ();

    async fn process_bytes<'a>(
        &mut self,
        out: &mut EventWriter<'_, impl MessageSink>,
        medium: (),
        data: &[u8],
        scratch: &'a mut [u8],
    ) -> Result<&'a [u8], ShrinkWrapError> {
        self.process_request_bytes(data, scratch, out, medium).await
    }

    fn version(&self) -> FullVersion<'_> {
        mm_api::MICROMOUSE_FULL_GID
    }
}

impl wire_weaver::WireWeaverSharedApiBackend for SolverBackend {
    async fn process_exclusive_bytes<'a>(
        &mut self,
        origin: &wire_weaver::CallContext,
        out: &mut EventWriter<'_, impl MessageSink>,
        medium: (),
        data: &[u8],
        scratch: &'a mut [u8],
    ) -> Result<&'a [u8], ShrinkWrapError> {
        self.process_request_from(origin, data, scratch, out, medium)
            .await
    }

    fn is_shared(data: &[u8]) -> bool {
        Self::is_shared(data)
    }

    async fn process_shared_bytes<'a>(
        &self,
        origin: &wire_weaver::CallContext,
        out: &mut EventWriter<'_, impl MessageSink>,
        medium: (),
        data: &[u8],
        scratch: &'a mut [u8],
    ) -> Result<&'a [u8], ShrinkWrapError> {
        self.process_shared_from(origin, data, scratch, out, medium)
            .await
    }
}

/// The generated server of `mm_api::Micromouse`.
#[expect(
    clippy::unused_async_trait_impl,
    reason = "the generated dispatch is async for every handler, some of which answer at once"
)]
pub(crate) mod api_impl {
    wire_weaver::ww_codegen!(
        mm_api :: Micromouse for super::SolverBackend,
        server = true, no_alloc = false, use_async = true,
        method_model = "_=immediate",
        property_model = "_=get_set",
        introspect = "no_docs",
    );
}

/// What link setup tells a client about the API.
pub(crate) fn link() -> ww_device::LinkConfig<'static> {
    ww_device::LinkConfig::new(
        mm_api::MICROMOUSE_FULL_GID,
        mm_api::MICROMOUSE_WIRE_VERSION,
        api_impl::api_hash(),
        api_impl::image_facts(),
        ww_client_server::COMPACT_VERSION,
    )
}
