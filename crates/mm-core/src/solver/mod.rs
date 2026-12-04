//! The simulator's side of the solver contract: a client of one solver, in this process or another.
//!
//! The simulator calls the solver once per sensor tick and waits for its answer. A solver that doesn't answer within
//! [`CALL_TIME_MS_MAX`], answers with a fault or goes away ends the run with a [`SolverError`].

mod client;
mod demo;

use crate::contract::ConvertError;
use client::Client;
use micromouse_sdk::{MicromouseSolver, SharedSolver};
use mm_api::{ConfigOwned, Phase, ReplyOwned, STATUS_LEN_MAX, SensorFrame, SolverFault};
use std::future::Future;
use std::path::Path;
use std::sync::atomic::{AtomicU64, Ordering};
use std::sync::{Arc, Mutex};
use std::task::Poll;
use std::time::Duration;
use tokio::sync::oneshot;
use wire_weaver_client::CallError;

pub use demo::BuiltinDemoSolver;

/// The longest a solver may take to answer one call, in milliseconds.
pub const CALL_TIME_MS_MAX: u64 = 2_000;

/// The name the built-in demo solver runs under.
pub const BUILTIN_DEMO_NAME: &str = "Built-in Demo (Corridor Cruiser)";

/// Why the simulator could not go on with its solver.
#[derive(Debug)]
pub enum SolverError {
    /// The client's async runtime could not start.
    Runtime(std::io::Error),
    /// Connecting to the solver failed.
    Connect(Box<dyn std::error::Error + Send + Sync>),
    /// A simulator value does not fit the contract.
    Convert(ConvertError),
    /// The solver refused `init` or `step`.
    Fault(SolverFault),
    /// The call did not complete: the solver took longer than [`CALL_TIME_MS_MAX`], crashed or went away.
    Call(CallError<SolverFault>),
    /// The solver's status line is longer than [`STATUS_LEN_MAX`] bytes.
    StatusTooLong(usize),
    /// The solver answered with a command this simulator doesn't know.
    UnknownCommand,
}

impl std::fmt::Display for SolverError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            Self::Runtime(_) => f.write_str("the solver client's runtime could not start"),
            Self::Connect(_) => f.write_str("connecting to the solver failed"),
            Self::Convert(_) => f.write_str("a simulator value does not fit the solver contract"),
            Self::Fault(_) => f.write_str("the solver refused the call"),
            Self::Call(_) => write!(
                f,
                "the solver did not answer within {CALL_TIME_MS_MAX} ms, crashed or went away"
            ),
            Self::StatusTooLong(len) => write!(
                f,
                "the solver's status line is {len} bytes, more than {STATUS_LEN_MAX}"
            ),
            Self::UnknownCommand => {
                f.write_str("the solver answered with a command this simulator doesn't know")
            }
        }
    }
}

impl std::error::Error for SolverError {
    fn source(&self) -> Option<&(dyn std::error::Error + 'static)> {
        match self {
            Self::Runtime(e) => Some(e),
            Self::Connect(e) => Some(e.as_ref()),
            Self::Convert(e) => Some(e),
            Self::Fault(e) => Some(e),
            Self::Call(e) => Some(e),
            Self::StatusTooLong(_) | Self::UnknownCommand => None,
        }
    }
}

impl From<ConvertError> for SolverError {
    fn from(e: ConvertError) -> Self {
        Self::Convert(e)
    }
}

impl From<CallError<SolverFault>> for SolverError {
    fn from(e: CallError<SolverFault>) -> Self {
        match e {
            CallError::Device(fault) => Self::Fault(fault),
            other => Self::Call(other),
        }
    }
}

/// Numbers the in-process paths of this process's solvers.
static IN_PROCESS_SERIAL: AtomicU64 = AtomicU64::new(0);

/// A connected solver: the simulator's blocking calls to it, through a runtime of its own.
pub struct SolverLink {
    client: Client,
    name: String,
    /// The server of a solver served in this process, on a runtime of its own so a solver that hangs can't hold up
    /// the client's timeout; dropping the sender stops it.
    #[expect(dead_code, reason = "held only to be dropped with the link")]
    served: Option<(oneshot::Sender<()>, tokio::runtime::Runtime)>,
    /// Whatever must live as long as the link: the solver's process.
    keep: Option<Box<dyn Send>>,
    runtime: tokio::runtime::Runtime,
}

impl SolverLink {
    /// Serves `solver` in this process and connects to it.
    ///
    /// # Errors
    ///
    /// The runtime does not start, or connecting fails.
    pub fn in_process(solver: impl MicromouseSolver + 'static) -> Result<Self, SolverError> {
        let solver: SharedSolver = Arc::new(Mutex::new(solver));
        let server = runtime("mmsim-solver-server")?;
        let path = format!(
            "mmsim/solver/{}",
            IN_PROCESS_SERIAL.fetch_add(1, Ordering::Relaxed)
        );
        let (stop, stopped) = oneshot::channel::<()>();
        // listened on from here, so the client below finds the path
        let serving = micromouse_sdk::serve_in_process(solver, &path, async {
            // a dropped sender stops the server as well
            stopped.await.ok();
        });
        server.spawn(serving);
        let connect = Client::config(|c| c.in_process_path(path.clone())).connect();
        Self::connected(runtime("mmsim-solver")?, connect, Some((stop, server)))
    }

    /// The built-in demo solver, served in this process.
    ///
    /// # Errors
    ///
    /// As [`in_process`](Self::in_process).
    pub fn builtin_demo() -> Result<Self, SolverError> {
        Self::in_process(BuiltinDemoSolver::new())
    }

    /// Connects to a solver served on the local socket at `path`.
    ///
    /// # Errors
    ///
    /// The runtime does not start, or connecting fails.
    pub fn local_socket(path: &Path) -> Result<Self, SolverError> {
        let runtime = runtime("mmsim-solver")?;
        let path = path.display().to_string();
        let connect = Client::config(|c| c.ipc_path(path.clone())).connect();
        Self::connected(runtime, connect, None)
    }

    fn connected<E: Into<Box<dyn std::error::Error + Send + Sync>>>(
        runtime: tokio::runtime::Runtime,
        connect: impl std::future::Future<Output = Result<Client, E>>,
        served: Option<(oneshot::Sender<()>, tokio::runtime::Runtime)>,
    ) -> Result<Self, SolverError> {
        let client = runtime
            .block_on(connect)
            .map_err(|e| SolverError::Connect(e.into()))?;
        let name = runtime
            .block_on(
                client
                    .solver()
                    .read_name()
                    .with_timeout(call_time_max())
                    .read(),
            )
            .map_err(|e| SolverError::Call(CallError::Client(e)))?;
        Ok(Self {
            client,
            name,
            served,
            keep: None,
            runtime,
        })
    }

    /// The link, keeping `keep` alive as long as itself: the solver's process.
    #[must_use]
    pub fn keeping(mut self, keep: impl Send + 'static) -> Self {
        self.keep = Some(Box::new(keep));
        self
    }

    /// The solver's name.
    pub fn name(&self) -> &str {
        &self.name
    }

    /// Starts a run.
    ///
    /// # Errors
    ///
    /// The solver refuses the setup, or the call does not complete.
    pub fn init(&mut self, config: ConfigOwned) -> Result<(), SolverError> {
        Ok(self.runtime.block_on(
            self.client
                .init(config)
                .with_timeout(call_time_max())
                .call(),
        )?)
    }

    /// One tick: the solver's answer to `frame`.
    ///
    /// # Errors
    ///
    /// The solver faults, the call does not complete, or the status is too long.
    pub fn step(&mut self, frame: SensorFrame) -> Result<ReplyOwned, SolverError> {
        let reply = self
            .runtime
            .block_on(self.client.step(frame).with_timeout(call_time_max()).call())?;
        checked(reply)
    }

    /// One tick, and what the solver does after it, as it says: the phase is read right behind the step, in the
    /// same round trip.
    ///
    /// # Errors
    ///
    /// The solver faults, a call does not complete, or the status is too long.
    pub fn step_and_phase(
        &mut self,
        frame: SensorFrame,
    ) -> Result<(ReplyOwned, Phase), SolverError> {
        let step = self.client.step(frame).with_timeout(call_time_max()).call();
        let solver = self.client.solver();
        let phase_request = solver.read_phase().with_timeout(call_time_max()).read();
        // the server answers a connection's requests in order: the step's request goes out first
        // spirit-level: allow(lock-held-across) `read()` builds a property read request; no lock is held
        let (reply, phase) = self.runtime.block_on(both(step, phase_request));
        let phase = phase.map_err(|e| SolverError::Call(CallError::Client(e)));
        Ok((checked(reply?)?, phase?))
    }
}

/// `reply`, unless its status is too long.
fn checked(reply: ReplyOwned) -> Result<ReplyOwned, SolverError> {
    if reply.status.len() > STATUS_LEN_MAX {
        return Err(SolverError::StatusTooLong(reply.status.len()));
    }
    Ok(reply)
}

/// Both outputs, `first` polled before `second` each time, so `first` sends its request first.
async fn both<A: Future, B: Future>(first: A, second: B) -> (A::Output, B::Output) {
    let (mut first, mut second) = (std::pin::pin!(first), std::pin::pin!(second));
    let (mut a, mut b) = (None, None);
    std::future::poll_fn(|cx| {
        if a.is_none()
            && let Poll::Ready(out) = first.as_mut().poll(cx)
        {
            a = Some(out);
        }
        if b.is_none()
            && let Poll::Ready(out) = second.as_mut().poll(cx)
        {
            b = Some(out);
        }
        match (a.take(), b.take()) {
            (Some(x), Some(y)) => Poll::Ready((x, y)),
            (x, y) => {
                (a, b) = (x, y);
                Poll::Pending
            }
        }
    })
    .await
}

fn call_time_max() -> Duration {
    Duration::from_millis(CALL_TIME_MS_MAX)
}

/// A runtime of one worker thread, for the client's event loop or an in-process solver's server.
fn runtime(thread_name: &str) -> Result<tokio::runtime::Runtime, SolverError> {
    tokio::runtime::Builder::new_multi_thread()
        .worker_threads(1)
        .thread_name(thread_name)
        .enable_all()
        .build()
        .map_err(SolverError::Runtime)
}

#[cfg(test)]
mod tests;
