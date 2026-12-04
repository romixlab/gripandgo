//! The app's tape: every run it plays, recorded as a run of one eventfull project.
//!
//! The project lives as long as the app: in a temporary folder of its own, removed at the end, or at the path
//! `--record` names, kept. Each run the app starts or restarts is a new run in it, shown over the runs before it.

use eventfull_store::Store;
use mm_core::sim::SimulationSession;
use mm_tape::{RunId, RunRecorder, TapeError, TapeProject};
use std::path::{Path, PathBuf};
use std::sync::Arc;

/// Temporary folders tried, numbered after the process id, before giving up.
const TEMP_FOLDERS_MAX: u32 = 64;

/// The project file's name in its temporary folder.
const TEMP_PROJECT: &str = "session.wwt";

/// Why the app's tape could not be made or kept.
#[derive(Debug)]
pub(crate) enum RecordingError {
    /// The temporary folder could not be made or removed.
    Folder(PathBuf, std::io::Error),
    /// The project refused.
    Tape(TapeError),
}

impl std::fmt::Display for RecordingError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            Self::Folder(path, _) => write!(f, "the tape's folder {}", path.display()),
            Self::Tape(_) => f.write_str("the tape refused"),
        }
    }
}

impl std::error::Error for RecordingError {
    fn source(&self) -> Option<&(dyn std::error::Error + 'static)> {
        match self {
            Self::Folder(_, e) => Some(e),
            Self::Tape(e) => Some(e),
        }
    }
}

impl From<TapeError> for RecordingError {
    fn from(e: TapeError) -> Self {
        Self::Tape(e)
    }
}

/// The project the app records into and the run being recorded.
pub(crate) struct Recording {
    /// None once closed.
    project: Option<TapeProject>,
    run: Option<RunRecorder>,
    /// The run begun last, which the maze view shows; it stays after the run ends, until the next begins.
    shown: Option<RunId>,
    /// The temporary folder holding the project, removed at the end; None for a project at a path given.
    temp_dir: Option<PathBuf>,
}

impl Recording {
    /// A project in a new temporary folder, removed when the recording closes.
    pub(crate) fn temporary() -> Result<Self, RecordingError> {
        let dir = new_temp_dir()?;
        match TapeProject::create_live(&dir.join(TEMP_PROJECT)) {
            Ok(project) => Ok(Self {
                project: Some(project),
                run: None,
                shown: None,
                temp_dir: Some(dir),
            }),
            Err(e) => {
                std::fs::remove_dir_all(&dir).map_err(|io| RecordingError::Folder(dir, io))?;
                Err(e.into())
            }
        }
    }

    /// A new project at `path`, kept when the recording closes; refused when `path` is there already.
    pub(crate) fn at(path: &Path) -> Result<Self, RecordingError> {
        Ok(Self {
            project: Some(TapeProject::create_live(path)?),
            run: None,
            shown: None,
            temp_dir: None,
        })
    }

    /// Record `session`, which has not stepped yet, as a new run, once the run before has ended; its start is handed
    /// to the store at once, for the maze view to show.
    pub(crate) fn begin(&mut self, session: &SimulationSession) -> Result<(), TapeError> {
        debug_assert!(self.run.is_none(), "the run before ends first");
        let Some(project) = &self.project else {
            return Ok(());
        };
        let run = project.begin(session)?;
        self.shown = Some(run.id());
        self.run = Some(run);
        self.flush(session)
    }

    /// The run begun last, which the maze view shows; none before the first.
    pub(crate) fn shown(&self) -> Option<RunId> {
        self.shown
    }

    /// The project's store, for a timeline to read; none once closed.
    pub(crate) fn store(&self) -> Option<&Arc<Store>> {
        self.project.as_ref().map(TapeProject::store)
    }

    /// The recorder to step the session with; none while no run is recorded.
    pub(crate) fn observer(&mut self) -> Option<&mut RunRecorder> {
        self.run.as_mut()
    }

    /// Hand what the run holds to the store, so a reader sees it up to now; a write that failed ends the run, aborted,
    /// and says why.
    pub(crate) fn flush(&mut self, session: &SimulationSession) -> Result<(), TapeError> {
        let Some(run) = &mut self.run else {
            return Ok(());
        };
        run.flush();
        if run.failure().is_none() {
            return Ok(());
        }
        self.finish(session)
    }

    /// End the run of `session`: closed, or aborted when a write failed.
    pub(crate) fn finish(&mut self, session: &SimulationSession) -> Result<(), TapeError> {
        self.run
            .take()
            .map_or(Ok(()), |run| run.finish(session).map(drop))
    }

    /// End the run of a session the solver ended, for `why`: aborted, with what it holds.
    pub(crate) fn abort(&mut self, why: &str) -> Result<(), TapeError> {
        self.run
            .take()
            .map_or(Ok(()), |run| run.abort(why).map(drop))
    }

    /// Close the project, a run still recorded aborted, and remove its temporary folder; a second close does nothing.
    pub(crate) fn close(&mut self) -> Result<(), RecordingError> {
        let aborted = self.abort("the app closed").map_err(RecordingError::from);
        let closed = self
            .project
            .take()
            .map_or(Ok(()), |p| p.close().map_err(RecordingError::from));
        let removed = self.temp_dir.take().map_or(Ok(()), |dir| {
            std::fs::remove_dir_all(&dir).map_err(|e| RecordingError::Folder(dir, e))
        });
        aborted.and(closed).and(removed)
    }
}

impl Drop for Recording {
    /// Closes what the app did not: the app's exit closes it first and reports a failure, a drop has nowhere to.
    fn drop(&mut self) {
        self.close().ok();
    }
}

/// A new folder of this process's own under the system's temporary folder.
fn new_temp_dir() -> Result<PathBuf, RecordingError> {
    let base = std::env::temp_dir();
    let pid = std::process::id();
    let mut last = None;
    for n in 0..TEMP_FOLDERS_MAX {
        let dir = base.join(format!("mmsim-gui-{pid}-{n}"));
        match std::fs::create_dir(&dir) {
            Ok(()) => return Ok(dir),
            Err(e) if e.kind() == std::io::ErrorKind::AlreadyExists => last = Some((dir, e)),
            Err(e) => return Err(RecordingError::Folder(dir, e)),
        }
    }
    let (dir, e) = last.expect("TEMP_FOLDERS_MAX is above 0, so a folder was tried");
    Err(RecordingError::Folder(dir, e))
}

#[cfg(test)]
mod tests {
    use super::*;
    use eventfull_store::{Follow, Store, StoreOptions};
    use mm_core::cad::CadModel;
    use mm_core::maze::Maze;
    use mm_core::physics::RobotProfile;
    use mm_core::sim::SimSettings;
    use mm_core::solver::SolverLink;

    /// A session of the built-in demo on a small maze.
    fn session() -> SimulationSession {
        SimulationSession::new(
            Maze::generate_solvable(8, 8, 7),
            RobotProfile::default(),
            CadModel::default_classic_chassis(),
            SimSettings::default(),
            SolverLink::builtin_demo().unwrap(),
        )
        .unwrap()
    }

    #[test]
    fn each_run_of_one_setup_is_a_run_of_the_project_kept_at_its_path() {
        let dir = std::env::temp_dir().join(format!("mm_gui_recording_{}", std::process::id()));
        std::fs::remove_dir_all(&dir).ok();
        std::fs::create_dir_all(&dir).unwrap();
        let path = dir.join("runs.wwt");
        let mut recording = Recording::at(&path).unwrap();
        for _ in 0..2 {
            let mut sim = session();
            recording.begin(&sim).unwrap();
            let recorder = recording.observer().expect("a run is recorded");
            sim.advance_observed(0.5, recorder).unwrap();
            recording.flush(&sim).unwrap();
            recording.finish(&sim).unwrap();
        }
        recording.close().unwrap();
        recording.close().unwrap();

        let store =
            Store::open_read(&path, StoreOptions::deterministic(), Follow::OnRefresh).unwrap();
        assert_eq!(
            store.snapshot().unwrap().closed.len(),
            2,
            "two runs, both closed"
        );
        drop(store);
        std::fs::remove_dir_all(&dir).unwrap();
    }

    #[test]
    fn a_temporary_project_goes_with_its_folder_when_it_closes() {
        let mut recording = Recording::temporary().unwrap();
        let dir = recording.temp_dir.clone().expect("a temporary folder");
        assert!(dir.join(TEMP_PROJECT).exists());
        recording.begin(&session()).unwrap();
        recording.close().unwrap();
        assert!(!dir.exists(), "the folder is removed");
    }
}
