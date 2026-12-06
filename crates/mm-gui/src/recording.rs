//! The app's tape: every run it plays, recorded as a run of one eventfull project.
//!
//! The project lives as long as the app: in a temporary folder of its own, removed at the end, or at the path
//! `--record` names, kept. Each run the app starts or restarts is a new run in it, after the runs before it on the
//! project's time axis, the project's run gap between them.

use eventfull_store::Store;
use eventfull_time::Tick;
use mm_core::sim::SimulationSession;
use mm_tape::{RunId, RunRecorder, TapeError, TapeProject};
use std::path::{Path, PathBuf};
use std::sync::Arc;
use std::time::Duration;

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

/// A run of the project and the tick it starts at on the project's time axis.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) struct RunStart {
    pub(crate) id: RunId,
    pub(crate) start: Tick,
}

/// The project the app records into and the run being recorded.
pub(crate) struct Recording {
    /// None once closed.
    project: Option<TapeProject>,
    run: Option<RunRecorder>,
    /// The runs begun, in the order they began and lie on the time axis; the last is being recorded or ended last.
    runs: Vec<RunStart>,
    /// The tick the last run ended at, once it ended.
    ended: Option<Tick>,
    /// The temporary folder holding the project, removed at the end; None for a project at a path given.
    temp_dir: Option<PathBuf>,
}

impl Recording {
    /// A project in a new temporary folder, removed when the recording closes, `gap` from the end of one run to the
    /// start of the next.
    pub(crate) fn temporary(gap: Duration) -> Result<Self, RecordingError> {
        let dir = new_temp_dir()?;
        match TapeProject::create_live(&dir.join(TEMP_PROJECT)) {
            Ok(project) => Ok(Self::of(project.with_run_gap(gap), Some(dir))),
            Err(e) => {
                std::fs::remove_dir_all(&dir).map_err(|io| RecordingError::Folder(dir, io))?;
                Err(e.into())
            }
        }
    }

    /// A new project at `path`, kept when the recording closes, `gap` from the end of one run to the start of the
    /// next; refused when `path` is there already.
    pub(crate) fn at(path: &Path, gap: Duration) -> Result<Self, RecordingError> {
        let project = TapeProject::create_live(path)?.with_run_gap(gap);
        Ok(Self::of(project, None))
    }

    /// The recording into `project`, which holds no run yet, in the temporary folder `temp_dir` if any.
    fn of(project: TapeProject, temp_dir: Option<PathBuf>) -> Self {
        Self {
            project: Some(project),
            run: None,
            runs: Vec::new(),
            ended: None,
            temp_dir,
        }
    }

    /// Record `session`, which has not stepped yet, as a new run, once the run before has ended; its start is handed
    /// to the store at once, for the maze view to show.
    pub(crate) fn begin(&mut self, session: &SimulationSession) -> Result<(), TapeError> {
        debug_assert!(self.run.is_none(), "the run before ends first");
        let Some(project) = &self.project else {
            return Ok(());
        };
        let run = project.begin(session)?;
        self.runs.push(RunStart {
            id: run.id(),
            start: run.steps().start(),
        });
        self.ended = None;
        self.run = Some(run);
        self.flush(session)
    }

    /// The run begun last, which the maze view shows live; none before the first.
    pub(crate) fn newest(&self) -> Option<RunId> {
        self.runs.last().map(|r| r.id)
    }

    /// Whether a run is being recorded now.
    pub(crate) fn is_recording(&self) -> bool {
        self.run.is_some()
    }

    /// The runs begun, in the order they lie on the time axis.
    pub(crate) fn runs(&self) -> &[RunStart] {
        &self.runs
    }

    /// The run whose stretch of the time axis holds `t`: the last to start at or before it, the first before any.
    pub(crate) fn run_at(&self, t: Tick) -> Option<RunId> {
        let after = self.runs.partition_point(|r| r.start <= t);
        self.runs.get(after.saturating_sub(1)).map(|r| r.id)
    }

    /// The start of the run after run `id`; none for the newest.
    pub(crate) fn next_start(&self, id: RunId) -> Option<Tick> {
        let at = self.runs.iter().position(|r| r.id == id)?;
        self.runs.get(at + 1).map(|r| r.start)
    }

    /// The tick the time axis ends at: the newest step of the run being recorded, else the end of the last run.
    pub(crate) fn end(&self) -> Option<Tick> {
        self.run
            .as_ref()
            .map(RunRecorder::newest_tick)
            .or(self.ended)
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
        self.end_run(|run| run.finish(session))
    }

    /// End the run of a session the solver ended, for `why`: aborted, with what it holds.
    pub(crate) fn abort(&mut self, why: &str) -> Result<(), TapeError> {
        self.end_run(|run| run.abort(why))
    }

    /// End the run being recorded, if any, through `end`, keeping where it ended on the time axis.
    fn end_run(
        &mut self,
        end: impl FnOnce(RunRecorder) -> Result<RunId, TapeError>,
    ) -> Result<(), TapeError> {
        let Some(run) = self.run.take() else {
            return Ok(());
        };
        self.ended = Some(run.newest_tick());
        end(run).map(drop)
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

    fn ms(ms: i64) -> Tick {
        Tick(ms * 1_000_000)
    }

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
        let mut recording = Recording::at(&path, Duration::from_millis(250)).unwrap();
        let mut ends = Vec::new();
        for start_ms in [0, 750] {
            let mut sim = session();
            recording.begin(&sim).unwrap();
            let recorder = recording.observer().expect("a run is recorded");
            sim.advance_observed(0.5, recorder).unwrap();
            recording.flush(&sim).unwrap();
            assert_eq!(recording.end(), Some(ms(start_ms + 500)), "its newest step");
            recording.finish(&sim).unwrap();
            ends.push(recording.end().expect("the run ended"));
        }
        let &[first, second] = recording.runs() else {
            panic!("two runs, not {:?}", recording.runs());
        };
        assert_eq!(
            (first.start, second.start),
            (ms(0), ms(750)),
            "the second 250 ms after the first"
        );
        assert_eq!(ends, [ms(500), ms(1250)]);
        assert_eq!(recording.newest(), Some(second.id));
        let at = |t| recording.run_at(t);
        assert_eq!(at(ms(600)), Some(first.id), "the gap is the first's");
        assert_eq!(at(ms(750)), Some(second.id));
        assert_eq!(at(Tick(-1)), Some(first.id), "before all: the first");
        assert_eq!(recording.next_start(first.id), Some(ms(750)));
        assert_eq!(recording.next_start(second.id), None, "the newest");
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
        let mut recording = Recording::temporary(mm_tape::RUN_GAP_DEFAULT).unwrap();
        let dir = recording.temp_dir.clone().expect("a temporary folder");
        assert!(dir.join(TEMP_PROJECT).exists());
        recording.begin(&session()).unwrap();
        recording.close().unwrap();
        assert!(!dir.exists(), "the folder is removed");
    }
}
