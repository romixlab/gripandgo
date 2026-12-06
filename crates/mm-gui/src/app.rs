//! The app's state: the maze, robot and solver chosen, the session running and how it plays.

use crate::maze_ids::MazeIds;
use crate::picker::FilePickerModal;
use crate::presets::{
    SolverEntry, SolverSource, discover_algos, discover_mazes, discover_robots, select_solver,
};
use crate::recording::Recording;
use crate::session::{Settled, Setup, Started, Starter, error_chain};
use crate::shown::ShownRun;
use crate::sound::Sound;
use crate::timeline::TimelinePanel;
use crate::timeline::link::Place;
use crate::worker;
use eframe::egui::{self, Key, Vec2};
use mm_core::cad::{CadModel, CadUnits};
use mm_core::find_simulation_root;
use mm_core::maze::Maze;
use mm_core::maze_id::MazeId;
use mm_core::observe::SessionObserver;
use mm_core::physics::RobotProfile;
use mm_core::sim::{SimSettings, SimulationSession, TrailColorMode};
use mm_tape::TapeError;
use std::path::PathBuf;

/// How far [`MicromouseGuiApp::run_on`] runs the session.
#[derive(Clone, Copy)]
enum Span {
    /// Simulated seconds, a frame's worth: the part of a step left over is run later.
    Time(f32),
    /// Whole physics steps.
    Steps(u64),
}

#[derive(Clone)]
pub(crate) struct NamedEntry {
    pub(crate) label: String,
    pub(crate) path: Option<PathBuf>,
}

pub(crate) struct MicromouseGuiApp {
    pub(crate) root_dir: PathBuf,
    pub(crate) sdk_dir: PathBuf,

    pub(crate) maze_presets: Vec<NamedEntry>,
    pub(crate) selected_maze_idx: usize,
    pub(crate) maze: Maze,
    pub(crate) edit_walls_mode: bool,
    /// Generated mazes by id: Random, Next and the id typed in.
    pub(crate) maze_ids: MazeIds,

    pub(crate) robot_presets: Vec<NamedEntry>,
    pub(crate) selected_robot_idx: usize,
    pub(crate) robot: RobotProfile,
    pub(crate) cad: CadModel,
    pub(crate) kinetic_grip_ratio: f32,

    pub(crate) algo_presets: Vec<SolverEntry>,
    pub(crate) selected_algo_idx: usize,

    pub(crate) sensor_hz: f32,
    /// The run shown; until the first start is installed, the built-in demo's, not recorded.
    pub(crate) session: SimulationSession,
    /// The session being started on a worker.
    pub(crate) starter: Starter<Started>,

    // Playback & timeline scrubbing state
    pub(crate) playing: bool,
    pub(crate) playback_speed: f32,
    /// Where the maze view is in the run shown.
    pub(crate) place: Place,
    /// A step moved the place since the timeline last drew: it keeps the cursor in view.
    pub(crate) stepped: bool,

    // View options
    pub(crate) trail_mode: TrailColorMode,
    pub(crate) show_sensors: bool,
    pub(crate) zoom: f32,
    pub(crate) pan_px: Vec2,

    // Status / error toast
    pub(crate) banner_message: Option<(String, bool)>,
    pub(crate) picker: Option<FilePickerModal>,
    pub(crate) auto_screenshot: Option<(f32, PathBuf, bool)>,

    /// The timeline over the tape; it holds the tape's store, so it goes before the tape closes.
    pub(crate) timeline: TimelinePanel,
    /// The run the maze view shows, read from the tape; it holds the tape's store too.
    pub(crate) shown: ShownRun,
    /// The tape every run is recorded to.
    pub(crate) recording: Recording,
    /// The robot's sound, played from the tape while a run plays.
    pub(crate) sound: Sound,
}

impl MicromouseGuiApp {
    pub(crate) fn new(
        cc: &eframe::CreationContext<'_>,
        args: &[String],
        recording: Recording,
    ) -> Self {
        // the device opened before the first run: its sound is kept at the rate the device plays
        let mut app = Self::with_sound(
            find_simulation_root(),
            args,
            recording,
            Sound::on_default_device(),
        );
        app.timeline = TimelinePanel::new(cc.wgpu_render_state.clone());
        app
    }

    /// The app with the mazes, robots and solvers found under `root_dir`, recording its runs to `recording`.
    #[cfg(test)]
    pub(crate) fn new_in(root_dir: PathBuf, args: &[String], recording: Recording) -> Self {
        Self::with_sound(root_dir, args, recording, Sound::unopened())
    }

    /// The app with the mazes, robots and solvers found under `root_dir`, recording its runs to `recording`, the
    /// robot's sound played by `sound`.
    fn with_sound(
        root_dir: PathBuf,
        args: &[String],
        mut recording: Recording,
        sound: Sound,
    ) -> Self {
        sound.apply_keeping(&mut recording);
        let sdk_dir = root_dir.join("sdk");

        let maze_presets = discover_mazes(&root_dir);
        let robot_presets = discover_robots(&root_dir);
        let mut algo_presets = discover_algos(&root_dir);

        let mut selected_maze_idx = 0usize;
        let mut maze = maze_presets
            .first()
            .and_then(|e| e.path.as_ref())
            .and_then(|p| Maze::load_from_path(p).ok())
            .unwrap_or_else(|| Maze::generate_solvable(16, 16, 2019));

        let mut selected_robot_idx = 0usize;
        let (mut robot, mut cad) = robot_presets
            .first()
            .and_then(|e| e.path.as_ref())
            .and_then(|p| RobotProfile::load_toml(p).ok())
            .unwrap_or_else(|| (RobotProfile::default(), CadModel::default_classic_chassis()));

        let mut selected_algo_idx = 0usize;
        let mut playing = true;
        let mut auto_screenshot: Option<(f32, PathBuf, bool)> = None;

        // Parse simple optional startup CLI flags
        let mut rest = args.iter().skip(1);
        while let Some(arg) = rest.next() {
            match arg.as_str() {
                "--paused" => playing = false,
                "--screenshot-after-sec" => {
                    if let (Some(sec), Some(path)) = (rest.next(), rest.next())
                        && let Ok(sec) = sec.parse::<f32>()
                    {
                        auto_screenshot = Some((sec, PathBuf::from(path), false));
                    }
                }
                "--maze" => {
                    let Some(spec) = rest.next() else { continue };
                    // a maze file, else a generated maze's id
                    let loaded = Maze::load_from_path(&PathBuf::from(spec))
                        .ok()
                        .or_else(|| spec.parse::<MazeId>().ok().map(MazeId::maze));
                    if let Some(m) = loaded {
                        maze = m;
                        selected_maze_idx = usize::MAX;
                    }
                }
                "--cad" => {
                    let Some(path) = rest.next() else { continue };
                    let p = PathBuf::from(path);
                    if let Ok(c) = CadModel::load_from_path(&p, CadUnits::Auto) {
                        cad = c;
                        robot.cad_file = Some(p.to_string_lossy().into_owned());
                        selected_robot_idx = usize::MAX;
                    }
                }
                "--algo" => {
                    let Some(spec) = rest.next() else { continue };
                    selected_algo_idx = select_solver(&mut algo_presets, spec);
                }
                _ => {}
            }
        }

        let kinetic_grip_ratio =
            (robot.mu_kinetic.get() / robot.mu_static.get().max(0.1)).clamp(0.50, 0.90);
        let sensor_hz = 50.0f32;
        let (shown, _) = Setup {
            solver: SolverSource::Builtin(&mm_builtin::DEMO),
            sdk_dir: sdk_dir.clone(),
            maze: maze.clone(),
            robot: robot.clone(),
            cad: cad.clone(),
            settings: run_settings(sensor_hz),
        }
        .start();

        let mut app = Self {
            root_dir,
            sdk_dir,
            maze_presets,
            selected_maze_idx: selected_maze_idx.min(100),
            maze,
            edit_walls_mode: false,
            maze_ids: MazeIds::default(),
            robot_presets,
            selected_robot_idx: selected_robot_idx.min(100),
            robot,
            cad,
            kinetic_grip_ratio,
            algo_presets,
            selected_algo_idx,
            sensor_hz,
            session: shown,
            starter: Starter::new(),
            playing: false,
            playback_speed: 1.0,
            place: Place::Live,
            stepped: false,
            trail_mode: TrailColorMode::RunProgress,
            show_sensors: true,
            zoom: 1.0,
            pan_px: Vec2::ZERO,
            banner_message: None,
            picker: None,
            auto_screenshot,
            timeline: TimelinePanel::new(None),
            shown: ShownRun::default(),
            recording,
            sound,
        };
        app.rebuild_simulation(playing);
        app
    }

    /// What a run of the chosen solver starts with.
    fn setup(&self) -> Setup {
        Setup {
            solver: self
                .algo_presets
                .get(self.selected_algo_idx)
                .map_or(SolverSource::Builtin(&mm_builtin::DEMO), |e| {
                    e.source.clone()
                }),
            sdk_dir: self.sdk_dir.clone(),
            maze: self.maze.clone(),
            robot: self.robot.clone(),
            cad: self.cad.clone(),
            settings: run_settings(self.sensor_hz),
        }
    }

    /// Starts a new run of the chosen solver, playing when `auto_play`. A solver from a file is built and started on a
    /// worker, and its run installed once it is there; a built-in solver starts at once.
    pub(crate) fn rebuild_simulation(&mut self, auto_play: bool) {
        let setup = self.setup();
        if let SolverSource::Builtin(_) = setup.solver {
            self.starter.cancel();
            self.install(setup.start(), auto_play);
            return;
        }
        let solver = self
            .algo_presets
            .get(self.selected_algo_idx)
            .map_or_else(|| "the solver".to_owned(), |e| e.label.clone());
        let ready = self.starter.request(solver, auto_play);
        self.playing = auto_play;
        let spawned = worker::spawn("mmsim-solver-start", move || {
            // a start requested since supersedes this one: the send fails and the session ends here, off the UI thread
            ready.send(setup.start()).ok();
        });
        if let Err(e) = spawned {
            self.starter.cancel();
            let why = format!("Cannot start the solver: {}", error_chain(&e));
            self.banner_message = Some((why, true));
        }
    }

    /// Installs the session started on a worker, once it is there.
    pub(crate) fn take_started(&mut self) {
        match self.starter.poll() {
            None => {}
            Some(Settled::Ready { started, play }) => self.install(started, play),
            Some(Settled::Lost { solver }) => {
                let why = format!("Starting {solver} ended without a session");
                self.banner_message = Some((why, true));
            }
        }
    }

    /// Shows the session `started`, recorded as a new run from here, playing when `play`.
    fn install(&mut self, (session, err): Started, play: bool) {
        let old = std::mem::replace(&mut self.session, session);
        let ended = self.recording.finish(&old);
        retire(old);
        if let Some(e) = err {
            self.banner_message = Some((e, true));
        }
        self.sound.apply_keeping(&mut self.recording);
        let begun = self.recording.begin(&self.session);
        self.report_tape(ended.and(begun));
        self.place = Place::Live;
        self.playing = play;
        self.sync_shown();
    }

    /// Restarts the run at `sensor_hz`, playing or paused as it was. The solver takes its step period once, when the
    /// run starts, so a new rate takes a new run.
    pub(crate) fn set_sensor_hz(&mut self, sensor_hz: f32) {
        self.sensor_hz = sensor_hz;
        self.rebuild_simulation(self.playing);
    }

    /// Runs the session on by `duration_s`, recorded; a solver that fails stops playback and shows why. The run's
    /// tape ends with the session, and holds every step taken so far. Nothing runs while a new session starts.
    pub(crate) fn advance(&mut self, duration_s: f32) {
        self.run_on(Span::Time(duration_s));
    }

    /// [`advance`](Self::advance) by exactly `steps` physics steps.
    pub(crate) fn advance_steps(&mut self, steps: u64) {
        self.run_on(Span::Steps(steps));
    }

    fn run_on(&mut self, span: Span) {
        if self.starter.starting().is_some() {
            return;
        }
        let observer = self
            .recording
            .observer()
            .map(|recorder| recorder as &mut dyn SessionObserver);
        let stepped = match (span, observer) {
            (Span::Time(duration_s), Some(observer)) => {
                self.session.advance_observed(duration_s, observer)
            }
            (Span::Time(duration_s), None) => self.session.advance_by(duration_s),
            (Span::Steps(steps), observer) => self.session.advance_steps(steps, observer),
        };
        let taped = match stepped {
            Err(e) => {
                let why = error_chain(&e);
                self.playing = false;
                self.banner_message = Some((format!("Solver stopped: {why}"), true));
                self.recording.abort(&why)
            }
            Ok(()) if self.session.is_finished() => self.recording.finish(&self.session),
            Ok(()) => self.recording.flush(&self.session),
        };
        self.report_tape(taped);
    }

    /// Shows why the tape stopped recording, when it did.
    fn report_tape(&mut self, taped: Result<(), TapeError>) {
        if let Err(e) = taped {
            self.banner_message = Some((tape_stopped(&e), true));
        }
    }

    /// Reads the run at the place shown on from the tape, and the robot there; a read that fails shows why.
    ///
    /// Live shows the newest run; a place on the time axis shows the run whose stretch holds it.
    pub(crate) fn sync_shown(&mut self) {
        let id = match self.place {
            Place::Live => self.recording.newest(),
            Place::At(t) => self.recording.run_at(t),
        };
        let next = id.and_then(|id| self.recording.next_start(id));
        let read = match self.recording.store() {
            Some(store) => self.shown.sync(store, (id, next), self.place),
            None => Ok(()),
        };
        if let Err(e) = read {
            self.banner_message =
                Some((format!("Cannot read the tape: {}", error_chain(&e)), true));
        }
    }

    /// Shows the tape at `place`: the run there and the robot in it, read from the tape.
    pub(crate) fn show_place(&mut self, place: Place) {
        self.place = place;
        self.sync_shown();
    }

    /// Moves the maze view one physics step on: along the tape, or, at its newest step, the run takes one.
    pub(crate) fn step_once(&mut self) {
        self.step_to(|step| step + 1);
    }

    /// Moves the maze view on to the next sensor tick: along the tape, or past its newest step, the run takes the
    /// steps to it.
    pub(crate) fn step_tick(&mut self) {
        let every = u64::from(self.session.settings.sensor_every_steps());
        self.step_to(|step| (step / every + 1) * every);
    }

    /// Moves the maze view back to the sensor tick before the step shown, along the tape.
    pub(crate) fn step_tick_back(&mut self) {
        let every = u64::from(self.session.settings.sensor_every_steps());
        self.step_to(|step| (step.saturating_sub(1) / every) * every);
    }

    /// Moves the maze view back one physics step, along the tape.
    pub(crate) fn step_once_back(&mut self) {
        self.step_to(|step| step.saturating_sub(1));
    }

    /// Moves the maze view to the step `next` gives of the step shown, pausing the run.
    fn step_to(&mut self, next: impl Fn(u64) -> u64) {
        self.playing = false;
        self.stepped = true;
        let shown = self.shown.steps().map(|s| (s, s.step(self.place)));
        let target = next(shown.map_or(self.session.physics_steps(), |(_, step)| step));
        if let Some(place) = shown.and_then(|(s, _)| s.place_of(target)) {
            self.show_place(place);
        } else {
            self.place = Place::Live;
            self.advance_steps(target.saturating_sub(self.session.physics_steps()));
            self.sync_shown();
        }
    }

    pub(crate) fn handle_shortcuts(&mut self, ctx: &egui::Context) {
        if self.picker.is_some() {
            if ctx.input(|i| i.key_pressed(Key::Escape)) {
                self.picker = None;
            }
            return;
        }
        // a key typed into a text field is the field's
        if ctx.text_edit_focused() {
            return;
        }
        let (play_pause, reset, slower, faster) = ctx.input(|i| {
            (
                i.key_pressed(Key::Space) || i.key_pressed(Key::K),
                i.key_pressed(Key::R),
                i.key_pressed(Key::Minus),
                i.key_pressed(Key::Plus) || i.key_pressed(Key::Equals),
            )
        });
        if play_pause {
            if self.session.is_finished() && self.place == Place::Live {
                self.rebuild_simulation(true);
            } else {
                self.playing = !self.playing;
            }
        }
        if reset {
            self.rebuild_simulation(false);
        }
        if slower {
            self.playback_speed = (self.playback_speed * 0.5).max(0.125);
        }
        if faster {
            self.playback_speed = (self.playback_speed * 2.0).min(16.0);
        }
        // as in a video editor: L forward, J back, a sensor tick each, one physics step with Shift
        let (forward, back, shift) = ctx.input(|i| {
            (
                i.key_pressed(Key::L),
                i.key_pressed(Key::J),
                i.modifiers.shift,
            )
        });
        match (forward, back, shift) {
            (true, _, false) => self.step_tick(),
            (true, _, true) => self.step_once(),
            (false, true, false) => self.step_tick_back(),
            (false, true, true) => self.step_once_back(),
            (false, false, _) => {}
        }
    }
}

impl eframe::App for MicromouseGuiApp {
    fn ui(&mut self, ui: &mut egui::Ui, _frame: &mut eframe::Frame) {
        self.render_ui(ui);
    }

    #[expect(
        clippy::print_stderr,
        reason = "the window is gone at exit, so stderr is the only place to report a tape that did not close"
    )]
    fn on_exit(&mut self) {
        // the timeline's worker, the run shown and the sound's player hold the tape's store until they go
        self.timeline = TimelinePanel::new(None);
        self.sound.close();
        self.shown = ShownRun::default();
        self.recording.finish(&self.session).ok();
        if let Err(e) = self.recording.close() {
            eprintln!("The tape did not close: {}", error_chain(&e));
        }
    }
}

/// The settings of a run with the solver ticking at `sensor_hz`.
fn run_settings(sensor_hz: f32) -> SimSettings {
    SimSettings {
        physics_hz: 1000.0,
        sensor_hz,
        max_time_s: 140.0,
    }
}

/// Ends `session` on a worker, since its solver's process is killed and waited for.
fn retire(session: SimulationSession) {
    // a thread refused drops the session here instead
    worker::spawn("mmsim-solver-stop", move || drop(session)).ok();
}

/// The banner of a tape that stopped recording for `e`.
fn tape_stopped(e: &TapeError) -> String {
    format!("Recording stopped: {}", error_chain(e))
}
