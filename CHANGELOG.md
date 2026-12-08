# Changelog

All notable changes to this project are recorded here. The format follows [Keep a Changelog](https://keepachangelog.com/en/1.1.0/).

## [Unreleased]

### Added

- `mmsim --version` and `mmsim-gui --version` print version, git SHA and commit time (CLI-4).
- Heading, pose and drive mode lanes draw as icons; the pose in the maze's outline (GUI-13).
- A robot profile's `[acoustics]` table sets gears, PWM, fan, buzzer and sound levels; runs record it (SIM-13).
- `mm-sound` synthesizes a recorded run's sound: gear whine, PWM, fan, tyre scrub, wall knocks and buzzer (SND-1).
- `mmsim run --audio PATH.wav` writes the run's synthesized sound as a WAV file (CLI-5).
- `mm-sound` reads a tape's sound along its time axis for an eventfull player, a live run included (SND-2).
- mmsim-gui plays the robot's sound live and in replay, with mute, volume and live lag settings (GUI-14).
- `mm-sound` keeps a run's sound, its mix and each part, as memory-only tracks of the run (SND-4).
- mmsim-gui draws the kept sound as lanes; its Kept menu sets the parts and the memory bound (GUI-17).
- Heading, pose and drive mode lanes start as icons over their data; the lane menu sets them back (GUI-19).
- mmsim-gui's views are tiles to arrange, tab and close; the layout is kept across starts (GUI-20).
- The Lag menu sets the sound device's period, 256 frames at start, and says what the device runs at (GUI-14).
- mmsim-gui keeps the timeline's layout across starts: lanes, groups, window and follow style (GUI-20).
- Solvers declare typed settings over the contract's `settings` slot; each run records the values it used (SDK-8).
- C and C++ solvers declare settings with `MM_SETTINGS`, a struct and a table of its fields (SDK-8).
- The reference solver's `per_cell_braking` setting, on by default; off, it keeps its speed up a straight (SDK-8).
- The contract carries the robot's downforce, a suction fan's pull (SDK-9).
- mmsim-gui's Solver settings form sets the solver's settings between runs (GUI-18).
- `mmsim run --set NAME=VALUE` sets a solver setting; `mmsim algo settings` lists them (CLI-6).
- `PhysicsState` reports each wheel's rim speed; the encoders count wheel spin (SIM-15).

### Changed

- Takes eventfull 0.84.1: no icon or value shows past a stopped run's end (GUI-3, GUI-19).
- Takes eventfull 0.84.0: a followed zoom also hides fast dots (GUI-3).
- Takes eventfull 0.83.0: the timeline's gear sets follow to Scroll, Page or Sweep; scrolling hides fast dots (GUI-3).
- Sliding tyres pull along each wheel's contact-patch slip with kinetic grip; power-over slides hold 50 to 60 degrees (SIM-15).
- **Breaking:** Takes eventfull 0.82.1 and ww_tape 0.28.0: older tapes no longer open (GUI-3).
- Takes eventfull 0.81.0 and ww_tape 0.27.1: recorded projects open with fewer reads (GUI-3).
- Takes eventfull 83283425: play joins the sound heard, and the sound device's period is a setting (GUI-1).
- mmsim-gui's run keys are Run menu actions; messages show in the bottom bar, not a banner (GUI-20).
- mmsim-gui's playback and sound controls sit on the bottom bar; their views are gone (GUI-20).
- Kansei drift is its own solver, `kansei_rust`; the reference solver loses its kansei option (SDK-7).
- Kansei redraws drifted corners as arcs and slides through them at up to 40 degrees (SDK-7).
- The contract's friction coefficients are the ones the physics applies at the robot's load (SDK-9).
- C and C++ solvers build against ABI 4: `MmRobot` gains `downforce_mn`, and `mm_settings` is a new export (SDK-1).
- Kansei drifts up to 20 degrees, turns its body gently in a slide and grips between corners (SDK-7).
- Kansei turns the body at the slide's yaw authority from the contract; the heavy prototype drifts again (SDK-7).
- Live sound starts 25 ms behind the live edge, not 100 ms; it restarts past 100 ms, not 400 (GUI-14).
- Runs of one tape lie one after another on its time axis; `mmsim sweep --run-gap-s` sets the gap (SIM-5).
- mmsim-gui puts each restart after the run before, `--run-gap-s` apart; the maze view shows the run under the cursor (GUI-3).
- Live sensor and command lanes end at their last sample; "ago" stops blinking (GUI-3).
- Takes eventfull 0.66.0: a new segment of a lane no longer fades in (GUI-3).
- Takes eventfull 0e353efe: a state band ends with its run (SIM-5).
- Takes eventfull e931df49 and ww_tape 0.21.0: lane hues, byte sizes, prefixed units, quantities to their resolution (GUI-3).
- Takes eventfull 054d43b9: series lanes keep their picture while a live run scrolls (GUI-3).
- Takes eventfull f462da39: a live lane's new segment draws whole, not faded in; diagonal scrolls pan both ways (GUI-3).
- Takes eventfull abee74c9: lanes draw as icons and data (GUI-19).
- Tapes recorded before ww_tape 0.21.0 no longer open: eventfull refuses their older wire line (SIM-5).
- Takes eventfull 4c04a736: the gap between runs folds into a band; the timeline's gear shows true time (GUI-3).
- Physics flags and wall bits keep bit summaries; zoomed-out digital lanes read no samples (SIM-5).
- The CAD model's tooltip shows by the bundle's fields: volume in cm³, yaw inertia in mm² (GUI-12).
- The end beep rings for 0.25 s after a run's last step, not before it (SND-1).
- A run that ended spans 0.25 s past its last step; the next starts the gap after that (SIM-5).
- `mmsim run --audio` writes the sound to the end beep's end, 0.25 s past the last step (CLI-5).
- Kept sound goes in as each step is recorded; sound lanes reach the live edge (SND-4, GUI-17).

### Removed

- Breaking: `KeptTail`, `TapeSound::with_tail`, `RunStream::held_to` and `SoundKeeper::begin`'s tail argument; nothing is held back (SND-4).

### Fixed

- After a pan or scrub, play and the follow button keep the timeline's cursor in view again, replaying too (GUI-3).
- The hover card shrinks to its content on another lane; takes eventfull 0.82.4 (GUI-3).
- Play after a pause moves the cursor from the next frame by its time, not standing, then jumping (GUI-1).
- Live lanes draw their newest sample in its own frame, playing or stepping; takes eventfull 9055c2a1 (GUI-3).
- A tape that does not open says the eventfull store failed, not that it refused a write (SIM-5).
- State lanes draw nothing between two runs: each run is shown over its own span (SIM-5).
- Playback at 60 Hz no longer runs 2% fast: frames keep the leftover part of a step (SIM-1).

## [0.2.0] - 2026-12-05

### Added

- GitHub Actions CI: `just lint` and `just test` on pushes to main and on pull requests.
- spirit_level checks, rustfmt and Clippy included (`just lint` is `spl check`), the standard `just` recipes and the repo's rule files.
- Each solver runs in its own process over wire_weaver; a crash or hang ends the run with an error (SIM-4).
- `docs/contract.md` describes the solver contract and how to write a solver in C, C++ and Rust.
- `micromouse_units.h` converts between floats and the contract's fixed-point integers in C and C++.
- `mmsim run --record` and `mmsim sweep --record` record runs at full rate as eventfull projects (SIM-5).
- A recorded run shows on its project's timeline from its start, over the runs before it (SIM-5).
- `mmsim-gui` records every run it plays to an eventfull project, kept with `--record PATH` (GUI-3).
- `mmsim-gui` shows the run on an eventfull timeline under the maze view, linked to the trail (GUI-3).
- The timeline draws phase, status and drive mode as coloured bands, and wall and contact flags as digital rows (GUI-3).
- Each timeline lane sets its value digits from its menu; values round instead of printing every float digit (GUI-3).
- Between samples a timeline lane shows the held sample, not both neighbours, so live values stop jittering (GUI-3).
- `examples/reference_rust`: a flood-fill reference solver that searches, returns and makes a fast run (SDK-5).
- `mmsim-gui`'s maze view draws from the tape: the cursor shows any tick and stays where put (GUI-3).
- The tape holds the CAD model and slipping and wall-contact flags at every physics step (SIM-5).
- `mmsim run --algo reference_rust` runs the reference solver built in, in process, with no build step (SDK-6).
- `mmsim-gui` lists the reference solver and the demo as built-in solvers that start at once (SDK-6).
- `mmsim-gui` keys: L and J step a sensor tick forward and back, Shift one physics step; K plays (GUI-3).
- Each recorded run names its types' wire versions; a reader refuses another line or a newer revision (SIM-5).
- An evolution test checks the stored types against their `api_snapshots/`; a change needs its wire bump (SIM-5).
- `mmsim run --csv-hz N` thins the CSV export to N rows a second, at the nearest physics steps (CLI-2).
- The reference solver's fast run takes diagonals and wide turns, chosen by time over the known maze (SDK-5).
- A maze leaves out posts with a space in `.maze` files or `absent_posts`; the solver's `Config` flags them (SIM-11).
- The reference solver's kansei option drifts the fast run's corners: the tyres slide, then grip again (SDK-7).
- `mmsim run --algo reference_rust_kansei` and `mmsim-gui` run the reference solver with kansei drift built in (SDK-6).
- A generated maze has an id like `g1-16x16-2026` that gives it again; the tape records it (SIM-12).
- `mmsim-gui` makes mazes with Random and Next, in seed order, and shows, copies and opens maze ids (GUI-10).
- `mmsim run --maze g1-16x16-2026` runs the generated maze of that id (CLI-3).
- Every typed tape track states its crate's wire version, read from the crate's manifest (SIM-5).
- Timeline lanes take colour families: motion, sensors, commands, states and faults, each lane its own shade (SIM-5).
- Lateral g on tapes is in standard gravities and shows as "0.16 g_n", not a bare ratio (SIM-7).

### Changed

- Every maze post stands unless the maze leaves it out; before, posts no wall met were missing (SIM-11).
- Breaking: C ABI version 3 and contract w1.1: the robot carries its motor force and yaw inertia (SIM-8).
- The reference solver plans corners and acceleration from the robot's track and grip, not fixed numbers (SDK-5).
- The reference solver plans corners within the motors' yaw bound too, from the contract's motor force and inertia (SDK-5).
- The reference solver's fast run passes where the maze lacks a post, such as an open goal centre (SDK-5).
- Speeding up and turning share each wheel's motor and rim acceleration; a saturated wheel turns first (SIM-9).
- Stepping keeps the timeline's cursor in view where live play holds it; a view panned away stays (GUI-3).
- Breaking: run records move to wire w2.0 and crates to 0.2.0; earlier tapes no longer read (SIM-5).
- A tape of a newer revision of this build's wire line reads; only another line is refused (SIM-5).
- The timeline shows the maze, robot and summary by the tape's own field definitions, each quantity with its unit (GUI-3).
- Breaking: yaw acceleration is bounded by motor force, track, inertia and the command's `accel`, not 18-58 rad/s² (SIM-8).
- Breaking: tape series carry SI base units and per-count scales: viewers show "650 mm/s", not "650000 µm/s" (SIM-5).
- `mmsim-gui` runs on eframe and egui 0.36 with the wgpu renderer instead of glow (GUI-2).
- Breaking: C ABI version 2 carries fixed-point integers (`front_um`, `speed_um_per_s`); version 1 solvers no longer load.
- Breaking: a Rust solver is a binary calling `micromouse_sdk::run`; `export_solver!` and `cdylib` solvers are gone.
- Breaking: the contract's lengths name their quantity (`Length<Width>`) and odometry `x`, `y` are maze-corner points; same wire bytes.
- The physics and sensor model carry exact_units quantities; results are unchanged (SIM-7).
- Mazes with more than 4 goals or a side over 255 cells are rejected on load.
- Breaking: `mmsim replay` reads a recorded `.wwt` project, its newest run or `--run N`; JSON replays are gone (SIM-5).
- Breaking: `mmsim run --export-replay` is removed; `--record PATH` keeps the run instead (SIM-5).
- `mmsim run --export-csv` writes a row for every physics step, read from the run's tape (SIM-5).
- `mmsim-gui`'s scrubber and Shift+Step move one physics step; Step moves to the next sensor tick (GUI-3).
- Breaking: the demo solver's `--algo` id is `demo`; `builtin` no longer names it (SDK-6).
- Breaking: tape setup, summary, drive mode and run end are typed wire_weaver values; JSON-track tapes no longer read (SIM-5).
- `mmsim-gui` takes eventfull's dark theme, colours and fonts throughout, so the app and its timeline look alike (GUI-7).
- The timeline takes eventfull 0.58.2: a settings gear with cursor snapping, fixed-width numbers, values on one side (GUI-3).

### Fixed

- An in-process solver, the built-in demo among them, no longer fails now and then to connect when a run starts.
- A physics rate that is no number is refused when the run starts instead of hanging it.
- Solver ticks fall exactly on every 20th physics step; late in a run one could come a step late.
- A robot profile with a NaN value is refused on load.
- Maze files and replays with an inconsistent grid are rejected on load instead of crashing.
- The C++ solver's name stays valid across `mm_init` (SDK-2).
- A C status line cut at 63 bytes keeps whole UTF-8 characters (SDK-3).
- Loading a solver no longer leaves library copies in the temp directory (SDK-4).
- `mmsim-gui --algo PATH` starts with that solver instead of the built-in demo (GUI-4).
- A new sensor rate in `mmsim-gui` restarts the run at that rate instead of stopping the recording (GUI-6).
- A fresh build no longer fails in eventfull_view's build script with "no checkout of exact_units".
- Resizing a timeline lane at the end of its group no longer moves the group to the top (GUI-3).
- `mmsim-gui` builds and starts a solver in the background; the window no longer freezes meanwhile (GUI-5).
- `mmsim-gui --algo PATH` shows a listed solver's name, or a crate's name instead of "Cargo.toml" (GUI-4).
- The telemetry panel shows "slip 0°" instead of "slip -0°" for a reading that rounds to zero (GUI-8).
- `mmsim-gui --screenshot-after-sec` captures a run that ends sooner at its end instead of hanging (GUI-9).
- Playing live, every timeline lane holds a value at the cursor, which stays at the tape's written edge (GUI-3).
- Stepping to a sensor tick shows that tick's sensor sample, not the one before (GUI-3).
- Playing live, no timeline lane draws a sample or state past the cursor, and readouts stop flickering (GUI-3).

## [0.1.0] - 2026-12-03

### Added

- First public release: cornering physics, CAD chassis import, C, C++ and Rust solver plugins, `mmsim` and `mmsim-gui`.
