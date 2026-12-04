# gripandgo features and roadmap

The single source of truth for what gripandgo does, what is broken and what is planned. [CHANGELOG.md](CHANGELOG.md) records what changed and when.

Status: ✅ done, 🚧 partial, 🐛 known bugs, 📋 planned, 💡 idea. IDs are stable: never renumbered or reused.

## Simulation (`SIM`)

- ✅ **SIM-1 cornering-physics**
  - Rigid-body chassis at 1 kHz: tyre load, static and kinetic friction, friction circle, sideslip, wall and post collisions.
  - Where: `crates/mm-core/src/physics.rs`, `sim.rs`.
- ✅ **SIM-2 cad-chassis**
  - STL and OBJ import: bounds, volume, centre of mass, yaw inertia, collision hull.
  - Where: `crates/mm-core/src/cad.rs`.
- ✅ **SIM-3 rangefinders**
  - Five raycast rangefinders at the sensor rate, with wall flags, IMU, encoders and odometry in the sensor packet.
  - Where: `crates/mm-core/src/sensor.rs`.
- 🚧 **SIM-4 wire-weaver-contract**
  - The solver contract as a wire_weaver API with `ww_si` fixed-point quantities: the solver serves `init`, `step` and its
    state, the simulator calls them each sensor tick.
  - Where: `crates/mm_api/src/lib.rs`.
  - Open: the solver server in the SDK, the simulator's client, in-process and local socket transports, C and C++
    solvers through a solver host.
- 📋 **SIM-5 tape-recording**
  - Runs recorded at full rate as eventfull runs on ww_tape: series, state, span and instant tracks, one project per sweep.
  - Open: everything; replaces the 60 Hz `FrameSnapshot` list and the JSON replay.

## Solvers (`SDK`)

- ✅ **SDK-1 c-abi-plugins**
  - C, C++ and Rust solvers as shared objects behind `micromouse_api.h`, compiled on the fly from source.
  - Where: `sdk/`, `crates/mm-core/src/plugin.rs`.
- 🐛 **SDK-2 algorithm-name-lifetime**
  - `mm_algorithm_name` returns a pointer into the solver instance, which `mm_init` replaces.
  - Bug: a name read before `mm_init` points into a dropped solver.
- 🐛 **SDK-3 status-text-utf8-cut**
  - `MmCommand::with_status` keeps the first 63 bytes of the status text.
  - Bug: a cut inside a multi-byte character makes `status_str` return an empty string (`sdk/rust/src/lib.rs` `with_status`).
- 🐛 **SDK-4 staged-plugin-copies**
  - Each plugin load copies the `.so` into `mmsim_plugin_instances` in the temp directory, so a rebuilt library reloads.
  - Bug: the copies are never deleted (`crates/mm-core/src/plugin.rs` `open_shared_lib`).

## Desktop app (`GUI`)

- ✅ **GUI-1 playback**
  - Play, pause, step, speed presets, timeline scrubbing, gradient trail, wall editor.
  - Where: `crates/mm-gui/src/main.rs`.
- ✅ **GUI-2 egui-036**
  - eframe and egui 0.36 on wgpu, the version eventfull's timeline needs.
  - Where: `crates/mm-gui/src/main.rs` (`App::ui`, `Panel`).
  - Tested: `verify_egui_tessellation_has_zero_artifact_spikes_and_renders_walls`; a `--screenshot-after-sec` run.
- 🐛 **GUI-4 algo-argument-ignored**
  - `mmsim-gui --algo PATH` starts with that solver selected.
  - Bug: the solver list with the new entry is built and dropped, so the last preset runs (`crates/mm-gui/src/main.rs` `new_with_args`).
- 📋 **GUI-3 eventfull-timeline**
  - eventfull's timeline beside the maze view, its cursor and selection linked to the trail.
  - Open: needs GUI-2 and SIM-5; the spatial view itself is planned in eventfull.

## CLI (`CLI`)

- ✅ **CLI-1 mmsim**
  - Headless runs, PNG and SVG renders, CSV and JSON exports, weight and traction sweeps, maze and project tools.
  - Where: `crates/mm-cli/src/main.rs`.
