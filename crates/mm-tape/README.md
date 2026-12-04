# mm-tape

Records simulation runs at full rate as eventfull runs on ww_tape. A recording is one eventfull project file (`.wwt`) that holds one run, or every run of a sweep.

The recorder observes a `SimulationSession` and writes each physics step and each solver tick as it comes. Every track runs on the `sim` clock, which counts nanoseconds from the run's start, so a series has an exact period: 1 ms at the 1 kHz physics rate, 20 ms for the solver's 50 Hz ticks.

| Tracks | Kind | What |
|---|---|---|
| `physics.*` | series at the physics rate | Position, heading, velocity, yaw rate, acceleration, wheel travel, traction use, lateral g and slip angle, as f32 in SI units |
| `sensors.*` | series at the step period | The sensor frame as the solver got it: ranges, walls, IMU, odometry, cell and state flags, as the contract's integers |
| `command.*` | series at the step period | The solver's command: steer, speed, yaw rate, wheel speeds and acceleration; 0 where the drive mode has none |
| `solver.phase`, `solver.status`, `drive.mode` | state | The solver's phase, its status line and the command's drive mode |
| `events.slipping`, `events.wall_contact` | spans | Tyres sliding (flag bit 1, a warning) and the chassis touching a wall (flag bit 0, an error) |
| `maze.cell`, `maze.goal`, `run.done` | instants | A cell entered, the first goal arrival and the end of the run |
| `run.maze`, `run.robot`, `run.summary` | state, instant | The maze, the robot profile and the run summary as JSON |

Each run shows on the project's timeline from its start on, over every run before it, so a viewer shows the newest run whole. A reader in the recording process, such as an eventfull timeline over `TapeProject::store`, sees the run as it is written, up to the recorder's last `flush`.

A track's identity depends on its name alone, so the runs of a sweep line up track by track. Each value series names its unit as its `exact_units` type. The run's record holds the solver contract's `Config`, which gives each sweep point a run id of its own. The same run writes the same bytes.

```rust,ignore
let project = mm_tape::TapeProject::create(Path::new("run.wwt"))?;
let mut recorder = project.begin(&session)?;
let summary = session.run_observed(false, &mut recorder)?;
recorder.finish(&session)?;
project.close()?;
```
