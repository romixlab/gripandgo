# Working on gripandgo

Guidance for AI agents and contributors. Read this before changing code.

gripandgo is a micromouse simulator: rigid-body cornering physics at 1 kHz, a 3D CAD chassis, five rangefinders, and maze solvers in C, C++ or Rust. Each solver runs in a process of its own over the wire_weaver solver contract ([docs/contract.md](docs/contract.md)). `mmsim` is the CLI and `mmsim-gui` the egui desktop app.

## FEATURES.md and CHANGELOG.md

- [FEATURES.md](FEATURES.md) is the single source of truth for what is done, broken and planned, with stable IDs per area (`SIM-1`, `GUI-1`). Read the area before starting; update the entry in the same commit as the code. Never renumber or reuse an ID.
- [CHANGELOG.md](CHANGELOG.md) gets an entry under `## [Unreleased]` for every change a user would notice, in the same commit.
- Planned work in code is `TODO(ID)` with a FEATURES.md ID; no bare `TODO`.

## Layout

| Path | Crate | What |
|---|---|---|
| `build-info/` | | The build script of both binaries, setting what `--version` prints, and the tests' check of it |
| `crates/mm_api/` | `mm_api` | The solver contract: the wire_weaver API with `ww_si` fixed-point quantities |
| `sdk/rust/` | `micromouse-sdk` | The `MicromouseSolver` trait and the server: `run` in a solver binary, in process for tests |
| `sdk/c/` | | The C11 header, the C++20 wrapper, the generated `micromouse_units.h` and the vendored `sw_requantize` |
| `crates/mm-core/` | `mm-core` | CAD import, maze, sensors, physics, the simulation session, the solver client (`SolverLink`), the 2D renderer |
| `crates/mm-solver-host/` | `mm-solver-host` | Loads a C or C++ solver library and serves it; the `solver-host` subcommand of both binaries |
| `crates/mm-launch/` | `mm-launch` | Builds a solver from source, starts its process, connects over a local socket |
| `crates/mm-builtin/` | `mm-builtin` | The solvers built into both binaries, served in process: the reference solver and the demo |
| `crates/mm-cli/` | `mm-cli` | `mmsim`: headless runs, renders, sweeps, maze and project tools |
| `crates/mm-tape/` | `mm-tape` | Records a session at full rate as an eventfull run on ww_tape: `TapeProject`, `RunRecorder` |
| `crates/mm-sound/` | `mm-sound` | The robot's sound synthesized from a recorded run: `RunSound`, `write_wav` |
| `crates/mm-gui/` | `mm-gui` | `mmsim-gui`: the eframe app |
| `examples/rust_template/` | `rust-sdk-template` | Starter for a Rust solver binary; `examples/c_template`, `cpp_template` for C and C++ |
| `examples/reference_rust/` | `rust-reference-solver` | A Rust solver that solves the maze: flood-fill search, return, fast run; a library both binaries link, and its program |
| `examples/kansei_rust/` | `rust-kansei-solver` | The kansei solver: the reference solver's library with a fast run that drifts through the corners; built in, and its program |

## Commands

```sh
just test       # cargo nextest + doctests; `just test --changed` for the crates changed against main
just lint       # spl check: rustfmt, Clippy (-D warnings), deny, machete, typos, taplo and the rest
just install    # deploy-profile build of mmsim and mmsim-gui, put on PATH
```

`just jobs=N RECIPE` caps build and test parallelism for one run.

## Rules

- `spirit_level.toml` sets the lints (`spl check`, run by `just lint`); it runs rustfmt and Clippy too, with the workspace lint table. `spl explain LINT` says why and how to fix a finding. Fix the cause; waive only where the code is right, with a reason.
- Edition 2024, toolchain pinned in `rust-toolchain.toml`. Dependencies come from `[workspace.dependencies]`; every crate has `[lints] workspace = true`.
- Unsafe code only in `mm-solver-host`'s `library` module: loading and calling a C solver. Every unsafe block has a `// SAFETY:` comment.
- `mm_api`, the C header, the C++ wrapper and `mm-solver-host`'s `abi` module are one contract: change them together and bump `MM_ABI_VERSION` when the C layout changes. `MM_BLESS=1 cargo test -p mm-solver-host --test units_header` regenerates `sdk/c/micromouse_units.h`.
- Units last in names of plain numbers (C fields, Rust `f32` without a unit type): `front_um`, `speed_mps`. Values with an exact_units or ww_si type carry no suffix: the type names the unit.
- Stored wire_weaver types (tapes, files, settings, log rings) follow wire_weaver's AGENTS.md, section "Calls and files differ": they come from a crate on `w1` or later, and the writer states their wire version with wire_weaver's own mechanism.
- The kansei drift solver (`examples/kansei_rust`) is a demo, not a production solver. Its tests check drift angles, not zero wall hits: hit counts per run are chaotic (a 0.03% gain change turns 3 hit steps into 290). Tuning it never blocks contract or physics work.
- Commits: `type(scope): change`, imperative, 60 characters at most, a `Tested:` line in the body.

## Native dependencies

`spl`'s `no-sys-crates` allow list names the C build steps that stay, each with its reason:

- `cc`, `pkg-config`: eframe's windowing and wgpu stack (winit, x11 and wayland bindings) on Linux. `cc` is also a build dependency of `blake3` in `mm-tape`, which takes it with the `pure` feature and compiles no C.
- `objc-sys`: eframe on macOS, never built on Linux.
- `alsa-sys`: links the system ALSA library through cpal in `eventfull_audio_out`: the sound devices on Linux. Building `mm-gui` needs the ALSA development files (`libasound2-dev`, `alsa-lib`).
- `rayon-core`: eventfull_timeline's thread pool; a `links` key only, pure Rust.
- `wasm-bindgen-shared`: eframe's web target, never built natively.
