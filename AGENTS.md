# Working on gripandgo

Guidance for AI agents and contributors. Read this before changing code.

gripandgo is a micromouse simulator: rigid-body cornering physics at 1 kHz, a 3D CAD chassis, five rangefinders, and maze solvers in C, C++ or Rust loaded as plugins. `mmsim` is the CLI and `mmsim-gui` the egui desktop app.

## FEATURES.md and CHANGELOG.md

- [FEATURES.md](FEATURES.md) is the single source of truth for what is done, broken and planned, with stable IDs per area (`SIM-1`, `GUI-1`). Read the area before starting; update the entry in the same commit as the code. Never renumber or reuse an ID.
- [CHANGELOG.md](CHANGELOG.md) gets an entry under `## [Unreleased]` for every change a user would notice, in the same commit.
- Planned work in code is `TODO(ID)` with a FEATURES.md ID; no bare `TODO`.

## Layout

| Path | Crate | What |
|---|---|---|
| `sdk/rust/` | `micromouse-sdk` | The solver contract: `#[repr(C)]` types matching `sdk/c/micromouse_api.h`, the `MicromouseSolver` trait, `export_solver!` |
| `sdk/c/` | | The C11 header and the C++20 wrapper of the same contract |
| `crates/mm-core/` | `mm-core` | CAD import, maze, sensors, physics, the simulation session, plugin loading, the 2D renderer |
| `crates/mm-cli/` | `mm-cli` | `mmsim`: headless runs, renders, sweeps, maze and project tools |
| `crates/mm-gui/` | `mm-gui` | `mmsim-gui`: the eframe app |
| `examples/rust_template/` | `rust-sdk-template` | Starter for a Rust solver plugin |

## Commands

```sh
just test       # cargo nextest + doctests; `just test --changed` for the crates changed against main
just lint       # spl check: rustfmt, Clippy (-D warnings), deny, machete, typos, taplo and the rest
just install    # deploy-profile build of mmsim and mmsim-gui, put on PATH
```

`just jobs=N RECIPE` caps build and test parallelism for one run.

## Rules

- `spirit_level.toml` sets the lints (`spl check`, run by `just lint`); it runs rustfmt and Clippy too, with the workspace lint table. `spl explain LINT` says why and how to fix a finding. Fix the cause; waive only where the code is right, with a reason.
- Edition 2021 for now, toolchain pinned in `rust-toolchain.toml`. Dependencies come from `[workspace.dependencies]`; every crate has `[lints] workspace = true`.
- Unsafe code only in `mm-core`'s `plugin` module and the SDK's `export_solver!`: the C ABI of solver plugins. Every unsafe block has a `// SAFETY:` comment.
- The C header, the C++ wrapper and the Rust SDK are one contract: change them together and bump `MM_ABI_VERSION` when the layout changes.
- Units last in names: `speed_mps`, `yaw_rad`, `cell_size_m`.
- Commits: `type(scope): change`, imperative, 60 characters at most, a `Tested:` line in the body.

## Native dependencies

`spl`'s `no-sys-crates` allow list names the C build steps that stay, each with its reason:

- `cc`, `pkg-config`: eframe's windowing and wgpu stack (winit, x11 and wayland bindings) on Linux.
- `objc-sys`: eframe on macOS, never built on Linux.
- `wasm-bindgen-shared`: eframe's web target, never built natively.
