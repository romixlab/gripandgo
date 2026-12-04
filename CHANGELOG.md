# Changelog

All notable changes to this project are recorded here. The format follows [Keep a Changelog](https://keepachangelog.com/en/1.1.0/).

## [Unreleased]

### Added

- GitHub Actions CI: `just lint` and `just test` on pushes to main and on pull requests.
- spirit_level checks, rustfmt and Clippy included (`just lint` is `spl check`), the standard `just` recipes and the repo's rule files.

### Changed

- `mmsim-gui` runs on eframe and egui 0.36 with the wgpu renderer instead of glow (GUI-2).
- `export_solver!` exports `mm_init` and `mm_step` as `unsafe extern "C"` functions, with their pointer contracts documented.

### Fixed

- Maze files and replays with an inconsistent grid are rejected on load instead of crashing.

## [0.1.0] - 2026-12-03

### Added

- First public release: cornering physics, CAD chassis import, C, C++ and Rust solver plugins, `mmsim` and `mmsim-gui`.
