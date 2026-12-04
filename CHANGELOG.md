# Changelog

All notable changes to this project are recorded here. The format follows [Keep a Changelog](https://keepachangelog.com/en/1.1.0/).

## [Unreleased]

### Added

- spirit_level checks (`spl check` in `just lint`), the standard `just` recipes and the repo's rule files.

### Changed

- `mmsim-gui` runs on eframe and egui 0.36 with the wgpu renderer instead of glow (GUI-2).
- `export_solver!` exports `mm_init` and `mm_step` as `unsafe extern "C"` functions, with their pointer contracts documented.

### Fixed

- Maze files and replays whose grid does not add up (size, cell count, start or goals outside the maze) are rejected on load instead of crashing later; a side may be at most 256 cells.

## [0.1.0] - 2026-12-03

### Added

- First public release: cornering physics, CAD chassis import, C, C++ and Rust solver plugins, `mmsim` and `mmsim-gui`.
