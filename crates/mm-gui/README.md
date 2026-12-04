# mm-gui

`mmsim-gui`, the eframe desktop app: the maze view with the live chassis, gradient trail and sensor rays, playback controls, timeline scrubbing and the wall editor. Every run it plays is recorded through `mm-tape` into one eventfull project: a temporary one, or the one `--record PATH` names, kept.

Builds on `mm-core`; run it with `cargo run --release -p mm-gui`.
