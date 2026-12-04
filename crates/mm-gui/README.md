# mm-gui

`mmsim-gui`, the eframe desktop app: the maze view with the live chassis, gradient trail and sensor rays, playback controls, timeline scrubbing and the wall editor. Every run it plays is recorded through `mm-tape` into one eventfull project: a temporary one, or the one `--record PATH` names, kept. A timeline panel under the maze view shows that project; its cursor, pointer and selection are linked to the trail.

Builds on `mm-core`; run it with `cargo run --release -p mm-gui`.
