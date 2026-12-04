# mm-builtin

The solvers built into `mmsim` and `mmsim-gui`. They are linked into the simulator, so they are ready at once, with no compiler and no build step.

| `--algo` | Solver | What it does |
|---|---|---|
| `reference_rust` | Rust Reference Solver (flood fill) | Flood-fill search, the way back to the start and a fast run: it solves the maze |
| `builtin` | Built-in Demo (Corridor Cruiser) | Cruises down corridors and turns where blocked, without a map |

A built-in solver runs through the same contract as a solver in a process of its own. `Builtin::link` serves a fresh instance with `micromouse_sdk`'s in-process server and connects the simulator's client to it. Every call crosses the wire_weaver API as it would on a local socket.

The reference solver's code lives in `examples/reference_rust`, a library and the program that serves it. The demo lives in `mm-core`, whose tests run it. This crate is the registry of both; `mm-core` cannot hold it, because the reference solver's tests depend on `mm-core`.
