# micromouse-sdk

Write a micromouse solver in Rust. Implement the `MicromouseSolver` trait and pass an instance to `micromouse_sdk::run` in the binary's `main`. The simulator builds the crate, starts the binary with `--socket PATH`, and calls the solver over the wire_weaver solver contract (`mm_api`, re-exported here) on that local socket.

`serve_in_process` serves a solver inside the calling process, for tests. `examples/rust_template` is the starting point, and `docs/contract.md` describes the contract.
