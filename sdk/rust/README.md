# micromouse-sdk

The Rust side of the solver contract: `#[repr(C)]` types that match `sdk/c/micromouse_api.h` byte for byte, the `MicromouseSolver` trait, and `export_solver!`, which exports a solver as a plugin with the C ABI.

No dependencies. A solver crate depends on it and builds as a `cdylib`; `examples/rust_template` is the starting point.
