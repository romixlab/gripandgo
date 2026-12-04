# mm-launch

Builds a micromouse solver from source, starts it in a process of its own and connects the simulator to it over a local socket.

| Solver | Built with | Runs as |
|---|---|---|
| `.c` | `gcc -std=c11`, with `sdk/c/sw_requantize.c` | a shared library in the solver host (`PROGRAM solver-host`) |
| `.cpp`, `.cc`, `.cxx` | `g++ -std=c++20`, with `sdk/c/sw_requantize.c` | the same |
| `.so` | | the same |
| Rust crate (`Cargo.toml`, a directory or a `.rs` in it) | `cargo build --release` | its own binary, `micromouse_sdk::run` |

The process gets a pipe on stdin and ends when the pipe closes. Dropping the connection kills the process and removes the socket.
