# mm-solver-host

Runs a C or C++ micromouse solver and serves it to the simulator over wire_weaver on a local socket. The solver is a shared library on the C contract of `sdk/c/micromouse_api.h`, version 2.

`mmsim` and `mmsim-gui` start it as a process of their own, `PROGRAM solver-host LIBRARY --socket PATH`, so a crash in the solver ends that process and not the simulator. The process ends when the simulator closes its stdin.

This is the only crate with unsafe code: loading the library and calling its C functions.
