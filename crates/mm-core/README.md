# mm-core

The simulator's engine: CAD import (STL, OBJ), the maze and its file formats, raycast rangefinders, cornering physics, the simulation session, the solver client (`SolverLink`) and the 2D renderer.

Depends on `micromouse-sdk` for the contract types. `mmsim` and `mmsim-gui` both build on it; it has no UI dependency.
