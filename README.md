# Micromouse Physics & Maze-Solving Simulator

[![spirit level](.github/spl-badge.svg)](https://spl.vhrd.tech/tiers/small-workspace/)

A Linux-native desktop application (`mmsim-gui`) and full-featured companion CLI (`mmsim`) written in Rust for simulating Micromouse maze-solving algorithms in **C**, **C++**, and **Rust** with realistic **cornering traction physics** and **3D CAD chassis models**.

![Micromouse simulator demo](docs/images/demo.gif)

---

## Key Features

- **Cornering & Tire Traction Physics (`1000 Hz`)**:
  - Models rigid-body chassis dynamics $(x, y, \theta, v_x, v_y, \omega)$ with tire normal load, static peak friction ($\mu_s$), kinetic sliding friction ($\mu_k$), miniature-tire vertical load sensitivity, and yaw rotational inertia ($I_{zz}$) computed directly from the 3D CAD mesh and robot weight.
  - Exceeding the friction circle during high-speed cornering ($m v_x \omega + F_{\text{long}} > \mu_s F_N$) triggers realistic tire breakaway, sideslip drift ($\beta$), and potential wall/post collisions.
- **3D CAD Robot Chassis Support (`.stl` & `.obj`)**:
  - Import ASCII/Binary **STL** or Wavefront **OBJ** exports directly from SolidWorks, Fusion 360, Onshape, FreeCAD, or KiCad.
  - Automatically extracts bounding dimensions, volume, Center of Mass (CoM), yaw inertia $I_{zz}$, 2D convex collision hull, and shaded top-down 3D facets for live rendering.
- **Multi-Language Solver SDK (`C`, `C++`, `Rust`)**:
  - One wire_weaver solver contract with fixed-point units ([docs/contract.md](docs/contract.md)): a C header (`sdk/c/micromouse_api.h`), a C++20 wrapper (`sdk/c/micromouse_cpp.hpp`), and a Rust SDK crate (`sdk/rust`).
  - Pass source files (`.c`, `.cpp`, `Cargo.toml`) or compiled `.so` libraries directly to the GUI or CLI — `mmsim` compiles them on the fly. Each solver runs in a process of its own.
  - Three actuation modes:
    1. **Steering Vector (`MM_DRIVE_VECTOR`)**: steer toward a relative angle at a speed and an acceleration limit
    2. **Chassis Twist (`MM_DRIVE_TWIST`)**: linear speed + yaw rate
    3. **Differential Wheels (`MM_DRIVE_WHEELS`)**: independent left & right wheel speeds
- **2D Rendered View, Gradient Trail & Playback Controls**:
  - Vivid gradient trail (`Run Progress` spectrum or `Speed & Grip` mode highlighting tire slip in red-orange).
  - Play, Pause (`Space`), Reset (`R`), single-tick `Step` (Shift+click: one physics step; keys L and J forward and back, K play), speed presets (`0.25x` – `10x`), and timeline scrubbing.
  - Built-in interactive **Wall Editor** in the GUI + ASCII `.maze` / `.toml` / `.json` support.
  - A post stands at every corner unless the maze leaves it out: a space for its `+` in a `.maze` file, `absent_posts` in `.toml` / `.json`.
- **Powerhouse Companion CLI (`mmsim`)**:
  - Headless runs, high-DPI **PNG** & **SVG** trail rendering, **CSV** exports, replays of recorded runs, multi-parameter **weight $\times$ traction sweeps**, maze generation/editing, CAD analysis, and one-command project scaffolding.

---

## Repository Layout

```text
simulation/
├── Cargo.toml                  # Rust workspace manifest
├── sdk/
│   ├── c/
│   │   ├── micromouse_api.h    # C11/C++ solver contract, ABI version 4
│   │   ├── micromouse_units.h  # float <-> fixed-point conversions (generated)
│   │   └── micromouse_cpp.hpp  # C++20 object-oriented wrapper
│   └── rust/                   # `micromouse-sdk` crate for Rust solvers
├── crates/
│   ├── mm_api/                 # The solver contract as a wire_weaver API
│   ├── mm-core/                # CAD, maze, raycast sensors, cornering physics, solver client & 2D renderer
│   ├── mm-launch/              # Builds a solver and starts its process
│   ├── mm-builtin/             # The solvers built into mmsim and mmsim-gui, served in process
│   ├── mm-solver-host/         # Runs a C or C++ solver library in its own process
│   ├── mm-tape/                # Records runs at full rate as eventfull projects (`--record`)
│   ├── mm-cli/                 # `mmsim` command-line tool
│   └── mm-gui/                 # `mmsim-gui` Linux desktop application (eframe/egui)
├── examples/                   # Starter templates (they do not solve the maze) and a reference solver
│   ├── c_template/             # C11 starter (`template.c`)
│   ├── cpp_template/           # C++20 starter (`template.cpp`)
│   ├── rust_template/          # Rust starter crate
│   └── reference_rust/         # Rust reference solver: flood-fill search, return, fast run
├── assets/
│   ├── models/                 # 3D CAD meshes (.stl, .obj) + robot profiles (.toml)
│   └── mazes/                  # Classic 16x16, 12x12, and 8x8 mazes (.maze)
└── docs/
    ├── contract.md             # The solver contract and how to write a solver
    ├── slide_deck.html         # Self-contained interactive HTML slide deck
    ├── Micromouse_Simulator_Guide.pptx # PowerPoint / LibreOffice / Google Slides deck
    └── slide_deck.md           # Markdown slide source
```

---

## Quick Start

### 1. Build Both Desktop GUI and CLI

```bash
cd simulation
cargo build --release
```

Binaries are placed in `target/release/mmsim-gui` and `target/release/mmsim`.

### 2. Launch the Desktop GUI

```bash
./target/release/mmsim-gui
```

- **Space**: Play / Pause
- **R**: Reset run
- **`-` / `+`**: Slow down / Speed up playback
- **Mouse Wheel / Right-Drag / Double-Click**: Zoom, pan, and re-center the 2D maze view

The GUI records every run it plays, restarts included, as a run of an eventfull project. The project is temporary and removed when the GUI closes; `mmsim-gui --record runs.wwt` keeps it at that path instead. The timeline panel under the maze view shows the run: put its cursor on a time to scrub the maze view there, point at a time to mark it on the trail, and select a span to highlight that stretch of trail.

### 3. Run Simulations & Sweeps from the CLI

```bash
# Scaffold a new solver from the examples/ templates (c, cpp, or rust)
./target/release/mmsim algo init --lang <c|cpp|rust> ./my_solver

# Watch the reference solver search the APEC maze, return and make its fast run
./target/release/mmsim run --algo reference_rust --maze apec_classic_16x16 --render-png reference.png

# Run your solver on the 16x16 APEC maze and render a 2D gradient trail PNG
./target/release/mmsim run \
  --maze apec_classic_16x16 \
  --algo /path/to/your_solver.c \
  --robot classic_mouse \
  --render-png run.png

# Same, with Speed & Grip trail coloring and CSV telemetry
./target/release/mmsim run \
  --maze japan_slalom_16x16 \
  --algo /path/to/your_solver.c \
  --robot featherweight_racer \
  --trail-mode speed \
  --render-png run_speed.png \
  --export-csv telemetry.csv

# The CSV has a row every physics step (1 kHz); --csv-hz thins it, here to 100 rows a second
./target/release/mmsim run --algo /path/to/your_solver.c --export-csv telemetry.csv --csv-hz 100

# Sweep robot masses (58g, 95g, 168g) vs. tire grip (0.45, 0.85, 1.20)
./target/release/mmsim sweep \
  --maze cornering_benchmark_12x12 \
  --algo /path/to/your_solver.c \
  --masses-g "58,95,168" \
  --mu-statics "0.45,0.85,1.20"

# Record a run at full rate as an eventfull project: physics at 1 kHz, sensors and commands at 50 Hz, events
./target/release/mmsim run --algo /path/to/your_solver.c --record run.wwt

# Inspect a 3D CAD file's dimensions, Center of Mass, and rotational inertia I_zz
./target/release/mmsim cad info assets/models/classic_mouse.stl --mass-g 95

# Generate a new solvable 16x16 maze
./target/release/mmsim maze generate --width 16 --height 16 --seed 99 -o assets/mazes/my_16x16.maze
```

---

## Writing Your Own Solver (C, C++, or Rust)

`examples/` holds two kinds of solver:

- **The templates** (`c_template`, `cpp_template`, `rust_template`) are starting points, not solvers. They show the contract in each language and drive the robot down corridors, but they keep no map and do not find the goal. Scaffold a copy with `mmsim algo init --lang <c|cpp|rust> ./my_solver` and write your own maze solving in it.
- **The reference solver** (`reference_rust`) solves the maze. It maps the walls its rangefinders see and flood-fills each cell's distance to the goal. It searches its way to the centre, drives back to the start, exploring cells on the way that may lie on a shorter path, and then makes a fast run on the quickest line it knows, with diagonals through zig-zags and wide turns. It is built into `mmsim` and `mmsim-gui`, so it runs at once with nothing to build: `mmsim run --algo reference_rust`, or "Rust Reference Solver (flood fill)" in `mmsim-gui`'s solver list. [examples/reference_rust/README.md](examples/reference_rust/README.md) explains how it works.
- **The kansei solver** (`kansei_rust`) is the reference solver with a fast run of its own, for the show: it drifts through the corners, the tyres sliding and the body turned into the turn. It is built in too: `mmsim run --algo kansei_rust`, or "Rust Kansei Solver (drift)" in `mmsim-gui`. [examples/kansei_rust/README.md](examples/kansei_rust/README.md) explains how it drifts.

Micromouse contestants are expected to write their own solvers. If you keep private solvers in a sibling `../algorithms/` folder next to this repo, `mmsim-gui` discovers them automatically.

Every sensor tick (default `50 Hz`, configurable `20–200 Hz`), the simulator raycasts 5 ToF/IR rangefinders (`front_um`, `front_left_um`, `front_right_um`, `left_um`, `right_um`), updates IMU + wheel encoder odometry, and calls `mm_step`. Every number is a fixed-point integer with its unit last in its name; [docs/contract.md](docs/contract.md) explains the contract and shows a solver in each language.

### Example in C (`my_solver.c`)

```c
#include "micromouse_api.h"

uint32_t mm_abi_version(void) { return MM_ABI_VERSION; }
const char* mm_algorithm_name(void) { return "My C Solver"; }

int32_t mm_init(const MmConfig* cfg) {
    // Set up your solver state for cfg->maze_width x cfg->maze_height
    return MM_OK;
}

MmCommand mm_step(const MmSensorFrame* f) {
    if (f->in_goal) {
        return mm_cmd_stop("Goal Reached!");
    }
    if (!f->walls.left) {
        // Steer 20 deg (349 066 urad) left at 0.85 m/s, accelerating at most 5 m/s^2
        return mm_cmd_vector(349066, 850000, 5000, "Cornering Left");
    }
    if (!f->walls.front) {
        return mm_cmd_vector(0, 1100000, 6000, "Straight");
    }
    // Pivot right at 240 deg/s (4 188 790 urad/s)
    return mm_cmd_twist(0, -4188790, 6000, "Pivot Right");
}
```

Pass it directly with `mmsim run --algo /path/to/your_solver.c` or select it in `mmsim-gui` — no manual `Makefile` required!

## License

MIT, see [LICENSE](LICENSE).
