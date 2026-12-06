# The solver contract

A solver is the program that decides how the micromouse drives: it reads the sensors and answers with a drive command. The solver contract is the interface between a solver and the simulator. It fixes what the simulator sends, what the solver answers, the units of every number, and how the two talk.

This page explains how the contract works, how to write a solver in C, C++ or Rust, and why the contract has this shape.

## How a run talks to its solver

The contract is a wire_weaver API, defined once in the `mm_api` crate (`crates/mm_api/src/lib.rs`). wire_weaver is a library that turns a Rust trait into a protocol: one side serves the trait, the other side calls it. In wire_weaver's terms the solver is the *device*, the side that serves the API, and the simulator is the *host*, the side that calls it.

A run makes two kinds of calls:

1. `init(config)`, once before the first tick. The `Config` holds the maze's size, start and goal cells, the cell size, the tick period, the robot's build and the posts the maze lacks. It holds no walls: the solver finds them with its sensors.
2. `step(frame)`, once per sensor tick, 50 times a second by default. The `SensorFrame` holds the five rangefinders, the wall flags, the gyroscope and accelerometer, and the wheel odometry. The solver answers with a `Reply`: a drive `Command` and a status line for people.
3. `end()`, once after the last tick: the run is over. A host of contract version w1.1 or older never calls it.

The robot's build gives its size, mass, tyre friction, the motors' largest force and the body's yaw moment of inertia. From these a solver works out how hard the robot can turn: the motors push the wheels apart with a couple of `motor_force_max * wheel_track / 2`, and the yaw inertia turns that couple into a yaw acceleration. A host of contract version w1.0 sends no motor force or inertia, and a solver reads both as 0.

The friction coefficients are the ones the physics applies at the robot's load: a heavier robot's tyres grip a little less than its profile's coefficients say, and the contract sends what is left. The grip limit is the coefficient times the force that presses the tyres onto the floor: the robot's weight and its `downforce`, a suction fan's pull. A robot without a fan has a downforce of 0, and a host of contract version w1.1 or older sends none, so a solver reads 0.

A post stands at every corner where cells meet, unless the maze leaves it out. Some mazes leave out the post at the centre of the goal area, for example, so that a robot may cut across it. `Config::absent_posts` holds one flag for each post, `true` where the maze lacks it. The posts run row by row from the south and west to east within a row, from 0 at the maze's south-west corner, so a 16 by 16 maze has 17 × 17 flags; `post_index` gives a post's place. On the wire each flag is one bit. No wall meets an absent post.

In C, `MmConfig::absent_posts` holds the same flags as bits, room for the largest maze, and `mm_post_absent(config, col, row)` reads one. A host of contract version w1.0 sends no flags, and then every post stands.

```mermaid
sequenceDiagram
    participant S as Simulator (host)
    participant M as Solver (device)
    S->>M: init(Config)
    M-->>S: Ok
    loop every sensor tick
        S->>M: step(SensorFrame)
        M-->>S: Reply { command, status }
        Note over S: physics runs at 1 kHz until the next tick
    end
```

The simulator waits for each answer before it runs the physics on. A solver that takes longer than 2 seconds for one call ends the run with an error. So does a solver that crashes or goes away. The simulator shows why the run ended.

A solver can also refuse a call with a `SolverFault`:

- `Unsupported`: the solver cannot run this maze or robot.
- `BadAnswer`: the solver's answer breaks the contract, for example a status line that is not UTF-8.

The solver also serves its own state as properties: its name, its `Phase` (idle, exploring, returning, speed run, done) and the cell it heads for. The simulator reads the name once and shows it.

### Drive commands

A `Command` says what the wheels do until the next tick:

| Command | Fields | Meaning |
|---|---|---|
| `Vector` | `steer`, `speed`, `accel` | Turn toward `steer` from the heading now, left positive, and run at `speed`. |
| `Twist` | `speed`, `yaw_rate`, `accel` | Run at `speed` while turning at `yaw_rate`, counter-clockwise positive. |
| `Wheels` | `left`, `right`, `accel` | Drive each wheel at its own speed. |
| `Stop` | | Brake to a stop. The run is over. |

`accel` is the largest acceleration of each wheel's rim. Speeding up and turning share it: where a wheel is at its limit, the turn gets what it asks first and the speed changes with what is left.

### Units and fixed-point numbers

Every number in the contract is a fixed-point integer whose unit and step are part of its type. A speed, for example, is `Speed = Fixed<units::Speed, Micro, i32>`: an `i32` that counts micrometres per second. A speed of 0.7 m/s crosses the contract as the integer 700 000. The types come from `ww_si`, wire_weaver's set of physical units, built on the `exact_units` crate.

| Quantity | Step | Range |
|---|---|---|
| Length, position, range | 1 µm | ±2 147 m |
| Speed | 1 µm/s | ±2 147 m/s |
| Acceleration | 1 mm/s² | ±2 147 km/s² |
| Angle, heading | 1 µrad | ±2 147 rad, not wrapped |
| Yaw rate | 1 µrad/s | ±2 147 rad/s |
| Time since `init` | 1 µs | 584 000 years |
| Mass | 1 mg | 4 294 kg |
| Force | 1 mN | 4 294 kN |
| Moment of inertia | 1 g·mm², 10⁻⁹ kg·m² | 4.29 kg·m² |
| Friction coefficient | 0.001 | 0 to 65.535 |

### What a length measures

A length also says what it measures. `Length<Q> = Fixed<Of<Q, Meter>, Micro, i32>` counts micrometres of the quantity `Q`, so the robot's width and its length are different types, and the compiler refuses one where the other belongs. The quantities come from the tree of `exact_units`, where `Width`, `Distance` and the rest are children of a plain length. Two are declared in `mm_api` itself with `quantity!`: `BodyLength`, a length from nose to tail, and `Thickness`.

| Field | Quantity | What it is |
|---|---|---|
| `Robot::length` | `BodyLength` | The chassis from nose to tail |
| `Robot::width`, `Robot::wheel_track` | `Width` | Lengths across the chassis |
| `Robot::wheelbase` | `Distance` | From one axle to the other |
| `Config::cell_size` | `Distance` | From one post's centre to the next |
| `Config::wall_thickness` | `Thickness` | A wall from one face to the other |
| `Ranges` | `Distance` | From a sensor to the wall it sees |
| `Odometry::left`, `Odometry::right` | `PathLength` | How far each wheel rolled along its path |

The odometry's `x` and `y` are positions, not lengths. A position is a `Point` of `exact_units`, `Position = Point<MazeCorner, Fixed<Meter, Micro, i32>>`: a point measured from the origin `MazeCorner`, the maze's south-west corner. The difference of two positions is a length, and two positions do not add up. Where the corner lies is known only to a run, so a position does not convert to another origin.

Positions use the maze's frame. The origin is the south-west corner of cell (0, 0), x points east and y points north. Heading 0 points east, and angles grow counter-clockwise.

On the wire each of them is the same integer as a plain `i32`. The quantity and the origin live only in the types.

### Rounding at the edge

The simulator computes in floats and converts at the edge of the contract. It rounds to the nearest step, and a tie goes to the even neighbour. A solver therefore sees the same integers on every machine and in every language.

## A solver's settings

A solver may have settings: values a person picks before a run, such as how fast it explores or whether it brakes in every cell. A setting is configuration that a real robot could have too, never a part of the simulation.

A solver declares its settings as an API of their own: a wire_weaver API root of `rw` properties, each with its name, its type, its default and a doc comment that says what it does. A number's type is a `ww_si` quantity with a range, such as a speed between 0.1 and 3 m/s; a choice among names is an enum; a switch is a `bool`. The solver serves that API at the contract's `settings` slot, a wire_weaver mount (contract version w1.2). A solver without settings leaves the slot empty.

The simulator reads the slot when it connects. Its introspection gives each setting's name, type, range and doc, and a read of each property gives the default. From that, `mmsim-gui` builds a form and `mmsim run --set NAME=VALUE` checks what it is given. The simulator writes the values a run asks for before `init`, and the run's recording keeps them.

Settings change between runs only. The solver reads its settings in `init`, and keeps those values until `end`. A write between `init` and `end` is refused with `Busy`, so a run uses one set of values from its first tick to its last.

A Rust solver declares its settings as a wire_weaver API in a crate of its own (`examples/reference_settings`) and serves them with a server generated in the solver's crate (`examples/reference_rust/src/settings.rs`); wire_weaver generates a server only outside the API's crate. `MicromouseSolver::settings` hands the server to the SDK. A C or C++ solver lists its settings in a table instead; see [Settings in C](#settings-in-c).

## Where a solver runs

`mmsim` and `mmsim-gui` take a solver as a path and start it in a process of its own. A crash or a hang in the solver then ends that process and leaves the simulator running. The simulator and the solver process talk over a local socket, a Unix domain socket in the user's runtime directory.

Three solvers are built into the simulator and need no path: the reference solver, the kansei solver, and the demo. They run inside the simulator's process, ready at once, with nothing to build.

| Solver | What the simulator does |
|---|---|
| `.c` | Compiles it with `gcc -std=c11` into a shared library, then runs it in the solver host. |
| `.cpp`, `.cc`, `.cxx` | Compiles it with `g++ -std=c++20`, then runs it in the solver host. |
| `.so` | Runs the library in the solver host. |
| `Cargo.toml`, or a Rust crate's directory | Builds the crate with `cargo build --release` and runs its binary. |
| `reference_rust`, or "Rust Reference Solver (flood fill)" in `mmsim-gui` | Runs the built-in reference solver inside the simulator, with no process. |
| `kansei_rust`, or "Rust Kansei Solver (drift)" in `mmsim-gui` | Runs the built-in kansei solver, whose fast run drifts through the corners, inside the simulator. |
| `demo`, or "Built-in Demo (Corridor Cruiser)" in `mmsim-gui` | Runs the built-in demo solver inside the simulator, with no process. |

```mermaid
flowchart LR
    sim["mmsim or mmsim-gui"] -- local socket --> host["solver host process<br/>loads my_solver.so"]
    sim -- local socket --> rust["Rust solver binary<br/>micromouse_sdk::run"]
    sim -- in process --> builtin["built-in solvers<br/>reference solver, demo"]
```

The *solver host* is a mode of the simulator's own executable, `mmsim solver-host LIBRARY --socket PATH`. It loads a C or C++ shared library and serves it over the contract. It is the only code in the project that calls into a C library, and so the only code with `unsafe` blocks.

The solver process gets a pipe on its standard input and ends when that pipe closes. The simulator closes the pipe, stops the process and removes the socket when the run ends, also when it ends with an error.

The `mm-launch` crate builds and starts solvers, and `mm-core`'s `SolverLink` is the simulator's connection to one. `SolverLink::in_process` serves a solver inside the simulator's process, over wire_weaver's in-process transport. A built-in solver runs this way, and so does a solver in a test. The calls cross the same API as on a socket. A solver therefore gives the same run in process as in a program of its own.

## Writing a solver in C

A C solver is one source file that includes `sdk/c/micromouse_api.h` and exports four functions. Start from `examples/c_template/template.c`, or scaffold a copy with `mmsim algo init --lang c ./my_solver`.

```c
#include "micromouse_api.h"
#include "micromouse_units.h"

uint32_t mm_abi_version(void) { return MM_ABI_VERSION; }
const char* mm_algorithm_name(void) { return "Wall follower"; }

static int32_t turn_rate_urad_per_s;

int32_t mm_init(const MmConfig* config) {
    if (config->maze_width > 16 || config->maze_height > 16) {
        return MM_UNSUPPORTED;
    }
    /* 210 degrees per second, rounded as the simulator rounds */
    return mm_deg_to_urad(210.0f, &turn_rate_urad_per_s) ? MM_OK : MM_UNSUPPORTED;
}

MmCommand mm_step(const MmSensorFrame* frame) {
    if (frame->in_goal) {
        return mm_cmd_stop("Goal reached");
    }
    if (!frame->walls.front && frame->ranges.front_um > 85000) {
        /* 0.7 m/s, accelerating at most 4.5 m/s2 */
        return mm_cmd_vector(0, 700000, 4500, "Forward");
    }
    return mm_cmd_twist(0, turn_rate_urad_per_s, 5500, "Turn left");
}
```

The header carries the same contract as `mm_api`, as plain C structs. Each field names its unit last: `front_um` is in micrometres, `speed_um_per_s` in micrometres per second, `accel_mm_per_s2` in millimetres per second squared, `steer_urad` in microradians. The helpers `mm_cmd_vector`, `mm_cmd_twist`, `mm_cmd_wheels` and `mm_cmd_stop` build a command and copy the status line into it. A status line longer than 63 bytes is cut at a character boundary, so it stays valid UTF-8.

`mm_phase` and `mm_target` are optional exports: the solver host reports `MM_PHASE_IDLE` and cell (0, 0) for a solver without them. `mm_algorithm_name` is optional too, and the file name stands in for a solver without it.

### Converting between floats and the contract's integers

`sdk/c/micromouse_units.h` converts between floats and the contract's integers with the same rounding as the simulator. Each function to the contract returns `false` when the value does not fit in an `int32_t`.

| Function | Converts |
|---|---|
| `mm_from_micro(x)`, `mm_to_micro(x, &out)` | Millionths (µm, µm/s, µrad, µs) and the base unit (m, m/s, rad, s) |
| `mm_from_milli(x)`, `mm_to_milli(x, &out)` | Thousandths (mm/s², mg, mN, friction) and the base unit |
| `mm_from_nano(x)`, `mm_to_nano(x, &out)` | Billionths (g·mm², the yaw inertia) and the base unit (kg·m²) |
| `mm_urad_to_deg(x)`, `mm_deg_to_urad(x, &out)` | Microradians and degrees |

For example, `mm_to_micro(0.75f, &speed)` sets `speed` to 750 000 µm/s, and `mm_urad_to_deg(frame->imu.yaw_urad)` gives the heading in degrees. The conversions come from `sdk/c/sw_requantize.c`, which the simulator compiles and links with every C and C++ solver.

### Settings in C

A C solver keeps its settings in a struct of its own, whose initializer holds the defaults, and describes each field with an `MM_SETTING_` entry. `MM_SETTINGS` exports the table as the optional function `mm_settings`; a solver without it has no settings.

```c
static struct {
    int32_t cruise_speed_um_per_s;
    bool centering;
} settings = {700000, true};

MM_SETTINGS(settings,
    MM_SETTING_SPEED(settings, cruise_speed_um_per_s, 200000, 2000000, "Speed down an open corridor."),
    MM_SETTING_BOOL(settings, centering, "Steer toward the middle between two side walls."))
```

| Entry | Field | Value |
|---|---|---|
| `MM_SETTING_BOOL` | `bool` | On or off |
| `MM_SETTING_COUNT` | `int32_t` | A number without a unit, `min` to `max` |
| `MM_SETTING_CHOICE` | `uint8_t` | The index of one of the names in a `NULL`-terminated array |
| `MM_SETTING_LENGTH`, `_SPEED`, `_ACCEL` | `int32_t` | µm, µm/s, mm/s², `min` to `max` |
| `MM_SETTING_ANGLE`, `_YAW_RATE`, `_PERIOD` | `int32_t` | µrad, µrad/s, µs, `min` to `max` |
| `MM_SETTING_RATIO` | `int32_t` | Thousandths, `min` to `max` |

The setting takes the field's name without the unit its kind names last: the field `cruise_speed_um_per_s` is the setting `cruise_speed`, set in m/s with `--set cruise_speed=0.9`. The solver host checks the table when it loads the library and refuses a broken one, naming the setting. It writes the struct between runs only, before `mm_init`, so the solver reads its settings in `mm_init` and the struct does not change during a run.

## Writing a solver in C++

A C++ solver subclasses `mm::Solver` from `sdk/c/micromouse_cpp.hpp` and exports it with `MM_EXPORT_CPP_SOLVER`. The macro writes the C exports, all of which call one instance of the class. That instance lives as long as the library, and `init` starts each run over. Start from `examples/cpp_template/template.cpp`.

```cpp
#include "micromouse_cpp.hpp"

class WallFollower final : public mm::Solver {
public:
    const char* name() const override { return "Wall follower"; }
    int32_t init(const MmConfig&) override { return MM_OK; }
    MmCommand step(const MmSensorFrame& frame) override {
        if (frame.in_goal) return mm_cmd_stop("Goal reached");
        if (!frame.walls.front) return mm_cmd_vector(0, 700000, 4500, "Forward");
        return mm_cmd_twist(0, 3665191, 5500, "Turn left");
    }
};

MM_EXPORT_CPP_SOLVER(WallFollower)
```

`phase()` and `target()` are virtual too, with defaults for a solver that does not report them.

A C++ solver declares settings by overriding `settings()`: it describes a member struct with the same `MM_SETTING_` entries as in C, and `mm::settings_of` joins the struct and the table; see `examples/cpp_template/template.cpp`.

## Writing a solver in Rust

A Rust solver is a small binary crate. It implements the `MicromouseSolver` trait of the `micromouse-sdk` crate and hands an instance to `micromouse_sdk::run` in `main`. `run` reads the `--socket PATH` argument the simulator passes, serves the solver on that socket, and returns when the simulator closes the pipe on standard input. Start from `examples/rust_template`, or scaffold a copy with `mmsim algo init --lang rust ./my_solver`.

```rust
use micromouse_sdk::mm_api::{Acceleration, Angle, Command, ConfigOwned, ReplyOwned, SensorFrame, SolverFault, Speed};
use micromouse_sdk::{run, MicromouseSolver, RunError};

struct WallFollower;

impl MicromouseSolver for WallFollower {
    fn name(&self) -> &str {
        "Wall follower"
    }

    fn init(&mut self, _config: &ConfigOwned) -> Result<(), SolverFault> {
        Ok(())
    }

    fn step(&mut self, frame: &SensorFrame) -> Result<ReplyOwned, SolverFault> {
        let command = if frame.in_goal {
            Command::Stop
        } else {
            Command::Vector {
                steer: Angle::bounded(0),
                speed: Speed::bounded(700_000),
                accel: Acceleration::bounded(4_500),
            }
        };
        Ok(ReplyOwned { command, status: "Forward".to_owned() })
    }
}

fn main() -> Result<(), RunError> {
    run(WallFollower)
}
```

The values are the contract's `Fixed` types. `Speed::bounded(700_000)` is 700 000 µm/s, and `frame.ranges.front.get()` is the front range in micrometres. A position is a `Point`: `frame.odometry.x.raw()` is the robot's distance east of the maze's corner in micrometres. To compute in metres, convert with `exact_units`: `Fixed::<units::Speed, One, f32>::try_new(0.7)` and then `to_rounded::<Micro, i32>(Rounding::NearestEven)` gives the contract's speed. The template shows both directions.

`phase` and `target` are trait methods with defaults; override them to report the solver's state.

## Why the contract has this shape

- **One definition for every language.** The Rust API in `mm_api` is the source. The C header mirrors it field for field, and the solver host converts between the two in one place (`crates/mm-solver-host/src/abi.rs`). A test checks the header's struct layout against the Rust mirror. Another test fails when `micromouse_units.h` no longer matches the conversions it was generated from.
- **A process per solver.** A solver is code the simulator does not control. In its own process, a solver that crashes, loops forever or corrupts memory ends only that process, and the simulator reports the failure. Each time the simulator loads a solver it starts a fresh process, so a rebuilt solver always runs its new code.
- **Fixed-point integers.** A float rounds differently depending on how it was computed. A solver on another machine or in another language could then see a slightly different range for the same pose. An integer with a known step is the same everywhere. It is also what a real robot's sensors produce, so a solver carries over to firmware without a change of units.
- **wire_weaver rather than C functions alone.** A wire_weaver API is a protocol. The same solver can run in the simulator's process, in a process of its own, or on the robot over a link to a PC. The simulator calls a solver through the same client in every case. A C function call only works inside one process.

## Changing the contract

The API in `mm_api`, the C header `sdk/c/micromouse_api.h`, the C++ wrapper `sdk/c/micromouse_cpp.hpp` and the solver host's mirror in `crates/mm-solver-host/src/abi.rs` are one contract. Change them together, and raise `MM_ABI_VERSION` when the C layout changes.

`sdk/c/micromouse_units.h` is generated by the test `units_header_is_current` in `crates/mm-solver-host/tests/units_header.rs`. After a change to the conversions, run that test with `MM_BLESS=1` set to write the header again.
