# rust-reference-solver

A micromouse solver that solves the maze: it searches for the goal, drives back to the start, and then makes a fast run on the quickest line it found. It is a library on `micromouse-sdk` and a program that serves it, built like `examples/rust_template`. It is meant to be read and copied.

## Running it

The reference solver is built into `mmsim` and `mmsim-gui`, which link this crate's library and serve the solver in their own process. It needs no build step:

```sh
mmsim run --algo reference_rust --maze apec_classic_16x16 --render-png run.png
```

In `mmsim-gui` it is in the solver list as "Rust Reference Solver (flood fill)", marked built-in. The crate's program serves the same solver on its own, as any Rust solver ships. Pass the crate's path to build it with cargo and start it as a process:

```sh
mmsim run --algo examples/reference_rust --maze apec_classic_16x16
mmsim-gui --algo examples/reference_rust/Cargo.toml
```

`cargo test -p rust-reference-solver` runs it headless on the APEC Classic 16x16 maze and on a generated maze, gripping and with kansei drift. The tests check that the search reaches the goal, that the fast run reaches it sooner than the search did, and that the robot never touches a wall.

## How it solves the maze

The solver keeps a map of every wall the rangefinders have seen. A wall is unknown, open or closed. A flood fill gives each cell its distance to the goal: a breadth-first search out from the goal cells through every wall not known to be closed. The robot always drives to the neighbouring cell nearest the goal. It heads for the goal through cells it has not seen, and it turns away when a wall it finds blocks the way.

A run has three phases, which the solver reports as its phase:

1. Search (`Exploring`): from the start to the goal, with unseen walls taken as open.
2. Return (`Returning`): from the goal back to the start in the same way. Where a way through unseen cells looks as short as the known way, the robot takes it, and so explores cells that may lie on a shorter path at little cost.
3. Fast run (`SpeedRun`): the quickest line over walls seen to be open, from the start to the goal. Straights are driven at up to 3 m/s, so a straight of many cells is one long run. The line runs diagonally through zig-zags and turns wide where the walls leave room.

The robot commits only to a cell whose four walls it has seen. It therefore never drives into a wall it has yet to find, and at worst it stops in a cell and turns on the spot to look.

## Kansei drift

The solver has one option, off by default: `Options { kansei: true }`, served as `Solver::with(options)`. With it, the fast run drifts through its corners, for the show. `mmsim` and `mmsim-gui` have it built in:

```sh
mmsim run --algo reference_rust_kansei --maze apec_classic_16x16
```

In `mmsim-gui` it is "Rust Reference Solver (kansei drift)". A robot with two driven wheels has no steering, so it breaks its tyres' grip by turning its body. Where a corner starts, the robot flicks its body into the turn faster than the tyres' static grip holds, and the tyres slide. The robot holds its body 20 degrees into the turn while the slide carries it round. Over the corner's last part it turns the body back onto the line, and the tyres grip again on the straight after it.

The planner prepares each drifted corner from the robot the contract describes. A drifted corner is nearly an arc, at a speed that 85 % of the tyres' kinetic grip holds sideways. The robot's footprint, turned by the drift and 12 mm larger, must clear every wall and post along it; where it does not, the corner grips. When the tyres do not behave as planned, the robot gives the drift up, catches the line and grips through the rest of the run. The drifted fast run takes about as long as the gripping one: APEC Classic 16x16 3.96 s against 4.08 s with the classic mouse.

## The parts

| File | What it does |
|---|---|
| `src/lib.rs` | The solver: the phases, and the route it extends cell by cell |
| `src/main.rs` | The program: serves the solver on the socket the simulator names |
| `src/maze.rs` | The wall map and the flood fill |
| `src/plan.rs` | Plans the fast run's line: straights, diagonals and turns, chosen by time |
| `src/sense.rs` | Walls from the rangefinders, read while the robot is square to the maze |
| `src/drive.rs` | Drives a route: a line of straights and clothoid corners, a speed profile, and turning on the spot |
| `src/kansei.rs` | Kansei drift: how far a drifted corner turns the body, and the flick, the slide and the catch |
| `src/geometry.rs` | Cells in metres, and the robot's pose from its odometry and gyroscope |
| `src/units.rs` | Between the contract's fixed-point quantities and the `f32` numbers of the geometry |

The rangefinders give walls this way. A rangefinder that points along a row or a column of the maze passes every open wall and stops at the first closed one. Its range, counted in whole cells from the centre of the robot's cell, says how many walls are open before the one it hit. The side rangefinders are read only near a cell's centre, where they cannot hit the posts at the cell's corners.

Corners are clothoids: the curvature rises evenly to a peak and falls back, so the yaw rate changes no faster than the motors can change it. How hard a corner may turn comes from the robot the contract describes. Each wheel's rim accelerates at most at the command's `accel`, so the yaw acceleration is at most `2 * accel / track`; a corner plans with 70 % of it. The tyres' static grip, the friction coefficient times gravity, bounds the sideways acceleration; a corner plans with 60 % of it. The robot speeds up and brakes with at most 80 % of the grip. The search corners at 0.4 m/s at most, because the robot decides where to go from a cell only after it has seen the cell's side walls. The fast run corners as fast as these bounds allow.

The drive command is always `Twist`: a speed and a yaw rate. A `Stop` ends the run in the goal after the fast run. `docs/contract.md` describes the contract.

## Planning the fast run

The fast run knows its way before it sets out, so it plans the whole line at once. The planner works on a lattice of half cells, whose points are the cells' centres, the posts and the midpoints of the walls. The line passes from one wall's midpoint to another. A zig-zag of cells, one step north, one east, one north, crosses its walls' midpoints on one diagonal line, so the robot drives it as one diagonal straight.

The moves between those points are straights along a row, a column or a diagonal, and turns. A turn is a clothoid, an arc and a clothoid, and it turns by 45, 90, 135 or 180 degrees:

- 45 degrees into or out of a diagonal;
- 90 degrees round a corner in one cell, or wide, from the centre of the cell before the corner to the centre of the cell after it;
- 90 degrees from one diagonal to the other;
- 135 degrees from a row or a column into a diagonal running back, or out of one;
- 180 degrees into the next row or column, or the one after.

A wider turn is faster: at the same grip it allows more speed. Whether it fits depends on the walls. The planner sweeps the robot's footprint, its length and width from the contract and 8 mm more on every side, along each move. Every wall the footprint touches must be seen to be open, and a move that touches a post is never taken. A straight along a row or a column and a turn within one cell need only the walls they cross, as in the search.

The planner then searches for the quickest plan, by Dijkstra's algorithm over the lattice's points, the eight headings and the speeds the turns end at. It times each straight from the speed it starts at to the speed of the turn after it, as the acceleration and braking allow, and each turn by its length at its speed. On the APEC Classic 16x16 maze the classic mouse's fast run takes 4.1 s, against 6.5 s on the shortest path with turns in one cell; planning takes about 15 ms.
