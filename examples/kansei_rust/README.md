# rust-kansei-solver

A micromouse solver whose fast run drifts through the corners, the tyres sliding and the body turned into the turn: kansei drift, for the show. It searches the maze, drives back to the start and plans its fast run as the reference solver does ([examples/reference_rust](../reference_rust)), through that solver's library. Only the fast run's corners differ.

`mmsim` and `mmsim-gui` have it built in:

```sh
mmsim run --algo kansei_rust --maze apec_classic_16x16
```

In `mmsim-gui` it is "Rust Kansei Solver (drift)". It also runs as a program of its own, like any Rust solver: `mmsim run --algo examples/kansei_rust`.

## How it drifts

A robot with two driven wheels has no steering: it turns its body with the difference of its wheels' speeds, and while its tyres grip, its path follows its body. A drift breaks that grip on purpose.

1. Before the run, each corner of the reference solver's line is redrawn as a straight, an arc and a straight between the same two ends. The arc is driven at the speed at which the tyres' kinetic grip holds the robot on it. Along the arc, the body is to turn into the turn by up to 20 degrees and back. The robot's footprint, turned that far and 8 mm larger, must clear every wall and post. A corner takes the largest drift and the widest arc that clear; where none does, the reference solver's corner stays and the robot grips through it.
2. Where a drifted corner starts, the robot flicks: it turns its body as fast as its motors allow, and the tyres slide.
3. While the tyres slide, the robot holds its body at the planned angle from the line. It keeps its line with its speed: speeding up tilts the tyres' push forward and widens its turn.
4. Over the arc's last part the robot turns its body back along the line. The slide dies out and the tyres grip again.
5. When a slide carries the robot more than 25 mm off its line, or the body turns more than 34 degrees from where the robot moves, the robot gives the corner's drift up. It catches the line and grips through the rest of the corner.
6. A slide that outlasts its corner is caught before the next corner drifts: each drift starts with a flick from grip.

The solver knows the robot only from the contract: its size, mass, yaw inertia and downforce, its tyres' friction and its motors.

What the simulator's physics allows: in a slide, each wheel pulls against its own slip with its kinetic grip. That grip, pulling the two ways half the track out, turns the body at most at the slide's yaw acceleration: 251 rad/s² for the classic mouse, 128 for the heavy prototype. The robot turns its body toward the planned angle at that acceleration times 0.024 s per radian off, about 6 rad/s for the classic mouse; faster, it overshoots and spins. Where the tyres break before the flick has turned the body, the robot rises into the drift: it asks for the fastest turn from the line that the slide can still stop at the planned angle. With the classic mouse, drifts reach 18 to 34 degrees on the bundled mazes without hits; the heavy prototype drifts to 21 degrees on APEC. Some drifted corners in generated mazes, and the featherweight racer's, still touch walls.

## The parts

| File | What it does |
|---|---|
| `src/lib.rs` | The fast run: the drift at each tick, turned into a speed and a yaw rate |
| `src/main.rs` | The program: serves the solver on the socket the simulator names |
| `src/corner.rs` | Redraws each corner as an arc a slide can hold, with the drift along it |
| `src/stage.rs` | Decides at each tick whether the robot grips, flicks, holds the drift or catches the line |

## Tests

`cargo test -p rust-kansei-solver` starts the solver's program through `mm-launch`, as `mmsim` does for a solver path, and runs it headless on the bundled mazes and on generated ones, with the classic mouse and the heavy prototype. Each run must solve the maze without touching a wall, and its fast run must drift: slides past a slip angle of 10 degrees, the largest past 15.
