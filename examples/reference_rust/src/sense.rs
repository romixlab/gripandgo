//! Walls from the rangefinders: what each ray says about the walls along it.
//!
//! A rangefinder that points along a row or a column of the maze passes every open wall on its way and stops at the
//! first closed one. Its range, counted in cells from the centre of the robot's cell, says how many walls are open
//! before the one it hit. The count is rounded to whole cells, so the rule holds wherever on the robot the sensor
//! sits, within a few centimetres of where [`Geometry`] puts it.
//!
//! A ray is read only while the robot is square to the maze. The front ray is read anywhere in the cell. The side
//! rays are read only near the cell's centre, where they hit the cell's side walls clear of the posts at its
//! corners: a ray that hits a post reads as a wall where there may be none.

use crate::geometry::{Geometry, Pose};
use crate::maze::{Dir, Wall, WallMap};
use crate::units::metres;
use micromouse_sdk::mm_api::{Cell, Ranges};

/// The front ray is read while the heading is within this of a direction of the maze, 3 degrees: at three cells, the
/// ray then strays less than 3 cm sideways.
const FRONT_ALIGN_RAD_MAX: f32 = 0.052;
/// The front ray is read while the robot is within this share of a cell sideways of the row it drives along.
const FRONT_LATERAL_MAX: f32 = 0.15;
/// The front ray records the walls of this many cells ahead, the robot's own included.
const FRONT_CELLS_MAX: usize = 3;
/// The side rays are read while the heading is within this of a direction of the maze, 6 degrees.
const SIDE_ALIGN_RAD_MAX: f32 = 0.105;
/// The side rays are read while the robot is within this share of a cell behind its cell's centre...
const SIDE_WINDOW_BEHIND: f32 = 0.42;
/// ...or this share ahead of it. The side sensors sit a little ahead of the robot's centre, so they reach the posts
/// at the cell's far corners sooner than those at its near corners.
const SIDE_WINDOW_AHEAD: f32 = 0.25;
/// The side rays record the walls of this many cells to the side, the robot's own included.
const SIDE_CELLS_MAX: usize = 2;

/// Records in `map` what the rangefinders see from `pose`.
pub(crate) fn observe(map: &mut WallMap, geometry: &Geometry, pose: &Pose, ranges: &Ranges) {
    let Some(cell) = geometry.cell_at(pose.x_m, pose.y_m) else {
        return;
    };
    if !map.contains(cell) {
        return;
    }
    let (heading, turned) = pose.nearest_dir();
    let (ahead, left) = pose.offset_from(geometry.centre(cell), heading);

    if turned.abs() < FRONT_ALIGN_RAD_MAX && left.abs() < FRONT_LATERAL_MAX * geometry.cell_m {
        let reach_m = metres(ranges.front) + geometry.nose_m + ahead;
        record_ray(map, geometry, cell, heading, reach_m, FRONT_CELLS_MAX);
    }
    let side_window = -SIDE_WINDOW_BEHIND * geometry.cell_m..SIDE_WINDOW_AHEAD * geometry.cell_m;
    if turned.abs() < SIDE_ALIGN_RAD_MAX && side_window.contains(&ahead) {
        let reach_left_m = metres(ranges.left) + geometry.side_m + left;
        record_ray(
            map,
            geometry,
            cell,
            heading.left(),
            reach_left_m,
            SIDE_CELLS_MAX,
        );
        let reach_right_m = metres(ranges.right) + geometry.side_m - left;
        record_ray(
            map,
            geometry,
            cell,
            heading.right(),
            reach_right_m,
            SIDE_CELLS_MAX,
        );
    }
}

/// Records what a ray along `dir` saw: `reach_m` from the centre of `cell` to the wall it hit.
///
/// From the centre, the first wall's face is half a cell less half a wall away and each further wall one cell
/// farther. The walls before the one hit are open, the one hit is closed. The robot's own wall is recorded as seen;
/// a farther one only while it is unknown, since a ray read up close is surer.
fn record_ray(
    map: &mut WallMap,
    geometry: &Geometry,
    cell: Cell,
    dir: Dir,
    reach_m: f32,
    cells_max: usize,
) {
    let first_face_m = 0.5 * (geometry.cell_m - geometry.wall_m);
    let open_walls = ((reach_m - first_face_m) / geometry.cell_m).round();
    let mut cell = cell;
    for walls_passed in 0..cells_max {
        let wall = if (walls_passed as f32) < open_walls {
            Wall::Open
        } else {
            Wall::Closed
        };
        if walls_passed == 0 {
            map.set(cell, dir, wall);
        } else {
            map.set_if_unknown(cell, dir, wall);
        }
        match (wall, map.neighbour(cell, dir)) {
            (Wall::Open, Some(next)) => cell = next,
            _ => break,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const GEOMETRY: Geometry = Geometry {
        cell_m: 0.18,
        wall_m: 0.012,
        nose_m: 0.047,
        side_m: 0.037,
    };

    #[test]
    fn a_front_ray_down_a_corridor_opens_the_walls_before_the_one_it_hits() {
        let mut map = WallMap::new(1, 4);
        // a robot at the centre of (0, 0) facing north; the wall north of (0, 1) is 1.5 cells less half a wall away,
        // the sensor 0.039 m ahead of the centre
        let pose = Pose {
            x_m: 0.09,
            y_m: 0.09,
            yaw_rad: std::f32::consts::FRAC_PI_2,
        };
        let range_um = ((0.18 + 0.084 - 0.039) * 1e6) as i32;
        let ranges = Ranges {
            front: micromouse_sdk::mm_api::Length::bounded(range_um),
            front_left: micromouse_sdk::mm_api::Length::bounded(60_000),
            front_right: micromouse_sdk::mm_api::Length::bounded(60_000),
            left: micromouse_sdk::mm_api::Length::bounded(53_000),
            right: micromouse_sdk::mm_api::Length::bounded(53_000),
        };
        observe(&mut map, &GEOMETRY, &pose, &ranges);
        let cell = |row| Cell { col: 0, row };
        assert_eq!(map.wall(cell(0), Dir::North), Wall::Open);
        assert_eq!(map.wall(cell(1), Dir::North), Wall::Closed);
        assert_eq!(map.wall(cell(2), Dir::North), Wall::Unknown);
        assert!(map.is_known(cell(0)), "the side rays saw the outer walls");
    }
}
