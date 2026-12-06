//! The solver's map of the maze: which walls it has seen, and the flood fill that measures distances on it.

use micromouse_sdk::mm_api::{Cell, post_index};
use std::collections::VecDeque;

/// One of the four directions of the maze: north is up, east is right.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) enum Dir {
    North,
    East,
    South,
    West,
}

impl Dir {
    /// Every direction, clockwise from north.
    pub(crate) const ALL: [Self; 4] = [Self::North, Self::East, Self::South, Self::West];

    /// The direction after a quarter turn to the left.
    pub(crate) const fn left(self) -> Self {
        match self {
            Self::North => Self::West,
            Self::East => Self::North,
            Self::South => Self::East,
            Self::West => Self::South,
        }
    }

    /// The direction after a quarter turn to the right.
    pub(crate) const fn right(self) -> Self {
        self.left().back()
    }

    /// The opposite direction.
    pub(crate) const fn back(self) -> Self {
        self.left().left()
    }

    /// The unit vector of the direction: x east, y north.
    pub(crate) const fn unit(self) -> (f32, f32) {
        match self {
            Self::North => (0.0, 1.0),
            Self::East => (1.0, 0.0),
            Self::South => (0.0, -1.0),
            Self::West => (-1.0, 0.0),
        }
    }

    /// The heading of the direction, in radians: 0 east, counter-clockwise positive as the contract's yaw.
    pub(crate) fn heading_rad(self) -> f32 {
        let (x, y) = self.unit();
        y.atan2(x)
    }

    /// The direction from `from` to its neighbour `to`, or `None` when the cells are not neighbours.
    pub(crate) fn between(from: Cell, to: Cell) -> Option<Self> {
        Self::ALL.into_iter().find(|&d| step(from, d) == Some(to))
    }

    fn index(self) -> usize {
        match self {
            Self::North => 0,
            Self::East => 1,
            Self::South => 2,
            Self::West => 3,
        }
    }
}

/// The neighbour of `cell` in direction `dir`, or `None` past the maze's south or west edge.
///
/// The north and east edges are the map's to check: a cell does not know the maze's size.
pub(crate) fn step(cell: Cell, dir: Dir) -> Option<Cell> {
    let Cell { col, row } = cell;
    Some(match dir {
        Dir::North => Cell {
            col,
            row: row.checked_add(1)?,
        },
        Dir::East => Cell {
            col: col.checked_add(1)?,
            row,
        },
        Dir::South => Cell {
            col,
            row: row.checked_sub(1)?,
        },
        Dir::West => Cell {
            col: col.checked_sub(1)?,
            row,
        },
    })
}

/// What the solver knows of one wall.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) enum Wall {
    /// Not seen yet.
    Unknown,
    /// Seen, and there is no wall: the robot can pass.
    Open,
    /// Seen, and there is a wall.
    Closed,
}

/// The distance of a cell no path reaches.
pub(crate) const UNREACHABLE: u16 = u16::MAX;

/// The walls of the maze as the robot has seen them, and the posts it lacks.
///
/// Each cell keeps its four walls, so a wall between two cells is stored twice and [set](Self::set) writes both. The
/// maze's outer walls are known from the start. The posts come from the run's setup: every post stands but those the
/// maze says it lacks.
#[derive(Debug, Clone)]
pub(crate) struct WallMap {
    width: u8,
    height: u8,
    /// Each cell's walls, north, east, south, west, row by row from the south-west corner.
    walls: Vec<[Wall; 4]>,
    /// A flag for each post, `true` where the maze lacks it, in the contract's order; empty when every post stands.
    absent_posts: Vec<bool>,
}

impl WallMap {
    /// A map of a `width` by `height` maze with only its outer walls known.
    pub(crate) fn new(width: u8, height: u8) -> Self {
        let mut map = Self {
            width,
            height,
            walls: vec![[Wall::Unknown; 4]; usize::from(width) * usize::from(height)],
            absent_posts: Vec::new(),
        };
        for col in 0..width {
            map.set(Cell { col, row: 0 }, Dir::South, Wall::Closed);
            let row = height.saturating_sub(1);
            map.set(Cell { col, row }, Dir::North, Wall::Closed);
        }
        for row in 0..height {
            map.set(Cell { col: 0, row }, Dir::West, Wall::Closed);
            let col = width.saturating_sub(1);
            map.set(Cell { col, row }, Dir::East, Wall::Closed);
        }
        map
    }

    /// This map of a maze that lacks the posts flagged in `absent`, a flag for each post in the contract's order, or
    /// none; `None` for flags of another count.
    pub(crate) fn without_posts(self, absent: &[bool]) -> Option<Self> {
        let posts = (usize::from(self.width) + 1) * (usize::from(self.height) + 1);
        (absent.is_empty() || absent.len() == posts).then(|| Self {
            absent_posts: absent.to_vec(),
            ..self
        })
    }

    /// Whether the post at `col`, `row` stands, counted from 0 at the maze's south-west corner.
    pub(crate) fn post_stands(&self, col: i32, row: i32) -> bool {
        let (Ok(col), Ok(row)) = (u8::try_from(col), u8::try_from(row)) else {
            return true;
        };
        if col > self.width || row > self.height {
            return true;
        }
        !self
            .absent_posts
            .get(post_index(self.width, col, row))
            .copied()
            .unwrap_or(false)
    }

    /// The maze's width and height, in cells.
    pub(crate) const fn size(&self) -> (u8, u8) {
        (self.width, self.height)
    }

    /// Whether `cell` lies in the maze.
    pub(crate) fn contains(&self, cell: Cell) -> bool {
        cell.col < self.width && cell.row < self.height
    }

    /// The neighbour of `cell` in direction `dir`, if it lies in the maze.
    pub(crate) fn neighbour(&self, cell: Cell, dir: Dir) -> Option<Cell> {
        step(cell, dir).filter(|&n| self.contains(n))
    }

    fn index(&self, cell: Cell) -> Option<usize> {
        self.contains(cell)
            .then(|| usize::from(cell.row) * usize::from(self.width) + usize::from(cell.col))
    }

    /// What the solver knows of the wall on side `dir` of `cell`; [`Wall::Closed`] outside the maze.
    pub(crate) fn wall(&self, cell: Cell, dir: Dir) -> Wall {
        self.index(cell)
            .and_then(|i| self.walls.get(i))
            .map_or(Wall::Closed, |walls| {
                walls.get(dir.index()).copied().unwrap_or(Wall::Closed)
            })
    }

    /// Records the wall on side `dir` of `cell`, for the neighbour on that side too. A cell outside the maze is
    /// ignored, and so are the outer walls, which are always closed.
    pub(crate) fn set(&mut self, cell: Cell, dir: Dir, wall: Wall) {
        let Some(neighbour) = self.neighbour(cell, dir) else {
            self.write(cell, dir, Wall::Closed);
            return;
        };
        self.write(cell, dir, wall);
        self.write(neighbour, dir.back(), wall);
    }

    /// Records the wall on side `dir` of `cell` if it is still unknown; a wall seen before keeps what it is.
    pub(crate) fn set_if_unknown(&mut self, cell: Cell, dir: Dir, wall: Wall) {
        if self.wall(cell, dir) == Wall::Unknown {
            self.set(cell, dir, wall);
        }
    }

    fn write(&mut self, cell: Cell, dir: Dir, wall: Wall) {
        if let Some(slot) = self
            .index(cell)
            .and_then(|i| self.walls.get_mut(i))
            .and_then(|walls| walls.get_mut(dir.index()))
        {
            *slot = wall;
        }
    }

    /// Whether every wall of `cell` has been seen.
    pub(crate) fn is_known(&self, cell: Cell) -> bool {
        Dir::ALL
            .into_iter()
            .all(|dir| self.wall(cell, dir) != Wall::Unknown)
    }

    /// Cells counted from the nearest of `targets` to every cell, the flood fill: a breadth-first search out from
    /// the targets through every wall not seen to be closed. It is the hopeful distance, which leads the robot into
    /// the unknown.
    pub(crate) fn flood(&self, targets: &[Cell]) -> Distances {
        let mut distances = Distances {
            width: self.width,
            cells: vec![UNREACHABLE; self.walls.len()],
        };
        let mut queue = VecDeque::new();
        for &target in targets {
            if distances.set(target, 0) {
                queue.push_back(target);
            }
        }
        while let Some(cell) = queue.pop_front() {
            let next = distances.get(cell).saturating_add(1);
            for dir in Dir::ALL {
                if let Some(neighbour) = self.neighbour(cell, dir)
                    && self.wall(cell, dir) != Wall::Closed
                    && distances.get(neighbour) == UNREACHABLE
                    && distances.set(neighbour, next)
                {
                    queue.push_back(neighbour);
                }
            }
        }
        distances
    }

    /// The next cell from `cell` on a shortest path to the cells `distances` counts from: the open neighbour with
    /// the lowest distance, straight on in `heading` when several tie, and back only when nothing else leads on.
    ///
    /// Only walls seen to be open count, so the robot never commits to a wall it has not seen. `None` when every
    /// neighbour is unreachable.
    pub(crate) fn next_cell(
        &self,
        cell: Cell,
        heading: Dir,
        distances: &Distances,
    ) -> Option<Cell> {
        self.nearest_neighbour(cell, heading, distances, |wall| wall == Wall::Open)
    }

    /// The next cell from `cell` as [`next_cell`](Self::next_cell) would pick it once every wall of `cell` not seen
    /// to be closed turns out open: where the robot may go from a cell it has not seen whole.
    pub(crate) fn hopeful_next_cell(
        &self,
        cell: Cell,
        heading: Dir,
        distances: &Distances,
    ) -> Option<Cell> {
        self.nearest_neighbour(cell, heading, distances, |wall| wall != Wall::Closed)
    }

    /// The neighbour of `cell` through a wall `passes` lets through with the lowest distance, straight on in
    /// `heading` when several tie, and back only when nothing else leads on.
    fn nearest_neighbour(
        &self,
        cell: Cell,
        heading: Dir,
        distances: &Distances,
        passes: impl Fn(Wall) -> bool,
    ) -> Option<Cell> {
        // the order of preference among equal distances
        [heading, heading.left(), heading.right(), heading.back()]
            .into_iter()
            .filter(|&dir| passes(self.wall(cell, dir)))
            .filter_map(|dir| self.neighbour(cell, dir))
            .filter(|&n| distances.get(n) != UNREACHABLE)
            .min_by_key(|&n| distances.get(n))
    }
}

/// The distance of every cell from a flood fill's targets, in cells.
#[derive(Debug, Clone)]
pub(crate) struct Distances {
    width: u8,
    cells: Vec<u16>,
}

impl Distances {
    /// The distance of `cell`, [`UNREACHABLE`] for a cell no path reaches or outside the maze.
    pub(crate) fn get(&self, cell: Cell) -> u16 {
        self.index(cell)
            .and_then(|i| self.cells.get(i))
            .copied()
            .unwrap_or(UNREACHABLE)
    }

    /// Sets the distance of `cell`; `false` for a cell outside the maze.
    fn set(&mut self, cell: Cell, distance: u16) -> bool {
        let slot = self.index(cell).and_then(|i| self.cells.get_mut(i));
        slot.map(|d| *d = distance).is_some()
    }

    fn index(&self, cell: Cell) -> Option<usize> {
        (cell.col < self.width)
            .then(|| usize::from(cell.row) * usize::from(self.width) + usize::from(cell.col))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const fn cell(col: u8, row: u8) -> Cell {
        Cell { col, row }
    }

    #[test]
    fn a_wall_set_from_one_side_is_seen_from_the_other() {
        let mut map = WallMap::new(4, 4);
        map.set(cell(1, 1), Dir::North, Wall::Open);
        assert_eq!(map.wall(cell(1, 2), Dir::South), Wall::Open);
        assert_eq!(map.wall(cell(0, 0), Dir::West), Wall::Closed, "outer wall");
        map.set(cell(3, 0), Dir::East, Wall::Open);
        assert_eq!(
            map.wall(cell(3, 0), Dir::East),
            Wall::Closed,
            "outer walls stay"
        );
    }

    #[test]
    fn the_flood_counts_cells_around_a_wall() {
        // a 3 by 2 maze with the goal at the south-east corner and a wall seen east of the start
        let mut map = WallMap::new(3, 2);
        assert_eq!(
            map.flood(&[cell(2, 0)]).get(cell(0, 0)),
            2,
            "unseen walls are open"
        );
        map.set(cell(0, 0), Dir::East, Wall::Closed);
        assert_eq!(
            map.flood(&[cell(2, 0)]).get(cell(0, 0)),
            4,
            "round the wall"
        );
        map.set(cell(0, 0), Dir::North, Wall::Closed);
        assert_eq!(map.flood(&[cell(2, 0)]).get(cell(0, 0)), UNREACHABLE);
    }

    #[test]
    fn the_next_cell_goes_straight_on_among_equals() {
        // an open 2 by 2 room: from (0, 0) both (1, 0) and (0, 1) are one cell from (1, 1)
        let mut map = WallMap::new(2, 2);
        for (c, d) in [
            (cell(0, 0), Dir::North),
            (cell(0, 0), Dir::East),
            (cell(1, 0), Dir::North),
            (cell(0, 1), Dir::East),
        ] {
            map.set(c, d, Wall::Open);
        }
        let distances = map.flood(&[cell(1, 1)]);
        assert_eq!(
            map.next_cell(cell(0, 0), Dir::North, &distances),
            Some(cell(0, 1))
        );
        assert_eq!(
            map.next_cell(cell(0, 0), Dir::East, &distances),
            Some(cell(1, 0))
        );
    }
}
