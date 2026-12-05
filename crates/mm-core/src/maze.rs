//! Micromouse maze representation, ASCII `.maze` & TOML/JSON serialization,
//! procedural solvable competition maze generator, and physical wall geometry.

use serde::{Deserialize, Serialize};
use std::collections::VecDeque;
use std::fs;
use std::path::Path;

use crate::maze_id::{MazeId, SIDE_MAX, SIDE_MIN};

pub const WALL_NORTH: u8 = 1 << 0;
pub const WALL_EAST: u8 = 1 << 1;
pub const WALL_SOUTH: u8 = 1 << 2;
pub const WALL_WEST: u8 = 1 << 3;

/// Largest maze side, in cells, that a maze file may have: the solver contract carries a side in a `u8`.
pub const MAZE_SIDE_CELLS_MAX: u32 = u8::MAX as u32;

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum CardinalDir {
    North,
    East,
    South,
    West,
}

impl CardinalDir {
    pub fn bit(self) -> u8 {
        match self {
            Self::North => WALL_NORTH,
            Self::East => WALL_EAST,
            Self::South => WALL_SOUTH,
            Self::West => WALL_WEST,
        }
    }

    pub fn opposite(self) -> Self {
        match self {
            Self::North => Self::South,
            Self::East => Self::West,
            Self::South => Self::North,
            Self::West => Self::East,
        }
    }

    pub fn delta(self) -> (i32, i32) {
        match self {
            Self::North => (0, 1),
            Self::East => (1, 0),
            Self::South => (0, -1),
            Self::West => (-1, 0),
        }
    }
}

/// Axis-aligned solid obstacle rectangle in meters (wall segment or corner post).
#[derive(Debug, Clone, Copy, Serialize, Deserialize)]
pub struct ObstacleRect {
    pub min_x: f32,
    pub min_y: f32,
    pub max_x: f32,
    pub max_y: f32,
}

#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct Maze {
    pub name: String,
    pub width: u32,
    pub height: u32,
    pub cell_size_m: f32,
    pub wall_thickness_m: f32,
    pub start: (u32, u32),
    pub goals: Vec<(u32, u32)>,
    /// Row-major `row * width + col` bitmask (`WALL_NORTH | WALL_EAST | WALL_SOUTH | WALL_WEST`).
    pub cells: Vec<u8>,
    /// The posts the maze lacks, as `(col, row)` from 0 at the south-west corner to `(width, height)`; every other
    /// post stands. No wall meets an absent post: [`Self::set_wall`] puts back the posts a new wall needs.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub absent_posts: Vec<(u32, u32)>,
    /// The id of the generated maze this is, which gives it again; none for a maze from a file, or one whose walls
    /// changed since it was generated. A maze file holds no id.
    #[serde(skip)]
    pub id: Option<MazeId>,
}

impl Maze {
    /// Create an empty enclosed maze with start cell enclosed on West/South/East (facing North).
    pub fn empty_enclosed(width: u32, height: u32) -> Self {
        let w = width.max(2);
        let h = height.max(2);
        let mut maze = Self {
            name: format!("Custom {w}x{h}"),
            width: w,
            height: h,
            cell_size_m: 0.18,
            wall_thickness_m: 0.012,
            start: (0, 0),
            goals: Self::default_center_goals(w, h),
            cells: vec![0u8; (w * h) as usize],
            absent_posts: Vec::new(),
            id: None,
        };
        maze.enforce_perimeter();
        // Classic Micromouse rule: start cell (0,0) has wall on East so mouse starts facing North
        if w > 1 {
            maze.set_wall(0, 0, CardinalDir::East, true);
        }
        maze
    }

    pub fn default_center_goals(width: u32, height: u32) -> Vec<(u32, u32)> {
        if width >= 4 && height >= 4 && width.is_multiple_of(2) && height.is_multiple_of(2) {
            let cx = width / 2 - 1;
            let cy = height / 2 - 1;
            vec![(cx, cy), (cx + 1, cy), (cx, cy + 1), (cx + 1, cy + 1)]
        } else {
            vec![(width / 2, height / 2)]
        }
    }

    #[inline]
    pub fn idx(&self, col: u32, row: u32) -> usize {
        (row * self.width + col) as usize
    }

    /// The cell one step from `(col, row)` toward `dir`, if it lies inside the maze.
    pub fn neighbor(&self, col: u32, row: u32, dir: CardinalDir) -> Option<(u32, u32)> {
        let (dc, dr) = dir.delta();
        let nc = col.checked_add_signed(dc)?;
        let nr = row.checked_add_signed(dr)?;
        (nc < self.width && nr < self.height).then_some((nc, nr))
    }

    fn cell_bits_mut(&mut self, col: u32, row: u32) -> Option<&mut u8> {
        if col >= self.width || row >= self.height {
            return None;
        }
        let i = self.idx(col, row);
        self.cells.get_mut(i)
    }

    /// Whether `(col, row)` has a wall toward `dir`; a cell outside the maze is all walls.
    pub fn has_wall(&self, col: u32, row: u32, dir: CardinalDir) -> bool {
        if col >= self.width || row >= self.height {
            return true;
        }
        self.cells
            .get(self.idx(col, row))
            .is_none_or(|&bits| bits & dir.bit() != 0)
    }

    pub fn set_wall(&mut self, col: u32, row: u32, dir: CardinalDir, present: bool) {
        let set_bit = |bits: &mut u8, bit: u8| {
            if present {
                *bits |= bit;
            } else {
                *bits &= !bit;
            }
        };
        let Some(bits) = self.cell_bits_mut(col, row) else {
            return;
        };
        let before = *bits;
        set_bit(bits, dir.bit());
        if *bits != before {
            // another maze than the generated one
            self.id = None;
        }
        if present {
            let ends = Self::wall_ends(col, row, dir);
            self.absent_posts.retain(|post| !ends.contains(post));
        }

        if let Some((nc, nr)) = self.neighbor(col, row, dir)
            && let Some(bits) = self.cell_bits_mut(nc, nr)
        {
            set_bit(bits, dir.opposite().bit());
        }
    }

    pub fn toggle_wall(&mut self, col: u32, row: u32, dir: CardinalDir) {
        // Keep outer boundary intact so the robot cannot leave the arena
        if (col == 0 && dir == CardinalDir::West)
            || (col + 1 == self.width && dir == CardinalDir::East)
            || (row == 0 && dir == CardinalDir::South)
            || (row + 1 == self.height && dir == CardinalDir::North)
        {
            return;
        }
        let cur = self.has_wall(col, row, dir);
        self.set_wall(col, row, dir, !cur);
    }

    pub fn enforce_perimeter(&mut self) {
        for c in 0..self.width {
            self.set_wall(c, 0, CardinalDir::South, true);
            self.set_wall(c, self.height - 1, CardinalDir::North, true);
        }
        for r in 0..self.height {
            self.set_wall(0, r, CardinalDir::West, true);
            self.set_wall(self.width - 1, r, CardinalDir::East, true);
        }
    }

    pub fn is_goal(&self, col: u32, row: u32) -> bool {
        self.goals.iter().any(|&(gc, gr)| gc == col && gr == row)
    }

    pub fn cell_center_m(&self, col: u32, row: u32) -> (f32, f32) {
        (
            (col as f32 + 0.5) * self.cell_size_m,
            (row as f32 + 0.5) * self.cell_size_m,
        )
    }

    pub fn world_to_cell(&self, x_m: f32, y_m: f32) -> (u32, u32) {
        let col = (x_m / self.cell_size_m)
            .floor()
            .clamp(0.0, (self.width - 1) as f32) as u32;
        let row = (y_m / self.cell_size_m)
            .floor()
            .clamp(0.0, (self.height - 1) as f32) as u32;
        (col, row)
    }

    /// Compute shortest path length (in cells) and path coordinates from `start` to nearest `goal`.
    pub fn shortest_path(&self) -> Option<Vec<(u32, u32)>> {
        let total = (self.width * self.height) as usize;
        // For each visited cell, the cell it was reached from; the start points to itself.
        let mut prev: Vec<Option<(u32, u32)>> = vec![None; total];
        let mut q = VecDeque::new();

        *prev.get_mut(self.idx(self.start.0, self.start.1))? = Some(self.start);
        q.push_back(self.start);

        let mut reached = None;
        while let Some((c, r)) = q.pop_front() {
            if self.is_goal(c, r) {
                reached = Some((c, r));
                break;
            }
            for dir in [
                CardinalDir::North,
                CardinalDir::East,
                CardinalDir::South,
                CardinalDir::West,
            ] {
                if self.has_wall(c, r, dir) {
                    continue;
                }
                let Some((uc, ur)) = self.neighbor(c, r, dir) else {
                    continue;
                };
                if let Some(slot @ None) = prev.get_mut(self.idx(uc, ur)) {
                    *slot = Some((c, r));
                    q.push_back((uc, ur));
                }
            }
        }

        let mut cur = reached?;
        let mut path = vec![cur];
        while cur != self.start {
            cur = (*prev.get(self.idx(cur.0, cur.1))?)?;
            path.push(cur);
        }
        path.reverse();
        Some(path)
    }

    /// Generate a deterministic, solvable competition-style Micromouse maze from a seed: the maze of generator g1
    /// ([`MazeId`]), its sides kept within [`SIDE_MIN`] to [`SIDE_MAX`] cells. It is named by its id.
    ///
    /// # Panics
    ///
    /// Never: the sides are kept within the generator's range, so the maze has an id.
    #[expect(
        clippy::indexing_slicing,
        reason = "w and h are clamped to 4..=64, so every in-maze cell index is below visited.len() = w * h, and pick is taken modulo candidates.len()"
    )]
    pub fn generate_solvable(width: u32, height: u32, seed: u64) -> Self {
        let w = width.clamp(SIDE_MIN, SIDE_MAX);
        let h = height.clamp(SIDE_MIN, SIDE_MAX);
        let mut maze = Self {
            name: String::new(),
            width: w,
            height: h,
            cell_size_m: 0.18,
            wall_thickness_m: 0.012,
            start: (0, 0),
            goals: Self::default_center_goals(w, h),
            cells: vec![WALL_NORTH | WALL_EAST | WALL_SOUTH | WALL_WEST; (w * h) as usize],
            absent_posts: Vec::new(),
            id: None,
        };

        // Simple xorshift64* PRNG so generation is deterministic across platforms without extra deps
        let mut rng_state = seed ^ 0x9E37_79B9_7F4A_7C15;
        if rng_state == 0 {
            rng_state = 1;
        }
        let mut next_u64 = || -> u64 {
            rng_state ^= rng_state >> 12;
            rng_state ^= rng_state << 25;
            rng_state ^= rng_state >> 27;
            rng_state.wrapping_mul(0x2545_F491_4F6C_DD1D)
        };

        // Randomized DFS spanning tree starting at (0, 0), forcing first step North from (0, 0)
        let mut visited = vec![false; (w * h) as usize];
        let mut stack = Vec::new();
        visited[maze.idx(0, 0)] = true;
        maze.set_wall(0, 0, CardinalDir::North, false);
        visited[maze.idx(0, 1)] = true;
        stack.push((0u32, 1u32));

        let dirs = [
            CardinalDir::North,
            CardinalDir::East,
            CardinalDir::South,
            CardinalDir::West,
        ];

        while let Some(&(c, r)) = stack.last() {
            let mut candidates = Vec::with_capacity(4);
            for &d in &dirs {
                if let Some((uc, ur)) = maze.neighbor(c, r, d)
                    && !visited[maze.idx(uc, ur)]
                {
                    candidates.push((d, uc, ur));
                }
            }
            if candidates.is_empty() {
                stack.pop();
            } else {
                let pick = (next_u64() as usize) % candidates.len();
                let (d, uc, ur) = candidates[pick];
                maze.set_wall(c, r, d, false);
                visited[maze.idx(uc, ur)] = true;
                stack.push((uc, ur));
            }
        }

        // Open interior of 2x2 center goal room (classic IEEE/APEC Micromouse rule)
        let min_c = maze.goals.iter().map(|g| g.0).min();
        let min_r = maze.goals.iter().map(|g| g.1).min();
        if let (4, Some(min_c), Some(min_r)) = (maze.goals.len(), min_c, min_r) {
            maze.set_wall(min_c, min_r, CardinalDir::East, false);
            maze.set_wall(min_c, min_r, CardinalDir::North, false);
            maze.set_wall(min_c + 1, min_r, CardinalDir::North, false);
            maze.set_wall(min_c, min_r + 1, CardinalDir::East, false);
        }

        // Knock down ~14% of internal walls to create realistic Micromouse loops & multiple routes,
        // while keeping (0,0) East wall closed and avoiding isolated floating posts where possible.
        for r in 0..h {
            for c in 0..w {
                if (c, r) == (0, 0) {
                    continue;
                }
                for d in [CardinalDir::North, CardinalDir::East] {
                    if (c + 1 == w && d == CardinalDir::East)
                        || (r + 1 == h && d == CardinalDir::North)
                    {
                        continue;
                    }
                    if maze.has_wall(c, r, d) && (next_u64() % 100) < 14 {
                        maze.set_wall(c, r, d, false);
                    }
                }
            }
        }

        maze.set_wall(0, 0, CardinalDir::East, true);
        maze.set_wall(0, 0, CardinalDir::North, false);
        maze.enforce_perimeter();
        // named by its id, which gives it again
        let id = MazeId::new(w, h, seed).expect("the sides are clamped to the generator's range");
        maze.name = id.to_string();
        maze.id = Some(id);
        maze
    }

    /// Load a `.maze` / `.txt` ASCII maze or `.toml` / `.json` structured maze file.
    pub fn load_from_path(path: &Path) -> Result<Self, String> {
        let text = fs::read_to_string(path)
            .map_err(|e| format!("Failed to read maze '{}': {}", path.display(), e))?;
        let ext = path
            .extension()
            .and_then(|e| e.to_str())
            .unwrap_or("")
            .to_ascii_lowercase();
        let default_name = path
            .file_stem()
            .and_then(|s| s.to_str())
            .unwrap_or("Maze")
            .replace('_', " ");

        let mut maze = match ext.as_str() {
            "json" => serde_json::from_str::<Self>(&text)
                .map_err(|e| format!("Invalid JSON maze: {e}"))?,
            "toml" => {
                toml::from_str::<Self>(&text).map_err(|e| format!("Invalid TOML maze: {e}"))?
            }
            _ => Self::from_ascii(&text, &default_name)?,
        };
        if maze.name.is_empty() {
            maze.name = default_name;
        }
        maze.validate()
            .map_err(|e| format!("Invalid maze '{}': {e}", path.display()))?;
        Ok(maze)
    }

    /// Check what a maze from outside must hold before it is used: a size within
    /// `1..=MAZE_SIDE_CELLS_MAX` per side, one wall byte per cell, start and goals inside, at most
    /// [`mm_api::GOALS_MAX`] goals, and absent posts inside the maze and clear of walls.
    pub fn validate(&self) -> Result<(), String> {
        let side_ok = |side: u32| (1..=MAZE_SIDE_CELLS_MAX).contains(&side);
        if !side_ok(self.width) || !side_ok(self.height) {
            return Err(format!(
                "size {}x{} is outside 1..={MAZE_SIDE_CELLS_MAX} cells per side",
                self.width, self.height
            ));
        }
        let cells_expected = (self.width * self.height) as usize;
        if self.cells.len() != cells_expected {
            return Err(format!(
                "{} cells for a {}x{} maze, expected {cells_expected}",
                self.cells.len(),
                self.width,
                self.height
            ));
        }
        let inside = |(col, row): (u32, u32)| col < self.width && row < self.height;
        if !inside(self.start) {
            return Err(format!("start {:?} lies outside the maze", self.start));
        }
        if let Some(goal) = self.goals.iter().find(|&&g| !inside(g)) {
            return Err(format!("goal {goal:?} lies outside the maze"));
        }
        if let Some(post) = self
            .absent_posts
            .iter()
            .find(|&&(c, r)| c > self.width || r > self.height || self.post_meets_wall(c, r))
        {
            return Err(format!(
                "absent post {post:?} lies outside the maze or a wall meets it"
            ));
        }
        if self.goals.len() > mm_api::GOALS_MAX {
            return Err(format!(
                "{} goals, more than the {} a solver takes",
                self.goals.len(),
                mm_api::GOALS_MAX
            ));
        }
        Ok(())
    }

    pub fn save_to_path(&self, path: &Path) -> Result<(), String> {
        let ext = path
            .extension()
            .and_then(|e| e.to_str())
            .unwrap_or("maze")
            .to_ascii_lowercase();
        let content = match ext.as_str() {
            "json" => serde_json::to_string_pretty(self).map_err(|e| e.to_string())?,
            "toml" => toml::to_string_pretty(self).map_err(|e| e.to_string())?,
            _ => self.to_ascii(),
        };
        fs::write(path, content).map_err(|e| format!("Failed to write '{}': {}", path.display(), e))
    }

    /// Render classic Micromouse ASCII diagram (`+---+`, `| S |`, `| G |`).
    /// Row `height - 1` is printed at the top (North), Row `0` at the bottom (South).
    pub fn to_ascii(&self) -> String {
        let mut out = format!(
            "# name: {}\n# cell_size_m: {:.4}, wall_thickness_m: {:.4}\n",
            self.name, self.cell_size_m, self.wall_thickness_m
        );

        let post = |c: u32, r: u32| if self.post_exists(c, r) { '+' } else { ' ' };
        for r in (0..self.height).rev() {
            // Top wall line of row `r`
            for c in 0..self.width {
                out.push(post(c, r + 1));
                if self.has_wall(c, r, CardinalDir::North) {
                    out.push_str("---");
                } else {
                    out.push_str("   ");
                }
            }
            out.push(post(self.width, r + 1));
            out.push('\n');

            // Cell interior & West/East wall line of row `r`
            for c in 0..self.width {
                if self.has_wall(c, r, CardinalDir::West) {
                    out.push('|');
                } else {
                    out.push(' ');
                }
                if (c, r) == self.start {
                    out.push_str(" S ");
                } else if self.is_goal(c, r) {
                    out.push_str(" G ");
                } else {
                    out.push_str("   ");
                }
            }
            if self.has_wall(self.width - 1, r, CardinalDir::East) {
                out.push('|');
            } else {
                out.push(' ');
            }
            out.push('\n');
        }

        // Bottom South boundary of row 0
        for c in 0..self.width {
            out.push(post(c, 0));
            if self.has_wall(c, 0, CardinalDir::South) {
                out.push_str("---");
            } else {
                out.push_str("   ");
            }
        }
        out.push_str("+\n");
        out
    }

    /// Parse standard Micromouse ASCII maze (`+---+` / `|   |`).
    pub fn from_ascii(text: &str, fallback_name: &str) -> Result<Self, String> {
        let mut header = AsciiHeader {
            name: fallback_name.to_owned(),
            cell_size_m: 0.18,
            wall_thickness_m: 0.012,
        };
        let mut grid_lines: Vec<&str> = Vec::new();

        for line in text.lines() {
            let trimmed_end = line.trim_end_matches(['\r', '\n']);
            let t = trimmed_end.trim_start();
            if let Some(comment) = t.strip_prefix('#') {
                header.apply_comment(comment.trim());
            } else if !t.is_empty() {
                grid_lines.push(trimmed_end);
            }
        }

        if grid_lines.len() < 3 || grid_lines.len().is_multiple_of(2) {
            return Err(format!(
                "ASCII maze expected 2*H + 1 non-empty lines, got {}",
                grid_lines.len()
            ));
        }

        let height = (grid_lines.len() - 1) / 2;
        let top_len = grid_lines.first().map_or(0, |line| line.len());
        if top_len < 5 || !(top_len - 1).is_multiple_of(4) {
            return Err(format!(
                "ASCII maze top border length {top_len} is not 4*W + 1"
            ));
        }
        let width = (top_len - 1) / 4;
        let side_max = MAZE_SIDE_CELLS_MAX as usize;
        if width > side_max || height > side_max {
            return Err(format!(
                "ASCII maze is {width}x{height} cells, more than {MAZE_SIDE_CELLS_MAX} per side"
            ));
        }
        let (width, height) = (width as u32, height as u32);

        let mut maze = Self {
            name: header.name,
            width,
            height,
            cell_size_m: header.cell_size_m,
            wall_thickness_m: header.wall_thickness_m,
            start: (0, 0),
            goals: Vec::new(),
            cells: vec![0u8; (width * height) as usize],
            absent_posts: Vec::new(),
            id: None,
        };

        let mut found_start = false;
        let char_at = |s: &str, byte_idx: usize| -> char {
            s.as_bytes()
                .get(byte_idx)
                .map(|&b| b as char)
                .unwrap_or(' ')
        };

        // Each row is a wall line, a cell line and the next wall line; rows share wall lines.
        for (row, &[north_line, mid_line, south_line]) in (0..height)
            .rev()
            .zip(grid_lines.array_windows::<3>().step_by(2))
        {
            for col in 0..width {
                let x0 = (col * 4) as usize;
                let n_wall =
                    char_at(north_line, x0 + 1) == '-' || char_at(north_line, x0 + 2) == '-';
                let s_wall =
                    char_at(south_line, x0 + 1) == '-' || char_at(south_line, x0 + 2) == '-';
                let w_wall = char_at(mid_line, x0) == '|';
                let e_wall = char_at(mid_line, x0 + 4) == '|';

                maze.set_wall(col, row, CardinalDir::North, n_wall);
                maze.set_wall(col, row, CardinalDir::South, s_wall);
                maze.set_wall(col, row, CardinalDir::West, w_wall);
                maze.set_wall(col, row, CardinalDir::East, e_wall);

                for k in 1..=3 {
                    match char_at(mid_line, x0 + k) {
                        'S' | 's' => {
                            maze.start = (col, row);
                            found_start = true;
                        }
                        'G' | 'g' if !maze.is_goal(col, row) => {
                            maze.goals.push((col, row));
                        }
                        _ => {}
                    }
                }
            }
        }

        // a post stands where its wall line has `+`, or any mark but a space; one a wall meets stands always
        for (post_row, line) in (0..=height).rev().zip(grid_lines.iter().step_by(2)) {
            for post_col in 0..=width {
                if char_at(line, (post_col * 4) as usize) == ' '
                    && !maze.post_meets_wall(post_col, post_row)
                {
                    maze.absent_posts.push((post_col, post_row));
                }
            }
        }

        if !found_start {
            maze.start = (0, 0);
        }
        if maze.goals.is_empty() {
            maze.goals = Self::default_center_goals(width, height);
        }

        Ok(maze)
    }

    /// Collect all physical wall segments and corner posts in a neighborhood around `(col, row)`
    /// for exact raycasting and rigid-body collision checks.
    pub fn local_obstacles(
        &self,
        center_col: i32,
        center_row: i32,
        radius_cells: i32,
    ) -> Vec<ObstacleRect> {
        let mut rects = Vec::with_capacity(36);
        let cs = self.cell_size_m;
        let ht = 0.5 * self.wall_thickness_m;

        let c_min = (center_col - radius_cells).max(0) as u32;
        let c_max = (center_col + radius_cells)
            .min(saturating_i32(self.width) - 1)
            .max(0) as u32;
        let r_min = (center_row - radius_cells).max(0) as u32;
        let r_max = (center_row + radius_cells)
            .min(saturating_i32(self.height) - 1)
            .max(0) as u32;

        for r in r_min..=r_max {
            let y0 = r as f32 * cs;
            let y1 = (r + 1) as f32 * cs;
            for c in c_min..=c_max {
                let x0 = c as f32 * cs;
                let x1 = (c + 1) as f32 * cs;

                if self.has_wall(c, r, CardinalDir::South) {
                    rects.push(ObstacleRect {
                        min_x: x0 - ht,
                        min_y: y0 - ht,
                        max_x: x1 + ht,
                        max_y: y0 + ht,
                    });
                }
                if r == r_max && self.has_wall(c, r, CardinalDir::North) {
                    rects.push(ObstacleRect {
                        min_x: x0 - ht,
                        min_y: y1 - ht,
                        max_x: x1 + ht,
                        max_y: y1 + ht,
                    });
                }
                if self.has_wall(c, r, CardinalDir::West) {
                    rects.push(ObstacleRect {
                        min_x: x0 - ht,
                        min_y: y0 - ht,
                        max_x: x0 + ht,
                        max_y: y1 + ht,
                    });
                }
                if c == c_max && self.has_wall(c, r, CardinalDir::East) {
                    rects.push(ObstacleRect {
                        min_x: x1 - ht,
                        min_y: y0 - ht,
                        max_x: x1 + ht,
                        max_y: y1 + ht,
                    });
                }
            }
        }

        // the posts that stand
        for pr in r_min..=(r_max + 1) {
            for pc in c_min..=(c_max + 1) {
                if self.post_exists(pc, pr) {
                    let px = pc as f32 * cs;
                    let py = pr as f32 * cs;
                    rects.push(ObstacleRect {
                        min_x: px - ht,
                        min_y: py - ht,
                        max_x: px + ht,
                        max_y: py + ht,
                    });
                }
            }
        }

        rects
    }

    /// The posts at either end of the wall of `(col, row)` toward `dir`.
    fn wall_ends(col: u32, row: u32, dir: CardinalDir) -> [(u32, u32); 2] {
        match dir {
            CardinalDir::North => [(col, row + 1), (col + 1, row + 1)],
            CardinalDir::East => [(col + 1, row), (col + 1, row + 1)],
            CardinalDir::South => [(col, row), (col + 1, row)],
            CardinalDir::West => [(col, row), (col, row + 1)],
        }
    }

    /// Whether the post at `(post_col, post_row)` stands: every post does but those [`Self::absent_posts`] lists.
    pub fn post_exists(&self, post_col: u32, post_row: u32) -> bool {
        !self.absent_posts.contains(&(post_col, post_row))
    }

    /// Whether a wall meets the post at `(post_col, post_row)`; the maze's outer walls meet every post on its edge.
    pub fn post_meets_wall(&self, post_col: u32, post_row: u32) -> bool {
        if post_col == 0 || post_row == 0 || post_col >= self.width || post_row >= self.height {
            return true;
        }
        let (c, r) = (post_col - 1, post_row - 1);
        self.has_wall(c, r, CardinalDir::North)
            || self.has_wall(c, r, CardinalDir::East)
            || self.has_wall(post_col, post_row, CardinalDir::South)
            || self.has_wall(post_col, post_row, CardinalDir::West)
    }

    pub fn all_wall_rects(&self) -> Vec<ObstacleRect> {
        self.local_obstacles(
            saturating_i32(self.width / 2),
            saturating_i32(self.height / 2),
            saturating_i32(self.width.max(self.height)),
        )
    }
}

/// `v` as `i32`, saturating at `i32::MAX`.
pub(crate) fn saturating_i32(v: u32) -> i32 {
    i32::try_from(v).unwrap_or(i32::MAX)
}

/// The settings an ASCII maze carries in its `#` comment lines.
struct AsciiHeader {
    name: String,
    cell_size_m: f32,
    wall_thickness_m: f32,
}

impl AsciiHeader {
    /// Apply one comment line (without its `#`): `name: ...` or `cell_size_m: ..., wall_thickness_m: ...`.
    fn apply_comment(&mut self, c: &str) {
        if let Some(n) = c.strip_prefix("name:") {
            self.name = n.trim().to_owned();
        } else if c.contains("cell_size_m:") {
            for part in c.split(',') {
                let part = part.trim();
                if let Some(v) = part.strip_prefix("cell_size_m:") {
                    if let Ok(val) = v.trim().parse::<f32>() {
                        self.cell_size_m = val;
                    }
                } else if let Some(v) = part.strip_prefix("wall_thickness_m:")
                    && let Ok(val) = v.trim().parse::<f32>()
                {
                    self.wall_thickness_m = val;
                }
            }
        }
    }
}
