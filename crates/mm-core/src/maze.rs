//! Micromouse maze representation, ASCII `.maze` & TOML/JSON serialization,
//! procedural solvable competition maze generator, and physical wall geometry.

use serde::{Deserialize, Serialize};
use std::collections::VecDeque;
use std::fs;
use std::path::Path;

pub const WALL_NORTH: u8 = 1 << 0;
pub const WALL_EAST: u8 = 1 << 1;
pub const WALL_SOUTH: u8 = 1 << 2;
pub const WALL_WEST: u8 = 1 << 3;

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

#[derive(Debug, Clone, Serialize, Deserialize)]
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
}

impl Maze {
    /// Create an empty enclosed maze with start cell enclosed on West/South/East (facing North).
    pub fn empty_enclosed(width: u32, height: u32) -> Self {
        let w = width.max(2);
        let h = height.max(2);
        let mut maze = Self {
            name: format!("Custom {}x{}", w, h),
            width: w,
            height: h,
            cell_size_m: 0.18,
            wall_thickness_m: 0.012,
            start: (0, 0),
            goals: Self::default_center_goals(w, h),
            cells: vec![0u8; (w * h) as usize],
        };
        maze.enforce_perimeter();
        // Classic Micromouse rule: start cell (0,0) has wall on East so mouse starts facing North
        if w > 1 {
            maze.set_wall(0, 0, CardinalDir::East, true);
        }
        maze
    }

    pub fn default_center_goals(width: u32, height: u32) -> Vec<(u32, u32)> {
        if width >= 4 && height >= 4 && width % 2 == 0 && height % 2 == 0 {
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

    pub fn has_wall(&self, col: u32, row: u32, dir: CardinalDir) -> bool {
        if col >= self.width || row >= self.height {
            return true;
        }
        (self.cells[self.idx(col, row)] & dir.bit()) != 0
    }

    pub fn set_wall(&mut self, col: u32, row: u32, dir: CardinalDir, present: bool) {
        if col >= self.width || row >= self.height {
            return;
        }
        let i = self.idx(col, row);
        if present {
            self.cells[i] |= dir.bit();
        } else {
            self.cells[i] &= !dir.bit();
        }

        let (dc, dr) = dir.delta();
        let nc = col as i32 + dc;
        let nr = row as i32 + dr;
        if nc >= 0 && nc < self.width as i32 && nr >= 0 && nr < self.height as i32 {
            let ni = self.idx(nc as u32, nr as u32);
            let opp = dir.opposite().bit();
            if present {
                self.cells[ni] |= opp;
            } else {
                self.cells[ni] &= !opp;
            }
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
        let mut prev: Vec<Option<(u32, u32)>> = vec![None; total];
        let mut visited = vec![false; total];
        let mut q = VecDeque::new();

        q.push_back(self.start);
        visited[self.idx(self.start.0, self.start.1)] = true;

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
                let (dc, dr) = dir.delta();
                let nc = c as i32 + dc;
                let nr = r as i32 + dr;
                if nc >= 0 && nc < self.width as i32 && nr >= 0 && nr < self.height as i32 {
                    let (uc, ur) = (nc as u32, nr as u32);
                    let ni = self.idx(uc, ur);
                    if !visited[ni] {
                        visited[ni] = true;
                        prev[ni] = Some((c, r));
                        q.push_back((uc, ur));
                    }
                }
            }
        }

        let mut cur = reached?;
        let mut path = vec![cur];
        while cur != self.start {
            cur = prev[self.idx(cur.0, cur.1)]?;
            path.push(cur);
        }
        path.reverse();
        Some(path)
    }

    /// Generate a deterministic, solvable competition-style Micromouse maze from a seed.
    pub fn generate_solvable(width: u32, height: u32, seed: u64) -> Self {
        let w = width.clamp(4, 64);
        let h = height.clamp(4, 64);
        let mut maze = Self {
            name: format!("Generated {}x{} (#{})", w, h, seed),
            width: w,
            height: h,
            cell_size_m: 0.18,
            wall_thickness_m: 0.012,
            start: (0, 0),
            goals: Self::default_center_goals(w, h),
            cells: vec![WALL_NORTH | WALL_EAST | WALL_SOUTH | WALL_WEST; (w * h) as usize],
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
                let (dc, dr) = d.delta();
                let nc = c as i32 + dc;
                let nr = r as i32 + dr;
                if nc >= 0 && nc < w as i32 && nr >= 0 && nr < h as i32 {
                    let (uc, ur) = (nc as u32, nr as u32);
                    if !visited[maze.idx(uc, ur)] {
                        candidates.push((d, uc, ur));
                    }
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
        if maze.goals.len() == 4 {
            let min_c = maze.goals.iter().map(|g| g.0).min().unwrap();
            let min_r = maze.goals.iter().map(|g| g.1).min().unwrap();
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
                .map_err(|e| format!("Invalid JSON maze: {}", e))?,
            "toml" => {
                toml::from_str::<Self>(&text).map_err(|e| format!("Invalid TOML maze: {}", e))?
            }
            _ => Self::from_ascii(&text, &default_name)?,
        };
        if maze.name.is_empty() {
            maze.name = default_name;
        }
        Ok(maze)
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
        let mut out = String::new();
        out.push_str(&format!("# name: {}\n", self.name));
        out.push_str(&format!(
            "# cell_size_m: {:.4}, wall_thickness_m: {:.4}\n",
            self.cell_size_m, self.wall_thickness_m
        ));

        for r in (0..self.height).rev() {
            // Top wall line of row `r`
            for c in 0..self.width {
                out.push('+');
                if self.has_wall(c, r, CardinalDir::North) {
                    out.push_str("---");
                } else {
                    out.push_str("   ");
                }
            }
            out.push_str("+\n");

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
            out.push('+');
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
        let mut name = fallback_name.to_string();
        let mut cell_size_m = 0.18f32;
        let mut wall_thickness_m = 0.012f32;
        let mut grid_lines: Vec<&str> = Vec::new();

        for line in text.lines() {
            let trimmed_end = line.trim_end_matches(['\r', '\n']);
            let t = trimmed_end.trim_start();
            if let Some(comment) = t.strip_prefix('#') {
                let c = comment.trim();
                if let Some(n) = c.strip_prefix("name:") {
                    name = n.trim().to_string();
                } else if c.contains("cell_size_m:") {
                    for part in c.split(',') {
                        let part = part.trim();
                        if let Some(v) = part.strip_prefix("cell_size_m:") {
                            if let Ok(val) = v.trim().parse::<f32>() {
                                cell_size_m = val;
                            }
                        } else if let Some(v) = part.strip_prefix("wall_thickness_m:") {
                            if let Ok(val) = v.trim().parse::<f32>() {
                                wall_thickness_m = val;
                            }
                        }
                    }
                }
                continue;
            }
            if !t.is_empty() {
                grid_lines.push(trimmed_end);
            }
        }

        if grid_lines.len() < 3 || grid_lines.len() % 2 == 0 {
            return Err(format!(
                "ASCII maze expected 2*H + 1 non-empty lines, got {}",
                grid_lines.len()
            ));
        }

        let height = ((grid_lines.len() - 1) / 2) as u32;
        let top_len = grid_lines[0].len();
        if top_len < 5 || (top_len - 1) % 4 != 0 {
            return Err(format!(
                "ASCII maze top border length {} is not 4*W + 1",
                top_len
            ));
        }
        let width = ((top_len - 1) / 4) as u32;

        let mut maze = Self {
            name,
            width,
            height,
            cell_size_m,
            wall_thickness_m,
            start: (0, 0),
            goals: Vec::new(),
            cells: vec![0u8; (width * height) as usize],
        };

        let mut found_start = false;
        let char_at = |s: &str, byte_idx: usize| -> char {
            s.as_bytes()
                .get(byte_idx)
                .map(|&b| b as char)
                .unwrap_or(' ')
        };

        for r_top in 0..height {
            let row = height - 1 - r_top;
            let north_line = grid_lines[(r_top * 2) as usize];
            let mid_line = grid_lines[(r_top * 2 + 1) as usize];
            let south_line = grid_lines[(r_top * 2 + 2) as usize];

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
                        'G' | 'g' => {
                            if !maze.is_goal(col, row) {
                                maze.goals.push((col, row));
                            }
                        }
                        _ => {}
                    }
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
            .min(self.width as i32 - 1)
            .max(0) as u32;
        let r_min = (center_row - radius_cells).max(0) as u32;
        let r_max = (center_row + radius_cells)
            .min(self.height as i32 - 1)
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

        // Add corner posts (skipping interior post of open 2x2 goal room if no walls touch it)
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

    /// In Micromouse, every grid vertex has a 12mmx12mm post EXCEPT an interior vertex
    /// where all 4 incident wall slots are empty (such as the center of the 2x2 goal).
    pub fn post_exists(&self, post_col: u32, post_row: u32) -> bool {
        if post_col == 0 || post_row == 0 || post_col >= self.width || post_row >= self.height {
            return true;
        }
        // Check the 4 wall edges meeting at (post_col, post_row)
        let n_edge = self.has_wall(post_col - 1, post_row, CardinalDir::East);
        let s_edge = self.has_wall(post_col - 1, post_row - 1, CardinalDir::East);
        let e_edge = self.has_wall(post_col, post_row - 1, CardinalDir::North);
        let w_edge = self.has_wall(post_col - 1, post_row - 1, CardinalDir::North);
        n_edge || s_edge || e_edge || w_edge
    }

    pub fn all_wall_rects(&self) -> Vec<ObstacleRect> {
        self.local_obstacles(
            (self.width / 2) as i32,
            (self.height / 2) as i32,
            self.width.max(self.height) as i32,
        )
    }
}
