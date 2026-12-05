//! Maze ids: a generated maze named by its generator, size and seed, such as `g1-16x16-2026`.
//!
//! An id gives the same maze on every machine, so a person can share one or type in a maze that gave trouble. The
//! generator version comes first: a change to how mazes are generated takes a new version, and an id of a version this
//! build does not have is refused rather than read as another maze.

use std::fmt;
use std::num::ParseIntError;
use std::str::FromStr;

use crate::maze::Maze;

/// The generator this build has: [`Maze::generate_solvable`].
pub const GENERATOR: u32 = 1;
/// The fewest cells a side of a generated maze has.
pub const SIDE_MIN: u32 = 4;
/// The most cells a side of a generated maze has.
pub const SIDE_MAX: u32 = 64;

/// A generated maze: the generator version, the size in cells and the seed.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct MazeId {
    generator: u32,
    width: u32,
    height: u32,
    seed: u64,
}

impl MazeId {
    /// The id of the maze this build's generator makes of `width` × `height` cells from `seed`.
    ///
    /// # Errors
    ///
    /// A side outside [`SIDE_MIN`] to [`SIDE_MAX`] cells.
    pub fn new(width: u32, height: u32, seed: u64) -> Result<Self, MazeIdError> {
        Self::from_parts(GENERATOR, width, height, seed)
    }

    /// The id of generator `generator`'s maze of `width` × `height` cells from `seed`, as a tape records it.
    ///
    /// # Errors
    ///
    /// A generator this build does not have, or a side outside [`SIDE_MIN`] to [`SIDE_MAX`] cells.
    pub fn from_parts(
        generator: u32,
        width: u32,
        height: u32,
        seed: u64,
    ) -> Result<Self, MazeIdError> {
        if generator != GENERATOR {
            return Err(MazeIdError::Generator(generator));
        }
        let side = SIDE_MIN..=SIDE_MAX;
        if !side.contains(&width) || !side.contains(&height) {
            return Err(MazeIdError::SizeRange { width, height });
        }
        Ok(Self {
            generator,
            width,
            height,
            seed,
        })
    }

    /// The generator version.
    pub fn generator(self) -> u32 {
        self.generator
    }

    /// Cells from west to east.
    pub fn width(self) -> u32 {
        self.width
    }

    /// Cells from south to north.
    pub fn height(self) -> u32 {
        self.height
    }

    /// The seed the generator starts from.
    pub fn seed(self) -> u64 {
        self.seed
    }

    /// The maze the id names, with the id.
    pub fn maze(self) -> Maze {
        Maze::generate_solvable(self.width, self.height, self.seed)
    }
}

impl fmt::Display for MazeId {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        let Self {
            generator,
            width,
            height,
            seed,
        } = self;
        write!(f, "g{generator}-{width}x{height}-{seed}")
    }
}

impl FromStr for MazeId {
    type Err = MazeIdError;

    /// An id as [`Display`](fmt::Display) writes it, such as `g1-16x16-2026`; space around it and the case of `g` and
    /// `x` do not matter, so a pasted id reads.
    fn from_str(s: &str) -> Result<Self, Self::Err> {
        let s = s.trim().to_ascii_lowercase();
        let mut parts = s.split('-');
        let (Some(generator), Some(size), Some(seed), None) =
            (parts.next(), parts.next(), parts.next(), parts.next())
        else {
            return Err(MazeIdError::Shape(s));
        };
        let generator = generator
            .strip_prefix('g')
            .ok_or_else(|| MazeIdError::Shape(s.clone()))?
            .parse()
            .map_err(|e| MazeIdError::Number {
                part: Part::Generator,
                source: e,
            })?;
        let (width, height) = size
            .split_once('x')
            .ok_or_else(|| MazeIdError::Shape(s.clone()))?;
        let side = |text: &str, part| {
            text.parse()
                .map_err(|e| MazeIdError::Number { part, source: e })
        };
        let width = side(width, Part::Width)?;
        let height = side(height, Part::Height)?;
        let seed = seed.parse().map_err(|e| MazeIdError::Number {
            part: Part::Seed,
            source: e,
        })?;
        Self::from_parts(generator, width, height, seed)
    }
}

/// A part of a maze id.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Part {
    Generator,
    Width,
    Height,
    Seed,
}

impl fmt::Display for Part {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(match self {
            Self::Generator => "the generator version",
            Self::Width => "the width",
            Self::Height => "the height",
            Self::Seed => "the seed",
        })
    }
}

/// Why a maze id is refused.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum MazeIdError {
    /// Not `gN-WxH-SEED`.
    Shape(String),
    /// A part that is no number, or too large.
    Number { part: Part, source: ParseIntError },
    /// A generator this build does not have.
    Generator(u32),
    /// A side outside [`SIDE_MIN`] to [`SIDE_MAX`] cells.
    SizeRange { width: u32, height: u32 },
}

impl fmt::Display for MazeIdError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Shape(s) => write!(f, "'{s}' is not a maze id like g{GENERATOR}-16x16-2026"),
            Self::Number { part, .. } => write!(f, "{part} is not a number that fits"),
            Self::Generator(g) => write!(
                f,
                "generator g{g} is not in this build, which has g{GENERATOR}"
            ),
            Self::SizeRange { width, height } => write!(
                f,
                "a {width}x{height} maze is outside {SIDE_MIN} to {SIDE_MAX} cells a side"
            ),
        }
    }
}

impl std::error::Error for MazeIdError {
    fn source(&self) -> Option<&(dyn std::error::Error + 'static)> {
        match self {
            Self::Number { source, .. } => Some(source),
            _ => None,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn an_id_round_trips_through_its_text() {
        for (w, h, seed) in [(16, 16, 2026), (4, 64, 0), (32, 8, u64::MAX)] {
            let id = MazeId::new(w, h, seed).unwrap();
            let text = id.to_string();
            assert_eq!(text.parse::<MazeId>(), Ok(id), "{text}");
        }
        assert_eq!(
            MazeId::new(16, 16, 2026).unwrap().to_string(),
            "g1-16x16-2026"
        );
        assert_eq!(
            " G1-16X16-2026\n".parse::<MazeId>(),
            MazeId::new(16, 16, 2026),
            "a pasted id"
        );
    }

    #[test]
    fn a_text_that_is_no_id_says_why() {
        let parse = |s: &str| s.parse::<MazeId>().unwrap_err();
        assert!(matches!(parse("16x16-2026"), MazeIdError::Shape(_)));
        assert!(matches!(parse("g1-16x16-2026-7"), MazeIdError::Shape(_)));
        assert!(matches!(parse("x1-16x16-2026"), MazeIdError::Shape(_)));
        assert!(matches!(parse("g1-1616-2026"), MazeIdError::Shape(_)));
    }

    #[test]
    fn a_part_that_does_not_fit_says_which() {
        let parse = |s: &str| s.parse::<MazeId>().unwrap_err();
        assert!(matches!(
            parse("g1-16x16-twenty"),
            MazeIdError::Number {
                part: Part::Seed,
                ..
            }
        ));
        assert!(matches!(
            parse("g1-16xa-1"),
            MazeIdError::Number {
                part: Part::Height,
                ..
            }
        ));
        assert_eq!(parse("g2-16x16-1"), MazeIdError::Generator(2));
        assert_eq!(
            parse("g1-3x16-1"),
            MazeIdError::SizeRange {
                width: 3,
                height: 16
            }
        );
        assert_eq!(
            parse("g1-16x65-1").to_string(),
            "a 16x65 maze is outside 4 to 64 cells a side"
        );
    }

    #[test]
    fn the_same_id_gives_the_same_maze() {
        let id: MazeId = "g1-16x16-2026".parse().unwrap();
        let (a, b) = (id.maze(), id.maze());
        assert_eq!(a, b);
        assert_eq!(a.id, Some(id), "the maze carries its id");
        assert_eq!((a.width, a.height), (16, 16));
        let other = MazeId::new(16, 16, 2027).unwrap().maze();
        assert_ne!(a.cells, other.cells, "another seed, another maze");
    }
}
