//! The timeline's layout as it is saved between starts: its wire version, then its `wire_weaver` bytes in hex.
//!
//! The layout is `eventfull_view`'s own type, on that crate's wire version. A saved layout is read where it was written
//! on the same line, whatever the revision: a later revision only appends fields with defaults. One of another line is
//! refused, since its bytes would be misread.

use eventfull_view::{LayoutOwned, VERSION, WindowError};
use std::fmt::{self, Display, Formatter};
use ww_api::prelude::{DeserializeShrinkWrapOwned, SerializeShrinkWrapOwned, shrink_wrap};
use ww_api::ww_version::{WireVersion, WireVersionError};

/// The most characters of a saved layout read.
const SAVED_LEN_MAX: usize = 1 << 22;

/// Why a saved layout is not taken.
#[derive(Debug)]
pub(crate) enum Unread {
    /// Longer than any layout saved.
    TooLong,
    /// It does not start with a wire version.
    NoVersion,
    /// The wire version does not parse.
    Version(WireVersionError),
    /// Written on another line than this build reads.
    Line(WireVersion),
    /// The bytes are not hex.
    Hex(hex::FromHexError),
    /// The bytes are no layout.
    Bytes(shrink_wrap::Error),
    /// The view does not take its window.
    Window(WindowError),
}

impl Display for Unread {
    fn fmt(&self, f: &mut Formatter<'_>) -> fmt::Result {
        match self {
            Self::TooLong => f.write_str("it is too long"),
            Self::NoVersion => f.write_str("it names no wire version"),
            Self::Version(e) => write!(f, "{e}"),
            Self::Line(saved) => write!(f, "it was saved on {saved}, this build reads {VERSION}"),
            Self::Hex(e) => write!(f, "it is damaged: {e}"),
            Self::Bytes(e) => write!(f, "it is damaged: {e:?}"),
            Self::Window(e) => write!(f, "its window does not fit: {e}"),
        }
    }
}

/// `layout` as it is saved.
pub(crate) fn write(layout: &LayoutOwned) -> Result<String, shrink_wrap::Error> {
    let bytes = layout.to_ww_bytes_owned()?;
    Ok(format!("{VERSION} {}", hex::encode(bytes)))
}

/// The layout saved as `saved`.
pub(crate) fn read(saved: &str) -> Result<LayoutOwned, Unread> {
    if saved.len() > SAVED_LEN_MAX {
        return Err(Unread::TooLong);
    }
    let (version, bytes) = saved.split_once(' ').ok_or(Unread::NoVersion)?;
    let version: WireVersion = version.parse().map_err(Unread::Version)?;
    if !version.same_line(&VERSION) {
        return Err(Unread::Line(version));
    }
    let bytes = hex::decode(bytes).map_err(Unread::Hex)?;
    LayoutOwned::from_ww_bytes_owned(&bytes).map_err(Unread::Bytes)
}

#[cfg(test)]
mod tests {
    use super::*;
    use eventfull_view::FollowStyle;

    fn layout() -> LayoutOwned {
        let mut layout = LayoutOwned::new("mmsim-gui");
        layout.follow = FollowStyle::Page;
        layout
    }

    #[test]
    fn a_layout_reads_back_on_any_revision_of_its_line() {
        let saved = write(&layout()).unwrap();
        assert_eq!(read(&saved).unwrap(), layout());
        let (_, bytes) = saved.split_once(' ').unwrap();
        let later = format!("{} {bytes}", VERSION.next_revision());
        assert_eq!(read(&later).unwrap(), layout());
    }

    #[test]
    fn another_line_is_refused() {
        let saved = write(&layout()).unwrap();
        let (_, bytes) = saved.split_once(' ').unwrap();
        let older = WireVersion::new(VERSION.line.0 - 1, 0);
        for line in [older, VERSION.next_line()] {
            let other = format!("{line} {bytes}");
            assert!(matches!(read(&other), Err(Unread::Line(v)) if v == line));
        }
    }

    #[test]
    fn damage_is_an_error_and_never_a_panic() {
        let saved = write(&layout()).unwrap();
        for damaged in ["", "nonsense", "w1 00", &format!("{VERSION} zz")] {
            assert!(read(damaged).is_err(), "{damaged:?}");
        }
        let version_len = VERSION.to_string().len() + 1;
        for end in version_len..saved.len() {
            // cut short: refused or read as some layout, never a panic
            read(&saved[..end]).ok();
        }
        assert!(read(&format!("{VERSION} ")).is_err(), "no bytes");
    }
}
