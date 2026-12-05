//! The types a run stores change only as `wire_weaver`'s evolution rules allow (docs/evolution/versions.md): each crate
//! of stored types is on a stable wire line, and its source is compared with its newest snapshot in `api_snapshots/`
//! not newer than its crate version. A change fails unless the crate's wire version is bumped enough for it.
//!
//! The crate version is the release's. After a release bumps it, `WW_API_SAVE=1 cargo test -p mm-tape --test
//! evolution` saves the snapshot of each crate's new version; commit `api_snapshots/` with the release.

use std::path::{Path, PathBuf};

use wire_weaver_evolution::{Check, Outcome};
use ww_api::ww_version::WireVersion;

/// The crates whose types a run stores, each after the crates whose types it names, with the wire version it declares.
fn stored() -> [(PathBuf, WireVersion); 2] {
    let crates = Path::new(env!("CARGO_MANIFEST_DIR")).join("..");
    [
        (crates.join("mm_api"), declared(mm_api::SOURCE_WIRE)),
        (crates.join("mm-core"), declared(mm_core::SOURCE_WIRE)),
    ]
}

/// The wire version `source_bundle!` read from a crate's manifest.
fn declared(wire: Option<WireVersion>) -> WireVersion {
    wire.expect("a crate of stored types declares its wire version")
}

/// Whether the run asks to save the snapshots first.
fn save_asked() -> bool {
    std::env::var_os(wire_weaver_evolution::SAVE_ENV).is_some_and(|v| !v.is_empty() && v != "0")
}

#[test]
fn stored_types_change_only_with_the_wire_bump_they_need() {
    for (dir, version) in stored() {
        if save_asked() {
            for saved in Check::new(&dir)
                .save(false)
                .unwrap_or_else(|e| panic!("{}: {e}", dir.display()))
            {
                println!("{saved}");
            }
        }
        let outcome = Check::new(&dir)
            .strict(true)
            .run()
            .unwrap_or_else(|e| panic!("{}: {e}", dir.display()));
        let Outcome::Compared(compared) = &outcome else {
            panic!("{outcome}\n{:?}", outcome.verdict());
        };
        let report = &compared.report;
        assert_eq!(
            report.new_wire,
            Some(version),
            "{}: SOURCE_WIRE names the manifest's wire version",
            dir.display()
        );
        assert!(
            !version.is_design_line(),
            "{}: stored types are on w1 or later",
            dir.display()
        );
        if let Err(e) = report.check_wire() {
            panic!(
                "{outcome}\n{e}\nBump `wire` in [package.metadata.wire_weaver], and mark \
                 what is new with `#[since]`."
            );
        }
    }
}
