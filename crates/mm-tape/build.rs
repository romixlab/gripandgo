//! The API bundles a recorded run carries: the solver contract's (`mm_api`) and the run records' (`mm-core`'s
//! `record` module), each walked from the source as `ww api save` reads it and embedded with its `ApiHash`.
//!
//! A bundle names the types of other crates by crate, version and signature only. None of them has a snapshot a
//! reader could take its types from, so they go in-line: the crates they come from (`exact_units`, `ww_si`, `mm_api`)
//! are walked from source the same way. A reader then decodes every field of a recorded value from the run alone.

use std::path::{Path, PathBuf};
use std::{env, fs};

/// Rounds of walking the crates a bundle still names without their definitions.
const WALK_ROUNDS_MAX: usize = 8;

fn main() {
    let dir = PathBuf::from(env::var("CARGO_MANIFEST_DIR").expect("set by cargo"));
    let out = PathBuf::from(env::var("OUT_DIR").expect("set by cargo"));
    println!("cargo:rerun-if-changed=Cargo.toml");
    for (dep, name) in [("mm_api", "contract"), ("mm-core", "records")] {
        let bytes = bundle(&dir, dep);
        let hash = ww_self::signature::api_hash(&bytes);
        fs::write(out.join(format!("{name}.bin")), &bytes).expect("writing a bundle");
        fs::write(out.join(format!("{name}_hash.rs")), format!("{hash:?}"))
            .expect("writing its hash");
    }
}

/// The bundle of `dep`, a dependency of the crate at `dir`, with every definition of other crates in-line.
fn bundle(dir: &Path, dep: &str) -> Vec<u8> {
    let dep_dir = walk_dir(dir, dep);
    let mut bundle = load(&dep_dir);
    // the crates whose definitions go in-line: their directories and bundles
    let mut walked: Vec<(PathBuf, ww_self::ApiBundleOwned)> = Vec::new();
    for _ in 0..WALK_ROUNDS_MAX {
        let is_walked = |id: &str| {
            walked
                .iter()
                .any(|(_, b)| b.ext_crates.first().is_some_and(|v| v.crate_id == id))
        };
        let missing: Vec<String> = bundle
            .ext_crates
            .iter()
            .skip(1)
            .map(|v| v.crate_id.clone())
            .filter(|id| !is_walked(id))
            .collect();
        if missing.is_empty() {
            break;
        }
        let mut pending = missing;
        while !pending.is_empty() {
            let before = pending.len();
            pending.retain(|name| {
                // a crate this one or the walked ones depend on: found from the first that has it
                let found = [dir.to_owned(), dep_dir.clone()]
                    .into_iter()
                    .chain(walked.iter().map(|(d, _)| d.clone()))
                    .find_map(|d| wire_weaver_core::dependency_dir(&d, name).ok());
                let Some(from) = found else { return true };
                let b = load(&from);
                walked.push((from, b));
                false
            });
            assert!(
                pending.len() < before,
                "finding {pending:?}, which {dep}'s bundle names"
            );
        }
        inline(&mut bundle, &walked);
    }
    if let Some(left) = inline(&mut bundle, &walked).first() {
        panic!("{dep}'s bundle names a definition left out: {left}");
    }
    ww_self::snapshot::encode(&bundle).unwrap_or_else(|e| panic!("encoding {dep}'s bundle: {e:#}"))
}

/// Put the definitions `walked` holds in-line in `bundle`; those left out.
fn inline(
    bundle: &mut ww_self::ApiBundleOwned,
    walked: &[(PathBuf, ww_self::ApiBundleOwned)],
) -> Vec<ww_self::inline::NotInlined> {
    let resolve = |v: &_| {
        walked
            .iter()
            .map(|(_, b)| b)
            .find(|b| b.ext_crates.first() == Some(v))
    };
    ww_self::inline::inline_skipped(bundle, &resolve)
}

/// The source directory of dependency `dep` of the crate at `dir`, watched for changes.
fn walk_dir(dir: &Path, dep: &str) -> PathBuf {
    let dep_dir = wire_weaver_core::dependency_dir(dir, dep)
        .unwrap_or_else(|e| panic!("finding {dep}: {e:#}"));
    println!("cargo:rerun-if-changed={}", dep_dir.join("src").display());
    dep_dir
}

/// The bundle of the crate at `dir`, walked from its source.
fn load(dir: &Path) -> ww_self::ApiBundleOwned {
    println!("cargo:rerun-if-changed={}", dir.join("src").display());
    wire_weaver_core::load_crate(dir).unwrap_or_else(|e| panic!("walking {}: {e:#}", dir.display()))
}
