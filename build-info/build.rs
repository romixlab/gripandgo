//! The build script of `mmsim` and `mmsim-gui`, named by `build` in both manifests. Sets `MM_VERSION`, what
//! `--version` prints after the binary's name: `0.2.0 (a1b2c3d-dirty, commit 5 Dec 2026 18:20 UTC)`; and its parts
//! as `GIT_SHA`, `BUILD_TIME` and `GIT_COMMIT_UNIX`, which the GUI's shell reads.
//!
//! The time is the commit's own, not the clock's, so rebuilding a commit changes nothing. SHA and time are
//! `unknown` without git. The watched paths are asked from git, because in a worktree `.git` is a file.

use std::path::Path;
use std::process::Command;

const MONTHS: [&str; 12] = [
    "Jan", "Feb", "Mar", "Apr", "May", "Jun", "Jul", "Aug", "Sep", "Oct", "Nov", "Dec",
];

fn main() {
    watch_git();
    let version = std::env::var("CARGO_PKG_VERSION").expect("cargo sets CARGO_PKG_VERSION");
    let sha = git_sha().unwrap_or_else(|| "unknown".to_owned());
    let secs = commit_secs();
    let time = secs
        .and_then(commit_time)
        .unwrap_or_else(|| "unknown".to_owned());
    println!("cargo:rustc-env=MM_VERSION={version} ({sha}, commit {time})");
    // the same build, as the GUI's shell shows it (`ve_basics::build_info!`)
    println!("cargo:rustc-env=GIT_SHA={sha}");
    println!("cargo:rustc-env=BUILD_TIME={time}");
    if let Some(secs) = secs {
        println!("cargo:rustc-env=GIT_COMMIT_UNIX={secs}");
    }
}

/// Reruns the script on a checkout, a commit or a change of the index.
fn watch_git() {
    let Some(git_dir) = git(&["rev-parse", "--git-dir"]) else {
        return;
    };
    let common_dir = git(&["rev-parse", "--git-common-dir"]).unwrap_or_else(|| git_dir.clone());
    watch_if_there(&format!("{git_dir}/HEAD"));
    watch_if_there(&format!("{git_dir}/index"));
    // a commit on a branch moves the branch's ref, shared by every worktree, and leaves HEAD as it is
    if let Some(branch) = git(&["symbolic-ref", "--quiet", "HEAD"]) {
        watch_if_there(&format!("{common_dir}/{branch}"));
    }
    watch_if_there(&format!("{common_dir}/packed-refs"));
}

/// Cargo takes a watched path that is missing for a change on every build.
fn watch_if_there(path: &str) {
    if Path::new(path).exists() {
        println!("cargo:rerun-if-changed={path}");
    }
}

fn git(args: &[&str]) -> Option<String> {
    let out = Command::new("git").args(args).output().ok()?;
    out.status
        .success()
        .then(|| String::from_utf8_lossy(&out.stdout).trim().to_owned())
}

/// The short SHA of `HEAD`, with `-dirty` when the checkout has local changes.
fn git_sha() -> Option<String> {
    let sha = git(&["rev-parse", "--short", "HEAD"])?;
    // without optional locks `status` leaves the watched index alone
    let changes = git(&["--no-optional-locks", "status", "--porcelain"])?;
    Some(if changes.is_empty() {
        sha
    } else {
        format!("{sha}-dirty")
    })
}

/// The time of the `HEAD` commit in Unix seconds.
fn commit_secs() -> Option<i64> {
    git(&["log", "-1", "--format=%ct"])?.parse().ok()
}

/// The commit time `secs` as `5 Dec 2026 18:20 UTC`.
fn commit_time(secs: i64) -> Option<String> {
    let (days, rest) = (secs.div_euclid(86400), secs.rem_euclid(86400));
    // the civil date from days since 1970-01-01 (Howard Hinnant's algorithm)
    let z = days + 719_468;
    let era = z.div_euclid(146_097);
    let doe = z - era * 146_097;
    let yoe = (doe - doe / 1460 + doe / 36524 - doe / 146_096) / 365;
    let doy = doe - (365 * yoe + yoe / 4 - yoe / 100);
    let mp = (5 * doy + 2) / 153;
    let day = doy - (153 * mp + 2) / 5 + 1;
    let month = if mp < 10 { mp + 3 } else { mp - 9 };
    let year = yoe + era * 400 + i64::from(month <= 2);
    let month = MONTHS.get(usize::try_from(month - 1).ok()?)?;
    Some(format!(
        "{day} {month} {year} {:02}:{:02} UTC",
        rest / 3600,
        rest % 3600 / 60
    ))
}
