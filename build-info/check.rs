//! The check of a `--version` line, shared by the tests of both binaries.

/// Asserts that `stdout` is `NAME VERSION (SHA, commit D Mon YYYY HH:MM UTC)`, SHA and time possibly `unknown`.
pub fn assert_version_line(stdout: &str, name: &str, version: &str) {
    let line = stdout.strip_suffix('\n').expect("one line");
    let rest = line
        .strip_prefix(&format!("{name} {version} ("))
        .and_then(|r| r.strip_suffix(')'))
        .unwrap_or_else(|| panic!("not `{name} {version} (...)`: {line:?}"));
    let (sha, time) = rest
        .split_once(", commit ")
        .unwrap_or_else(|| panic!("no `, commit `: {line:?}"));
    let hex = sha.strip_suffix("-dirty").unwrap_or(sha);
    assert!(
        sha == "unknown" || (hex.len() >= 7 && hex.bytes().all(|b| b.is_ascii_hexdigit())),
        "no SHA: {line:?}"
    );
    // digits as 0, letters as a
    let shape: String = time
        .chars()
        .map(|c| match c {
            '0'..='9' => '0',
            'a'..='z' | 'A'..='Z' => 'a',
            other => other,
        })
        .collect();
    assert!(
        time == "unknown"
            || ["0 aaa 0000 00:00 aaa", "00 aaa 0000 00:00 aaa"].contains(&shape.as_str())
                && time.ends_with(" UTC"),
        "no commit time: {line:?}"
    );
}
