# `just jobs=N <recipe>` caps build and test parallelism for that run; unset leaves CARGO_BUILD_JOBS and
# NEXTEST_TEST_THREADS as inherited.
jobs := ""
export CARGO_BUILD_JOBS := if jobs != "" { jobs } else { env_var_or_default('CARGO_BUILD_JOBS', num_cpus()) }
export NEXTEST_TEST_THREADS := if jobs != "" { jobs } else { env_var_or_default('NEXTEST_TEST_THREADS', 'num-cpus') }

# List all recipes
default:
    @just --list

# The tests. `just test`: all of them. `just test --changed`: only the crates changed against main and their dependents
# (falls back to all of them where `changedtests` is not installed).
test *flags:
    {{ if flags == "--changed" { "if command -v changedtests >/dev/null; then changedtests run; else " + just_executable() + " test-all; fi" } else { just_executable() + " test-all " + flags } }}

# Every test, then the doctests
test-all *args:
    cargo nextest run --workspace --no-tests=pass {{ args }}
    cargo test --workspace --doc

# spirit_level: rustfmt, Clippy and the other checks in one report; then the stored types' snapshots on main, which
# never change: a release saves a new one (crates/mm-tape/tests/evolution.rs)
lint:
    spl check
    git diff --exit-code --stat --diff-filter=MD "$(git merge-base origin/main HEAD)" -- 'crates/mm_api/api_snapshots/*.ron' 'crates/mm-core/api_snapshots/*.ron'

# Build mmsim and mmsim-gui (deploy profile) and put them on PATH
install:
    cargo build --profile deploy --locked -p mm-cli -p mm-gui
    if command -v binkeep >/dev/null; then binkeep list put gripandgo "{{justfile_directory()}}/deploy/binkeep.toml" && binkeep install gripandgo "{{justfile_directory()}}/target/deploy"; else cargo install --locked --path crates/mm-cli; cargo install --locked --path crates/mm-gui; fi

# Bring this checkout up to main and install: refuses on local changes
deploy:
    test -z "$(git status --porcelain)" || { git status --short; echo "local changes: commit or drop them first"; exit 1; }
    git pull --ff-only
    just install
    mmsim --version
