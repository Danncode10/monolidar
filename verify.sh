#!/bin/sh
# Everything CI checks. Run before every commit.
set -e
cargo fmt --check
cargo clippy --all-targets -q -- -D warnings
cargo test -q
