#!/usr/bin/env bash
# bench-fit.sh — work out the result of a bench capture.
#
#   scripts/bench-fit.sh modes <log> [point:count ...]
#   scripts/bench-fit.sh inertia <log> --mass <kg> --length <m> --separation <m>
#   scripts/bench-fit.sh thrust <log> <grams,grams,...>
#
# PLANT=<airframe> compares with another airframe file than deadcat_7in.
# How to take each capture is in scripts/imu-capture.sh and
# scripts/thrust-capture.sh. Motor lag has its own: scripts/plant-fit.sh.

set -euo pipefail

cd "$(dirname "$0")/.."

case "${1:-}" in
  modes | inertia | thrust) TOOL="fit_$1"; shift ;;
  *) sed -n '3,7p' "$0" | sed 's/^# \{0,1\}//' >&2; exit 2 ;;
esac

TRIPLE="$(rustc -vV | sed -n 's/^host: //p')"
if [ -z "$TRIPLE" ]; then
    echo "!! could not read the host triple from rustc -vV" >&2
    exit 2
fi

exec cargo run --release --example "$TOOL" --no-default-features \
    --target "$TRIPLE" -q -- "$@"
