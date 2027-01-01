#!/usr/bin/env bash
# flight-log.sh — read a flight blackbox dump.
#
#   scripts/flight-log.sh flight.log            state of the log, and what the
#                                               flight shows of each motor
#   scripts/flight-log.sh flight.log --csv > flight.csv
#   scripts/flight-log.sh --simulate > sim.log  a simulated dump, to try it
#   PLANT=<airframe> scripts/flight-log.sh ...  the airframe file it flew on
#
# `flight.log` is defmt-print's output from the dump build
# (scripts/blackbox-dump.sh). scripts/plant-fit.sh is for the motor bench.

set -euo pipefail

cd "$(dirname "$0")/.."

TRIPLE="$(rustc -vV | sed -n 's/^host: //p')"
if [ -z "$TRIPLE" ]; then
    echo "!! could not read the host triple from rustc -vV" >&2
    exit 2
fi

exec cargo run --release --example flight_log --no-default-features \
    --target "$TRIPLE" -q -- "$@"
