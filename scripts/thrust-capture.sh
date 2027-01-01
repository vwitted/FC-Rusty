#!/usr/bin/env bash
# thrust-capture.sh — build and flash the thrust measurement.
#
#   scripts/thrust-capture.sh
#
# ---------------------------------------------------------------------
# PROPS ON. Four props turn at up to 25 %, with nobody in the loop, and 25 %
# may lift the aircraft. STRAP IT DOWN. Keep clear, wear eye protection, and
# have the battery lead where it can be pulled.
#
# It waits 13 s, then holds 0, 10, 15, 20, 25, 20, 15, 10 and 0 % for 6 s
# each and stops. It stops at once if a motor that should turn no longer
# answers.
# ---------------------------------------------------------------------
#
# Setting up. UPSIDE DOWN is the better way: thrust then presses the
# aircraft onto the scale and the wash goes up, away from it. Clamp the top
# plate to a stand that holds the props at least one prop diameter (18 cm)
# above the scale, and strap the stand to the scale. Leave the props' own
# direction as it is: turn the aircraft over, not the props.
#
# Upright works if it is ballasted to twice the thrust expected (2 kg) and
# high enough that the wash does not reach the platform. If the wash does
# reach it the fit says so: thrust then does not go as speed squared.
#
# Film the scale. Write down its steady reading in each hold, nine in all,
# the stopped ones included. Then:
#     scripts/bench-fit.sh thrust <log> 1210,1480,1725,...
#
# The log is under logs/thrust_capture/ (scripts/defmt-log.sh).

set -euo pipefail

cd "$(dirname "$0")/.."

echo "=============================================================="
echo " THRUST CAPTURE — this build spins PROPS. Strap it down."
echo "=============================================================="
echo

unset PLANT_CAPTURE
export THRUST_CAPTURE=1
export BIDIR=1
export DEFMT_LOG="${DEFMT_LOG-thrust_capture}"

exec scripts/flash-motor-test.sh "$@"
