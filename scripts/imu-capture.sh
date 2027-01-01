#!/usr/bin/env bash
# imu-capture.sh — build and flash the raw IMU capture. It drives no motors
# and does not fly.
#
#   scripts/imu-capture.sh tap      how the frame rings when knocked
#   scripts/imu-capture.sh swing    moments of inertia, hung on two strings
#
# PROPS OFF, battery fitted in its flying position: its mass is part of both
# results. Power the board from USB or the battery.
#
# TAP. Hang the frame from a string, or lay it on soft foam. At each
# "hold still, then tap once", knock one point with a screwdriver handle and
# let it ring; about 5 s later it asks for the next. Five taps each on the
# four motor mounts, the four arm middles and the centre plate. Keep the
# order, then:
#     scripts/bench-fit.sh modes <log> M1:5 M2:5 M3:5 M4:5 arm1:5 ... centre:5
#
# SWING. Hang the frame from two thin parallel strings of equal length, one
# on each side of the centre of gravity and equally far from it. Long
# strings (1 m or more) and 0.2-0.4 m between them work well. Measure length
# and separation to the millimetre. At the countdown, twist it about 10 deg
# around the vertical, without pushing it sideways, and let go. It records
# for 60 s. Three swings with each axis vertical: level for yaw, nose up for
# roll, on its side for pitch. Weigh it as hung. Then:
#     scripts/bench-fit.sh inertia <log> --mass 0.812 --length 1.200 --separation 0.300
#
# The log is under logs/imu_<mode>/, from a reader opened in a new terminal
# (scripts/defmt-log.sh). DEFMT_LOG= (set but empty) skips it.

set -euo pipefail

cd "$(dirname "$0")/.."

case "${1:-}" in
  tap | swing) ;;
  *) echo "usage: scripts/imu-capture.sh tap|swing" >&2; exit 2 ;;
esac

export IMU_CAPTURE="$1"
shift
export DEFMT_LOG="${DEFMT_LOG-imu_${IMU_CAPTURE}}"

echo "==> raw IMU capture, ${IMU_CAPTURE}. PROPS OFF. No motor is driven."
echo

FEATURES=imu-capture exec scripts/flash-dfu.sh "$@"
