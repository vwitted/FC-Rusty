#!/usr/bin/env bash
# blackbox-record.sh — build and flash the flight firmware with the
# blackbox enabled, so the next flight is logged to flash.
#
#   scripts/blackbox-record.sh
#
# This is the ordinary flight firmware plus logging: 200 records a second
# into flash bank 2 (src/flight_log.rs), from the first throttle-up after
# arming until disarm. 71 s in all; it stops when full rather than wrapping.
# It records nothing if bank 2 still holds a log in the older 32-byte
# format, and says so at boot: run the dump build, which reads and erases it.
#
# Read it back afterwards with scripts/blackbox-dump.sh. The log survives
# reflashing, because DFU writes bank 1 and the log lives in bank 2 --
# that is what makes "fly, then flash the dump build" work at all.
#
# BEFORE THE FIRST EVER RECORDING, run scripts/blackbox-dump.sh once. Bank
# 2 has never been erased on a new board, so its contents are undefined:
# if it is not blank, the append-point search finds a bogus offset or
# decides the log is already full, and the flight records nothing. The
# dump build erases as its last act, which leaves the region clean.
#
# Two things to watch in the log once it is running:
#
#   "control loop NNNN Hz measured ... missed N"  -- should stay 0. Flash
#       writes are not expected to cost samples: the driver call used does
#       not mask interrupts, and bank 2 is written while code runs from
#       bank 1. Not yet confirmed on hardware.
#
#   "blackbox: N samples dropped"    -- the staging channel overflowed,
#       meaning flash is not keeping up. The log has holes in it.

set -euo pipefail

cd "$(dirname "$0")/.."

echo "==> flight firmware WITH blackbox logging"
echo "    first time on this board? run scripts/blackbox-dump.sh first,"
echo "    to erase a bank that has never been erased."
echo

FEATURES=blackbox exec scripts/flash-dfu.sh "$@"
