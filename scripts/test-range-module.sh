#!/usr/bin/env bash
# test-range-module.sh — range-module firmware: sensor frames in, link frames out.
#
# Boots the range-module ELF, injects TFmini Plus and PTGC-12X frames on
# USART2/USART3, and decodes the USART1 link frames with
# renode/checks/range_link.py (independent of range-proto). Needs the
# range-module ELF staged (scripts/stage-firmware.sh).
#
# Tier: fast.  Included in renode/run-tests.sh --quick.

exec bash "$(dirname "${BASH_SOURCE[0]}")/renode-check.sh" range-module
