@echo off

rem test-range-module.cmd - range-module firmware: sensor frames in, link frames out.
rem
rem Boots the range-module ELF, injects TFmini Plus and PTGC-12X frames on
rem USART2/USART3, and decodes the USART1 link frames with
rem renode\checks\range_link.py (independent of range-proto). Needs the
rem range-module ELF staged (scripts\stage-firmware.cmd).
rem
rem Tier: fast.  Included in renode\run-tests.cmd --quick.

call "%~dp0renode-check.cmd" range-module
exit /b %ERRORLEVEL%
