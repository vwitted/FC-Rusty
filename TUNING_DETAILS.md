
## Plant calibration and the flight log

If details are required, see TUNING_DETAILS.md
```
# Bench: motor step response -> motor_tau. PROPS ON, AIRCRAFT SECURED --
# the lag being measured is dominated by aerodynamic load, so a props-off
# capture measures the wrong system. Different warning text from the
# ordinary motor test, which wants props OFF.
scripts/plant-capture.sh              # build + flash; PLANT_RUNS=10 by default.
                                      # Opens a defmt reader in a new terminal,
                                      # logging to logs/plant_capture/.
scripts/plant-fit.sh logs/plant_capture/<time>.log   # fit; pools every run
                                      # (scripts\plant-fit.cmd on Windows)

# Flight: log to flash bank 2, survives reflashing (DFU writes bank 1).
scripts/blackbox-dump.sh              # RUN THIS FIRST on a new board: bank 2
                                      # has never been erased and its contents
                                      # are undefined until it has been.
scripts/blackbox-record.sh            # then fly this
scripts/blackbox-dump.sh              # then read it back, and it erases
scripts/flight-log.sh flight.log      # state of the log, and what the flight
                                      # shows of each motor against the airframe
                                      # file; --csv for the decoded records
```

The flight log is 200 records a second from the first throttle-up after
arming, 71 s in all, and survives power-off. Several flights append until it
is full. Its format is `src/flight_log.rs`. To learn about the motors it needs
some brisk movement: stick inputs of 15 deg/s and up, on every axis.
`scripts/flight-log.sh --simulate` makes a log to try the tool on.

The capture repeats `PLANT_RUNS` times (1-50, default 10). Each dump
leaves the ESCs disarmed, so every later run re-arms them behind a 3 s
counted-down zero-throttle stream. After the last run the build stops DShot
output and parks; the ESCs stay disarmed until the board is power-cycled.

The reader is `scripts/defmt-log.sh`: USART6 at 115200 baud through a
USB-UART adapter, auto-detected or set with `SERIAL_DEV`. It runs
`defmt-print -e <elf> serial --path <dev> --baud <baud>`, the command
verified on the bench, so it needs a `defmt-print` with serial support
(`cargo install defmt-print`). Beside each log it keeps a copy of the ELF
it decoded with. `DEFMT_LOG=<subdir>` enables it for any flash script.

First capture: 2026-09-12, `docs/plant-capture-2026-09-12.log`, `motor_tau`
36 ms.

The capture build is selected by `PLANT_CAPTURE=1`, deliberately not
`PROFILE`: `flash-motor-test.sh` has a shell variable of that name for the
cargo profile, and assigning to an already-exported name keeps it
exported, so `PROFILE=1 scripts/flash-motor-test.sh` reached cargo as
`PROFILE=release` and silently turned the capture off.

## Measuring an airframe

What replaces the estimates in `src/airframes/<frame>.rs`. The head of each
script says how to set up.

| Figure | Capture | Result |
|---|---|---|
| `mass` | Weigh it as it will fly, battery fitted | |
| `motor_tau`, `speed_curve` | `plant-capture.sh` (done 2026-09-12) | `plant-fit.sh` |
| `max_thrust` | `thrust-capture.sh`, **props on, strapped down** | `bench-fit.sh thrust` |
| `inertia` | `imu-capture.sh swing`, props off | `bench-fit.sh inertia` |
| Frame resonances | `imu-capture.sh tap`, props off | `bench-fit.sh modes` |
| `pole_pairs` | Count the magnets in a motor bell and halve it | |
| All of it together | `blackbox-record.sh`, a brisk flight | `flight-log.sh` |

Thrust before the flight log: a flight shows thrust over inertia, and not
either alone. With thrust and inertia both measured, the flight log should
give 1.00 throughout; where it does not, one of them is wrong. Change the
matching entry of `sources` to `Measured` with each figure, then run the
tuner again.

Flashing needs `dfu-util` and `lsusb`, so it is a Debian job; only
`plant-fit`, `bench-fit` and `flight-log` have a `.cmd` twin.

---

## MPC solve-time bench

```
scripts/mpc-bench.sh                  # build + flash; no motors driven
```

Times `AttitudeMpc` at prediction horizons 4 to 30, each at iteration caps
5, 10, 20 and 50, with the DWT cycle counter and the flight entry's core
configuration. One line per horizon and cap:

    MPC_BENCH,ph,ch,cap,construct_us,solve_min_us,solve_mean_us,solve_max_us,max_iters,unconverged,solves

Solves that never converge run to the cap, so size the period against the
cap's `solve_max_us`, not a typical solve.

Two more tables follow: `TRAJ_BENCH`, the trajectory MPC at four horizons and
three caps, and `STEP_BENCH`, a whole position step under each law. The
second must stay under 5000 us for the MPC to keep control in flight.

A horizon is usable at a given MPC period only if `solve_max_us` fits inside
it with headroom for the rest of the navigation task. The bench runs with
nothing else active, so flight solves will be slower. Timings read zero in
Renode, which does not model the cycle counter.
