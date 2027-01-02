## Unit Tests
 Host unit tests (strips firmware feature so cortex-m isn't pulled in).
# The tests run as a native binary, so they need the host triple, not the
# thumbv7em default from .cargo/config.toml. These wrappers read it from
# `rustc -vV`, so the same command works on Debian and on Windows.
scripts/test-host.sh                    # Debian, or Git Bash on Windows
scripts\test-host.cmd                   # Windows PowerShell / cmd
scripts/test-host.sh persist::record    # filter to one module or test

##Sim Tests
# Simulation examples. Examples are HOST binaries, so they need the host
# triple for the same reason the tests do -- .cargo/config.toml pins
# [build] target = thumbv7em, and without --target you get
# "can't find crate for `std`".
TRIPLE=$(rustc -vV | sed -n 's/^host: //p')
cargo run --release --example sim_mpc_hover --no-default-features --target $TRIPLE
cargo run --release --example sim_sweep    --no-default-features --target $TRIPLE
cargo run --release --example sim_sweep    --no-default-features --target $TRIPLE -- --csv

# sim_sweep runs the full cascade across a grid of sensor degradations
# (gyro noise, bias, vibration, intermittency, motor asymmetry), 8 seeds per
# case, and reports att_rms / att_max / alt_rms / air% / failures. The whole
# sweep is well under a second -- it is the host sim, not the emulator, and
# is the right tool for degradation statistics. See src/sim/degrade.rs.
```

## Choosing the airframe and controllers (sim_sweep, ga_tune)
```
PLANT=deadcat            airframe from src/airframes, by name or prefix
PLANT_MASS, PLANT_THRUST, PLANT_INERTIA, PLANT_ARM, PLANT_TAU, PLANT_WIND
                         change the real aircraft (controllers told too)
MODEL_MASS, MODEL_THRUST change only what the controllers believe
FLAT_MIXER=1             QUAD_X instead of the airframe's own mix matrix
--pid                    angle-P in the attitude slot instead of the MPC
TUNING=<name>            a fitted set from the airframe's file (sim_sweep)
ATTITUDE=mpc|angle-p|tilt    attitude law (sim_sweep; ga_tune takes tilt only)
TILT_GAIN, TILT_YAW_GAIN, TILT_RATE_DPS    (sim_sweep)
INNER=pid|indi           inner loop; ga_tune also takes pid-rotor
ROTOR_TAU_MS=<ms>        rotor-speed loop under either inner loop, 0 is off
INDI_GAIN, INDI_YAW_GAIN, INDI_INTEGRAL, INDI_SYNC_HZ    (sim_sweep)
GA_ROBUST=1              ga_tune: add torque, vibration, telemetry, battery
                         and model-error cases; score chatter and yaw too
GA_DETAIL=1              with GA_EVAL: print every case's score as CSV
```

`flight_log <dump>` (`scripts/flight-log.sh`) reads a blackbox dump.
`fit_modes`, `fit_inertia` and `fit_thrust` (`scripts/bench-fit.sh`) read the
bench captures; see TUNING_DETAILS.md.

`id_compare <tuning>` flies aircraft that differ from their airframe file and
shows what in-flight identification finds, and the effect of using it.

`path_compare <tuning>...` holds a point in wind and flies circles and
figure-eights with the estimators in the loop. TRUTH=1 uses true state.
ROBUST=1 flies aircraft that differ from their file.

`mpc_sweep stages|final` varies the trajectory MPC's settings, or compares
control architectures on seeds kept for that. Results: `sim/MPC_SWEEP.md`.

`inner_compare <tuning>...` flies named sets side by side, then over a grid
of model errors. `sim_eval --airframe <name> --tuning <name>` runs the
estimator scenarios with one.


ga_tune reads PLANT, PLANT_THRUST, PLANT_INERTIA and FLAT_MIXER. A sim-eval
scenario selects with `airframe = "<name>"`.

## Estimator evaluation (sim-eval)
```
cargo sim-eval sim/scenarios/nominal_hover.toml     # one scenario -> one JSON object
cargo sim-eval --suite sim/scenarios --detail       # all scenarios; fault evidence on stderr
cargo sim-eval --compare sim/latest.json new.json --baseline sim/baseline.json
scripts/sim-eval.sh ... / scripts\sim-eval.cmd ...  # same, from bash / PowerShell
```
`setup_fault = true` in a scenario marks an assembly error, such as a reversed
sensor axis. It runs and is shown, but `--compare` does not judge it.

`cargo sim-eval` is an alias (.cargo/config.toml) using `--target host-tuple`,
so it is identical in both shells. The loop (src/sim/est_eval.rs) runs the
firmware estimator wiring end to end -- MEKF, PosKF, gps_accel, IMU front-end
filters -- and closes altitude and position on the estimates. Metric
definitions and the acceptance rule are in examples/sim_eval.rs; results and
history in sim/.
