# FC-Rusty — Project Status

A Rust flight controller targeting the **DAKEFPV H743** (STM32H743VIT6,
Cortex-M7F @ 480 MHz). The north-star is **stable, high-authority
attitude control via MPC**; everything else — estimation, sensors,
arming, comms — exists to feed or protect that loop.

Status is a snapshot, not a log. Update this document whenever a
material hardware or design change lands (see `
d`).

---

## Current Hardware — DAKEFPV H743

### Peripherals

| Peripheral             | Role                              | Status                                        |
|------------------------|-----------------------------------|-----------------------------------------------|
| USART6 TX (PC6)        | defmt logger (115200, T6 pad)     | ✅ verified                                    |
| UART5 RX (PB5)         | CRSF RC receiver (R5, 416666)     | ✅ verified — 6 channels parsing               |
| USART1 (PA9/PA10)      | GPS (NMEA, 9600, T1/R1)           | ✅ verified — 3D fix, home latches             |
| SPI1 + PA4             | ICM-42688P IMU1 (onboard)         | ✅ verified — 8 kHz reads, MEKF fusing         |
| SPI4 + PB1             | ICM-42688P IMU2 (onboard)         | ✅ verified — 8 kHz reads, averaged with IMU1  |
| I2C2 (PB10/PB11)       | SPL06 barometer (onboard)         | ✅ proper driver — 128 Hz, correct calibration              |
| I2C2 (PB10/PB11)       | Magnetometer, external (SDA/SCL pads; SE100 V2 GPS = IST8310 @ 0x0E; older SE100s QMC5883L/HMC5883L; LIS2MDL breakout also supported) | ✅ 2026-09-09: IST8310 reading on the bench, 123/s, 0 errs, values track motion (after `7be18ed` — a 7-byte STAT1+data burst froze the sample; datasheet order of separate reads fixes it). Raw field shows large hard iron (\|B\| 80–110 uT, X ~70–88 in every orientation). NEXT: hard-iron cal on the bench, then north/yaw test for handedness + Orientation (still Identity, unverified). Notes in docs/mag-orientation.txt. |
| PA0/PA1/PA2/PA3 (GPIO) | DShot600 bit-banged, motors M1–M4 | ✅ bidir verified 2026-08-08; all four motors report eRPM since the M4 ESC replacement (plant capture 2026-09-12: telemetry on 99-100% of samples per motor). TIM1 is a pacer only; DMA2_CH2 drives BSRR / samples IDR |
| PD10                   | Status LED (active low)           | ✅ heartbeat blink task                        |
| USB-C                  | DFU flashing                      | ✅ verified — no SWD on this board             |
| UART4 (PD1/PD0)        | DisplayPort / VTX (T4/R4)         | ⚪ not wired                                   |
| USART3                 | ESC telemetry (T3/R3)             | ⚪ not wired                                   |
| UART7 (PE8 TX / PE7 RX) | Rangefinder (T7/R7, 115200): a directly wired PTGC-12X, or the range module (`range-module/`), auto-detected from the frames | 🟡 2026-11-28: driver + task in firmware, host-tested; not wired. 2026-12-10: also decodes range-module link v2 frames (not run: Renode's USART model lacks the idle-line interrupt that `read_until_idle` needs). Queues `RANGE_DATA` (`drivers::range::RangeSample`: source, valid/no-return, slant range, 1σ, receive time, age, seq), fused by `pos_kf_task` into height above ground and baro-error correction (sim/ITERATIONS.md row 24); `PosEstimate.hagl_*` carries the result. `RANGE_GROUND_READING_M` (main.rs) must be set once a mount exists. Module needs its own 3.3 V supply (≤1.5 W) and ENABLE to GND. |
| UART8 (PE1 TX / PE0 RX) | General purpose (T8/R8)          | ⚪ available                                   |
| SPI2 (PB13/14/15) + PB12 | AT7456E OSD (MAX7456-compatible) | ⚪ no driver yet                               |

### Why this board

- **DAKEFPV H743**: STM32H743VIT6 at 480 MHz, 1 MB SRAM, dual onboard
  ICM-42688P (√2 noise reduction), all four motor outputs on a single
  TIM2 (no multi-timer synchronisation problem), USB-C DFU flashing.
  The DShot fix (direct DMAR burst write) carries straight over and
  works cleanly on the H743.

---

## What's Verified on Hardware

(The specifics here are largely validated on older hardware, but the overall functionality has now been implemented and enhanced for the STM32H743).

- **Attitude**: Dual ICM-42688P sensors read at 8 kHz via SPI. MEKF fusing accel (100 Hz update)
  and gyro (8 kHz predict). Gyro bias bounded to 0.3–0.5 dps; innovation
  gate rejects ~0% at rest and ~25% under aggressive motion. Sensor
  frame mapped to NED via `BODY_SIGN=[+1,-1,-1]`.
- **Position**: linear PosKF (pn, pe, pz, vn, ve, vz, plus baro error and
  ground height since 2026-11-28; see estimation.rs) running
  at 100 Hz predict. Baro and GPS fuse as independent measurement
  paths — pilot decides what to fly with via the soft arm gate
  (`baro_ready || gps_home_latched`).
  - **GPS position**: home latches on the first fix with
    `FIX3D && sats ≥ 5 && HDOP < 3.5` (relaxed for Alpha; see backlog).
    Subsequent good fixes fuse as local NED. σ_gps_h = 2 m,
    σ_gps_v = 5 m.
  - **GPS velocity** (NMEA RMC ground speed × course) fuses
    independently of home latching at σ = 0.3 m/s, via the new
    `PosKf::update_gps_velocity(vn, ve)` method. This caps DR
    position drift from O(t²) to O(t) and means PosHold without GPS
    home is best-effort but useful for tens of seconds rather than
    diverging immediately. Below 0.3 m/s ground speed the path
    fuses (0, 0) since RMC course is undefined at low speeds —
    actively damps drift while stationary.
  - **Baro** is *not* fused before arm. On the Disarmed→Armed event
    the `ARM_LATCH` signal makes pos_kf_task latch `p_ref = current
    pressure` and zero the KF's vertical state, so altitude reads
    ~0 at arm. From arm forward baro fuses every sample at σ_baro =
    0.3 m, which dominates GPS altitude over the short term.
  - **Readiness flags**: `altitude_ready` (= `baro_calibrated ||
    home_latched`, gates AltHold and PosHold) and `home_latched`
    (gates GpsRescue / GpsHome / RTH).
  - Outdoor verification 2026-04-20 (under the prior GPS-anchored
    design): clean ready transition, baro 26 reads/s with 0 errors,
    post-home-latch IMU-only drift (~1500 m) corrected in one GPS
    tick. Re-verification of the new pilot-discretion design plus
    velocity fusion is on the post-Alpha checklist.

- **Failsafe descent**: RC loss never auto-disarms. The control loop
  picks one of three failsafe modes based on what's still alive:
  - `GpsRescue` (existing): home_latched → climb to safe alt + RTH
    + auto-land at home.
  - `FailsafeLand` (new): altitude_ready, no home → closed-loop
    descent at 0.7 m/s, level attitude, auto-disarm when
    `altitude_up < 0.3 m`.
  - `FailsafeBlind` (new): no altitude, no home → open-loop throttle
    at 90 % of hover, level attitude. **No auto-disarm** — without
    altitude data there's no safe stop criterion. Descent runs until
    pilot regains RC or battery cuts. Impact-signature disarm is a
    Beta backlog item.

  IMU loss is the only mid-flight auto-disarm path: there's no safe
  recovery from losing attitude.
- **Comms**: CRSF RC (6 channels), GPS (UBX preferred, NMEA fallback), defmt over USART6.
- **Control loop**: Asynchronous dual-loop architecture communicating via lock-free `Watch` channel:
  - **Outer Loop (100 Hz)**: `navigation_task` handles the attitude target (or Attitude MPC), altitude hold, position hold, and RC processing.
  - **Inner Loop (8 kHz)**: `control_loop` executes the rate PID and DShot output, fully synchronized to the MEKF gyro predicts without arbitrary timers.
- **Motor plant**: props-on bench step capture 2026-09-12
  (`docs/plant-capture-2026-09-12.log`) gives a rotor-speed time constant
  of 36 ms, now `Airframe::motor_tau`. Spin-up is 1.27x slower than
  spin-down, and the front pair (M2, M4, about 40 ms) is slower than the
  rear pair (M1, M3, about 31 ms); the mixer assumes identical motors.

---

## What's Next

1. ~~**Flash + outdoor verify `a7feea0`.**~~ Flashed 2026-04-21.
   GPS-latch thresholds relaxed to 5 sats / HDOP < 3.5 for Alpha
   testing. Push once verified.
   Tighten GPS thresholds post Alpha for more reliable prearm (7 sats / HDOP < 2.5)
   **~~Motor bring-up on F722~~**
   ~~blocked, under investigation~~
   Resolved: Record kept for reference as of around 25-04-26:
   Driver or peripheral config is implicated, not the ESCs. Three
   of the four ESCs are proven healthy on TIM2's signal; a fourth
   is unproven. Arm attempts at 29 % thrust did not produce clean
   spin on any motor. Full session observations and hypotheses in
   `docs/motor-bringup-log.md`. Captured
   oscilloscope waveforms and eventually traced malformed bitstream to various embassy issues populating DMAR. We implemented this functionality directly to avoid the issue (src/drivers/dshot_hw.rs) so the ESCs now receive the correct bitstream and the motors spin up on arm.
  
2. **Close the loop on hardware.** Rate-PID-only hover first, then
   enable the MPC outer loop and tune for transfer from sim.

   *(Status Verification: This point remains **TRUE**. While the logic and loop decoupling have been heavily validated in the simulation environments (`sim_gps_rescue`, `sim_hover`), we are still awaiting the delivery of the final target hardware to begin the physical motor bring-up and physical PID tuning.)*

3. **Rate-loop gains and filter cutoffs before first flight.** The
   firmware rate gains (kp 0.020, ki 0.005, kd 0.001, carried over from a
   200 Hz loop) put the sim's rate loop into a saturated 41 Hz limit cycle
   after a 10 dps roll poke, measured at the inner rate with
   `sim_sweep --trace-inner`: PID output averaging 0.44 of its 0.5 limit
   and a motor on a rail for 95% of steps, which drains collective thrust.
   Gust shape is irrelevant; a 200 ms raised cosine gives the same result.

   The loop's own filtering sets the frequency, not the motors: 45 to
   40 Hz across a `motor_tau` range of 20 to 50 ms, against 25 to 50 Hz
   across a gyro cutoff of 60 to 220 Hz and 20 to 78 Hz across a D-term
   filter of 32 to 2 ms. More filtering means more phase lag and larger
   amplitude; 16 ms of D filtering crashes the undegraded case, and
   removing the D filter stops the oscillation entirely. So do the GA
   gains (kp 0.009, kd 0.00015).

   Two caveats. The rate loop runs on filtered gyro in both `main.rs` and
   the harness, so no estimator is in this path and `--estimator` changes
   nothing. And the modelled plant is a 5in default, not this 7in
   airframe. At estimated 7in figures (mass 1.2-1.5 kg, arm 0.19-0.22 m,
   inertia 0.010-0.020 kg·m², thrust 55-70 N) the limit cycle persists at
   41 Hz with a LARGER amplitude, 7.2-10.4 dps against 6.7, and a motor on
   a rail for 88-95% of steps. An earlier note here said inertia above
   0.008 kg·m² removes it; that held only at 5in arm length and thrust,
   which scale loop gain up alongside inertia.

   On the estimated 7in plant the levers that work are the GA gains
   (kp 0.009, kd 0.00015), shortening the D-term filter (2 ms leaves a
   2.2 dps oscillation; off removes it), or raising the gyro cutoff
   (300 Hz drops saturation from 95% to 24%). The gyro filter exists to
   reject vibration, so that last lever trades against noise on real
   hardware. Real mass, inertia, arm length and thrust are still
   unmeasured. Evidence in commits e7f614f, 0e17a9e and 1409259.

4. **Estimator hardening (2026-11-09), sim-only, not yet flown.** `sim-eval`
   (src/sim/est_eval.rs, `cargo sim-eval`) scores the firmware estimator
   wiring in closed loop over 11 fault scenarios. Accepted: skip/coast on
   clipped accel windows; exclude the accel when body-z specific force
   violates the thrust-axis invariant (defmt warning); GPS thrust-axis tilt
   aiding; rate-scaled accel R. Adopted on instruction despite failing the
   rule: accel window mean, GPS-accel tau 0.35 s, MEKF sigma_a 0.3 (+5-10 %
   tilt RMS on a mirrored x/y accel axis). The invariant and the thrust aid act only
   while armed (they assume thrust). Bench-verify the clip flag, the armed
   gate and the invariant warning. Under Renode mekf_task runs only on the
   local overlay with the fixed-value IMU models (item 6).
   GPS staleness (control/modes.rs `GpsFreshness`): after 2.5 s without a
   good fix PosHold degrades to AltHold, GpsHome is withdrawn, and the
   RC-loss ladder takes FailsafeLand instead of GpsRescue; restored after
   3 s of continuous fixes. Host-tested only. Open: gyro-sign faults are unrecoverable because the rate loop shares the
   signal. Full record: sim/REPORT.md, sim/ITERATIONS.md.
   Mirrored x/y accel axis (2026-12-10, iteration 25): `accel_mirror` in
   pos_kf_task fits body x/y specific force against GPS velocity; drag
   gives the response a fixed sign, so a wrong sign held for 2 s logs a
   defmt warning. Warning only: in sim turbulence it false-trips and
   cannot detect, so the estimator never acts on it. Runs only armed,
   with a magnetometer-anchored heading, under 20 deg tilt. Sim (steady
   wind): warns on 18/24 faulted seeds, no healthy trips incl. gusts.
   Not run on hardware or in Renode. Sim now also models turbulence and
   gusts and GPS latency (scenarios `gusts`, `gps_latency`); 0.2 s of
   uncompensated GPS latency roughly doubles tilt RMS.
   Delay-matched GPS compensation (2026-12-10, iteration 27): the GPS
   acceleration is subtracted from the specific force measured one delay
   earlier (gps_accel::DelayedCompensation), the delay being 0.2 s for
   its own estimate's lag plus the receiver latency, which
   gps_latency::LatencyTracker learns in flight from raw body-z specific
   force against the GGA/NAV-PVT altitude (needs climbs and descents,
   ~12 s), adds the measured GGA-to-RMC arrival offset, and stores in the
   config record (v2) on disarm for the next flight. Sim: tilt RMS
   airmode 1.63 -> 0.91 deg, gps_dropout 2.46 -> 1.32, gps_latency
   1.13 -> 0.83 (0.65 with a stored latency). Accepted by the user
   against the acceptance rule: accel_sign_x/y +2.5 %, held-out
   gyro_sign_z divergences 6 -> 8 of 8. Not run on hardware.
   The stored latency is keyed on a receiver signature (protocol, baud,
   solution interval, UBX-SEC-UNIQID chip ID where the receiver answers),
   used at half weight until the in-flight estimate confirms it, and
   dropped if the estimate contradicts it (ITERATIONS 27c).

5. **Interrupt-executor split (2026-11-18). Compiled; not bench-tested.**
   The IMU read, `mekf_task` and `control_loop` run on an
   `InterruptExecutor` (DCMI vector, P6), so the MPC solve in
   `navigation_task` no longer holds them off. The defmt logger queues to
   an 8 KB ring drained by a P15 USART6 interrupt rather than busy-waiting
   inside a critical section. It still blocks when the ring is full, with
   interrupts already masked (panic), and in `defmt::flush()`.
   `tick-hz-8_000` replaces 32_768: the "8 kHz" ticker had been running
   at 6553.6 Hz. Filter cutoffs, the accel-update rate, blackbox decimation
   and the telemetry window move 1.22x toward their design values, and CPU
   load rises by the same factor.
   Corrected 2027-01-01: blackbox flash writes do not mask interrupts. The
   call used, `Flash::blocking_write` in embassy-stm32 0.4.0, goes through
   `write_chunk_unlocked`. Verify on the bench with
   `control loop N Hz measured ... missed M` and `MEKF ... (missed M)`, with
   MPC on and off and while the blackbox records. Record and next stage:
   docs/2026-11-10-interrupt-executor-split.md.
6. **Renode reaches past sensor bring-up (2026-11-18).** On the stock
   platform the flight build parked in `Icm42688::new`: Renode's STM32DMA
   never clears `SxCR.EN` on completion and embassy waits on `EN`. The
   overlay (`renode/platforms/local-overlay.resc`) patches the DMA model
   and promotes SPI1; `renode/platforms/local-imu.resc` adds fixed-value
   ICM-42688-P models on SPI1 and SPI4. Both IMUs initialise, the MEKF
   seeds level, and the control loop starts; the fast-tier check
   `flight-bringup` (scripts/test-flight-bringup.*) asserts it. Timing in
   sim is not representative. Directions: docs/renode-sim-directions.md.

7. **Airframe data and control stack separated (2027-01-01). Host-tested;
   not bench-tested.** Airframe figures moved to `src/airframes/`, each
   marked measured, datasheet or estimated. `main.rs`, `sim/harness.rs` and
   `sim/est_eval.rs` now run one cascade, `control/stack.rs`, in place of
   three copies. Sim plant and controller model are separate `Airframe`
   values. Both committed sim baselines are unchanged.
   Firmware behaviour changes: the mixer is derived from the deadcat
   geometry instead of `QUAD_X` (rear motors carry more collective), and
   hover throttle is derived instead of the literal 0.294, which came from
   the 5in figures. Since item 8 it includes the measured throttle curve
   and is 0.215. **It rests on the 100 N datasheet thrust.** 70 N, which
   the bench speeds suggest, gives 0.268. `FailsafeBlind` commands 90 % of
   hover, so an understated hover makes it fall rather than descend.
   Measure thrust before flight.

8. **Rotor-level sim; the firmware flies INDI (2027-01-01). Host-tested;
   not bench-tested or flown.** `FLIGHT_TUNING` is
   `deadcat_7in::TUNING_INDI`: INDI (`control/indi.rs`) over a rotor-speed
   loop (`control/rotor.rs`), replacing the item 3 PID gains, which lose
   this airframe in every `sim-eval` scenario. `TUNING_GA_V2` is the PID
   alternative. The gyro low-pass moves from 150 to 250 Hz, for the MEKF
   too. The sim models per-motor lag, the measured throttle curve, rotor
   inertia, battery sag, prop wash, rotor-borne vibration, and ESC
   telemetry with delay and loss.
   Comparison: docs/2027-01-01-inner-loop-comparison.md.
   Before flight: (a) `missed` must stay 0 while armed; the `control loop`
   line also reports `step max`, the longest inner-loop step. (b) Check the
   motor pole count: INDI takes rotor speed from eRPM, and 7 pairs is an
   assumption.

9. **Tilt-prioritised attitude law flown in place of the attitude MPC
   (2027-01-01). Host-tested; not bench-tested or flown.**
   `FLIGHT_TUNING` is `deadcat_7in::TUNING_INDI_TILT`
   (`control/attitude.rs`). It runs on the quaternion at the inner rate; the
   100 Hz task only sets the target. In the sim a 20 degree roll takes 0.27 s
   instead of 1.76 s, and a start upside down recovers in 1.3 s with 29 m
   lost. Tilt rate is limited to 120 deg/s because the MEKF's error in hard
   reversals grows with it. The MPC remains an option (`TUNING_INDI`). The
   `mpc_*` timing lines no longer time a solve.

10. **Position control with feedforward flown in place of the position PD
    and altitude PID wherever a position is held (2027-01-01). Host-tested;
    not bench-tested or flown.** Was
    `deadcat_7in::TUNING_INDI_FLAT` (`control/trajectory.rs`). Targets are
    approached at up to 10 m/s, 3 m/s vertically, so a return home no longer
    starts at the tilt limit. Landing and return home complete in the sim
    with true thrust at 70 % of the airframe's figure. AltHold and the
    failsafe descents keep the altitude PID. `TUNING_INDI_TILT` is the
    previous set.
    A force observer (`control/force_observer.rs`) cancels wind and corrects
    the thrust figure in the position modes. It learns only after the
    aircraft has been 1 m up since arming. It does not act in AltHold or
    `FailsafeBlind`.
    The `MEKF` line reports `accel_clip`, accel windows with a full-scale
    sample per second. Near zero is expected; if not, balance props or soften
    the mount.

11. **Attitude estimator in turns (2027-01-01). Host-tested; not
    bench-tested or flown.** The magnetometer corrects heading only
    (`MekfParams::mag_heading_only`). With fresh GPS the accelerometer is
    matched against GPS acceleration over the same interval
    (`gps_accel::MatchedForce`), which also learns the receiver's latency.
    Details: `sim/ITERATIONS.md`, iteration 28. The `MEKF` line reports the
    latency (`gps_lag`).

12. **In-flight identification (2027-01-01). Host-tested; not bench-tested
    or flown. Logging only.** `control/online_id.rs` learns what each motor
    does, and its lag, from brisk manoeuvres. The `ID x airframe` line, once a
    second while armed and once there is evidence, gives multiples of the
    airframe file's figures; beyond 30 % it warns. `Tuning::live_id` would let
    INDI use them, within 30 % and at 5 % per second. It stays off until the
    logged figures have been checked over ordinary flights and the user
    agrees. Results: docs/2027-01-01-inner-loop-comparison.md.

13. **Blackbox format 2 (2027-01-01). Host-tested; not run on hardware.**
    64-byte records (`src/flight_log.rs`) at 200 Hz, 71 s, from the first
    throttle-up. They hold INDI's filtered rate and thrust in place of raw
    gyro, which folded vibration into the log, and add acceleration,
    attitude, velocity, rate setpoint and status. `scripts/flight-log.sh`
    reads a dump and compares the motors with the airframe file. A bank
    still holding the 32-byte format is not written to until the dump build
    has read and erased it.

14. **Bench captures for the airframe file (2027-01-01). Host-tested on
    made-up dumps; not run on hardware.** `scripts/imu-capture.sh tap` and
    `swing` record the raw IMUs for frame resonances and moments of inertia,
    and drive no motors. `scripts/thrust-capture.sh` holds four throttles up
    to the existing 25 % ceiling, props on, against a scale.
    `scripts/bench-fit.sh` works out each result. What to measure, in order:
    TUNING_DETAILS.md.

15. **Position control by LQR (2027-01-02). Host-tested; not bench-tested or
    flown.** `FLIGHT_TUNING` is `deadcat_7in::TUNING_INDI_LQR`: item 10 with
    an LQR gain on position, velocity and acceleration for its feedback. The
    same on ordinary flights and a third better at the tilt limit, over 54
    model errors. `TUNING_INDI_FLAT` is the previous set.
16. **Trajectory MPC as an option (2027-01-01). Host-tested; not selected.**
    `control/traj_mpc.rs`: tilt and thrust limits over the next second, with
    the feedback law taking over from a late or unusable plan. It helps only
    at the tilt limit, which no flight mode reaches. `scripts/mpc-bench.sh`
    times it on the board; not yet run. In flight a position step over 5 ms
    makes it step aside for a second. Compared with the LQR and not chosen:
    `sim/MPC_SWEEP.md`. Results: docs/2027-01-01-inner-loop-comparison.md.

## ****Alpha Complete 03-05-2026****

### post-Alpha tweaks

> **Branch note (`dakefpv-h743-post-alpha`, 2026-06-05):** this branch
> ports the post-Alpha work that was developed on `geprc-taker-h743`
> back onto the DAKEFPV H743 (the GEPRC TAKER board stopped responding
> on the bench). Integrated here so far, all building clean with
> 125/125 host tests: the `RawImu` public-orientation refactor, the
> 2nd-order Butterworth IMU LPF, LIS2MDL → MEKF yaw fusion, the
> per-fuse GPS log, the baro-only arming deadlock fix, and the PosKF
> pre-arm fusion + HDOP-only home latch + arm-reorigin rewrite. Plus
> the BF-style bidir DShot driver retargeted to TIM2 (see below).

- [ ] GPS thresholds tightened to 7 sats / HDOP < 2.0
- [x] Re-enable arming on baro only, but if GPS fix is available set home co-ords. Implemented 2026-05-08: arming gate is now soft (`baro_ready || gps_home_latched`); baro p_ref latches on the Disarmed→Armed transition via `ARM_LATCH` signal; `PosEstimate` exposes split `altitude_ready` / `home_latched` flags. `arming::ArmingStateMachine.require_gps` renamed to `require_altitude_ref`.
- [x] GPS home latch + pre-arm fusion overhaul (ported 2026-06-05, orig. 2026-05-15): HDOP-only per-fix gate (`sats >= 4 && hdop < 2.5`, 3-streak to latch), per-fix HDOP-scaled `update_gps_scaled`, always-fusing baro with a provisional `p_ref` seeded from the first sample, and arm-time frame re-origin that zeroes the KF and re-anchors p_ref + home.
- [x] Assign CRSF channels for user-initiated GPS Rescue, pos-hold and alt-hold functionality. (Implemented: CH5 for mode, CH6 for RTH trigger)
- [x] Land switch and height-above-ground landing (2026-11-28). Channel map as of this date, 1-based (code indices in brackets): ch5 [4] arm, ch6 [5] mode Acro/AltHold/PosHold, ch7 [6] GPS home, ch8 [7] calibration, ch9 [8] **Land** (new; outranks GPS home, below the failsafe ladder). Land, GPS-home auto-land and FailsafeLand share `landing_rate` / `landing_complete` in `control/modes.rs`: with a valid `PosEstimate.hagl_*` they slow to 0.3 m/s below 3 m and disarm on touchdown (height < 0.3 m, |vz| < 0.2 m/s, thrust < 80 % hover, for 0.5 s); without it they keep the altitude-above-arm-point floor. AltHold/PosHold soft floor caps stick descent at max(0.3, 0.5 x hagl) m/s while hagl is valid. Unit-tested only: no sim has ground contact. Inactive until a rangefinder that sees the final metres (the PTGC-12X's minimum is 5 m) is fitted and `RANGE_GROUND_READING_M` is set.
- [x] RC-loss failsafe with GPS no longer hovers indefinitely (2026-11-28). `GpsRescue` levels, holds position for `RESCUE_HOLD_S` (5 s) in case the link returns, then flies the GPS-home sequence (climb to `RESCUE_ALT_M`, return, loiter `RESCUE_LAND_TIMEOUT_S`, land with the shared touchdown logic); the navigation is the same `navigate_home` function GpsHome uses. No home or stale GPS still selects FailsafeLand / FailsafeBlind; RC recovery at any stage returns control to the pilot.
- [x] Range module firmware and shared protocol crate (2026-12-10). The repo is a Cargo workspace; the FC stays the root package, so root commands are unchanged. `range-proto/` (no_std) holds the PTGC-12X parser (moved from `src/drivers/`, re-exported there), a TFmini Plus parser with per-reading 1σ from the manual's strength/frame-rate fit, and the 16-byte module->FC link frame (sync A5 5A, version, source id, status, seq, range mm, σ mm, age ms, CRC-8/DVB-S2). `range-module/` is the firmware for a WeAct Studio STM32H743VIT6 core board: TFmini Plus on USART2 (PA2/PA3), PTGC-12X on USART3 (PB10/PB11), link to the FC on USART1 (PA9 TX), HSI-derived 480 MHz, RTT logging over SWD. Intended flashing: `cargo run --release -p range-module` (probe-rs) through an external ST-LINK on the board's SWD header; not yet tried. Verified in Renode only (`range-module` check); not run on the board.
- [x] Sensor-agnostic range fusion and per-decision landing gates (2026-12-10). The module owns sensor knowledge: range windows (PTGC 5-1200 m, TFmini 0.1-12 m), 1σ covering accuracy, repeatability and resolution; link v2 sends valid readings only, each once, plus a 200 ms per-sensor health frame. The FC fuses every reading by its σ and age (`RANGE_DATA` is now a 16-deep queue drained each tick) and never branches on source, except per-sensor mounting (`range_ground_reading_m`, all 0 until a mount exists). `PosEstimate.hagl_valid` became `hagl_fresh` (fused within 1 s); decisions gate on `hagl_sigma_m` via `hagl_within`: touchdown ≤ 0.1 m (`LAND_TOUCHDOWN_MAX_SIGMA_M`), final slow-down and soft floor ≤ 0.3 m (`LAND_SLOW_MAX_SIGMA_M`). Sim (`tfmini_low_step`): TFmini-class HAGL σ ≤ 0.031 m, touchdown gate open throughout; PTGC-class σ up to 0.38 m, never open.
- [~] **ESC Bidirectional DShot.** Driver implemented: BF-style
      per-channel CC DMA on TIM2, bidir polarity + input-capture RX +
      GCR/CRC/eRPM decode (`dshot_hw.rs` + `dshot_frame.rs` +
      `dshot_telemetry.rs`). Includes the CCR-reset + EGR.UG fix for
      the residual-capture glitch on the first post-RX TX cell.
      **Unverified on hardware** — needs a working board to confirm
      the ESC decodes our frames and that `DShot RX` logs non-zero
      eRPM. `uf-dshot` dependency fully removed.
- [x] **Motor-test bench firmware** (`--features motor-test`, 2026-06-21):
      a fully decoupled DShot bench driver for verifying the bidir work
      above — no arming, RC, PID, or flight stack, just the DShot driver.
      Per-motor throttle, bidir, and loop-freq are set at build time
      (`M1_PCT`..`M4_PCT`, `BIDIR`, `LOOP_KHZ` 2–8 kHz), clamped to 25%,
      with a 5 s props-off countdown. e.g.
      `M1_PCT=6 cargo build --release --features motor-test`. Config parse
      is host-tested; the run loop is bench-verified. Spec + plan in
      `docs/superpowers/{specs,plans}/2026-06-21-dshot-motor-test*`. This is
      the clean path to test motor spin-up, superseding the throttle hacks
      noted below.
      **Bench session 2026-07-25 — motors spin at commanded throttle.**
      Three fixes out of that session: (1) `run()` now streams zero-throttle
      MotorStop frames for 3 s after the countdown so ESCs arm (they lock
      out on a nonzero first frame — this was why nothing spun); (2) unset
      `Mx_PCT` now defaults to 5% instead of 0% so a bare motor-test flash
      actually spins motors (explicit `Mx_PCT=0` still stops; **props-off is
      now load-bearing on every motor-test flash**); (3) recognised env vars
      with unparseable values (`BIDIR=false`, `M1_PCT=ten`) are a *compile
      error* via `const` asserts — unset still defaults, so stray env junk
      stays harmless. Misspelt var *names* remain undetectable; the startup
      banner printing the resolved config is the safety net for those.
      `scripts/flash-motor-test.sh` added (DFU flash of the motor-test
      build; env vars must be passed to the script since it rebuilds).
      Open bench observation: rare intermittent single-motor spin while
      receiving MotorStop — possible signal-integrity/decode issue, parked.
- [x] **SPL06 baro fixed on bench** (2026-07-25): two stacked bugs.
      (1) The calibration block was read from 0x18 on a wrong "SPL06
      differs from DPS310" comment; it is 0x10..=0x21, same as DPS310
      (Betaflight/iNav agree) — wrong registers parsed as coefficients
      gave P≈647 kPa / T≈-168 °C. Now reads 0x10; bench shows sane cal,
      P≈99.6 kPa at 1 atm. (2) Debug trap: with `DEFMT_LOG=trace`,
      embassy's per-byte I2C trace logging inflates the 18-byte cal
      read past the deliberate 5 ms bus timeout (`BARO_TIMEOUT_MS`) —
      init fails every attempt at ~3 bytes. Trace-level logging and the
      baro bus timeout are incompatible; use `info` for baro work.
      `Spl06Error::I2c` now carries the underlying embassy error kind
      (Timeout vs Nack) so this is diagnosable from the log next time.
- [~] **Persist flash config store** (`src/persist/`, 2026-06-22):
      first non-volatile storage in the repo — a versioned, CRC-checked
      32-byte record in the last 128 KB flash sector (bank 2, `0x081E0000`,
      reserved in `memory.x`; `FLASH` shrunk to 1920K). Pure `record`
      module (host-tested: CRC, encode/decode, version/magic/CRC/blank
      rejection) + firmware `flash` wrapper (`read`/`write`, disarmed-only,
      erase-then-write one record). Boot reads it into an uncalibrated
      default; an uncalibrated board behaves exactly as before. This is
      **sub-project A** — the foundation for the magnetometer-calibration /
      yaw fix (sub-project B). Spec + plan in
      `docs/superpowers/{specs,plans}/2026-06-22-persist-flash-config*`.
      Code committed; **bench round-trip not yet verified** (a `[~]`, not a
      `[x]`): build with `--features persist-selftest`, flash, and confirm
      the marker survives a power cycle on the USART6 console.
- [ ] revert throttle changes implemented for bench motor testing (posssibly this is done by adding a stick scaling factor in the mixer)

### Items for Beta build

- **Impact-signature disarm.** Currently `FailsafeBlind` (RC lost,
  no altitude reference) has no auto-disarm — the descent runs
  until pilot recovery or battery cut. With ICM accel data we can
  detect a hard-landing impulse (peak accel magnitude ≫ 1 g for
  short duration) and disarm on that signature. Bonus feature:
  generalise to a non-failsafe "crash detected → cut motors" gate
  for any flight mode, which would save props on a botched landing.
  - Design: rolling-window peak detection on body-frame accel
    magnitude, threshold ≈ 4–5 g for ≥10 ms. Disable while throttle
    is high (avoid thrust-axis noise during aggressive manoeuvres).
  - **Schedule: with ICM telemetry features in Beta.**

- **Accel bias estimation in PosKF.** The 6-state filter predicts
  kinematics from raw body specific force with no accel-bias state.
  Outdoor testing showed ~0.4 m/s/s drift between GPS fixes. Benign
  while GPS σ=2 m dominates, but will degrade GPS-rescue accuracy and
  any loiter/precision features.
  - Design: extend to 9-state (pn pe pz vn ve vz bax bay baz), subtract
    estimated bias from predict, random-walk process noise with τ ≈
    hundreds of seconds.
  - **Schedule: before any precision autonomous feature.**

- **Bidirectional DShot + eRPM into the MPC.** Measured eRPM from the
  ESCs closes the loop on real motor behaviour, with several payoff layers:
  1. **RPM-based notch filter** on the gyro signal — removes motor/prop
     resonances that currently pass through to the attitude estimate.
  2. **Adaptive thrust mapping** — runtime DShot→RPM→thrust lookup
     linearises the actuator response and directly improves MPC accuracy.
     The MPC's B matrix currently uses a fixed model; substituting
     measured data makes it adaptive.
  3. **Motor failure detection** — diverging RPM from commanded value
     detected in real time; MPC's constraint handling makes mixer
     reconfiguration theoretically possible.
  USART3 (ESC telemetry pad) is free; needs wiring and a bidirectional
  DShot + telemetry-decode driver.

- **Magnetometer calibration + true-north yaw.** (mag was already fused
  in the MEKF since 2026-05-13; the `ImuData.mag` slot is log-only.)
  Sub-project B, 2026-06-23, `[~]` bench-pending:
  - `control/mag_cal.rs` — `MagCalibrator`: online least-squares **sphere
    fit** for the hard-iron offset + **bin-coverage** completion (24 bins =
    8 azimuth × 3 elevation, not a fixed timer). Host-tested.
  - MEKF (`attitude_mekf.rs`): `set_hard_iron` (subtract offset before
    fusion — the offset was leaking into yaw), `anchor_heading` (tilt-
    compensated magnetic heading + declination → true-north reference),
    `update_yaw_reference` (GPS course-over-ground as a scalar yaw update).
  - Orchestration (`main.rs`): **AUX4** (channel index 7), disarmed-only
    spin-cal; result persisted via sub-project A; COG fused only when
    `groundspeed > 2 m/s` AND forward-stick (a quad's COG = heading only in
    forward flight). Declination is a compile-time `const DECLINATION_DEG`
    (default 0.3°). Soft-iron deliberately out of scope (hard-iron only).
  - Spec + plan in `docs/superpowers/{specs,plans}/2026-06-22-mag-cal-yaw-fix*`.
  - **LED feedback** (`control/cal_led.rs`, 2026-06-23): the onboard LED
    (PD10) signals the cal lifecycle for no-laptop field use —
    accelerating blink (duty → near-solid) while calibrating, **blackout**
    held at coverage-complete until you hold level, triple-burst on anchor,
    and a held 5 s/5 s slow-flash on a degenerate fit until you revert
    AUX4. Pure pattern fn host-tested; `mekf_task` publishes the phase, the
    reworked `blink_task` renders it. Spec + plan in
    `docs/superpowers/{specs,plans}/2026-06-23-cal-led-feedback*`. CRSF
    FC→TX telemetry (the richer status channel) is banked under Post-Alpha
    Directions.
  - **Not yet bench-verified:** spin-cal coverage/anchor, COG convergence
    (and the forward-stick sign), uncalibrated regression, LED patterns.

- ~~**SPL06 barometer driver.**~~ Done. `drivers/baro.rs` now has a
  proper `Spl06` struct reading calibration from the correct register
  start (0x18, not the DPS310's 0x10). Running at 128 Hz / 1× OSR;
  baro task ticks at 125 Hz. DPS310 code retained for reference.

- **Position hold.** `control/position.rs` is written and unit-tested but
  not yet wired into the control loop. Gates on reliable baro + GPS
  fusion and sufficient PID tuning in flight.

- **ISM6HG256X breakout (Beta).** STMicro 6-axis IMU (LGA-14) — driver
  `drivers/ism6hg256x.rs` is written, compiles, and is intentionally
  unreferenced from `main.rs` until the breakout is built and wired.
  Configured for ±16 g / ±4000 dps / 7.68 kHz ODR / high-perf mode,
  push-pull pulsed DRDY on INT1 — same control-loop shape as the
  ICM-42688P so it can substitute or supplement. ±4000 dps (vs the
  ICM's ±2000 max) chosen because the gyro is already noise-floor-
  limited at ±2000, so the wider FS is strictly more saturation
  headroom for crash/recovery scenarios. Fancy features (high-g 256 g
  channel, FSM, MLC, SFLP, OIS, EIS, sensor hub, FIFO) deliberately
  left out.
  - **Bring-up gotchas** (worth re-reading before flashing):
    - Output registers are **little-endian** (L then H) — opposite of
      the ICM-42688P's big-endian. Don't blindly cross-reference
      decoding logic between the two drivers.
    - `WHO_AM_I` returns `0x73` (vs `0x47` on the ICM); the init path
      will hard-fail with `WhoAmIMismatch` if the wrong driver is
      pointed at the wrong chip.
    - `Orientation` parameter must match how the breakout is soldered
      into the airframe — `Identity` is the safe default for bench work
      but won't be right in flight.
    - Temperature uses the standard ST formula `raw/256 + 25` (1 LSB =
      1/256 °C). Diagnostic only, not on the control path.
    - Chip max ODR is 7.68 kHz (not 8 kHz like the ICM); decimation
      math in any task that fuses both must account for that.
    - Gyro LSB is 140 mdps (not 70 mdps as at ±2000 dps); any code
      cross-checking against ICM samples needs to scale, not compare
      raw counts.

- **LIS2MDL magnetometer breakout (Beta).** STMicro 3-axis mag (LGA-12)
  — driver `drivers/lis2mdl.rs` is written, compiles, and is
  intentionally unreferenced from `main.rs` until the breakout
  arrives. I2C-only path (fixed addr `0x1E`); intended to share the
  same I2C peripheral as the SPL06 baro. Configured for 100 Hz
  continuous mode in high-resolution power mode with COMP_TEMP_EN,
  OFF_CANC, BDU and the digital LPF (BW = 25 Hz) all on. WHO_AM_I =
  `0x40`; output registers are **little-endian**. Sensitivity is
  1.5 mgauss/LSB (`SENS_UT_PER_LSB = 0.15`) — diagnostic temperature
  is the internal die sensor at 8 LSB/°C with no documented zero
  offset. No interrupt pin wired; `data_ready()` polls
  `STATUS_REG.Zyxda`. Hard-iron calibration / world-frame heading
  fusion is still a separate post-Alpha task — see
  "Magnetometer calibration" in the backlog above.

---

## Implemented Modules

All host-tested (`cargo test --lib --no-default-features --target x86_64-unknown-linux-gnu`).

| Module           | File                     | Description                                                   |
|------------------|--------------------------|---------------------------------------------------------------|
| Control stack    | `control/stack.rs`       | Slots (attitude, inner), `Tuning`, and the one cascade firmware and sims share |
| INDI             | `control/indi.rs`, `allocation.rs`, `sync_filter.rs` | Angular-acceleration loop, constrained allocation, matched filters. Flown |
| Rotor speed      | `control/rotor.rs`       | Speed from eRPM or model; optional speed loop |
| Airframes        | `airframe.rs`, `airframes/` | Physical figures with their sources; mixer and hover throttle derived |
| Rate PID         | `control/pid.rs`         | 3-axis, derivative-on-measurement, D-term LPF, anti-windup   |
| Attitude law     | `control/attitude.rs`    | Tilt before heading, quaternion, inner rate. Flown |
| Attitude MPC     | `control/mpc.rs`         | 6-state roll/pitch/yaw+rates, tinympc ADMM, 100 Hz. Option, not selected |
| Altitude hold    | `control/altitude.rs`    | PID + hover feedforward, anti-windup, gated on PosKF.ready   |
| Position PD      | `control/position.rs`    | Horizontal hold, world→body rotation, tilt-limited. Option, not selected |
| Identification   | `control/online_id.rs`   | Motor effect and lag from flight, as multiples of the airframe file. Logged; live use off |
| Trajectory MPC   | `control/traj_mpc.rs`    | 9-state, tilt cone, 1 s ahead; and its LQR gain alone. The gain is selected, the MPC is not |
| Force observer   | `control/force_observer.rs` | Wind, and the error of the thrust figure, from accelerometer and rotor speed. Flown in the position modes |
| Trajectory       | `control/trajectory.rs`  | Smooth reference and flatness map, three axes. Flown in the position modes |
| Quad-X mixer     | `control/mixer.rs`       | Airmode + no-airmode paths, phantom-thrust prevention         |
| Arming FSM       | `control/arming.rs`      | Pre-arm (thr/lvl/imu/rc/altitude_ref), soft baro-or-GPS gate, failsafe-on-RC-loss (never disarms; control loop chooses descent), IMU-loss-only auto-disarm |
| PosKF            | `estimation.rs`          | 8-state linear KF (p, v, baro error, ground height); GPS position + GPS velocity + baro + rangefinder + IMU predict |
| MEKF             | `attitude_mekf.rs`       | Quaternion MEKF with gyro-bias state, 8 kHz predict          |
| CRSF parser      | `drivers/crsf.rs`        | Byte streaming, 11-bit unpack, link stats, CRC8              |
| NMEA parser      | `drivers/nmea.rs`        | GGA/RMC/GSA/VTG, 3D fix detection, checksum                  |
| UBX parser       | `drivers/ubx.rs`         | u-blox binary protocol — written, not yet active             |
| WT901B parser    | `drivers/wt901b.rs`      | All packet types; `ImuData` type still used internally        |
| SPL06 driver     | `drivers/baro.rs`        | 128 Hz / 1× OSR, correct cal from 0x18; DPS310 retained     |
| ISM6HG256X driver | `drivers/ism6hg256x.rs` | ±16 g / ±4000 dps / 7.68 kHz, SPI; written for Beta breakout, unreferenced |
| LIS2MDL driver   | `drivers/lis2mdl.rs`     | 3-axis mag, I2C addr 0x1E, 100 Hz HR + LPF + OFF_CANC; wired into baro_task + fused in MEKF for yaw |
| IMU LPF          | `imu_filter.rs`          | 2nd-order Butterworth biquad bank on the fused dual-IMU stream; 150 Hz gyro / 25 Hz accel default |
| DShot driver     | `drivers/dshot_bitbang.rs` | TIM1 as pacer only; DMA2_CH2 writes BSRR to GPIOA, reads IDR 3× oversampled. DShot600, bidir working on hardware. Replaced the timer-output-compare driver on 2026-08-08 |
| DShot BSRR frame | `drivers/dshot_bb_frame.rs` | Pure builder: 51 BSRR words per frame (16 bits × 3 states + 3 hold); inversion is a half-word swap |
| DShot GCR decode | `drivers/dshot_bb_decode.rs` | Pure decoder: samples → 21 GCR bits → quintets → eRPM period. No EDT frame-type discrimination yet |
| DShot frame      | `drivers/dshot_frame.rs` | 16-bit frame encoder, bidir CRC inversion; MSB-first wire unpack |
| Physics sim      | `sim/sim.rs`             | 6DOF rigid body, τ=30ms motor lag, NED, ground collision     |
| Sensor sim       | `sim/sensors.rs`         | GPS (10 Hz + noise), baro (50 Hz + noise/drift), xorshift64  |
| TinyMPC solver   | `control/tinympc-rs/`    | ADMM, no_std, const-generic dimensions                        |

### Control cascade

```
PosKF (100 Hz) ← GPS + baro (25 Hz) + rangefinder (~3 Hz) + IMU predict
      │
      ▼
Position PD (5 Hz)  ← [written, not yet wired]
      │
      ▼
Attitude MPC (100 Hz) → rate setpoints
      │
      ▼
Rate PID (8 kHz) → torque demands → mixer → DShot → motors
```

### Simulation examples

`cargo run --example <name> --no-default-features`:

| Example          | Description                                          | Status                             |
|------------------|------------------------------------------------------|------------------------------------|
| `sim_hover`      | PID-only hover at 5 m                                | Stable, ±0.02 m altitude           |
| `sim_mpc_hover`  | MPC+PID hover at 5 m                                 | MPC converges in 3–5 iterations    |
| `sim_kf_hover`   | Full stack, noisy GPS+baro → KF → altitude hold      | KF altitude within ~30 mm of truth |
| `sim_gps_rescue` | Fly (20, 10) m → home at 5 m altitude                | Arrives within 0.23 m of home      |

---

## Post-Alpha Directions

### Autonomous flight (provisional, logged 2027-01-01)
Waypoint missions are wanted. Needs its own plan; the open questions are
Task 20 of `docs/superpowers/plans/2026-12-31-indi-flatness-trajectory-mpc.md`.

### Live identification (logged 2027-01-01)
Wanted as an option, off by default until tested thoroughly in normal
flight. Task 15 of the same plan.

Parked here so they aren't forgotten. **None of these should be started
until the post-Alpha tweaks above are done.**

### H743 headroom

The H743 is significantly more capable than the F722 it replaced:
480 MHz vs 216 MHz, 1 MB SRAM, ITCM/DTCM zero-wait-state memories,
dual FPU. Ideas ordered by payoff/risk ratio:

1. **MPC hot loop in ITCM.** TinyMPC's ADMM iteration is our tightest
   inner loop; zero-wait ITCM should measurably cut solve time. Low risk.
2. **MPC rate → 200 Hz.** 100 Hz landed 2026-06-21: the outer loop was
   mislabelled 50 Hz but actually ran at 25 Hz (gated `cycle_count % 4`
   on a 100 Hz task) while `MPC_DT` assumed 50 Hz — a 2× model/loop
   mismatch. Now runs every navigation cycle, with `MPC_DT`/`MPC_PERIOD_US`
   the single source of truth shared by `main.rs` and `mpc.rs`. Next step
   200 Hz is gated on (1) for solve headroom.
3. **Longer MPC horizon.** At `MPC_DT = 0.01` the 10-step horizon previews
   only 0.1 s (halving `MPC_DT` to reach 100 Hz halved the preview from
   0.2 s). Bumping `HX` restores look-ahead at the cost of RAM + solve
   time; helps on aggressive manoeuvres.
4. **True NMPC (12-state, SQP / RTI).** Biggest payoff, biggest work.
   Needs a nonlinear solver (acados-style). Gate on (1)+(2) showing us
   the solve-time budget.
5. **Bidirectional DShot + adaptive B matrix.** See Backlog above for the
   full rationale. The MPC aspect specifically: feed measured eRPM through
   a thrust model (eRPM → force) and use it to update the B matrix in
   the MPC's linear model at runtime. This makes the controller
   self-correcting as battery voltage sags, props wear, and ESC
   characteristics vary motor to motor. Phases:
   - Bidirectional DShot capture (timer input capture + DMA)
   - eRPM → thrust estimation
   - Online B-matrix update in the MPC solve loop
   - Disturbance observer for unmodelled dynamics

### OSD / VTX

- **Analog OSD (AT7456E, onboard):** SPI character-overlay chip, register-
  compatible with the MAX7456. Verified from ArduPilot docs. Driver would
  follow the MAX7456 protocol; datasheet is the AT7456E.
- **Digital OSD:** MSP DisplayPort over UART4 (already labelled for this).
- **VTX control:** SmartAudio or IRC Tramp over a spare UART.

### Blackbox logging

Done: see item 13 above. Not recorded: RC input, flight mode, GPS fix
quality, raw gyro.

### Current sensing

Battery voltage and motor current feedback to the FC and pilot.
The board has current-sensing hardware; a driver is needed.

### Configuration interface

- **MSP over USB** — Betaflight configurator compatibility.
- **MAVLink over UART** — Mission Planner / QGC.
- **Parameter storage in flash** — persist tuning across reboots. (A
  general versioned flash store now exists — `src/persist/`, sub-project A
  — currently holding only the mag calibration; extend its `Config` for
  PID/tuning.)

### Pilot telemetry (CRSF FC→TX)

A general channel for surfacing FC state back to the EdgeTX transmitter
(and its voice callouts) — far more useful than the onboard LED for field
feedback (cal progress, arming-blocker reasons, battery, GPS, attitude,
sensor health). Deferred as its own subsystem; notes for when we return:

- We are currently **RX-only** on CRSF (UART5 RX, PB5). CRSF is half-duplex
  single-wire, so telemetry FC→TX needs the **TX direction on that line**
  plus a **telemetry-frame scheduler**. That's the bulk of the work.
- Once present, **native CRSF telemetry frames** are decoded by EdgeTX
  automatically (battery `0x08`, GPS `0x02`, attitude `0x1E`, **flight-mode
  text `0x21`**, vario) and can be **voice-announced** via Special
  Functions — no Lua. The flight-mode text frame is a low-effort way to
  speak short status strings ("CAL 60", "CAL OK").
- **MSP-over-CRSF** (`0x7A`/`0x7C`) carries arbitrary data but needs a
  **Lua script on the TX** (like the Betaflight configurator) — more work
  both ends.
- Right-sized for general status/voice; the per-feature LED stays as the
  no-radio fallback.

---
