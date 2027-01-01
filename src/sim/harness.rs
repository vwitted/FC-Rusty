// harness.rs — one flight, scored.
//
// Extracted from examples/sim_sweep.rs so the sweep and the tuner drive the
// SAME cascade. Two copies would drift, and a tuner optimising against a
// slightly different plant than the sweep reports on is worse than useless.
//
// no_std: this module is compiled into the firmware build too, so it must not
// read the environment or print. Callers do both. Tracing is a callback.

use crate::attitude_mekf::{AttitudeMekf, MekfParams};
use crate::airframe::Airframe;
use crate::control::modes::{FlightMode, NavInputs, PosEstimate};
use crate::control::mpc::MPC_DT;
use crate::control::position::PositionGains;
use crate::control::stack::{HoldInputs, InnerInput, InnerLoop, OuterLoop, PositionHold, Setpoint, Tuning};
use crate::control::attitude::quat_from_euler;
use crate::control::force_observer::ForceInput;
use crate::control::trajectory::{Path, PathAt};
use crate::imu_filter::Biquad;
use crate::sim::conditions::{CommandDelay, Conditions, EscTelemetry, PropWashState, RotorVibrationState};
use crate::sim::degrade::{Degradation, Degrader};
use crate::sim::sensors::GpsSim;
use crate::sim::dual_imu::{DualImu, DualImuConfig};
use crate::sim::{MotorForces, QuadSim};

use core::f32::consts::PI;

const DEG2RAD: f32 = PI / 180.0;
const RAD2DEG: f32 = 180.0 / PI;

/// Inner (rate/IMU) and outer (MPC/altitude) loop rates.

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Rates {
    pub dt: f32,
    pub outer_div: usize,
}

impl Rates {
    /// What the firmware runs: 8 kHz IMU/rate, 100 Hz MPC.
    pub const FIRMWARE: Rates = Rates { dt: 125e-6, outer_div: 80 };
    /// What sim_mpc_hover uses -- 200 Hz / 50 Hz, inherited from the F405
    /// days. Kept so old results remain reproducible.
    pub const LEGACY: Rates = Rates { dt: 0.005, outer_div: 4 };

    pub fn inner_hz(&self) -> f32 { 1.0 / self.dt }
    pub fn outer_hz(&self) -> f32 { 1.0 / (self.dt * self.outer_div as f32) }

    /// Outer period, seconds: what the attitude loop is discretised for.
    ///
    /// The firmware preset returns `MPC_DT` exactly. `dt * outer_div` in f32
    /// is not bit-equal to it, and on 2026-09-13 that last-bit difference
    /// moved 19 sweep rows and one failure count.
    pub fn outer_dt(&self) -> f32 {
        if *self == Rates::FIRMWARE { MPC_DT } else { self.dt * self.outer_div as f32 }
    }
}

/// Why a run ended early. Not interchangeable: a sink with attitude level
/// says the mixer traded thrust away, a divergence says the loop lost the
/// aircraft. Collapsing them into one bool hid a broken baseline for a whole
/// session.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum FailCause {
    Diverged,
    Crashed,
    Flyaway,
    /// Horizontal position lost. Only reachable with position hold on --
    /// without it the aircraft is SUPPOSED to translate freely, and calling
    /// that a failure would be scoring it against a job it was not given.
    Drifted,
    /// NaN/inf. Always a harness or solver defect, never a flight outcome.
    NonFinite,
}

impl FailCause {
    pub const ALL: [FailCause; 5] = [
        FailCause::Diverged, FailCause::Crashed,
        FailCause::Flyaway, FailCause::Drifted, FailCause::NonFinite,
    ];
    pub fn idx(self) -> usize {
        match self {
            FailCause::Diverged => 0,
            FailCause::Crashed => 1,
            FailCause::Flyaway => 2,
            FailCause::Drifted => 3,
            FailCause::NonFinite => 4,
        }
    }
    pub fn short(self) -> &'static str {
        match self {
            FailCause::Diverged => "div",
            FailCause::Crashed => "crash",
            FailCause::Flyaway => "away",
            FailCause::Drifted => "drift",
            FailCause::NonFinite => "nan",
        }
    }
}

#[derive(Debug, Clone, Copy)]
pub struct Metrics {
    pub att_rms: f32,
    pub att_max: f32,
    pub alt_rms: f32,
    /// Horizontal distance from the position target, RMS and worst-case.
    /// Meaningless unless HarnessCfg::pos_hold is set -- with no position
    /// loop the aircraft simply translates, which is correct behaviour and
    /// not an error.
    pub pos_rms: f32,
    pub pos_max: f32,
    pub air_frac: f32,
    /// RMS of the motor command above about 30 Hz, as a fraction of full
    /// throttle: what heats motors and ESCs without moving the aircraft.
    pub chatter: f32,
    /// RMS heading error, deg. `att_rms` covers roll and pitch only.
    pub yaw_rms: f32,
    /// Final gyro-bias estimate magnitude, deg/s. Only meaningful with
    /// `use_estimator`. True bias is zero unless degradation injects one,
    /// so any value here is the estimator having absorbed something that
    /// was not drift.
    pub gyro_bias_dps: f32,
    /// Time at which attitude first came back inside RECOVERY_LEVEL_DEG.
    /// Only meaningful when `initial_attitude_deg` is non-zero.
    pub recovered_at: Option<f32>,
    /// Lowest altitude reached, metres. For an upset run this is the number
    /// that matters: recovery TIME is academic, height LOST tells you the
    /// altitude below which the upset is unsurvivable.
    pub alt_min: f32,
    pub failed_at: Option<(f32, FailCause)>,
}

/// How far above the altitude target counts as a flyaway, metres.
///
/// Relative, not absolute: it used to be a hard 50 m, which silently made
/// every run starting above that altitude an instant failure. At the
/// default 5 m target this is still exactly 50 m, so existing results are
/// unchanged.
pub const FLYAWAY_MARGIN_M: f32 = 45.0;

/// Attitude below which an upset counts as recovered, degrees.
pub const RECOVERY_LEVEL_DEG: f32 = 15.0;

impl Metrics {
    pub fn failed(t: f32, cause: FailCause) -> Self {
        Self {
            att_rms: f32::NAN, att_max: f32::NAN, alt_rms: f32::NAN,
            pos_rms: f32::NAN, pos_max: f32::NAN,
            air_frac: f32::NAN, chatter: f32::NAN, yaw_rms: f32::NAN, gyro_bias_dps: f32::NAN,
            recovered_at: None, alt_min: f32::NAN,
            failed_at: Some((t, cause)),
        }
    }
}

/// A commanded attitude step, for measuring TRACKING rather than only
/// disturbance rejection.
///
/// Without this the harness only ever asks for level flight, and a search
/// scored on it will filter as hard as its bounds allow and wind the
/// integral up as far as it can -- both are free when nothing ever asks the
/// aircraft to move. That is not a hypothetical: the first GA run pinned
/// gyro_fc, d_lpf_tau and ki against their bounds for exactly this reason.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct AttitudeStep {
    pub at_s: f32,
    pub roll_deg: f32,
    pub pitch_deg: f32,
    /// Return to level at this time. A step that is HELD to the end of the
    /// flight never charges an integrator for its windup -- the offset it
    /// accumulated is exactly what the held command wants. Commanding the
    /// way back is what makes overshoot cost something, and without it a
    /// search drives ki to whatever ceiling it is given.
    pub return_at_s: f32,
}

impl AttitudeStep {
    pub const NONE: AttitudeStep = AttitudeStep {
        at_s: f32::INFINITY,
        roll_deg: 0.0,
        pitch_deg: 0.0,
        return_at_s: f32::INFINITY,
    };
}

/// The exam: everything the tuner may NOT change.
#[derive(Debug, Clone, Copy)]
pub struct HarnessCfg {
    pub rates: Rates,
    /// The aircraft as it really is.
    pub plant: Airframe,
    /// The aircraft as the controllers believe it to be. Equal to `plant`
    /// unless the run is about a wrong model.
    pub model: Airframe,
    /// Steady wind, world NED, m/s.
    pub wind_ned: [f32; 3],
    /// Battery, props, vibration, telemetry and disturbance torque.
    pub conditions: Conditions,
    pub total_s: f32,
    pub target_alt: f32,
    /// Spread the disturbances over this many ms; 0 = instantaneous poke.
    pub disturb_ms: f32,
    /// Model both gyros rather than one.
    pub dual: bool,
    /// Dual-IMU fault mapping. Ignored unless `dual`.
    pub dual_cfg: DualImuConfig,
    /// Commanded attitude step. `AttitudeStep::NONE` keeps the old
    /// regulate-about-level behaviour exactly.
    pub cmd: AttitudeStep,
    /// Start the aircraft at this attitude, degrees [roll, pitch, yaw].
    ///
    /// For recovery-from-upset testing. Non-zero values disarm the
    /// "attitude > 90 deg means diverged" check UNTIL the aircraft has
    /// recovered once -- a run that starts inverted is diverged by
    /// construction, and scoring that as failure would make the test
    /// vacuous. After the first recovery the check re-arms, so losing it
    /// again still counts.
    pub initial_attitude_deg: [f32; 3],
    /// Start with these body rates, deg/s [p, q, r]. Needed to exercise
    /// gyroscopic coupling (omega x I*omega), which is zero unless more
    /// than one axis is turning -- so an upset that starts merely TILTED
    /// does not test it.
    pub initial_rates_dps: [f32; 3],
    /// Close the position loop: the firmware's own PositionController holds
    /// the origin, and its tilt output becomes the MPC reference -- exactly
    /// the cascade main.rs runs. Without this the harness cannot ask any
    /// question about position, which is why its wind column was flat.
    /// Mutually exclusive with `cmd`: both drive the MPC reference.
    pub pos_hold: bool,
    /// With `pos_hold`: fly this path instead of holding the origin.
    /// `pos_rms` and `pos_max` are then errors from the path.
    pub path: Option<Path>,
    /// Call the trace callback once per INNER step instead of once per
    /// outer tick.
    ///
    /// The outer tick is 100 Hz and aliases anything faster. The rate loop
    /// runs at 8 kHz, so an oscillation inside it cannot be measured
    /// through that window: on 2026-09-12 its frequency had to be inferred
    /// from the ratio of body rate to attitude amplitude. Costs one
    /// callback per step, so it is for single diagnostic runs, not sweeps.
    pub trace_every_step: bool,
    /// Run the FIRMWARE's mode logic (control::modes::nav_step) instead of
    /// the harness's own altitude/position handling.
    ///
    /// Until this existed the sweep reimplemented a simplified cascade, so
    /// it was testing a control path the firmware does not have: no mode
    /// logic, no rescue staging, no heading hold. Two implementations of
    /// one thing, drifting apart -- which is the exact failure this session
    /// kept finding elsewhere. It is also why the harness never caught the
    /// pitch-stick or yaw-reference bugs: it never ran the code containing
    /// them.
    ///
    /// `None` keeps the original behaviour so committed results stay
    /// reproducible.
    pub firmware_mode: Option<FlightMode>,
    /// Start a rescue already in the Navigate stage, i.e. WITHOUT levelling
    /// first. Exists to A/B the staging rather than argue about it: the
    /// position controller is tilt-clamped to 15 deg, so the claim that
    /// levelling protects the recovery needs evidence.
    pub skip_rescue_levelling: bool,
    /// Run the firmware's MEKF and feed the controller ITS attitude
    /// estimate, instead of handing it truth.
    ///
    /// Without this the harness has no estimator in the loop, which has two
    /// consequences it is easy to forget. First, the `accel` degradation
    /// channel has nothing physical to propagate through, so it is
    /// currently a stand-in for attitude error rather than the real thing.
    /// Second, and the reason this exists: the MEKF's accel update treats
    /// the accelerometer as reading gravity, and sustained lateral
    /// acceleration violates that. A quad holding 15 deg of tilt carries
    /// 2.63 m/s2 of unmodelled specific force. Nothing about that is a
    /// sensor imperfection -- a PERFECT accelerometer misleads the
    /// estimator identically -- and the sim already computes the correct
    /// specific force, so this needs plumbing rather than sensor models.
    pub use_estimator: bool,
    /// Subtract known kinematic acceleration from the accel update before
    /// giving it to the MEKF, leaving (approximately) pure gravity.
    ///
    /// Stands in for what a tightly-coupled INS/GNSS does: differentiate
    /// GPS velocity to get acceleration, subtract it, and what remains
    /// points down. The firmware ALREADY computes this number -- main.rs
    /// builds a_world to feed the position KF -- and never gives it to the
    /// attitude estimator. This measures what that would be worth.
    ///
    /// The sim supplies exact acceleration, so this is the upper bound on
    /// the benefit, not what a GPS-derived estimate would actually deliver.
    pub compensate_accel: bool,
    /// Derive the compensation from the ESTIMATOR's own attitude rather
    /// than from an independent source. Demonstrates why that cannot work.
    pub compensate_from_estimate: bool,
    /// Derive the compensation from a simulated GPS receiver -- Doppler
    /// velocity, differentiated and low-pass filtered -- instead of the
    /// sim's exact acceleration. This is what the firmware could actually
    /// build, since main.rs already computes (vn, ve) from ground speed and
    /// course and fuses them into the PosKF.
    ///
    /// The raw SNR looks bad: 0.05 m/s of Doppler noise at 10 Hz
    /// differentiates to ~0.7 m/s2, against the ~2.6 m/s2 being removed.
    /// It works anyway because the corruption is QUASI-STATIC -- a sustained
    /// tilt against steady wind -- so the estimate can be filtered hard and
    /// the resulting lag costs nothing.
    ///
    /// MEASURED, and it settles two design questions.
    ///
    /// Caveat (2026-11-09): this path rotates the compensation into body
    /// with the TRUE attitude (`sim.state.q`), has no clamp or staleness
    /// handling, and closes altitude on truth; the firmware rotates with the
    /// MEKF's own estimate. The figures below are therefore optimistic. The
    /// firmware-faithful measurement is `sim-eval` (src/sim/est_eval.rs,
    /// sim/REPORT.md).
    ///
    /// Station-keeping in wind, att_rms: 2.775 deg with no compensation,
    /// 0.546 GPS-derived, 0.287 with exact acceleration. So the realistic
    /// path closes ~90% of the gap to the oracle.
    ///
    /// Upset recovery, which is the TRANSIENT case where a 0.5 s lag was
    /// expected to hurt:
    ///
    ///     upset    none            GPS-derived     exact
    ///     60 deg   8/8 DIVERGED    2.12s / 1.6m    1.70s / 1.1m
    ///     90 deg   8/8 DIVERGED    3.28s / 29.8m   2.35s / 6.8m
    ///    120 deg   6.08s / 96.9m   3.54s / 50.6m   3.10s / 36.0m
    ///
    /// Without compensation the aircraft cannot recover from SIXTY degrees
    /// -- during an upset it is accelerating hard, so the accel update is
    /// worst exactly when the estimator matters most. Lagged, noisy
    /// compensation turns divergence into a 2.1 s recovery.
    ///
    /// So: build the FIXED-filter version. No adaptive tau, no fading
    /// weight, no gate. Those solve a problem the measurement says does not
    /// exist, and add three mechanisms to get wrong. If a gate is ever
    /// wanted, inflate the accel update's R rather than switching the
    /// compensation off: a discontinuous input to a Kalman filter is its
    /// own transient.
    ///
    /// This also revises the conclusion in 68d8350 that upset recovery is
    /// AUTHORITY-limited. That was measured against truth attitude. With a
    /// real estimator it is ESTIMATOR-limited by a wide margin: at fixed
    /// authority, compensation alone is the difference between recovering
    /// from 60 deg and diverging at it.
    pub compensate_from_gps: bool,
    /// Fly the firmware's real tilt-authority gate rather than the swept
    /// limit unconditionally.
    ///
    /// Off by default, and `tilt_gains` explains why: with it on, POS_TILT
    /// stops being the tilt the aircraft flies at and becomes only a
    /// ceiling, so the tilt axis of a sweep silently collapses onto
    /// `max_tilt_rad_degraded` whenever GPS compensation is absent.
    ///
    /// Turn it on to measure the gate itself -- that is, to ask whether
    /// the fallback recovers the safety the uncompensated high-tilt
    /// configuration threw away.
    pub pos_tilt_gate: bool,
}

impl HarnessCfg {
    pub fn firmware_rates(plant: Airframe) -> Self {
        Self {
            rates: Rates::FIRMWARE,
            plant,
            model: plant,
            wind_ned: [0.0; 3],
            conditions: Conditions::CALM,
            total_s: 10.0,
            target_alt: 5.0,
            trace_every_step: false,
            disturb_ms: 0.0,
            dual: false,
            dual_cfg: DualImuConfig::none(),
            cmd: AttitudeStep::NONE,
            initial_attitude_deg: [0.0; 3],
            initial_rates_dps: [0.0; 3],
            pos_hold: false,
            path: None,
            firmware_mode: None,
            skip_rescue_levelling: false,
            use_estimator: false,
            compensate_accel: false,
            compensate_from_estimate: false,
            compensate_from_gps: false,
            pos_tilt_gate: false,
        }
    }
}

/// One sample handed to a trace callback, once per outer tick.
#[derive(Debug, Clone, Copy)]
pub struct TracePoint {
    pub t: f32,
    pub alt: f32,
    pub vz_up: f32,
    pub thrust_demand: f32,
    pub motor_mean: f32,
    pub roll: f32,
    pub roll_rate: f32,
    pub pid_roll: f32,
    /// The other two Euler axes. A body roll rate with a constant Euler
    /// roll angle is not a contradiction if the aircraft is pitched over,
    /// and without these there is no way to tell that from a stuck sensor.
    pub pitch: f32,
    pub yaw: f32,
    /// Post-airmode motor extremes. `msum/4` alone cannot distinguish
    /// "full differential, mean 0.5" from "all four rails at 0.5, no
    /// differential left" -- which is the difference between a controller
    /// that is working and one with no authority at all.
    pub motor_min: f32,
    pub motor_max: f32,
}

/// Position gains at a chosen tilt limit, with the compensation gate made
/// INERT -- both limits set to the swept value.
///
/// Deliberate, and the alternative is a trap. The firmware pairs a high
/// limit with a 15 deg fallback for when the GPS acceleration reference
/// goes stale (PositionGains::max_tilt_rad_degraded). Left in place here,
/// every run with `compensate_from_gps: false` would fly at 15 deg no
/// matter what POS_TILT said: the tilt axis of the sweep would quietly
/// stop varying tilt, and the uncompensated column of the table on
/// `control::position::PositionGains::max_tilt_rad` -- the column that MOTIVATED the gate -- could never
/// be measured again.
///
/// So the sweep measures tilt, the gate's own behaviour is covered by unit
/// tests in control::position, and the two do not contaminate each other.
/// Note the consequence for reading that table: the high-tilt,
/// no-compensation cell (45 deg crashing at 33 m/s) is a configuration the
/// firmware can no longer enter. That is the whole point of the gate.
fn tilt_gains(gains: PositionGains, gated: bool) -> PositionGains {
    let max_tilt_rad = gains.max_tilt_rad;
    // 15 deg explicitly, NOT PositionGains::default().max_tilt_rad_degraded
    // -- that now equals the ceiling, so reading it here would make
    // --tilt-gate silently do nothing and the flag would measure a
    // no-op. The firmware default is a decision; this is the candidate
    // being tested against it.
    let max_tilt_rad_degraded = if gated { 15.0 * DEG2RAD } else { max_tilt_rad };
    PositionGains { max_tilt_rad_degraded, ..gains }
}

/// Fly one case and score it.
///
/// `trace` is called once per outer tick when present. The sim never prints.
///
/// READ `air_frac` BEFORE `att_rms`. At the firmware's rate gains the
/// inner loop goes into a full-scale limit cycle after any disturbance,
/// oscillating far faster than the outer tick this traces. It is close to
/// invisible in attitude -- the oscillation is symmetric, so the mean
/// torque is ~0 and att_rms stays low, which reads as excellent control --
/// while every motor is slamming between its rails and there is no
/// authority left for anything else.
///
/// So the honest instability indicator here is air_frac, the fraction of
/// ticks with a motor on a rail. It sits at 95-98% across the entire wind
/// axis while att_rms looks healthy. At the GA-fitted gains
/// (RATE_KP=0.009 RATE_KD=0.00015) the disturbance is absorbed cleanly,
/// motors sit at the hover command, and altitude holds exactly.
///
/// AMENDMENT (2026-09-08). 227a9a7 described the altitude symptom as a
/// CLIMB -- "airmode lifts mean thrust from the 0.294 hover point to ~0.5
/// and the aircraft flies away at 15 m/s". The limit cycle was real and
/// still is; the climb was an artefact of the sim's own thrust curve.
///
/// With thrust linear in throttle, hover sat at command 0.294, so a PID
/// output of +/-0.5 drove motors to -0.2..0.79 and airmode's floor-shift
/// lifted the mean to ~0.49 -- a large relative increase, hence a climb.
/// Now that thrust is rotor speed squared, hover is command 0.542, the
/// same +/-0.5 gives 0.04..1.04, the floor shift is almost nothing and
/// the clipping happens at the TOP instead. The aircraft descends and
/// crashes rather than climbing away.
///
/// The load-bearing half of that commit stands: the firmware rate gains
/// limit-cycle after any disturbance and the fitted gains do not. Only
/// the SIGN of the altitude error was model-induced. It also explains why
/// the wind axis used to fail at 0-5 m/s and not at 10-33: drag damped
/// the climb. Those rows now pass.
pub fn run_case(
    h: &HarnessCfg,
    tun: &Tuning,
    cfg: Degradation,
    seed: u64,
    mut trace: Option<&mut dyn FnMut(TracePoint)>,
) -> Metrics {
    let r = h.rates;
    let mut sim = QuadSim::new_hovering(h.plant, h.target_alt);
    sim.wind_ned = h.wind_ned;
    sim.set_conditions(&h.conditions);
    let mut prop_wash = PropWashState::new(h.conditions.prop_wash, seed ^ 0x9A5E_0000);
    let mut vibration = RotorVibrationState::new(h.conditions.vibration, r.inner_hz());
    let mut telemetry = EscTelemetry::new(h.conditions.telemetry, seed ^ 0xE5C0_0000);
    let upset = h.initial_attitude_deg != [0.0; 3] || h.initial_rates_dps != [0.0; 3];
    if h.initial_rates_dps != [0.0; 3] {
        sim.state.roll_rate = h.initial_rates_dps[0];
        sim.state.pitch_rate = h.initial_rates_dps[1];
        sim.state.yaw_rate = h.initial_rates_dps[2];
    }
    if upset {
        sim.set_attitude_deg(
            h.initial_attitude_deg[0],
            h.initial_attitude_deg[1],
            h.initial_attitude_deg[2],
        );
    }
    // Starts armed unless the run begins upset, in which case it arms on
    // the first recovery.
    let mut divergence_armed = !upset;
    let mut recovered_at = None;
    let mut alt_min = f32::INFINITY;

    // Simulated receiver for GPS-derived acceleration, plus the
    // differentiator's state and its low-pass.
    let mut gps = h.compensate_from_gps.then(|| GpsSim::new(10.0, 2.0, 5.0, seed ^ 0x6750_5300));
    let mut last_gps_vel: Option<[f32; 3]> = None;
    let mut gps_accel_filt = [0.0f32; 3];
    let mut since_fix = 0.0f32;
    let mut deg = Degrader::new(cfg, seed);
    // Motors always come from `deg`; only the IMU path forks.
    let mut dual_imu = DualImu::new(h.dual_cfg, seed);

    let tuning = Tuning { position: tilt_gains(tun.position, h.pos_tilt_gate), ..*tun };
    let mut outer = OuterLoop::new(&h.model, &tuning, r.outer_dt());
    let mut inner = InnerLoop::new(&h.model, &tuning, r.inner_hz());
    inner.start_airborne();
    // For firmware_mode. The other paths pass their target to `hold`.
    outer.nav.alt_target = h.target_alt;
    if h.skip_rescue_levelling {
        outer.nav.rescue_stage = crate::control::modes::RescueStage::Navigate;
    }
    let mut ref_deg = [0.0f32; 2];
    let mut commanded = false;
    let mut pos_sq = 0.0f64;
    let mut pos_max = 0.0f32;

    let mut gyro_lpf = if tun.gyro_fc_hz > 0.0 {
        [Biquad::new_lowpass_butterworth(tun.gyro_fc_hz, r.inner_hz()); 3]
    } else {
        [Biquad::identity(); 3]
    };
    let mut primed = false;

    // The firmware's attitude estimator, when we are running it. Primed the
    // way a real boot converges: repeated accel updates against a level
    // sample before the flight starts.
    let mut mekf = h.use_estimator.then(|| {
        let mut m = AttitudeMekf::new(MekfParams::default());
        let level_g = [0.0, 0.0, -1.0];
        for _ in 0..3000 {
            m.predict([0.0; 3], r.dt);
            m.update_accel(level_g);
        }
        m
    });

    let steps = (h.total_s / r.dt) as usize;
    let mut setpoint = Setpoint::Rate([0.0; 3]);

    let mut att_sq = 0.0f64;
    let mut alt_sq = 0.0f64;
    let mut att_max = 0.0f32;
    let mut air_steps = 0usize;
    let mut trace_due = false;
    let hover = h.plant.hover_throttle();
    let mut delay = CommandDelay::new(h.conditions.command_delay, [hover; 4]);
    let slow = (2.0 * PI * 30.0 * r.dt).min(1.0);
    let mut slow_cmd = [hover; 4];
    let mut chatter_sq = 0.0f64;
    let mut yaw_sq = 0.0f64;

    for step in 0..steps {
        let t = step as f32 * r.dt;

        // Inner-rate tracing. The outer-tick assignment below samples at
        // 100 Hz, which cannot represent a rate-loop oscillation.
        if h.trace_every_step {
            trace_due = trace.is_some();
        }

        // A direct state poke is an instantaneous step in angular rate, i.e.
        // infinite angular acceleration, flat to Nyquist. Nothing physical
        // does that. disturb_ms spreads the same momentum over a raised
        // cosine, which is what a gust looks like.
        let s2 = (2.0 / r.dt) as usize;
        let s5 = (5.0 / r.dt) as usize;
        if h.disturb_ms <= 0.0 {
            if step == s2 {
                sim.state.roll_rate += 10.0;
            } else if step == s5 {
                sim.state.vz += 2.0;
            }
        } else {
            let win = (h.disturb_ms * 1e-3 / r.dt).max(1.0) as usize;
            let shape = |k: usize| {
                let x = (k as f32 + 0.5) / win as f32;
                (1.0 - libm::cosf(2.0 * PI * x)) / win as f32
            };
            if step >= s2 && step < s2 + win {
                sim.state.roll_rate += 10.0 * shape(step - s2);
            }
            if step >= s5 && step < s5 + win {
                sim.state.vz += 2.0 * shape(step - s5);
            }
        }

        // Tick the receiver before the IMU read so a fresh fix is
        // available to this step's accel update.
        if let Some(g) = gps.as_mut() {
            since_fix += r.dt;
            if let Some(fix) = g.tick_full(
                r.dt,
                [sim.state.x, sim.state.y, sim.state.z],
                [sim.state.vx, sim.state.vy, sim.state.vz],
            ) {
                if let Some(prev) = last_gps_vel {
                    if since_fix > 1e-6 {
                        // Low-pass the differentiated velocity. tau = 0.5 s
                        // averages ~5 fixes, cutting the ~0.7 m/s2
                        // differentiation noise by about half, at a lag
                        // that a quasi-static error does not care about.
                        const TAU_S: f32 = 0.5;
                        let alpha = (since_fix / TAU_S).clamp(0.0, 1.0);
                        for k in 0..3 {
                            let a = (fix.velocity_ned[k] - prev[k]) / since_fix;
                            gps_accel_filt[k] += (a - gps_accel_filt[k]) * alpha;
                        }
                    }
                }
                last_gps_vel = Some(fix.velocity_ned);
                since_fix = 0.0;
            }
        }

        let wash = prop_wash.tick(
            sim.state.vz,
            libm::sqrtf(sim.state.vx * sim.state.vx + sim.state.vy * sim.state.vy),
            r.dt,
        );
        let (from, step_nm) = h.conditions.torque_step;
        sim.external_torque =
            core::array::from_fn(|i| wash[i] + if t >= from { step_nm[i] } else { 0.0 });

        let mut truth = sim.read_imu();
        let shake = vibration.tick(&sim.airframe, &sim.rotor_speed, r.dt);
        for i in 0..3 {
            truth.gyro[i] += shake[i];
        }
        let (gyro_raw, angle_err) = if h.dual {
            dual_imu.read(truth.gyro, truth.accel, r.dt).0
        } else {
            deg.imu(truth.gyro, truth.accel, r.dt)
        };

        if !primed {
            for i in 0..3 {
                gyro_lpf[i].prime(gyro_raw[i]);
            }
            primed = true;
        }
        let gyro = [
            gyro_lpf[0].apply(gyro_raw[0]),
            gyro_lpf[1].apply(gyro_raw[1]),
            gyro_lpf[2].apply(gyro_raw[2]),
        ];

        let angle = if let Some(m) = mekf.as_mut() {
            // Real estimator: drive it exactly as main.rs does -- predict on
            // every IMU tick from the filtered gyro, accel update every
            // ACCEL_DECIMATION-th sample. `angle_err` here is the DEGRADED
            // specific force in m/s2; the MEKF wants g.
            m.predict(
                [gyro[0] * DEG2RAD, gyro[1] * DEG2RAD, gyro[2] * DEG2RAD],
                r.dt,
            );
            if step % r.outer_div == 0 {
                let g = 9.81;
                let mut f = [angle_err[0], angle_err[1], angle_err[2]];
                if h.compensate_accel && h.compensate_from_estimate {
                    // THE TRAP. Reconstruct a_world the way main.rs does --
                    // from the estimator's OWN attitude -- and subtract it.
                    // Algebraically this is f - R^T(R f + g) = -R^T g, which
                    // is exactly the predicted gravity, so the innovation is
                    // identically zero and the update silently stops working.
                    let e = m.euler();
                    let rq = nalgebra::UnitQuaternion::from_euler_angles(e[0], e[1], e[2]);
                    let fb = nalgebra::Vector3::new(f[0], f[1], f[2]);
                    let aw = rq * fb + nalgebra::Vector3::new(0.0, 0.0, 9.81);
                    let ab = rq.inverse() * aw;
                    f = [f[0] - ab.x, f[1] - ab.y, f[2] - ab.z];
                } else if h.compensate_from_gps {
                    // Independent of the MEKF's attitude by construction:
                    // this came from the receiver, not from the IMU.
                    let rot = nalgebra::UnitQuaternion::from_quaternion(
                        nalgebra::Quaternion::new(
                            sim.state.q[0], sim.state.q[1],
                            sim.state.q[2], sim.state.q[3],
                        ),
                    );
                    let ab = rot.inverse()
                        * nalgebra::Vector3::new(
                            gps_accel_filt[0], gps_accel_filt[1], gps_accel_filt[2],
                        );
                    f = [f[0] - ab.x, f[1] - ab.y, f[2] - ab.z];
                } else if h.compensate_accel {
                    // f = a - g, so removing a leaves -g. The sim's
                    // kinematic acceleration is exact; a real system would
                    // use a GPS-derived estimate and do worse.
                    let aw = sim.last_accel_world;
                    let rot = nalgebra::UnitQuaternion::from_quaternion(
                        nalgebra::Quaternion::new(
                            sim.state.q[0], sim.state.q[1],
                            sim.state.q[2], sim.state.q[3],
                        ),
                    );
                    let ab = rot.inverse() * nalgebra::Vector3::new(aw[0], aw[1], aw[2]);
                    f = [f[0] - ab.x, f[1] - ab.y, f[2] - ab.z];
                }
                m.update_accel([f[0] / g, f[1] / g, f[2] / g]);
            }
            let e = m.euler();
            [e[0] * RAD2DEG, e[1] * RAD2DEG, e[2] * RAD2DEG]
        } else {
            // No estimator: the accel channel stands in for attitude-ESTIMATE
            // error, because it has nothing physical to propagate through.
            // The honest interpretation of that knob in this mode.
            [
                truth.angle[0] + (angle_err[0] - truth.accel[0]),
                truth.angle[1] + (angle_err[1] - truth.accel[1]),
                truth.angle[2] + (angle_err[2] - truth.accel[2]),
            ]
        };

        // Two edges: out to the commanded attitude, then back to level.
        // Skipped under position hold or firmware mode, which own the
        // reference.
        let want = if h.firmware_mode.is_some() {
            ref_deg
        } else if h.pos_hold {
            ref_deg
        } else if t >= h.cmd.return_at_s {
            [0.0, 0.0]
        } else if t >= h.cmd.at_s {
            [h.cmd.roll_deg, h.cmd.pitch_deg]
        } else {
            [0.0, 0.0]
        };
        if want != ref_deg || !commanded {
            commanded = true;
            ref_deg = want;
            outer.attitude.set_reference(
                [ref_deg[0] * DEG2RAD, ref_deg[1] * DEG2RAD, 0.0],
                [0.0, 0.0, 0.0],
            );
        }

        if step % r.outer_div == 0 {
            let alt = -sim.state.z;
            let vz_up = -sim.state.vz;
            let dt_outer = r.dt * r.outer_div as f32;
            // Same condition as GpsAccelEstimator::is_fresh: two fixes
            // seen, and the last within gps_accel::STALE_AFTER_S. The
            // harness runs its own differentiator rather than the
            // firmware's, so the predicate is restated rather than called.
            // False whenever `compensate_from_gps` is off, because then
            // there is no receiver at all.
            let gps_accel_fresh =
                last_gps_vel.is_some() && since_fix <= crate::gps_accel::STALE_AFTER_S;

            outer.observe(&ForceInput {
                accel: truth.accel,
                invalid: false,
                attitude: match &mekf {
                    Some(m) => m.quaternion(),
                    None => sim.state.q,
                },
                thrust_fraction: inner.thrust_fraction(),
                altitude_up: alt,
                dt: dt_outer,
            });
            if let Some(mode) = h.firmware_mode {
                // Drive the FIRMWARE's mode logic. The estimate is built
                // from truth: this exercises the control path, not the
                // estimator, and a degraded estimator is a separate axis.
                let est = PosEstimate {
                    position_ned: [sim.state.x, sim.state.y, sim.state.z],
                    velocity_ned: [sim.state.vx, sim.state.vy, sim.state.vz],
                    altitude_up: alt,
                    vz_up,
                    altitude_ready: true,
                    home_latched: true,
                    gps_fresh: true,
                    ..PosEstimate::default()
                };
                let out = outer.navigate(&NavInputs {
                    mode,
                    roll_input: 0.0,
                    pitch_input: 0.0,
                    yaw_input: 0.0,
                    throttle_raw: 0.5,
                    max_angle_deg: 30.0,
                    yaw_rad: sim.state.yaw * DEG2RAD,
                    roll_rad: angle[0] * DEG2RAD,
                    pitch_rad: angle[1] * DEG2RAD,
                    pos_est: Some(est),
                    dt: dt_outer,
                    hover_throttle: outer.hover_throttle(),
                    gps_accel_fresh,
                });
                ref_deg = [
                    out.desired_roll_rad * RAD2DEG,
                    out.desired_pitch_rad * RAD2DEG,
                ];
            } else {
                // Position hold targets the origin.
                let tilt = outer.hold(&HoldInputs {
                    altitude_target: h.target_alt,
                    altitude_up: alt,
                    vz_up,
                    position: h.pos_hold.then(|| PositionHold {
                        position_ne: [sim.state.x, sim.state.y],
                        velocity_ne: [sim.state.vx, sim.state.vy],
                        target_ne: [0.0, 0.0],
                        roll_rad: angle[0] * DEG2RAD,
                        pitch_rad: angle[1] * DEG2RAD,
                        yaw_rad: sim.state.yaw * DEG2RAD,
                        path: h.path.map(|path| PathAt { path, t, altitude: h.target_alt }),
                        yaw_target_rad: 0.0,
                        gps_accel_fresh,
                    }),
                    dt: dt_outer,
                });
                if let Some(tilt) = tilt {
                    ref_deg = [tilt[0] * RAD2DEG, tilt[1] * RAD2DEG];
                }
            }
            trace_due = trace.is_some();

            setpoint = outer
                .attitude
                .solve(
                    [angle[0] * DEG2RAD, angle[1] * DEG2RAD, angle[2] * DEG2RAD],
                    [gyro[0] * DEG2RAD, gyro[1] * DEG2RAD, gyro[2] * DEG2RAD],
                )
                .setpoint;
        }

        let sf = truth.accel;
        let cmd = inner.step(&InnerInput {
            thrust: outer.thrust(),
            setpoint,
            attitude: match &mekf {
                Some(m) => m.quaternion(),
                None => quat_from_euler(angle.map(|a| a * DEG2RAD)),
            },
            gyro_dps: gyro,
            erpm_period_us: telemetry.exchange(&sim.airframe, &sim.rotor_speed),
            specific_force: libm::sqrtf(sf[0] * sf[0] + sf[1] * sf[1] + sf[2] * sf[2]),
            dt: r.dt,
        });
        for i in 0..4 {
            slow_cmd[i] += (cmd.motors[i] - slow_cmd[i]) * slow;
            let fast = cmd.motors[i] - slow_cmd[i];
            chatter_sq += (fast * fast) as f64 / 4.0;
        }
        let motors = deg.motors(delay.push(cmd.motors));

        if trace_due {
            trace_due = false;
            if let Some(f) = trace.as_mut() {
                let msum: f32 = motors.iter().sum();
                f(TracePoint {
                    t,
                    alt: -sim.state.z,
                    vz_up: -sim.state.vz,
                    thrust_demand: outer.thrust(),
                    motor_mean: msum / 4.0,
                    roll: sim.state.roll,
                    roll_rate: sim.state.roll_rate,
                    pid_roll: cmd.torque[0],
                    pitch: sim.state.pitch,
                    yaw: sim.state.yaw,
                    motor_min: motors.iter().cloned().fold(f32::INFINITY, f32::min),
                    motor_max: motors.iter().cloned().fold(f32::NEG_INFINITY, f32::max),
                });
            }
        }

        // Post-airmode: a motor on a rail means the mixer had nothing left
        // to give, and thrust has already been traded away to hold attitude.
        if motors.iter().any(|&m| m <= 0.001 || m >= 0.999) {
            air_steps += 1;
        }

        sim.step(&MotorForces { motors }, r.dt);

        let roll = sim.state.roll;
        let pitch = sim.state.pitch;
        let alt = -sim.state.z;

        // Order matters. NonFinite first: once a value is NaN every
        // comparison below is false, so a later arm would absorb it silently.
        // Divergence before Crashed because a tumble that then hits the
        // ground is a divergence; the ground contact is its consequence.
        let cause = if !roll.is_finite() || !pitch.is_finite() || !alt.is_finite() {
            Some(FailCause::NonFinite)
        } else if divergence_armed && (roll.abs() > 90.0 || pitch.abs() > 90.0) {
            Some(FailCause::Diverged)
        } else if alt <= 0.0 {
            Some(FailCause::Crashed)
        } else if alt > h.target_alt + FLYAWAY_MARGIN_M {
            Some(FailCause::Flyaway)
        } else if h.pos_hold
            && libm::sqrtf(sim.state.x * sim.state.x + sim.state.y * sim.state.y) > 100.0
        {
            Some(FailCause::Drifted)
        } else {
            None
        };
        if let Some(c) = cause {
            return Metrics::failed(t, c);
        }

        let (re, pe) = (roll - ref_deg[0], pitch - ref_deg[1]);
        let att = libm::sqrtf(re * re + pe * pe);
        alt_min = alt_min.min(alt);
        if recovered_at.is_none() && att < RECOVERY_LEVEL_DEG {
            recovered_at = Some(t);
            divergence_armed = true; // losing it again now counts
        }
        att_max = att_max.max(att);
        // The reference heading is the starting one in every path.
        let ye = libm::remainderf(sim.state.yaw - h.initial_attitude_deg[2], 360.0);
        yaw_sq += (ye * ye) as f64;
        att_sq += (att * att) as f64;
        let ae = alt - h.target_alt;
        alt_sq += (ae * ae) as f64;
        let goal = h.path.map_or([0.0; 3], |p| p.at(t, h.target_alt).p);
        let (dx, dy) = (sim.state.x - goal[0], sim.state.y - goal[1]);
        let pe = libm::sqrtf(dx * dx + dy * dy);
        pos_sq += (pe * pe) as f64;
        pos_max = pos_max.max(pe);
    }

    let n = steps as f64;
    Metrics {
        att_rms: libm::sqrt(att_sq / n) as f32,
        att_max,
        alt_rms: libm::sqrt(alt_sq / n) as f32,
        pos_rms: libm::sqrt(pos_sq / n) as f32,
        pos_max,
        air_frac: air_steps as f32 / steps as f32,
        chatter: libm::sqrt(chatter_sq / n) as f32,
        yaw_rms: libm::sqrt(yaw_sq / n) as f32,
        gyro_bias_dps: mekf
            .as_ref()
            .map(|m| {
                let b = m.bias();
                libm::sqrtf(b[0] * b[0] + b[1] * b[1] + b[2] * b[2]) * RAD2DEG
            })
            .unwrap_or(f32::NAN),
        recovered_at,
        alt_min,
        failed_at: None,
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::airframes::RACER_5IN;
    use crate::control::mpc::MpcModel;

    /// The firmware preset gets the firmware's MPC model exactly; other
    /// presets get one discretised for their own outer period.
    #[test]
    fn rate_presets_get_matching_mpc_models() {
        let mpc = Tuning::BASE.mpc;
        assert_eq!(mpc.model(Rates::FIRMWARE.outer_dt()), MpcModel::FIRMWARE);
        let legacy = mpc.model(Rates::LEGACY.outer_dt());
        assert!((legacy.dt - 0.02).abs() < 1e-7, "legacy MPC dt {}", legacy.dt);
    }

    /// Plant and model are independent: a controller that believes the
    /// aircraft is lighter than it is under-throttles and sags, and the
    /// plant itself is unaffected by the belief.
    #[test]
    fn a_wrong_model_degrades_control_without_changing_the_plant() {
        let mut tun = Tuning::BASE;
        tun.pid.rate = crate::control::pid::PidGains { kp: 0.009, ki: 0.005, kd: 0.00015 };
        let right = HarnessCfg { total_s: 4.0, ..HarnessCfg::firmware_rates(RACER_5IN) };
        let wrong = HarnessCfg { model: Airframe { mass: 0.42, ..RACER_5IN }, ..right };
        let a = run_case(&right, &tun, Degradation::none(), 1, None);
        let b = run_case(&wrong, &tun, Degradation::none(), 1, None);
        assert!(a.failed_at.is_none() && b.failed_at.is_none(), "{a:?} {b:?}");
        assert!(b.alt_rms > 2.0 * a.alt_rms, "right {} wrong {}", a.alt_rms, b.alt_rms);
    }

    /// Any attitude option flies with any other slot unchanged.
    #[test]
    fn every_stack_combination_flies() {
        use crate::control::stack::{AttitudeKind, InnerKind, Stack};
        for attitude in [AttitudeKind::Mpc, AttitudeKind::AngleP, AttitudeKind::TiltPriority] {
            for inner in [InnerKind::Pid, InnerKind::Indi] {
                let mut tun = Tuning { stack: Stack { attitude, inner, ..Tuning::BASE.stack }, ..Tuning::BASE };
                tun.pid.rate = crate::control::pid::PidGains { kp: 0.009, ki: 0.005, kd: 0.00015 };
                let h = HarnessCfg { total_s: 4.0, pos_hold: true, ..HarnessCfg::firmware_rates(RACER_5IN) };
                let m = run_case(&h, &tun, Degradation::none(), 1, None);
                assert!(m.failed_at.is_none() && m.att_rms < 5.0, "{:?}: {m:?}", tun.stack);
            }
        }
    }

    /// The real airframe flies in the sim on every set fitted to it.
    #[test]
    fn deadcat_flies_on_its_fitted_tunings() {
        use crate::airframes::{deadcat_7in::TUNINGS, DEADCAT_7IN};
        let h = HarnessCfg { total_s: 6.0, pos_hold: true, ..HarnessCfg::firmware_rates(DEADCAT_7IN) };
        for (name, t) in TUNINGS {
            let m = run_case(&h, t, Degradation::none(), 1, None);
            assert!(m.failed_at.is_none() && m.att_rms < 2.0, "{name}: {m:?}");
        }
    }

    /// The flown set rights itself from upside down, which the attitude MPC
    /// does not manage in 100 m.
    #[test]
    fn the_flown_set_recovers_from_upside_down() {
        use crate::airframes::{deadcat_7in::TUNING_INDI_TILT, DEADCAT_7IN};
        let h = HarnessCfg {
            total_s: 8.0,
            target_alt: 100.0,
            initial_attitude_deg: [179.0, 0.0, 0.0],
            ..HarnessCfg::firmware_rates(DEADCAT_7IN)
        };
        let m = run_case(&h, &TUNING_INDI_TILT, Degradation::none(), 1, None);
        assert!(m.failed_at.is_none(), "{m:?}");
        assert!(m.recovered_at.is_some_and(|t| t < 2.0) && m.alt_min > 60.0, "{m:?}");
    }

    fn indi(t: Tuning) -> Tuning {
        use crate::control::stack::{InnerKind, Stack};
        let t = Tuning { stack: Stack { inner: InnerKind::Indi, ..t.stack }, ..t };
        Tuning { rotor_tau_s: 0.015, ..t }
    }

    /// INDI flies the real airframe, untuned, through the conditions that
    /// act on its sensors and its model. Each was a way for it to fail.
    #[test]
    fn indi_survives_bad_telemetry_props_and_battery() {
        use crate::airframes::DEADCAT_7IN;
        use crate::sim::conditions::{Battery, RotorVibration, TelemetryFault};
        let calm = Conditions { command_delay: 3, ..Conditions::CALM };
        let vib = RotorVibration { amp_dps: 3.0, second: 0.5, mode: (110.0, 5.0) };
        let cases = [
            ("calm", calm),
            ("10 % lost", Conditions { telemetry: TelemetryFault { loss: 0.1, dead: None }, ..calm }),
            ("M2 silent", Conditions { telemetry: TelemetryFault { loss: 0.0, dead: Some(1) }, ..calm }),
            ("weak prop", Conditions { prop_scale: [1.0, 1.0, 0.75, 1.0], ..calm }),
            ("low battery", Conditions { battery: Battery { open_circuit: 0.88, sag_at_full: 0.15 }, ..calm }),
            ("vibration", Conditions { vibration: vib, ..calm }),
            ("torque", Conditions { torque_step: (1.0, [0.12, 0.0, 0.0]), ..calm }),
        ];
        for (name, conditions) in cases {
            let h = HarnessCfg { total_s: 3.0, conditions, ..HarnessCfg::firmware_rates(DEADCAT_7IN) };
            let m = run_case(&h, &indi(Tuning::BASE), Degradation::none(), 1, None);
            assert!(m.failed_at.is_none() && m.att_rms < 1.5 && m.chatter < 0.02, "{name}: {m:?}");
        }
    }
}
