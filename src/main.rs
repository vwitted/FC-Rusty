// main.rs — Flight controller entry point
//
// Target: STM32H743VIT6 (480 MHz, Cortex-M7F, 100-pin LQFP)
// Board:  DAKEFPVH743 (STM32H743)
//         5V BEC during IMU rework — see git log for context)
// Framework: Embassy async executor
//
// Pin map (DAKEFPVH743 — matches board connector labels):
//   USART1  TX=PA9   RX=PA10    → T1/R1 pads, GPS (SERIAL1, NMEA 9600)
//   USART2  (reserved)          → T2/R2 pads, available (SERIAL2)
//   USART3  (reserved)          → T3/R3 pads, ESC telem (SERIAL3, free)
//   UART4   TX=PD1   RX=PD0    → T4/R4, DisplayPort/VTX (SERIAL4, free)
//   UART5   RX=PB5              → R5 pad, CRSF receiver (SERIAL5, 416666)
//   USART6  TX=PC6              → T6 pad, defmt logger (SERIAL6, 115200)
//   UART7   TX=PE8   RX=PE7    → T7/R7 pads, PTGC-12X rangefinder (SERIAL7, 115200)
//   UART8   (available)         → T8/R8 pads, user/GP (SERIAL8, free)
//
// The onboard dual ICM-42688P sensors are used as the IMU:
//   IMU1 on SPI1 (SCK=PA5, MISO=PA6, MOSI=PA7, CS=PA4)  — ROTATION_ROLL_180
//   IMU2 on SPI4 (SCK=PE12, MISO=PE13, MOSI=PE14, CS=PB1) — ROTATION_PITCH_180
// Both are read at 8 kHz and averaged for √2 noise reduction.
//
// Motors (DShot600, bit-banged — TIM1 paces DMA writes to GPIOA's BSRR;
// the pins are plain GPIO, never in alternate-function mode):
//   PA0 → M1
//   PA1 → M2
//   PA2 → M3
//   PA3 → M4
//   All four share one buffer and one DMA stream (DMA2_CH2) because they
//   are on one port. See src/drivers/dshot_bitbang.rs for timing details.
//
// Flashing: board has no SWD; use DFU over USB-C. Hold BOOT while
// plugging in, then run `scripts/flash-dfu.sh` (see that script for
// the one-off cargo-binutils / dfu-util install).

#![no_std]
#![no_main]
// Under `motor-test` the entire flight stack is cfg'd out (the flight `main`
// is gated off), so its tasks, helpers, and imports are intentionally unused.
// Silence that noise for the bench build only; the flight build is unaffected.
#![cfg_attr(any(feature = "motor-test", feature = "mpc-bench"), allow(unused))]

use cortex_m::peripheral::scb::VectActive::Exception;
use embassy_executor::Spawner;
#[cfg(not(any(feature = "motor-test", feature = "mpc-bench")))]
use embassy_executor::InterruptExecutor;
#[cfg(not(any(feature = "motor-test", feature = "mpc-bench")))]
use embassy_stm32::interrupt;
#[cfg(not(any(feature = "motor-test", feature = "mpc-bench")))]
use embassy_stm32::interrupt::{InterruptExt, Priority};
use embassy_stm32::time::Hertz;
use embassy_stm32::usart::{self, Uart, UartRx, UartTx};
use embassy_stm32::{bind_interrupts, peripherals};
use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
use embassy_sync::signal::Signal;
use embassy_sync::watch::Watch;
use embassy_time::{Duration, Instant, Ticker};

use panic_probe as _; // panic handler that works with probe

// Our modules
mod drivers {
    pub mod baro;
    pub mod crsf;
    pub mod dshot_bb_decode;
    pub mod dshot_bb_frame;
    pub mod dshot_bitbang;
    pub mod dshot_frame;
    pub mod icm42688;
    pub mod ism6hg256x;
    pub mod hmc5883l;
    pub mod ist8310;
    pub mod lis2mdl;
    pub mod mag;
    pub mod qmc5883l;
    pub mod qmc5883p;
    pub mod orientation;
    pub mod nmea;
    pub mod ubx;
    pub mod gps_adapt;
    pub mod ptgc12x;
    pub mod range;
    pub mod wt901b;
}
mod control {
    pub mod allocation;
    pub mod altitude;
    pub mod arm_origin;
    pub mod arming;
    pub mod attitude;
    pub mod cal_led;
    pub mod force_observer;
    pub mod indi;
    pub mod mag_cal;
    pub mod mixer;
    pub mod modes;
    pub mod mpc;
    pub mod online_id;
    pub mod pid;
    pub mod position;
    pub mod rotor;
    pub mod stack;
    pub mod sync_filter;
    pub mod traj_mpc;
    pub mod trajectory;
}
mod accel_mirror;
mod airframe;
mod airframes;
mod attitude_mekf;
mod estimation;
mod flight_log;
#[cfg(feature = "imu-capture")]
mod imu_capture;
#[cfg(feature = "imu-capture")]
mod imu_capture_hw;
mod gps_accel;
mod gps_latency;
mod imu_filter;
mod logger;
mod rc_task;

#[cfg(feature = "motor-test")]
mod motor_test;

// Solve-time bench for the MPC at a menu of horizons. It has its own entry
// point, as motor-test does, so the two cannot be combined.
#[cfg(feature = "mpc-bench")]
mod mpc_bench;
#[cfg(all(feature = "imu-capture", any(feature = "motor-test", feature = "mpc-bench")))]
compile_error!("imu-capture runs from the flight main(); enable it alone");
#[cfg(all(feature = "motor-test", feature = "mpc-bench"))]
compile_error!("motor-test and mpc-bench each provide main(); enable one");

// Plant characterisation. The record format and the profile are pure and
// host-tested (they are in lib.rs unconditionally, which is where their
// tests run); only the bench build links them, so the flight image does
// not carry a 48 KB capture buffer it never fills.
//
// Ungate these when flight logging to flash lands -- that is the case
// that needs a PlantSample written from the armed loop, and
// plant_log::RECORD_LEN is already one H7 flash word for it.
#[cfg(feature = "motor-test")]
mod plant_capture;
// The record format is shared by the bench capture and the flight
// blackbox, which still reads logs in it, so it is linked by whichever of
// them is enabled.
#[cfg(any(feature = "motor-test", feature = "blackbox", feature = "blackbox-dump"))]
mod plant_log;
#[cfg(any(feature = "blackbox", feature = "blackbox-dump"))]
mod blackbox;

mod persist {
    pub mod record;
    pub mod flash;
}

use attitude_mekf::{AttitudeMekf, G_MPS2, MekfParams};
use imu_filter::{ImuFilter, ImuFilterParams};
use control::arming::{ArmState, ArmingStateMachine};
use control::arm_origin::ArmOriginSync;
use control::cal_led::{led_on, CalLed};
use control::mag_cal::{CalCommand, MagCalibrator, DECLINATION_DEG};
use airframe::{Airframe, Source};
use control::mixer::AirmodeGate;
use control::modes::{CogGate, EntryState, FlightMode, ModeSelect, NavEvent, NavInputs, PosEstimate};
use control::force_observer::ForceInput;
use control::mpc::{MPC_DT, MPC_PERIOD_US};
use control::online_id::Identified;
use control::stack::{InnerInput, InnerKind, InnerLoop, OuterLoop, Setpoint, Tuning};
use drivers::baro::{self, BaroSample};
use drivers::crsf::RcChannels;
use drivers::dshot_bb_decode::BbTelemetry;
use drivers::hmc5883l::Hmc5883l;
use drivers::ist8310::Ist8310;
use drivers::lis2mdl::Lis2mdl;
use drivers::mag::{MagError, MagSample, Orientation as MagOrientation};
use drivers::qmc5883l::Qmc5883l;
use drivers::qmc5883p::Qmc5883p;
use drivers::dshot_bitbang::DshotBitbang;
use drivers::dshot_frame::DshotFrame;
use drivers::icm42688::RawImu;
use drivers::nmea::{GpsData, NmeaParser};
use drivers::wt901b::{
    ImuData, UPDATED_ACCEL, UPDATED_ANGLE, UPDATED_GYRO, UPDATED_QUAT,
};
use estimation::{
    geodetic_to_local_ned, gps_velocity_ned, range_to_vertical, PosKf, PosKfParams, RangeFuse,
    RangeFusionParams,
};

// ---- Airframe ----
// The only place the firmware names an aircraft. To fly another, add a file
// to src/airframes and point these at it.

/// The aircraft this build flies.
const FLIGHT_AIRFRAME: Airframe = airframes::DEADCAT_7IN;
/// Its controllers and gains.
const FLIGHT_TUNING: Tuning = airframes::deadcat_7in::TUNING_INDI_LQR;

const FLIGHT_IMU_FILTER: ImuFilterParams =
    ImuFilterParams { gyro_fc_hz: FLIGHT_TUNING.gyro_fc_hz, ..ImuFilterParams::DEFAULT };

// ---- Flight modes ----


// ---- GPS rescue parameters ----

// ---- Failsafe descent (no GPS home) ----

// ---- DShot configuration ----
/// Set `true` for bidir DShot (line idles HIGH, telemetry-request bit
/// set, inverted CRC, and a sampled RX phase after each frame).
/// Must match the ESC's EEPROM config from BLHeli/BlueJay/AM32. When
/// false the driver runs the plain non-bidir TX-only path.
///
/// This flag is load-bearing beyond telemetry: with bidir the ESC drives
/// the line low to reply, so the RX phase (which puts the pins back to
/// INPUT) must run after *every* frame. Skipping it would leave our
/// push-pull output fighting the ESC. Hence the `if DSHOT_BIDIR` branches
/// in `control_loop` rather than an unconditional `send()`.
const DSHOT_BIDIR: bool = true;

// INDI and the rotor-speed loop act on measured rotor speed.
const _: () = assert!(
    DSHOT_BIDIR
        || (matches!(FLIGHT_TUNING.stack.inner, InnerKind::Pid) && FLIGHT_TUNING.rotor_tau_s == 0.0),
    "FLIGHT_TUNING needs rotor telemetry: set DSHOT_BIDIR"
);

/// Rate of the IMU and the inner loop, Hz.
const INNER_HZ: f32 = 8000.0;

// ---- Interrupt bindings ----

// USART6 is owned by `logger::init_usart6()` (raw register TX for defmt)
// — no Embassy interrupt handler needed here.
bind_interrupts!(struct Irqs {
    USART1 => usart::InterruptHandler<peripherals::USART1>;
    UART5 => usart::InterruptHandler<peripherals::UART5>;
    UART7 => usart::InterruptHandler<peripherals::UART7>;
});

// ---- Shared state between tasks ----
// Signals are "latest value wins" — perfect for real-time sensor data.

/// Latest IMU data from the WT901B task (fused angles + raw rates).
static IMU_DATA: Signal<CriticalSectionRawMutex, ImuData> = Signal::new();

/// Latest raw samples from the ICM-42688P dual-IMU task (body-frame NED,
/// averaged across both sensors when both are online).
/// Consumed at ~8 kHz by the MEKF attitude filter.
static RAW_IMU: Signal<CriticalSectionRawMutex, RawImu> = Signal::new();

/// Dedicated signal for the navigation task so it doesn't steal IMU_DATA from the fast inner loop.
static IMU_DATA_FOR_NAV: Signal<CriticalSectionRawMutex, ImuData> = Signal::new();

/// Command output from the 100 Hz navigation outer loop, read by the 8 kHz fast inner loop.
#[derive(Clone, Copy)]
pub struct OuterLoopCommand {
    pub thrust: f32,
    pub setpoint: Setpoint,
    pub armed: bool,
    /// For the flight log: velocity NED, m/s, height, m, and whether GPS is
    /// fresh.
    pub motion: ([f32; 3], f32, bool),
}

/// Distance of an identified multiple from 1 that is worth a warning.
const ID_WARN: f32 = 0.3;

/// `InnerLoop::thrust_fraction`, as f32 bits. control_loop writes it at
/// 8 kHz; navigation_task's force observer reads it at 100 Hz.
static ROTOR_THRUST: core::sync::atomic::AtomicU32 = core::sync::atomic::AtomicU32::new(0);

static OUTER_CMD: Watch<CriticalSectionRawMutex, OuterLoopCommand, 2> = Watch::new();


/// Counters for the ICM monitor task. Live regardless of whether the
/// read task is making progress, so a silent INT pin still shows up
/// as `0 samples/s, 0 errors/s` instead of no log at all.
static ICM_SAMPLES: core::sync::atomic::AtomicU32 = core::sync::atomic::AtomicU32::new(0);
static ICM_ERRORS: core::sync::atomic::AtomicU32 = core::sync::atomic::AtomicU32::new(0);
/// Monotonic count of samples published to RAW_IMU. Never reset, unlike
/// ICM_SAMPLES, so each consumer can difference it over its own window
/// and report how many samples it missed. RAW_IMU and IMU_DATA are
/// latest-value Signals: a consumer that falls behind loses samples
/// without any other trace.
static IMU_SEQ: core::sync::atomic::AtomicU32 = core::sync::atomic::AtomicU32::new(0);

/// Per-sensor diagnostic snapshots. Updated at ~1 Hz by the dual read
/// task so the monitor can log individual IMU1 / IMU2 values alongside
/// the fused output for cross-sensor validation.
#[derive(Clone, Copy, Debug, defmt::Format)]
struct ImuDiag {
    /// Body-frame accel (g) from IMU1
    a1: [f32; 3],
    /// Body-frame accel (g) from IMU2
    a2: [f32; 3],
    /// Body-frame gyro (dps) from IMU1
    g1: [f32; 3],
    /// Body-frame gyro (dps) from IMU2
    g2: [f32; 3],
    /// Fused accel (g)
    a_fused: [f32; 3],
    /// Fused gyro (dps)
    g_fused: [f32; 3],
    /// Temp °C from IMU1 / IMU2
    t1: f32,
    t2: f32,
}
static IMU_DIAG: Signal<CriticalSectionRawMutex, ImuDiag> = Signal::new();

/// Latest GPS data from the GPS task
static GPS_DATA: Signal<CriticalSectionRawMutex, GpsData> = Signal::new();

/// Parallel GPS signal dedicated to `pos_kf_task`. The NMEA task
/// publishes to both so the 200 Hz control loop and the KF task don't
/// race each other for the same single-shot sample.
static GPS_DATA_FOR_KF: Signal<CriticalSectionRawMutex, GpsData> = Signal::new();

/// Latest baro sample (pressure_pa + temperature_c) from the baro task.
/// Consumed by `pos_kf_task` to drive the position-KF `update_baro`.
static BARO_DATA: Signal<CriticalSectionRawMutex, BaroSample> = Signal::new();

/// Range measurements (see `drivers::range`) from `rangefinder_task`, in
/// arrival order, drained every tick by `pos_kf_task`. A queue rather than
/// a latest-value Signal: with the range module, 100 Hz TFmini Plus
/// samples would otherwise overwrite the ~3 Hz PTGC-12X ones. 16 deep is
/// ~150 ms of module output; overflow drops new samples and is counted.
static RANGE_DATA: embassy_sync::channel::Channel<
    CriticalSectionRawMutex,
    drivers::range::RangeSample,
    16,
> = embassy_sync::channel::Channel::new();

/// Latest LIS2MDL magnetometer sample (body-frame, oriented). Signalled
/// by the baro task at 100 Hz (the chip's continuous-mode ODR — the
/// The magnetometer shares the I2C2 bus with the baro and is owned by the same
/// task so no bus arbitration is needed). Consumed by `mekf_task`
/// where it feeds `AttitudeMekf::update_mag`, making yaw observable.
/// Absent when the breakout failed to init — `mekf_task` simply runs
/// without the mag update branch in that case.
static MAG_DATA: Signal<CriticalSectionRawMutex, MagSample> = Signal::new();

/// Latest fused IMU data intended for the position KF (*separate* from
/// `IMU_DATA`, which the control loop already consumes). Signalled by
/// `mekf_task` on its 100 Hz accel-update branch — paying one extra
/// signal-write every 80th sample is cheap and avoids consumer
/// contention with the control loop on `IMU_DATA`.
static IMU_DATA_FOR_KF: Signal<CriticalSectionRawMutex, ImuData> = Signal::new();


static POS_ESTIMATE: Signal<CriticalSectionRawMutex, PosEstimate> = Signal::new();

/// Fired by `navigation_task` on the Disarmed→Armed transition. The
/// `pos_kf_task` consumes this to latch the baro reference pressure
/// against the current sample (so `altitude_up` reads ~0 at arm) and
/// to zero the KF's vertical state. Position-NED is left untouched so
/// any GPS-home anchoring is preserved.
static ARM_LATCH: Signal<CriticalSectionRawMutex, ()> = Signal::new();

/// Magnetometer-cal lifecycle: navigation task → mekf task.
static CAL_CONTROL: Signal<CriticalSectionRawMutex, CalCommand> = Signal::new();
/// Completed cal to persist (disarmed): mekf task → persist task.
static CAL_SAVE: Signal<CriticalSectionRawMutex, persist::record::Config> = Signal::new();
/// Trusted true heading from GPS COG (rad): navigation task → mekf task.
static YAW_COG: Signal<CriticalSectionRawMutex, f32> = Signal::new();
/// Horizontal acceleration from GPS Doppler velocity (world NED, m/s²):
/// pos_kf_task → mekf task.
///
/// Gives the attitude estimator an acceleration reference INDEPENDENT of
/// its own attitude, so the accel update can be corrected back to reading
/// gravity. Independence is the point: a_world (computed below for the KF)
/// is R(q)·f_body + g, and subtracting THAT cancels to exactly the
/// predicted gravity, silently disabling the update. See gps_accel.rs.
static GPS_ACCEL_NED: Signal<CriticalSectionRawMutex, [f32; 2]> = Signal::new();
/// Each accepted GPS velocity fix for gps_accel::MatchedForce: [vn, ve], m/s,
/// and the receiver's time of it, ms, wrapping. A time and not an interval, so
/// that a fix overwritten before it is read costs nothing but itself.
static GPS_VEL_FIX: Signal<CriticalSectionRawMutex, ([f32; 2], u32)> = Signal::new();
/// Whether GPS_ACCEL_NED is currently backed by fresh fixes:
/// pos_kf_task -> control loop.
///
/// Separate from the Signal above, and an atomic rather than a Signal,
/// because the two have opposite consumption semantics. The MEKF wants the
/// value once per publication; the control loop wants the CURRENT state on
/// every one of its own ticks, and a Signal that has already been taken
/// reads as absent, which here would mean "GPS lost".
///
/// Gates the position controller's tilt limit. See gps_accel.rs and
/// control::position::PositionGains::max_tilt_rad_degraded.
static GPS_ACCEL_FRESH: core::sync::atomic::AtomicBool =
    core::sync::atomic::AtomicBool::new(false);
/// Set by the IMU read task when any raw accelerometer sample sits at full
/// scale; swapped back to false by mekf_task once per accel-update window.
/// A clipped window's mean is biased, so the accel update is skipped.
static ACCEL_CLIPPED: core::sync::atomic::AtomicBool =
    core::sync::atomic::AtomicBool::new(false);
/// Whether the aircraft is armed: navigation task -> mekf_task. Gates the
/// estimator mechanisms that assume powered flight (the thrust-axis
/// specific-force invariant and thrust-axis aiding), which are wrong on the
/// bench, upside down, or during mag calibration.
static ARMED_FLAG: core::sync::atomic::AtomicBool =
    core::sync::atomic::AtomicBool::new(false);
/// Whether the most recent accel-update window was invalid (clipped, or
/// failing the specific-force invariant): mekf_task -> pos_kf_task, which
/// then coasts its predict on zero acceleration with
/// PosKfParams::coast_sigma_a instead of integrating the bad reading.
static KF_ACCEL_CLIPPED: core::sync::atomic::AtomicBool =
    core::sync::atomic::AtomicBool::new(false);
/// The MEKF heading has been anchored to true north by the magnetometer:
/// mekf_task -> pos_kf_task. Until then yaw is relative to the boot
/// heading, and accel_mirror (which needs a known heading) does not run.
static HEADING_ANCHORED: core::sync::atomic::AtomicBool =
    core::sync::atomic::AtomicBool::new(false);
/// GPS velocity-path latency in use for the delay-matched compensation,
/// ms: pos_kf_task (gps_latency::LatencyTracker) -> mekf_task.
static GPS_COMP_LATENCY_MS: core::sync::atomic::AtomicU32 =
    core::sync::atomic::AtomicU32::new(0);
/// A newly learned latency to persist (disarmed), ms, with the receiver
/// it was learned with: pos_kf_task -> persist task.
static LATENCY_SAVE: Signal<CriticalSectionRawMutex, (u16, persist::record::GpsSignature)> = Signal::new();
/// The GPS receiver's signature, once identified: gps_task -> pos_kf_task.
static GPS_SIGNATURE: Signal<CriticalSectionRawMutex, persist::record::GpsSignature> = Signal::new();
/// Flight samples awaiting a flash write: control loop → persist task.
///
/// A bounded channel, and the control loop uses `try_send` so a slow or
/// full flash never stalls the 8 kHz loop -- the whole point of staging
/// in RAM. Overruns are counted and reported rather than silently
/// dropping samples, because a log with invisible holes in it fits a
/// wrong model just as confidently as a complete one.
///
/// 128 records is 8 KB, 0.64 s of buffer at the default 200 Hz. Flash
/// programs a 32-byte word in ~90 us, so the drain is ~350 KB/s against
/// 12.8 KB/s of inflow; the margin is for erase-induced stalls elsewhere,
/// not for steady state.
#[cfg(feature = "blackbox")]
static BLACKBOX_LOG: embassy_sync::channel::Channel<
    CriticalSectionRawMutex,
    flight_log::FlightSample,
    128,
> = embassy_sync::channel::Channel::new();

/// Samples the control loop could not hand over because the channel was
/// full. Reported with the telemetry summary.
#[cfg(feature = "blackbox")]
static BLACKBOX_DROPPED: core::sync::atomic::AtomicU32 =
    core::sync::atomic::AtomicU32::new(0);

/// Boot-loaded calibration: main → mekf task.
static STORED_CAL: Signal<CriticalSectionRawMutex, persist::record::Config> = Signal::new();
/// Cal-feedback LED phase: mekf task → blink task. Watch so the renderer
/// can poll the current phase every tick without consuming it.
static CAL_LED: Watch<CriticalSectionRawMutex, CalLed, 2> = Watch::new();



// RC signals are defined in rc_task.rs:
// rc_task::RC_CHANNELS, rc_task::RC_LINK, rc_task::RC_LAST_SEEN

// ---- Fast (interrupt-driven) executor ----

/// Runs the 8 kHz chain: IMU read, MEKF, rate loop, DShot.
///
/// The thread-mode executor is cooperative, so any task that computes
/// without an `.await` (the MPC solve in `navigation_task`, flash writes
/// in `persist_task`) used to hold this chain off for its whole duration.
/// Tasks here preempt thread mode instead.
///
/// Priority P6 must be numerically higher (less urgent) than every
/// interrupt these tasks wait on. embassy-stm32 leaves the DMA streams
/// (`Config::dma_interrupt_priority`, default P0) and the TIM5 time
/// driver (never set, so P0) at P0, which satisfies that.
///
/// Flash programming and erase hold up only the task that asked for them:
/// `Flash::blocking_write` and `blocking_erase` in embassy-stm32 0.4.0 use
/// the unlocked calls, and bank 2 is written while code runs from bank 1.
/// The per-region API, which this firmware does not use, masks interrupts.
#[cfg(not(any(feature = "motor-test", feature = "mpc-bench")))]
static EXECUTOR_FAST: InterruptExecutor = InterruptExecutor::new();

/// Interrupt vector borrowed to drive EXECUTOR_FAST. The DCMI peripheral
/// is not pinned out on this board and is never enabled, so the vector
/// fires only when the executor pends it.
#[cfg(not(any(feature = "motor-test", feature = "mpc-bench")))]
#[interrupt]
unsafe fn DCMI() {
    unsafe { EXECUTOR_FAST.on_interrupt() }
}

#[cfg(not(any(feature = "motor-test", feature = "mpc-bench")))]
const FAST_EXECUTOR_PRIORITY: Priority = Priority::P6;

// ---- Main entry point ----

/// STM32H743 clock tree for the DAKEFPV (8 MHz HSE → 480 MHz SYSCLK).
/// Shared by the flight and motor-test entry points so the clock config
/// can never drift between them.
fn board_config() -> embassy_stm32::Config {
    //   HSE 8 MHz → PLL_N=120 → VCO 960 MHz; PLL_P=2 → 480 MHz SYSCLK;
    //   PLL_Q=20 → 48 MHz USB. AHB 240 MHz; APB* 120 MHz (timers 240 MHz).
    use embassy_stm32::rcc::{
        AHBPrescaler, APBPrescaler, Hse, HseMode, Pll, PllMul, PllDiv, PllPreDiv,
        PllSource, Sysclk, VoltageScale,
    };
    let mut config = embassy_stm32::Config::default();
    config.rcc.hse = Some(Hse {
        freq: Hertz(8_000_000),
        mode: HseMode::Oscillator,
    });
    config.rcc.pll1 = Some(Pll {
        source: PllSource::HSE,
        prediv: PllPreDiv::DIV1,
        mul: PllMul::MUL120,
        divp: Some(PllDiv::DIV2),
        divq: Some(PllDiv::DIV20),
        divr: None,
    });
    config.rcc.sys = Sysclk::PLL1_P;
    config.rcc.ahb_pre = AHBPrescaler::DIV2;
    config.rcc.apb1_pre = APBPrescaler::DIV2;
    config.rcc.apb2_pre = APBPrescaler::DIV2;
    config.rcc.apb3_pre = APBPrescaler::DIV2;
    config.rcc.apb4_pre = APBPrescaler::DIV2;
    config.rcc.voltage_scale = VoltageScale::Scale0;
    config
}

/// Core clock in Hz, for converting DWT cycle counts to seconds.
///
/// This is SYSCLK (`PLL1_P`, 480 MHz above), *not* AHB — the M7 core and the
/// DWT counter run ahead of the 240 MHz bus. Must track `board_config`: an
/// error here scales every measured `dt` by the same factor, which is exactly
/// the failure the measurement replaces.
#[cfg(feature = "firmware")]
const CORE_HZ: f32 = 480_000_000.0;

/// Microseconds since `start`, a DWT cycle count. Wraps after 8.9 s, so
/// only for short intervals. Wall time: on thread-mode tasks it includes
/// any time EXECUTOR_FAST preempted them.
#[cfg(feature = "firmware")]
fn dwt_elapsed_us(start: u32) -> u32 {
    cortex_m::peripheral::DWT::cycle_count().wrapping_sub(start) / (CORE_HZ as u32 / 1_000_000)
}

/// Bench motor-test entry point — drives DShot directly, no flight stack.
#[cfg(feature = "motor-test")]
#[embassy_executor::main]
async fn main(_spawner: Spawner) {
    let p = embassy_stm32::init(board_config());

    // D-cache off for DMA coherency (DShot is DMA-driven).
    let mut core = cortex_m::Peripherals::take().unwrap();
    core.SCB.disable_dcache(&mut core.CPUID);

    // defmt over USART6 (PC6), same as the flight path.
    logger::init_usart6();

    motor_test::run(p).await;
}

/// MPC solve-time bench entry point: times the solver at a menu of horizons
/// and halts. No DShot, no sensors, no flight stack.
#[cfg(feature = "mpc-bench")]
#[embassy_executor::main]
async fn main(_spawner: Spawner) {
    let _p = embassy_stm32::init(board_config());

    // The same core configuration as the flight entry, so the timings
    // represent flight: D-cache off, DWT cycle counter on.
    let mut core = cortex_m::Peripherals::take().unwrap();
    core.SCB.disable_dcache(&mut core.CPUID);
    core.DCB.enable_trace();
    core.DWT.enable_cycle_counter();

    logger::init_usart6();

    mpc_bench::run(CORE_HZ).await;
}

#[cfg(not(any(feature = "motor-test", feature = "mpc-bench")))]
#[embassy_executor::main]
async fn main(spawner: Spawner) {
    let p = embassy_stm32::init(board_config());

    // Disable D-cache as early as possible
    let mut core = cortex_m::Peripherals::take().unwrap();
    core.SCB.disable_dcache(&mut core.CPUID);

    // DWT cycle counter, used for every interval shorter than a few ms:
    // control_loop and mekf_task dt, and the MPC and navigation-loop
    // timings. embassy-time ticks at 8 kHz (see Cargo.toml), so Instant
    // resolves only 125 µs. DWT counts core cycles, so at 480 MHz it
    // resolves 2.08 ns and costs no peripheral read.
    core.DCB.enable_trace();
    core.DWT.enable_cycle_counter();

    // Bring up USART6 TX (PC6) for defmt output before anything else
    // so the first defmt::info! below actually lands on the wire.
    logger::init_usart6();

    // Load persisted config (sub-project A). None ⇒ uncalibrated defaults,
    // identical to prior behaviour. Read once here, before control loops.
    let mut cfg_flash = persist::flash::driver(p.FLASH);
    let config = persist::flash::read(&mut cfg_flash).unwrap_or_default();
    defmt::info!(
        "persist: mag_calibrated={} decl={=f32}rad hard_iron=[{=f32},{=f32},{=f32}]",
        config.mag_calibrated,
        config.declination_rad,
        config.mag_hard_iron_ut[0],
        config.mag_hard_iron_ut[1],
        config.mag_hard_iron_ut[2],
    );
    match config.gps_latency {
        Some((ms, sig)) => defmt::info!(
            "persist: stored GPS latency {=u16} ms (protocol {=u8}, {=u32} baud, {=u16} ms interval, chip ID {=[u8]:02x})",
            ms,
            sig.protocol,
            sig.baud,
            sig.interval_ms,
            &sig.id[..sig.id_len as usize],
        ),
        None => defmt::info!("persist: no stored GPS latency"),
    }

    // ---- Airframe ----
    // Refuse to go further with a description the controllers cannot fly;
    // DShot has not started. Then name the figures that are not
    // measurements, so a bench log records what the gains rest on.
    if let Err(e) = FLIGHT_AIRFRAME.validate() {
        defmt::panic!("airframe {}: {}", FLIGHT_AIRFRAME.name, e);
    }
    defmt::info!(
        "airframe {}: {=f32} kg, hover throttle {=f32}",
        FLIGHT_AIRFRAME.name,
        FLIGHT_AIRFRAME.mass,
        FLIGHT_AIRFRAME.hover_throttle(),
    );
    for (figure, source) in FLIGHT_AIRFRAME.sources.entries() {
        if source != Source::Measured {
            defmt::info!("airframe: {} is not measured ({})", figure, source);
        }
    }

    // ---- Raw IMU capture ----
    // Before anything else is spawned: no RC, no arming and no DShot, so
    // this build cannot turn a motor. Same pins and mounting as the flight
    // build below.
    #[cfg(feature = "imu-capture")]
    {
        use drivers::icm42688::{Icm42688, Orientation};
        use embassy_stm32::gpio::{Level, Output, Speed};
        use embassy_stm32::spi::{Config as SpiConfig, Spi};

        let mut spi_cfg = SpiConfig::default();
        spi_cfg.frequency = embassy_stm32::time::Hertz(10_000_000);
        let spi1 = Spi::new(p.SPI1, p.PA5, p.PA7, p.PA6, p.DMA2_CH3, p.DMA2_CH0, spi_cfg);
        let cs1 = Output::new(p.PA4, Level::High, Speed::VeryHigh);
        let imu1 = match Icm42688::new(spi1, cs1, Orientation::Roll180).await {
            Ok(d) => d,
            Err(e) => defmt::panic!("IMU1 init failed: {:?}", e),
        };
        let spi4 = Spi::new(p.SPI4, p.PE12, p.PE14, p.PE13, p.DMA1_CH0, p.DMA1_CH1, spi_cfg);
        let cs2 = Output::new(p.PB1, Level::High, Speed::VeryHigh);
        let imu2 = match Icm42688::new(spi4, cs2, Orientation::Pitch180).await {
            Ok(d) => Some(d),
            Err(e) => {
                defmt::warn!("IMU2 init failed: {:?} -- IMU1 only", e);
                None
            }
        };
        imu_capture_hw::run(imu1, imu2).await;
    }

    // ---- Blackbox dump ----
    // Before anything else is spawned. The dump writes tens of thousands
    // of lines, far faster than 115200 baud drains them, so the logger's
    // ring stays full and every line busy-waits inside a critical
    // section; nothing else can usefully run during it -- and an
    // aircraft must not be armable while interrupts are held off for
    // minutes. It halts afterwards rather than continuing to boot.
    #[cfg(feature = "blackbox-dump")]
    {
        let mut bb = blackbox::Blackbox::open(&mut cfg_flash);
        let used = bb.used();
        if used == 0 {
            defmt::info!("blackbox: empty — nothing to dump");
        } else if bb.is_old_format() {
            defmt::info!("PLANT_HEADER,{=str}", plant_log::CSV_HEADER);
            for i in 0..used {
                match bb.read_old(&mut cfg_flash, i) {
                    Ok(s) => defmt::info!(
                        "PLANT,{=u32},{=u16},{=u16},{=u16},{=u16},{=u16},{=u16},{=u16},{=u16},{=i16},{=i16},{=i16}",
                        s.t_ms,
                        s.cmd[0], s.cmd[1], s.cmd[2], s.cmd[3],
                        s.period_us[0], s.period_us[1], s.period_us[2], s.period_us[3],
                        s.gyro_dps10[0], s.gyro_dps10[1], s.gyro_dps10[2],
                    ),
                    Err(e) => defmt::error!("blackbox: read failed at {=usize}: {:?}", i, e),
                }
            }
            defmt::info!("PLANT_END ({=usize} records)", used);
        } else {
            // Raw bytes: the host decodes them with flight_log::parse_line.
            for i in 0..used {
                match bb.read(&mut cfg_flash, i) {
                    Ok(b) => defmt::info!("FLIGHT,{=[u8; 64]:02x}", b),
                    Err(e) => defmt::error!("blackbox: read failed at {=usize}: {:?}", i, e),
                }
            }
            defmt::info!("FLIGHT_END ({=usize} records)", used);
        }

        // Erase only after the dump has been fully transmitted. flush()
        // matters: defmt buffers, and erasing while the tail of the log
        // is still in flight would destroy data that never arrived.
        defmt::flush();
        match bb.erase_all(&mut cfg_flash) {
            Ok(()) => defmt::info!("blackbox: erased, ready to record"),
            Err(e) => defmt::error!("blackbox: erase failed {:?} — log NOT cleared", e),
        }
        defmt::info!("blackbox-dump build: halting. Flash a flight build to fly.");
        loop {
            embassy_time::Timer::after(embassy_time::Duration::from_secs(60)).await;
        }
    }

    #[cfg(feature = "persist-selftest")]
    {
        // Two-boot protocol:
        //   Boot 1 (blank sector): `config` read above is the default
        //   (mag_calibrated=false). We then write the marker below.
        //   Boot 2 (after power-cycle): the read above returns the marker
        //   (mag_calibrated=true, decl=0.1234), proving persistence.
        if config.mag_calibrated && (config.declination_rad - 0.1234).abs() < 1e-4 {
            defmt::info!("persist-selftest: PASS — marker survived reboot");
        } else {
            defmt::warn!("persist-selftest: no marker yet — writing it now, power-cycle to verify");
            let marker = persist::record::Config {
                mag_hard_iron_ut: [1.0, 2.0, 3.0],
                declination_rad: 0.1234,
                mag_calibrated: true,
                gps_latency: config.gps_latency,
            };
            match persist::flash::write(&mut cfg_flash, &marker) {
                Ok(()) => defmt::info!("persist-selftest: marker written OK"),
                Err(e) => defmt::error!("persist-selftest: write failed {:?}", e),
            }
        }
    }

    // Hand the boot calibration to the MEKF and the flash handle to the
    // persist task (which writes future cals while disarmed).
    STORED_CAL.signal(config);
    spawner.spawn(persist_task(cfg_flash, config)).unwrap();

    // ---- Status LED Heartbeat ----
    // DAKEFPVH743 has LED0 on PD10 (active low). We spawn a quick blink
    // task so we have an immediate visual indicator that the firmware
    // has booted and is running, without needing to check the UART logs.
    use embassy_stm32::gpio::{Level, Output, Speed};
    let led = Output::new(p.PD10, Level::High, Speed::Low);
    spawner.spawn(blink_task(led)).unwrap();

    defmt::info!("Flight controller starting");

    // ---- Configure and spawn the RC receiver task ----
    // CRSF on UART5 RX (PB5), 416666 baud — R5 pad on the DAKEFPVH743
    // (SERIAL5, the board's dedicated RC input port).
    let rc_uart = UartRx::new(
        p.UART5,
        Irqs,
        p.PB5,      // RX pin (UART5)
        p.DMA1_CH5, // UART5_RX DMA
        rc_task::crsf_uart_config(),
    )
    .unwrap();

    spawner.spawn(rc_task::run(rc_uart)).unwrap();
    defmt::info!("RC task spawned");



    // ---- Fast executor ----
    // Started before anything is spawned on it. The priority must be set
    // before start(), which enables the vector.
    interrupt::DCMI.set_priority(FAST_EXECUTOR_PRIORITY);
    let fast = EXECUTOR_FAST.start(interrupt::DCMI);

    // ---- Dual ICM-42688P IMUs (timer-polled 8 kHz reads) ----
    // IMU1 on SPI1: SCK=PA5, MISO=PA6, MOSI=PA7, CS=PA4  (ROTATION_ROLL_180)
    // IMU2 on SPI4: SCK=PE12, MISO=PE13, MOSI=PE14, CS=PB1 (ROTATION_PITCH_180)
    // Both sensors are read back-to-back and averaged for √2 noise reduction.
    // No EXTI pins are mapped on this board, so we use an 8 kHz ticker.
    {
        use drivers::icm42688::Orientation;
        use embassy_stm32::gpio::{Level, Output, Speed};
        use embassy_stm32::spi::{Config as SpiConfig, Spi};
        use embassy_stm32::time::Hertz;

        let mut spi_cfg = SpiConfig::default();
        spi_cfg.frequency = Hertz(10_000_000);

        // ---- IMU1 (SPI1) ----
        let spi1 = Spi::new(
            p.SPI1, p.PA5,      // SCK
            p.PA7,      // MOSI
            p.PA6,      // MISO
            p.DMA2_CH3, // SPI1_TX
            p.DMA2_CH0, // SPI1_RX
            spi_cfg,
        );
        let cs1 = Output::new(p.PA4, Level::High, Speed::VeryHigh);

        match drivers::icm42688::Icm42688::new(spi1, cs1, Orientation::Roll180).await {
            Ok(imu1) => {
                defmt::info!("ICM-42688P IMU1 (SPI1, Roll180) initialised OK");

                // ---- IMU2 (SPI4) ----
                let spi4 = Spi::new(
                    p.SPI4, p.PE12,     // SCK
                    p.PE14,     // MOSI
                    p.PE13,     // MISO
                    p.DMA1_CH0, // SPI4_TX
                    p.DMA1_CH1, // SPI4_RX
                    spi_cfg,
                );
                let cs2 = Output::new(p.PB1, Level::High, Speed::VeryHigh);

                match drivers::icm42688::Icm42688::new(spi4, cs2, Orientation::Pitch180).await {
                    Ok(imu2) => {
                        defmt::info!("ICM-42688P IMU2 (SPI4, Pitch180) initialised OK");
                        fast.spawn(dual_icm_read_task(imu1, imu2)).unwrap();
                    }
                    Err(e) => {
                        defmt::warn!("ICM-42688P IMU2 init failed: {:?} — running single-IMU", e);
                        fast.spawn(single_icm_read_task(imu1)).unwrap();
                    }
                }

                spawner.spawn(icm_monitor_task()).unwrap();
                // On the fast executor: control_loop waits on the IMU_DATA
                // this task publishes, so the rate loop can run no faster
                // or more reliably than the MEKF does.
                fast.spawn(mekf_task()).unwrap();
            }
            Err(e) => {
                defmt::error!("ICM-42688P IMU1 init failed: {:?} — NO IMU AVAILABLE", e);
            }
        }
    }

    // ---- Baro + mag on I2C2 (SPL06/DPS310/BMP280 auto-detected) ----
    // The board's ONLY I2C bus. Betaflight's DAKEFPVH743 target defines
    // just I2C2 (PB10/PB11) and puts both BARO_I2C_INSTANCE and
    // MAG_I2C_INSTANCE on it, so the SDA/SCL pads are this bus.
    // SCL=PB10, SDA=PB11. Blocking mode.
    //
    // The task owns the raw peripherals (not a pre-built I2c) so it can
    // drop the driver and bitbang SCL to unstick the bus when the STM32
    // I2C peripheral latches BUSY/ARLO — observed mid-run in the field.
    spawner.spawn(baro_task(p.I2C2, p.PB10, p.PB11)).unwrap();
    spawner.spawn(pos_kf_task(config.gps_latency)).unwrap();

    // ---- Configure and spawn the GPS task ----
    // GPS on USART1 TX=PA9 RX=PA10. SERIAL1 / T1+R1 pads — the board's
    // dedicated GPS connector. Opened at the factory 9600 so the module
    // can be found; `gps_task` then negotiates UBX at 115200 and moves
    // this UART with it. See `drivers::ubx::configure`.
    //
    // configure() probes 115200, 9600 and 38400 — the two u-blox factory
    // defaults plus wherever a previous boot left it. Anything else
    // reports silence and falls back to NMEA.
    let gps_uart_config = {
        let mut c = usart::Config::default();
        c.baudrate = 9600;
        c
    };

    let gps_uart = Uart::new(
        p.USART1,
        p.PA10, // RX
        p.PA9,  // TX
        Irqs,
        p.DMA2_CH6, // TX DMA
        p.DMA2_CH1, // RX DMA
        gps_uart_config,
    )
    .unwrap();

    // TX is kept now: it used to be dropped, which meant the module
    // could not be configured at all and was stuck on factory-default
    // NMEA at 9600. See gps_task.
    let (gps_tx, gps_rx) = gps_uart.split();
    spawner.spawn(gps_task(gps_tx, gps_rx)).unwrap();
    defmt::info!("GPS task spawned (probing for UBX, NMEA fallback)");

    // ---- PTGC-12X laser rangefinder on UART7 (T7=PE8, R7=PE7) ----
    // Optional hardware. Presence is detected inside the task, so an
    // absent module costs no boot time. RX is pulled up so an unwired
    // R7 pad idles high instead of floating into framing errors.
    let lrf_uart_config = {
        let mut c = usart::Config::default();
        c.baudrate = drivers::ptgc12x::BAUD;
        c.rx_pull = embassy_stm32::gpio::Pull::Up;
        c
    };
    let lrf_uart = Uart::new(
        p.UART7,
        p.PE7, // RX (R7 pad) <- module TXD (pin 4)
        p.PE8, // TX (T7 pad) -> module RXD (pin 5)
        Irqs,
        p.DMA1_CH3, // TX DMA
        p.DMA1_CH2, // RX DMA
        lrf_uart_config,
    )
    .unwrap();
    let (lrf_tx, lrf_rx) = lrf_uart.split();
    spawner.spawn(rangefinder_task(lrf_tx, lrf_rx)).unwrap();

    // DShot ESC outputs, bit-banged on PA0..PA3 (M1..M4). TIM1 is a pacer
    // only — it drives no pin; DMA2_CH2 writes BSRR words to GPIOA at each
    // update event. One port, so one buffer and one stream for all four.
    let dshot = DshotBitbang::new(
        p.TIM1,
        p.DMA2_CH2,
        p.PA0, // M1
        p.PA1, // M2
        p.PA2, // M3
        p.PA3, // M4
        DSHOT_BIDIR,
    );

    // ---- Run the 50 Hz outer loop as a spawned task ----
    spawner.spawn(navigation_task()).unwrap();

    // ---- Fast 8 kHz inner loop, on the interrupt executor ----
    fast.spawn(control_loop(dshot)).unwrap();

    // Everything is spawned; main has nothing left to do.
    core::future::pending::<()>().await;
}

// ---- Heartbeat Task ----

#[embassy_executor::task]
async fn blink_task(mut led: embassy_stm32::gpio::Output<'static>) {
    let mut rx = CAL_LED.receiver().unwrap();
    let mut phase = CalLed::Idle;
    let mut phase_start = Instant::now();
    let mut ticker = Ticker::every(Duration::from_millis(25));
    loop {
        if let Some(new_phase) = rx.try_get() {
            // Reset the pattern clock only on a *variant* change, so
            // Calibrating(p) progress updates don't restart the blink.
            if core::mem::discriminant(&new_phase) != core::mem::discriminant(&phase) {
                phase_start = Instant::now();
            }
            phase = new_phase;
        }
        let elapsed = phase_start.elapsed().as_millis() as u32;
        if led_on(phase, elapsed) {
            led.set_low(); // active-low: ON
        } else {
            led.set_high(); // OFF
        }
        ticker.next().await;
    }
}

// ---- Persist Task ----
/// Best guess for the SE100 V2's IST8310: the chip is on the underside of
/// the module's board, so it is upside down relative to the unit. Roll180
/// and Pitch180 are both upside down and differ by 180 degrees of heading;
/// neither is verified. Confirm with a level heading test before trusting
/// heading, and correct it here.
const IST8310_SE100_ORIENTATION: MagOrientation = MagOrientation::Roll180;

/// QMC5883P mounting, as set from bench readings on 2026-09-19.
///
/// The module is ALSO physically rotated 90 degrees right from its
/// intended orientation (compass up, cable aft), because the chip sits
/// at 90 degrees to the module housing: heading read consistently ~90
/// degrees west of truth with the module mounted straight. This constant
/// therefore describes the mounting only in combination with that
/// physical rotation, not on its own.
///
/// `mag::Orientation` can now express 90-degree yaw steps (`Yaw90`,
/// `Yaw270`, and their flips), so the physical rotation can be undone in
/// firmware instead: mount the module straight and compose this value
/// with the appropriate yaw step. The enum is closed under composition,
/// so the result is always another single variant.
///
/// Still not confirmed against a full level heading sweep -- the value
/// was set from a consistent offset, not a per-axis check. A wrong value
/// here does not degrade yaw, it inverts or mirrors it.
const QMC5883P_ORIENTATION: MagOrientation = MagOrientation::Pitch180;

/// Whichever magnetometer is actually fitted.
///
/// Five are supported and they are not alternatives in the "pick one in
/// a config" sense -- they live on different boards, all of them wired
/// to the FC's SDA/SCL pads rather than mounted on it (the DAKEFPV H743
/// has no onboard compass). The LIS2MDL is a standalone breakout; the
/// Radiolink SE100 GPS module carries a QMC5883L, an HMC5883L or (V2,
/// the one on the bench) an IST8310 depending on revision, and they are
/// externally identical. The QMC5883P is a separate QST part, not a
/// revision of the QMC5883L: different address (0x2C), register map and
/// sensitivity, so it gets its own driver and its own probe branch.
/// Any of them may be plugged in on a given day, so
/// the honest thing is to ask the bus rather than to carry a build flag
/// someone will forget to flip.
///
/// Downstream sees only `MagSample`, so nothing past this enum knows or
/// cares which part answered.
enum Compass {
    Lis2mdl(Lis2mdl),
    Hmc5883l(Hmc5883l),
    Qmc5883l(Qmc5883l),
    Qmc5883p(Qmc5883p),
    Ist8310(Ist8310),
}

/// The shared I2C2 handle as the baro/mag task owns it: blocking master.
type MagBus<'a> = embassy_stm32::i2c::I2c<'a, embassy_stm32::mode::Blocking, embassy_stm32::i2c::Master>;

/// Which 7-bit addresses acknowledged during a bus scan.
///
/// Sixteen is far more than one FC bus will ever carry; the cap exists
/// so a shorted SDA (every address "answers") cannot overrun anything.
struct BusScan {
    addrs: [u8; 16],
    n: usize,
    /// A non-NACK error (timeout, arbitration loss) stopped the scan
    /// early. The bus itself is unhealthy and `addrs` is partial.
    fault: bool,
}

impl BusScan {
    fn addrs(&self) -> &[u8] {
        &self.addrs[..self.n]
    }
}

/// Knock on every valid 7-bit address and record who answers.
///
/// This is the agnostic half of mag detection. The three supported parts
/// sit at two addresses, the SE100 has changed part across revisions
/// without changing its label, and a probe that only tries the addresses
/// it expects reports "no magnetometer" for a live part at 0x0E just as
/// confidently as for an empty connector. Logging the ACK list first
/// means a wrong guess is diagnosable from the log alone.
///
/// One-byte reads, not zero-length writes: embassy's v2 I2C rejects
/// zero-length transfers, and a single register read is harmless to
/// every part known to sit on this bus (the baro's pointer, the QMC's
/// data register, the HMC's pointer -- all of which init rewrites).
fn scan_bus(i2c: &mut MagBus<'_>) -> BusScan {
    use embassy_stm32::i2c::Error as I2cError;
    let mut out = BusScan { addrs: [0; 16], n: 0, fault: false };
    // 0x00-0x07 and 0x78-0x7F are reserved (general call, 10-bit, etc.).
    for addr in 0x08u8..=0x77 {
        let mut b = [0u8; 1];
        match i2c.blocking_read(addr, &mut b) {
            Ok(()) => {
                if out.n < out.addrs.len() {
                    out.addrs[out.n] = addr;
                    out.n += 1;
                }
            }
            Err(I2cError::Nack) => {}
            Err(_) => {
                out.fault = true;
                break;
            }
        }
    }
    out
}

impl Compass {
    /// Scan the bus, then try a driver for each address that answered.
    ///
    /// Order: whatever is at 0x1E (a LIS2MDL breakout, or an HMC5883L)
    /// is tried before the SE100 parts (QMC5883L at 0x0D, IST8310 at
    /// 0x0C-0x0F). This is a convention, not a
    /// physical argument -- every candidate is on a cable, so if two are
    /// connected at once the LIS2MDL wins by address order alone. The
    /// intended flight fit is the SE100's compass, for its distance from
    /// the power wiring; if a LIS2MDL is ever left connected alongside
    /// it, this order is what needs revisiting.
    ///
    /// At 0x1E the two candidates are told apart by read-only identity
    /// registers before either driver writes anything: LIS2MDL WHO_AM_I
    /// (0x4F) == 0x40, HMC5883L ID A..C (0x0A..0x0C) == "H43". Their
    /// register maps do not overlap, so a mismatch on one is not evidence
    /// for the other; both are checked and both results are logged. The
    /// same at 0x0D, shared by the QMC5883L and one IST8310 address
    /// option: the IST8310 has a WHO_AM_I (0x00 == 0x10), the QMC does
    /// not, so the QMC's write-readback presence test runs first and the
    /// IST8310's ID read second.
    ///
    /// ORIENTATION IS UNVERIFIED. The IST8310 uses a best guess
    /// (IST8310_SE100_ORIENTATION) and the QMC5883P the intended mounting
    /// (QMC5883P_ORIENTATION); the rest are Identity. This firmware has never flown, and the mounting of
    /// the compass inside the SE100 relative to the airframe has not been
    /// checked on the bench. A wrong Orientation here does not degrade
    /// yaw, it inverts or mirrors it. Confirm against the magnitude and
    /// axis signs logged below before trusting heading.
    async fn probe(i2c: &mut MagBus<'_>) -> Option<Self> {
        use drivers::mag::{
            describe_addr, IST8310_ADDRS, LIS2MDL_OR_HMC5883L_ADDR, QMC5883L_ADDR, QMC5883P_ADDR,
        };

        let scan = scan_bus(i2c);
        if scan.fault {
            defmt::warn!("I2C2 scan: bus fault mid-scan (timeout/arbitration); list is partial");
        }
        if scan.n == 0 {
            defmt::warn!("I2C2 scan: nothing acknowledged 0x08-0x77 (not even the baro)");
        }
        for &a in scan.addrs() {
            defmt::info!("I2C2 scan: ACK @ 0x{=u8:02x} ({})", a, describe_addr(a));
        }

        let mut found: Option<Self> = None;

        if scan.addrs().contains(&LIS2MDL_OR_HMC5883L_ADDR) {
            match Lis2mdl::init(i2c, MagOrientation::Identity).await {
                Ok(d) => {
                    defmt::info!("Magnetometer: LIS2MDL online @ 100 Hz (I2C 0x1E)");
                    found = Some(Self::Lis2mdl(d));
                }
                Err(e) => defmt::info!("Magnetometer: 0x1E is not a LIS2MDL ({:?})", e),
            }
            if found.is_none() {
                match Hmc5883l::init(i2c, MagOrientation::Identity).await {
                    Ok(d) => {
                        defmt::info!("Magnetometer: HMC5883L online @ 75 Hz (I2C 0x1E, SE100)");
                        found = Some(Self::Hmc5883l(d));
                    }
                    Err(e) => {
                        let id = Hmc5883l::read_id(i2c).unwrap_or([0; 3]);
                        defmt::info!(
                            "Magnetometer: 0x1E is not an HMC5883L either ({:?}; ID regs 0x{=u8:02x} 0x{=u8:02x} 0x{=u8:02x}, want 48 34 33)",
                            e, id[0], id[1], id[2],
                        );
                    }
                }
            }
        }

        if found.is_none() && scan.addrs().contains(&QMC5883L_ADDR) {
            match Qmc5883l::init(i2c, MagOrientation::Identity).await {
                Ok(d) => {
                    defmt::info!("Magnetometer: QMC5883L online @ 200 Hz (I2C 0x0D, SE100)");
                    found = Some(Self::Qmc5883l(d));
                }
                Err(e) => defmt::info!("Magnetometer: 0x0D is not a QMC5883L ({:?}), trying IST8310", e),
            }
        }

        if found.is_none() && scan.addrs().contains(&QMC5883P_ADDR) {
            match Qmc5883p::init(i2c, QMC5883P_ORIENTATION).await {
                Ok(d) => {
                    defmt::info!("Magnetometer: QMC5883P online @ 200 Hz (I2C 0x2C)");
                    found = Some(Self::Qmc5883p(d));
                }
                Err(e) => defmt::info!(
                    "Magnetometer: 0x2C is not a QMC5883P ({:?}; CHIPID wants 0x80)",
                    e,
                ),
            }
        }

        if found.is_none() {
            for &addr in scan.addrs() {
                if !IST8310_ADDRS.contains(&addr) {
                    continue;
                }
                match Ist8310::init(i2c, addr, IST8310_SE100_ORIENTATION).await {
                    Ok(d) => {
                        defmt::info!(
                            "Magnetometer: IST8310 online, single-shot polled @ 125 Hz (I2C 0x{=u8:02x}, SE100 V2)",
                            addr,
                        );
                        found = Some(Self::Ist8310(d));
                        break;
                    }
                    Err(e) => defmt::info!(
                        "Magnetometer: 0x{=u8:02x} is not an IST8310 ({:?}; WHO_AM_I wants 0x10)",
                        addr, e,
                    ),
                }
            }
        }

        match found {
            Some(c) => {
                // One reading at init, purely so bring-up has a number to
                // judge. Earth's field is 25-65 uT everywhere on the
                // surface; anything outside that is a scale or wiring
                // fault, and it is far cheaper to see it here than to
                // discover it as a slow yaw error in flight.
                match c.read(i2c) {
                    Ok(Some(s)) => {
                        let v = s.ut();
                        defmt::info!(
                            "Magnetometer: |B| = {=f32} uT, body [{=f32}, {=f32}, {=f32}] uT (expect 25-65 uT)",
                            s.magnitude_ut(), v[0], v[1], v[2],
                        );
                    }
                    Ok(None) => defmt::info!("Magnetometer: first sample not ready yet"),
                    Err(e) => defmt::warn!("Magnetometer: first read failed ({:?})", e),
                }
                Some(c)
            }
            None => {
                  for &addr in scan.addrs() {
                    defmt::warn!("I2C address found: {}", addr);
                  }
                defmt::warn!(
                    "Magnetometer: none found among {} ACKing address(es) — continuing without mag (yaw will drift)",
                    scan.n,
                );
                None
            }
        }
    }

    /// `Ok(None)` is "no new sample yet", which only the single-shot
    /// IST8310 produces; the continuous-mode parts always have something
    /// in their data registers.
    fn read(&self, i2c: &mut MagBus<'_>) -> Result<Option<MagSample>, MagError> {
        match self {
            Self::Lis2mdl(d) => d.read(i2c).map(Some),
            Self::Hmc5883l(d) => d.read(i2c).map(Some),
            Self::Qmc5883l(d) => d.read(i2c).map(Some),
            Self::Qmc5883p(d) => d.read(i2c).map(Some),
            Self::Ist8310(d) => d.read(i2c),
        }
    }
}

// Owns the flash handle and the stored record. Writes it when a
// magnetometer calibration completes or a GPS latency is learned; both
// are signalled only while disarmed, so the multi-second sector erase
// happens on the ground. Each request changes only its own fields: the
// record holds both, and a write is the whole record.
#[embassy_executor::task]
async fn persist_task(
    mut flash: embassy_stm32::flash::Flash<'static, embassy_stm32::flash::Blocking>,
    mut stored: persist::record::Config,
) {
    fn save(
        flash: &mut embassy_stm32::flash::Flash<'static, embassy_stm32::flash::Blocking>,
        cfg: &persist::record::Config,
        what: &str,
    ) {
        match persist::flash::write(flash, cfg) {
            Ok(()) => defmt::info!("persist: {=str} SAVED to flash", what),
            Err(e) => defmt::error!("persist: {=str} save failed {:?}", what, e),
        }
    }
    fn merge_cal(stored: &mut persist::record::Config, cal: persist::record::Config) {
        stored.mag_hard_iron_ut = cal.mag_hard_iron_ut;
        stored.declination_rad = cal.declination_rad;
        stored.mag_calibrated = cal.mag_calibrated;
    }
    // The blackbox drains here rather than in its own task because this
    // task already owns the flash handle, and two owners of a blocking
    // flash driver is not a thing that can be made safe by being careful.
    //
    // The two users cannot collide: a cal save only happens disarmed and
    // blackbox writes only happen armed.
    #[cfg(feature = "blackbox")]
    let mut bb = blackbox::Blackbox::open(&mut flash);
    #[cfg(feature = "blackbox")]
    let mut write_errors: u32 = 0;

    loop {
        #[cfg(not(feature = "blackbox"))]
        {
            use embassy_futures::select::{select, Either};
            match select(CAL_SAVE.wait(), LATENCY_SAVE.wait()).await {
                Either::First(cal) => {
                    merge_cal(&mut stored, cal);
                    save(&mut flash, &stored, "CAL");
                }
                Either::Second(saved) => {
                    // The erase takes seconds: never while armed.
                    if ARMED_FLAG.load(core::sync::atomic::Ordering::Relaxed) {
                        defmt::warn!("persist: GPS latency save skipped (armed)");
                    } else {
                        stored.gps_latency = Some(saved);
                        save(&mut flash, &stored, "GPS latency");
                    }
                }
            }
        }
        #[cfg(feature = "blackbox")]
        {
            use embassy_futures::select::{select3, Either3};
            match select3(CAL_SAVE.wait(), LATENCY_SAVE.wait(), BLACKBOX_LOG.receive()).await {
                Either3::First(cal) => {
                    merge_cal(&mut stored, cal);
                    save(&mut flash, &stored, "CAL");
                }
                Either3::Second(saved) => {
                    // The erase takes seconds: never while armed.
                    if ARMED_FLAG.load(core::sync::atomic::Ordering::Relaxed) {
                        defmt::warn!("persist: GPS latency save skipped (armed)");
                    } else {
                        stored.gps_latency = Some(saved);
                        save(&mut flash, &stored, "GPS latency");
                    }
                }
                Either3::Third(sample) => {
                    if let Err(e) = bb.append(&mut flash, &sample) {
                        // Log once, not per sample: a full log or a dead
                        // sector would otherwise emit thousands of lines
                        // through a blocking logger, which is a far worse
                        // problem than the one being reported.
                        write_errors = write_errors.wrapping_add(1);
                        if write_errors == 1 {
                            defmt::warn!(
                                "blackbox: write stopped after {=usize} records ({:?})",
                                bb.used(),
                                e,
                            );
                        }
                    }
                }
            }
        }
    }
}

// ---- GPS Task ----
// Publishes fixes via GPS_DATA / GPS_DATA_FOR_KF.
//
// Tries to put the module into UBX NAV-PVT at 115200 and falls back to
// whatever NMEA it is already emitting.
//
// The reason to bother is rate, not elegance. At the factory 9600 baud a
// full NMEA sentence set is ~500 characters, i.e. ~960 characters per
// second of link budget against ~5000 needed for 10 Hz -- so on the old
// configuration the receiver CANNOT deliver more than about 1 Hz no
// matter what it is set to. The GPS-derived acceleration in gps_accel.rs
// is specified against 10 Hz velocity fixes and differentiates them; at
// 1 Hz it has a 1 s differentiation interval and is close to useless.
// One NAV-PVT is 100 bytes, which is 10 Hz inside 115200 with room to
// spare.
//
// BOTH parsers run on every byte, deliberately. `ubx::configure` has to
// guess the module's current baud, and if it guesses wrong or the module
// declines the CFG-PRT we would otherwise have traded a working 1 Hz GPS
// for none at all. Feeding both costs a few microseconds per byte and
// means the failure mode is "same as before" rather than "no
// navigation". UBX wins whenever it is producing frames.

#[embassy_executor::task]
async fn gps_task(
    mut tx: UartTx<'static, embassy_stm32::mode::Async>,
    mut rx: UartRx<'static, embassy_stm32::mode::Async>,
) {
    // Ask for UBX before opening the read loop. Leaves the UART at
    // whatever baud the module actually answered on; 0 means nothing
    // answered at any baud we tried, in which case the NMEA path below
    // is still live and behaves exactly as it did before.
    let baud = drivers::ubx::configure(&mut tx, &mut rx).await;
    if baud == 0 {
        defmt::warn!(
            "GPS: no response during UBX configuration — falling back to NMEA at 9600"
        );
    }

    let mut parser = NmeaParser::new();
    let mut ubx_parser = drivers::ubx::UbxParser::new();
    let mut buf = [0u8; 128];
    let mut sentence_count: u32 = 0;
    let mut ubx_count: u32 = 0;
    let mut last_report = Instant::now();
    let mut announced_first = false;
    let mut announced_ubx = false;
    // Whatever was last published, whichever parser produced it.
    let mut last_pub: Option<drivers::nmea::GpsData> = None;
    // Receiver signature for the stored GPS latency (persist::record::
    // GpsSignature). The chip ID is polled once, after the first record;
    // a receiver that has not answered within ID_WAIT is taken to have
    // none (NMEA-only parts, or a u-blox with UBX output off).
    const ID_WAIT: Duration = Duration::from_secs(3);
    let mut signature = drivers::gps_adapt::SignatureBuilder::new(baud);
    let mut id_polled_at: Option<Instant> = None;
    let mut signature_sent = false;

    defmt::info!("GPS task started (UBX preferred, NMEA fallback)");

    loop {
        // read_until_idle, not read: `read` completes only when all 128
        // bytes have arrived, so it holds a finished NAV-PVT hostage
        // until enough of the NEXT one turns up, and the bytes that
        // arrive between one transfer completing and the next being
        // armed are lost outright. At 10 Hz a 100-byte NAV-PVT does not
        // fill this buffer, so every frame would straddle that gap and
        // some would fail checksum. Idle-line detection returns each
        // burst whole, which is what the parsers need.
        match rx.read_until_idle(&mut buf).await {
            Ok(n) => {
                for &byte in &buf[..n] {
                    // UBX first. A NAV-PVT carries everything the four
                    // NMEA sentences carry between them, so when one
                    // lands it publishes a complete record on its own.
                    let ubx_msg = ubx_parser.push_byte(byte);
                    if ubx_msg == Some(drivers::ubx::MsgType::SecUniqid) {
                        if let Some((id, n)) = ubx_parser.unique_id {
                            signature.on_unique_id(id, n);
                        }
                        continue;
                    }
                    if ubx_msg == Some(drivers::ubx::MsgType::NavPvt) && ubx_parser.data.updated {
                        ubx_count += 1;
                        let g = drivers::gps_adapt::ubx_to_nmea(&ubx_parser.data);
                        signature.on_record(persist::record::GPS_PROTOCOL_UBX, g.epoch_ms, g.epoch_wrap_ms);
                        GPS_DATA.signal(g);
                        GPS_DATA_FOR_KF.signal(g);
                        last_pub = Some(g);
                        if !announced_ubx {
                            defmt::info!(
                                "GPS: NAV-PVT stream alive at {} baud — UBX in use",
                                baud,
                            );
                            announced_ubx = true;
                        }
                        continue;
                    }
                    if parser.push_byte(byte).is_some() {
                        sentence_count += 1;
                        // Don't let a straggling NMEA sentence overwrite
                        // a good UBX record. Once NAV-PVT is flowing the
                        // module has been told to stop emitting NMEA
                        // anyway; this covers the changeover.
                        if announced_ubx {
                            continue;
                        }
                        signature.on_record(
                            persist::record::GPS_PROTOCOL_NMEA,
                            parser.data.epoch_ms,
                            parser.data.epoch_wrap_ms,
                        );
                        GPS_DATA.signal(parser.data);
                        // Second consumer: `pos_kf_task` needs GPS
                        // updates too and can't share a single-shot
                        // signal with the 200 Hz control loop.
                        GPS_DATA_FOR_KF.signal(parser.data);

                        if !announced_first {
                            defmt::info!("GPS: first NMEA sentence parsed — stream is alive");
                            announced_first = true;
                        }
                        last_pub = Some(parser.data);
                    }
                }

                // Receiver identification: poll the chip ID after the first
                // record, publish the signature once it is complete.
                if last_pub.is_some() && id_polled_at.is_none() {
                    let mut f = [0u8; 8];
                    let n = drivers::ubx::poll_unique_id(&mut f);
                    let _ = tx.write(&f[..n]).await;
                    id_polled_at = Some(Instant::now());
                }
                if !signature_sent {
                    let wait_over = id_polled_at.is_some_and(|t| t.elapsed() >= ID_WAIT);
                    if let Some(sig) = signature.finish(wait_over) {
                        GPS_SIGNATURE.signal(sig);
                        signature_sent = true;
                        defmt::info!(
                            "GPS: receiver signature protocol {=u8}, {=u32} baud, {=u16} ms interval, chip ID {=[u8]:02x}",
                            sig.protocol,
                            sig.baud,
                            sig.interval_ms,
                            &sig.id[..sig.id_len as usize],
                        );
                    }
                }

                // Periodic report, outside both branches. It used to sit
                // inside the NMEA arm, which would have gone silent the
                // moment UBX took over -- and "the GPS log stopped" is
                // exactly how a working change gets blamed for a fault.
                let now = Instant::now();
                if now.duration_since(last_report) >= Duration::from_secs(5) {
                    if let Some(d) = last_pub {
                        defmt::info!(
                            "GPS [{}]: {} navpvt / {} sentences, mode={} sats={} dop={:?} lat={:?} lon={:?} alt={:?}m",
                            if announced_ubx { "UBX" } else { "NMEA" },
                            ubx_count,
                            sentence_count,
                            d.fix_mode as u8,
                            d.satellites,
                            d.hdop,
                            d.latitude as f32,
                            d.longitude as f32,
                            d.altitude_m,
                        );
                    } else {
                        defmt::info!(
                            "GPS: no complete record yet ({} navpvt, {} sentences)",
                            ubx_count,
                            sentence_count,
                        );
                    }
                    last_report = now;
                }
            }
            Err(e) => {
                defmt::warn!("GPS UART error: {:?}", e);
                embassy_time::Timer::after(Duration::from_millis(1)).await;
            }
        }
    }
}

// ---- Rangefinder Task (UART7) ----
// UART7 carries one of two peers, detected from what arrives:
//   - a PTGC-12X wired directly (`drivers::ptgc12x` frames), or
//   - the range module (`range_proto::link` frames: valid readings from
//     any of its sensors plus a 200 ms status frame).
// Every byte goes to both decoders; neither decodes the other's frames
// (range-proto test `foreign_protocols_never_decode`).
//
// Each reading becomes a `drivers::range::RangeSample` on the RANGE_DATA
// queue, stamped with its receive time (and, from the module, its age).
// The FC does not act on the source: the estimator fuses by sigma and age,
// and control gates on the resulting height-above-ground sigma.
//
// Direct PTGC: continuous mode is requested at start, after a self-test,
// and every LRF_RETRY_MS while quiet (the sensor powers up idle). These
// requests stop once the module is detected, and resume if the module
// falls silent. Only transitions are logged: link state, PTGC target
// state, and module per-sensor health.
//
// Reads use a timeout because `read_until_idle` never returns on a dead
// line, and silence must still be detected. A timeout that lands
// mid-burst drops that burst.

const LRF_RETRY_MS: u64 = 2_000;
const LRF_READ_WINDOW_MS: u64 = 250;

#[derive(Clone, Copy, PartialEq, Eq, defmt::Format)]
enum RangePeer {
    Unknown,
    DirectPtgc,
    Module,
}

/// Queue a range sample for `pos_kf_task`; counts drops when full.
fn queue_range(sample: drivers::range::RangeSample, drops: &mut u32) {
    if RANGE_DATA.try_send(sample).is_err() {
        *drops = drops.wrapping_add(1);
    }
}

#[embassy_executor::task]
async fn rangefinder_task(
    mut tx: UartTx<'static, embassy_stm32::mode::Async>,
    mut rx: UartRx<'static, embassy_stm32::mode::Async>,
) {
    use drivers::ptgc12x::{self as lrf, LinkEvent, LinkMonitor, Parser};
    use drivers::range::{RangeReading, RangeSample, RangeSource};
    use embassy_time::{with_timeout, Timer};
    use range_proto::link::{self, Message, SensorHealth};

    let mut parser = Parser::new(false);
    let mut decoder = link::Decoder::new();
    let mut mon = LinkMonitor::new(Instant::now().as_millis());
    let mut buf = [0u8; 64];

    let mut peer = RangePeer::Unknown;
    let mut last_module_msg: Option<Instant> = None;
    let mut module_health = link::Status::default();
    let mut drops: u32 = 0;

    // Line activity since the last good frame. Reported with silence
    // events: zero bytes points at wiring/power/ENABLE, bytes with
    // errors or bad checksums point at baud rate or signal integrity.
    let mut bytes_since: u32 = 0;
    let mut uart_errs_since: u32 = 0;
    let mut ck_errs_at_last_frame: u32 = 0;

    let mut last_request: Option<Instant> = None;
    let mut request_now = true;
    let mut seq: u16 = 0;

    defmt::info!(
        "Rangefinder task started (UART7, {} baud: direct PTGC-12X or range module)",
        lrf::BAUD
    );

    loop {
        if peer != RangePeer::Module {
            let retry_due = last_request
                .map_or(true, |t| Instant::now() - t >= Duration::from_millis(LRF_RETRY_MS));
            if request_now || (mon.is_quiet() && retry_due) {
                if let Err(e) = tx.write(&lrf::encode_simple(lrf::cmd::CONTINUOUS)).await {
                    defmt::warn!("Rangefinder: TX error {:?}", e);
                }
                last_request = Some(Instant::now());
                request_now = false;
            }
        }

        match with_timeout(
            Duration::from_millis(LRF_READ_WINDOW_MS),
            rx.read_until_idle(&mut buf),
        )
        .await
        {
            Ok(Ok(n)) => {
                // One timestamp per burst: the burst ended just before
                // idle-line detection returned it.
                let t = Instant::now();
                bytes_since = bytes_since.saturating_add(n as u32);
                for &byte in &buf[..n] {
                    // ---- Range module link ----
                    if let Some(msg) = decoder.push(byte) {
                        if peer != RangePeer::Module {
                            defmt::info!("Rangefinder: range module detected on UART7 (link v{=u8})", link::VERSION);
                            peer = RangePeer::Module;
                        } else if last_module_msg.is_some_and(|l| t - l >= Duration::from_millis(lrf::SILENCE_MS)) {
                            defmt::info!("Rangefinder: range module frames resumed");
                        }
                        last_module_msg = Some(t);
                        match msg {
                            Message::Range(m) => queue_range(
                                RangeSample {
                                    source: m.source,
                                    reading: RangeReading::Valid { range_m: m.range_m, sigma_m: m.sigma_m },
                                    t_rx: t,
                                    age_ms: Some(m.age_ms),
                                    seq: m.seq,
                                },
                                &mut drops,
                            ),
                            Message::Status(s) => {
                                for src in [RangeSource::Ptgc12x, RangeSource::TfminiPlus] {
                                    let (old, new) = (module_health.get(src), s.get(src));
                                    if old != new {
                                        match new {
                                            SensorHealth::Silent => defmt::warn!(
                                                "Rangefinder module: {} silent (was {})",
                                                src,
                                                old
                                            ),
                                            _ => defmt::info!("Rangefinder module: {} {} (was {})", src, new, old),
                                        }
                                    }
                                }
                                module_health = s;
                            }
                        }
                        bytes_since = 0;
                        uart_errs_since = 0;
                        continue;
                    }

                    // ---- Direct PTGC-12X ----
                    let Some(f) = parser.push(byte) else { continue };
                    if peer == RangePeer::Unknown {
                        peer = RangePeer::DirectPtgc;
                    }
                    if let Some(reading) = lrf::reading(&f) {
                        queue_range(
                            RangeSample {
                                source: RangeSource::Ptgc12x,
                                reading,
                                t_rx: t,
                                age_ms: None, // not reported by the sensor
                                seq,
                            },
                            &mut drops,
                        );
                        seq = seq.wrapping_add(1);
                    }
                    if let Some(ev) = mon.on_frame(t.as_millis(), &f) {
                        match ev {
                            LinkEvent::FirstContact { valid: true } => {
                                defmt::info!(
                                    "Rangefinder: PTGC-12X detected on UART7, range valid ({} m)",
                                    f32::from(f.payload_u16()) * 0.1
                                )
                            }
                            LinkEvent::FirstContact { valid: false } => defmt::info!(
                                "Rangefinder: PTGC-12X detected on UART7, no range available (STA={=u8})",
                                f.sta()
                            ),
                            LinkEvent::TargetAcquired { range_dm } => defmt::info!(
                                "Rangefinder: range valid ({} m)",
                                f32::from(range_dm) * 0.1
                            ),
                            LinkEvent::TargetLost { sta } => defmt::info!(
                                "Rangefinder: no range available (STA={=u8})",
                                sta
                            ),
                            LinkEvent::Resumed { gap_ms, valid } => defmt::info!(
                                "Rangefinder: frames resumed after {} ms silence ({})",
                                gap_ms,
                                if valid { "range valid" } else { "no range available" }
                            ),
                            LinkEvent::SelfTest { ok, code } => {
                                if ok {
                                    defmt::info!("Rangefinder: power-on self-test passed");
                                } else {
                                    defmt::warn!(
                                        "Rangefinder: power-on self-test FAILED (code {=u8:#04x})",
                                        code
                                    );
                                }
                                // Idle after boot: ask for the stream again.
                                request_now = true;
                            }
                            // Only produced by on_tick.
                            LinkEvent::NotDetected | LinkEvent::SilenceStarted { .. } => {}
                        }
                    }
                    bytes_since = 0;
                    uart_errs_since = 0;
                    ck_errs_at_last_frame = parser.checksum_errors;
                }
            }
            Ok(Err(_)) => {
                // Framing/noise/overrun. Counted, not logged per event:
                // a disturbed line would flood defmt. The next read
                // re-arms DMA and clears the flag.
                uart_errs_since = uart_errs_since.saturating_add(1);
                Timer::after(Duration::from_millis(5)).await;
            }
            Err(_) => {} // read window elapsed with nothing received
        }

        let now = Instant::now();
        if peer == RangePeer::Module {
            // Module silence: report once, forget its health, and go back
            // to probing for either peer.
            if last_module_msg.is_some_and(|l| now - l >= Duration::from_millis(lrf::SILENCE_MS)) {
                defmt::warn!(
                    "Rangefinder: range module silent for {} ms ({} bytes, {} UART errors, {} link CRC errors, {} samples dropped); probing again",
                    lrf::SILENCE_MS,
                    bytes_since,
                    uart_errs_since,
                    decoder.crc_errors,
                    drops
                );
                peer = RangePeer::Unknown;
                module_health = link::Status::default();
                mon = LinkMonitor::new(now.as_millis());
            }
            continue;
        }

        if let Some(ev) = mon.on_tick(now.as_millis()) {
            let ck = parser.checksum_errors.wrapping_sub(ck_errs_at_last_frame);
            match ev {
                LinkEvent::NotDetected => defmt::info!(
                    "Rangefinder: nothing detected on UART7 ({} bytes, {} UART errors, {} bad checksums in {} ms); retrying every {} ms",
                    bytes_since,
                    uart_errs_since,
                    ck,
                    lrf::SILENCE_MS,
                    LRF_RETRY_MS
                ),
                LinkEvent::SilenceStarted { last_ms } => defmt::warn!(
                    "Rangefinder: no frames for {} ms (last at t={} ms; since then {} bytes, {} UART errors, {} bad checksums)",
                    lrf::SILENCE_MS,
                    last_ms,
                    bytes_since,
                    uart_errs_since,
                    ck
                ),
                _ => {}
            }
        }
    }
}

// ---- Dual ICM-42688P Read Task (timer-polled 8 kHz) ----
// Reads both IMUs back-to-back on each tick, averages the body-frame
// outputs, and publishes the fused RawImu to RAW_IMU. The MEKF task
// consumes RAW_IMU unchanged.
//
// Sequential reads take ~40 µs total (2 × 15-byte SPI @ 10 MHz + CS
// toggling), well within the 125 µs budget at 8 kHz.

#[embassy_executor::task]
async fn dual_icm_read_task(
    mut imu1: drivers::icm42688::Icm42688<'static>,
    mut imu2: drivers::icm42688::Icm42688<'static>,
) {
    use core::sync::atomic::Ordering;
    defmt::info!("Dual ICM read task started (8 kHz ticker)");

    let mut ticker = Ticker::every(Duration::from_micros(125));
    let mut last_diag = Instant::now();

    // Software LPF on the fused IMU stream. Filters the post-average
    // signal once with one identical chain, so the consumer sees the
    // same response whether both sensors read or only one did.
    // (This used to cite the MPU6000's different on-chip filter; the
    // board carries dual ICM-42688P, two identical parts.)
    // Defaults are 150 Hz gyro / 25 Hz accel — see `imu_filter.rs` for
    // the design notes. Primed lazily on the first successful sample
    // so the consumer doesn't see a startup ramp from zero.
    let mut filter = ImuFilter::new(FLIGHT_IMU_FILTER);
    let mut filter_primed = false;

    loop {
        ticker.next().await;

        let r1 = imu1.read_raw().await;
        let r2 = imu2.read_raw().await;

        match (r1, r2) {
            (Ok(a), Ok(b)) => {
                if attitude_mekf::accel_counts_saturated(&a.accel)
                    || attitude_mekf::accel_counts_saturated(&b.accel)
                {
                    ACCEL_CLIPPED.store(true, Ordering::Relaxed);
                }
                let fused = drivers::icm42688::RawImu::averaged(&a, &b);
                if !filter_primed {
                    filter.prime(fused.accel, fused.gyro);
                    filter_primed = true;
                }
                let (a_filt, g_filt) = filter.apply(fused.accel, fused.gyro);
                let filtered = drivers::icm42688::RawImu {
                    accel: a_filt,
                    gyro: g_filt,
                    temp: fused.temp,
                    orientation: fused.orientation,
                };
                RAW_IMU.signal(filtered);
                ICM_SAMPLES.fetch_add(1, Ordering::Relaxed);
                IMU_SEQ.fetch_add(1, Ordering::Relaxed);

                // Snapshot per-sensor diagnostics at ~1 Hz. The
                // a_fused / g_fused fields reflect the *filtered*
                // fused output (what the MEKF actually sees), while
                // a1 / a2 / g1 / g2 stay raw per-sensor.
                let now = Instant::now();
                if (now - last_diag) >= Duration::from_secs(1) {
                    IMU_DIAG.signal(ImuDiag {
                        a1: a.accel_g(),
                        a2: b.accel_g(),
                        g1: a.gyro_dps(),
                        g2: b.gyro_dps(),
                        a_fused: filtered.accel_g(),
                        g_fused: filtered.gyro_dps(),
                        t1: a.temp_c(),
                        t2: b.temp_c(),
                    });
                    last_diag = now;
                }
            }
            (Ok(a), Err(_)) => {
                // IMU2 read failed — use IMU1 only this cycle.
                // Still filter so the consumer sees a consistent
                // spectral response across dropouts.
                if !filter_primed {
                    filter.prime(a.accel, a.gyro);
                    filter_primed = true;
                }
                if attitude_mekf::accel_counts_saturated(&a.accel) {
                    ACCEL_CLIPPED.store(true, Ordering::Relaxed);
                }
                let (a_filt, g_filt) = filter.apply(a.accel, a.gyro);
                let filtered = drivers::icm42688::RawImu {
                    accel: a_filt,
                    gyro: g_filt,
                    temp: a.temp,
                    orientation: a.orientation,
                };
                RAW_IMU.signal(filtered);
                ICM_SAMPLES.fetch_add(1, Ordering::Relaxed);
                IMU_SEQ.fetch_add(1, Ordering::Relaxed);
                ICM_ERRORS.fetch_add(1, Ordering::Relaxed);
            }
            (Err(_), Ok(b)) => {
                if !filter_primed {
                    filter.prime(b.accel, b.gyro);
                    filter_primed = true;
                }
                if attitude_mekf::accel_counts_saturated(&b.accel) {
                    ACCEL_CLIPPED.store(true, Ordering::Relaxed);
                }
                let (a_filt, g_filt) = filter.apply(b.accel, b.gyro);
                let filtered = drivers::icm42688::RawImu {
                    accel: a_filt,
                    gyro: g_filt,
                    temp: b.temp,
                    orientation: b.orientation,
                };
                RAW_IMU.signal(filtered);
                ICM_SAMPLES.fetch_add(1, Ordering::Relaxed);
                IMU_SEQ.fetch_add(1, Ordering::Relaxed);
                ICM_ERRORS.fetch_add(1, Ordering::Relaxed);
            }
            (Err(_), Err(_)) => {
                ICM_ERRORS.fetch_add(1, Ordering::Relaxed);
            }
        }
    }
}

// ---- Single ICM-42688P Read Task (fallback, timer-polled 8 kHz) ----
// Used when IMU2 fails to initialise. Identical to the dual task but
// reads only IMU1.

#[embassy_executor::task]
async fn single_icm_read_task(
    mut imu: drivers::icm42688::Icm42688<'static>,
) {
    use core::sync::atomic::Ordering;
    defmt::info!("Single ICM read task started (8 kHz ticker, IMU2 unavailable)");

    let mut ticker = Ticker::every(Duration::from_micros(125));
    // Same software LPF as the dual-IMU path; primed lazily.
    let mut filter = ImuFilter::new(FLIGHT_IMU_FILTER);
    let mut filter_primed = false;

    loop {
        ticker.next().await;
        match imu.read_raw().await {
            Ok(r) => {
                if !filter_primed {
                    filter.prime(r.accel, r.gyro);
                    filter_primed = true;
                }
                if attitude_mekf::accel_counts_saturated(&r.accel) {
                    ACCEL_CLIPPED.store(true, Ordering::Relaxed);
                }
                let (a_filt, g_filt) = filter.apply(r.accel, r.gyro);
                let filtered = drivers::icm42688::RawImu {
                    accel: a_filt,
                    gyro: g_filt,
                    temp: r.temp,
                    orientation: r.orientation,
                };
                RAW_IMU.signal(filtered);
                ICM_SAMPLES.fetch_add(1, Ordering::Relaxed);
                IMU_SEQ.fetch_add(1, Ordering::Relaxed);
            }
            Err(_) => {
                ICM_ERRORS.fetch_add(1, Ordering::Relaxed);
            }
        }
    }
}

// ---- ICM Monitor Task ----
// Runs on a 1 Hz ticker independently of the read task, so we see
// sample/error counters even if the read task is stuck (e.g. INT pin
// not firing). Raw IMU values are logged by the MEKF task which
// consumes RAW_IMU at full rate.

#[embassy_executor::task]
async fn icm_monitor_task() {
    use core::sync::atomic::Ordering;
    let mut ticker = Ticker::every(Duration::from_secs(1));
    loop {
        ticker.next().await;
        let s = ICM_SAMPLES.swap(0, Ordering::Relaxed);
        let e = ICM_ERRORS.swap(0, Ordering::Relaxed);
        defmt::info!("ICM {} samples/s, {} errors/s", s, e);

        // If a diagnostic snapshot is available, log per-sensor detail.
        if let Some(d) = IMU_DIAG.try_take() {
            // Max absolute accel disagreement across axes (g)
            let da = [
                libm::fabsf(d.a1[0] - d.a2[0]),
                libm::fabsf(d.a1[1] - d.a2[1]),
                libm::fabsf(d.a1[2] - d.a2[2]),
            ];
            let max_da = if da[0] > da[1] { if da[0] > da[2] { da[0] } else { da[2] } }
                         else { if da[1] > da[2] { da[1] } else { da[2] } };

            // Max absolute gyro disagreement across axes (dps)
            let dg = [
                libm::fabsf(d.g1[0] - d.g2[0]),
                libm::fabsf(d.g1[1] - d.g2[1]),
                libm::fabsf(d.g1[2] - d.g2[2]),
            ];
            let max_dg = if dg[0] > dg[1] { if dg[0] > dg[2] { dg[0] } else { dg[2] } }
                         else { if dg[1] > dg[2] { dg[1] } else { dg[2] } };

            defmt::info!(
                "IMU1 accel=[{=f32},{=f32},{=f32}]g  gyro=[{=f32},{=f32},{=f32}]dps  t={=f32}C",
                d.a1[0], d.a1[1], d.a1[2],
                d.g1[0], d.g1[1], d.g1[2],
                d.t1,
            );
            defmt::info!(
                "IMU2 accel=[{=f32},{=f32},{=f32}]g  gyro=[{=f32},{=f32},{=f32}]dps  t={=f32}C",
                d.a2[0], d.a2[1], d.a2[2],
                d.g2[0], d.g2[1], d.g2[2],
                d.t2,
            );
            defmt::info!(
                "FUSED accel=[{=f32},{=f32},{=f32}]g  gyro=[{=f32},{=f32},{=f32}]dps  |da|max={=f32}g |dg|max={=f32}dps",
                d.a_fused[0], d.a_fused[1], d.a_fused[2],
                d.g_fused[0], d.g_fused[1], d.g_fused[2],
                max_da, max_dg,
            );
        }
    }
}

// ---- MEKF Task (Phase 3) ----
// Consumes ICM-42688P raw samples at 8 kHz, runs the 6-state error-state
// Kalman filter (3 attitude + 3 gyro bias), and republishes the fused
// result to IMU_DATA so the existing control loop picks it up with no
// consumer-side changes. See src/attitude_mekf.rs for the math.
//
// Rate scheduling:
//   - Predict runs every sample (8 kHz, ~125 µs) using RAW_IMU gyro.
//   - Accel gravity update runs every `ACCEL_DECIMATION`-th sample
//     (default 80 → 100 Hz). Accel is noisy and low-bandwidth; updating
//     at full rate wastes cycles and amplifies vibration-induced drift.
//
// Output conventions match the old WT901B producer so the control loop
// is agnostic to which sensor is driving IMU_DATA:
//   - ImuData.accel  in m/s² (ICM g × 9.80665 at the boundary)
//   - ImuData.gyro   in °/s, bias-corrected
//   - ImuData.angle  Euler roll/pitch/yaw in degrees, from the filter
//   - ImuData.quaternion as [w, x, y, z], body→nav
//   - ImuData.altitude_cm / pressure / mag are zero — baro will be
//     fused in a separate task (Phase 4); mag is unused for now.

// True when the board is near-stationary and ~1 g — a safe moment to
// anchor yaw (attitude/roll/pitch are trustworthy and the field is steady).
fn mag_anchor_ready(raw: &RawImu) -> bool {
    let a = raw.accel_g();
    let amag = libm::sqrtf(a[0] * a[0] + a[1] * a[1] + a[2] * a[2]);
    let g = raw.gyro_dps();
    let gmag = libm::sqrtf(g[0] * g[0] + g[1] * g[1] + g[2] * g[2]);
    (amag - 1.0).abs() < 0.1 && gmag < 5.0
}

#[embassy_executor::task]
async fn mekf_task() {
    use core::f32::consts::PI;
    const DEG2RAD: f32 = PI / 180.0;
    const RAD2DEG: f32 = 180.0 / PI;
    // 8 kHz predict / 100 Hz update → 80:1 decimation. Tune if accel
    // vibration at ODR aliases into the update band.
    use attitude_mekf::ACCEL_DECIMATION;

    defmt::info!("MEKF task started — waiting for first RAW_IMU sample");

    let mut mekf = AttitudeMekf::new(MekfParams::default());

    // Seed attitude from the first accel reading (assumes the board
    // is stationary at boot — a 50 ms power-on settle inside the
    // ICM driver plus the tasks-spawning delay covers this in practice).
    let first = RAW_IMU.wait().await;
    mekf.initialize_from_accel(first.accel_g());
    defmt::info!(
        "MEKF seeded: euler=[{=f32},{=f32},{=f32}]deg",
        mekf.euler()[0] * RAD2DEG,
        mekf.euler()[1] * RAD2DEG,
        mekf.euler()[2] * RAD2DEG,
    );

    // Seeded from the first DWT read; every later dt is measured (see loop).
    let mut last_predict_cyc = cortex_m::peripheral::DWT::cycle_count();
    let mut sample_count: u32 = 0;
    let mut last_report = Instant::now();
    let mut report_seq = IMU_SEQ.load(core::sync::atomic::Ordering::Relaxed);
    let mut updates_applied: u32 = 0;
    let mut updates_rejected: u32 = 0;
    // Accel-update windows (10 ms), and those with a full-scale sample.
    let mut accel_windows: u32 = 0;
    let mut accel_clipped: u32 = 0;
    let mut mag_applied: u32 = 0;
    let mut mag_rejected: u32 = 0;
    let mut last_mag_ut: [f32; 3] = [0.0; 3];

    const SIGMA_YAW_COG: f32 = 0.26; // ~15°, generous: COG ≈ heading only
    let mut calibrator = MagCalibrator::new();
    let mut cal_active = false;
    // Latest GPS-derived horizontal acceleration, world NED (m/s²). Held
    // between fixes; zero when GPS is absent or has faded out.
    let mut gps_accel_ned = [0.0f32; 2];
    // Window mean of the accelerometer, for the accel update, the PosKF and
    // the specific-force invariant, and the run of consecutive windows
    // violating it.
    let mut accel_win = attitude_mekf::AccelDecimator::new();
    // Latest window mean, g: the PosKF predict input.
    let mut kf_accel_g = [0.0f32, 0.0, -1.0];
    let mut sf_run: u32 = 0;
    // Delay-matched GPS compensation (gps_accel::DelayedCompensation).
    let mut gps_comp = gps_accel::DelayedCompensation::new();
    let mut matched = gps_accel::MatchedForce::new(gps_accel::MATCHED_TAU_S);
    let mut vel_fix_ms: Option<u32> = None;
    let mut anchor_pending = false;
    let mut last_cal_log = Instant::now();
    let mut last_mag_log = Instant::now();
    let cal_led_tx = CAL_LED.sender();

    loop {
        let raw = RAW_IMU.wait().await;

        // Apply a boot-loaded calibration once it arrives.
        if let Some(cfg) = STORED_CAL.try_take() {
            if cfg.mag_calibrated {
                mekf.set_hard_iron(cfg.mag_hard_iron_ut);
                anchor_pending = true;
                defmt::info!(
                    "MEKF loaded stored cal: offset=[{=f32},{=f32},{=f32}]",
                    cfg.mag_hard_iron_ut[0], cfg.mag_hard_iron_ut[1], cfg.mag_hard_iron_ut[2],
                );
            }
        }
        // Cal start/abort from the navigation task.
        if let Some(cmd) = CAL_CONTROL.try_take() {
            match cmd {
                CalCommand::Start => {
                    calibrator.reset();
                    cal_active = true;
                    cal_led_tx.send(CalLed::Calibrating(0));
                    defmt::info!("MEKF cal: started — rotate the craft through all axes");
                }
                CalCommand::Abort => {
                    if cal_active {
                        defmt::info!("MEKF cal: aborted");
                    }
                    cal_active = false;
                    cal_led_tx.send(CalLed::Idle);
                }
            }
        }
        // Fuse a fresh trusted COG heading, if any.
        if let Some(yaw_cog) = YAW_COG.try_take() {
            mekf.update_yaw_reference(yaw_cog, SIGMA_YAW_COG);
        }
        // Latest GPS-derived horizontal acceleration, held between fixes.
        // Held rather than consumed-and-cleared: fixes arrive at ~10 Hz and
        // this loop runs at 8 kHz, so clearing would leave 799 of every 800
        // accel updates uncompensated.
        if let Some(a) = GPS_ACCEL_NED.try_take() {
            gps_accel_ned = a;
        }

        // DWT, not Instant: `tick-hz-32_768` resolves 30.5 µs, so a true
        // 125 µs interval reads as 122 or 153 µs — ±22% jitter on the
        // integration step of an attitude filter, where the error does not
        // just perturb a gain but accumulates into the estimate. DWT counts
        // core cycles at CORE_HZ (2.08 ns) and wraps every ~8.9 s, which
        // `wrapping_sub` handles for any interval this short.
        //
        // Clamp dt to sane bounds — a missed sample stretches dt to
        // ~250 µs which the filter handles; anything beyond 2 ms is a
        // stall we shouldn't integrate through.
        let now_cyc = cortex_m::peripheral::DWT::cycle_count();
        let dt = ((now_cyc.wrapping_sub(last_predict_cyc) as f32) / CORE_HZ).clamp(50.0e-6, 2.0e-3);
        last_predict_cyc = now_cyc;

        // Separate coarse clock for the 1 Hz diagnostic report below. Its
        // 30.5 µs resolution is immaterial over a one-second interval, and
        // Instant is cheaper to compare against a Duration than cycles are.
        let now = Instant::now();

        let g_dps = raw.gyro_dps();
        let gyro_rad = [g_dps[0] * DEG2RAD, g_dps[1] * DEG2RAD, g_dps[2] * DEG2RAD];
        mekf.predict(gyro_rad, dt);

        accel_win.push(raw.accel_g());
        let on_kf_tick = sample_count % ACCEL_DECIMATION == 0;
        if on_kf_tick {
            // Subtract the GPS-derived horizontal acceleration before the
            // gravity update. The accelerometer measures specific force
            // a - g; the update assumes a = 0, which is false whenever the
            // aircraft accelerates. Removing a known a restores the
            // assumption.
            //
            // Rotating a world-frame acceleration into body with the
            // estimate's own attitude is fine here and is NOT the
            // degeneracy described on GPS_ACCEL_NED: the magnitude and
            // direction come from GPS, so an attitude error only mis-rotates
            // a small correction rather than cancelling the innovation.
            //
            // Horizontal only, matching update_gps_velocity: consumer
            // vertical GPS velocity is too noisy to differentiate.
            // The update and the PosKF take the mean of the 80 samples since
            // the last update, not the current sample: a single sample
            // carries the vibration residual of the 25 Hz front-end
            // low-pass. Measured in sim-eval jointly with sigma_a 0.3 and
            // GPS-accel tau 0.35 s (sim/ITERATIONS.md, iteration 23).
            let mean_g = accel_win.take(raw.accel_g());
            kf_accel_g = mean_g;
            // The GPS acceleration describes the aircraft one delay ago: the
            // lag of its own estimate (COMP_D0_WINDOWS) plus the receiver's
            // latency, learned in flight (gps_latency::LatencyTracker) or
            // stored from a previous flight. It is subtracted from the
            // specific force of that time and rotated into the current
            // body frame.
            let latency_ms = GPS_COMP_LATENCY_MS.load(core::sync::atomic::Ordering::Relaxed);
            let delay = gps_accel::COMP_D0_WINDOWS + ((latency_ms + 5) / 10) as usize;
            let accel_corrected =
                gps_comp.compensate(mean_g, gps_accel_ned, mekf.euler(), mekf.quaternion(), delay);
            // A window containing a clipped raw sample is biased: skip the
            // update and tell the PosKF to coast. Measured in sim-eval
            // (accel_saturation): 2/4 diverged -> 0/4.
            let clipped = ACCEL_CLIPPED.swap(false, core::sync::atomic::Ordering::Relaxed);
            accel_windows += 1;
            accel_clipped += clipped as u32;
            // In powered flight thrust acts along body -z in every attitude,
            // so a sustained positive body-z specific force is a sensor fault
            // (inverted or mis-mapped axis). Only while armed: disarmed, an
            // upside-down board legitimately reads +1 g. See
            // attitude_mekf::accel_window_excluded. Measured in sim-eval
            // (accel_sign_z): 4/4 diverged -> 0/4.
            let armed = ARMED_FLAG.load(core::sync::atomic::Ordering::Relaxed);
            if attitude_mekf::specific_force_implausible(mean_g) {
                sf_run = sf_run.saturating_add(1);
                if armed && sf_run == attitude_mekf::SF_INVARIANT_PERSIST {
                    defmt::warn!(
                        "accel: body-z specific force {=f32} g in flight violates the thrust-axis invariant -- accelerometer excluded (check IMU orientation)",
                        mean_g[2],
                    );
                }
            } else {
                sf_run = 0;
            }
            let window_invalid = attitude_mekf::accel_window_excluded(clipped, sf_run, armed);
            KF_ACCEL_CLIPPED.store(window_invalid, core::sync::atomic::Ordering::Relaxed);
            // σ grows with body rate (MekfParams::accel_r_rate_gain).
            let sigma_a = mekf.accel_sigma(gyro_rad);
            // With fresh GPS the accelerometer is compared with the GPS
            // acceleration of the same stretch of time, which holds in turns
            // (gps_accel::MatchedForce). Without, the compensated reading is
            // taken for gravity, as above.
            matched.push(mean_g.map(|a| a * G_MPS2), mekf.quaternion(), window_invalid);
            if let Some((v, at)) = GPS_VEL_FIX.try_take() {
                let dt_fix = vel_fix_ms.map_or(0.0, |p: u32| at.wrapping_sub(p) as f32 * 1e-3);
                vel_fix_ms = Some(at);
                matched.on_fix(v, dt_fix, latency_ms as f32 * 1e-3);
            }
            let applied = !window_invalid
                && match matched.pair(mekf.quaternion()) {
                    Some((world, body)) => {
                        mekf.update_vector(world, body, gps_accel::MATCHED_SIGMA)
                    }
                    None => mekf.update_accel_sigma(accel_corrected, sigma_a),
                };
            if applied {
                updates_applied = updates_applied.wrapping_add(1);
            } else {
                updates_rejected = updates_rejected.wrapping_add(1);
            }
            // GPS acceleration also fixes tilt through the thrust model:
            // thrust is along body z, so R·e3 = (g·e3 - a)/|g·e3 - a|,
            // independent of the IMU. Strong when the accel window is
            // excluded, weak beside a valid update; never while disarmed,
            // where there is no thrust. Measured in sim-eval:
            // accel_saturation 6.7 -> 0.9 deg RMS, accel_sign_z 6.7 -> 2.8,
            // airmode 4.8 -> 3.9. Biased by drag in wind.
            if let Some(sigma) = attitude_mekf::thrust_aid_sigma(
                window_invalid,
                armed,
                GPS_ACCEL_FRESH.load(core::sync::atomic::Ordering::Relaxed),
            ) {
                mekf.update_vector(
                    attitude_mekf::thrust_axis_nav(gps_accel_ned),
                    [0.0, 0.0, 1.0],
                    sigma,
                );
            }
            matched.corrected(mekf.quaternion());
        }

        // Magnetometer handling: try_take is non-blocking and runs on
        // whichever IMU sample happens to coincide with a fresh mag
        // reading (~100 Hz mag vs 8 kHz IMU). Three modes:
        //   - cal_active: collect raw samples for the sphere fit; do NOT
        //     fuse mag (the craft is being rotated through all axes).
        //   - uninitialised: seed a relative-boot-heading reference (the
        //     pre-calibration fallback, unchanged from before).
        //   - normal: anchor to true north once (when level-and-still and
        //     a cal is pending), then fuse mag updates as usual.
        if let Some(mag) = MAG_DATA.try_take() {
            let ut = mag.ut();
            last_mag_ut = ut;
            // Bench instrumentation, once a second: the field with the
            // hard-iron offset removed, and the headings derived from it.
            // The baro task's line is the raw reading; this is what the
            // estimator uses. Skipped while calibrating, when the offset is
            // still being fitted.
            if !cal_active && last_mag_log.elapsed().as_millis() >= 1000 {
                last_mag_log = Instant::now();
                let off = mekf.hard_iron();
                let c = [ut[0] - off[0], ut[1] - off[1], ut[2] - off[2]];
                let norm = libm::sqrtf(c[0] * c[0] + c[1] * c[1] + c[2] * c[2]);
                let wrap = |d: f32| if d < 0.0 { d + 360.0 } else { d };
                // NED heading convention, as AttitudeMekf::mag_heading_rad.
                let level = wrap(-libm::atan2f(c[1], c[0]) * RAD2DEG);
                let tilt = mekf.mag_heading_rad(ut).map_or(f32::NAN, |h| wrap(h * RAD2DEG));
                defmt::info!(
                    "Mag corrected |B|={=f32} uT body [{=f32}, {=f32}, {=f32}] uT; magnetic heading level {=f32} deg, tilt-compensated {=f32} deg; MEKF yaw {=f32} deg",
                    norm,
                    c[0],
                    c[1],
                    c[2],
                    level,
                    tilt,
                    wrap(mekf.euler()[2] * RAD2DEG),
                );
            }
            if cal_active {
                calibrator.feed(ut);
                if last_cal_log.elapsed().as_millis() >= 500 {
                    cal_led_tx.send(CalLed::Calibrating(calibrator.progress()));
                    defmt::info!("MEKF cal: coverage {}%", calibrator.progress());
                    last_cal_log = Instant::now();
                }
                if calibrator.is_complete() {
                    match calibrator.result() {
                        Some(off) => {
                            mekf.set_hard_iron(off);
                            cal_active = false;
                            anchor_pending = true;
                            cal_led_tx.send(CalLed::AwaitingLevel);
                            let cfg = persist::record::Config {
                                mag_hard_iron_ut: off,
                                declination_rad: DECLINATION_DEG.to_radians(),
                                mag_calibrated: true,
                                // Not written: persist_task merges only
                                // the calibration fields.
                                gps_latency: None,
                            };
                            CAL_SAVE.signal(cfg);
                            defmt::info!(
                                "MEKF cal: COMPLETE offset=[{=f32},{=f32},{=f32}] — hold level to anchor",
                                off[0], off[1], off[2],
                            );
                        }
                        None => {
                            cal_active = false;
                            cal_led_tx.send(CalLed::Fault);
                            defmt::error!("MEKF cal: degenerate fit — aborted, keeping prior cal");
                        }
                    }
                }
            } else if !mekf.mag_initialized() {
                if mekf.initialize_mag_from_first(ut) {
                    defmt::info!("MEKF mag reference seeded (relative boot heading)");
                }
            } else {
                if anchor_pending && mag_anchor_ready(&raw) {
                    if mekf.anchor_heading(ut, DECLINATION_DEG.to_radians()) {
                        HEADING_ANCHORED.store(true, core::sync::atomic::Ordering::Relaxed);
                    }
                    anchor_pending = false;
                    cal_led_tx.send(CalLed::Saved);
                    defmt::info!(
                        "MEKF anchored to true north: yaw={=f32}deg",
                        mekf.euler()[2] * RAD2DEG,
                    );
                }
                if mekf.update_mag(ut) {
                    mag_applied = mag_applied.wrapping_add(1);
                } else {
                    mag_rejected = mag_rejected.wrapping_add(1);
                }
            }
        }

        sample_count = sample_count.wrapping_add(1);

        // Bias-corrected gyro in °/s — this is what downstream PID expects.
        let bias_rad = mekf.bias();
        let gyro_corr_dps = [
            (gyro_rad[0] - bias_rad[0]) * RAD2DEG,
            (gyro_rad[1] - bias_rad[1]) * RAD2DEG,
            (gyro_rad[2] - bias_rad[2]) * RAD2DEG,
        ];

        let a_g = raw.accel_g();
        let euler_rad = mekf.euler();
        // Pack body-frame mag into the legacy ImuData mag slot in
        // mgauss × 10 (so 1 LSB = 0.1 mgauss = 0.01 µT) — wide enough
        // to hold ±32k mgauss in i16. Downstream consumers don't fuse
        // this; it's there for logging and future user-facing displays.
        let mag_i16 = [
            (last_mag_ut[0] * 100.0) as i16,
            (last_mag_ut[1] * 100.0) as i16,
            (last_mag_ut[2] * 100.0) as i16,
        ];
        let imu = ImuData {
            accel: [a_g[0] * G_MPS2, a_g[1] * G_MPS2, a_g[2] * G_MPS2],
            temperature: raw.temp_c(),
            gyro: gyro_corr_dps,
            angle: [
                euler_rad[0] * RAD2DEG,
                euler_rad[1] * RAD2DEG,
                euler_rad[2] * RAD2DEG,
            ],
            mag: mag_i16,
            pressure: 0,
            altitude_cm: 0,
            quaternion: mekf.quaternion(),
            updated: UPDATED_ACCEL | UPDATED_GYRO | UPDATED_ANGLE | UPDATED_QUAT,
        };
        IMU_DATA.signal(imu);
        IMU_DATA_FOR_NAV.signal(imu);
        // Feed the position KF at 100 Hz — matches the accel-update
        // cadence so the signalled sample is the freshest fused one.
        if on_kf_tick {
            IMU_DATA_FOR_KF.signal(ImuData {
                accel: [kf_accel_g[0] * G_MPS2, kf_accel_g[1] * G_MPS2, kf_accel_g[2] * G_MPS2],
                ..imu
            });
        }

        // 1 Hz health log. Includes sample count (should be ~8000),
        // fused Euler so we can see tilt test output live, and bias
        // magnitude so we can watch bias converge.
        if (now - last_report) >= Duration::from_secs(1) {
            let b_dps_mag = libm::sqrtf(
                (bias_rad[0] * RAD2DEG) * (bias_rad[0] * RAD2DEG)
                    + (bias_rad[1] * RAD2DEG) * (bias_rad[1] * RAD2DEG)
                    + (bias_rad[2] * RAD2DEG) * (bias_rad[2] * RAD2DEG),
            );
            // Samples published to RAW_IMU that this task never saw.
            let seq = IMU_SEQ.load(core::sync::atomic::Ordering::Relaxed);
            let missed = seq.wrapping_sub(report_seq).saturating_sub(sample_count);
            report_seq = seq;
            defmt::info!(
                "MEKF {} samples/s (missed {}), accel_upd={}/{}rej, accel_clip={}/{} windows, mag_upd={}/{}rej, euler=[{=f32},{=f32},{=f32}]deg, |bias|={=f32}dps, gps_lag={}ms learned={}",
                sample_count,
                missed,
                updates_applied,
                updates_rejected,
                accel_clipped,
                accel_windows,
                mag_applied,
                mag_rejected,
                euler_rad[0] * RAD2DEG,
                euler_rad[1] * RAD2DEG,
                euler_rad[2] * RAD2DEG,
                b_dps_mag,
                (matched.latency().0 * 1000.0) as u32,
                matched.latency().1,
            );
            sample_count = 0;
            updates_applied = 0;
            updates_rejected = 0;
            accel_clipped = 0;
            accel_windows = 0;
            mag_applied = 0;
            mag_rejected = 0;
            last_report = now;
        }
    }
}

// ---- Position KF Task (Phase 4b + 4c.1) ----
// 6-state position/velocity Kalman filter driven by:
//   - IMU prediction at 100 Hz (matches the MEKF accel-update cadence
//     so every prediction uses a gravity-corrected attitude).
//   - GPS position updates at ~1 Hz (NMEA default) — fuses once home
//     is latched.
//   - Baro altitude updates at ~25 Hz — fuses once `p_ref` is latched
//     at arm time.
//
// The two sensor paths are independent. The KF runs on whichever is
// available — GPS-only, baro-only, both, or (briefly) neither. The
// soft arm gate in `arming.rs` requires *one* of the two to be live.
//
// GPS path:
//   1. Each incoming NMEA fix is gated on `FIX3D && sats >= MIN_SATS &&
//      hdop < HDOP_THRESH`.
//   2. Home origin latches against the third consecutive lat/lon-fresh
//      good fix (three-streak guards against single-fix cold-start
//      glitches without paying a 30-s buffer window). Home is
//      *provisional* until ARM re-anchors it.
//   3. Every subsequent good fix fuses as local NED relative to home.
//      The R-matrix is scaled by HDOP at fuse time, so noisier fixes
//      contribute proportionally less.
//
// Baro path:
//   1. The first baro sample seeds a *provisional* `p_ref_pa`. From
//      that point on, every sample fuses via `update_baro`. Pre-arm
//      altitude is meaningful (bounded to baro noise) instead of
//      drifting on pure IMU integration.
//   2. On the Disarmed→Armed transition the current pressure becomes
//      `p_ref_pa` and the KF state is reset to (0,0,0,0,0,0). Home is
//      also re-anchored to the current GPS fix if one is healthy.
//      Altitude and position thus read ~0 at arm regardless of how
//      far the provisional origins drifted pre-arm.
//
// History notes:
//   - Pre-2026-05-15: home required a two-stage spatial-stability
//     buffer (30 s fast / 60 s slow) and baro fusion was gated on a
//     post-arm flag. The buffer never latched against the receiver's
//     actual sats/hdop output; baro never fused pre-arm, so pre-arm
//     altitude drifted unbounded. Both replaced with the simpler
//     HDOP-only gate + always-fusing baro above.
//   - Pre-Alpha: baro p_ref coupled to GPS-anchored KF altitude as a
//     workaround for the previous board's flaky DPS310. The H743's
//     SPL06 is reliable enough to drop that coupling.

#[embassy_executor::task]
async fn pos_kf_task(stored_latency: Option<(u16, persist::record::GpsSignature)>) {
    use nalgebra::{Quaternion, UnitQuaternion, Vector3};

    const HZ: u64 = 100;
    const PERIOD_MS: u64 = 1000 / HZ;
    const DT: f32 = 1.0 / HZ as f32;

    // GPS per-fix quality gate. Below `MIN_SATS` or above `HDOP_THRESH`
    // the fix is dropped (no fuse, no streak increment). `HDOP_THRESH`
    // also caps the per-fuse R-matrix scale below.
    const MIN_SATS: u8 = 4;
    const HDOP_THRESH: f32 = 2.5;
    // Velocity gate, in the receiver's own units. NAV-PVT's sAcc is a
    // direct 1σ ground-speed estimate, which beats inferring velocity
    // quality from satellite geometry -- DOP cannot see multipath or
    // interference. 1.0 m/s is generous: a healthy consumer module
    // reports 0.05-0.2 m/s, and anything approaching 1 m/s is a solution
    // that should not be steering the filter. Falls back to the DOP gate
    // on the NMEA path, which reports no accuracy at all.
    const MAX_S_ACC_MS: f32 = 1.0;
    // Home-latch streak: require this many consecutive lat/lon-fresh
    // good fixes before latching home. Three is enough to dodge the
    // single-fix cold-start glitches some modules emit when they
    // first start solving, without paying a fixed time window.
    const STREAK_TO_LATCH: u8 = 3;
    // Base σ values fed into `update_gps_scaled`. Scaled by the
    // current HDOP (clamped to [1.0, HDOP_THRESH]) so each fix's
    // influence tracks its reported uncertainty.
    const BASE_SIGMA_GPS_H: f32 = PosKfParams::FIRMWARE.sigma_gps_h;
    const BASE_SIGMA_GPS_V: f32 = PosKfParams::FIRMWARE.sigma_gps_v;

    // Noise figures are shared with the host evaluation loop
    // (sim::est_eval) through PosKfParams, so a value tuned there is the
    // value that flies. The KF lets baro dominate altitude via the much
    // smaller σ_baro.
    let mut kf = PosKf::with_params([0.0, 0.0, 0.0], &PosKfParams::FIRMWARE);
    kf.set_range_live_s(RangeFusionParams::FIRMWARE.live_s);

    // Rangefinder geometry: mounting configuration, the only per-sensor
    // knowledge the FC holds. Boresight in the FRD body frame: straight
    // down for a downward mount (the module's sensors share one rigid
    // mount). `range_ground_reading_m` is the vertical range each sensor
    // reports with the vehicle resting on flat ground; it is subtracted so
    // height above ground is 0 at touchdown, matching the ground state,
    // which is zeroed at arm with the vehicle on the ground. All 0 until a
    // mount exists. The match is exhaustive so a new source must be given
    // a value.
    const RANGE_BORESIGHT_BODY: [f32; 3] = [0.0, 0.0, 1.0];
    fn range_ground_reading_m(source: drivers::range::RangeSource) -> f32 {
        use drivers::range::RangeSource;
        match source {
            RangeSource::Ptgc12x => 0.0,
            RangeSource::TfminiPlus => 0.0,
        }
    }
    // Height above ground is published as fresh while a range was fused
    // within this time. Precision is not judged here: each consumer gates
    // on `hagl_sigma_m` (control/modes.rs, `PosEstimate::hagl_within`).
    const HAGL_FRESH_AGE_S: f32 = 1.0;
    let mut range_fused_sec: u32 = 0;
    let mut range_rejected_sec: u32 = 0;

    // Baro state. `p_ref_pa` is provisional from the first baro
    // sample, then re-anchored on the Disarmed→Armed event so
    // altitude reads ~0 at arm. `p_ref_at_arm` is just a marker — it
    // *doesn't* gate fusion, which runs whenever a `p_ref_pa` exists.
    let mut p_ref_pa: f32 = 0.0;
    let mut p_ref_provisional = true;
    let mut p_ref_at_arm = false;
    let mut last_baro_pressure: Option<f32> = None;

    // Bumped each time the arm latch is consumed (re-origin done). Published
    // in the estimate so the navigation task knows the post-arm zero has
    // landed before it captures altitude/position targets.
    let mut arm_origin_seq: u32 = 0;

    // Home-origin latch state. Stored as f64 for lat/lon to preserve
    // sub-metre resolution; the geodetic helper handles the cast.
    // `home_latched` retains its prior semantics for downstream
    // consumers ("home origin is set, GPS pos fusion is active").
    let mut home_lat: f64 = 0.0;
    let mut home_lon: f64 = 0.0;
    let mut home_alt_msl: f32 = 0.0;
    let mut home_latched = false;
    // Counts consecutive lat/lon-fresh good fixes; reset on any bad
    // fix or stale (duplicate-lat/lon) signal. Latches at
    // `STREAK_TO_LATCH`.
    let mut good_fix_streak: u8 = 0;

    let mut last_imu: Option<ImuData> = None;
    // `None` until the first baro sample arrives. The arming gate
    // (`baro_ready`) and the readiness flag (`altitude_ready`) both
    // derive freshness from this — initialising to `Instant::now()`
    // would mean "fresh" at task spawn before any sample existed,
    // a startup race that could let the arm FSM clear baro-only
    // arming with the baro completely absent.
    let mut last_baro_t: Option<Instant> = None;
    let mut baro_updates_sec: u32 = 0;
    // Three GPS counters so the 1 Hz log distinguishes "signal events
    // received" (driven by the gps_task's UART wake rate) from "actual
    // measurements fused" (one per GGA / RMC cycle once dedupe kicks in).
    let mut gps_signals_sec: u32 = 0;
    let mut gps_pos_fuses_sec: u32 = 0;
    let mut gps_vel_fuses_sec: u32 = 0;
    let mut last_gps: Option<GpsData> = None;

    // Dedupe state — guards against per-sentence NMEA storms re-fusing
    // the same GGA reading 3–5 times. NaN sentinel means "no prior
    // fuse"; any real GPS coord compares unequal.
    let mut last_fused_lat: f64 = f64::NAN;
    let mut last_fused_lon: f64 = f64::NAN;
    let mut last_fused_speed: f32 = f32::NAN;
    let mut last_fused_course: f32 = f32::NAN;
    let mut last_fused_epoch: Option<u32> = None;
    let mut gps_accel = gps_accel::GpsAccelEstimator::default();
    let mut last_vel_fix_at = Instant::now();
    let mut vel_clock_ms: u32 = 0;
    // Whether GPS is current, for mode selection (control::modes). Fed by
    // every good-quality fix, deduplicated or not: a stationary receiver
    // can repeat a position, and that is still a live fix.
    let mut gps_freshness = control::modes::GpsFreshness::new();
    let mut gps_was_fresh = false;
    // Sign check on the horizontal accelerometer axes (accel_mirror):
    // correlates body x/y specific force with GPS velocity. Runs only
    // armed and with a magnetometer-anchored heading. Warning only: it
    // cannot separate a fault from turbulence reliably (sim-eval gusts),
    // so it never removes the accelerometer from the estimate.
    let mut accel_mirror = accel_mirror::AccelMirrorMonitor::new(accel_mirror::MirrorParams::DEFAULT);
    // GPS latency for the delay-matched compensation in mekf_task:
    // vertical channel (raw body-z specific force against the receiver's
    // altitude). Altitudes are fed only while armed and under
    // LATENCY_MAX_TILT_DEG, where body z is close to vertical: in a tilt of
    // theta the body-z channel reads the vertical acceleration plus
    // (T/m)(cos theta - 1), about -1.5 m/s² at 30 deg. A latency stored by
    // a previous flight applies once gps_task has identified the receiver
    // and only if it is the same one (gps_latency::stored_latency_for),
    // and then only in part until confirmed (LatencyTracker).
    //
    // Storing: a flash sector erase runs with all interrupts masked for
    // its duration (embassy-stm32 critical section), stalling the 8 kHz
    // chain. So a learned latency that gps_latency::should_store accepts
    // is saved only after the aircraft has been disarmed and still (gyro
    // and accel within the bounds below) for LATENCY_SAVE_STILL_S, never
    // on the disarm itself, which may be a failsafe.
    const LATENCY_MAX_TILT_DEG: f32 = 25.0;
    const LATENCY_SAVE_STILL_S: f32 = 10.0;
    const STILL_GYRO_DPS: f32 = 5.0;
    const STILL_ACCEL_G: f32 = 0.1;
    let cos_max_tilt = libm::cosf(LATENCY_MAX_TILT_DEG.to_radians());
    let mut stored_latency = stored_latency;
    let mut gps_signature: Option<persist::record::GpsSignature> = None;
    let mut latency_save_pending: Option<(u16, persist::record::GpsSignature)> = None;
    let mut still_disarmed_s: f32 = 0.0;
    let mut latency = gps_latency::LatencyTracker::new(None);
    let mut latency_logged = false;
    let mut was_armed = false;

    let mut ticker = Ticker::every(Duration::from_millis(PERIOD_MS));
    let mut last_report = Instant::now();

    defmt::info!("PosKF task started (100 Hz predict; baro + GPS + rangefinder fusion)");

    loop {
        ticker.next().await;

        // Age the GPS-derived acceleration every tick, not just on a fix.
        // Without this a lost receiver would leave the last acceleration
        // applied to the attitude update indefinitely -- worse than no
        // compensation, because it is confidently wrong. tick() fades it
        // out once fixes stop, and re-signalling every tick means the MEKF
        // sees the decay rather than holding a stale value of its own.
        gps_accel.tick(PERIOD_MS as f32 * 1e-3);
        GPS_ACCEL_NED.signal(gps_accel.accel_ned());
        GPS_ACCEL_FRESH.store(
            gps_accel.is_fresh(),
            core::sync::atomic::Ordering::Relaxed,
        );

        let mut gps_fix_now = false;

        // ---- Pull latest IMU for predict ----
        if let Some(imu) = IMU_DATA_FOR_KF.try_take() {
            last_imu = Some(imu);
            accel_mirror.push_accel([imu.accel[0], imu.accel[1]]);
        }
        latency.tick(last_imu.map_or(-G_MPS2, |imu| imu.accel[2]));
        let armed_now = ARMED_FLAG.load(core::sync::atomic::Ordering::Relaxed);

        // ---- Predict with world-frame kinematic accel ----
        // Rotate body specific force by the MEKF quaternion (body→nav),
        // then add gravity to recover inertial accel in NED world.
        // If we haven't seen an IMU yet, coast with zero accel.
        if let Some(imu) = last_imu {
            let [qw, qx, qy, qz] = imu.quaternion;
            let q = UnitQuaternion::from_quaternion(Quaternion::new(qw, qx, qy, qz));
            let sf_body = Vector3::new(imu.accel[0], imu.accel[1], imu.accel[2]);
            let sf_world = q * sf_body;
            // NED: +Z down, so kinematic = specific force + [0, 0, +g].
            let a_world = [sf_world.x, sf_world.y, sf_world.z + G_MPS2];
            if KF_ACCEL_CLIPPED.load(core::sync::atomic::Ordering::Relaxed) {
                kf.predict_with_sigma([0.0; 3], DT, PosKfParams::FIRMWARE.coast_sigma_a);
            } else {
                kf.predict(a_world, DT);
            }
        } else {
            kf.predict([0.0, 0.0, 0.0], DT);
        }

        // ---- GPS update (sensor-driven) ----
        //
        // Single-stage HDOP gate: a fix must clear FIX3D / MIN_SATS /
        // HDOP_THRESH (`GpsData::fix_quality_ok`) to be considered, and
        // that applies to the VELOCITY path as well as position -- see
        // the note on that gate below. Home latches against the third
        // consecutive lat/lon-fresh good fix; from that point every
        // good lat/lon-fresh fix fuses as `update_gps_scaled`, with
        // σ_h / σ_v scaled by the fix's HDOP so each measurement
        // contributes proportional to its reported uncertainty.
        //
        // Dedupe (lat/lon != last_fused_*) prevents per-sentence NMEA
        // signal storms from re-fusing the same GGA 3–5× and
        // over-shrinking P_pp; a duplicate signal also resets the
        // streak so it doesn't count toward the latch.
        if let Some(gps) = GPS_DATA_FOR_KF.try_take() {
            last_gps = Some(gps);
            gps_signals_sec = gps_signals_sec.wrapping_add(1);

            let good_fix = gps.fix_quality_ok(MIN_SATS, HDOP_THRESH);
            gps_fix_now = good_fix;
            let near_level = last_imu.is_some_and(|imu| {
                let [_, qx, qy, _] = imu.quaternion;
                1.0 - 2.0 * (qx * qx + qy * qy) >= cos_max_tilt
            });
            if armed_now && good_fix && near_level {
                if let Some(e) = gps.alt_epoch_ms {
                    latency.on_altitude(gps.altitude_m, e, gps.epoch_wrap_ms);
                }
            }

            let pos_fresh =
                gps.latitude != last_fused_lat || gps.longitude != last_fused_lon;

            if good_fix && pos_fresh {
                good_fix_streak = good_fix_streak.saturating_add(1);

                if !home_latched && good_fix_streak >= STREAK_TO_LATCH {
                    home_lat = gps.latitude;
                    home_lon = gps.longitude;
                    home_alt_msl = gps.altitude_m;
                    home_latched = true;
                    defmt::info!(
                        "PosKF home latched (provisional): lat={=f32} lon={=f32} alt_msl={=f32}m | sats={} hdop={=f32}",
                        gps.latitude as f32,
                        gps.longitude as f32,
                        gps.altitude_m,
                        gps.satellites,
                        gps.hdop,
                    );
                }

                if home_latched {
                    let ned = geodetic_to_local_ned(
                        gps.latitude,
                        gps.longitude,
                        gps.altitude_m,
                        home_lat,
                        home_lon,
                        home_alt_msl,
                    );
                    // Scale R by HDOP. hdop=1 → unity; hdop≥HDOP_THRESH
                    // is the noisiest fix we accept, capped so the worst
                    // case still has *some* influence.
                    let r_scale = gps.hdop.clamp(1.0, HDOP_THRESH);
                    let sigma_h = BASE_SIGMA_GPS_H * r_scale;
                    let sigma_v = BASE_SIGMA_GPS_V * r_scale;
                    kf.update_gps_scaled(ned, sigma_h, sigma_v);
                    gps_pos_fuses_sec = gps_pos_fuses_sec.wrapping_add(1);
                    last_fused_lat = gps.latitude;
                    last_fused_lon = gps.longitude;
                    // Per-fuse trace. One line per actual fuse (~1/s
                    // post-dedupe). meas_N/E is the measurement, post_N/E
                    // is the filter's state after fusing. Tight match =
                    // filter tracks GPS; big delta = filter is smoothing
                    // heavily toward its prior.
                    let post_n = kf.x[0];
                    let post_e = kf.x[1];
                    defmt::info!(
                        "gps_fuse: lat={=f32} lon={=f32} hdop={=f32} | meas_N={=f32}m E={=f32}m | post_N={=f32}m E={=f32}m",
                        gps.latitude as f32,
                        gps.longitude as f32,
                        gps.hdop,
                        ned[0],
                        ned[1],
                        post_n,
                        post_e,
                    );
                }
            } else if !good_fix {
                // Any bad fix breaks the streak — the cold-start glitch
                // we're guarding against would otherwise sneak through
                // between two unrelated good fixes.
                good_fix_streak = 0;
            }
            // (duplicate-pos signals neither advance nor reset the streak;
            // they're a no-op for latch purposes.)

            // Velocity fusion runs independently of position (only on
            // fresh RMC/VTG) so stationary GPS doesn't keep re-fusing
            // (0, 0) every signal and over-shrinking P_vv. Below
            // ~0.3 m/s the receiver's course report is noise — clamp
            // to (0, 0), which still actively damps drift while
            // stationary but only once per fresh sample.
            // A new measurement epoch is a new sample even when speed and
            // course repeat exactly (hovering); a changed value counts too,
            // for a receiver whose time field does not resolve its rate.
            let vel_fresh = (gps.epoch_ms.is_some() && gps.epoch_ms != last_fused_epoch)
                || gps.ground_speed_ms != last_fused_speed
                || gps.course_deg != last_fused_course;
            // Velocity has its own gate, on the receiver's own sAcc.
            //
            // This gate used to be `fix_mode != NoFix && satellites >= 3`
            // with NO DOP check, while the position path required Fix3D,
            // MIN_SATS and HDOP_THRESH. That asymmetry is what let a
            // searching receiver drive the estimate: `update_gps_velocity`
            // builds a 6x2 gain, so it corrects the POSITION states too
            // through the cross-covariance, and `predict` integrates the
            // velocity state into position every tick. Before the home
            // latch there is no position fusion to pull any of that back,
            // so the error is unbounded.
            //
            // Velocity fusion still runs independently of `home_latched`,
            // which is correct: NED velocity needs no local origin. It is
            // the quality bar that had to match, not the latch.
            if vel_fresh && gps.velocity_quality_ok(MIN_SATS, MAX_S_ACC_MS, HDOP_THRESH) {
                let (vn, ve) = gps_velocity_ned(gps.ground_speed_ms, gps.course_deg);
                // σ from the receiver's sAcc where it exists, clamped so
                // an optimistic estimate cannot let one fix dominate and
                // an accepted fix always retains some influence.
                let sigma_v = gps.velocity_sigma_ms(
                    PosKf::SIGMA_GPS_VEL_DEFAULT,
                    MAX_S_ACC_MS,
                );
                kf.update_gps_velocity_scaled(vn, ve, sigma_v);
                // Differentiate the same velocity for the attitude
                // estimator. dt is the interval between the receiver's
                // measurement epochs, which carries none of the UART and
                // parsing jitter of arrival times; arrival time is the
                // fallback when the fix has no usable epoch.
                let now_vel = Instant::now();
                let dt_arrival = (now_vel - last_vel_fix_at).as_micros() as f32 * 1e-6;
                let dt_vel = match (last_fused_epoch, gps.epoch_ms) {
                    (Some(p), Some(c)) => drivers::nmea::epoch_delta_s(p, c, gps.epoch_wrap_ms)
                        .unwrap_or(dt_arrival),
                    _ => dt_arrival,
                };
                gps_accel.update(vn, ve, dt_vel);
                vel_clock_ms = vel_clock_ms.wrapping_add((dt_vel.clamp(0.0, 60.0) * 1000.0 + 0.5) as u32);
                GPS_VEL_FIX.signal(([vn, ve], vel_clock_ms));
                last_vel_fix_at = now_vel;
                if let Some(e) = gps.epoch_ms {
                    latency.on_velocity(e);
                }
                // accel_mirror takes the velocity before the deadband.
                let mirror_live = ARMED_FLAG.load(core::sync::atomic::Ordering::Relaxed)
                    && HEADING_ANCHORED.load(core::sync::atomic::Ordering::Relaxed);
                match (mirror_live, last_imu) {
                    (true, Some(imu)) => {
                        let [qw, qx, qy, qz] = imu.quaternion;
                        let yaw = libm::atan2f(2.0 * (qx * qy + qw * qz), qw * qw + qx * qx - qy * qy - qz * qz);
                        let up = (1.0 - 2.0 * (qx * qx + qy * qy)).clamp(-1.0, 1.0);
                        let tilt_deg = libm::acosf(up).to_degrees();
                        let crs = gps.course_deg.to_radians();
                        let v_ne = [
                            gps.ground_speed_ms * libm::cosf(crs),
                            gps.ground_speed_ms * libm::sinf(crs),
                        ];
                        if accel_mirror.on_fix(v_ne, yaw, tilt_deg, dt_vel) {
                            let z = accel_mirror.last_statistic().unwrap_or([0.0; 2]);
                            defmt::warn!(
                                "accel: horizontal specific force responds to velocity with the wrong sign (z x={=f32} y={=f32}) -- possible inverted x/y accel axis (check IMU orientation); estimator unchanged",
                                z[0], z[1],
                            );
                        }
                    }
                    _ => accel_mirror.hold(),
                }
                gps_vel_fuses_sec = gps_vel_fuses_sec.wrapping_add(1);
                last_fused_speed = gps.ground_speed_ms;
                last_fused_course = gps.course_deg;
                last_fused_epoch = gps.epoch_ms;
            }
        }

        // ---- GPS latency: publish, report, persist ----
        if let Some(sig) = GPS_SIGNATURE.try_take() {
            gps_signature = Some(sig);
            let prior = gps_latency::stored_latency_for(stored_latency, &sig);
            latency.set_prior(prior);
            match (prior, stored_latency) {
                (Some(p), _) => defmt::info!(
                    "GPS latency: stored {=f32} ms applies to this receiver ({=f32} ms used until confirmed)",
                    p * 1000.0,
                    p * gps_latency::PRIOR_FRACTION * 1000.0,
                ),
                (None, Some(_)) => defmt::info!("GPS latency: stored value is for a different receiver or setup; not used"),
                (None, None) => {}
            }
        }
        GPS_COMP_LATENCY_MS.store(
            libm::roundf(latency.latency_s() * 1000.0) as u32,
            core::sync::atomic::Ordering::Relaxed,
        );
        if let (false, Some(l)) = (latency_logged, latency.learned_s()) {
            latency_logged = true;
            defmt::info!(
                "GPS latency learned: {=f32} ms velocity path (altitude path {=f32} ms, arrival offset {=f32} ms)",
                l * 1000.0,
                latency.measured_s().unwrap_or(f32::NAN) * 1000.0,
                latency.offset_s().unwrap_or(f32::NAN) * 1000.0,
            );
        }
        if was_armed && !armed_now {
            if let (Some(l), Some(sig)) = (latency.learned_s(), gps_signature) {
                let ms = (libm::roundf(l * 1000.0) as u32).min(u16::MAX as u32 - 1) as u16;
                if gps_latency::should_store(stored_latency, &sig, ms) {
                    latency_save_pending = Some((ms, sig));
                }
            }
        }
        was_armed = armed_now;
        let still = last_imu.is_some_and(|imu| {
            let g = imu.gyro;
            let a = imu.accel;
            let a_g = libm::sqrtf(a[0] * a[0] + a[1] * a[1] + a[2] * a[2]) / G_MPS2;
            libm::sqrtf(g[0] * g[0] + g[1] * g[1] + g[2] * g[2]) < STILL_GYRO_DPS
                && (a_g - 1.0).abs() < STILL_ACCEL_G
        });
        still_disarmed_s = if !armed_now && still { still_disarmed_s + DT } else { 0.0 };
        if let (Some(save), true) = (latency_save_pending, still_disarmed_s >= LATENCY_SAVE_STILL_S) {
            latency_save_pending = None;
            stored_latency = Some(save);
            LATENCY_SAVE.signal(save);
        }

        // ---- Baro update (sensor-driven; None on non-25-Hz ticks) ----
        // The first sample seeds a *provisional* p_ref so pre-arm
        // altitude is bounded by baro noise instead of running away on
        // pure IMU integration. From the first sample on, every sample
        // fuses via `update_baro`. ARM re-anchors p_ref to the current
        // pressure (see below) so post-arm altitude reads ~0.
        if let Some(baro) = BARO_DATA.try_take() {
            last_baro_pressure = Some(baro.pressure_pa);
            last_baro_t = Some(Instant::now());
            if p_ref_provisional {
                p_ref_pa = baro.pressure_pa;
                p_ref_provisional = false;
                defmt::info!(
                    "PosKF provisional p_ref set: {=f32}Pa",
                    p_ref_pa,
                );
            }
            let alt_up = baro::pressure_to_altitude_m(baro.pressure_pa, p_ref_pa);
            kf.update_baro(alt_up);
            baro_updates_sec = baro_updates_sec.wrapping_add(1);
        }

        // ---- Rangefinder update (sensor-driven, up to ~103 Hz) ----
        // Every queued sample is fused once, in arrival order, whatever its
        // source. Slant range -> vertical with the MEKF attitude; R
        // inflated by (vz * latency)^2, using the sender's reported age
        // when there is one. Gating and terrain-step handling are in
        // PosKf::update_range.
        while let Ok(r) = RANGE_DATA.try_receive() {
            if let (drivers::range::RangeReading::Valid { range_m, sigma_m }, Some(imu)) =
                (r.reading, last_imu)
            {
                let rf = &RangeFusionParams::FIRMWARE;
                if let Some((vertical, cos_tilt)) =
                    range_to_vertical(range_m, imu.quaternion, RANGE_BORESIGHT_BODY, rf.max_tilt_deg)
                {
                    let latency_s = match r.age_ms {
                        Some(a) => f32::from(a) * 1e-3 + r.t_rx.elapsed().as_micros() as f32 * 1e-6,
                        None => rf.latency_s,
                    };
                    let s_v = sigma_m * cos_tilt;
                    let lag = kf.vz_up() * latency_s;
                    let sigma = libm::sqrtf(s_v * s_v + lag * lag);
                    match kf.update_range(vertical - range_ground_reading_m(r.source), sigma, rf) {
                        RangeFuse::Fused => range_fused_sec = range_fused_sec.wrapping_add(1),
                        RangeFuse::Rejected => range_rejected_sec = range_rejected_sec.wrapping_add(1),
                        RangeFuse::Reseeded => defmt::info!(
                            "PosKF: ground re-seeded from range (terrain step), hagl={=f32}m",
                            kf.height_above_ground().0
                        ),
                    }
                }
            }
        }

        // ---- Arm-time frame re-origin ----
        // Fired once on Disarmed→Armed by the navigation task. Re-anchor
        // both provisional origins to the current sensor state and zero
        // the full KF state so altitude and NED position both read ~0
        // immediately after arm — regardless of how far the pre-arm
        // estimates drifted on a noisy first-fix or a wandering baro.
        if ARM_LATCH.try_take().is_some() {
            // Re-anchor p_ref to current pressure (or warn if no baro).
            if let Some(p) = last_baro_pressure {
                p_ref_pa = p;
                p_ref_provisional = false;
                p_ref_at_arm = true;
                defmt::info!(
                    "PosKF arm: p_ref re-anchored to {=f32}Pa",
                    p_ref_pa,
                );
            } else {
                defmt::warn!(
                    "PosKF arm: no baro sample — p_ref stays at boot default",
                );
            }
            // Re-anchor home to current GPS fix if it's healthy. If GPS
            // isn't usable we leave home where it was (either pre-arm
            // provisional or unset).
            if let Some(gps) = last_gps.filter(|g| g.fix_quality_ok(MIN_SATS, HDOP_THRESH)) {
                home_lat = gps.latitude;
                home_lon = gps.longitude;
                home_alt_msl = gps.altitude_m;
                home_latched = true;
                last_fused_lat = gps.latitude;
                last_fused_lon = gps.longitude;
                defmt::info!(
                    "PosKF arm: home re-anchored to lat={=f32} lon={=f32} alt_msl={=f32}m",
                    gps.latitude as f32,
                    gps.longitude as f32,
                    gps.altitude_m,
                );
            } else if !home_latched {
                defmt::warn!(
                    "PosKF arm: no usable GPS — home origin unset, NED frame not anchored",
                );
            }
            // Zero the full KF state so position/velocity read as
            // (0,0,0,0,0,0) at the freshly-anchored origin. Without
            // this the KF would carry pre-arm drift into the first
            // post-arm samples and the operator would see a transient
            // pull-toward-zero on the very first fuses.
            for i in 0..6 {
                kf.x[i] = 0.0;
            }
            // p_ref was just re-anchored and the vehicle is on the ground
            // at the new origin: baro error and ground height are zero.
            kf.reset_ground_and_baro_error();

            // Signal to the navigation task that the re-origin for this arm
            // has landed (the published estimate now reflects the zero).
            arm_origin_seq = arm_origin_seq.wrapping_add(1);
        }

        // ---- Readiness ----
        // Altitude is meaningful if either sensor is currently anchored:
        // recent baro samples *or* a latched GPS home. Keyed on
        // `baro_fresh` (live freshness) rather than `p_ref_at_arm`
        // (one-shot arm marker) so we (a) don't misreport stale-true
        // if the baro dies mid-flight, and (b) include the pre-arm
        // window where baro is alive but we haven't armed yet.
        //
        // Freshness threshold: 1 s. The baro task signals at 125 Hz,
        // so a 1-s gap means at least ~125 missed samples — well past
        // the in-task recovery streak (~0.4 s) so we're not flapping
        // during normal bus-stuck recoveries.
        let baro_fresh = last_baro_t
            .map(|t| t.elapsed() < Duration::from_secs(1))
            .unwrap_or(false);
        let altitude_ready = baro_fresh || home_latched;

        // ---- Publish estimate ----
        let s = kf.state();
        gps_freshness.tick(DT, gps_fix_now);
        let gps_fresh = gps_freshness.is_fresh();
        if gps_fresh != gps_was_fresh {
            if gps_fresh {
                defmt::info!("GPS fixes current: position modes available");
            } else {
                defmt::warn!(
                    "GPS stale ({=f32} s without a good fix): PosHold -> AltHold, GPS rescue -> baro descent",
                    control::modes::GPS_STALE_AFTER_S,
                );
            }
            gps_was_fresh = gps_fresh;
        }
        let est = PosEstimate {
            position_ned: [s[0], s[1], s[2]],
            velocity_ned: [s[3], s[4], s[5]],
            altitude_up: kf.altitude_up(),
            vz_up: kf.vz_up(),
            p_ref_pa,
            // u32::MAX before the first baro sample — distinguishes
            // "never seen" from "stale by N ms" downstream.
            baro_age_ms: last_baro_t
                .map(|t| t.elapsed().as_millis() as u32)
                .unwrap_or(u32::MAX),
            altitude_ready,
            home_latched,
            gps_fresh,
            arm_origin_seq,
            hagl_m: kf.height_above_ground().0,
            hagl_sigma_m: kf.height_above_ground().1,
            hagl_fresh: kf.range_age_s() <= HAGL_FRESH_AGE_S,
        };
        POS_ESTIMATE.signal(est);

        // ---- 1 Hz health log ----
        if last_report.elapsed() >= Duration::from_secs(1) {
            let (sats, hdop, fix) = last_gps
                .map(|g| (g.satellites, g.hdop, g.fix_mode as u8))
                .unwrap_or((0, 99.99, 0));
            if altitude_ready {
                defmt::info!(
                    "PosKF: alt={=f32}m vz={=f32}m/s | N={=f32}m E={=f32}m | baro_fresh={} p_ref_at_arm={} home={} | {} baro/s | gps {}sig {}pos {}vel /s",
                    est.altitude_up,
                    est.vz_up,
                    est.position_ned[0],
                    est.position_ned[1],
                    baro_fresh,
                    p_ref_at_arm,
                    home_latched,
                    baro_updates_sec,
                    gps_signals_sec,
                    gps_pos_fuses_sec,
                    gps_vel_fuses_sec,
                );
            } else {
                defmt::info!(
                    "PosKF waiting: GPS sats={} hdop={=f32} fix={} baro_seen={} | gps {}sig {}pos {}vel /s",
                    sats,
                    hdop,
                    fix,
                    last_baro_pressure.is_some(),
                    gps_signals_sec,
                    gps_pos_fuses_sec,
                    gps_vel_fuses_sec,
                );
            }
            if range_fused_sec + range_rejected_sec > 0 || est.hagl_fresh {
                defmt::info!(
                    "PosKF range: {} fused {} rejected /s | hagl={=f32}m (1s {=f32}m, fresh={}) baro_err={=f32}m",
                    range_fused_sec,
                    range_rejected_sec,
                    est.hagl_m,
                    est.hagl_sigma_m,
                    est.hagl_fresh,
                    kf.baro_bias(),
                );
            }
            range_fused_sec = 0;
            range_rejected_sec = 0;
            baro_updates_sec = 0;
            gps_signals_sec = 0;
            gps_pos_fuses_sec = 0;
            gps_vel_fuses_sec = 0;
            last_report = Instant::now();
        }
    }
}

// ---- Baro Task (Phase 4) ----
// Owns I2C2 + SCL/SDA pins directly (not a pre-built I2c) so it can
// drop the driver and bitbang SCL to unstick the bus when the STM32
// I2C peripheral latches BUSY/ARLO on some platforms.
// If it times out at the 25 Hz tick rate, we use a recovery sequence.
// timeouts at the 25 Hz tick rate (≈25 errs/s), no reads.
//
// Recovery sequence:
//   1. Drop the `I2c` — this disconnects pins and disables I2C2 RCC.
//   2. Drive SCL as **open-drain** output (never push-pull!), toggle 9×
//      at ~100 kHz. Slave finishes whatever partial byte it was holding
//      SDA low for.
//   3. Manual STOP: drive SDA low then release high, both with SCL
//      high — also open-drain. Slave returns to idle.
//   4. Rebuild I2c, rerun detect + DPS310 init.
//
// !! SAFETY: open-drain is NOT optional. Slaves are allowed to clock-
// stretch (hold SCL low) and to drive SDA low during a transaction. A
// push-pull output fighting that short-circuits the MCU's PMOS through
// the slave's NMOS — that killed the onboard DPS310 on this board on
// 2026-04-20. Never `Output::new` on an I2C pin; always
// `OutputOpenDrain::new`.
//
// The bitbang runs on *every* rebuild after the first, not just the
// read-streak path — field-observed second hang had detect pass and
// init fail with I2C error, and without bitbanging between retry
// attempts the rebuild would just re-hang indefinitely.
//
// The outer loop gives up after `MAX_INIT_ATTEMPTS` failures so a
// totally absent baro stops spamming the log — reboot after the
// external baro is wired in. A dead bus should not take the FC down,
// and pos_kf_task handles missing baro via GPS-only altitude.

const BARO_ERR_STREAK_RECOVERY: u32 = 50; // ~0.4 s at 125 Hz
const BARO_TIMEOUT_MS: u64 = 5; // shorter wastes less CPU when stuck
const BARO_MAX_INIT_ATTEMPTS: u32 = 5; // give up after this many detect/init failures
/// Magnetometer probes before giving up, and the gap between them. Five
/// probes over eight seconds covers a GPS module that powers up slowly;
/// each probe is a full 0x08-0x77 scan, cheap because a NACK is immediate.
const MAG_MAX_PROBES: u32 = 5;
const MAG_REPROBE_S: u64 = 2;

#[embassy_executor::task]
async fn baro_task(
    mut i2c_per: embassy_stm32::Peri<'static, embassy_stm32::peripherals::I2C2>,
    mut scl: embassy_stm32::Peri<'static, embassy_stm32::peripherals::PB10>,
    mut sda: embassy_stm32::Peri<'static, embassy_stm32::peripherals::PB11>,
) {
    use drivers::baro::{self, BaroChip, Spl06};
    use embassy_stm32::gpio::{Level, OutputOpenDrain, Speed};
    use embassy_stm32::i2c::{Config as I2cConfig, I2c};
    use embassy_stm32::time::Hertz;
    use embassy_time::Timer;
    use core::f32::consts::PI;
    const RAD2DEG: f32 = 180.0 / PI;

    let make_cfg = || {
        let mut c = I2cConfig::default();
        c.frequency = Hertz(400_000);
        c.timeout = Duration::from_millis(BARO_TIMEOUT_MS);
        c
    };

    let mut recovery_count: u32 = 0;
    let mut init_failures: u32 = 0;
    let mut first_iter = true;

    // Outer loop: (re)build I2c, detect + init, run read loop until it
    // asks for recovery. The reborrow()s keep ownership of the raw Peris
    // here so we can drop the I2c and bitbang SCL directly.
    loop {
        if init_failures >= BARO_MAX_INIT_ATTEMPTS {
            defmt::warn!(
                "Baro: {} consecutive init failures — giving up (reboot after wiring external baro)",
                init_failures,
            );
            return;
        }

        // Always bitbang before rebuild (except on the very first boot
        // build). Cheap (~100 µs), idempotent when the bus is already
        // idle, essential when detect/init failed and left it stuck.
        //
        // Both SCL and SDA use OutputOpenDrain — slaves are allowed to
        // drive either line low, and a push-pull output fighting that
        // shorts the MCU output stage through the slave's NMOS. See the
        // safety note on this task.
        if !first_iter {
            Timer::after(Duration::from_millis(2)).await;
            {
                let mut scl_out = OutputOpenDrain::new(scl.reborrow(), Level::High, Speed::Low);
                for _ in 0..9 {
                    scl_out.set_low();
                    Timer::after(Duration::from_micros(5)).await;
                    scl_out.set_high();
                    Timer::after(Duration::from_micros(5)).await;
                }
                let mut sda_out = OutputOpenDrain::new(sda.reborrow(), Level::Low, Speed::Low);
                Timer::after(Duration::from_micros(5)).await;
                sda_out.set_high();
                Timer::after(Duration::from_micros(5)).await;
            }
            Timer::after(Duration::from_millis(10)).await;
        }
        first_iter = false;

        let mut i2c = I2c::new_blocking(
            i2c_per.reborrow(),
            scl.reborrow(),
            sda.reborrow(),
            make_cfg(),
        );

        let chip = match baro::detect(&mut i2c) {
            Ok(c) => {
                defmt::info!("Baro detected: {} ({:?})", baro::name(c), c);
                c
            }
            Err(e) => {
                init_failures = init_failures.saturating_add(1);
                defmt::warn!(
                    "Baro detect failed: {:?} ({}/{}) — bitbang + retry in 1 s",
                    e,
                    init_failures,
                    BARO_MAX_INIT_ATTEMPTS,
                );
                drop(i2c);
                Timer::after(Duration::from_secs(1)).await;
                continue;
            }
        };

        let addr = match chip {
            BaroChip::Spl06  { addr } => addr,
            BaroChip::Dps310 { addr } => addr, // fallback; not on this board
            BaroChip::Bmp280 { addr: _ } => {
                defmt::warn!("BMP280 detected but driver not yet implemented");
                return;
            }
        };

        let spl = match Spl06::init(&mut i2c, addr).await {
            Ok(d) => d,
            Err(e) => {
                init_failures = init_failures.saturating_add(1);
                defmt::error!(
                    "SPL06 init failed: {:?} ({}/{}) — bitbang + retry in 1 s",
                    e,
                    init_failures,
                    BARO_MAX_INIT_ATTEMPTS,
                );
                drop(i2c);
                Timer::after(Duration::from_secs(1)).await;
                continue;
            }
        };

        // A successful init means the chip is healthy; reset the
        // give-up counter so a later bus-stuck recovery doesn't count
        // against the boot-time init budget.
        init_failures = 0;

        // ---- Magnetometer (same bus, optional) ----
        // The mag shares I2C2 with the baro. We init it here so it can't
        // get stuck waiting for the bus owner — if absent or DOA, we
        // continue without mag fusion (yaw stays unobservable in the
        // MEKF, exactly the pre-magnetometer behaviour). We poll once per
        // tick (125 Hz); the continuous-mode parts' own ODR caps the
        // effective rate, and the single-shot IST8310 is re-triggered
        // from each poll.
        //
        // Re-probed a few times from the read loop if nothing answered:
        // a compass on the GPS connector is powered through that module
        // and can come up after this task does.
        let mut mag = Compass::probe(&mut i2c).await;
        let mut mag_probes: u32 = 1;
        let mut last_mag_probe = Instant::now();

        // ---- Read loop ----
        // SPL06 configured at 128 Hz; tick at 8 ms (125 Hz) to consume
        // each new sample without skipping. The LIS2MDL runs at 100 Hz
        // and the HMC5883L at 75 Hz, so polling at 125 Hz yields some
        // duplicate samples; the QMC5883L runs at 200 Hz so we
        // undersample it instead. The IST8310 has no continuous mode:
        // each poll collects the last single-shot result and triggers
        // the next, so it samples AT the poll rate (6 ms conversion fits
        // the 8 ms tick). All harmless — the MEKF does a try_take and
        // skips when no new data arrived.
        let mut ticker = Ticker::every(Duration::from_millis(8)); // 125 Hz
        let mut reads: u32 = 0;
        let mut errs: u32 = 0;
        let mut mag_reads: u32 = 0;
        let mut mag_errs: u32 = 0;
        // Ticks where the single-shot part had no result yet. Should be
        // ~0; anything near the poll rate means it is never completing.
        let mut mag_wait: u32 = 0;
        let mut streak: u32 = 0;
        let mut last_report = Instant::now();
        let mut last_sample: Option<(BaroSample, Instant)> = None;
        let mut last_mag: Option<MagSample> = None;

        let recover = loop {
            ticker.next().await;
            match spl.read(&mut i2c) {
                Ok(s) => {
                    last_sample = Some((s, Instant::now()));
                    BARO_DATA.signal(s);
                    reads = reads.wrapping_add(1);
                    streak = 0;
                }
                Err(_) => {
                    errs = errs.wrapping_add(1);
                    streak = streak.saturating_add(1);
                }
            }

            if mag.is_none()
                && mag_probes < MAG_MAX_PROBES
                && Instant::now() - last_mag_probe >= Duration::from_secs(MAG_REPROBE_S)
            {
                mag_probes += 1;
                defmt::info!("Magnetometer: re-probing ({}/{})", mag_probes, MAG_MAX_PROBES);
                mag = Compass::probe(&mut i2c).await;
                last_mag_probe = Instant::now();
                if mag.is_none() && mag_probes >= MAG_MAX_PROBES {
                    defmt::warn!("Magnetometer: giving up after {} probes", MAG_MAX_PROBES);
                }
            }

            // Mag read shares the bus and is independent of baro success.
            // A mag I2C error doesn't extend the baro recovery streak —
            // they're separate devices and we don't want one bad mag
            // read forcing a baro bus reset.
            if let Some(m) = mag.as_ref() {
                match m.read(&mut i2c) {
                    Ok(Some(s)) => {
                        MAG_DATA.signal(s);
                        last_mag = Some(s);
                        mag_reads = mag_reads.wrapping_add(1);
                    }
                    Ok(None) => mag_wait = mag_wait.wrapping_add(1), // single-shot part still converting
                    Err(_) => {
                        mag_errs = mag_errs.wrapping_add(1);
                    }
                }
            }

            if Instant::now() - last_report >= Duration::from_secs(1) {
                match (reads, last_sample) {
                    (0, Some((s, t))) => {
                        let age_ms = (Instant::now() - t).as_millis() as u32;
                        defmt::info!(
                            "Baro 0 reads/s, {} errs — bus stuck (last P={=f32}Pa T={=f32}C age={=u32}ms); mag {}/s, {} errs, {} not-ready",
                            errs,
                            s.pressure_pa,
                            s.temperature_c,
                            age_ms,
                            mag_reads,
                            mag_errs,
                            mag_wait,
                        );
                    }
                    (0, None) => {
                        defmt::info!(
                            "Baro 0 reads/s, {} errs — bus stuck (no sample yet); mag {}/s, {} errs, {} not-ready",
                            errs, mag_reads, mag_errs, mag_wait,
                        );
                    }
                    _ => {
                        let (p, t) = last_sample
                            .map(|(s, _)| (s.pressure_pa, s.temperature_c))
                            .unwrap_or((0.0, 0.0));
                        defmt::info!(
                            "Baro {} reads/s, {} errs — P={=f32}Pa T={=f32}C; mag {}/s, {} errs, {} not-ready",
                            reads,
                            errs,
                            p,
                            t,
                            mag_reads,
                            mag_errs,
                            mag_wait,
                        );
                    }
                }
                // Bring-up instrumentation: the RAW field, once a second,
                // before the hard-iron offset is removed. mekf_task logs the
                // corrected field and the heading the estimator uses; this
                // line shows what the sensor delivers, for checking scale and
                // mounting. Its heading is uncorrected and, with a large
                // offset, barely moves under yaw.
                if let Some(m) = last_mag {
                    let v = m.ut();
                    // NED convention, as AttitudeMekf::mag_heading_rad:
                    // heading = -atan2(y, x), in 0..360.
                    let mut hdg: f32 = -libm::atan2f(v[1], v[0]) * RAD2DEG;
                    if hdg < 0.0 {
                        hdg += 360.0;
                    }
                    defmt::info!(
                        "Mag raw, no hard-iron correction: |B|={=f32} uT body [{=f32}, {=f32}, {=f32}] uT, uncorrected heading {=f32} deg",
                        m.magnitude_ut(), v[0], v[1], v[2], hdg
                    );
                }
                reads = 0;
                errs = 0;
                mag_reads = 0;
                mag_errs = 0;
                mag_wait = 0;
                last_report = Instant::now();
            }

            if streak >= BARO_ERR_STREAK_RECOVERY {
                break true;
            }
        };

        if recover {
            recovery_count = recovery_count.saturating_add(1);
            defmt::warn!(
                "Baro: I2C bus stuck ({} consecutive errs), recovering (n={})",
                streak,
                recovery_count,
            );
            drop(i2c);
            // Fall through — top of outer loop runs the bitbang + rebuild.
        }
    }
}



// ---- Navigation (outer) loop, 100 Hz ----
// Arming, mode selection, altitude/position control and the attitude
// MPC; publishes rate setpoints and thrust to control_loop via OUTER_CMD.
//
// Runs on the thread-mode executor. The MPC solve computes without
// yielding, which is why the 8 kHz chain is on EXECUTOR_FAST: it
// preempts this task instead of waiting for the solve to finish.

#[embassy_executor::task]
async fn navigation_task() {
    use core::f32::consts::PI;
    const DEG2RAD: f32 = PI / 180.0;
    const RAD2DEG: f32 = 180.0 / PI;

    // ---- Arming state machine ----
    let mut arming = ArmingStateMachine::new();
    // Soft arm gate — baro alone is enough on a normal FC. Bench mode
    // only needs `require_altitude_ref = false` if neither baro nor
    // GPS hardware is present.

    // ---- Trajectory and attitude loops (100 Hz) ----
    // Mode logic, altitude and position hold, and the attitude controller
    // selected by FLIGHT_TUNING.
    let mut outer = OuterLoop::new(&FLIGHT_AIRFRAME, &FLIGHT_TUNING, MPC_DT);

    // ---- Sensor state ----
    let mut last_rc = RcChannels {
        channels: [992; 16],
    };
    let mut last_imu = ImuData::new();
    let mut last_gps = GpsData::new();
    let mut last_pos_est: Option<PosEstimate> = None;
    let mut imu_last_seen = Instant::now();
    let mut last_armed = false;

    // ---- Flight mode state ----
    let mut flight_mode = FlightMode::Acro;
    let mut entry = EntryState::new();

    // Arm-time re-origin gate + "have the current mode's targets been
    // captured yet" flag. Together they withhold altitude/position target
    // capture until the PosKF has zeroed for this arm, then capture exactly
    // once — even if the mode was entered during the arm/re-origin window.
    let mut arm_origin_sync = ArmOriginSync::new();

    // GPS-COG yaw gating: only trust course when genuinely flying forward.
    let mut cal_sw_prev = false;
    let mut armed_prev_cal = false;

    // ---- Loop timing instrumentation ----
    // Tracks how long each control loop iteration takes.
    // If loop_time exceeds 5ms (200 Hz budget), we're overrunning.
    let mut loop_time_us_max: u32 = 0;
    let mut loop_time_us_sum: u32 = 0;
    let mut mpc_time_us_max: u32 = 0;
    let mut nav_time_us_max: u32 = 0;
    let mut mpc_time_us_last: u32 = 0;
    let mut mpc_iters_last: u32 = 0;
    let mut mpc_iters_max: u32 = 0;
    let mut overrun_count: u32 = 0;
    let mut timing_sample_count: u32 = 0;

    // ---- Main loop: 100 Hz ----
    // Period and dt come from the MPC module so the outer control loop and
    // the MPC's discretised model can never run at different rates.
    let mut ticker = Ticker::every(Duration::from_micros(MPC_PERIOD_US));
    let mut cycle_count: u32 = 0;
    let dt: f32 = MPC_DT; // 100 Hz (== mpc::MPC_PERIOD_US)

    // ---- MPC warm-up ----
    // Run one throwaway solve so the first in-flight solve (on arm)
    // isn't a cold-start. This surfaces any init-time crashes here
    // on the bench instead of at the worst possible moment, and lets
    // `mpc_max` start counting from a representative value instead of
    // a pathological first-call spike.
    {
        let warmup_start = cortex_m::peripheral::DWT::cycle_count();
        outer.attitude.set_reference([0.0, 0.0, 0.0], [0.0, 0.0, 0.0]);
        let _ = outer.attitude.solve([0.0, 0.0, 0.0], [0.0, 0.0, 0.0]);
        outer.reset();
        let warmup_us = dwt_elapsed_us(warmup_start);
        defmt::info!("MPC warm-up solve completed in {}us", warmup_us);
    }

    defmt::info!("Control loop starting at 200 Hz (5ms budget)");

    loop {
        ticker.next().await;
        cycle_count = cycle_count.wrapping_add(1);
        let loop_start = cortex_m::peripheral::DWT::cycle_count();

        // ---- 1. Read latest sensor data ----
        if let Some(imu) = IMU_DATA_FOR_NAV.try_take() {
            last_imu = imu;
            imu_last_seen = Instant::now();
        }
        if let Some(gps) = GPS_DATA.try_take() {
            last_gps = gps;
        }
        if let Some(est) = POS_ESTIMATE.try_take() {
            last_pos_est = Some(est);
        }
        if let Some(rc) = rc_task::RC_CHANNELS.try_take() {
            last_rc = rc;
        }

        // ---- 2. Arming state machine ----
        let arm_switch = last_rc.channels[4] > 1500;
        let throttle_raw = RcChannels::to_unit(last_rc.channels[2]);
        let imu_age_ms = imu_last_seen.elapsed().as_millis() as u32;
        let rc_age_ms = rc_task::rc_last_seen_ms();
        // Either sensor satisfies the soft altitude-reference gate.
        // Baro counts as "ready" when the PosKF has at least seen it
        // recently (age < 500 ms). Before the PosKF has published
        // anything, treat both as not-ready.
        let baro_ready = last_pos_est.map(|e| e.baro_age_ms < 500).unwrap_or(false);
        let gps_home_latched = last_pos_est.map(|e| e.home_latched).unwrap_or(false);

        let arm_state = arming.update(
            arm_switch,
            throttle_raw,
            last_imu.angle[0], // roll deg
            last_imu.angle[1], // pitch deg
            imu_age_ms,
            rc_age_ms,
            baro_ready,
            gps_home_latched,
        );
        let armed = arm_state == ArmState::Armed;
        ARMED_FLAG.store(armed, core::sync::atomic::Ordering::Relaxed);
        if armed && !last_armed {
            // Tell the PosKF to latch p_ref against the current baro
            // sample (if any) and zero the vertical KF state.
            ARM_LATCH.signal(());

            // Surface the available references so the pilot knows
            // which modes will engage.
            let alt_ready = last_pos_est.map(|e| e.altitude_ready).unwrap_or(false);
            match (alt_ready, gps_home_latched) {
                (true, true)  => {} // full lock — quiet
                (true, false) => defmt::info!("ARMED with baro only — alt-hold OK, no position modes"),
                (false, true) => defmt::warn!("ARMED with GPS only — position modes OK; alt source is GPS"),
                (false, false) => defmt::warn!(
                    "ARMED with no altitude reference — manual throttle, no alt-hold or position modes"
                ),
            }
        }
        last_armed = armed;

        // Bench diagnostic: if the switch is high but we're still disarmed,
        // report which pre-arm check(s) failed at 1 Hz so the user can see
        // the blocker without guessing.
        if arm_switch && !armed && cycle_count % 200 == 0 {
            let c = arming.run_checks(
                throttle_raw,
                last_imu.angle[0],
                last_imu.angle[1],
                imu_age_ms,
                rc_age_ms,
                baro_ready,
                gps_home_latched,
            );
            defmt::info!(
                "arm rejected: thr_low={} level={} imu={} rc={} alt_ref={} | thr={}% roll={}° pitch={}° imu_age={}ms rc_age={}ms baro={} gps_home={} ch4={} ch5={}",
                c.throttle_low,
                c.attitude_level,
                c.imu_fresh,
                c.rc_link_active,
                c.altitude_ref_ready,
                (throttle_raw * 100.0) as i32,
                last_imu.angle[0] as i32,
                last_imu.angle[1] as i32,
                imu_age_ms,
                rc_age_ms,
                baro_ready,
                gps_home_latched,
                last_rc.channels[4],
                last_rc.channels[5],
            );
        }



        // ---- 3. Flight mode selection ----
        // `altitude_ready` (baro OR GPS) gates altitude-aware modes;
        // `home_latched` (GPS) gates NED-frame modes. Failsafe picks
        // the best descent strategy for what we still have.
        let altitude_ready = last_pos_est.map(|e| e.altitude_ready).unwrap_or(false);
        let home_latched = last_pos_est.map(|e| e.home_latched).unwrap_or(false);
        let gps_fresh = last_pos_est.map(|e| e.gps_fresh).unwrap_or(false);

        flight_mode = control::modes::select_mode(&ModeSelect {
            armed,
            failsafe_active: arming.failsafe_active,
            altitude_ready,
            home_latched,
            gps_fresh,
            rescue_switch_us: RcChannels::to_us(last_rc.channels[6]),
            mode_switch_us: RcChannels::to_us(last_rc.channels[5]),
            // ch9: Land (high = land here, low = abort).
            land_switch_us: RcChannels::to_us(last_rc.channels[8]),
        });

        // ---- Magnetometer cal trigger (AUX4 = channel index 7) ----
        // Disarmed-only. Rising edge starts; falling edge or a fresh arm
        // aborts. The cal itself runs in the MEKF task.
        let cal_sw = last_rc.channels[7] > 1500;
        if cal_sw && !cal_sw_prev && !armed {
            CAL_CONTROL.signal(CalCommand::Start);
        } else if (!cal_sw && cal_sw_prev) || (cal_sw && armed && !armed_prev_cal) {
            CAL_CONTROL.signal(CalCommand::Abort);
        }
        cal_sw_prev = cal_sw;
        armed_prev_cal = armed;

        // ---- GPS-COG yaw reference (gated) ----
        // COG equals heading only in deliberate forward flight, so require
        // armed + good 3D fix + above V_MIN + forward pitch stick. The
        // MEKF fuses it as a generous-sigma scalar yaw update.
        // NOTE: confirm the forward-stick sign on the bench (channels[1]
        // forward should be positive here); flip if your TX is reversed.
        if control::modes::should_fuse_cog(&CogGate {
            armed,
            has_3d_fix: last_gps.has_3d_fix(),
            ground_speed_ms: last_gps.ground_speed_ms,
            pitch_input: RcChannels::to_normalised(last_rc.channels[1]),
        }) {
            YAW_COG.signal(last_gps.course_deg.to_radians());
        }

        // ---- Mode entry: capture targets on transition ----
        // Log the change and reset the capture flag here; the actual target
        // capture below is gated separately on the PosKF re-origin, so a
        // mode entered during the arm/re-origin window still captures once
        // the zero lands rather than being missed.
        if let Some(was) = control::modes::note_mode_change(flight_mode, &mut entry) {
            defmt::info!("Flight mode: {} -> {}", was, flight_mode);
        }

        // True once the PosKF has zeroed for the current arm. Must be called
        // every tick so the arm-edge tracking stays correct.
        let reoriginated = arm_origin_sync
            .reoriginated(armed, last_pos_est.map(|e| e.arm_origin_seq).unwrap_or(0));

        control::modes::capture_targets(
            flight_mode,
            last_pos_est,
            reoriginated,
            &mut entry,
            &mut outer.nav,
        );

        // ---- 4. Control computation ----
        if armed {
            let max_angle: f32 = 30.0;
            let roll_input = RcChannels::to_normalised(last_rc.channels[0]);
            let pitch_input = RcChannels::to_normalised(last_rc.channels[1]);
            let yaw_input = RcChannels::to_normalised(last_rc.channels[3]);
            let throttle_raw = RcChannels::to_unit(last_rc.channels[2]);

            // ---- 100 Hz outer loops (every cycle) ----
            // The MPC and altitude/position controllers run once per
            // navigation tick. The MPC's A/B model is discretised for
            // exactly this period (mpc::MPC_DT), so dt_outer == dt. The
            // block yields the freshly-computed rate setpoints.
            let setpoint = {
                let dt_outer: f32 = dt; // 100 Hz

                // Current IMU state in radians
                let angles_rad = [
                    last_imu.angle[0] * DEG2RAD,
                    last_imu.angle[1] * DEG2RAD,
                    last_imu.angle[2] * DEG2RAD,
                ];
                let rates_rad = [
                    last_imu.gyro[0] * DEG2RAD,
                    last_imu.gyro[1] * DEG2RAD,
                    last_imu.gyro[2] * DEG2RAD,
                ];
                let yaw_rad = angles_rad[2];
                outer.observe(&ForceInput {
                    accel: last_imu.accel,
                    invalid: KF_ACCEL_CLIPPED.load(core::sync::atomic::Ordering::Relaxed),
                    attitude: last_imu.quaternion,
                    thrust_fraction: f32::from_bits(
                        ROTOR_THRUST.load(core::sync::atomic::Ordering::Relaxed),
                    ),
                    altitude_up: last_pos_est.map_or(0.0, |e| e.altitude_up),
                    dt: dt_outer,
                });

                // -- Determine desired roll/pitch/yaw and thrust per mode --
                // The logic itself lives in control::modes::nav_step, so it
                // can be tested. This block used to hold it inline, which is
                // the only reason it was unreachable from any test.
                let nav_start = cortex_m::peripheral::DWT::cycle_count();
                let nav_out = outer.navigate(
                    &NavInputs {
                        mode: flight_mode,
                        roll_input,
                        pitch_input,
                        yaw_input,
                        throttle_raw,
                        max_angle_deg: max_angle,
                        yaw_rad,
                        roll_rad: angles_rad[0],
                        pitch_rad: angles_rad[1],
                        pos_est: last_pos_est,
                        dt: dt_outer,
                        hover_throttle: outer.hover_throttle(),
                        gps_accel_fresh: GPS_ACCEL_FRESH
                            .load(core::sync::atomic::Ordering::Relaxed),
                    },
                );
                // Wall time, preemption by the fast executor included: that is
                // how late the command is.
                let nav_us = dwt_elapsed_us(nav_start);
                nav_time_us_max = nav_time_us_max.max(nav_us);
                outer.navigate_took(nav_us as f32 * 1e-6);
                if let Some(ev) = nav_out.event {
                    match ev {
                        NavEvent::AutoLandComplete => {
                            defmt::info!("GPS Home: auto-land complete, disarming")
                        }
                        NavEvent::ArrivedAtHome => {
                            defmt::info!("GPS Home: arrived at home, loitering")
                        }
                        NavEvent::LoiterTimeout => {
                            defmt::info!("GPS Home: loiter timeout, auto-landing")
                        }
                        NavEvent::FailsafeFloorReached => {
                            defmt::info!("FailsafeLand: touchdown, disarming")
                        }
                        NavEvent::LandComplete => {
                            defmt::info!("Land: touchdown, disarming")
                        }
                        NavEvent::RescueReturning => {
                            defmt::warn!("Rescue: RC still lost after hold, returning home")
                        }
                        NavEvent::RescueLevelled => {
                            defmt::info!("Rescue: attitude recovered, navigating")
                        }
                        NavEvent::RescueLevelTimeout => {
                            defmt::warn!("Rescue: levelling timed out, navigating best-effort")
                        }
                    }
                }
                if nav_out.disarm {
                    arming.force_disarm();
                }
                // ---- Attitude solve (all modes) ----
                let mpc_start = cortex_m::peripheral::DWT::cycle_count();
                let att_out = outer.attitude.solve(angles_rad, rates_rad);
                mpc_time_us_last = dwt_elapsed_us(mpc_start);
                if mpc_time_us_last > mpc_time_us_max {
                    mpc_time_us_max = mpc_time_us_last;
                }
                mpc_iters_last = att_out.iterations as u32;
                if mpc_iters_last > mpc_iters_max {
                    mpc_iters_max = mpc_iters_last;
                }

                att_out.setpoint
            };

            // ---- Publish to fast inner loop ----
            OUTER_CMD.sender().send(OuterLoopCommand {
                thrust: outer.thrust(),
                setpoint,
                armed: true,
                motion: last_pos_est.map_or(([0.0; 3], 0.0, false), |e| {
                    (e.velocity_ned, e.altitude_up, e.gps_fresh)
                }),
            });
        } else {
            // Disarmed — zero everything, reset controllers
            outer.reset();

            OUTER_CMD.sender().send(OuterLoopCommand {
                thrust: 0.0,
                setpoint: Setpoint::Rate([0.0; 3]),
                armed: false,
                motion: ([0.0; 3], 0.0, false),
            });
        }

        // ---- 6. Loop timing ----
        let loop_us = dwt_elapsed_us(loop_start);
        loop_time_us_sum += loop_us;
        timing_sample_count += 1;
        if loop_us > loop_time_us_max {
            loop_time_us_max = loop_us;
        }
        if loop_us > 5000 {
            overrun_count += 1;
        }

        // ---- 7. Telemetry (2 Hz) ----
        if cycle_count % 100 == 0 {
            let loop_avg = if timing_sample_count > 0 {
                loop_time_us_sum / timing_sample_count
            } else {
                0
            };

            let stick_thr_pct = (RcChannels::to_unit(last_rc.channels[2]) * 100.0) as u8;
            let thrust_cmd_pct = (outer.nav.current_thrust * 100.0) as u8;
            defmt::info!(
                "mode={} armed={} roll={:?}° pitch={:?}° yaw={:?}° thr={}% cmd={}% alt_t={=f32}m sats={}",
                flight_mode,
                armed,
                last_imu.angle[0],
                last_imu.angle[1],
                last_imu.angle[2],
                stick_thr_pct,
                thrust_cmd_pct,
                outer.nav.alt_target,
                last_gps.satellites,
            );
            defmt::info!(
                "loop: avg={}us max={}us mpc_max={}us mpc_last={}us mpc_iters={}/{} overruns={}",
                loop_avg,
                loop_time_us_max,
                mpc_time_us_max,
                mpc_time_us_last,
                mpc_iters_last,
                mpc_iters_max,
                overrun_count,
            );

            defmt::info!("position and mode logic: max {=u32} us", nav_time_us_max);
            if let Some(s) = outer.mpc_stats() {
                defmt::info!(
                    "trajectory MPC: {=u32} solves, {=u32} at the iteration cap, {=u32} unusable, last {=u32} iterations",
                    s.solves, s.capped, s.failed, s.last_iterations,
                );
            }

            // Reset timing stats each reporting period
            nav_time_us_max = 0;
            loop_time_us_max = 0;
            loop_time_us_sum = 0;
            mpc_time_us_max = 0;
            mpc_iters_max = 0;
            timing_sample_count = 0;
        }
    }
}

// ---- Fast Inner Loop (8 kHz) ----
// Runs on EXECUTOR_FAST, one iteration per MEKF output (IMU_DATA).
// Reads the latest target rates and thrust from the outer loop, runs
// the rate PID, and pushes commands to the ESCs via DShot.

/// Control-loop steps per blackbox record. Derived from the loop rate
/// rather than restated, so changing one does not silently change the
/// logged rate.
#[cfg(feature = "blackbox")]
const BLACKBOX_DECIM: u32 = blackbox::decimation(8000, blackbox::DEFAULT_RATE_HZ);

/// Frames between bidir-telemetry health reports. 8000 at 8 kHz is 1 Hz.
///
/// Counted in frames rather than timed, so the report is also a check on
/// the loop actually running at the rate it claims: if this line appears
/// twice a second, the loop is at 16 kHz, and if it appears every two
/// seconds it is at 4 kHz.
#[cfg(feature = "firmware")]
const TELEM_REPORT_FRAMES: u32 = 8000;

#[embassy_executor::task]
async fn control_loop(mut dshot: DshotBitbang<'static>) -> ! {
    defmt::info!("Fast inner loop started (8 kHz synced to IMU_DATA)");

    let mut inner = InnerLoop::new(&FLIGHT_AIRFRAME, &FLIGHT_TUNING, INNER_HZ);
    // Replies to the previous frame. The ESCs answer each frame after it is
    // sent, so a step always sees speeds one frame old.
    let mut erpm_period_us = [None; 4];
    // Longest controller step in the reporting window, CPU cycles.
    let mut step_cyc_max: u32 = 0;
    let mut cmd_armed = false;
    #[cfg(feature = "blackbox")]
    let mut recorder = flight_log::Recorder::new(BLACKBOX_DECIM);

    // Seeded from the first DWT read; every later dt is measured (see loop).
    let mut last_cyc = cortex_m::peripheral::DWT::cycle_count();
    let mut receiver = OUTER_CMD.receiver().unwrap();

    // Airmode is withheld until throttle first crosses this floor after
    // arming, so an armed quad on the ground can't spin up on stick input.
    const AIRMODE_ACTIVATE_THROTTLE: f32 = 0.05; // 5% collective
    let mut airmode_gate = AirmodeGate::new();

    // Bidir DShot telemetry health, accumulated between reports. See the
    // report site below for why this is a rate rather than a sample.
    let mut telem_frames: u32 = 0;
    let mut telem_ok = [0u32; 4];
    let mut telem_nosig = [0u32; 4];
    let mut telem_bad = [0u32; 4];
    let mut telem_last_period = [0u32; 4];
    // Loop-rate and missed-sample report, armed or not, once per second of
    // DWT time. The loop is on the fast executor, but it can still lose
    // samples: the logger masks interrupts while it waits for a full ring,
    // and the chain IMU read -> MEKF -> this loop -> DShot frame may not
    // fit in one IMU period. `missed` is IMU samples published minus
    // iterations run; it should read 0.
    let mut rate_iters: u32 = 0;
    let mut rate_window_cyc = last_cyc;
    let mut rate_window_seq = IMU_SEQ.load(core::sync::atomic::Ordering::Relaxed);

    loop {
        // Wait for the next 8 kHz IMU sample
        let imu = IMU_DATA.wait().await;

        // Measure the interval rather than assuming it. This loop awaits a
        // DShot frame each iteration, so its true period is set by how long
        // that takes, not by the IMU's nominal rate — and IMU_DATA is a
        // latest-value Signal, so falling behind silently drops samples
        // instead of backing the loop up. A dt that disagrees with reality
        // mis-scales the PID's I-term (accumulates per sample) and D-term
        // (divides by dt) in opposite directions.
        let now_cyc = cortex_m::peripheral::DWT::cycle_count();
        let dt = ((now_cyc.wrapping_sub(last_cyc) as f32) / CORE_HZ).clamp(50.0e-6, 2.0e-3);
        last_cyc = now_cyc;

        rate_iters = rate_iters.wrapping_add(1);
        let window_cyc = now_cyc.wrapping_sub(rate_window_cyc);
        if window_cyc >= CORE_HZ as u32 {
            let seq = IMU_SEQ.load(core::sync::atomic::Ordering::Relaxed);
            let published = seq.wrapping_sub(rate_window_seq);
            let window_s = window_cyc as f32 / CORE_HZ;
            defmt::info!(
                "control loop {=u32} Hz measured (nominal 8000), IMU {=u32} Hz, missed {=u32}, step max {=f32} us",
                (rate_iters as f32 / window_s) as u32,
                (published as f32 / window_s) as u32,
                published.saturating_sub(rate_iters),
                step_cyc_max as f32 / (CORE_HZ / 1.0e6),
            );
            // What flight shows of each motor, as multiples of the airframe
            // file's figures. Only once there is evidence, which takes brisk
            // manoeuvres; it is kept until power-off.
            if cmd_armed {
                let id = inner.identified();
                if id.rejected {
                    defmt::warn!(
                        "ID: impossible figures, one fit dropped until power-off -- strong vibration, or an airframe file that is far out"
                    );
                }
                if id.axis_s.iter().chain(&id.motor_s).any(|&s| s >= Identified::ENOUGH_S) {
                    defmt::info!(
                        "ID x airframe: roll {} pitch {} yaw {=f32} spin {=f32} lag {}; evidence axes {} s motors {} s; used {=bool}",
                        id.effect[0], id.effect[1], id.effect[2][0], id.rotor_inertia, id.lag,
                        id.axis_s, id.motor_s, FLIGHT_TUNING.live_id,
                    );
                    let worst = id.worst();
                    if (worst - 1.0).abs() > ID_WARN {
                        defmt::warn!(
                            "ID: an estimate is {=f32} x the airframe's figure -- check props and motors, or correct the airframe file",
                            worst,
                        );
                    }
                }
            }
            step_cyc_max = 0;
            rate_iters = 0;
            rate_window_cyc = now_cyc;
            rate_window_seq = seq;
        }

        // Get the latest commands from the outer loop
        // We use try_get() so it never blocks the fast loop
        let cmd = receiver.try_get().unwrap_or(OuterLoopCommand {
            thrust: 0.0,
            setpoint: Setpoint::Rate([0.0; 3]),
            armed: false,
            motion: ([0.0; 3], 0.0, false),
        });

        cmd_armed = cmd.armed;
        let airmode = airmode_gate.update(cmd.armed, cmd.thrust, AIRMODE_ACTIVATE_THROTTLE);

        if cmd.armed {
            let a = imu.accel;
            let input = InnerInput {
                thrust: cmd.thrust,
                setpoint: cmd.setpoint,
                attitude: imu.quaternion,
                gyro_dps: imu.gyro,
                erpm_period_us,
                specific_force: libm::sqrtf(a[0] * a[0] + a[1] * a[1] + a[2] * a[2]),
                dt,
            };
            let step_start = cortex_m::peripheral::DWT::cycle_count();
            let motor_outputs = if airmode {
                // Airborne (throttle has crossed the floor this arm): full
                // airmode keeps roll/pitch/yaw authority at low thrust.
                inner.step(&input)
            } else {
                // Armed but still grounded (pre first throttle-up):
                // collective only, controller held in reset so its
                // integrator can't wind up before takeoff.
                inner.step_grounded(&input)
            };
            ROTOR_THRUST.store(
                inner.thrust_fraction().to_bits(),
                core::sync::atomic::Ordering::Relaxed,
            );
            step_cyc_max = step_cyc_max
                .max(cortex_m::peripheral::DWT::cycle_count().wrapping_sub(step_start));

            // `from_normalised` emits MotorStop for v ≤ 0; otherwise a
            // throttle frame. Bidir flag controls telem-bit + CRC.
            let frames: [DshotFrame; 4] = core::array::from_fn(|i| {
                DshotFrame::from_normalised(motor_outputs.motors[i], DSHOT_BIDIR)
            });

            if DSHOT_BIDIR {
                let telemetry = dshot.send_and_decode(frames).await;
                erpm_period_us = core::array::from_fn(|i| match telemetry[i] {
                    BbTelemetry::Erpm { period_us } if period_us > 0 => Some(period_us as f32),
                    _ => None,
                });

                // Aggregate, once a second, not four raw enums ten times a
                // second.
                //
                // Two reasons. The logger drains at 115200 baud
                // (~87 us/byte); output above that fills its ring buffer,
                // after which every line busy-waits on TXE inside a
                // critical_section and masks interrupts for milliseconds --
                // in the 8 kHz loop that drops ~20 iterations, and IMU_DATA
                // is a latest-value Signal, so the gyro samples produced
                // during the stall are gone.
                //
                // And a 10 Hz spot sample of four enums answers a worse
                // question than a rate does. "M4 InvalidCrc" once tells you
                // nothing; "M4 ok=7994 crc=6" tells you the link is
                // essentially healthy, and "ok=0 nosig=8000" tells you it is
                // not wired.
                telem_frames = telem_frames.wrapping_add(1);
                for (i, t) in telemetry.iter().enumerate() {
                    match t {
                        BbTelemetry::Erpm { period_us } => {
                            telem_ok[i] = telem_ok[i].wrapping_add(1);
                            telem_last_period[i] = *period_us;
                        }
                        BbTelemetry::NoSignal => {
                            telem_nosig[i] = telem_nosig[i].wrapping_add(1)
                        }
                        // GCR and CRC failures are both "arrived but did not
                        // reconstruct" and are counted together; telling them
                        // apart is what the dshot-rx-probe feature is for.
                        BbTelemetry::InvalidGcr | BbTelemetry::InvalidCrc => {
                            telem_bad[i] = telem_bad[i].wrapping_add(1)
                        }
                    }
                }
                // ---- Blackbox ----
                // From the first throttle-up after arming: the region holds
                // 71 s and cannot be partially reused, so none of it goes on
                // an aircraft waiting on the ground.
                //
                // try_send, never await. This is the 8 kHz loop; blocking
                // it on a flash write would be exactly the mistake the
                // staging channel exists to avoid.
                #[cfg(feature = "blackbox")]
                if airmode {
                    use core::sync::atomic::Ordering;
                    use flight_log::{flag, RecorderInput};
                    let (velocity, altitude, gps) = cmd.motion;
                    let bad = KF_ACCEL_CLIPPED.load(Ordering::Relaxed);
                    let sample = recorder.push(&RecorderInput {
                        t_ms: Instant::now().as_millis() as u32,
                        inner: *inner.record(),
                        throttle: motor_outputs.motors,
                        gyro_dps: imu.gyro,
                        accel: imu.accel,
                        attitude: imu.quaternion,
                        velocity,
                        altitude,
                        flags: if gps { flag::GPS } else { 0 }
                            | if bad { flag::ACCEL_BAD } else { 0 },
                    });
                    if sample.is_some_and(|s| BLACKBOX_LOG.try_send(s).is_err()) {
                        BLACKBOX_DROPPED.fetch_add(1, Ordering::Relaxed);
                    }
                } else {
                    recorder.restart();
                }

                if telem_frames >= TELEM_REPORT_FRAMES {
                    defmt::info!(
                        "DShot RX {=u32} frames: ok[{=u32},{=u32},{=u32},{=u32}] nosig[{=u32},{=u32},{=u32},{=u32}] bad[{=u32},{=u32},{=u32},{=u32}] period_us[{=u32},{=u32},{=u32},{=u32}]",
                        telem_frames,
                        telem_ok[0], telem_ok[1], telem_ok[2], telem_ok[3],
                        telem_nosig[0], telem_nosig[1], telem_nosig[2], telem_nosig[3],
                        telem_bad[0], telem_bad[1], telem_bad[2], telem_bad[3],
                        telem_last_period[0], telem_last_period[1],
                        telem_last_period[2], telem_last_period[3],
                    );
                    #[cfg(feature = "blackbox")]
                    {
                        use core::sync::atomic::Ordering;
                        let d = BLACKBOX_DROPPED.swap(0, Ordering::Relaxed);
                        if d > 0 {
                            defmt::warn!(
                                "blackbox: {=u32} samples dropped this second — flash is not keeping up",
                                d,
                            );
                        }
                    }
                    telem_frames = 0;
                    telem_ok = [0; 4];
                    telem_nosig = [0; 4];
                    telem_bad = [0; 4];
                }
            } else {
                dshot.send(frames).await;
            }
        } else {
            inner.reset();
            let frames: [DshotFrame; 4] = [DshotFrame::motor_stop(DSHOT_BIDIR); 4];
            // Disarmed still runs the RX phase under bidir: the ESC replies
            // to every frame, armed or not, and the line must be released
            // for it. The decoded result is discarded.
            if DSHOT_BIDIR {
                dshot.send_and_receive(frames).await;
            } else {
                dshot.send(frames).await;
            }
        }
    }
}
