//! Range module firmware.
//!
//! Board: WeAct Studio STM32H743VIT6 core board. Reads a Benewake TFmini
//! Plus (0.1-12 m) and a PTGC-12X (5-1200 m) and sends the flight
//! controller `range_proto::link` frames:
//!   - one range frame per VALID reading, each reading sent once and never
//!     combined with another, with raw slant range, a 1-sigma covering every
//!     known error source, and its age;
//!   - a status frame every `link::STATUS_PERIOD_MS` with each sensor's
//!     health, so the FC can tell "nothing in range" from "link dead".
//!
//! This firmware holds the sensor knowledge (validity rules, range
//! windows, uncertainty models, all in range-proto). The FC is
//! sensor-agnostic: it fuses by sigma and age, applies attitude and
//! mounting, and gates each decision on the uncertainty it needs.
//!
//! Pin map (115200 8N1 on every UART; signal levels 3.3 V):
//!
//! | UART   | TX   | RX   | peer                                              |
//! |--------|------|------|---------------------------------------------------|
//! | USART1 | PA9  | PA10 | flight controller: PA9 -> FC UART7 RX (R7 pad)    |
//! | USART2 | PA2  | PA3  | TFmini Plus: PA2 -> white (RXD), PA3 <- green (TXD) |
//! | USART3 | PB10 | PB11 | PTGC-12X: PB10 -> RXD, PB11 <- TXD; ENABLE to GND |
//!
//! LED PE3 blinks at 1 Hz while the firmware runs. Logs go out over RTT
//! through the SWD header.
//!
//! The pin choice avoids the board's on-board peripherals as far as they
//! are known (USB PA11/PA12, SWD PA13/PA14, QSPI flash, SD card, LCD and
//! camera headers); check it against the board schematic before wiring.
//!
//! Power: the TFmini Plus needs 5 V (110 mA avg, 140 mA peak) and has no
//! reverse-polarity protection. The PTGC-12X draws up to ~0.55 A at 3.3 V;
//! give it its own regulator rather than the board's 3.3 V rail.
//!
//! Timing: a reading's measurement time is estimated as receive time minus
//! a per-sensor latency (`*_MEAS_TO_RX`), and the link frame carries the
//! age from that estimate to the start of transmission. Neither datasheet
//! specifies the sensor's internal latency; the constants are estimates.

#![no_std]
#![no_main]

use core::sync::atomic::{AtomicBool, AtomicU32, Ordering::Relaxed};

use defmt::{info, warn};
use defmt_rtt as _;
use embassy_executor::Spawner;
use embassy_stm32::gpio::{Level, Output, Pull, Speed};
use embassy_stm32::usart::{self, BufferedUart};
use embassy_stm32::{bind_interrupts, peripherals};
use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
use embassy_sync::channel::Channel;
use embassy_time::{Duration, Instant, Timer, with_deadline, with_timeout};
use embedded_io_async::{Read, Write};
use panic_probe as _;
use range_proto::link::{self, SensorHealth};
use range_proto::{RangeReading, RangeSource, ptgc12x, tfmini};
use static_cell::StaticCell;

bind_interrupts!(struct Irqs {
    USART1 => usart::BufferedInterruptHandler<peripherals::USART1>;
    USART2 => usart::BufferedInterruptHandler<peripherals::USART2>;
    USART3 => usart::BufferedInterruptHandler<peripherals::USART3>;
});

/// TFmini Plus: half the 10 ms frame period (the measurement is integrated
/// over the frame) plus 0.8 ms for the 9-byte frame on the wire.
const TFMINI_MEAS_TO_RX: Duration = Duration::from_micros(5_800);
/// PTGC-12X: the datasheet gives a 46-458 ms measurement time and no
/// output latency. 250 ms matches the FC's fixed assumption for the
/// directly wired sensor (`RangeFusionParams::latency_s`).
const PTGC_MEAS_TO_RX: Duration = Duration::from_millis(250);

/// No frame for this long counts as a silent sensor.
const SILENCE: Duration = Duration::from_millis(2_000);
/// Read timeout, so silence is detected on a dead line.
const READ_WINDOW: Duration = Duration::from_millis(250);
/// Consecutive TFmini frames needed to log a valid <-> no-return change.
/// At 100 Hz, 10 frames is 100 ms: a target at the edge of range would
/// otherwise log every few frames.
const TFMINI_DEBOUNCE_FRAMES: u16 = 10;
/// PTGC continuous mode is re-requested this often while it is silent.
const PTGC_RETRY: Duration = Duration::from_millis(2_000);

/// One valid reading on its way to the FC link.
///
/// The measurement time is kept as receive time plus latency rather than
/// as `t_rx - latency`: embassy-time's `Instant - Duration` panics on
/// underflow, which a PTGC reply within 250 ms of boot triggers (found in
/// Renode).
struct Sample {
    source: RangeSource,
    range_m: f32,
    sigma_m: f32,
    t_rx: Instant,
    meas_to_rx: Duration,
}

/// Sensor tasks -> link task. 32 deep: ~300 ms of TFmini output.
static SAMPLES: Channel<CriticalSectionRawMutex, Sample, 32> = Channel::new();

/// Per-sensor state for status frames, written by the sensor tasks and read
/// by the link task.
struct Track {
    /// Milliseconds since boot of the latest frame of any kind, plus one;
    /// 0 means no frame yet. u32 ms wraps after 49 days.
    last_frame_ms_p1: AtomicU32,
    /// Whether the latest reading was valid.
    last_valid: AtomicBool,
}

impl Track {
    const fn new() -> Self {
        Self { last_frame_ms_p1: AtomicU32::new(0), last_valid: AtomicBool::new(false) }
    }

    /// Record a frame at `t`; `valid` is None for frames that carry no
    /// reading (PTGC self-test, stop acknowledgement).
    fn note(&self, t: Instant, valid: Option<bool>) {
        self.last_frame_ms_p1.store((t.as_millis() as u32).wrapping_add(1), Relaxed);
        if let Some(v) = valid {
            self.last_valid.store(v, Relaxed);
        }
    }

    fn health(&self, now: Instant) -> SensorHealth {
        let p1 = self.last_frame_ms_p1.load(Relaxed);
        if p1 == 0 {
            return SensorHealth::Absent;
        }
        let since = (now.as_millis() as u32).wrapping_sub(p1.wrapping_sub(1));
        if u64::from(since) >= SILENCE.as_millis() {
            SensorHealth::Silent
        } else if self.last_valid.load(Relaxed) {
            SensorHealth::InRange
        } else {
            SensorHealth::NoTarget
        }
    }
}

static TRACK_PTGC: Track = Track::new();
static TRACK_TFMINI: Track = Track::new();

fn track(source: RangeSource) -> &'static Track {
    match source {
        RangeSource::Ptgc12x => &TRACK_PTGC,
        RangeSource::TfminiPlus => &TRACK_TFMINI,
    }
}

// Counters for the periodic status line.
static TFMINI_FRAMES: AtomicU32 = AtomicU32::new(0);
static PTGC_FRAMES: AtomicU32 = AtomicU32::new(0);
static LINK_FRAMES: AtomicU32 = AtomicU32::new(0);
static QUEUE_DROPS: AtomicU32 = AtomicU32::new(0);
static LINK_TX_ERRORS: AtomicU32 = AtomicU32::new(0);

/// Record a reading in the sensor's health and queue it for the link if
/// valid. Invalid readings are not sent: the status frame reports them.
fn publish(source: RangeSource, reading: RangeReading, t_rx: Instant, meas_to_rx: Duration) {
    let valid = matches!(reading, RangeReading::Valid { .. });
    track(source).note(t_rx, Some(valid));
    if let RangeReading::Valid { range_m, sigma_m } = reading {
        if SAMPLES.try_send(Sample { source, range_m, sigma_m, t_rx, meas_to_rx }).is_err() {
            QUEUE_DROPS.fetch_add(1, Relaxed);
        }
    }
}

#[embassy_executor::main]
async fn main(spawner: Spawner) {
    let mut config = embassy_stm32::Config::default();
    {
        // HSI 64 MHz / 4 = 16 MHz -> x60 = 960 MHz VCO -> /2 = 480 MHz SYSCLK.
        // HSI rather than the board crystal so the clock tree does not
        // depend on the crystal frequency; HSI's ~1 % tolerance is well
        // inside UART limits and irrelevant at millisecond timestamps.
        use embassy_stm32::rcc::*;
        config.rcc.hsi = Some(HSIPrescaler::DIV1);
        // CSI stays off: with it on, embassy enables the I/O compensation
        // cell, which only matters for GPIO edges above ~50 MHz.
        config.rcc.pll1 = Some(Pll {
            source: PllSource::HSI,
            prediv: PllPreDiv::DIV4,
            mul: PllMul::MUL60,
            divp: Some(PllDiv::DIV2),
            divq: None,
            divr: None,
        });
        config.rcc.sys = Sysclk::PLL1_P;
        config.rcc.ahb_pre = AHBPrescaler::DIV2; // 240 MHz
        config.rcc.apb1_pre = APBPrescaler::DIV2; // 120 MHz
        config.rcc.apb2_pre = APBPrescaler::DIV2;
        config.rcc.apb3_pre = APBPrescaler::DIV2;
        config.rcc.apb4_pre = APBPrescaler::DIV2;
        config.rcc.voltage_scale = VoltageScale::Scale0;
    }
    let p = embassy_stm32::init(config);
    info!("range-module: started (TFmini Plus USART2, PTGC-12X USART3, FC link USART1)");

    let uart_config = |baud: u32| {
        let mut c = usart::Config::default();
        c.baudrate = baud;
        // Unwired RX idles high instead of floating into framing errors.
        c.rx_pull = Pull::Up;
        c
    };

    macro_rules! buffers {
        ($tx:literal, $rx:literal) => {{
            static TX: StaticCell<[u8; $tx]> = StaticCell::new();
            static RX: StaticCell<[u8; $rx]> = StaticCell::new();
            (TX.init([0; $tx]), RX.init([0; $rx]))
        }};
    }

    let (tx, rx) = buffers!(64, 16);
    let fc = BufferedUart::new(p.USART1, p.PA10, p.PA9, tx, rx, Irqs, uart_config(link::BAUD)).unwrap();

    let (tx, rx) = buffers!(16, 256);
    let tfm = BufferedUart::new(p.USART2, p.PA3, p.PA2, tx, rx, Irqs, uart_config(tfmini::BAUD)).unwrap();

    let (tx, rx) = buffers!(16, 64);
    let ptgc = BufferedUart::new(p.USART3, p.PB11, p.PB10, tx, rx, Irqs, uart_config(ptgc12x::BAUD)).unwrap();

    let led = Output::new(p.PE3, Level::Low, Speed::Low);

    spawner.spawn(link_task(fc)).unwrap();
    spawner.spawn(tfmini_task(tfm)).unwrap();
    spawner.spawn(ptgc_task(ptgc)).unwrap();
    spawner.spawn(status_task(led)).unwrap();
}

// ---- FC link ----

#[embassy_executor::task]
async fn link_task(mut uart: BufferedUart<'static>) {
    let status_period = Duration::from_millis(u64::from(link::STATUS_PERIOD_MS));
    // Per-source counters of range frames, indexed by source id.
    let mut seq = [0u16; link::MAX_SOURCES + 1];
    let mut status = link::Status::default();
    let mut next_status = Instant::now() + status_period;
    loop {
        let frame = match with_deadline(next_status, SAMPLES.receive()).await {
            Ok(s) => {
                let age = (Instant::now().saturating_duration_since(s.t_rx) + s.meas_to_rx).as_millis();
                let i = usize::from(s.source.id());
                let f = link::encode_range(&link::RangeMeasurement {
                    source: s.source,
                    range_m: s.range_m,
                    sigma_m: s.sigma_m,
                    seq: seq[i],
                    age_ms: age.min(u64::from(u16::MAX)) as u16,
                });
                seq[i] = seq[i].wrapping_add(1);
                f
            }
            Err(_) => {
                let now = Instant::now();
                for src in [RangeSource::Ptgc12x, RangeSource::TfminiPlus] {
                    status.set(src, track(src).health(now));
                }
                let f = link::encode_status(&status);
                status.seq = status.seq.wrapping_add(1);
                next_status += status_period;
                f
            }
        };
        match uart.write_all(&frame).await {
            Ok(()) => LINK_FRAMES.fetch_add(1, Relaxed),
            Err(_) => LINK_TX_ERRORS.fetch_add(1, Relaxed),
        };
    }
}

// ---- TFmini Plus ----

/// Valid/no-return/silence tracking for logging, with a debounce on the
/// valid <-> no-return transition.
struct Debounced {
    seen: bool,
    silent: bool,
    valid: bool,
    pending: u16,
    last_frame: Instant,
}

impl Debounced {
    fn new() -> Self {
        Self { seen: false, silent: false, valid: false, pending: 0, last_frame: Instant::now() }
    }
}

#[embassy_executor::task]
async fn tfmini_task(mut uart: BufferedUart<'static>) {
    let mut parser = tfmini::Parser::new();
    let mut mon = Debounced::new();
    let mut reported_absent = false;
    let mut uart_errors: u32 = 0;
    let mut buf = [0u8; 64];

    // Output is on by default; re-enable in case the sensor was left
    // disabled. Not saved to the sensor's flash.
    let mut cmd = [0u8; 8];
    let n = tfmini::encode_command(tfmini::cmd::OUTPUT_ENABLE, &[1], &mut cmd);
    let _ = uart.write_all(&cmd[..n]).await;

    loop {
        match with_timeout(READ_WINDOW, uart.read(&mut buf)).await {
            Ok(Ok(n)) => {
                let t = Instant::now();
                for &b in &buf[..n] {
                    let Some(f) = parser.push(b) else { continue };
                    let reading = tfmini::reading(&f, tfmini::DEFAULT_RATE_HZ);
                    publish(RangeSource::TfminiPlus, reading, t, TFMINI_MEAS_TO_RX);
                    TFMINI_FRAMES.fetch_add(1, Relaxed);

                    let valid = matches!(reading, RangeReading::Valid { .. });
                    let gap = t.saturating_duration_since(mon.last_frame);
                    mon.last_frame = t;
                    if !mon.seen {
                        mon.seen = true;
                        mon.valid = valid;
                        info!("TFmini: detected ({}), {}", f, if valid { "range valid" } else { "no return" });
                    } else if mon.silent {
                        mon.silent = false;
                        mon.valid = valid;
                        info!("TFmini: frames resumed after {} ms", gap.as_millis());
                    } else if valid != mon.valid {
                        mon.pending += 1;
                        if mon.pending >= TFMINI_DEBOUNCE_FRAMES {
                            mon.valid = valid;
                            mon.pending = 0;
                            if valid {
                                info!("TFmini: range valid ({} cm, strength {})", f.dist_cm, f.strength);
                            } else {
                                info!("TFmini: no return (strength {})", f.strength);
                            }
                        }
                    } else {
                        mon.pending = 0;
                    }
                }
            }
            Ok(Err(_)) => {
                uart_errors = uart_errors.wrapping_add(1);
                Timer::after(Duration::from_millis(5)).await;
            }
            Err(_) => {}
        }

        let quiet = Instant::now().saturating_duration_since(mon.last_frame) >= SILENCE;
        if quiet && !mon.seen && !reported_absent {
            reported_absent = true;
            warn!(
                "TFmini: not detected ({} UART errors, {} bad checksums)",
                uart_errors, parser.checksum_errors
            );
        } else if quiet && mon.seen && !mon.silent {
            mon.silent = true;
            warn!(
                "TFmini: no frames for {} ms ({} UART errors, {} bad checksums so far)",
                SILENCE.as_millis(),
                uart_errors,
                parser.checksum_errors
            );
        }
    }
}

// ---- PTGC-12X ----

#[embassy_executor::task]
async fn ptgc_task(mut uart: BufferedUart<'static>) {
    use ptgc12x::{LinkEvent, LinkMonitor, Parser};

    let mut parser = Parser::new(false);
    let mut mon = LinkMonitor::new(Instant::now().as_millis());
    let mut uart_errors: u32 = 0;
    let mut buf = [0u8; 32];
    let mut last_request: Option<Instant> = None;
    let mut request_now = true;

    loop {
        // The module powers up idle and must be asked to stream; ask again
        // while it is quiet (it may boot later or be power-cycled).
        let retry_due = last_request.is_none_or(|t| Instant::now() - t >= PTGC_RETRY);
        if request_now || (mon.is_quiet() && retry_due) {
            let _ = uart.write_all(&ptgc12x::encode_simple(ptgc12x::cmd::CONTINUOUS)).await;
            last_request = Some(Instant::now());
            request_now = false;
        }

        match with_timeout(READ_WINDOW, uart.read(&mut buf)).await {
            Ok(Ok(n)) => {
                let t = Instant::now();
                for &b in &buf[..n] {
                    let Some(f) = parser.push(b) else { continue };
                    PTGC_FRAMES.fetch_add(1, Relaxed);
                    match ptgc12x::reading(&f) {
                        Some(reading) => publish(RangeSource::Ptgc12x, reading, t, PTGC_MEAS_TO_RX),
                        // Self-test or acknowledgement: alive, no reading.
                        None => TRACK_PTGC.note(t, None),
                    }
                    match mon.on_frame(t.as_millis(), &f) {
                        Some(LinkEvent::FirstContact { valid }) => {
                            info!("PTGC: detected, {}", if valid { "range valid" } else { "no return" })
                        }
                        Some(LinkEvent::TargetAcquired { range_dm }) => {
                            info!("PTGC: range valid ({} m)", f32::from(range_dm) * 0.1)
                        }
                        Some(LinkEvent::TargetLost { sta }) => info!("PTGC: no return (STA={=u8})", sta),
                        Some(LinkEvent::Resumed { gap_ms, .. }) => {
                            info!("PTGC: frames resumed after {} ms", gap_ms)
                        }
                        Some(LinkEvent::SelfTest { ok, code }) => {
                            if ok {
                                info!("PTGC: power-on self-test passed");
                            } else {
                                warn!("PTGC: power-on self-test FAILED (code {=u8:#04x})", code);
                            }
                            request_now = true;
                        }
                        _ => {}
                    }
                }
            }
            Ok(Err(_)) => {
                uart_errors = uart_errors.wrapping_add(1);
                Timer::after(Duration::from_millis(5)).await;
            }
            Err(_) => {}
        }

        match mon.on_tick(Instant::now().as_millis()) {
            Some(LinkEvent::NotDetected) => warn!(
                "PTGC: not detected ({} UART errors, {} bad checksums); retrying every {} ms",
                uart_errors,
                parser.checksum_errors,
                PTGC_RETRY.as_millis()
            ),
            Some(LinkEvent::SilenceStarted { last_ms }) => warn!(
                "PTGC: no frames for {} ms (last at t={} ms)",
                ptgc12x::SILENCE_MS,
                last_ms
            ),
            _ => {}
        }
    }
}

// ---- Status ----

/// 1 Hz LED blink; a summary line every 10 s.
#[embassy_executor::task]
async fn status_task(mut led: Output<'static>) {
    let mut secs: u32 = 0;
    loop {
        Timer::after(Duration::from_millis(500)).await;
        led.toggle();
        Timer::after(Duration::from_millis(500)).await;
        led.toggle();
        secs += 1;
        if secs % 10 == 0 {
            info!(
                "status: frames TFmini {} PTGC {} -> link {} (queue drops {}, link TX errors {})",
                TFMINI_FRAMES.load(Relaxed),
                PTGC_FRAMES.load(Relaxed),
                LINK_FRAMES.load(Relaxed),
                QUEUE_DROPS.load(Relaxed),
                LINK_TX_ERRORS.load(Relaxed)
            );
        }
    }
}
