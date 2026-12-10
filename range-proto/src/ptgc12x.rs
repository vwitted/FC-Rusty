// ptgc12x.rs — PTGC-12X laser rangefinder (905 nm, UART, 115200 8N1)
//
// Protocol source of truth: the standalone ptgc12x-cli tool, verified on
// the bench against the module. The vendor manual is used only for the
// specification figures below; its protocol tables are ambiguous (it
// gives the baud rate as both 115200 and "15200").
//
// Wire format: every frame is 8 bytes, `55 AA CMD D1 D2 D3 D4 CHK`.
// Checksums differ by direction (manual section 4.2):
//   host -> module: CHK = CMD + D1..D4             (low 8 bits)
//   module -> host: CHK = 55 + AA + CMD + D1..D4   (low 8 bits)
//
// Range reply (CMD 0x88 single, 0x89 continuous):
//   D1 = STA. STA == 1 is a valid range; any other value means no target
//        or out of range. The frame still proves the link is alive.
//   D3:D4 = range, big-endian, in decimetres.
//
// Conventions:
//   - The value is SLANT range along the optical boresight, from the
//     module's front face. It is not height; a consumer must apply the
//     mounting orientation and vehicle attitude.
//   - Resolution is 0.1 m. Specified accuracy is +/-0.7 m up to 100 m,
//     +/-(0.7 + 0.004 d) m beyond.
//   - Specified range is 5-1200 m (90 % reflectivity white plate).
//     `reading` reports readings outside it as no return: the sensor's
//     limits are applied here, where the sensor is known, so consumers
//     can gate on sigma alone.
//   - Continuous mode runs at about 3 Hz on a steady target and 2 Hz
//     when the target changes.
//   - Timestamps are taken when the frame is received. The module's
//     internal measurement-to-transmit latency is not specified.
//
// The module powers up idle: it emits one self-test frame (CMD 0x80) and
// then waits for a command. Continuous mode must be requested, and must
// be requested again after any module power cycle.
//
// Power: <= 1.5 W at 3.3 V (about 0.45 A; the CLI README measured
// ~0.55 A peak). ENABLE (pin 6) is active low; the module ignores all
// commands while it is high.

pub const HEADER_H: u8 = 0x55;
pub const HEADER_L: u8 = 0xAA;
pub const FRAME_LEN: usize = 8;
pub const BAUD: u32 = 115_200;

pub mod cmd {
    pub const SELF_TEST: u8 = 0x80;
    pub const SINGLE: u8 = 0x88;
    pub const CONTINUOUS: u8 = 0x89;
    pub const STOP: u8 = 0x8E;
}

/// STA value that marks a successful measurement.
pub const STA_OK: u8 = 1;

/// Specified measuring range, decimetres. Readings outside it are
/// reported as no return.
pub const MIN_RANGE_DM: u16 = 50;
pub const MAX_RANGE_DM: u16 = 12_000;

/// Range resolution, metres (one decimetre count).
pub const RESOLUTION_M: f32 = 0.1;

/// No frame of any kind for this long counts as a silent link.
pub const SILENCE_MS: u64 = 2_000;

fn sum(bytes: &[u8]) -> u8 {
    bytes.iter().fold(0u8, |a, &b| a.wrapping_add(b))
}

/// Build a host -> module frame with data `FF FF FF FF`.
pub fn encode_simple(command: u8) -> [u8; FRAME_LEN] {
    let mut f = [HEADER_H, HEADER_L, command, 0xFF, 0xFF, 0xFF, 0xFF, 0];
    f[7] = sum(&f[2..7]);
    f
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Frame {
    pub cmd: u8,
    pub data: [u8; 4],
}

impl Frame {
    /// D1: status byte.
    pub fn sta(&self) -> u8 {
        self.data[0]
    }

    /// D3:D4 big-endian. Decimetres for range replies.
    pub fn payload_u16(&self) -> u16 {
        u16::from_be_bytes([self.data[2], self.data[3]])
    }

    /// Range in decimetres if this is a range reply with STA == 1.
    pub fn valid_range_dm(&self) -> Option<u16> {
        let is_range = self.cmd == cmd::SINGLE || self.cmd == cmd::CONTINUOUS;
        (is_range && self.sta() == STA_OK).then(|| self.payload_u16())
    }
}

/// Byte-at-a-time parser that resynchronises after garbage, dropped
/// bytes or bad checksums.
#[derive(Debug, Default)]
pub struct Parser {
    buf: [u8; FRAME_LEN],
    len: usize,
    /// Also accept request-style checksums on replies. Off by default;
    /// the bench module uses reply-style checksums.
    pub lenient: bool,
    pub checksum_errors: u32,
}

impl Parser {
    pub const fn new(lenient: bool) -> Self {
        Self { buf: [0; FRAME_LEN], len: 0, lenient, checksum_errors: 0 }
    }

    pub fn reset(&mut self) {
        self.len = 0;
    }

    pub fn push(&mut self, b: u8) -> Option<Frame> {
        if !self.accept(b) || self.len < FRAME_LEN {
            return None;
        }
        self.len = 0;
        let f = self.buf;
        let ok = sum(&f[0..7]) == f[7] || (self.lenient && sum(&f[2..7]) == f[7]);
        if ok {
            return Some(Frame { cmd: f[2], data: [f[3], f[4], f[5], f[6]] });
        }
        self.checksum_errors = self.checksum_errors.wrapping_add(1);
        // Rescan the tail in case a real header was hidden inside the bad
        // frame. Seven bytes cannot complete a frame, so nothing is lost.
        for &x in &f[1..] {
            self.accept(x);
        }
        None
    }

    /// Advance the header/length state machine. Returns false if `b` was rejected.
    fn accept(&mut self, b: u8) -> bool {
        match self.len {
            0 if b != HEADER_H => return false,
            1 if b != HEADER_L => {
                // `55 55 AA`: the second 55 may be the real header.
                self.len = usize::from(b == HEADER_H);
                return false;
            }
            _ => {}
        }
        self.buf[self.len] = b;
        self.len += 1;
        true
    }
}

// ---- Link state ----

/// What the link is doing, as far as logging is concerned.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum LinkState {
    /// No frame received since boot.
    Unseen,
    /// Last range reply carried a valid range.
    Target,
    /// Frames are arriving but the last range reply had STA != 1, or the
    /// only frames so far are not range replies.
    NoTarget,
    /// Frames were arriving and then stopped for `SILENCE_MS`.
    Silent,
}

/// A transition worth one log line. Steady states produce no events.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum LinkEvent {
    /// First range reply while nothing had been received since boot.
    FirstContact { valid: bool },
    /// No-target -> valid range.
    TargetAcquired { range_dm: u16 },
    /// Valid range -> no target. `sta` is the reported status byte.
    TargetLost { sta: u8 },
    /// Nothing received for `SILENCE_MS` since boot.
    NotDetected,
    /// Frames stopped after having arrived. `last_ms` is when the last one did.
    SilenceStarted { last_ms: u64 },
    /// Frames resumed after a silence lasting `gap_ms`.
    Resumed { gap_ms: u64, valid: bool },
    /// Power-on self-test frame. The module is idle after it and must be
    /// told to stream again.
    SelfTest { ok: bool, code: u8 },
}

/// Tracks link and target state from frames and the passage of time.
/// Pure: the caller supplies a monotonic millisecond clock.
#[derive(Debug, Clone, Copy)]
pub struct LinkMonitor {
    state: LinkState,
    /// Time of the last frame of any kind; boot time before the first.
    last_frame_ms: u64,
    /// True once `NotDetected` has been reported, so it is reported once.
    reported_absent: bool,
}

impl LinkMonitor {
    pub const fn new(boot_ms: u64) -> Self {
        Self { state: LinkState::Unseen, last_frame_ms: boot_ms, reported_absent: false }
    }

    pub fn state(&self) -> LinkState {
        self.state
    }

    /// True while no frames are arriving (never seen, or silent).
    pub fn is_quiet(&self) -> bool {
        matches!(self.state, LinkState::Unseen | LinkState::Silent)
    }

    /// Feed one checksum-valid frame received at `now_ms`.
    pub fn on_frame(&mut self, now_ms: u64, f: &Frame) -> Option<LinkEvent> {
        let gap_ms = now_ms.saturating_sub(self.last_frame_ms);
        self.last_frame_ms = now_ms;

        if f.cmd == cmd::SELF_TEST {
            // Liveness only. The module is idle after a self-test, so
            // the target state is unknown until range replies resume.
            if self.is_quiet() {
                self.state = LinkState::NoTarget;
            }
            return Some(LinkEvent::SelfTest { ok: f.sta() == STA_OK, code: f.data[3] });
        }

        let is_range = f.cmd == cmd::SINGLE || f.cmd == cmd::CONTINUOUS;
        if !is_range {
            // Stop acknowledgements and anything undocumented: liveness only.
            if self.is_quiet() {
                self.state = LinkState::NoTarget;
            }
            return None;
        }

        let valid = f.sta() == STA_OK;
        let next = if valid { LinkState::Target } else { LinkState::NoTarget };
        let prev = self.state;
        self.state = next;
        match (prev, next) {
            (LinkState::Unseen, _) => Some(LinkEvent::FirstContact { valid }),
            (LinkState::Silent, _) => Some(LinkEvent::Resumed { gap_ms, valid }),
            (LinkState::NoTarget, LinkState::Target) => {
                Some(LinkEvent::TargetAcquired { range_dm: f.payload_u16() })
            }
            (LinkState::Target, LinkState::NoTarget) => Some(LinkEvent::TargetLost { sta: f.sta() }),
            _ => None,
        }
    }

    /// Call periodically. Reports the onset of silence once per episode.
    pub fn on_tick(&mut self, now_ms: u64) -> Option<LinkEvent> {
        if now_ms.saturating_sub(self.last_frame_ms) < SILENCE_MS {
            return None;
        }
        match self.state {
            LinkState::Unseen if !self.reported_absent => {
                self.reported_absent = true;
                Some(LinkEvent::NotDetected)
            }
            LinkState::Target | LinkState::NoTarget => {
                self.state = LinkState::Silent;
                Some(LinkEvent::SilenceStarted { last_ms: self.last_frame_ms })
            }
            _ => None,
        }
    }
}

// ---- Conversion to the published reading ----

/// 1-sigma range uncertainty, metres, for a reading at `range_m`.
///
/// The datasheet gives an accuracy bound of +/-0.7 m for d <= 100 m and
/// +/-(0.7 + 0.004 d) m beyond (building target; the step at 100 m is in
/// the datasheet). It does not state the confidence level; the bound is
/// taken as 2 sigma until flight logs give a measured figure.
///
/// The 0.1 m quantisation (uniform, sigma = res / sqrt(12) = 0.029 m) is
/// added in quadrature; it is negligible against the bound but part of
/// the contract that sigma covers every known error source.
pub fn sigma_m(range_m: f32) -> f32 {
    let bound = if range_m <= 100.0 { 0.7 } else { 0.7 + 0.004 * range_m };
    let acc = bound / 2.0;
    let quant_var = RESOLUTION_M * RESOLUTION_M / 12.0;
    libm::sqrtf(acc * acc + quant_var)
}

/// The published reading for a range reply, or `None` for any other frame.
pub fn reading(f: &Frame) -> Option<crate::RangeReading> {
    use crate::RangeReading;
    if f.cmd != cmd::SINGLE && f.cmd != cmd::CONTINUOUS {
        return None;
    }
    Some(match f.valid_range_dm() {
        Some(dm) if (MIN_RANGE_DM..=MAX_RANGE_DM).contains(&dm) => {
            let range_m = f32::from(dm) * 0.1;
            RangeReading::Valid { range_m, sigma_m: sigma_m(range_m) }
        }
        _ => RangeReading::NoReturn,
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    fn reply(command: u8, d: [u8; 4]) -> Vec<u8> {
        let mut f = vec![0x55, 0xAA, command, d[0], d[1], d[2], d[3], 0];
        f[7] = sum(&f[..7]);
        f
    }

    fn frame(command: u8, d: [u8; 4]) -> Frame {
        Frame { cmd: command, data: d }
    }

    fn parse(p: &mut Parser, bytes: &[u8]) -> Vec<Frame> {
        bytes.iter().filter_map(|&b| p.push(b)).collect()
    }

    // ---- Protocol (ported from ptgc12x-cli) ----

    #[test]
    fn request_frames_match_manual() {
        assert_eq!(encode_simple(cmd::SINGLE), [0x55, 0xAA, 0x88, 0xFF, 0xFF, 0xFF, 0xFF, 0x84]);
        assert_eq!(encode_simple(cmd::CONTINUOUS), [0x55, 0xAA, 0x89, 0xFF, 0xFF, 0xFF, 0xFF, 0x85]);
        assert_eq!(encode_simple(cmd::STOP), [0x55, 0xAA, 0x8E, 0xFF, 0xFF, 0xFF, 0xFF, 0x8A]);
    }

    #[test]
    fn parses_amid_garbage_and_double_header() {
        let mut p = Parser::default();
        let mut s = vec![0x00, 0x55, 0x13, 0xAA, 0x55];
        s.extend(reply(cmd::SINGLE, [1, 0xFF, 0x04, 0xD2]));
        let got = parse(&mut p, &s);
        assert_eq!(got.len(), 1);
        assert_eq!(got[0].payload_u16(), 1234);
    }

    #[test]
    fn recovers_after_truncated_frame() {
        let mut p = Parser::default();
        let mut s = vec![0x55, 0xAA, 0x89, 0x01];
        s.extend(reply(cmd::CONTINUOUS, [1, 0xFF, 0x00, 0x64]));
        let got = parse(&mut p, &s);
        assert_eq!(got.len(), 1);
        assert_eq!(got[0].payload_u16(), 100);
        assert_eq!(p.checksum_errors, 1);
    }

    #[test]
    fn strict_vs_lenient_checksum() {
        let mut req_style = reply(cmd::SINGLE, [1, 0xFF, 0, 0x10]);
        req_style[7] = sum(&req_style[2..7]);
        assert!(parse(&mut Parser::new(false), &req_style).is_empty());
        assert_eq!(parse(&mut Parser::new(true), &req_style).len(), 1);
    }

    #[test]
    fn valid_range_only_for_range_replies_with_sta_ok() {
        assert_eq!(frame(cmd::CONTINUOUS, [1, 0xFF, 0x01, 0x2C]).valid_range_dm(), Some(300));
        assert_eq!(frame(cmd::SINGLE, [1, 0xFF, 0x00, 0x32]).valid_range_dm(), Some(50));
        assert_eq!(frame(cmd::CONTINUOUS, [0, 0xFF, 0x01, 0x2C]).valid_range_dm(), None);
        assert_eq!(frame(cmd::CONTINUOUS, [2, 0xFF, 0x01, 0x2C]).valid_range_dm(), None);
        // A successful stop acknowledgement also carries STA = 1.
        assert_eq!(frame(cmd::STOP, [1, 0xFF, 0xFF, 0xFF]).valid_range_dm(), None);
        assert_eq!(frame(cmd::SELF_TEST, [1, 0, 0, 0]).valid_range_dm(), None);
    }

    #[test]
    fn sigma_follows_datasheet_bound_as_two_sigma() {
        // Bound / 2, with 0.1 m quantisation (variance 0.01 / 12) added.
        let q = 0.01_f32 / 12.0;
        let expect = |half: f32| libm::sqrtf(half * half + q);
        assert!((sigma_m(5.0) - expect(0.35)).abs() < 1e-6);
        assert!((sigma_m(100.0) - expect(0.35)).abs() < 1e-6);
        assert!((sigma_m(500.0) - expect(1.35)).abs() < 1e-6); // (0.7 + 2.0) / 2
        assert!((sigma_m(1200.0) - expect(2.75)).abs() < 1e-6); // (0.7 + 4.8) / 2
        assert!(sigma_m(5.0) > 0.35 && sigma_m(5.0) < 0.352);
    }

    #[test]
    fn readings_outside_the_specified_range_are_no_return() {
        use crate::RangeReading;
        let at = |dm: u16| reading(&frame(cmd::CONTINUOUS, [1, 0xFF, (dm >> 8) as u8, dm as u8]));
        assert_eq!(at(49), Some(RangeReading::NoReturn));
        assert!(matches!(at(50), Some(RangeReading::Valid { .. })));
        assert!(matches!(at(12_000), Some(RangeReading::Valid { .. })));
        assert_eq!(at(12_001), Some(RangeReading::NoReturn));
    }

    #[test]
    fn reading_maps_range_replies_only() {
        use crate::RangeReading;
        match reading(&frame(cmd::CONTINUOUS, [1, 0xFF, 0x04, 0xD2])) {
            Some(RangeReading::Valid { range_m, sigma_m }) => {
                assert!((range_m - 123.4).abs() < 1e-4);
                assert!((sigma_m - super::sigma_m(123.4)).abs() < 1e-6);
                assert!(sigma_m > (0.7 + 0.004 * 123.4) / 2.0);
            }
            other => panic!("expected Valid, got {:?}", other),
        }
        assert_eq!(reading(&frame(cmd::SINGLE, [0, 0xFF, 0, 0])), Some(RangeReading::NoReturn));
        assert_eq!(reading(&frame(cmd::STOP, [1, 0xFF, 0xFF, 0xFF])), None);
        assert_eq!(reading(&frame(cmd::SELF_TEST, [1, 0, 0, 0])), None);
    }

    // ---- Link monitor ----

    const OK: [u8; 4] = [1, 0xFF, 0x00, 0x64];
    const NO: [u8; 4] = [0, 0xFF, 0x00, 0x00];

    #[test]
    fn first_contact_reports_validity() {
        let mut m = LinkMonitor::new(0);
        assert_eq!(
            m.on_frame(300, &frame(cmd::CONTINUOUS, OK)),
            Some(LinkEvent::FirstContact { valid: true })
        );
        let mut m = LinkMonitor::new(0);
        assert_eq!(
            m.on_frame(300, &frame(cmd::CONTINUOUS, NO)),
            Some(LinkEvent::FirstContact { valid: false })
        );
        assert_eq!(m.state(), LinkState::NoTarget);
    }

    #[test]
    fn target_transitions_log_once_per_change() {
        let mut m = LinkMonitor::new(0);
        m.on_frame(0, &frame(cmd::CONTINUOUS, OK));
        assert_eq!(m.on_frame(300, &frame(cmd::CONTINUOUS, OK)), None);
        assert_eq!(
            m.on_frame(600, &frame(cmd::CONTINUOUS, NO)),
            Some(LinkEvent::TargetLost { sta: 0 })
        );
        // A run of no-target frames is one event, not one per frame.
        for t in [900, 1200, 1500, 1800] {
            assert_eq!(m.on_frame(t, &frame(cmd::CONTINUOUS, NO)), None);
            assert_eq!(m.on_tick(t + 100), None);
        }
        assert_eq!(
            m.on_frame(2100, &frame(cmd::CONTINUOUS, OK)),
            Some(LinkEvent::TargetAcquired { range_dm: 100 })
        );
    }

    #[test]
    fn no_target_frames_keep_the_link_alive() {
        let mut m = LinkMonitor::new(0);
        m.on_frame(0, &frame(cmd::CONTINUOUS, NO));
        for k in 1..20u64 {
            let t = k * 400;
            assert_eq!(m.on_frame(t, &frame(cmd::CONTINUOUS, NO)), None);
            assert_eq!(m.on_tick(t + 399), None);
        }
        assert_eq!(m.state(), LinkState::NoTarget);
    }

    #[test]
    fn silence_reported_once_then_resume() {
        let mut m = LinkMonitor::new(0);
        m.on_frame(1000, &frame(cmd::CONTINUOUS, OK));
        assert_eq!(m.on_tick(2999), None);
        assert_eq!(m.on_tick(3000), Some(LinkEvent::SilenceStarted { last_ms: 1000 }));
        assert_eq!(m.on_tick(5000), None);
        assert_eq!(m.on_tick(60_000), None);
        assert!(m.is_quiet());
        assert_eq!(
            m.on_frame(61_000, &frame(cmd::CONTINUOUS, NO)),
            Some(LinkEvent::Resumed { gap_ms: 60_000, valid: false })
        );
        // A second silence is a new episode and is reported again.
        assert_eq!(m.on_tick(63_000), Some(LinkEvent::SilenceStarted { last_ms: 61_000 }));
    }

    #[test]
    fn absent_module_reported_once() {
        let mut m = LinkMonitor::new(500);
        assert_eq!(m.on_tick(2499), None);
        assert_eq!(m.on_tick(2500), Some(LinkEvent::NotDetected));
        assert_eq!(m.on_tick(10_000), None);
        assert_eq!(m.state(), LinkState::Unseen);
        // Late arrival (module powered after the FC) is first contact.
        assert_eq!(
            m.on_frame(20_000, &frame(cmd::CONTINUOUS, OK)),
            Some(LinkEvent::FirstContact { valid: true })
        );
    }

    #[test]
    fn self_test_is_reported_and_counts_as_liveness() {
        let mut m = LinkMonitor::new(0);
        assert_eq!(
            m.on_frame(600, &frame(cmd::SELF_TEST, [1, 0, 0, 0])),
            Some(LinkEvent::SelfTest { ok: true, code: 0 })
        );
        assert!(!m.is_quiet());
        assert_eq!(
            m.on_frame(700, &frame(cmd::SELF_TEST, [0, 0, 0, 0x2A])),
            Some(LinkEvent::SelfTest { ok: false, code: 0x2A })
        );
        // The first range reply after a self-test is a target transition
        // from NoTarget, not a first contact.
        assert_eq!(
            m.on_frame(1000, &frame(cmd::CONTINUOUS, OK)),
            Some(LinkEvent::TargetAcquired { range_dm: 100 })
        );
    }

    #[test]
    fn stop_ack_is_liveness_without_event() {
        let mut m = LinkMonitor::new(0);
        assert_eq!(m.on_frame(100, &frame(cmd::STOP, [1, 0xFF, 0xFF, 0xFF])), None);
        assert_eq!(m.state(), LinkState::NoTarget);
        assert_eq!(m.on_tick(2000), None);
    }
}
