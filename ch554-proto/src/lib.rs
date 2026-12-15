//! Frame encoder for the UART link between the nRF52 and the board's CH554 USB bridge.
//!
//! The nRF52 has no USB peripheral. A CH554 on the same board bridges the two over a
//! 115200 8N1 link, and this crate builds the frames it expects: `[0x40 + len] [index]
//! [payload] [sum]` for HID reports and `[0x80 + len] [data] [sum]` for configuration
//! responses, where `sum` is an 8-bit wrapping checksum over every preceding byte.
//!
//! The stock firmware defines this framing in `usb/uart.c:192-215` (receive, including the
//! length formula) and `:71-78` (checksum); `usb/uart.c:110-127` splits incoming frames
//! into the boot-keyboard and composite endpoints.
//!
//! Deliberately free of `rmk`/`embassy` dependencies so the wire format can be tested on
//! the host.
#![no_std]

/// Longest HID payload whose frame still fits the CH554's 64-byte receive buffer.
///
/// The length formula (`usb/uart.c:198`) would accept up to 66 bytes, but `recv_buff` is
/// 64 (`usb/uart.c:38`) and the buffer index is never bounds-checked, so anything past
/// this writes out of bounds.
pub const HID_PAYLOAD_MAX: usize = 61;

/// Longest configuration payload whose frame still fits the CH554's 64-byte receive
/// buffer. The length formula would accept up to 129 bytes.
pub const CONFIG_PAYLOAD_MAX: usize = 62;

/// Report ids declared by the CH554's HID descriptors (`usb/usb_descriptor.h`).
///
/// These are **not** RMK's ids (`1=Keyboard /2=Mouse /3=Media /4=System`,
/// `rmk/src/hid.rs:96-105`). The CH554 keeps the keyboard on its own id-less boot
/// interface, which is why `KEYBOARD` is 0 here.
pub mod report_id {
    /// Interface 0, the id-less boot keyboard.
    pub const KEYBOARD: u8 = 0x00;
    /// Interface 1: buttons, X, Y, wheel, AC pan (`usb_descriptor.h:409-456`).
    pub const MOUSE: u8 = 0x01;
    /// Interface 1: one 16-bit system usage id (`usb_descriptor.h:355-372`).
    pub const SYSTEM: u8 = 0x02;
    /// Interface 1: one 16-bit consumer usage id (`usb_descriptor.h:373-386`).
    pub const CONSUMER: u8 = 0x03;
}

/// Payload sizes the CH554's descriptors declare for each known report id.
///
/// A frame that does not match is not a protocol error the CH554 reports back: the boot
/// keyboard's upload drops anything that is not exactly 8 bytes (`usb/main.c:82-83`), and
/// a composite report of the wrong size is forwarded to the host verbatim.
fn expected_payload_len(report_id: u8) -> Option<usize> {
    match report_id {
        report_id::KEYBOARD => Some(8),
        report_id::MOUSE => Some(5),
        report_id::SYSTEM => Some(2),
        report_id::CONSUMER => Some(2),
        _ => None,
    }
}

/// Mouse payload: buttons plus the four axes the CH554's descriptor declares.
///
/// The axes are 8-bit relatives with logical range -127..127 (`usb_descriptor.h:430-455`),
/// so 16-bit deltas from the pointer pipeline are squeezed into that window.
pub fn mouse_payload(buttons: u8, x: i16, y: i16, wheel: i16, pan: i16) -> [u8; 5] {
    [buttons, axis(x), axis(y), axis(wheel), axis(pan)]
}

/// System control is a 16-bit array on the CH554 (`usb_descriptor.h:364-370`), so a
/// one-byte usage id has to be widened or every later field would shift.
pub fn system_payload(usage_id: u8) -> [u8; 2] {
    [usage_id, 0]
}

/// Consumer control is a 16-bit array as well (`usb_descriptor.h:375-384`).
pub fn consumer_payload(usage_id: u16) -> [u8; 2] {
    usage_id.to_le_bytes()
}

/// Writes an HID frame for `report_id` and returns its total length.
///
/// Returns `None` when the payload size does not match the descriptor or when `out` is
/// too small.
pub fn hid_frame(report_id: u8, payload: &[u8], out: &mut [u8]) -> Option<usize> {
    if Some(payload.len()) != expected_payload_len(report_id) {
        return None;
    }
    let total = payload.len() + 3;
    if out.len() < total {
        return None;
    }
    out[0] = 0x40 + payload.len() as u8;
    out[1] = report_id;
    out[2..2 + payload.len()].copy_from_slice(payload);
    out[total - 1] = checksum(&out[..total - 1]);
    Some(total)
}

/// Writes a configuration-response frame and returns its total length.
///
/// Returns `None` for a payload past [`CONFIG_PAYLOAD_MAX`] or an `out` that is too small.
pub fn config_frame(data: &[u8], out: &mut [u8]) -> Option<usize> {
    if data.len() > CONFIG_PAYLOAD_MAX {
        return None;
    }
    let total = data.len() + 2;
    if out.len() < total {
        return None;
    }
    out[0] = 0x80 + data.len() as u8;
    out[1..1 + data.len()].copy_from_slice(data);
    out[total - 1] = checksum(&out[..total - 1]);
    Some(total)
}

fn axis(delta: i16) -> u8 {
    delta.clamp(-127, 127) as i8 as u8
}

fn checksum(bytes: &[u8]) -> u8 {
    bytes.iter().fold(0u8, |sum, byte| sum.wrapping_add(*byte))
}

/// How long without a ping before the link counts as gone.
///
/// The stock firmware uses the same 250 ms (`usb_comm.c:354`) rather than the ping's own
/// ~1 ms cadence, because the CH554 shares one timer between pinging and its CMSIS-DAP
/// routine, so the period stretches whenever DAP is busy.
pub const PING_TIMEOUT_MS: u64 = 250;

/// How long a gap between bytes ends the frame being received.
///
/// The CH554 discards a half-frame after a whole millisecond with no new byte
/// (`usb/uart.c:156-158`); at 115200 baud a byte takes 87 µs, so contiguous frame bytes
/// arrive far inside this window.
pub const BYTE_GAP_MS: u64 = 1;

/// The link status the CH554 pings about once a millisecond.
///
/// Bit 1 is permanently 0 on this board: the CH554 only fills it in when its own
/// `config.h` defines `PIN_CHARGING`, which `hhkb-ble-v3/v4` does not (`usb/uart.c:130-137`).
/// Bit 3 reports whether the host asked for the report protocol instead of boot protocol;
/// RMK only ever sends 6KRO boot-compatible reports, so it is not decoded here.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Ping {
    /// Bit 0: the CH554 parsed the last frame we sent.
    pub ack: bool,
    /// Bit 2: a USB host is enumerated and not suspended.
    pub host_ready: bool,
}

impl Ping {
    fn from_byte(byte: u8) -> Self {
        Self {
            ack: byte & 0x01 != 0,
            host_ready: byte & 0x04 != 0,
        }
    }
}

/// One byte sent by the CH554 on its own initiative.
///
/// The two single-byte notifications sit below 0x40 so that neither can be mistaken for a
/// frame header (`usb/uart.c:155-160,222`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Notification {
    /// `0x10..=0x1F`: link status.
    Ping(Ping),
    /// `0x20..=0x3F`: the low five bits are the host's LED state.
    Led(u8),
    /// `0x80..=0xFF`: header of a configuration request. The value is the whole frame
    /// length including this byte and the trailing checksum, **not** a payload length.
    ///
    /// It can exceed 64: the CH554 forwards a host packet of up to 63 bytes and derives the
    /// header from that (`usb/main.c:155-166`, `usb/uart.c:234-241`), so a reader must
    /// discard the body rather than buffer it.
    ConfigFrame(usize),
    /// `0x00..=0x3F` outside the two ranges above, or `0x40..=0x7F`, which the CH554 never
    /// sends at all (those are nRF52-to-CH554 headers). Line noise, or a desynchronised
    /// stream.
    Unknown,
}

/// Decodes one byte sent by the CH554.
pub fn classify(byte: u8) -> Notification {
    match byte {
        0x10..=0x1f => Notification::Ping(Ping::from_byte(byte)),
        0x20..=0x3f => Notification::Led(byte & 0x1f),
        0x80..=0xff => Notification::ConfigFrame((byte & 0x7f) as usize + 2),
        _ => Notification::Unknown,
    }
}

/// The wired transport's readiness, derived from the ping stream.
///
/// Mirrors `rmk_types::connection::UsbState` without depending on it, so the decision
/// logic below stays testable on the host.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum LinkState {
    /// No host has been seen, or the pings stopped.
    Disabled,
    /// A host is enumerated and awake.
    Configured,
    /// A host was enumerated and is suspended now. Still reportable: the CH554 wakes it as
    /// soon as a report arrives (`usb/main.c:66-72`), so routing to USB keeps "type a key
    /// and the host wakes" working.
    Suspended,
}

/// Turns the ping stream into [`LinkState`].
#[derive(Debug, Clone, Copy, Default)]
pub struct LinkMonitor {
    host_ready: bool,
    ever_ready: bool,
}

impl LinkMonitor {
    pub fn new() -> Self {
        Self::default()
    }

    /// A ping arrived; returns the state to advertise.
    pub fn on_ping(&mut self, ping: Ping) -> LinkState {
        self.host_ready = ping.host_ready;
        self.ever_ready |= ping.host_ready;
        self.state()
    }

    /// No ping within [`PING_TIMEOUT_MS`] — the cable is out and the CH554 is unpowered.
    pub fn on_timeout(&mut self) -> LinkState {
        self.host_ready = false;
        self.ever_ready = false;
        self.state()
    }

    pub fn state(&self) -> LinkState {
        if self.host_ready {
            LinkState::Configured
        } else if self.ever_ready {
            LinkState::Suspended
        } else {
            LinkState::Disabled
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn hid_frame_layout_and_checksum() {
        let mut out = [0u8; 16];
        // Left shift held, 'a' pressed.
        let payload = [0x02, 0x00, 0x04, 0, 0, 0, 0, 0];
        let len = hid_frame(report_id::KEYBOARD, &payload, &mut out).unwrap();

        assert_eq!(len, 11);
        assert_eq!(out[0], 0x48, "header is 0x40 + payload length");
        assert_eq!(out[1], 0x00);
        assert_eq!(&out[2..10], &payload);
        // 0x48 + 0x00 + 0x02 + 0x00 + 0x04
        assert_eq!(out[10], 0x4e);
    }

    #[test]
    fn hid_frame_checksum_wraps_at_eight_bits() {
        let mut out = [0u8; 16];
        let payload = [0xff; 8];
        let len = hid_frame(report_id::KEYBOARD, &payload, &mut out).unwrap();

        assert_eq!(len, 11);
        // 0x48 + 0x00 + 8 * 0xff wraps: 72 + 2040 = 2112 -> 2112 & 0xff = 0x40
        assert_eq!(out[10], 0x40);
    }

    /// The boot-keyboard upload drops a frame that is not exactly 8 bytes
    /// (`usb/main.c:82-83`), so a wrong-sized payload has to fail here instead of
    /// disappearing on the wire.
    #[test]
    fn hid_frame_rejects_wrong_payload_length() {
        let mut out = [0u8; 32];
        assert!(hid_frame(report_id::KEYBOARD, &[0u8; 7], &mut out).is_none());
        assert!(hid_frame(report_id::KEYBOARD, &[0u8; 9], &mut out).is_none());
        assert!(hid_frame(report_id::MOUSE, &[0u8; 4], &mut out).is_none());
        assert!(hid_frame(report_id::MOUSE, &[0u8; 5], &mut out).is_some());
        assert!(hid_frame(report_id::SYSTEM, &[0u8; 2], &mut out).is_some());
        assert!(hid_frame(report_id::CONSUMER, &[0u8; 2], &mut out).is_some());
    }

    /// An id the CH554 does not declare would be forwarded to an interface that does not
    /// exist. NKRO (0x80) is deliberately excluded: RMK has no such report.
    #[test]
    fn hid_frame_rejects_unknown_report_id() {
        let mut out = [0u8; 32];
        assert!(hid_frame(0x80, &[0u8; 28], &mut out).is_none());
        assert!(hid_frame(0x04, &[0u8; 2], &mut out).is_none());
    }

    #[test]
    fn frames_reject_a_short_output_buffer() {
        let mut out = [0u8; 10];
        assert!(hid_frame(report_id::KEYBOARD, &[0u8; 8], &mut out).is_none());
        assert!(config_frame(&[0u8; 9], &mut out).is_none());
    }

    /// The CH554 starts a frame on any byte >= 0x40 and derives the receive length from
    /// that byte alone (`usb/uart.c:198-200`), so both shapes must fit its buffer. The
    /// boot-keyboard upload's own check would let a 66-byte frame through.
    #[test]
    fn every_declared_report_fits_the_ch554_receive_buffer() {
        for (id, len) in [
            (report_id::KEYBOARD, 8),
            (report_id::MOUSE, 5),
            (report_id::SYSTEM, 2),
            (report_id::CONSUMER, 2),
        ] {
            assert_eq!(expected_payload_len(id), Some(len));
            assert!(len <= HID_PAYLOAD_MAX);
            assert!(len + 3 <= 64);
        }
        assert_eq!(HID_PAYLOAD_MAX + 3, 64);
        assert_eq!(CONFIG_PAYLOAD_MAX + 2, 64);
    }

    /// The length formula allows 129 bytes of configuration payload, which would be
    /// written past `recv_buff[64]`.
    #[test]
    fn config_frame_caps_at_the_receive_buffer() {
        let mut out = [0u8; 64];
        assert_eq!(config_frame(&[0u8; CONFIG_PAYLOAD_MAX], &mut out), Some(64));
        assert_eq!(out[0], 0xbe);
        assert_eq!(config_frame(&[0u8; CONFIG_PAYLOAD_MAX + 1], &mut out), None);
    }

    /// A frame header must not land in the ranges the CH554 reserves for its own
    /// notifications: ping is 0x10..0x1F and LED is 0x20..0x3F (`usb/uart.c:155-160,222`).
    #[test]
    fn frame_headers_stay_in_the_frame_start_range() {
        let mut out = [0u8; 64];
        assert_eq!(hid_frame(report_id::KEYBOARD, &[0u8; 8], &mut out), Some(11));
        assert_eq!(out[0], 0x48);
        assert!(out[0] < 0x80);

        assert_eq!(config_frame(&[], &mut out), Some(2));
        assert_eq!(out[0], 0x80);
        assert_eq!(out[1], 0x80, "empty config frame's checksum covers only the header");
    }

    #[test]
    fn mouse_axes_clamp_to_the_declared_range() {
        assert_eq!(mouse_payload(0x05, 300, -300, 1, -1), [0x05, 127, 0x81, 0x01, 0xff]);
        assert_eq!(
            mouse_payload(0, i16::MIN, i16::MAX, 127, -127),
            [0x00, 0x81, 0x7f, 0x7f, 0x81]
        );
    }

    #[test]
    fn system_and_consumer_ids_are_widened_to_sixteen_bits() {
        assert_eq!(system_payload(0xb5), [0xb5, 0x00]);
        assert_eq!(consumer_payload(0x00e9), [0xe9, 0x00]);
        assert_eq!(consumer_payload(0x029c), [0x9c, 0x02]);
    }

    /// Transcription of the CH554's receive path (`usb/uart.c:71-78,187-215`): the header
    /// byte alone fixes the frame length, and the last byte must be the 8-bit sum of the
    /// preceding ones. Config frames report as `0x80`, HID frames as their index.
    fn ch554_recv(bytes: &[u8]) -> Option<(u8, &[u8])> {
        let header = *bytes.first()?;
        if header < 0x40 {
            return None; // a ping (0x10..0x1F) or LED (0x20..0x3F) byte starts no frame
        }
        let recv_len = if header >= 0x80 {
            (header & 0x7f) as usize + 2
        } else {
            (header & 0x3f) as usize + 3
        };
        if bytes.len() < recv_len {
            return None;
        }
        let frame = &bytes[..recv_len];
        let sum = frame[..recv_len - 1]
            .iter()
            .fold(0u8, |sum, byte| sum.wrapping_add(*byte));
        if sum != frame[recv_len - 1] {
            return None;
        }
        if header >= 0x80 {
            Some((0x80, &frame[1..recv_len - 1]))
        } else {
            Some((frame[1], &frame[2..recv_len - 1]))
        }
    }

    /// Round-trip check: what this crate emits has to come back out of the CH554's own
    /// parser as the same report.
    #[test]
    fn frames_round_trip_through_the_ch554_parser() {
        let mut out = [0u8; 64];

        let keyboard = [0x02, 0x00, 0x04, 0, 0, 0, 0, 0];
        let len = hid_frame(report_id::KEYBOARD, &keyboard, &mut out).unwrap();
        assert_eq!(ch554_recv(&out[..len]), Some((0x00, &keyboard[..])));

        let mouse = mouse_payload(0x01, 300, -300, 0, 0);
        let len = hid_frame(report_id::MOUSE, &mouse, &mut out).unwrap();
        assert_eq!(ch554_recv(&out[..len]), Some((0x01, &mouse[..])));

        let system = system_payload(0xb5);
        let len = hid_frame(report_id::SYSTEM, &system, &mut out).unwrap();
        assert_eq!(ch554_recv(&out[..len]), Some((0x02, &system[..])));

        let consumer = consumer_payload(0x00e9);
        let len = hid_frame(report_id::CONSUMER, &consumer, &mut out).unwrap();
        assert_eq!(ch554_recv(&out[..len]), Some((0x03, &consumer[..])));

        let len = config_frame(&[0x11, 0x22, 0x33], &mut out).unwrap();
        assert_eq!(ch554_recv(&out[..len]), Some((0x80, &[0x11, 0x22, 0x33][..])));
    }

    /// The boot-keyboard route additionally demands exactly 8 bytes (`usb/main.c:82-83`),
    /// which is what [`expected_payload_len`] enforces before the frame is built.
    #[test]
    fn the_boot_keyboard_route_sees_exactly_eight_bytes() {
        let mut out = [0u8; 64];
        let len = hid_frame(report_id::KEYBOARD, &[0u8; 8], &mut out).unwrap();
        let (index, payload) = ch554_recv(&out[..len]).unwrap();
        assert_eq!(index, 0);
        assert_eq!(payload.len(), 8);
    }

    /// The CH554 drops a frame whose checksum does not match and waits for the next ping
    /// to carry the retransmission (`usb/uart.c:99-102`).
    #[test]
    fn a_corrupted_frame_is_rejected_by_the_ch554_parser() {
        let mut out = [0u8; 64];
        let len = hid_frame(report_id::KEYBOARD, &[0x02, 0x00, 0x04, 0, 0, 0, 0, 0], &mut out).unwrap();
        out[5] ^= 0x08;
        assert_eq!(ch554_recv(&out[..len]), None);
    }

    #[test]
    fn classify_covers_the_bytes_the_ch554_sends() {
        assert_eq!(
            classify(0x10),
            Notification::Ping(Ping {
                ack: false,
                host_ready: false
            })
        );
        assert_eq!(
            classify(0x15),
            Notification::Ping(Ping {
                ack: true,
                host_ready: true
            })
        );
        assert_eq!(
            classify(0x1f),
            Notification::Ping(Ping {
                ack: true,
                host_ready: true
            })
        );

        assert_eq!(classify(0x20), Notification::Led(0));
        assert_eq!(classify(0x2b), Notification::Led(0x0b));
        assert_eq!(classify(0x3f), Notification::Led(0x1f));

        assert_eq!(classify(0x80), Notification::ConfigFrame(2));
        assert_eq!(classify(0xbf), Notification::ConfigFrame(65));
    }

    /// The CH554 never emits a frame header of its own make in 0x40..=0x7F; a byte there
    /// means the stream is out of sync rather than that something should be done with it.
    #[test]
    fn classify_rejects_the_nrf52_to_ch554_header_range() {
        for byte in [0x40u8, 0x48, 0x7d, 0x7f] {
            assert_eq!(classify(byte), Notification::Unknown);
        }
    }

    /// The CH554 forwards up to 63 bytes of host configuration, which makes its own header
    /// describe a frame longer than its 64-byte receive buffer. A reader has to discard the
    /// body rather than buffer it.
    #[test]
    fn a_config_frame_can_exceed_the_receive_buffer() {
        assert_eq!(classify(0xc0), Notification::ConfigFrame(66));
        assert_eq!(classify(0xff), Notification::ConfigFrame(129));
    }

    #[test]
    fn link_monitor_follows_the_ping_stream() {
        let mut monitor = LinkMonitor::new();
        assert_eq!(monitor.state(), LinkState::Disabled);

        // A ping with no host behind it: a charger, or a cable with nothing enumerated.
        let no_host = Ping {
            ack: true,
            host_ready: false,
        };
        assert_eq!(monitor.on_ping(no_host), LinkState::Disabled);

        let host = Ping {
            ack: true,
            host_ready: true,
        };
        assert_eq!(monitor.on_ping(host), LinkState::Configured);

        // The host slept: keep the route alive so the CH554 can wake it on the next report.
        assert_eq!(monitor.on_ping(no_host), LinkState::Suspended);
        assert_eq!(monitor.on_ping(no_host), LinkState::Suspended);

        // Cable pulled: the pings stop, and the CH554's power goes with them.
        assert_eq!(monitor.on_timeout(), LinkState::Disabled);
        assert_eq!(monitor.state(), LinkState::Disabled);

        // Plugged back in, it climbs the same way.
        assert_eq!(monitor.on_ping(host), LinkState::Configured);
    }

    /// A suspended host must not be reachable without one having been seen first, or stray
    /// zero-host pings would hold the wired route open on a board with no cable.
    #[test]
    fn an_unseen_host_cannot_leave_the_link_suspended() {
        let mut monitor = LinkMonitor::new();
        for _ in 0..10 {
            let ping = Ping {
                ack: true,
                host_ready: false,
            };
            assert_eq!(monitor.on_ping(ping), LinkState::Disabled);
        }
    }
}
