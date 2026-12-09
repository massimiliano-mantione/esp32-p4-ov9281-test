//! The packet protocol between the host, the C3 (gateway) and the P4.
//!
//! ```text
//!   host  <-- USB / TCP / BLE -->  C3  <-- UART -->  P4
//!          c3::ToC3 / c3::FromC3        p4::ToP4 / p4::FromP4
//! ```
//!
//! Messages are Rust enums serialized with [postcard]. On byte streams (UART, USB serial, TCP)
//! every message is COBS-encoded and terminated by a `0x00` byte ([frame]); the sender also puts
//! a `0x00` *before* each frame, so text that is not a frame (boot ROM / bootloader output,
//! panic messages) is cut off as a separate, undecodable "frame" instead of corrupting the next
//! message. BLE (NUS-like) characteristics already carry whole packets, but the same framing can
//! be used there too, which keeps the three transports interchangeable.
//!
//! The C3 enums wrap the P4 enums ([c3::ToC3::P4], [c3::FromC3::P4]): the C3 relays them to and
//! from its UART unchanged.
//!
//! All messages borrow their variable-size parts (`&[u8]`, `&str`) from the frame buffer:
//! decoding does not copy and needs no allocator.
#![no_std]

pub use postcard;

/// Largest OTA payload in one [ota::OtaRequest::Packet].
///
/// 4 KB = one flash sector: big enough that per-packet round trips cost little (see
/// [ota](crate::ota) for the numbers), small enough that the C3 can keep several frame buffers
/// (receive, re-encode for the P4) in its 400 KB of RAM.
pub const OTA_MAX_CHUNK: usize = 4096;

/// Largest serialized message (an OTA packet with [OTA_MAX_CHUNK] bytes plus its header, wrapped
/// in [c3::ToC3::P4]).
pub const MAX_MESSAGE: usize = OTA_MAX_CHUNK + 64;

/// Largest frame on the wire: COBS adds one byte every 254, plus the two delimiters.
pub const MAX_FRAME: usize = MAX_MESSAGE + MAX_MESSAGE / 254 + 1 + 2;

/// Baud rate of the P4 link (P4 UART0 <-> C3 UART1, and P4 UART0 <-> host through the board's
/// CH343 USB adapter while the boards are not wired together).
pub const P4_BAUD: u32 = 4_000_000;

/// Image CRC: CRC-32/ISO-HDLC (the common "CRC32" of zlib, Ethernet, `crc32` tools).
pub const CRC32: crc::Crc<u32> = crc::Crc::<u32>::new(&crc::CRC_32_ISO_HDLC);

pub mod ota {
    //! OTA updates, the same for both boards.
    //!
    //! Every request gets exactly one [OtaReply]. The host sends the next request only after the
    //! reply to the previous one (stop-and-wait). This is deliberate: while the board writes or
    //! erases flash, its CPU cannot fetch code from flash, so interrupts are held off and a UART
    //! without hardware flow control would overflow its 128-byte FIFO. Waiting for the ACK is
    //! the flow control.
    //!
    //! 1. `Start` -> `Ack { 0, N }`: the board picks the inactive OTA slot and checks the image
    //!    fits. Nothing is erased yet.
    //! 2. `Packet` 0..N-1, in order -> `Ack { k + 1, N }` once packet k is in flash (the board
    //!    erases each 64 KB block the first time a packet reaches it). Re-sending the last
    //!    acknowledged packet (lost ACK) is answered with the same ACK, nothing is written.
    //! 3. After the last packet the board reads the slot back, checks the image CRC and marks
    //!    the slot as the next boot partition: `Ack { N, N }` means "complete: a restart boots
    //!    the new firmware". The new firmware starts in the "pending verify" state and must
    //!    confirm itself, otherwise the bootloader goes back to the old one on the next reset.
    //! 4. `End` -> `Ack { N, N }` if the update is complete, `Error` otherwise (and the update
    //!    is abandoned).
    //! 5. `Restart` -> `Ack` (current counts), then the board resets.
    //!
    //! Any inconsistency gets an `Error` with a short description, and abandons the update: the
    //! host starts again from `Start`.

    use serde::{Deserialize, Serialize};

    /// Host -> board.
    #[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
    pub enum OtaRequest<'a> {
        /// Begin an update of `image_len` bytes, sent in packets of `chunk_size` bytes (a
        /// multiple of 4, at most [OTA_MAX_CHUNK](crate::OTA_MAX_CHUNK)); `image_crc32` is the
        /// [CRC32](crate::CRC32) of the whole image.
        Start {
            image_len: u32,
            image_crc32: u32,
            chunk_size: u32,
        },
        /// One piece of the image: `data` goes at `packet_offset` (= `packet_number` *
        /// `chunk_size`); `packet_length` = `data.len()` (= `chunk_size` except for the last
        /// packet); `crc32` is the CRC32 of `data`.
        Packet {
            packet_number: u32,
            total_packets: u32,
            packet_offset: u32,
            packet_length: u32,
            crc32: u32,
            #[serde(borrow)]
            data: &'a [u8],
        },
        /// The host has sent every packet.
        End,
        /// Reset the board (after the reply).
        Restart,
    }

    /// Board -> host.
    #[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
    pub enum OtaReply<'a> {
        Ack {
            received_packets: u32,
            expected_packets: u32,
        },
        Error(&'a str),
    }

    /// Number of packets an image of `image_len` bytes takes with packets of `chunk_size`.
    pub const fn packet_count(image_len: u32, chunk_size: u32) -> u32 {
        image_len.div_ceil(chunk_size)
    }
}

pub mod p4 {
    //! Messages to and from the P4.
    use serde::{Deserialize, Serialize};

    use crate::ota::{OtaReply, OtaRequest};

    /// Host (or C3) -> P4.
    #[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
    pub enum ToP4<'a> {
        #[serde(borrow)]
        Ota(OtaRequest<'a>),
        Command(Command),
    }

    /// P4 -> host (or C3).
    #[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
    pub enum FromP4<'a> {
        #[serde(borrow)]
        Ota(OtaReply<'a>),
        /// Free text: periodic status, replies to commands, errors.
        Notification(&'a str),
        /// Show a full frame on the C3's screen (see [display](crate::display)). The C3 draws
        /// it and does not relay it to the host.
        Display(&'a [u8]),
        /// Show a short text on the C3's screen (see [display](crate::display)); not relayed to
        /// the host either.
        Print(&'a str),
    }

    #[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
    pub enum Command {
        /// Replied to with the notification "pong".
        Ping,
        /// Replied to with a notification describing the firmware (version, running slot, OTA
        /// state).
        Info,
    }
}

pub mod display {
    //! The C3's screen: 72 x 40 pixels, monochrome (SSD1306 on I2C).
    //!
    //! A frame ([c3::Command::Display](crate::c3::Command::Display),
    //! [p4::FromP4::Display](crate::p4::FromP4::Display)) is [FRAME_BYTES] bytes: [HEIGHT] rows
    //! from the top, each [ROW_BYTES] bytes from the left, most significant bit = leftmost
    //! pixel, 1 = lit. This is embedded-graphics' `ImageRaw<BinaryColor>` layout (and PBM's
    //! `P4` raster). Frames of another length are refused.
    //!
    //! A text ([c3::Command::Print](crate::c3::Command::Print),
    //! [p4::FromP4::Print](crate::p4::FromP4::Print)) replaces the screen with up to
    //! [PRINT_MAX] bytes of text, wrapped at word boundaries and at `\n`, in the largest
    //! font it fits: 2 lines of 7 characters, 3 of 10, or 5 of 14 (then cut).

    pub const WIDTH: usize = 72;
    pub const HEIGHT: usize = 40;
    pub const ROW_BYTES: usize = WIDTH.div_ceil(8);
    pub const FRAME_BYTES: usize = ROW_BYTES * HEIGHT;
    pub const PRINT_MAX: usize = 96;

    /// Sets pixel (`x`, `y`) of `frame` (no-op outside the screen).
    pub fn set_pixel(frame: &mut [u8; FRAME_BYTES], x: usize, y: usize, on: bool) {
        if x < WIDTH && y < HEIGHT {
            let (i, bit) = (y * ROW_BYTES + x / 8, 0x80 >> (x % 8));
            if on {
                frame[i] |= bit;
            } else {
                frame[i] &= !bit;
            }
        }
    }
}

pub mod c3 {
    //! Messages to and from the C3. [ToC3::P4] and [FromC3::P4] are relayed to and from the P4.
    use serde::{Deserialize, Serialize};

    use crate::{
        ota::{OtaReply, OtaRequest},
        p4::{FromP4, ToP4},
    };

    /// Host -> C3.
    #[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
    pub enum ToC3<'a> {
        #[serde(borrow)]
        Ota(OtaRequest<'a>),
        #[serde(borrow)]
        Command(Command<'a>),
        /// Forwarded to the P4.
        #[serde(borrow)]
        P4(ToP4<'a>),
    }

    /// C3 -> host.
    #[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
    pub enum FromC3<'a> {
        #[serde(borrow)]
        Ota(OtaReply<'a>),
        /// Free text: periodic status, replies to commands, errors.
        Notification(&'a str),
        /// Received from the P4.
        #[serde(borrow)]
        P4(FromP4<'a>),
    }

    #[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
    pub enum Command<'a> {
        /// Replied to with the notification "pong".
        Ping,
        /// Replied to with a notification describing the firmware (version, running slot, OTA
        /// state).
        Info,
        /// Show a full frame on the screen (see [display](crate::display)). No reply, unless
        /// the frame is refused.
        Display(&'a [u8]),
        /// Show a short text on the screen (see [display](crate::display)). No reply.
        Print(&'a str),
    }
}

pub mod frame {
    //! COBS framing, with postcard's own COBS support (`to_slice_cobs` / `from_bytes_cobs`).
    use serde::{Deserialize, Serialize};

    /// Serializes `msg` into `buf` as `0x00, COBS(postcard(msg)), 0x00` and returns the bytes to
    /// send.
    pub fn encode<'b, T: Serialize>(msg: &T, buf: &'b mut [u8]) -> postcard::Result<&'b [u8]> {
        let (first, rest) = buf
            .split_first_mut()
            .ok_or(postcard::Error::SerializeBufferFull)?;
        *first = 0;
        let len = postcard::to_slice_cobs(msg, rest)?.len();
        Ok(&buf[..1 + len])
    }

    /// Decodes a frame returned by [FrameReader::push] (COBS-decoded in place).
    pub fn decode<'a, T: Deserialize<'a>>(frame: &'a mut [u8]) -> postcard::Result<T> {
        postcard::from_bytes_cobs(frame)
    }

    /// Splits a byte stream into frames at `0x00` delimiters. Frames longer than `N` bytes are
    /// dropped whole (reported once, by [FrameReader::take_overflow]).
    pub struct FrameReader<const N: usize> {
        buf: [u8; N],
        len: usize,
        overflow: bool,
        overflowed: bool,
    }

    impl<const N: usize> Default for FrameReader<N> {
        fn default() -> Self {
            Self::new()
        }
    }

    impl<const N: usize> FrameReader<N> {
        pub const fn new() -> Self {
            Self {
                buf: [0; N],
                len: 0,
                overflow: false,
                overflowed: false,
            }
        }

        /// Adds one byte; at a delimiter that ends a non-empty frame returns the frame (without
        /// the delimiter). The frame stays valid until the next call.
        pub fn push(&mut self, byte: u8) -> Option<&mut [u8]> {
            if byte == 0 {
                let len = core::mem::take(&mut self.len);
                if core::mem::take(&mut self.overflow) {
                    self.overflowed = true;
                    return None;
                }
                return if len == 0 { None } else { Some(&mut self.buf[..len]) };
            }
            if self.len < N {
                self.buf[self.len] = byte;
                self.len += 1;
            } else {
                self.overflow = true;
            }
            None
        }

        /// Whether a frame was dropped for being too long since the last call.
        pub fn take_overflow(&mut self) -> bool {
            core::mem::take(&mut self.overflowed)
        }
    }
}

/// ESP-IDF application image header checks, shared by both firmwares and the uploader.
pub mod image {
    /// First byte of every ESP-IDF app image.
    pub const MAGIC: u8 = 0xE9;
    /// `esp_chip_id_t` values (image header offset 12, little-endian u16).
    pub const CHIP_ID_ESP32C3: u16 = 5;
    pub const CHIP_ID_ESP32P4: u16 = 18;

    /// Checks the start of an app image: magic byte and chip. Returns a short error.
    pub fn check_header(head: &[u8], chip_id: u16) -> Result<(), &'static str> {
        if head.len() < 24 {
            return Err("image too short");
        }
        if head[0] != MAGIC {
            return Err("not an app image (bad magic)");
        }
        if u16::from_le_bytes([head[12], head[13]]) != chip_id {
            return Err("image is for another chip");
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use c3::{FromC3, ToC3};
    use ota::{OtaReply, OtaRequest};
    use p4::{FromP4, ToP4};

    fn roundtrip<'a, T>(msg: &T, wire: &'a mut [u8; MAX_FRAME + 1]) -> T
    where
        T: serde::Serialize + serde::Deserialize<'a> + core::fmt::Debug,
    {
        let mut tmp = [0u8; MAX_FRAME + 1];
        let n = frame::encode(msg, &mut tmp).unwrap().len();
        assert!(n <= MAX_FRAME, "frame of {n} bytes");
        assert_eq!(tmp[0], 0);
        assert_eq!(tmp[n - 1], 0);
        assert!(!tmp[1..n - 1].contains(&0));
        wire[..n].copy_from_slice(&tmp[..n]);
        let mut reader = frame::FrameReader::<MAX_FRAME>::new();
        let mut out = None;
        for &b in &wire[..n] {
            if let Some(f) = reader.push(b) {
                out = Some(f.len());
            }
        }
        let len = out.expect("no frame");
        frame::decode(&mut wire[1..1 + len]).unwrap()
    }

    #[test]
    fn largest_message_fits() {
        let data = [0u8; OTA_MAX_CHUNK];
        let msg = ToC3::P4(ToP4::Ota(OtaRequest::Packet {
            packet_number: u32::MAX,
            total_packets: u32::MAX,
            packet_offset: u32::MAX,
            packet_length: u32::MAX,
            crc32: u32::MAX,
            data: &data,
        }));
        let mut raw = [0u8; MAX_MESSAGE];
        postcard::to_slice(&msg, &mut raw).expect("message larger than MAX_MESSAGE");
        let mut wire = [0u8; MAX_FRAME + 1];
        assert_eq!(roundtrip(&msg, &mut wire), msg);
    }

    #[test]
    fn small_messages() {
        let mut wire = [0u8; MAX_FRAME + 1];
        let m = FromC3::P4(FromP4::Notification("count 7"));
        assert_eq!(roundtrip(&m, &mut wire), m);
        let m = FromP4::Ota(OtaReply::Ack {
            received_packets: 3,
            expected_packets: 9,
        });
        assert_eq!(roundtrip(&m, &mut wire), m);
        let m = ToC3::Command(c3::Command::Info);
        assert_eq!(roundtrip(&m, &mut wire), m);
        let m = ToC3::Command(c3::Command::Print("hello\nworld"));
        assert_eq!(roundtrip(&m, &mut wire), m);
        let m = FromP4::Print("p4 says hi");
        assert_eq!(roundtrip(&m, &mut wire), m);
    }

    #[test]
    fn display_frames() {
        let mut frame = [0u8; display::FRAME_BYTES];
        display::set_pixel(&mut frame, 0, 0, true);
        display::set_pixel(&mut frame, 71, 39, true);
        display::set_pixel(&mut frame, 72, 0, true); // outside: ignored
        assert_eq!(frame[0], 0x80);
        assert_eq!(frame[display::FRAME_BYTES - 1], 0x01);
        assert_eq!(frame.iter().filter(|&&b| b != 0).count(), 2);
        let mut wire = [0u8; MAX_FRAME + 1];
        let m = ToC3::Command(c3::Command::Display(&frame));
        assert_eq!(roundtrip(&m, &mut wire), m);
        let m = FromP4::Display(&frame);
        assert_eq!(roundtrip(&m, &mut wire), m);
    }

    #[test]
    fn garbage_before_frame_is_separated() {
        let mut buf = [0u8; 64];
        let msg = FromP4::Notification("hi");
        let n = frame::encode(&msg, &mut buf).unwrap().len();
        let mut stream = [0u8; 128];
        let text = b"ESP-ROM:esp32p4 boot text\r\n";
        stream[..text.len()].copy_from_slice(text);
        stream[text.len()..text.len() + n].copy_from_slice(&buf[..n]);
        let mut reader = frame::FrameReader::<64>::new();
        let mut frames = 0;
        for &b in &stream[..text.len() + n] {
            if let Some(f) = reader.push(b) {
                frames += 1;
                if frames == 1 {
                    assert!(f.starts_with(b"ESP-ROM"));
                } else {
                    assert_eq!(frame::decode::<FromP4>(f).unwrap(), msg);
                }
            }
        }
        assert_eq!(frames, 2);
    }
}
