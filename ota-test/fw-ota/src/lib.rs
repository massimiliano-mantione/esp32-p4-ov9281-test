//! Firmware side of the OTA protocol ([proto::ota]), on plain esp-hal: `esp-storage` for flash
//! access and `esp-bootloader-esp-idf` for the partition table and the OTA data partition (the
//! ESP-IDF 2nd-stage bootloader reads the same OTA data to pick the app to boot).
//!
//! Partition layout (partitions.csv of each firmware): `otadata` + two OTA app slots, `ota_0`
//! and `ota_1`. An update always goes into the slot that is not running.
//!
//! App rollback: after a successful update the new slot is selected with state `New`. With a
//! bootloader built with `CONFIG_BOOTLOADER_APP_ROLLBACK_ENABLE` (../bootloader), the bootloader
//! turns `New` into `PendingVerify` when it boots it; the firmware must then call
//! [Ota::confirm_boot], which marks the slot `Valid`. If it resets before that, the bootloader
//! marks the slot `Aborted` and boots the previous firmware.
#![no_std]

use core::fmt::Write;

use esp_bootloader_esp_idf::{
    ota::{Ota as OtaData, OtaImageState},
    partitions::{
        self, AppPartitionSubType, DataPartitionSubType, PartitionEntry, PartitionTable,
        PartitionType, PARTITION_TABLE_MAX_LEN,
    },
};
use esp_storage::FlashStorage;
use proto::{
    ota::{packet_count, OtaReply, OtaRequest},
    CRC32, OTA_MAX_CHUNK,
};

pub use esp_bootloader_esp_idf::ota::OtaImageState as ImageState;

/// What the caller must do after sending the reply.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Action {
    None,
    /// Reset the chip (after the reply has been sent).
    Restart,
}

/// Flash erase granularity used while receiving: one 64 KB block erase is much faster than 16
/// sector erases.
const ERASE_BLOCK: u32 = FlashStorage::BLOCK_SIZE;

#[derive(Debug)]
struct Session {
    /// Target slot.
    slot: AppPartitionSubType,
    slot_offset: u32,
    slot_len: u32,
    image_len: u32,
    image_crc32: u32,
    chunk_size: u32,
    total: u32,
    received: u32,
    /// Absolute flash address up to which the slot has been erased.
    erased_to: u32,
    complete: bool,
}

pub struct Ota<'d> {
    flash: FlashStorage<'d>,
    pt_buf: [u8; PARTITION_TABLE_MAX_LEN],
    chip_id: u16,
    session: Option<Session>,
}

type R<T> = Result<T, &'static str>;

fn ota_number(sub: AppPartitionSubType) -> Option<u8> {
    let raw = sub as u8;
    (0x10..0x20).contains(&raw).then(|| raw - 0x10)
}

fn ota_subtype(n: u8) -> R<AppPartitionSubType> {
    AppPartitionSubType::try_from(0x10 + n).map_err(|_| "bad OTA slot number")
}

/// Number of OTA app slots and the OTA data partition.
fn ota_layout(pt: &PartitionTable<'_>) -> R<(u8, PartitionEntry)> {
    let mut count = 0u8;
    let mut otadata = None;
    for p in pt.iter() {
        match p.partition_type() {
            PartitionType::App(sub) if ota_number(sub).is_some() => count += 1,
            PartitionType::Data(DataPartitionSubType::Ota) => otadata = Some(p),
            _ => {}
        }
    }
    let otadata = otadata.ok_or("no otadata partition")?;
    if count < 2 {
        return Err("fewer than 2 OTA slots");
    }
    Ok((count, otadata))
}

impl<'d> Ota<'d> {
    /// `chip_id`: the `esp_chip_id_t` that images must carry ([proto::image]).
    pub fn new(flash: FlashStorage<'d>, chip_id: u16) -> Self {
        Self {
            flash,
            pt_buf: [0; PARTITION_TABLE_MAX_LEN],
            chip_id,
            session: None,
        }
    }

    /// Handles one OTA request. The reply must be sent before carrying out the [Action].
    pub fn handle(&mut self, req: &OtaRequest<'_>) -> (OtaReply<'static>, Action) {
        let result = match req {
            OtaRequest::Start {
                image_len,
                image_crc32,
                chunk_size,
            } => self.start(*image_len, *image_crc32, *chunk_size),
            OtaRequest::Packet {
                packet_number,
                total_packets,
                packet_offset,
                packet_length,
                crc32,
                data,
            } => self.packet(
                *packet_number,
                *total_packets,
                *packet_offset,
                *packet_length,
                *crc32,
                data,
            ),
            OtaRequest::End => match &self.session {
                Some(s) if s.complete => Ok(self.ack()),
                Some(_) => Err("end before all packets"),
                None => Err("no update in progress"),
            },
            OtaRequest::Restart => return (self.ack(), Action::Restart),
        };
        match result {
            Ok(reply) => (reply, Action::None),
            Err(e) => {
                self.session = None;
                (OtaReply::Error(e), Action::None)
            }
        }
    }

    fn ack(&self) -> OtaReply<'static> {
        let (received_packets, expected_packets) =
            self.session.as_ref().map_or((0, 0), |s| (s.received, s.total));
        OtaReply::Ack {
            received_packets,
            expected_packets,
        }
    }

    fn start(&mut self, image_len: u32, image_crc32: u32, chunk_size: u32) -> R<OtaReply<'static>> {
        self.session = None;
        if chunk_size == 0 || !chunk_size.is_multiple_of(4) || chunk_size as usize > OTA_MAX_CHUNK {
            return Err("bad chunk size");
        }
        if image_len == 0 {
            return Err("empty image");
        }
        let pt = partitions::read_partition_table(&mut self.flash, &mut self.pt_buf)
            .map_err(|_| "cannot read partition table")?;
        let (count, _) = ota_layout(&pt)?;
        let booted = pt
            .booted_partition()
            .map_err(|_| "cannot read booted partition")?
            .ok_or("running slot unknown")?;
        // The slot after the running one (from a factory app: ota_0).
        let target = match booted.partition_type() {
            PartitionType::App(AppPartitionSubType::Factory) => 0,
            PartitionType::App(sub) => match ota_number(sub) {
                Some(n) => (n + 1) % count,
                None => return Err("running from a test app"),
            },
            _ => return Err("running slot is not an app"),
        };
        let slot = ota_subtype(target)?;
        let part = pt
            .find_partition(PartitionType::App(slot))
            .map_err(|_| "partition table error")?
            .ok_or("target slot missing")?;
        if image_len > part.len() {
            return Err("image larger than the OTA slot");
        }
        let total = packet_count(image_len, chunk_size);
        self.session = Some(Session {
            slot,
            slot_offset: part.offset(),
            slot_len: part.len(),
            image_len,
            image_crc32,
            chunk_size,
            total,
            received: 0,
            erased_to: part.offset(),
            complete: false,
        });
        Ok(self.ack())
    }

    fn packet(
        &mut self,
        number: u32,
        total: u32,
        offset: u32,
        length: u32,
        crc32: u32,
        data: &[u8],
    ) -> R<OtaReply<'static>> {
        let chip_id = self.chip_id;
        let s = self.session.as_mut().ok_or("no update in progress")?;
        if total != s.total {
            return Err("total_packets mismatch");
        }
        if number + 1 == s.received {
            // The host did not get our ACK and sent the packet again.
            return Ok(self.ack());
        }
        if number != s.received {
            return Err("packet out of order");
        }
        if offset != number * s.chunk_size {
            return Err("packet_offset mismatch");
        }
        let expected_len = s.chunk_size.min(s.image_len - offset);
        if length != expected_len || data.len() != length as usize {
            return Err("packet_length mismatch");
        }
        if CRC32.checksum(data) != crc32 {
            return Err("packet CRC mismatch");
        }
        if number == 0 {
            proto::image::check_header(data, chip_id)?;
        }

        // Erase ahead, one 64 KB block (or the rest of the slot) at a time.
        let addr = s.slot_offset + offset;
        let end = addr + length;
        let slot_end = s.slot_offset + s.slot_len;
        while s.erased_to < end {
            let to = ((s.erased_to / ERASE_BLOCK + 1) * ERASE_BLOCK).min(slot_end);
            self.flash
                .erase(s.erased_to, to)
                .map_err(|_| "flash erase failed")?;
            s.erased_to = to;
        }

        // write_nor needs a multiple of 4 bytes: pad the tail of the last packet with 0xFF.
        let aligned = data.len() & !3;
        self.flash
            .write_nor(addr, &data[..aligned])
            .map_err(|_| "flash write failed")?;
        if aligned < data.len() {
            let mut tail = [0xFFu8; 4];
            tail[..data.len() - aligned].copy_from_slice(&data[aligned..]);
            self.flash
                .write_nor(addr + aligned as u32, &tail)
                .map_err(|_| "flash write failed")?;
        }
        s.received += 1;

        if s.received == s.total {
            self.finish()?;
        }
        Ok(self.ack())
    }

    /// All packets are in flash: verify the slot's contents and select it for the next boot.
    fn finish(&mut self) -> R<()> {
        let s = self.session.as_mut().ok_or("no update in progress")?;
        let mut digest = CRC32.digest();
        let mut buf = [0u8; 1024];
        let mut pos = 0;
        while pos < s.image_len {
            let n = (s.image_len - pos).min(buf.len() as u32);
            self.flash
                .read(s.slot_offset + pos, &mut buf[..n as usize])
                .map_err(|_| "flash read failed")?;
            digest.update(&buf[..n as usize]);
            pos += n;
        }
        if digest.finalize() != s.image_crc32 {
            return Err("image CRC mismatch (flash read-back)");
        }

        let slot = s.slot;
        let pt = partitions::read_partition_table(&mut self.flash, &mut self.pt_buf)
            .map_err(|_| "cannot read partition table")?;
        let (count, otadata) = ota_layout(&pt)?;
        let mut ota = OtaData::new(otadata.as_flash_region(&mut self.flash), count as usize)
            .map_err(|_| "bad otadata partition")?;
        // With blank OTA data (fresh flash: the bootloader runs ota_0), first select ota_0
        // explicitly: esp-bootloader-esp-idf 0.6 computes sequence number 0 (invalid) when it
        // goes from blank OTA data straight to the last slot (slots are decoded as
        // `(seq - 1) % count`, which underflows for 0).
        if ota.current_app_partition().map_err(|_| "otadata read failed")?
            == AppPartitionSubType::Factory
            && slot != AppPartitionSubType::Ota0
        {
            ota.set_current_app_partition(AppPartitionSubType::Ota0)
                .map_err(|_| "otadata write failed")?;
        }
        ota.set_current_app_partition(slot)
            .map_err(|_| "otadata write failed")?;
        ota.set_current_ota_state(OtaImageState::New)
            .map_err(|_| "otadata write failed")?;
        s.complete = true;
        Ok(())
    }

    /// Call once the firmware is up and working: if this boot is the first one of a freshly
    /// installed update (state `New` or `PendingVerify`), marks it `Valid` so the bootloader
    /// keeps it. Returns the state found (`Undefined` with blank OTA data, i.e. flashed over
    /// USB) and whether it was changed to `Valid`.
    pub fn confirm_boot(&mut self) -> R<(OtaImageState, bool)> {
        let pt = partitions::read_partition_table(&mut self.flash, &mut self.pt_buf)
            .map_err(|_| "cannot read partition table")?;
        let (count, otadata) = ota_layout(&pt)?;
        let booted = pt.booted_partition().ok().flatten();
        let mut ota = OtaData::new(otadata.as_flash_region(&mut self.flash), count as usize)
            .map_err(|_| "bad otadata partition")?;
        let selected = ota.current_app_partition().map_err(|_| "otadata read failed")?;
        if selected == AppPartitionSubType::Factory {
            return Ok((OtaImageState::Undefined, false));
        }
        let state = ota.current_ota_state().map_err(|_| "otadata read failed")?;
        let running_selected =
            booted.is_some_and(|b| b.partition_type() == PartitionType::App(selected));
        let confirm =
            running_selected && matches!(state, OtaImageState::New | OtaImageState::PendingVerify);
        if confirm {
            ota.set_current_ota_state(OtaImageState::Valid)
                .map_err(|_| "otadata write failed")?;
        }
        Ok((state, confirm))
    }

    /// Describes the running slot and the OTA data ("running ota_0, selected ota_1 New").
    pub fn describe(&mut self, out: &mut impl Write) {
        let pt = match partitions::read_partition_table(&mut self.flash, &mut self.pt_buf) {
            Ok(pt) => pt,
            Err(_) => {
                let _ = out.write_str("partition table unreadable");
                return;
            }
        };
        match pt.booted_partition() {
            Ok(Some(b)) => {
                let _ = write!(out, "running {}", b.label_as_str());
            }
            _ => {
                let _ = out.write_str("running ?");
            }
        }
        let Ok((count, otadata)) = ota_layout(&pt) else {
            let _ = out.write_str(", no OTA layout");
            return;
        };
        let Ok(mut ota) = OtaData::new(otadata.as_flash_region(&mut self.flash), count as usize)
        else {
            return;
        };
        match ota.current_app_partition() {
            Ok(AppPartitionSubType::Factory) => {
                let _ = out.write_str(", otadata blank");
            }
            Ok(sel) => {
                let state = ota.current_ota_state().unwrap_or(OtaImageState::Undefined);
                let _ = write!(
                    out,
                    ", selected ota_{} {:?}",
                    ota_number(sel).unwrap_or(0xFF),
                    state
                );
            }
            Err(_) => {
                let _ = out.write_str(", otadata unreadable");
            }
        }
    }
}

/// A fixed-capacity string for formatting notifications without an allocator. Text past the
/// capacity is dropped.
pub struct StrBuf<const N: usize> {
    buf: [u8; N],
    len: usize,
}

impl<const N: usize> Default for StrBuf<N> {
    fn default() -> Self {
        Self::new()
    }
}

impl<const N: usize> StrBuf<N> {
    pub const fn new() -> Self {
        Self { buf: [0; N], len: 0 }
    }

    pub fn as_str(&self) -> &str {
        // Only whole `&str`s are copied in (cut at char boundaries).
        core::str::from_utf8(&self.buf[..self.len]).unwrap_or("")
    }

    pub fn clear(&mut self) {
        self.len = 0;
    }
}

impl<const N: usize> Write for StrBuf<N> {
    fn write_str(&mut self, s: &str) -> core::fmt::Result {
        let mut n = s.len().min(N - self.len);
        while !s.is_char_boundary(n) {
            n -= 1;
        }
        self.buf[self.len..self.len + n].copy_from_slice(&s.as_bytes()[..n]);
        self.len += n;
        Ok(())
    }
}
