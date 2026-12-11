//! Slot dump to the host over the console, as text lines between the log lines (decoded by
//! `tools/slots.py`):
//!
//! ```text
//! #S <slot> <header bytes> <raw bytes> <processed bytes>       a slot starts
//! #D <slot> <h|r|p> <offset> <data> <crc32 of the chunk>       a chunk of a section
//! #E <slot> <crc32 of the three sections, in order>            the slot is complete
//! ```
//!
//! `<data>` is base64 with `.` instead of `x` (espflash's monitor looks for `0x........` in its
//! input to decode addresses). Up to `CHUNK` bytes per line: a line holds the console lock (the
//! other core waits if it prints meanwhile) for ~2.6 ms at 4 Mbaud. A slot that cannot be read
//! ends with `#X <slot> ...` instead of `#E`.

use core::sync::atomic::{AtomicU32, Ordering::SeqCst};

use embassy_time::{Duration, Timer};

use crate::slots::{self, SlotHeader};

/// The slot's data is read by DMA (channel 2) into internal RAM, `BLOCK` bytes at a time: core 0
/// reading PSRAM through the cache tears camera-core frames, even at the console's pace.
const BLOCK: usize = 16 * CHUNK;

/// Read slots by DMA (true) or by the CPU through the cache (false: for comparisons only, it
/// tears camera-core frames: the L1 data cache is shared by both cores).
pub const READ_DMA: bool = true;

/// Whole cache lines, so that invalidating the buffer touches nothing else.
#[repr(C, align(64))]
struct Block([u8; BLOCK]);

/// Copy `len` (<= BLOCK) bytes at `src` (PSRAM) into `dst` (internal RAM, whole cache lines of
/// at least `len` rounded up to 8) by DMA channel 2; false if it failed twice. The way for core
/// 0 to read slots without disturbing the camera core.
pub async fn dma_read(src: *const u8, dst: *mut u8, len: usize) -> bool {
    for _ in 0..2 {
        // Up to 7 bytes more, to keep the DMA's 8-byte units (slot sections are 8-byte aligned).
        let n = len.next_multiple_of(8);
        crate::camera::cache_writeback_invalidate(dst, BLOCK);
        crate::camera::m2m2_start(src, dst, n);
        let t = embassy_time::Instant::now();
        while crate::camera::m2m2_busy() && t.elapsed() < Duration::from_millis(5) {
            Timer::after(Duration::from_ticks(1)).await;
        }
        let st = crate::camera::m2m2_take_status();
        crate::camera::cache_invalidate(dst, BLOCK);
        if !crate::camera::m2m2_busy() && st & 0x003f_7fe0 == 0 {
            return true;
        }
        log::warn!("dump: DMA read of {n} B at {src:p} failed (status {st:#x}), retrying");
    }
    false
}

/// Bytes per line.
pub const CHUNK: usize = 768;

/// Bytes dumped so far (all sections) and lines.
pub static BYTES: AtomicU32 = AtomicU32::new(0);
pub static LINES: AtomicU32 = AtomicU32::new(0);

const fn crc_table() -> [u32; 256] {
    let mut t = [0u32; 256];
    let mut i = 0;
    while i < 256 {
        let mut c = i as u32;
        let mut k = 0;
        while k < 8 {
            c = if c & 1 != 0 { 0xEDB8_8320 ^ (c >> 1) } else { c >> 1 };
            k += 1;
        }
        t[i] = c;
        i += 1;
    }
    t
}
static CRC_TABLE: [u32; 256] = crc_table();

/// CRC-32 (zlib's): pass `!0` as `crc` to start, take `!result` at the end.
pub fn crc32_update(mut crc: u32, data: &[u8]) -> u32 {
    for &b in data {
        crc = CRC_TABLE[((crc ^ b as u32) & 0xFF) as usize] ^ (crc >> 8);
    }
    crc
}

const ALPHABET: &[u8; 64] = b"ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvw.yz0123456789+/";

/// Base64 of `data` into `out` (padded); returns the length.
fn base64(data: &[u8], out: &mut [u8]) -> usize {
    let mut n = 0;
    for c in data.chunks(3) {
        let v = (c[0] as u32) << 16 | (*c.get(1).unwrap_or(&0) as u32) << 8 | *c.get(2).unwrap_or(&0) as u32;
        for k in 0..4 {
            out[n + k] = if k <= c.len() { ALPHABET[(v >> (18 - 6 * k) & 63) as usize] } else { b'=' };
        }
        n += 4;
    }
    n
}

/// Dump FULL slot `slot` (header, then raw and processed sections if present). Yields after
/// each line so that the other tasks of core 0 keep running.
pub async fn dump_slot(slot: usize) {
    let h: SlotHeader = slots::read_header(slot);
    let header = unsafe {
        core::slice::from_raw_parts((&h as *const SlotHeader).cast::<u8>(), core::mem::size_of::<SlotHeader>())
    };
    let (raw_len, proc_len, edges_len) = (h.raw_bytes as usize, h.proc_bytes as usize, h.edges_bytes as usize);
    crate::println!("#S {slot} {} {raw_len} {proc_len} {edges_len}", header.len());
    let base = slots::ptr(slot) as *const u8;
    // (section, in PSRAM or None for the header copy, length)
    let sections: [(&str, Option<*const u8>, usize); 4] = [
        ("h", None, header.len()),
        ("r", Some(unsafe { base.add(h.raw_offset as usize) }), raw_len),
        ("p", Some(unsafe { base.add(h.proc_offset as usize) }), proc_len),
        ("g", Some(unsafe { base.add(h.edges_offset as usize) }), edges_len),
    ];
    let mut total = !0u32;
    let mut text = [0u8; CHUNK / 3 * 4 + 4];
    // On the heap: a static one would leave the main stack too small.
    let mut buf = alloc::boxed::Box::new(Block([0; BLOCK]));
    let dst = buf.0.as_mut_ptr();
    for (name, src, len) in sections {
        for start in (0..len).step_by(BLOCK) {
            let n = BLOCK.min(len - start);
            let block: &[u8] = match src {
                None => &header[start..start + n],
                Some(p) if !READ_DMA => {
                    slots::invalidate(slot, p as usize - base as usize + start, n);
                    unsafe { core::slice::from_raw_parts(p.add(start), n) }
                }
                Some(p) => {
                    if !dma_read(unsafe { p.add(start) }, dst, n).await {
                        crate::println!("#X {slot} DMA read failed");
                        return;
                    }
                    &buf.0[..n]
                }
            };
            for (k, chunk) in block.chunks(CHUNK).enumerate() {
                print_chunk(slot, name, start + k * CHUNK, chunk, &mut text, &mut total).await;
            }
        }
    }
    crate::println!("#E {slot} {:08x}", !total);
}

async fn print_chunk(slot: usize, name: &str, offset: usize, chunk: &[u8], text: &mut [u8], total: &mut u32) {
    {
        {
            let n = base64(chunk, text);
            let crc = !crc32_update(!0, chunk);
            *total = crc32_update(*total, chunk);
            // The alphabet is ASCII.
            let s = unsafe { core::str::from_utf8_unchecked(&text[..n]) };
            crate::println!("#D {slot} {name} {offset} {s} {crc:08x}");
            BYTES.fetch_add(chunk.len() as u32, SeqCst);
            LINES.fetch_add(1, SeqCst);
            Timer::after(Duration::from_ticks(1)).await;
        }
    }
}
