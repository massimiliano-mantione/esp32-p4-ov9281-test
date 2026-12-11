//! Slot pool in PSRAM: whole frames saved by the camera core (raw window pixels, the processed
//! rectangles, or both) for core 0 to read.
//!
//! Each slot is `SLOT_HEADER` bytes of `SlotHeader` followed by the raw frame (`width * height`
//! bytes, at `raw_offset`) and the rectangles' outputs (each rectangle's `w * h` pixels in the
//! order of the header's rectangle table, at `proc_offset`), then the frame's edge segments
//! (`results::Edge`, as published, at `edges_offset`; version 2). All slots have the size of the
//! largest content (raw + processed), so any slot can hold any kind.
//!
//! Ownership is handed over by the slot's state: FREE -> WRITING (the camera core allocates it)
//! -> FULL (the camera core wrote it back to PSRAM and publishes it) -> FREE (core 0 is done
//! with it). A recorder keeps its slots in WRITING until it is frozen.
//!
//! Cache: the frame data reaches PSRAM by DMA (or CPU copies written back), the header by CPU
//! writes written back (L1 and L2) before the slot is published; a reader drops its cached lines
//! of the slot (L1 and L2, `invalidate`) before reading it. Nobody may leave dirty lines in a slot.

// Header fields not read on the board yet are for the host decoder.
#![allow(dead_code)]

use core::sync::atomic::{AtomicU8, AtomicUsize, Ordering::SeqCst};

use crate::rects::{MAX_RECTS, Rect};

pub const MAX_SLOTS: usize = 128;
/// Bytes reserved for the header at the start of each slot.
pub const SLOT_HEADER: usize = 4096;
pub const MAGIC: u32 = u32::from_le_bytes(*b"SLOT");
pub const VERSION: u16 = 2;
/// Bytes reserved for the edge segments (`results::MAX_FRAME_EDGES` of them).
pub const EDGES_BYTES: usize = 4096;

/// What a slot holds (bit set).
pub const KIND_RAW: u8 = 1;
pub const KIND_PROCESSED: u8 = 2;

/// Header flags: the frame is the one after the previous slot's of the same capture.
pub const FLAG_FOLLOWS: u8 = 1;

pub const FREE: u8 = 0;
pub const WRITING: u8 = 1;
pub const FULL: u8 = 2;

#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub struct SlotHeader {
    pub magic: u32,
    pub version: u16,
    pub kind: u8,
    pub flags: u8,
    /// Capture number (from 1) and position in it.
    pub capture: u32,
    pub index: u32,
    /// Frame number since the stream started (receiver restarts skip numbers).
    pub frame: u32,
    /// When the first and the last slice of the frame were in memory (us, low 32 bits).
    pub t_first_us: u32,
    pub t_last_us: u32,
    /// Sensor window and timing.
    pub width: u16,
    pub height: u16,
    pub x_shift: i16,
    pub y_shift: i16,
    pub hts: u16,
    pub vts: u16,
    pub exposure_lines: u32,
    pub sensor_gain: u8,
    pub n_rects: u8,
    /// Format of the processed area: 0 = the rectangles' 16 bpp outputs, 1 = a cell frame
    /// (`cell_frame::CellOut`).
    pub proc_format: u8,
    pub _pad: u8,
    /// The encoder's kernel parameters for this frame (`rects::reference_pixel` decodes with them):
    /// K, C1, C2, K, C1, C2, OFF, SC, 1024, 2048.
    pub params: [i16; 16],
    pub raw_offset: u32,
    pub raw_bytes: u32,
    pub proc_offset: u32,
    pub proc_bytes: u32,
    /// Version 2: the frame's segments (`results::Edge`, 20 bytes each).
    pub edges_offset: u32,
    pub edges_bytes: u32,
    pub rects: [Rect; MAX_RECTS],
}

const _: () = assert!(core::mem::size_of::<SlotHeader>() <= SLOT_HEADER);

impl SlotHeader {
    pub fn empty() -> Self {
        Self {
            magic: MAGIC,
            version: VERSION,
            kind: 0,
            flags: 0,
            capture: 0,
            index: 0,
            frame: 0,
            t_first_us: 0,
            t_last_us: 0,
            width: 0,
            height: 0,
            x_shift: 0,
            y_shift: 0,
            hts: 0,
            vts: 0,
            exposure_lines: 0,
            sensor_gain: 0,
            n_rects: 0,
            proc_format: 0,
            _pad: 0,
            params: [0; 16],
            raw_offset: 0,
            raw_bytes: 0,
            proc_offset: 0,
            proc_bytes: 0,
            edges_offset: 0,
            edges_bytes: 0,
            rects: [Rect::default(); MAX_RECTS],
        }
    }

    pub fn rects(&self) -> &[Rect] {
        &self.rects[..self.n_rects as usize]
    }
}

static BASE: AtomicUsize = AtomicUsize::new(0);
static SLOT_BYTES: AtomicUsize = AtomicUsize::new(0);
static COUNT: AtomicUsize = AtomicUsize::new(0);
static STATE: [AtomicU8; MAX_SLOTS] = [const { AtomicU8::new(FREE) }; MAX_SLOTS];
/// Bytes of a slot's raw area (the processed area follows it).
static RAW_BYTES: AtomicUsize = AtomicUsize::new(0);
/// Bytes of a slot's processed area (the edges follow it).
static PROC_BYTES: AtomicUsize = AtomicUsize::new(0);
const _: () = assert!(crate::results::MAX_FRAME_EDGES * core::mem::size_of::<crate::results::Edge>() <= EDGES_BYTES);

/// Lay the pool out over `size` bytes of PSRAM at `base`, for frames of `raw_bytes` and
/// processed outputs of `proc_bytes`. Returns the number of slots.
pub fn init(base: *mut u8, size: usize, raw_bytes: usize, proc_bytes: usize) -> usize {
    let slot = (SLOT_HEADER + raw_bytes.next_multiple_of(64) + proc_bytes.next_multiple_of(64) + EDGES_BYTES).next_multiple_of(4096);
    let count = (size / slot).min(MAX_SLOTS);
    for s in &STATE {
        s.store(FREE, SeqCst);
    }
    RAW_BYTES.store(raw_bytes.next_multiple_of(64), SeqCst);
    PROC_BYTES.store(proc_bytes.next_multiple_of(64), SeqCst);
    SLOT_BYTES.store(slot, SeqCst);
    BASE.store(base as usize, SeqCst);
    COUNT.store(count, SeqCst);
    count
}

pub fn count() -> usize {
    COUNT.load(SeqCst)
}

pub fn slot_bytes() -> usize {
    SLOT_BYTES.load(SeqCst)
}

pub fn ptr(i: usize) -> *mut u8 {
    (BASE.load(SeqCst) + i * slot_bytes()) as *mut u8
}

/// Offset of the raw frame and of the processed outputs in a slot.
pub fn raw_offset() -> usize {
    SLOT_HEADER
}

pub fn proc_offset() -> usize {
    SLOT_HEADER + RAW_BYTES.load(SeqCst)
}

pub fn edges_offset() -> usize {
    proc_offset() + PROC_BYTES.load(SeqCst)
}

pub fn state(i: usize) -> u8 {
    STATE[i].load(SeqCst)
}

/// A FREE slot, now WRITING (owned by the caller).
pub fn alloc() -> Option<usize> {
    (0..count()).find(|&i| STATE[i].compare_exchange(FREE, WRITING, SeqCst, SeqCst).is_ok())
}

/// WRITING -> FULL (the caller wrote the slot back to PSRAM).
pub fn publish(i: usize) {
    STATE[i].store(FULL, SeqCst);
}

pub fn release(i: usize) {
    STATE[i].store(FREE, SeqCst);
}

pub fn free_count() -> usize {
    (0..count()).filter(|&i| state(i) == FREE).count()
}

/// Write the cached lines of `len` bytes of slot `i` from `offset` back to PSRAM (L1 and L2).
pub fn write_back(i: usize, offset: usize, len: usize) {
    crate::camera::cache_writeback_l1_l2(unsafe { ptr(i).add(offset) }, len);
}

/// Drop the cached lines (L1 and L2) of a slot range before reading what a DMA wrote there.
pub fn invalidate(i: usize, offset: usize, len: usize) {
    crate::camera::cache_invalidate_l1_l2(unsafe { ptr(i).add(offset) }, len);
}

pub fn read_header(i: usize) -> SlotHeader {
    invalidate(i, 0, SLOT_HEADER);
    unsafe { core::ptr::read(ptr(i) as *const SlotHeader) }
}

/// Set a header's `flags` and `index` in place (both in its first cache line), written back.
pub fn patch_header(i: usize, flags: u8, index: u32) {
    let h = ptr(i) as *mut SlotHeader;
    unsafe {
        core::ptr::write_volatile(&raw mut (*h).flags, flags);
        core::ptr::write_volatile(&raw mut (*h).index, index);
    }
    write_back(i, 0, 64);
}

pub fn write_header(i: usize, header: &SlotHeader) {
    unsafe { core::ptr::write(ptr(i) as *mut SlotHeader, *header) };
}

/// Raw frame of a FULL slot (after `invalidate`).
pub fn raw(i: usize, h: &SlotHeader) -> &'static [u8] {
    unsafe { core::slice::from_raw_parts(ptr(i).add(h.raw_offset as usize), h.raw_bytes as usize) }
}

/// Processed outputs of a FULL slot, rectangle by rectangle (after `invalidate`).
pub fn processed(i: usize, h: &SlotHeader) -> &'static [u16] {
    unsafe { core::slice::from_raw_parts(ptr(i).add(h.proc_offset as usize).cast(), h.proc_bytes as usize / 2) }
}

// ---------------------------------------------------------------------------------------------
// Commands to the camera core and its capture events.
// ---------------------------------------------------------------------------------------------

/// Applied by the camera core at the next frame start.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Command {
    /// Normal processing; ends (cancels) a capture or recorder in progress: the slots it filled
    /// so far stay FULL (a recorder's are freed).
    Process,
    /// Save the next `frames` frames (`kind`: KIND_RAW and/or KIND_PROCESSED; raw only skips the
    /// processing) into FULL slots.
    Capture { kind: u8, frames: u32 },
    /// Keep the last `frames` frames in a ring of slots until `Freeze`.
    Recorder { kind: u8, frames: u32 },
    /// Publish the recorder's frames (oldest first) and return to processing.
    Freeze,
    /// Move rectangles `first..=last` to column `x` (same rows), from the next frame on (rejected
    /// if out of the window).
    MoveX { first: u8, last: u8, x: u16 },
}

/// Sent by the camera core when a capture or a recorder ends.
#[derive(Clone, Copy, Debug)]
pub struct CaptureDone {
    pub capture: u32,
    pub kind: u8,
    /// Frames saved in FULL slots.
    pub frames: u32,
    /// Saved frames that do not follow the previous saved one (frames lost in between).
    pub gaps: u32,
    /// Frames lost while saving (torn or skipped).
    pub dropped: u32,
    pub out_of_slots: bool,
    pub cancelled: bool,
}
