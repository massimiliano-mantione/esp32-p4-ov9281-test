//! What the camera core reports to core 0 for each processed frame: the interface the edge
//! detection will fill. For now the "edge detection" is a placeholder: per rectangle, the strong
//! gradient pixels (|dx| + |dy| >= a threshold, companded units), their count and centroid.
//!
//! The camera core runs the per-rectangle part as soon as a rectangle is complete (while the rest
//! of the frame is still arriving), and publishes the frame's result when its last rectangle is
//! done. Delivery is "latest wins" (`RESULTS`): core 0 gets the newest result when it asks, and
//! sees from `seq` how many it missed.

// Fields not read on the board yet are the interface for the robot logic.
#![allow(dead_code)]

use embassy_sync::{blocking_mutex::raw::CriticalSectionRawMutex, signal::Signal};

use crate::rects::Rect;

/// Rectangles with a result (the others are encoded but not reported).
pub const RESULT_RECTS: usize = 64;

/// Placeholder edge statistics of one rectangle.
#[derive(Clone, Copy, Debug, Default)]
pub struct RectResult {
    /// The rectangle's position this frame (window pixels).
    pub x: u16,
    pub y: u16,
    /// Pixels with |dx| + |dy| >= the threshold.
    pub edges: u16,
    /// Their centroid, in window pixels (0 if none).
    pub cx: u16,
    pub cy: u16,
}

#[derive(Clone, Copy, Debug)]
pub struct FrameResult {
    /// Results published so far (from 1): a jump means core 0 missed some.
    pub seq: u32,
    /// Frame number (as in the slot headers).
    pub frame: u32,
    /// Last slice of the frame in memory, and result published (us, low 32 bits).
    pub t_last_slice_us: u32,
    pub t_ready_us: u32,
    /// Camera-core time spent on this frame: encoding, edge detection, copying to slots.
    pub encode_us: u32,
    pub edge_us: u32,
    pub copy_us: u32,
    /// Gray stretch range used.
    pub gray_lo: u16,
    pub gray_hi: u16,
    pub edges: u32,
    pub n_rects: u8,
    pub rects: [RectResult; RESULT_RECTS],
}

impl FrameResult {
    pub const fn new() -> Self {
        Self {
            seq: 0,
            frame: 0,
            t_last_slice_us: 0,
            t_ready_us: 0,
            encode_us: 0,
            edge_us: 0,
            copy_us: 0,
            gray_lo: 0,
            gray_hi: 0,
            edges: 0,
            n_rects: 0,
            rects: [RectResult { x: 0, y: 0, edges: 0, cx: 0, cy: 0 }; RESULT_RECTS],
        }
    }

    pub fn rects(&self) -> &[RectResult] {
        &self.rects[..self.n_rects as usize]
    }
}

/// Camera core -> core 0, latest result wins.
pub static RESULTS: Signal<CriticalSectionRawMutex, FrameResult> = Signal::new();

unsafe extern "C" {
    fn edge_count_rows(out: *const u16, n8: u32, rows: u32, params: *const i16, acc: *mut i16);
}

#[repr(C, align(16))]
struct Acc([i16; 24]);

/// The placeholder with the PIE kernel (`edge_count_rows`): same result as `edge_stats`, ~10x
/// faster. `out` must be 16-byte aligned (the encoder's outputs are).
pub fn edge_stats_pie(r: &Rect, out: &[u16], threshold: u8) -> RectResult {
    let (w, h, b) = (r.w as usize, r.h as usize, r.bin as u32);
    let n8 = w / 8;
    debug_assert!(out.len() >= w * h && out.as_ptr() as usize % 16 == 0 && w % 8 == 0);
    let params: [i16; 4] = [1, 0xFCFCu16 as i16, 0x00FF, 4 * threshold as i16 - 2];
    // Rows per call so that the kernel's 16-bit sums cannot overflow.
    let mut chunk = 1;
    while chunk < h && (chunk + 1) * n8 * (n8 + 1) / 2 < 32768 && n8 * (chunk + 1) * (chunk + 2) / 2 < 32768 {
        chunk += 1;
    }
    let mut acc = Acc([0; 24]);
    let (mut n, mut sx, mut sy) = (0u32, 0u32, 0u32);
    let mut row = 0;
    while row < h {
        let rows = chunk.min(h - row);
        unsafe { edge_count_rows(out[row * w..].as_ptr(), n8 as u32, rows as u32, params.as_ptr(), acc.0.as_mut_ptr()) };
        for l in 0..8 {
            let (c, s, y) = (acc.0[l] as u16 as u32, acc.0[8 + l] as u16 as u32, acc.0[16 + l] as u16 as u32);
            n += c;
            sx += 8 * (n8 as u32 * c - s) + l as u32 * c;
            sy += (rows as u32 * c - y) + row as u32 * c;
        }
        row += rows;
    }
    let half = (b - 1) / 2;
    let (cx, cy) = if n > 0 { (r.x as u32 + b * sx / n + half, r.y as u32 + b * sy / n + half) } else { (0, 0) };
    RectResult { x: r.x, y: r.y, edges: n.min(u16::MAX as u32) as u16, cx: cx as u16, cy: cy as u16 }
}

/// The placeholder: strong-gradient pixels of rectangle `r` (output `out`).
pub fn edge_stats(r: &Rect, out: &[u16], threshold: u8) -> RectResult {
    let (w, b) = (r.w as usize, r.bin as u32);
    let (mut n, mut sx, mut sy) = (0u32, 0u32, 0u32);
    for (j, row) in out.chunks_exact(w).enumerate() {
        let (mut rn, mut rsx) = (0u32, 0u32);
        for (i, &p) in row.iter().enumerate() {
            let dx = (p as u8 as i8) >> 2;
            let dy = ((p >> 8) as u8 as i8) >> 2;
            let hit = (dx.unsigned_abs() + dy.unsigned_abs() >= threshold) as u32;
            rn += hit;
            rsx += hit * i as u32;
        }
        n += rn;
        sx += rsx;
        sy += rn * j as u32;
    }
    let half = (b - 1) / 2;
    let (cx, cy) = if n > 0 { (r.x as u32 + b * sx / n + half, r.y as u32 + b * sy / n + half) } else { (0, 0) };
    RectResult { x: r.x, y: r.y, edges: n.min(u16::MAX as u32) as u16, cx: cx as u16, cy: cy as u16 }
}
