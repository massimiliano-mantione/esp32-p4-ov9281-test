//! Hardware probes for the sliced DMA ("race the beam"), run instead of the pipeline when
//! `main::PROBE` is set. They answer, on the board:
//!   1. does the CSI bridge end a DMA block after `dmablk_size` bursts (and in which unit)?
//!   2. does a circular link list of slice buffers keep running, one block-done interrupt per
//!      slice, aligned with the frames?
//! Both run with polling (the DMA interrupt is not bound yet), and only into the frame buffer, with
//! frames no larger than it: whatever the bridge does, nothing outside the buffer is written.

use crate::camera::{self, CsiConfig};
use crate::sensor::Sensor;
use core::ptr;
use esp_hal::time::Instant;

const LINE: usize = 64;

fn canary(i: usize) -> [u8; LINE] {
    core::array::from_fn(|j| (j as u8).wrapping_mul(37) ^ 0x5a ^ (i as u8).wrapping_mul(11))
}

fn fill(buf: *mut u8, len: usize) {
    for i in 0..len / LINE {
        let c = canary(i);
        unsafe { ptr::copy_nonoverlapping(c.as_ptr(), buf.add(i * LINE), LINE) };
    }
    camera::cache_writeback_invalidate(buf, len);
}

/// (lines written by the DMA, first written line, last written line), by 64-byte lines.
fn scan(buf: *mut u8, len: usize) -> (usize, usize, usize) {
    camera::cache_invalidate(buf, len);
    let (mut n, mut first, mut last) = (0, usize::MAX, 0);
    for i in 0..len / LINE {
        let line: [u8; LINE] = core::array::from_fn(|j| unsafe { ptr::read_volatile(buf.add(i * LINE + j)) });
        if line != canary(i) {
            n += 1;
            first = first.min(i);
            last = i;
        }
    }
    (n, first, last)
}

fn us() -> u32 {
    Instant::now().duration_since_epoch().as_micros() as u32
}

fn wait_ms(ms: u32) {
    let t = us();
    while us().wrapping_sub(t) < ms * 1000 {}
}

/// Probe 1: one single block into `buf` (len = one frame), with the bridge set to end blocks after
/// `cfg.block_bursts` bursts.
pub fn single_block(sensor: &mut Sensor, cfg: &CsiConfig, buf: *mut u8, len: usize) -> Result<(), alloc::string::String> {
    fill(buf, len);
    camera::csi_init(cfg)?;
    camera::dma_single(buf, len, cfg.burst_words);
    camera::csi_start();
    let t0 = us();
    sensor.stream(true)?;
    let mut events = heapless_events();
    let mut n = 0;
    while us().wrapping_sub(t0) < 100_000 && n < events.len() {
        let st = camera::dma_status();
        if st & (camera::CH_EVENT_BLOCK_TFR_DONE | camera::CH_EVENT_DMA_TFR_DONE) != 0 {
            let (status, llp, dar) = camera::dma_debug();
            events[n] = (us().wrapping_sub(t0), st, status, llp, dar);
            n += 1;
            wait_ms(1);
            // Clear and do NOT restart: only the first block is written.
            let _ = camera::dma_status();
            unsafe { ptr::write_volatile((0x5008_1000 + 0x100 + 0x98) as *mut u32, u32::MAX) };
        }
    }
    sensor.stream(false)?;
    camera::csi_stop();
    wait_ms(20);
    let (written, first, last) = scan(buf, len);
    let (depth, brg_int) = camera::bridge_debug();
    log::info!(
        "PROBE single block: burst {} words, block {} bursts (= {} B if words are 64-bit): \
         {} events in 100 ms; {written} lines written ({} B), lines {first}..={last}; bridge FIFO {depth}, int_raw 0x{brg_int:x}",
        cfg.burst_words,
        cfg.block_bursts,
        cfg.burst_words * cfg.block_bursts * 8,
        n,
        written * LINE
    );
    for &(t, st, status, llp, dar) in &events[..n] {
        log::info!(
            "  t {t} us: int 0x{st:08x}, completed {} items ({} B), llp 0x{llp:08x}, dar 0x{dar:08x} (buf + {})",
            status & 0x3f_ffff,
            (status & 0x3f_ffff) * 8,
            dar.wrapping_sub(buf as u32)
        );
    }
    Ok(())
}

fn heapless_events() -> [(u32, u32, u32, u32, u32); 8] {
    [(0, 0, 0, 0, 0); 8]
}

/// Probe 2: circular link list of `slots` slices of `slot_bytes` each, carved from `buf`, for
/// 50 ms; logs every block-done event.
pub fn ring(sensor: &mut Sensor, cfg: &CsiConfig, buf: *mut u8, slots: usize, slot_bytes: usize) -> Result<(), alloc::string::String> {
    const N: usize = 96;
    let len = slots * slot_bytes;
    fill(buf, len);
    let ptrs: [*mut u8; camera::RING_MAX] = core::array::from_fn(|i| unsafe { buf.add(i * slot_bytes) });
    camera::csi_init(cfg)?;
    camera::dma_ring(&ptrs[..slots], slot_bytes, cfg.burst_words);
    camera::csi_start();
    let t0 = us();
    sensor.stream(true)?;
    let mut ev = [(0u32, 0u32, 0u32, 0u32, 0u32); N];
    let mut n = 0;
    let mut total_blocks = 0;
    let mut other = 0u32;
    while us().wrapping_sub(t0) < 50_000 {
        let st = camera::dma_status();
        if st == 0 {
            continue;
        }
        let (_, llp, _) = camera::dma_debug();
        let e = camera::dma_isr();
        total_blocks += e.blocks;
        if e.status & !(camera::CH_EVENT_BLOCK_TFR_DONE) != 0 {
            other |= e.status;
        }
        if n < N {
            let (ctl_hi, lli_status) = camera::lli_debug(0);
            ev[n] = (us().wrapping_sub(t0), e.status, e.blocks, llp, ctl_hi ^ lli_status.rotate_left(16));
            n += 1;
        }
    }
    sensor.stream(false)?;
    camera::csi_stop();
    wait_ms(20);
    log::info!(
        "PROBE ring: {slots} slots of {slot_bytes} B, burst {} words, block {} bursts: {total_blocks} blocks in 50 ms, \
         {n} events logged, other status bits seen 0x{other:08x}",
        cfg.burst_words,
        cfg.block_bursts
    );
    let mut prev = 0;
    for &(t, st, blocks, llp, x) in &ev[..n] {
        log::info!(
            "  t {t:6} us (+{:5}): int 0x{st:08x}, blocks {blocks}, llp 0x{llp:08x} (item {}), item0 x 0x{x:08x}",
            t.wrapping_sub(prev),
            (llp & !63).wrapping_sub(camera::lli_base()) / 64
        );
        prev = t;
    }
    for s in 0..slots {
        let (written, first, last) = scan(unsafe { buf.add(s * slot_bytes) }, slot_bytes);
        log::info!("  slot {s}: {written} of {} lines written ({first}..={last})", slot_bytes / LINE);
    }
    Ok(())
}
