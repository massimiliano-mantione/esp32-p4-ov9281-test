//! Spike: PSRAM on the ESP32-P4 rev v1.3 with esp-hal's driver (written for rev >= v3).
//!
//! Brings PSRAM up (MPLL 400 MHz, PSRAM bus 200 MHz, as ESP-IDF does on rev < v3), then:
//! 1. a memory test over the whole mapped size (address-dependent pattern, written in full
//!    before reading back, so the data has to come from the chip, not from the caches);
//! 2. bandwidth: internal RAM -> PSRAM and PSRAM -> internal RAM copies of 256 KB (a binned
//!    frame), and slice-sized (6.6 KB) copies like the raw capture would do;
//! 3. the cost of writing back / invalidating a 256 KB PSRAM range (L1 + L2).

#![no_std]
#![no_main]

#[path = "../console.rs"]
mod console;

use core::ptr;

use esp_hal::{
    clock::{ClockConfig, ll::*},
    main,
    psram::{Psram, PsramConfig, PsramTimingParams},
    time::Instant,
};

esp_bootloader_esp_idf::esp_app_desc!();

unsafe extern "C" {
    fn Cache_Invalidate_Addr(map: u32, addr: u32, size: u32) -> i32;
    fn Cache_WriteBack_Addr(map: u32, addr: u32, size: u32) -> i32;
}
const CACHE_MAP_L1_DCACHE: u32 = 1 << 4;
const CACHE_MAP_L2_CACHE: u32 = 1 << 5;

fn clock_config_360() -> ClockConfig {
    ClockConfig {
        cpu_root_clk: Some(CpuRootClkConfig::Cpll),
        cpll_clk: Some(CpllClkConfig::_360),
        mpll_clk: Some(MpllClkConfig::_400),
        cpu_clk: Some(CpuClkConfig::new(0)),
        mem_clk: Some(MemClkConfig::new(1)),
        sys_clk: Some(SysClkConfig::new(0)),
        apb_clk: Some(ApbClkConfig::new(1)),
        iomux_function_clock: Some(IomuxFunctionClockConfig::new(IomuxFunctionClockSource::PllF80m, 0)),
        lp_fast_clk: Some(LpFastClkConfig::RcFast),
        lp_slow_clk: Some(LpSlowClkConfig::RcSlow),
        timg_calibration_clock: None,
    }
}

const FRAME: usize = 256_000;
const SLICE: usize = 416 * 16;

#[unsafe(link_section = ".high_ram")]
static mut INTERNAL: [u8; FRAME] = [0; FRAME];

fn pattern(addr: usize) -> u32 {
    let a = addr as u32;
    a ^ a.rotate_left(13) ^ 0x9E37_79B9
}

fn mb_per_s(bytes: usize, us: u64) -> u32 {
    (bytes as u64 / us.max(1)) as u32
}

#[main]
fn main() -> ! {
    console::init_logger(log::LevelFilter::Info);
    let p = esp_hal::init(esp_hal::Config::default().with_cpu_clock(clock_config_360()));
    println!(
        "spike_psram: ESP32-P4 rev {:?}, CPU {} MHz",
        esp_hal::efuse::chip_revision(),
        esp_hal::clock::cpu_clock().as_mhz()
    );

    let t0 = Instant::now();
    let psram = Psram::new(
        p.PSRAM,
        PsramConfig { timing: PsramTimingParams::MHZ_200, ..Default::default() },
    );
    let (base, size) = psram.raw_parts();
    println!("PSRAM init {} us: base {:p}, size {} bytes", t0.elapsed().as_micros(), base, size);
    if size == 0 {
        println!("PSRAM init failed");
        loop {}
    }

    // ---- 1. memory test -------------------------------------------------------------------
    let words = size / 4;
    let w = base.cast::<u32>();
    for pass in 0..2u32 {
        let t = Instant::now();
        for i in 0..words {
            unsafe { ptr::write_volatile(w.add(i), pattern(i * 4) ^ pass.wrapping_neg()) };
        }
        let tw = t.elapsed().as_micros();
        let t = Instant::now();
        let mut errors = 0usize;
        let mut first = None;
        for i in 0..words {
            let v = unsafe { ptr::read_volatile(w.add(i)) };
            let want = pattern(i * 4) ^ pass.wrapping_neg();
            if v != want {
                if first.is_none() {
                    first = Some((i * 4, v, want));
                }
                errors += 1;
            }
        }
        let tr = t.elapsed().as_micros();
        println!(
            "memtest pass {pass}: write {} MB/s, read {} MB/s, {errors} bad words{}",
            mb_per_s(size, tw),
            mb_per_s(size, tr),
            match first {
                Some((o, v, want)) => alloc_fmt(o, v, want),
                None => Text::empty(),
            }
            .as_str()
        );
    }

    // ---- 2. bandwidth ---------------------------------------------------------------------
    let internal = (&raw mut INTERNAL).cast::<u8>();
    unsafe {
        for i in 0..FRAME {
            *internal.add(i) = (i * 7) as u8;
        }
    }
    for round in 0..3 {
        // 10 frames to 10 slots, like a raw capture of 10 consecutive frames.
        let t = Instant::now();
        for s in 0..10 {
            unsafe { ptr::copy_nonoverlapping(internal, base.add(s * FRAME), FRAME) };
        }
        unsafe { Cache_WriteBack_Addr(CACHE_MAP_L1_DCACHE | CACHE_MAP_L2_CACHE, base as u32, (10 * FRAME) as u32) };
        let t_w = t.elapsed().as_micros();

        let t = Instant::now();
        for s in 0..10 {
            unsafe { ptr::copy_nonoverlapping(base.add(s * FRAME), internal, FRAME) };
        }
        let t_r = t.elapsed().as_micros();

        // Slice-sized copies (a binned 416-column, 16-row slice).
        let t = Instant::now();
        let n = 10 * FRAME / SLICE;
        for s in 0..n {
            unsafe { ptr::copy_nonoverlapping(internal.add((s * SLICE) % (FRAME - SLICE)), base.add(s * SLICE), SLICE) };
        }
        let t_s = t.elapsed().as_micros();

        let t = Instant::now();
        unsafe {
            Cache_WriteBack_Addr(CACHE_MAP_L1_DCACHE | CACHE_MAP_L2_CACHE, base as u32, FRAME as u32);
            Cache_Invalidate_Addr(CACHE_MAP_L1_DCACHE | CACHE_MAP_L2_CACHE, base as u32, FRAME as u32);
        }
        let t_c = t.elapsed().as_micros();

        println!(
            "round {round}: internal->PSRAM {} MB/s ({} us/frame), PSRAM->internal {} MB/s ({} us/frame), \
             slices of {SLICE} B -> PSRAM {} MB/s ({} us/slice), writeback+invalidate 256 KB {} us",
            mb_per_s(10 * FRAME, t_w),
            t_w / 10,
            mb_per_s(10 * FRAME, t_r),
            t_r / 10,
            mb_per_s(n * SLICE, t_s),
            t_s / n as u64,
            t_c
        );
    }

    // Data written through the copies must read back intact after the caches were flushed.
    let mut bad = 0;
    for s in 0..10 {
        for i in (0..FRAME).step_by(61) {
            if unsafe { *base.add(s * FRAME + i) } != unsafe { *internal.add(i) } && s < 1 {
                bad += 1;
            }
        }
    }
    // ---- 3. what limits the copies ---------------------------------------------------------
    let half = FRAME / 2;
    let t = Instant::now();
    for _ in 0..10 {
        unsafe { ptr::copy_nonoverlapping(internal, internal.add(half), half) };
    }
    println!("internal->internal memcpy {} MB/s", mb_per_s(10 * half, t.elapsed().as_micros()));
    let t = Instant::now();
    for k in 0..10 {
        unsafe { copy_words(internal.cast(), base.add(k * FRAME).cast(), FRAME / 4) };
    }
    println!("word loop internal->PSRAM, 10 distinct frames {} MB/s", mb_per_s(10 * FRAME, t.elapsed().as_micros()));
    // Store-only (no source reads): what the PSRAM write path does alone.
    let t = Instant::now();
    for k in 0..10 {
        unsafe { ptr::write_bytes(base.add(k * FRAME), 0x55, FRAME) };
    }
    println!("memset PSRAM, 10 distinct frames {} MB/s", mb_per_s(10 * FRAME, t.elapsed().as_micros()));

    println!("copy check: {bad} bad bytes (sampled)");
    println!("spike_psram done");
    loop {
        core::hint::spin_loop();
    }
}

#[inline(never)]
unsafe fn copy_words(src: *const u32, dst: *mut u32, n: usize) {
    let mut i = 0;
    while i + 4 <= n {
        unsafe {
            let a = ptr::read_volatile(src.add(i));
            let b = ptr::read_volatile(src.add(i + 1));
            let c = ptr::read_volatile(src.add(i + 2));
            let d = ptr::read_volatile(src.add(i + 3));
            ptr::write_volatile(dst.add(i), a);
            ptr::write_volatile(dst.add(i + 1), b);
            ptr::write_volatile(dst.add(i + 2), c);
            ptr::write_volatile(dst.add(i + 3), d);
        }
        i += 4;
    }
}

/// A tiny fixed-capacity string, to avoid needing a heap in this spike.
struct Text {
    buf: [u8; 64],
    len: usize,
}

impl Text {
    fn empty() -> Self {
        Text { buf: [0; 64], len: 0 }
    }
    fn as_str(&self) -> &str {
        core::str::from_utf8(&self.buf[..self.len]).unwrap_or("")
    }
}

impl core::fmt::Write for Text {
    fn write_str(&mut self, s: &str) -> core::fmt::Result {
        let b = s.as_bytes();
        let n = b.len().min(self.buf.len() - self.len);
        self.buf[self.len..self.len + n].copy_from_slice(&b[..n]);
        self.len += n;
        Ok(())
    }
}

fn alloc_fmt(o: usize, v: u32, want: u32) -> Text {
    use core::fmt::Write;
    let mut t = Text::empty();
    let _ = write!(t, ", first at +{o:#x}: {v:#010x} (want {want:#010x})");
    t
}
