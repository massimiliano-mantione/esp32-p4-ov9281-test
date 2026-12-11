//! Spike: Embassy (esp-rtos 0.4) on both cores of the ESP32-P4 rev v1.3, the second core as the
//! "camera core".
//!
//! - Core 0: `esp_rtos::main`, receives one message per "frame" from core 1 through an
//!   `embassy_sync` channel, measures the cross-core latency, reports every second. At report 5
//!   it stops the slice timer once, to test the stall watchdog on core 1.
//! - Core 1: started with `esp_rtos::start_second_core`; PIE enabled; its own executor; a TIMG1
//!   periodic interrupt bound on core 1 every 146 us stands in for the DMA's per-slice interrupt
//!   (16 binned rows at 9.1 us). The camera task waits for each tick (with a 50 ms timeout, the
//!   stall watchdog), measures the wake latency, checks that the 8 PIE q registers loaded before
//!   the await are intact, and does ~100 us of busy work with q registers loaded across it (so
//!   interrupts and the scheduler's tick hit it). Every 25 ticks it sends a message to core 0.
//!
//! Needs the `SoftwareInterrupt::raise` fix in patches/esp-hal-1.2.3.patch (README.md section
//! 2): without it, any wake of a task on the other core froze both cores.
//! The channel latency includes the time the receiving task spends printing the 115200-baud
//! report (blocking), hence maxima of ~2 ms.

#![no_std]
#![no_main]

#[path = "../console.rs"]
mod console;

use core::cell::RefCell;
use core::future::poll_fn;
use core::sync::atomic::{AtomicU32, Ordering::SeqCst};
use core::task::Poll;

use critical_section::Mutex;
use embassy_executor::Spawner;
use embassy_futures::select::{Either, select};
use embassy_sync::{blocking_mutex::raw::CriticalSectionRawMutex, channel::Channel, waitqueue::AtomicWaker};
use embassy_time::{Duration as EDuration, Timer};
use esp_hal::{
    Blocking,
    clock::{ClockConfig, ll::*},
    handler,
    interrupt::Priority,
    system::Stack,
    time::{Duration, Instant},
    timer::{PeriodicTimer, timg::TimerGroup},
};
use esp_rtos::embassy::Executor;
use static_cell::StaticCell;

esp_bootloader_esp_idf::esp_app_desc!();

unsafe extern "C" {
    fn pie_load_all(src: *const u8);
    fn pie_store_all(dst: *mut u8);
}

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

const TICK_US: u64 = 146;
const TICKS_PER_FRAME: u32 = 25;
const BUSY_US: u64 = 100;

fn now_us() -> u32 {
    Instant::now().duration_since_epoch().as_micros() as u32
}

// ---- tick interrupt (core 1) ---------------------------------------------------------------

static TIMER: Mutex<RefCell<Option<PeriodicTimer<'static, Blocking>>>> = Mutex::new(RefCell::new(None));
static TICKS: AtomicU32 = AtomicU32::new(0);
static TICK_AT: AtomicU32 = AtomicU32::new(0);
static TICK_CORE: AtomicU32 = AtomicU32::new(9);
static WAKER: AtomicWaker = AtomicWaker::new();

#[handler(priority = Priority::Priority2)]
fn on_tick() {
    // No critical section in the handler: clear TIMG1 T0's interrupt directly.
    let tg = esp_hal::peripherals::TIMG1::regs();
    tg.int_clr().write(|w| w.t0().clear_bit_by_one());
    // The alarm disarms itself when it fires (esp-hal's clear_interrupt re-arms it too).
    tg.t(0).config().modify(|_, w| w.alarm_en().set_bit());
    TICK_AT.store(now_us(), SeqCst);
    TICK_CORE.store(esp_hal::system::Cpu::current() as u32, SeqCst);
    TICKS.fetch_add(1, SeqCst);
    WAKER.wake();
}

fn start_ticks() {
    critical_section::with(|cs| {
        if let Some(t) = TIMER.borrow_ref_mut(cs).as_mut() {
            let _ = t.start(Duration::from_micros(TICK_US));
        }
    });
}

fn stop_ticks() {
    critical_section::with(|cs| {
        if let Some(t) = TIMER.borrow_ref_mut(cs).as_mut() {
            let _ = t.cancel();
        }
    });
}

// ---- core 1 -> core 0 ----------------------------------------------------------------------

#[derive(Clone, Copy, Default)]
struct FrameMsg {
    frame: u32,
    sent_at: u32,
    core: u32,
    tick_core: u32,
    wake_avg: u32,
    wake_max: u32,
    missed: u32,
    pie_errors: u32,
    pie_checks: u32,
    timeouts: u32,
    channel_full: u32,
}

static FRAMES: Channel<CriticalSectionRawMutex, FrameMsg, 8> = Channel::new();

#[repr(C, align(16))]
struct Q8([u8; 128]);

fn fill(q: &mut Q8, seed: u32) {
    for (i, b) in q.0.iter_mut().enumerate() {
        *b = (seed.wrapping_mul(2_654_435_761).wrapping_add(i as u32 * 97) >> 7) as u8;
    }
}

#[embassy_executor::task]
async fn camera_task() {
    let mut want = Q8([0; 128]);
    let mut got = Q8([0; 128]);
    let mut seen = TICKS.load(SeqCst);
    let mut msg = FrameMsg::default();
    let (mut wake_sum, mut wake_n) = (0u64, 0u32);
    let mut in_frame = 0u32;
    let mut loaded: Option<u32> = None;

    loop {
        // Wait for the next tick, or give up after 50 ms (the stall watchdog).
        let wait = poll_fn(|cx| {
            WAKER.register(cx.waker());
            let t = TICKS.load(SeqCst);
            if t != seen { Poll::Ready(t) } else { Poll::Pending }
        });
        let n = match select(wait, Timer::after(EDuration::from_millis(50))).await {
            Either::First(n) => n,
            Either::Second(()) => {
                msg.timeouts += 1;
                start_ticks();
                continue;
            }
        };
        let wake = now_us().wrapping_sub(TICK_AT.load(SeqCst));

        // q registers loaded before the await must be intact.
        if let Some(seed) = loaded {
            unsafe { pie_store_all(got.0.as_mut_ptr()) };
            fill(&mut want, seed);
            msg.pie_checks += 1;
            if got.0 != want.0 {
                msg.pie_errors += 1;
            }
        }

        if n.wrapping_sub(seen) > 1 {
            msg.missed += n.wrapping_sub(seen) - 1;
        }
        seen = n;
        wake_sum += wake as u64;
        wake_n += 1;
        msg.wake_max = msg.wake_max.max(wake);

        // Busy work with the q registers live across it (interrupts may hit it).
        fill(&mut want, n);
        unsafe { pie_load_all(want.0.as_ptr()) };
        let t0 = Instant::now();
        while t0.elapsed() < Duration::from_micros(BUSY_US) {
            core::hint::spin_loop();
        }
        unsafe { pie_store_all(got.0.as_mut_ptr()) };
        msg.pie_checks += 1;
        if got.0 != want.0 {
            msg.pie_errors += 1;
        }
        // Load a fresh pattern to be checked after the next await.
        let seed = n ^ 0x5A5A_5A5A;
        fill(&mut want, seed);
        unsafe { pie_load_all(want.0.as_ptr()) };
        loaded = Some(seed);

        in_frame += 1;
        if in_frame == TICKS_PER_FRAME {
            in_frame = 0;
            msg.frame += 1;
            msg.wake_avg = (wake_sum / wake_n.max(1) as u64) as u32;
            msg.core = esp_hal::system::Cpu::current() as u32;
            msg.tick_core = TICK_CORE.load(SeqCst);
            msg.sent_at = now_us();
            if FRAMES.try_send(msg).is_err() {
                msg.channel_full += 1;
            }
            (wake_sum, wake_n) = (0, 0);
            msg.wake_max = 0;
        }
    }
}

// ---- core 0 --------------------------------------------------------------------------------

#[esp_rtos::main]
async fn main(_spawner: Spawner) {
    console::init_logger(log::LevelFilter::Info);
    let p = esp_hal::init(esp_hal::Config::default().with_cpu_clock(clock_config_360()));
    println!(
        "spike_embassy: ESP32-P4 rev {:?}, CPU {} MHz",
        esp_hal::efuse::chip_revision(),
        esp_hal::clock::cpu_clock().as_mhz()
    );
    let timg0 = TimerGroup::new(p.TIMG0);
    esp_rtos::start(timg0.timer0, p.FROM_CPU_INTR0);
    let timg1 = TimerGroup::new(p.TIMG1);
    let tick_timer = timg1.timer0;

    static mut CORE1_STACK: Stack<16384> = Stack::new();
    let stack = unsafe { &mut *(&raw mut CORE1_STACK) };
    esp_rtos::start_second_core(p.CPU_CTRL, p.FROM_CPU_INTR1, stack, move || {
        // PIE on for this core (CSR 0x7F2).
        unsafe { core::arch::asm!("csrwi 0x7f2, 1") };
        let mut t = PeriodicTimer::new(tick_timer);
        // Bound from core 1: the interrupt is routed to core 1.
        t.set_interrupt_handler(on_tick);
        t.listen();
        critical_section::with(|cs| TIMER.borrow_ref_mut(cs).replace(t));
        start_ticks();
        static EXECUTOR: StaticCell<Executor> = StaticCell::new();
        EXECUTOR.init(Executor::new()).run(|spawner| {
            spawner.spawn(camera_task().expect("camera task"));
        });
    });

    let mut report = 0u32;
    let mut next = Instant::now() + Duration::from_secs(1);
    let (mut frames, mut lat_sum, mut lat_max) = (0u32, 0u64, 0u32);
    let mut last = FrameMsg::default();
    loop {
        let m = match select(FRAMES.receive(), Timer::after(EDuration::from_secs(1))).await {
            Either::First(m) => m,
            Either::Second(()) => {
                println!("core 0: no message for 1 s, ticks {}", TICKS.load(SeqCst));
                continue;
            }
        };
        let lat = now_us().wrapping_sub(m.sent_at);
        frames += 1;
        lat_sum += lat as u64;
        lat_max = lat_max.max(lat);
        last = FrameMsg { wake_max: last.wake_max.max(m.wake_max), ..m };
        if Instant::now() >= next {
            next += Duration::from_secs(1);
            report += 1;
            println!(
                "report {report}: {frames} frames, channel latency avg {} max {lat_max} us | camera task on core {}, \
                 tick irq on core {}, wake avg {} max {} us, missed ticks {}, PIE checks {} errors {}, \
                 timeouts {}, channel full {}",
                lat_sum / frames.max(1) as u64,
                last.core,
                last.tick_core,
                last.wake_avg,
                last.wake_max,
                last.missed,
                last.pie_checks,
                last.pie_errors,
                last.timeouts,
                last.channel_full
            );
            (frames, lat_sum, lat_max) = (0, 0, 0);
            last.wake_max = 0;
            if report == 5 {
                println!("stopping the tick timer once (stall watchdog test)");
                stop_ticks();
            }
            if report == 12 {
                println!("spike_embassy done");
            }
        }
    }
}
