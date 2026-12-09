//! Spike: a peripheral interrupt (TIMG1 T0, periodic) handled on core 1, with plain esp-hal
//! (no esp-rtos). Core 0 prints the counters every second without the console lock.

#![no_std]
#![no_main]

#[path = "../console.rs"]
mod console;

use core::fmt::Write;
use core::sync::atomic::{AtomicU32, Ordering::SeqCst};

use esp_hal::{
    Blocking,
    clock::{ClockConfig, ll::*},
    handler,
    interrupt::Priority,
    main,
    system::{CpuControl, Stack},
    time::{Duration, Instant},
    timer::{PeriodicTimer, timg::TimerGroup},
};

esp_bootloader_esp_idf::esp_app_desc!();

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

static HITS: AtomicU32 = AtomicU32::new(0);
static LOOPS: AtomicU32 = AtomicU32::new(0);
static STAGE: AtomicU32 = AtomicU32::new(0);

#[handler(priority = Priority::Priority2)]
fn on_tick() {
    HITS.fetch_add(1, SeqCst);
    let tg = esp_hal::peripherals::TIMG1::regs();
    tg.int_clr().write(|w| w.t0().clear_bit_by_one());
    // The alarm disarms itself when it fires (esp-hal's clear_interrupt re-arms it too).
    tg.t(0).config().modify(|_, w| w.alarm_en().set_bit());
}

#[main]
fn main() -> ! {
    console::init_logger(log::LevelFilter::Info);
    let p = esp_hal::init(esp_hal::Config::default().with_cpu_clock(clock_config_360()));
    let _ = writeln!(console::Console, "spike_core1_irq: rev {:?}", esp_hal::efuse::chip_revision());
    let timg1 = TimerGroup::new(p.TIMG1);
    let tick_timer = timg1.timer0;

    static mut CORE1_STACK: Stack<16384> = Stack::new();
    let stack = unsafe { &mut *(&raw mut CORE1_STACK) };
    let mut cpu_control = CpuControl::new(p.CPU_CTRL);
    let _guard = cpu_control
        .start_app_core(stack, move || {
            STAGE.store(1, SeqCst);
            let mut t: PeriodicTimer<'static, Blocking> = PeriodicTimer::new(tick_timer);
            t.set_interrupt_handler(on_tick);
            t.listen();
            STAGE.store(2, SeqCst);
            let _ = t.start(Duration::from_micros(146));
            STAGE.store(3, SeqCst);
            loop {
                LOOPS.fetch_add(1, SeqCst);
            }
        })
        .unwrap();

    let mut next = Instant::now();
    for _ in 0..8 {
        next += Duration::from_secs(1);
        while Instant::now() < next {}
        let _ = writeln!(
            console::Console,
            "core 0: core 1 stage {} loops {} irq hits {}",
            STAGE.load(SeqCst),
            LOOPS.load(SeqCst),
            HITS.load(SeqCst)
        );
    }
    let _ = writeln!(console::Console, "spike_core1_irq done");
    loop {}
}
