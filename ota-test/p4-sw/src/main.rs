//! ESP32-P4 (rev v1.3) firmware: the protocol (`proto::p4`) on UART0 at [proto::P4_BAUD].
//!
//! UART0 (TX = GPIO37, RX = GPIO38) is the UART of the boot ROM and the bootloader: on this
//! board it goes to the CH343 USB adapter, in the final system to the C3's UART1. Their boot
//! output (115200 baud) comes out before the app switches the baud rate; the receivers drop it
//! as undecodable frames.
//!
//! - OTA of the P4 (`ToP4::Ota`), commands, and one notification per second.
//! - Rev < v3 silicon: see ../../plain-esp32-hal/README.md (patched esp-hal crates, memory map,
//!   bootloader, no esp-println).
#![no_std]
#![no_main]

use core::fmt::Write as _;

use embassy_executor::Spawner;
use embassy_sync::{blocking_mutex::raw::CriticalSectionRawMutex, mutex::Mutex};
use embassy_time::{Duration, Ticker, Timer};
use embedded_io_async::{Read, Write};
use esp_hal::{
    clock::{ll::*, ClockConfig},
    timer::timg::TimerGroup,
    uart::{self, RxConfig, Uart, UartTx},
    Async,
};
use esp_storage::FlashStorage;
use fw_ota::{Action, Ota, StrBuf};
use proto::{
    frame::{self, FrameReader},
    p4::{Command, FromP4, ToP4},
    MAX_FRAME,
};
use static_cell::StaticCell;

esp_bootloader_esp_idf::esp_app_desc!();

/// Build tag shown in notifications: `FW_TAG=v2 cargo build --release` tells two builds apart
/// after an OTA update.
const FW_TAG: &str = match option_env!("FW_TAG") {
    Some(t) => t,
    None => "dev",
};

/// Seconds of normal operation before a freshly installed update is confirmed (marked valid). A
/// crash or reset before then makes the bootloader go back to the previous firmware.
const CONFIRM_AFTER_S: u32 = 3;

/// RX FIFO level (of 128 bytes) that wakes the reader: at 4 Mbaud a byte takes 2.5 us, so 32
/// leaves ~240 us for the executor to get to the reader before the FIFO overflows.
const RX_FIFO_THRESHOLD: u16 = 32;

type LinkTx = Mutex<CriticalSectionRawMutex, UartTx<'static, Async>>;
type SharedOta = Mutex<CriticalSectionRawMutex, Ota<'static>>;

async fn send(tx: &LinkTx, msg: &FromP4<'_>, buf: &mut [u8]) {
    let Ok(bytes) = frame::encode(msg, buf) else {
        return;
    };
    let mut tx = tx.lock().await;
    let _ = Write::write_all(&mut *tx, bytes).await;
    let _ = Write::flush(&mut *tx).await;
}

async fn notify(tx: &LinkTx, text: &str) {
    let mut buf = [0u8; 256];
    send(tx, &FromP4::Notification(text), &mut buf).await;
}

/// 360 MHz CPU (as in ../../no-hardware-binning).
fn clock_config_360() -> ClockConfig {
    ClockConfig {
        cpu_root_clk: Some(CpuRootClkConfig::Cpll),
        cpll_clk: Some(CpllClkConfig::_360),
        mpll_clk: None,
        cpu_clk: Some(CpuClkConfig::new(0)),
        mem_clk: Some(MemClkConfig::new(1)),
        sys_clk: Some(SysClkConfig::new(0)),
        apb_clk: Some(ApbClkConfig::new(1)),
        iomux_function_clock: Some(IomuxFunctionClockConfig::new(
            IomuxFunctionClockSource::PllF80m,
            0,
        )),
        lp_fast_clk: Some(LpFastClkConfig::RcFast),
        lp_slow_clk: Some(LpSlowClkConfig::RcSlow),
        timg_calibration_clock: None,
    }
}

#[esp_rtos::main]
async fn main(spawner: Spawner) {
    let p = esp_hal::init(esp_hal::Config::default().with_cpu_clock(clock_config_360()));
    let timg0 = TimerGroup::new(p.TIMG0);
    esp_rtos::start(timg0.timer0, p.FROM_CPU_INTR0);

    let uart_config = uart::Config::default()
        .with_baudrate(proto::P4_BAUD)
        .with_rx(RxConfig::default().with_fifo_full_threshold(RX_FIFO_THRESHOLD));
    let (rx, tx) = Uart::new(p.UART0, uart_config)
        .expect("UART0 config")
        .with_tx(p.GPIO37)
        .with_rx(p.GPIO38)
        .into_async()
        .split();
    static TX: StaticCell<LinkTx> = StaticCell::new();
    let tx: &'static LinkTx = TX.init(Mutex::new(tx));

    static OTA: StaticCell<SharedOta> = StaticCell::new();
    let ota: &'static SharedOta = OTA.init(Mutex::new(Ota::new(
        FlashStorage::new(p.FLASH),
        proto::image::CHIP_ID_ESP32P4,
    )));

    {
        let mut s = StrBuf::<160>::new();
        let _ = write!(s, "p4 {FW_TAG}: started, ");
        ota.lock().await.describe(&mut s);
        notify(tx, s.as_str()).await;
    }

    spawner.spawn(ticker(tx, ota).expect("ticker task"));
    link_loop(rx, tx, ota).await;
}

/// One notification per second with a counter; confirms a new firmware after a few seconds.
#[embassy_executor::task]
async fn ticker(tx: &'static LinkTx, ota: &'static SharedOta) {
    let mut ticker = Ticker::every(Duration::from_secs(1));
    let mut count: u32 = 0;
    loop {
        ticker.next().await;
        count += 1;
        let mut s = StrBuf::<96>::new();
        let _ = write!(s, "p4 {FW_TAG}: tick {count}");
        notify(tx, s.as_str()).await;

        if count == CONFIRM_AFTER_S {
            let mut s = StrBuf::<96>::new();
            match ota.lock().await.confirm_boot() {
                Ok((state, true)) => {
                    let _ = write!(s, "p4: update confirmed (state was {state:?})");
                }
                Ok((state, false)) => {
                    let _ = write!(s, "p4: nothing to confirm (state {state:?})");
                }
                Err(e) => {
                    let _ = write!(s, "p4: boot confirmation failed: {e}");
                }
            }
            notify(tx, s.as_str()).await;
        }
    }
}

/// Requests from the host (or the C3).
async fn link_loop<R: Read>(mut rx: R, tx: &'static LinkTx, ota: &'static SharedOta) -> ! {
    let mut reader = FrameReader::<MAX_FRAME>::new();
    let mut chunk = [0u8; 512];
    let mut out = [0u8; 256];
    loop {
        let n = match rx.read(&mut chunk).await {
            Ok(n) => n,
            Err(_) => {
                notify(tx, "p4: UART receive error").await;
                continue;
            }
        };
        for &b in &chunk[..n] {
            let Some(f) = reader.push(b) else { continue };
            match frame::decode::<ToP4>(f) {
                Ok(ToP4::Ota(req)) => {
                    let (reply, action) = ota.lock().await.handle(&req);
                    send(tx, &FromP4::Ota(reply), &mut out).await;
                    if action == Action::Restart {
                        Timer::after(Duration::from_millis(50)).await;
                        esp_hal::system::software_reset();
                    }
                }
                Ok(ToP4::Command(Command::Ping)) => notify(tx, "p4: pong").await,
                Ok(ToP4::Command(Command::Info)) => {
                    let mut s = StrBuf::<160>::new();
                    let _ = write!(s, "p4 {FW_TAG} (proto {}): ", env!("CARGO_PKG_VERSION"));
                    ota.lock().await.describe(&mut s);
                    notify(tx, s.as_str()).await;
                }
                Err(_) => notify(tx, "p4: undecodable frame").await,
            }
        }
        if reader.take_overflow() {
            notify(tx, "p4: frame too long, dropped").await;
        }
    }
}

unsafe extern "C" {
    /// ROM: blocking write of one byte to UART0 (esp-println hangs on rev < v3, see
    /// ../../plain-esp32-hal/README.md).
    fn uart_tx_one_char(c: u8) -> i32;
}

struct RomUart;

impl core::fmt::Write for RomUart {
    fn write_str(&mut self, s: &str) -> core::fmt::Result {
        for b in s.bytes() {
            unsafe { uart_tx_one_char(b) };
        }
        Ok(())
    }
}

#[panic_handler]
fn panic(info: &core::panic::PanicInfo) -> ! {
    // Plain text on the link: receivers show what is not a frame. The leading NUL ends any
    // frame in progress.
    let _ = write!(RomUart, "\0\r\np4 PANIC: {info}\r\n\0");
    let start = esp_hal::time::Instant::now();
    while start.elapsed() < esp_hal::time::Duration::from_secs(2) {}
    esp_hal::system::software_reset()
}
