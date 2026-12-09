//! ESP32-C3 firmware: the gateway between the host and the P4.
//!
//! - Host link: the C3's USB-Serial-JTAG (later also TCP over WiFi and a NUS-like BLE service:
//!   [host_loop] works on any `embedded-io-async` byte stream).
//! - P4 link: UART1 at [proto::P4_BAUD], TX = GPIO5 (to the P4's RX), RX = GPIO4 (from the P4's
//!   TX). Frames from the host wrapped in `ToC3::P4` go out on it; frames received on it come
//!   back to the host wrapped in `FromC3::P4`. Text that is not a frame (the P4's boot ROM and
//!   bootloader output, panics) is relayed as `FromP4::Notification`.
//! - OTA of the C3 itself (`ToC3::Ota`), commands, and one notification per second.
//!
//! All frames are COBS-delimited postcard messages (see the `proto` crate).
#![no_std]
#![no_main]

use core::fmt::Write as _;

use embassy_executor::Spawner;
use embassy_sync::{blocking_mutex::raw::CriticalSectionRawMutex, mutex::Mutex};
use embassy_time::{with_timeout, Duration, Ticker, Timer};
use embedded_io_async::{Read, Write};
use esp_hal::{
    clock::CpuClock,
    timer::timg::TimerGroup,
    uart::{self, RxConfig, Uart, UartRx, UartTx},
    usb::usb_serial_jtag::{UsbSerialJtag, UsbSerialJtagTx},
    Async,
};
use esp_storage::FlashStorage;
use fw_ota::{Action, Ota, StrBuf};
use proto::{
    c3::{Command, FromC3, ToC3},
    frame::{self, FrameReader},
    p4::FromP4,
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

/// Frames sent to a host that does not read (USB connected but no program has the port open)
/// stall in the USB FIFO: give up on a frame after this long.
const HOST_WRITE_TIMEOUT: Duration = Duration::from_millis(250);

type HostTx = Mutex<CriticalSectionRawMutex, UsbSerialJtagTx<'static, Async>>;
type SharedOta = Mutex<CriticalSectionRawMutex, Ota<'static>>;

/// Encodes `msg` into `buf` and sends it to the host (whole frames: the lock is held for the
/// whole write).
async fn send_host<W: Write>(
    tx: &Mutex<CriticalSectionRawMutex, W>,
    msg: &FromC3<'_>,
    buf: &mut [u8],
) {
    let Ok(bytes) = frame::encode(msg, buf) else {
        return;
    };
    let mut tx = tx.lock().await;
    let _ = with_timeout(HOST_WRITE_TIMEOUT, async {
        let _ = tx.write_all(bytes).await;
        let _ = tx.flush().await;
    })
    .await;
}

async fn notify<W: Write>(tx: &Mutex<CriticalSectionRawMutex, W>, text: &str) {
    let mut buf = [0u8; 256];
    send_host(tx, &FromC3::Notification(text), &mut buf).await;
}

#[esp_rtos::main]
async fn main(spawner: Spawner) {
    let p = esp_hal::init(esp_hal::Config::default().with_cpu_clock(CpuClock::max()));
    let timg0 = TimerGroup::new(p.TIMG0);
    esp_rtos::start(timg0.timer0, p.FROM_CPU_INTR0);

    let (host_rx, host_tx) = UsbSerialJtag::new(p.USB_DEVICE).into_async().split();
    static HOST_TX: StaticCell<HostTx> = StaticCell::new();
    let host_tx: &'static HostTx = HOST_TX.init(Mutex::new(host_tx));

    // RX FIFO (128 bytes) level that wakes the reader: at 4 Mbaud a byte takes 2.5 us, so 32
    // leaves ~240 us for the executor to get to the reader.
    let uart_config = uart::Config::default()
        .with_baudrate(proto::P4_BAUD)
        .with_rx(RxConfig::default().with_fifo_full_threshold(32));
    let (p4_rx, p4_tx) = Uart::new(p.UART1, uart_config)
        .expect("UART1 config")
        .with_tx(p.GPIO5)
        .with_rx(p.GPIO4)
        .into_async()
        .split();

    static OTA: StaticCell<SharedOta> = StaticCell::new();
    let ota: &'static SharedOta = OTA.init(Mutex::new(Ota::new(
        FlashStorage::new(p.FLASH),
        proto::image::CHIP_ID_ESP32C3,
    )));

    {
        let mut s = StrBuf::<160>::new();
        let _ = write!(s, "c3 {FW_TAG}: started, ");
        ota.lock().await.describe(&mut s);
        notify(host_tx, s.as_str()).await;
    }

    spawner.spawn(ticker(host_tx, ota).expect("ticker task"));
    spawner.spawn(p4_link(p4_rx, host_tx).expect("p4 task"));
    host_loop(host_rx, host_tx, p4_tx, ota).await;
}

/// One notification per second with a counter; confirms a new firmware after a few seconds.
#[embassy_executor::task]
async fn ticker(host: &'static HostTx, ota: &'static SharedOta) {
    let mut ticker = Ticker::every(Duration::from_secs(1));
    let mut count: u32 = 0;
    loop {
        ticker.next().await;
        count += 1;
        let mut s = StrBuf::<96>::new();
        let _ = write!(s, "c3 {FW_TAG}: tick {count}");
        notify(host, s.as_str()).await;

        if count == CONFIRM_AFTER_S {
            let mut s = StrBuf::<96>::new();
            match ota.lock().await.confirm_boot() {
                Ok((state, true)) => {
                    let _ = write!(s, "c3: update confirmed (state was {state:?})");
                }
                Ok((state, false)) => {
                    let _ = write!(s, "c3: nothing to confirm (state {state:?})");
                }
                Err(e) => {
                    let _ = write!(s, "c3: boot confirmation failed: {e}");
                }
            }
            notify(host, s.as_str()).await;
        }
    }
}

/// Requests from the host: OTA and commands for the C3, everything for the P4 is re-encoded on
/// the UART. Generic over the byte stream, so the same loop can serve USB, TCP and BLE.
async fn host_loop<R: Read>(
    mut rx: R,
    host: &'static HostTx,
    mut p4_tx: UartTx<'static, Async>,
    ota: &'static SharedOta,
) -> ! {
    let mut reader = FrameReader::<MAX_FRAME>::new();
    let mut chunk = [0u8; 512];
    let mut out = [0u8; 256];
    let mut p4_buf = [0u8; MAX_FRAME];
    loop {
        let n = match rx.read(&mut chunk).await {
            Ok(n) => n,
            Err(_) => continue,
        };
        for &b in &chunk[..n] {
            let Some(f) = reader.push(b) else { continue };
            match frame::decode::<ToC3>(f) {
                Ok(ToC3::Ota(req)) => {
                    let (reply, action) = ota.lock().await.handle(&req);
                    send_host(host, &FromC3::Ota(reply), &mut out).await;
                    if action == Action::Restart {
                        Timer::after(Duration::from_millis(100)).await;
                        esp_hal::system::software_reset();
                    }
                }
                Ok(ToC3::Command(Command::Ping)) => notify(host, "c3: pong").await,
                Ok(ToC3::Command(Command::Info)) => {
                    let mut s = StrBuf::<160>::new();
                    let _ = write!(s, "c3 {FW_TAG} (proto {}): ", env!("CARGO_PKG_VERSION"));
                    ota.lock().await.describe(&mut s);
                    notify(host, s.as_str()).await;
                }
                Ok(ToC3::P4(msg)) => {
                    if let Ok(bytes) = frame::encode(&msg, &mut p4_buf) {
                        let _ = p4_tx.write_all(bytes).await;
                    }
                }
                Err(_) => notify(host, "c3: undecodable frame from host").await,
            }
        }
        if reader.take_overflow() {
            notify(host, "c3: frame from host too long, dropped").await;
        }
    }
}

/// Frames from the P4, relayed to the host.
#[embassy_executor::task]
async fn p4_link(mut rx: UartRx<'static, Async>, host: &'static HostTx) {
    let mut reader = FrameReader::<MAX_FRAME>::new();
    let mut scratch = [0u8; MAX_FRAME];
    let mut chunk = [0u8; 256];
    let mut out = [0u8; MAX_FRAME];
    loop {
        let n = match rx.read_async(&mut chunk).await {
            Ok(n) => n,
            Err(_) => {
                notify(host, "c3: P4 UART receive error").await;
                continue;
            }
        };
        for &b in &chunk[..n] {
            let Some(f) = reader.push(b) else { continue };
            // Decoding works in place: keep the raw bytes to relay them as text if they are not
            // a frame.
            let len = f.len();
            scratch[..len].copy_from_slice(f);
            match frame::decode::<FromP4>(&mut scratch[..len]) {
                Ok(msg) => send_host(host, &FromC3::P4(msg), &mut out).await,
                Err(_) => {
                    let text = match core::str::from_utf8(f) {
                        Ok(t) => t,
                        Err(e) => core::str::from_utf8(&f[..e.valid_up_to()]).unwrap_or(""),
                    };
                    let text = text.trim();
                    if !text.is_empty() {
                        send_host(host, &FromC3::P4(FromP4::Notification(text)), &mut out).await;
                    }
                }
            }
        }
        if reader.take_overflow() {
            notify(host, "c3: frame from P4 too long, dropped").await;
        }
    }
}

#[panic_handler]
fn panic(info: &core::panic::PanicInfo) -> ! {
    // Plain text on the USB serial: the uploader prints what is not a frame.
    esp_println::println!("\nc3 PANIC: {info}");
    let start = esp_hal::time::Instant::now();
    while start.elapsed() < esp_hal::time::Duration::from_secs(2) {}
    esp_hal::system::software_reset()
}
