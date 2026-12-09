//! ESP32-C3 firmware: the gateway between the host and the P4.
//!
//! - Host links ([links]): the C3's USB-Serial-JTAG, a TCP server on WiFi ([net]) and a BLE
//!   Nordic UART Service ([ble]). All three carry the same byte stream of frames and are served
//!   by the same [host_loop]. WiFi credentials and the BLE pin come from `secrets.rs` (not in
//!   git: see `secrets.rs.example`).
//! - Screen ([display]): 72 x 40 OLED on I2C0 (SDA = GPIO5, SCL = GPIO6), for frames and texts
//!   from the host (`Command::Display` / `Command::Print`) and from the P4 (`FromP4::Display` /
//!   `FromP4::Print`).
//! - P4 link: UART1 at [proto::P4_BAUD], TX = GPIO7 (to the P4's RX), RX = GPIO4 (from the P4's
//!   TX). Frames from the host wrapped in `ToC3::P4` go out on it; frames received on it come
//!   back to the host wrapped in `FromC3::P4`. Text that is not a frame (the P4's boot ROM and
//!   bootloader output, panics) is relayed as `FromP4::Notification`.
//! - OTA of the C3 itself (`ToC3::Ota`), commands, and one notification per second.
//!
//! All frames are COBS-delimited postcard messages (see the `proto` crate).
#![no_std]
#![no_main]

extern crate alloc;

mod ble;
mod display;
mod links;
mod net;
#[allow(dead_code)]
mod secrets {
    include!(concat!(env!("CARGO_MANIFEST_DIR"), "/secrets.rs"));
}

use core::fmt::Write as _;

use embassy_executor::Spawner;
use embassy_sync::{blocking_mutex::raw::CriticalSectionRawMutex, mutex::Mutex};
use embassy_time::{Duration, Ticker, Timer};
use embedded_io_async::{Read, Write};
use esp_hal::{
    clock::CpuClock,
    rng::Rng,
    timer::timg::TimerGroup,
    i2c::master::{self as i2c, I2c},
    time::Rate,
    uart::{self, RxConfig, Uart, UartRx, UartTx},
    usb::usb_serial_jtag::UsbSerialJtag,
    Async,
};
use esp_storage::FlashStorage;
use fw_ota::{Action, Ota, StrBuf};
use links::{Host, Link};
use proto::{
    c3::{Command, FromC3, ToC3},
    frame::{self, FrameReader},
    p4::{FromP4, ToP4},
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

type Locked<T> = Mutex<CriticalSectionRawMutex, T>;

/// The UART to the P4, with the buffer its frames are encoded in (shared by all host links).
pub struct P4Tx {
    tx: UartTx<'static, Async>,
    buf: [u8; MAX_FRAME],
}

/// What the tasks share.
pub struct Shared {
    pub host: Host,
    ota: Locked<Ota<'static>>,
    p4: Locked<P4Tx>,
}

#[esp_rtos::main]
async fn main(spawner: Spawner) {
    let p = esp_hal::init(esp_hal::Config::default().with_cpu_clock(CpuClock::max()));
    // WiFi and BLE allocate their buffers (the reclaimed RAM is the 2nd-stage bootloader's).
    esp_alloc::heap_allocator!(#[esp_hal::ram(reclaimed)] size: 64 * 1024);
    esp_alloc::heap_allocator!(size: 48 * 1024);
    let timg0 = TimerGroup::new(p.TIMG0);
    esp_rtos::start(timg0.timer0, p.FROM_CPU_INTR0);

    let (host_rx, host_tx) = UsbSerialJtag::new(p.USB_DEVICE).into_async().split();

    // RX FIFO (128 bytes) level that wakes the reader: at 4 Mbaud a byte takes 2.5 us, so 32
    // leaves ~240 us for the executor to get to the reader.
    let uart_config = uart::Config::default()
        .with_baudrate(proto::P4_BAUD)
        .with_rx(RxConfig::default().with_fifo_full_threshold(32));
    let (p4_rx, p4_tx) = Uart::new(p.UART1, uart_config)
        .expect("UART1 config")
        // GPIO5 / GPIO6 are the screen's I2C.
        .with_tx(p.GPIO7)
        .with_rx(p.GPIO4)
        .into_async()
        .split();

    static SHARED: StaticCell<Shared> = StaticCell::new();
    let shared: &'static Shared = SHARED.init(Shared {
        host: Host::new(host_tx),
        ota: Mutex::new(Ota::new(FlashStorage::new(p.FLASH), proto::image::CHIP_ID_ESP32C3)),
        p4: Mutex::new(P4Tx { tx: p4_tx, buf: [0; MAX_FRAME] }),
    });

    {
        let mut s = StrBuf::<160>::new();
        let _ = write!(s, "c3 {FW_TAG}: started, ");
        shared.ota.lock().await.describe(&mut s);
        shared.host.notify_all(s.as_str()).await;
    }

    let i2c = I2c::new(p.I2C0, i2c::Config::default().with_frequency(Rate::from_khz(400)))
        .expect("I2C0 config")
        .with_sda(p.GPIO5)
        .with_scl(p.GPIO6)
        .into_async();
    spawner.spawn(display::display_task(i2c, shared).expect("display task"));
    {
        let mut s = StrBuf::<64>::new();
        let _ = write!(s, "ota-c3 {FW_TAG}\nstarting");
        display::status(s.as_str());
    }

    spawner.spawn(ticker(shared).expect("ticker task"));
    spawner.spawn(p4_link(p4_rx, shared).expect("p4 task"));

    let rng = Rng::new();
    let seed = (rng.random() as u64) << 32 | rng.random() as u64;
    net::start(&spawner, p.WIFI, seed, shared);
    if option_env!("C3_NO_BLE").is_none() {
        let connector = esp_radio::ble::controller::BleConnector::new(p.BT, Default::default())
            .expect("BLE init");
        spawner.spawn(ble::ble_task(connector, shared).expect("ble task"));
    }

    let mut host_rx = host_rx;
    loop {
        host_loop(Link::Usb, &mut host_rx, shared).await;
    }
}

/// One notification per second with a counter; confirms a new firmware after a few seconds.
#[embassy_executor::task]
async fn ticker(shared: &'static Shared) {
    let mut ticker = Ticker::every(Duration::from_secs(1));
    let mut count: u32 = 0;
    loop {
        ticker.next().await;
        count += 1;
        let mut s = StrBuf::<96>::new();
        let _ = write!(s, "c3 {FW_TAG}: tick {count}");
        shared.host.notify_all(s.as_str()).await;

        if count == CONFIRM_AFTER_S {
            let mut s = StrBuf::<96>::new();
            match shared.ota.lock().await.confirm_boot() {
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
            shared.host.notify_all(s.as_str()).await;
        }
    }
}

/// Requests from one host link: OTA and commands for the C3, everything for the P4 is
/// re-encoded on the UART. Replies go back to `link`. Returns when the stream ends (TCP close)
/// or fails.
pub async fn host_loop<R: Read>(link: Link, mut rx: R, shared: &'static Shared) {
    let host = &shared.host;
    let mut reader = FrameReader::<MAX_FRAME>::new();
    let mut chunk = [0u8; 512];
    let mut out = [0u8; 256];
    loop {
        let n = match rx.read(&mut chunk).await {
            Ok(0) | Err(_) => return,
            Ok(n) => n,
        };
        for &b in &chunk[..n] {
            let Some(f) = reader.push(b) else { continue };
            match frame::decode::<ToC3>(f) {
                Ok(ToC3::Ota(req)) => {
                    let (reply, action) = shared.ota.lock().await.handle(&req);
                    host.send(link, &FromC3::Ota(reply), &mut out).await;
                    if action == Action::Restart {
                        Timer::after(Duration::from_millis(100)).await;
                        esp_hal::system::software_reset();
                    }
                }
                Ok(ToC3::Command(Command::Ping)) => host.notify(link, "c3: pong").await,
                Ok(ToC3::Command(Command::Info)) => {
                    let mut s = StrBuf::<200>::new();
                    let _ = write!(s, "c3 {FW_TAG} (proto {}): ", env!("CARGO_PKG_VERSION"));
                    shared.ota.lock().await.describe(&mut s);
                    let _ = write!(s, ", ");
                    net::describe(&mut s);
                    let _ = write!(s, ", via {link:?}");
                    host.notify(link, s.as_str()).await;
                }
                Ok(ToC3::Command(Command::Display(frame))) => {
                    if display::show_frame(frame).is_err() {
                        host.notify(link, "c3: display frame must be 360 bytes").await;
                    }
                }
                Ok(ToC3::Command(Command::Print(text))) => display::print(text),
                Ok(ToC3::P4(msg)) => send_p4(link, &msg, shared).await,
                Err(_) => host.notify(link, "c3: undecodable frame from host").await,
            }
        }
        if reader.take_overflow() {
            host.notify(link, "c3: frame from host too long, dropped").await;
        }
    }
}

async fn send_p4(link: Link, msg: &ToP4<'_>, shared: &'static Shared) {
    let mut p4 = shared.p4.lock().await;
    let P4Tx { tx, buf } = &mut *p4;
    if let Ok(bytes) = frame::encode(msg, buf) {
        shared.host.set_p4_requester(link);
        let _ = tx.write_all(bytes).await;
    }
}

/// Frames from the P4, relayed to the host: OTA replies to the link that sent the last request
/// to the P4, notifications to every link. Screen frames and texts go to the screen.
#[embassy_executor::task]
async fn p4_link(mut rx: UartRx<'static, Async>, shared: &'static Shared) {
    let host = &shared.host;
    let mut reader = FrameReader::<MAX_FRAME>::new();
    let mut scratch = [0u8; MAX_FRAME];
    let mut chunk = [0u8; 256];
    let mut out = [0u8; MAX_FRAME];
    loop {
        let n = match rx.read_async(&mut chunk).await {
            Ok(n) => n,
            Err(_) => {
                host.notify_all("c3: P4 UART receive error").await;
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
                Ok(FromP4::Display(frame)) => {
                    if display::show_frame(frame).is_err() {
                        host.notify_all("c3: display frame from P4 must be 360 bytes").await;
                    }
                }
                Ok(FromP4::Print(text)) => display::print(text),
                Ok(msg @ FromP4::Ota(_)) => {
                    host.send(host.p4_requester(), &FromC3::P4(msg), &mut out).await
                }
                Ok(msg) => host.broadcast(&FromC3::P4(msg), &mut out).await,
                Err(_) => {
                    let text = match core::str::from_utf8(f) {
                        Ok(t) => t,
                        Err(e) => core::str::from_utf8(&f[..e.valid_up_to()]).unwrap_or(""),
                    };
                    let text = text.trim();
                    if !text.is_empty() {
                        host.broadcast(&FromC3::P4(FromP4::Notification(text)), &mut out).await;
                    }
                }
            }
        }
        if reader.take_overflow() {
            host.notify_all("c3: frame from P4 too long, dropped").await;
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
