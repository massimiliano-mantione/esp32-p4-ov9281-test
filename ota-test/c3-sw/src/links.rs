//! Host links: the USB serial, the TCP connection and the BLE NUS connection, and where each
//! frame to the host goes.
//!
//! - Replies (OTA acks, command answers) go only to the link the request came from, and the
//!   sender waits (up to [WRITE_TIMEOUT]) for room: replies are never dropped while the link is
//!   up. Replies of the P4 to OTA requests go to the link that sent the last request to the P4.
//! - Notifications (ticks, P4 notifications, status) go to every open link, and are dropped on a
//!   link that has no room for the whole frame: a slow or dead link does not stall the others.
//!
//! TCP and BLE frames go through an [Outbox] (a byte pipe drained by the link's task). The USB
//! serial is written directly, as before.

use core::sync::atomic::{AtomicBool, AtomicU8, Ordering};

use embassy_sync::{blocking_mutex::raw::CriticalSectionRawMutex as Cs, mutex::Mutex, pipe::Pipe};
use embassy_time::{with_timeout, Duration};
use embedded_io_async::Write;
use esp_hal::{usb::usb_serial_jtag::UsbSerialJtagTx, Async};
use proto::{c3::FromC3, frame};

/// How long a reply waits for room on its link, and a notification waits on the USB serial.
pub const WRITE_TIMEOUT: Duration = Duration::from_millis(250);

/// After a USB write timed out (USB connected but nobody reads the port), notifications wait
/// only this long, until a write succeeds again.
const USB_STALLED_TIMEOUT: Duration = Duration::from_millis(5);

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
#[repr(u8)]
pub enum Link {
    Usb = 0,
    Tcp = 1,
    Ble = 2,
}

impl Link {
    fn from_u8(v: u8) -> Self {
        match v {
            1 => Link::Tcp,
            2 => Link::Ble,
            _ => Link::Usb,
        }
    }
}

/// Outgoing bytes of a TCP or BLE connection.
pub struct Outbox<const N: usize> {
    pub pipe: Pipe<Cs, N>,
    open: AtomicBool,
    /// Held while a frame is written, so that frames do not interleave.
    lock: Mutex<Cs, ()>,
}

impl<const N: usize> Outbox<N> {
    pub const fn new() -> Self {
        Self {
            pipe: Pipe::new(),
            open: AtomicBool::new(false),
            lock: Mutex::new(()),
        }
    }

    /// A client connected: frames go to it from now on.
    pub fn open(&self) {
        self.pipe.clear();
        self.open.store(true, Ordering::Release);
    }

    /// The client went away: drop what was not sent.
    pub fn close(&self) {
        self.open.store(false, Ordering::Release);
        self.pipe.clear();
    }

    pub fn is_open(&self) -> bool {
        self.open.load(Ordering::Acquire)
    }

    async fn send(&self, bytes: &[u8], wait: bool) {
        if !self.is_open() {
            return;
        }
        let _guard = self.lock.lock().await;
        if wait {
            // A timeout leaves part of a frame in the pipe: the receiver drops it at the next
            // 0x00 delimiter (every frame starts with one).
            let _ = with_timeout(WRITE_TIMEOUT, self.pipe.write_all(bytes)).await;
        } else if self.pipe.free_capacity() >= bytes.len() {
            // Fits: try_write never blocks, and nobody else writes while we hold the lock.
            let mut rest = bytes;
            while !rest.is_empty() {
                match self.pipe.try_write(rest) {
                    Ok(n) => rest = &rest[n..],
                    Err(_) => break,
                }
            }
        }
    }
}

/// TCP output: a few frames of slack, so notifications are not dropped while WiFi is busy.
pub static TCP_OUT: Outbox<4096> = Outbox::new();
/// BLE output: the link carries a few KB/s at best.
pub static BLE_OUT: Outbox<1024> = Outbox::new();

pub struct Host {
    usb: Mutex<Cs, UsbSerialJtagTx<'static, Async>>,
    usb_stalled: AtomicBool,
    /// The link that sent the last request to the P4: its OTA replies go there.
    p4_requester: AtomicU8,
}

impl Host {
    pub fn new(usb: UsbSerialJtagTx<'static, Async>) -> Self {
        Self {
            usb: Mutex::new(usb),
            usb_stalled: AtomicBool::new(false),
            p4_requester: AtomicU8::new(Link::Usb as u8),
        }
    }

    pub fn set_p4_requester(&self, link: Link) {
        self.p4_requester.store(link as u8, Ordering::Relaxed);
    }

    pub fn p4_requester(&self) -> Link {
        Link::from_u8(self.p4_requester.load(Ordering::Relaxed))
    }

    /// A reply: encodes `msg` into `buf` and sends it to `to` only.
    pub async fn send(&self, to: Link, msg: &FromC3<'_>, buf: &mut [u8]) {
        if let Ok(bytes) = frame::encode(msg, buf) {
            self.deliver(to, bytes, true).await;
        }
    }

    /// A notification: encodes `msg` into `buf` and sends it to every open link.
    pub async fn broadcast(&self, msg: &FromC3<'_>, buf: &mut [u8]) {
        if let Ok(bytes) = frame::encode(msg, buf) {
            self.deliver(Link::Usb, bytes, false).await;
            self.deliver(Link::Tcp, bytes, false).await;
            self.deliver(Link::Ble, bytes, false).await;
        }
    }

    /// A text reply to `to`.
    pub async fn notify(&self, to: Link, text: &str) {
        let mut buf = [0u8; 256];
        self.send(to, &FromC3::Notification(text), &mut buf).await;
    }

    /// A text notification to every link.
    pub async fn notify_all(&self, text: &str) {
        let mut buf = [0u8; 256];
        self.broadcast(&FromC3::Notification(text), &mut buf).await;
    }

    async fn deliver(&self, to: Link, bytes: &[u8], wait: bool) {
        match to {
            Link::Usb => {
                let timeout = if wait || !self.usb_stalled.load(Ordering::Relaxed) {
                    WRITE_TIMEOUT
                } else {
                    USB_STALLED_TIMEOUT
                };
                let mut tx = self.usb.lock().await;
                let ok = with_timeout(timeout, async {
                    let _ = tx.write_all(bytes).await;
                    let _ = Write::flush(&mut *tx).await;
                })
                .await
                .is_ok();
                self.usb_stalled.store(!ok, Ordering::Relaxed);
            }
            Link::Tcp => TCP_OUT.send(bytes, wait).await,
            Link::Ble => BLE_OUT.send(bytes, wait).await,
        }
    }
}
