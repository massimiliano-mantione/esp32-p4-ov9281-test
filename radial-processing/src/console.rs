//! Console output on UART0 (the board's CH343 USB adapter) through the ROM's `uart_tx_one_char`,
//! with the UART as configured by the bootloader (115200 baud), plus a `log` backend and the
//! panic handler.
//!
//! esp-println is not used: on rev < v3 silicon (ECO2 ROM) its ESP32-P4 UART path
//! (`esp_rom_uart_tx_one_char` = `uart_tx_one_char2`) never returns.

use core::fmt::{self, Write};
use core::sync::atomic::{AtomicBool, Ordering};

unsafe extern "C" {
    /// ROM: blocking write of one byte to the console UART (address in esp-rom-sys's ROM linker
    /// script, the same for ECO2 and ECO5).
    fn uart_tx_one_char(c: u8) -> i32;
}

/// Writes straight to the UART. Concurrent users interleave their output: use `print` / the
/// logger, which hold a lock for a whole message.
pub struct Console;

impl Write for Console {
    fn write_str(&mut self, s: &str) -> fmt::Result {
        for b in s.bytes() {
            if b == b'\n' {
                unsafe { uart_tx_one_char(b'\r') };
            }
            unsafe { uart_tx_one_char(b) };
        }
        Ok(())
    }
}

/// Held while a message is printed. A plain spinlock rather than a critical section: printing a
/// preview takes a long time at 115200 baud, and must neither mask interrupts (the pipeline's
/// interrupts run on the printing core) nor take esp-hal's cross-core lock.
static LOCK: AtomicBool = AtomicBool::new(false);

/// Print a whole message atomically with respect to the other core. Not for interrupt handlers
/// (one interrupting a print on its own core would wait forever).
pub fn print(args: fmt::Arguments) {
    while LOCK
        .compare_exchange_weak(false, true, Ordering::Acquire, Ordering::Relaxed)
        .is_err()
    {
        core::hint::spin_loop();
    }
    let _ = Console.write_fmt(args);
    LOCK.store(false, Ordering::Release);
}

#[macro_export]
macro_rules! println {
    ($($arg:tt)*) => { $crate::console::print(format_args!("{}\n", format_args!($($arg)*))) };
}

struct Logger;

impl log::Log for Logger {
    fn enabled(&self, _: &log::Metadata) -> bool {
        true
    }

    fn log(&self, record: &log::Record) {
        let level = match record.level() {
            log::Level::Error => "E",
            log::Level::Warn => "W",
            log::Level::Info => "I",
            log::Level::Debug => "D",
            log::Level::Trace => "T",
        };
        let ms = esp_hal::time::Instant::now().duration_since_epoch().as_millis();
        print(format_args!("{level} ({ms}) {}: {}\n", record.target(), record.args()));
    }

    fn flush(&self) {}
}

pub fn init_logger(level: log::LevelFilter) {
    static LOGGER: Logger = Logger;
    // Only fails if a logger is already set.
    let _ = log::set_logger(&LOGGER);
    log::set_max_level(level);
}

#[panic_handler]
fn panic(info: &core::panic::PanicInfo) -> ! {
    // No lock: the other core may be holding it (or this is a panic inside a print).
    let _ = writeln!(Console, "\n\n!! PANIC: {info}");
    loop {
        core::hint::spin_loop();
    }
}
