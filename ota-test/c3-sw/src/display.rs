//! The 72 x 40 monochrome OLED (SSD1306) on I2C0: SDA = GPIO5, SCL = GPIO6, address 0x3C.
//!
//! Anyone (host links, the P4) hands content to [show_frame] / [print]; the display task draws
//! the latest one (a newer content replaces one not drawn yet). Frames and texts are as in
//! `proto::display`. The I2C transfer (~10 ms at 400 kHz) is async: it does not hold up the
//! UART and network tasks.

use core::{
    fmt::Write as _,
    sync::atomic::{AtomicBool, Ordering},
};

use embassy_sync::{blocking_mutex::raw::CriticalSectionRawMutex as Cs, signal::Signal};
use embassy_time::{Duration, Timer};
use embedded_graphics::{
    image::{Image, ImageRaw},
    pixelcolor::BinaryColor,
    prelude::*,
};
use esp_hal::{i2c::master::I2c, Async};
use proto::display::{FRAME_BYTES, HEIGHT, PRINT_MAX, WIDTH};
use ssd1306::{prelude::*, I2CDisplayInterface, Ssd1306Async};
use u8g2_fonts::{
    fonts::{u8g2_font_10x20_tf, u8g2_font_5x7_tf, u8g2_font_7x13_tf},
    types::{FontColor, VerticalPosition},
    FontRenderer,
};

use crate::Shared;

/// A fixed-width font and the text grid it gives on the screen.
struct Size {
    font: FontRenderer,
    /// Characters per line.
    cols: usize,
    /// Pixels from one line to the next.
    pitch: usize,
}

impl Size {
    fn rows(&self) -> usize {
        HEIGHT / self.pitch
    }

    /// Whether `text`, wrapped, fits on the screen without cutting a word.
    fn fits(&self, text: &str) -> bool {
        let mut lines = 0;
        let mut wrap = Wrap::new(text, self.cols);
        while wrap.next().is_some() {
            lines += 1;
            if lines > self.rows() || wrap.cut_word {
                return false;
            }
        }
        true
    }
}

/// Largest first (the screen is 0.42"): a text is shown in the largest size it fits in.
/// 10x20: 7 characters x 2 lines; 7x13: 10 x 3; 5x7: 14 x 5 (the last one cuts what does
/// not fit).
fn sizes() -> [Size; 3] {
    let font = |f: FontRenderer| f.with_ignore_unknown_chars(true);
    [
        Size { font: font(FontRenderer::new::<u8g2_font_10x20_tf>()), cols: 7, pitch: 20 },
        Size { font: font(FontRenderer::new::<u8g2_font_7x13_tf>()), cols: 10, pitch: 13 },
        Size { font: font(FontRenderer::new::<u8g2_font_5x7_tf>()), cols: 14, pitch: 8 },
    ]
}

enum Content {
    Frame([u8; FRAME_BYTES]),
    Text(heapless::String<PRINT_MAX>),
}

static NEXT: Signal<Cs, Content> = Signal::new();
/// Set once a host or the P4 has shown something: status texts of the C3 itself (boot, WiFi
/// address) no longer replace it.
static TAKEN: AtomicBool = AtomicBool::new(false);

/// Shows a frame (`proto::display` layout). Err if it has the wrong length.
pub fn show_frame(data: &[u8]) -> Result<(), ()> {
    let frame: [u8; FRAME_BYTES] = data.try_into().map_err(|_| ())?;
    TAKEN.store(true, Ordering::Relaxed);
    NEXT.signal(Content::Frame(frame));
    Ok(())
}

/// Shows a text (cut to `PRINT_MAX` bytes, at a character boundary).
pub fn print(text: &str) {
    TAKEN.store(true, Ordering::Relaxed);
    NEXT.signal(Content::Text(truncated(text)));
}

/// A status text of the C3: shown only while no host or P4 has used the screen.
pub fn status(text: &str) {
    if !TAKEN.load(Ordering::Relaxed) {
        NEXT.signal(Content::Text(truncated(text)));
    }
}

fn truncated(text: &str) -> heapless::String<PRINT_MAX> {
    let mut end = text.len().min(PRINT_MAX);
    while !text.is_char_boundary(end) {
        end -= 1;
    }
    let mut s = heapless::String::new();
    let _ = s.push_str(&text[..end]);
    s
}

#[embassy_executor::task]
pub async fn display_task(i2c: I2c<'static, Async>, shared: &'static Shared) {
    let interface = I2CDisplayInterface::new(i2c);
    let mut display = Ssd1306Async::new(interface, DisplaySize72x40, DisplayRotation::Rotate0)
        .into_buffered_graphics_mode();
    let mut ready = false;
    let sizes = sizes();

    loop {
        if !ready {
            match display.init().await {
                Ok(()) => {
                    ready = true;
                    shared.host.notify_all("c3: display ready").await;
                }
                Err(e) => {
                    let mut s = fw_ota::StrBuf::<96>::new();
                    let _ = write!(s, "c3: display init failed: {e:?}");
                    shared.host.notify_all(s.as_str()).await;
                    // Keep the newest content for when it works; try again later.
                    Timer::after(Duration::from_secs(10)).await;
                    continue;
                }
            }
        }
        let content = NEXT.wait().await;
        display.clear_buffer();
        match &content {
            Content::Frame(frame) => {
                let raw = ImageRaw::<BinaryColor>::new(frame, WIDTH as u32);
                let _ = Image::new(&raw, Point::zero()).draw(&mut display);
            }
            Content::Text(text) => {
                let size = sizes.iter().find(|s| s.fits(text)).unwrap_or(&sizes[2]);
                let mut lines = Wrap::new(text, size.cols);
                for row in 0..size.rows() {
                    let Some(line) = lines.next() else { break };
                    let _ = size.font.render(
                        line,
                        Point::new(0, (row * size.pitch) as i32),
                        VerticalPosition::Top,
                        FontColor::Transparent(BinaryColor::On),
                        &mut display,
                    );
                }
            }
        }
        if display.flush().await.is_err() {
            shared.host.notify_all("c3: display write failed").await;
            ready = false;
        }
    }
}

/// Splits a text into lines of at most `cols` characters: at `\n`, else at the last space
/// that fits, else in the middle of the word (and then sets `cut_word`).
struct Wrap<'a> {
    rest: &'a str,
    cols: usize,
    cut_word: bool,
}

impl<'a> Wrap<'a> {
    fn new(text: &'a str, cols: usize) -> Self {
        Self { rest: text, cols, cut_word: false }
    }
}

impl<'a> Iterator for Wrap<'a> {
    type Item = &'a str;

    fn next(&mut self) -> Option<&'a str> {
        if self.rest.is_empty() {
            return None;
        }
        // Byte index after COLS characters (or the end).
        let limit = self.rest.char_indices().nth(self.cols).map_or(self.rest.len(), |(i, _)| i);
        let head = &self.rest[..limit];
        let (line, skip) = if let Some(nl) = head.find('\n') {
            (&head[..nl], nl + 1)
        } else if limit == self.rest.len() {
            (head, limit)
        } else if self.rest[limit..].starts_with([' ', '\n']) {
            (head, limit + 1)
        } else if let Some(sp) = head.rfind(' ') {
            (&head[..sp], sp + 1)
        } else {
            self.cut_word = true;
            (head, limit)
        };
        self.rest = &self.rest[skip..];
        Some(line.trim_end_matches('\r'))
    }
}
