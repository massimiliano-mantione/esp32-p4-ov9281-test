//! Host CLI for the C3 / P4 protocol (see the `proto` crate).
//!
//! ```text
//! uploader c3 monitor                 # notifications from the C3 (and relayed from the P4)
//! uploader c3 ota <image>             # OTA update of the C3, then restart
//! uploader p4 monitor                 # the P4 on its own USB UART
//! uploader p4 ota <image>             # OTA update of the P4 on its own USB UART
//! uploader p4 --via-c3 ota <image>    # the same through the C3 gateway
//! uploader c3 info | ping | restart   # commands (also for p4)
//! uploader c3 print "hello"           # text on the C3's screen
//! uploader c3 display <image>         # image on the C3's screen (any format, or PBM)
//! uploader c3 --tcp 192.168.1.50 ...  # any of the above over WiFi (the C3's TCP server)
//! ```
//!
//! `<image>` is an ELF (converted with `espflash save-image`) or an app image `.bin`.
//! Ports are found by USB id (C3: Espressif USB-Serial-JTAG 303a:1001, P4: the board's CH343
//! 1a86:55d3) unless `--port` is given.

use std::{
    io::{Read, Write},
    path::{Path, PathBuf},
    sync::mpsc::{self, Receiver, RecvTimeoutError},
    time::{Duration, Instant},
};

use anyhow::{anyhow, bail, Context, Result};
use clap::{Parser, Subcommand, ValueEnum};
use proto::{
    c3::{self, FromC3, ToC3},
    frame::{self, FrameReader},
    ota::{packet_count, OtaReply, OtaRequest},
    p4::{self, FromP4, ToP4},
    CRC32, MAX_FRAME, OTA_MAX_CHUNK,
};

#[derive(Parser)]
#[command(about = "OTA updates, commands and notifications for the C3 and P4 boards")]
struct Cli {
    /// Which board to talk to.
    board: Board,
    /// Serial port (default: found by USB id).
    #[arg(long, global = true)]
    port: Option<String>,
    /// Talk to the C3 over WiFi: its address, `host` or `host:port` (default port 3333),
    /// instead of a serial port.
    #[arg(long, global = true)]
    tcp: Option<String>,
    /// Talk to the P4 through the C3 gateway (the C3's port) instead of its own USB UART.
    #[arg(long, global = true)]
    via_c3: bool,
    #[command(subcommand)]
    cmd: Cmd,
}

#[derive(Clone, Copy, PartialEq, Eq, ValueEnum)]
enum Board {
    C3,
    P4,
}

#[derive(Subcommand)]
enum Cmd {
    /// Print notifications as they arrive.
    Monitor {
        /// Stop after this many seconds (default: run until interrupted).
        #[arg(long)]
        seconds: Option<f64>,
    },
    /// Update the firmware over the air.
    Ota {
        /// ELF file or app image (.bin).
        image: PathBuf,
        /// Payload bytes per packet (multiple of 4, at most proto::OTA_MAX_CHUNK).
        #[arg(long, default_value_t = OTA_MAX_CHUNK as u32)]
        chunk: u32,
        /// Do not restart the board after a successful update.
        #[arg(long)]
        no_restart: bool,
        /// Keep printing notifications for this many seconds after the restart.
        #[arg(long, default_value_t = 6.0)]
        monitor: f64,
    },
    /// Ask for a "pong" notification.
    Ping,
    /// Ask for a description of the running firmware.
    Info,
    /// Restart the board.
    Restart,
    /// Show a short text on the C3's screen (`\n` breaks lines), in the largest font it fits:
    /// 2 lines of 7 characters, 3 of 10, or 5 of 14.
    Print { text: String },
    /// Show an image on the C3's 72x40 screen: scaled to fit, centered, then thresholded.
    Display {
        /// Image file (PNG, BMP, PBM, ...).
        image: PathBuf,
        /// Light pixels off, dark pixels on.
        #[arg(long)]
        invert: bool,
        /// Brightness (0-255) from which a pixel is on.
        #[arg(long, default_value_t = 128)]
        threshold: u8,
    },
}

/// Where a message came from.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Origin {
    C3,
    P4,
}

impl std::fmt::Display for Origin {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str(match self {
            Origin::C3 => "c3",
            Origin::P4 => "p4",
        })
    }
}

/// Messages from the board, owned.
enum Event {
    Ack { from: Origin, received: u32, expected: u32 },
    OtaError { from: Origin, text: String },
    Note { from: Origin, text: String },
    /// Bytes between delimiters that are not a frame: boot ROM / bootloader output, panics.
    Raw(String),
}

/// How messages are wrapped on the port we have open.
#[derive(Clone, Copy, PartialEq, Eq)]
enum Route {
    C3,
    P4Direct,
    P4ViaC3,
}

impl Route {
    fn target(self) -> Origin {
        match self {
            Route::C3 => Origin::C3,
            _ => Origin::P4,
        }
    }
}

fn from_p4(m: FromP4<'_>) -> Event {
    match m {
        FromP4::Ota(r) => ota_event(Origin::P4, r),
        FromP4::Notification(t) => Event::Note { from: Origin::P4, text: t.into() },
        // Meant for the C3's screen: seen here only on the P4's own port.
        FromP4::Display(f) => Event::Note {
            from: Origin::P4,
            text: format!("[screen frame, {} bytes]", f.len()),
        },
        FromP4::Print(t) => Event::Note { from: Origin::P4, text: format!("[screen] {t}") },
    }
}

fn ota_event(from: Origin, r: OtaReply<'_>) -> Event {
    match r {
        OtaReply::Ack { received_packets, expected_packets } => Event::Ack {
            from,
            received: received_packets,
            expected: expected_packets,
        },
        OtaReply::Error(e) => Event::OtaError { from, text: e.into() },
    }
}

/// Decodes one frame; anything that does not decode is returned as text.
fn decode_frame(route: Route, raw: &[u8]) -> Event {
    let mut buf = raw.to_vec();
    let ev = match route {
        Route::P4Direct => frame::decode::<FromP4>(&mut buf).ok().map(from_p4),
        _ => frame::decode::<FromC3>(&mut buf).ok().map(|m| match m {
            FromC3::Ota(r) => ota_event(Origin::C3, r),
            FromC3::Notification(t) => Event::Note { from: Origin::C3, text: t.into() },
            FromC3::P4(m) => from_p4(m),
        }),
    };
    ev.unwrap_or_else(|| Event::Raw(String::from_utf8_lossy(raw).into_owned()))
}

struct Link {
    port: Box<dyn Write + Send>,
    events: Receiver<Event>,
    route: Route,
    buf: Vec<u8>,
    /// How long to wait for an OTA packet's ack before sending the packet again. TCP does not
    /// lose data, but WiFi can stall it for seconds: resend late.
    packet_timeout: Duration,
}

impl Link {
    fn open(path: &str, route: Route) -> Result<Self> {
        let baud = if route == Route::P4Direct { proto::P4_BAUD } else { 115_200 };
        let port = serialport::new(path, baud)
            .timeout(Duration::from_millis(50))
            .open()
            .with_context(|| format!("cannot open {path}"))?;
        let rx = port.try_clone()?;
        Ok(Self::new(Box::new(port), Box::new(rx), route, false))
    }

    /// The C3's TCP server (see c3-sw/src/net.rs): the same frames as on its USB serial.
    fn connect(addr: &str, route: Route) -> Result<Self> {
        use std::net::ToSocketAddrs;
        let addr = if addr.contains(':') { addr.to_string() } else { format!("{addr}:3333") };
        let sa = addr
            .to_socket_addrs()
            .with_context(|| format!("cannot resolve {addr}"))?
            .next()
            .ok_or_else(|| anyhow!("cannot resolve {addr}"))?;
        let stream = std::net::TcpStream::connect_timeout(&sa, Duration::from_secs(5))
            .with_context(|| format!("cannot connect to {addr}"))?;
        stream.set_nodelay(true)?;
        stream.set_read_timeout(Some(Duration::from_millis(50)))?;
        let rx = stream.try_clone()?;
        Ok(Self::new(Box::new(stream), Box::new(rx), route, true))
    }

    fn new(
        port: Box<dyn Write + Send>,
        mut rx: Box<dyn Read + Send>,
        route: Route,
        is_tcp: bool,
    ) -> Self {
        let (tx, events) = mpsc::channel();
        std::thread::spawn(move || {
            let mut reader = Box::new(FrameReader::<{ MAX_FRAME * 4 }>::new());
            let mut chunk = [0u8; 4096];
            loop {
                let n = match rx.read(&mut chunk) {
                    // TCP: the C3 closed the connection (a serial port only times out).
                    Ok(0) if is_tcp => {
                        let _ = tx.send(Event::Raw("[connection closed]".into()));
                        return;
                    }
                    Ok(0) => continue,
                    Ok(n) => n,
                    Err(e)
                        if matches!(
                            e.kind(),
                            std::io::ErrorKind::TimedOut | std::io::ErrorKind::WouldBlock
                        ) =>
                    {
                        continue
                    }
                    Err(e) => {
                        let _ = tx.send(Event::Raw(format!("[serial read error: {e}]")));
                        return;
                    }
                };
                for &b in &chunk[..n] {
                    if let Some(f) = reader.push(b) {
                        if tx.send(decode_frame(route, f)).is_err() {
                            return;
                        }
                    }
                }
                if reader.take_overflow() {
                    let _ = tx.send(Event::Raw("[overlong frame dropped]".into()));
                }
            }
        });
        let packet_timeout = Duration::from_secs(if is_tcp { 15 } else { 3 });
        Self { port, events, route, buf: vec![0; MAX_FRAME + 16], packet_timeout }
    }

    fn send_ota(&mut self, req: OtaRequest<'_>) -> Result<()> {
        match self.route {
            Route::C3 => self.send(&ToC3::Ota(req)),
            Route::P4Direct => self.send(&ToP4::Ota(req)),
            Route::P4ViaC3 => self.send(&ToC3::P4(ToP4::Ota(req))),
        }
    }

    fn send_command(&mut self, cmd: &Cmd) -> Result<()> {
        let (c3c, p4c) = match cmd {
            Cmd::Ping => (c3::Command::Ping, p4::Command::Ping),
            Cmd::Info => (c3::Command::Info, p4::Command::Info),
            _ => unreachable!(),
        };
        match self.route {
            Route::C3 => self.send(&ToC3::Command(c3c)),
            Route::P4Direct => self.send(&ToP4::Command(p4c)),
            Route::P4ViaC3 => self.send(&ToC3::P4(ToP4::Command(p4c))),
        }
    }

    fn send<T: serde::Serialize>(&mut self, msg: &T) -> Result<()> {
        let bytes = frame::encode(msg, &mut self.buf).map_err(|e| anyhow!("encode: {e}"))?;
        self.port.write_all(bytes)?;
        self.port.flush()?;
        Ok(())
    }

    /// Waits for the next OTA reply from the target board, printing notifications meanwhile.
    fn wait_ota_reply(&mut self, timeout: Duration) -> Result<Option<Event>> {
        let deadline = Instant::now() + timeout;
        loop {
            let left = deadline.saturating_duration_since(Instant::now());
            match self.events.recv_timeout(left) {
                Ok(ev @ (Event::Ack { .. } | Event::OtaError { .. })) => {
                    let from = match &ev {
                        Event::Ack { from, .. } | Event::OtaError { from, .. } => *from,
                        _ => unreachable!(),
                    };
                    if from == self.route.target() {
                        return Ok(Some(ev));
                    }
                    print_event(&ev);
                }
                Ok(ev) => print_event(&ev),
                Err(RecvTimeoutError::Timeout) => return Ok(None),
                Err(RecvTimeoutError::Disconnected) => bail!("serial port closed"),
            }
        }
    }

    fn monitor(&mut self, seconds: Option<f64>) -> Result<()> {
        let deadline = seconds.map(|s| Instant::now() + Duration::from_secs_f64(s));
        loop {
            let left = match deadline {
                Some(d) => d.saturating_duration_since(Instant::now()),
                None => Duration::from_secs(3600),
            };
            match self.events.recv_timeout(left) {
                Ok(ev) => print_event(&ev),
                Err(RecvTimeoutError::Timeout) if deadline.is_some() => return Ok(()),
                Err(RecvTimeoutError::Timeout) => {}
                Err(RecvTimeoutError::Disconnected) => bail!("serial port closed"),
            }
        }
    }
}

fn print_event(ev: &Event) {
    match ev {
        Event::Note { from, text } => println!("[{from}] {text}"),
        Event::Ack { from, received, expected } => println!("[{from}] OTA ack {received}/{expected}"),
        Event::OtaError { from, text } => println!("[{from}] OTA error: {text}"),
        Event::Raw(text) => {
            for line in text.lines() {
                let line = line.trim_end();
                if !line.is_empty() {
                    println!("[raw] {line}");
                }
            }
        }
    }
}

fn chip_of(route: Route) -> (&'static str, u16) {
    match route.target() {
        Origin::C3 => ("esp32c3", proto::image::CHIP_ID_ESP32C3),
        Origin::P4 => ("esp32p4", proto::image::CHIP_ID_ESP32P4),
    }
}

/// Reads an app image, converting an ELF with `espflash save-image`.
fn load_image(path: &Path, chip: &str) -> Result<Vec<u8>> {
    let data = std::fs::read(path).with_context(|| format!("cannot read {}", path.display()))?;
    if !data.starts_with(b"\x7fELF") {
        return Ok(data);
    }
    let out = std::env::temp_dir().join(format!("uploader-{}-{chip}.bin", std::process::id()));
    let status = std::process::Command::new("espflash")
        .args(["save-image", "--chip", chip])
        .arg(path)
        .arg(&out)
        .stdout(std::process::Stdio::null())
        .status()
        .context("cannot run espflash (needed to convert an ELF into an app image)")?;
    if !status.success() {
        bail!("espflash save-image failed: {status}");
    }
    let img = std::fs::read(&out)?;
    let _ = std::fs::remove_file(&out);
    Ok(img)
}

fn ota(link: &mut Link, image: &Path, chunk: u32, restart: bool, monitor: f64) -> Result<()> {
    let (chip, chip_id) = chip_of(link.route);
    let img = load_image(image, chip)?;
    proto::image::check_header(&img, chip_id).map_err(|e| anyhow!("{}: {e}", image.display()))?;
    if chunk == 0 || !chunk.is_multiple_of(4) || chunk as usize > OTA_MAX_CHUNK {
        bail!("chunk must be a multiple of 4 in 4..={OTA_MAX_CHUNK}");
    }
    let image_len = img.len() as u32;
    let total = packet_count(image_len, chunk);
    let image_crc32 = CRC32.checksum(&img);
    println!(
        "OTA {chip}: {image_len} bytes, {total} packets of {chunk}, crc32 {image_crc32:08x}"
    );

    link.send_ota(OtaRequest::Start { image_len, image_crc32, chunk_size: chunk })?;
    expect_ack(link, 0, total, Duration::from_secs(5))?;

    let started = Instant::now();
    let mut retries = 0;
    let mut i = 0u32;
    while i < total {
        let off = i * chunk;
        let data = &img[off as usize..(off + chunk).min(image_len) as usize];
        link.send_ota(OtaRequest::Packet {
            packet_number: i,
            total_packets: total,
            packet_offset: off,
            packet_length: data.len() as u32,
            crc32: CRC32.checksum(data),
            data,
        })?;
        // The first packet of each 64 KB block waits for a block erase on the board.
        let reply = loop {
            match link.wait_ota_reply(link.packet_timeout)? {
                // The ack of the previous packet, again: the board's answer to a packet we sent
                // twice (after a timeout). Not the reply to this one: keep waiting.
                Some(Event::Ack { received, .. }) if received == i => continue,
                r => break r,
            }
        };
        match reply {
            Some(Event::Ack { received, expected, .. }) if received == i + 1 && expected == total => {
                i += 1;
                if i.is_multiple_of(16) || i == total {
                    let secs = started.elapsed().as_secs_f64();
                    let done = (i * chunk).min(image_len) as f64;
                    print!(
                        "\r  {i}/{total} packets, {:.0} KB, {:.1} KB/s   ",
                        done / 1024.0,
                        done / 1024.0 / secs
                    );
                    std::io::stdout().flush()?;
                }
            }
            Some(Event::Ack { received, expected, .. }) => {
                bail!("\nunexpected ack {received}/{expected} for packet {i}")
            }
            Some(Event::OtaError { text, .. }) => bail!("\nOTA error at packet {i}: {text}"),
            Some(_) => unreachable!(),
            None if retries < 3 => {
                retries += 1;
                println!("\n  packet {i}: no reply, sending again");
            }
            None => bail!("\npacket {i}: no reply"),
        }
    }
    println!("\n  sent in {:.2} s; image verified and activated by the board", started.elapsed().as_secs_f64());

    link.send_ota(OtaRequest::End)?;
    expect_ack(link, total, total, Duration::from_secs(5))?;
    if restart {
        println!("restarting");
        link.send_ota(OtaRequest::Restart)?;
        let _ = link.wait_ota_reply(Duration::from_secs(2))?;
        if monitor > 0.0 {
            // The C3's USB port disappears while it resets: errors here are expected.
            if let Err(e) = link.monitor(Some(monitor)) {
                println!("({e})");
            }
        }
    } else {
        println!("update complete: the next restart boots the new firmware");
    }
    Ok(())
}

fn expect_ack(link: &mut Link, received: u32, expected: u32, timeout: Duration) -> Result<()> {
    match link.wait_ota_reply(timeout)? {
        Some(Event::Ack { received: r, expected: e, .. }) if r == received && e == expected => Ok(()),
        Some(Event::Ack { received: r, expected: e, .. }) => {
            bail!("unexpected ack {r}/{e} (expected {received}/{expected})")
        }
        Some(Event::OtaError { text, .. }) => bail!("OTA error: {text}"),
        Some(_) => unreachable!(),
        None => bail!("no reply from the board"),
    }
}

/// An image as a screen frame (`proto::display`): scaled to fit 72x40 keeping its aspect
/// ratio, centered, pixels at least `threshold` bright are on (off with `invert`).
fn load_frame(path: &Path, invert: bool, threshold: u8) -> Result<Vec<u8>> {
    use proto::display::{set_pixel, FRAME_BYTES, HEIGHT, WIDTH};
    let img = image::open(path).with_context(|| format!("cannot read {}", path.display()))?;
    let img = img
        .resize(WIDTH as u32, HEIGHT as u32, image::imageops::FilterType::Triangle)
        .to_luma8();
    let (x0, y0) = ((WIDTH - img.width() as usize) / 2, (HEIGHT - img.height() as usize) / 2);
    let mut frame = [0u8; FRAME_BYTES];
    for (x, y, p) in img.enumerate_pixels() {
        let on = (p.0[0] >= threshold) != invert;
        set_pixel(&mut frame, x0 + x as usize, y0 + y as usize, on);
    }
    Ok(frame.to_vec())
}

fn find_port(vid: u16, pid: u16) -> Result<String> {
    for p in serialport::available_ports()? {
        if let serialport::SerialPortType::UsbPort(u) = &p.port_type {
            if u.vid == vid && u.pid == pid {
                return Ok(p.port_name);
            }
        }
    }
    bail!("no USB serial port {vid:04x}:{pid:04x} found (use --port)")
}

fn main() -> Result<()> {
    let cli = Cli::parse();
    let route = match (cli.board, cli.via_c3) {
        (Board::C3, _) => Route::C3,
        (Board::P4, false) => Route::P4Direct,
        (Board::P4, true) => Route::P4ViaC3,
    };
    let mut link = match (&cli.tcp, &cli.port) {
        (Some(_), _) if route == Route::P4Direct => bail!("--tcp reaches the P4 only --via-c3"),
        (Some(addr), _) => Link::connect(addr, route)?,
        (None, Some(p)) => Link::open(p, route)?,
        (None, None) if route == Route::P4Direct => Link::open(&find_port(0x1a86, 0x55d3)?, route)?,
        (None, None) => Link::open(&find_port(0x303a, 0x1001)?, route)?,
    };
    match &cli.cmd {
        Cmd::Monitor { seconds } => link.monitor(*seconds),
        Cmd::Ota { image, chunk, no_restart, monitor } => {
            ota(&mut link, image, *chunk, !no_restart, *monitor)
        }
        Cmd::Print { text } => {
            if route != Route::C3 {
                bail!("print is a command of the C3");
            }
            link.send(&ToC3::Command(c3::Command::Print(text)))?;
            link.monitor(Some(0.5))
        }
        Cmd::Display { image, invert, threshold } => {
            if route != Route::C3 {
                bail!("display is a command of the C3");
            }
            let frame = load_frame(image, *invert, *threshold)?;
            link.send(&ToC3::Command(c3::Command::Display(&frame)))?;
            link.monitor(Some(0.5))
        }
        cmd @ (Cmd::Ping | Cmd::Info) => {
            link.send_command(cmd)?;
            link.monitor(Some(1.5))
        }
        Cmd::Restart => {
            link.send_ota(OtaRequest::Restart)?;
            match link.wait_ota_reply(Duration::from_secs(2))? {
                Some(_) => println!("restarting"),
                None => println!("no reply"),
            }
            Ok(())
        }
    }
}
