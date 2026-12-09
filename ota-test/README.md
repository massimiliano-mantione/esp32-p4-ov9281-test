# ota-test: OTA, commands and notifications for the C3 gateway and the P4

```text
  host  <-- USB serial / WiFi TCP / BLE NUS -->  ESP32-C3  <-- UART1 / UART0, 4 Mbaud -->  ESP32-P4
         proto::c3::{ToC3, FromC3}                      proto::p4::{ToP4, FromP4}
```

Both firmwares use plain esp-hal 1.2.3 and Embassy (through `esp-rtos` 0.4). The P4 is a
rev v1.3, so it uses the patched esp-hal crates and the rev < v3 memory map of
`../plain-esp32-hal` (see its README).

| Crate | What |
|---|---|
| `proto` | `no_std` message enums (serde + postcard), COBS framing, image header check. Unit tests: `cargo test -p proto`. |
| `fw-ota` | Firmware side of the OTA protocol, shared by both firmwares: partition table, slot selection, erase/write/verify, OTA data, boot confirmation. |
| `c3-sw` | C3 firmware: host links on USB-Serial-JTAG, WiFi TCP and BLE NUS; C3 OTA, gateway to the P4 on UART1, 72x40 OLED screen, 1 Hz notification. Needs `c3-sw/secrets.rs` (not in git). |
| `p4-sw` | P4 firmware: link on UART0, P4 OTA, 1 Hz notification. |
| `uploader` | Host CLI: OTA, commands, live notifications, for both boards. |
| `patches/`, `vendor.sh` | Patched copies of esp-hal crates (P4 rev v1.3) and trouble-host (fixed BLE pass key), in `vendor/`. |
| `tools/nus_test.py` | BLE test client (Python, bleak): pairs with the pin, sends frames, prints replies. |
| `bootloader/` | ESP-IDF v6.1 2nd-stage bootloaders with app rollback enabled (`build.sh` rebuilds them). |
| `partitions.csv` | `nvs`, `otadata`, `ota_0`, `ota_1` (1.875 MB each), the same for both boards. |

## Answers to the design questions

- **OTA without ESP-IDF:** yes. `esp-bootloader-esp-idf` 0.6 reads the partition table and the
  OTA data partition (`ota::Ota`, `ota_updater::OtaUpdater`, `PartitionTable::booted_partition`),
  and `esp-storage` 0.10 writes and erases the flash. Both work on the C3 and on the P4 rev v1.3.
  Booting still uses ESP-IDF's 2nd-stage bootloader binary, but the app needs no ESP-IDF code.
- **The feature you could not remember** is *app rollback*
  (`CONFIG_BOOTLOADER_APP_ROLLBACK_ENABLE`). After an update the new slot is selected with state
  `New`. The bootloader boots it and changes the state to `PendingVerify`. The firmware then
  marks it `Valid` (`Ota::confirm_boot`, called after 3 s of normal operation). If the board
  resets before that, the bootloader marks the slot `Aborted` and boots the previous firmware.
  The app side is in esp-bootloader-esp-idf (`set_current_ota_state`). The bootloader side needs a
  bootloader built with rollback: espflash's bundled bootloaders and the earlier rev < v3 P4
  bootloader are built without it, hence `bootloader/`.
- **Postcard and COBS:** supported out of the box: `postcard::to_slice_cobs`,
  `from_bytes_cobs` and `accumulator::CobsAccumulator`. `proto::frame` uses the first two, plus a
  small `FrameReader` that splits the stream at `0x00`.

## Protocol

- `ToC3 { Ota(OtaRequest), Command(c3::Command), P4(ToP4) }`,
  `FromC3 { Ota(OtaReply), Notification(&str), P4(FromP4) }`,
  `ToP4 { Ota(OtaRequest), Command(p4::Command) }`, `FromP4 { Ota(OtaReply), Notification(&str) }`.
  Commands so far: `Ping` and `Info`; their replies are notifications.
- **Screen** (`proto::display`): the C3's 72 x 40 OLED. `c3::Command::Display(&[u8])` (host)
  and `FromP4::Display(&[u8])` (P4) carry a whole frame: 360 bytes, 40 rows of 9 bytes from
  the top, MSB = leftmost pixel, 1 = lit (embedded-graphics' `ImageRaw<BinaryColor>`, PBM
  `P4` raster). `c3::Command::Print(&str)` / `FromP4::Print(&str)` replace the screen with a
  text of up to 96 bytes, wrapped at spaces and `\n`, in the largest font it fits without
  cutting a word: 10x20 (2 lines of 7 characters), 7x13 (3 x 10) or 5x7 (5 x 14; what does
  not fit is cut).
  No reply; a frame of another length gets an error notification. The C3 shows the P4's
  `Display` / `Print` instead of relaying them. The newest content wins: frames sent faster
  than the screen draws (~10 ms of I2C each) are skipped, so a host can stream an animation
  (100 frames over TCP in 0.8 s). Until a host or the P4 shows something, the C3 shows its
  own status (boot, then the WiFi address).
- The `P4` variants are relayed by the C3: it decodes the frame from the host, re-encodes the
  inner `ToP4` on UART1, and wraps each `FromP4` from UART1 into `FromC3::P4`. Text from the P4
  that is not a frame (boot ROM, panic) is relayed as a `FromP4::Notification`.
- Wire format: `0x00, COBS(postcard(msg)), 0x00`. The leading `0x00` cuts boot and panic text
  off into its own (undecodable) frame. The uploader prints such frames as `[raw]` lines.
  Messages borrow `&[u8]` / `&str` from the receive buffer, so there is no copy and no allocator.
  The largest frame (`proto::MAX_FRAME`) is 4178 bytes.
- **OTA** (`proto::ota`): `Start { image_len, image_crc32, chunk_size }`,
  `Packet { packet_number, total_packets, packet_offset, packet_length, crc32, data }`, `End`,
  `Restart`. Every request gets `Ack { received_packets, expected_packets }` or `Error(&str)`.
  `Ack` with `received == expected` means the image is in flash, has been read back and checked
  against `image_crc32`, and its slot is selected: a restart boots it.
  - I added CRCs (image and per packet) and a check of the image header: magic byte and chip id,
    so a C3 image cannot go into the P4. The spec did not ask for these.
  - Packets go in order, stop-and-wait. While the flash is being written the CPU cannot run code
    from flash, so a UART without flow control would overflow its 128-byte FIFO. Waiting for each
    ACK is the flow control. If an ACK is lost, the host resends the same packet and gets the
    same ACK; nothing is written twice.
  - Each 64 KB block is erased (block erase) when the first packet reaches it, so no single reply
    waits long.
  - Packet size 4096 bytes (`OTA_MAX_CHUNK`): the round trip costs about 15 ms per packet, so
    bigger packets would gain little, and the C3 keeps a few 4 KB frame buffers easily.
  - The P4 link runs at 4 Mbaud (`proto::P4_BAUD`; both UARTs and the CH343 handle it). That is
    the biggest factor for P4 speed: 2 Mbaud gave about 108 KB/s.

## Host links (C3)

The C3 serves three host links at once with the same byte stream of frames
(`0x00, COBS(postcard(ToC3)), 0x00` in, `FromC3` out) and the same request loop
(`c3-sw::host_loop`):

| Link | Details |
|---|---|
| USB-Serial-JTAG | As before. |
| WiFi TCP | Port 3333, unauthenticated, one client at a time: two sockets listen, and a new client takes over from the current one, so a client that vanished cannot lock the next one out. DHCP hostname `ota-c3`. Idle timeout 20 s, keep-alive 5 s, Nagle off. |
| BLE | Nordic UART Service (`6e400001-...`): write the stream to RX (`6e400002`), get notifications on TX (`6e400003`), split at the ATT MTU. Frames and BLE packets are not aligned: the `0x00` delimiters do the framing, as on the other two links. Name `ota-c3`. |

Routing (`c3-sw/src/links.rs`): a reply (OTA ack, command answer) goes only to the link
that sent the request, and waits up to 250 ms for room. The P4's OTA replies go to the link
that sent the last request to the P4. Notifications (ticks, P4 text, status) go to every
open link, and are dropped on a link that has no room for the whole frame, so a slow link
does not stall the others. After a USB write times out (port not open), notifications wait
only 5 ms on USB until a write gets through again.

**Secrets.** `c3-sw/secrets.rs` (gitignored, compiled in with `include!`; `build.rs` stops
the build with a message if it is missing; template `secrets.rs.example`): `WIFI_SSID`,
`WIFI_SSID_CONTAINS`, `WIFI_PASSWORD`, `BLE_PIN`. If `WIFI_SSID_CONTAINS` is not empty, the
C3 scans before every connection attempt and joins the strongest AP whose SSID contains it
(here the `-EXT` extender: −67 dBm, against −84 dBm for the main AP). `WIFI_SSID` is the
fallback. Status notifications report the AP, the channel, the RSSI and the address
(`c3: wifi up, wifi <ip>:3333`), and `info` reports the address too.

**WiFi TX power** is set to 15 dBm (`net::TX_POWER`). esp-radio's default is 5 dBm, and it
warns that some boards fail to authenticate above about 16 dBm.

**BLE security.** Both characteristics, and TX's subscription, need an *authenticated* link
(LE Secure Connections, pass key entry). The C3 declares `DisplayOnly`. trouble-host would
display a random pass key, and the patch adds `set_fixed_pass_key`, so the C3 "displays"
`BLE_PIN` and the phone asks for it. The C3 requests security as soon as a client connects.
Limitations: a fixed pass key is weaker than a random one (someone who records one pairing
can recover it). The C3 does not store bonds yet (no flash storage for them), so the client
pairs again on every connection; on a phone, do not keep it bonded, or remove the bond after
a C3 restart. BLE OTA is allowed, but it is slow: it is not meant to be used.

Test from a phone with a NUS client (e.g. nRF Connect, or any "Serial Bluetooth Terminal" in
NUS mode), or from the host with `tools/nus_test.py` (the uploader has no BLE transport).

`C3_NO_BLE=1 cargo c3` builds without BLE (for measurements).

## Measured (2026-12-08)

| | Result |
|---|---|
| C3 OTA over USB-Serial-JTAG, 120 KB image | 0.5-0.65 s, 190-240 KB/s |
| P4 OTA over CH343 at 4 Mbaud, 84 KB image | 0.68 s, about 150 KB/s while data flows |
| P4 OTA at 2 Mbaud | 0.78 s, about 108 KB/s |
| New firmware boots from the other slot as `PendingVerify` and is confirmed after 3 s | both boards |
| Rollback: restart before confirmation, so the bootloader marks the slot `Aborted` and boots the old firmware | both boards |
| Opening the P4's CH343 port | does not reset the P4 |
| `booted_partition()` on the P4 rev v1.3 (its MMU register read is marked TODO upstream) | correct |

WiFi (2026-12-09, C3 on the `-EXT` AP at −67 dBm, host on the same LAN over WiFi):

| | Result |
|---|---|
| C3 OTA over TCP, 848 KB | 12.5-23 s, 37-68 KB/s, no resends |
| Round trip of a 4 KB frame, BLE on / off | median ~90 ms / ~33 ms, max 0.2-0.5 s |
| Round trip of a 200 B frame | median ~13 ms |
| The same on the main AP at −84 dBm, 5 dBm TX power | lost ARPs, stalls up to 36 s, OTA 7.6 KB/s, frequent failed joins |

WiFi/BLE coexistence (one radio; the blob also keeps modem sleep on while BLE is enabled)
costs about a factor of 2 on big frames. BLE advertising runs at 500-600 ms (default 160 ms)
to take less air time.

BLE (2026-12-09, `tools/nus_test.py` on the host's BlueZ): pairing with the pin gives an
`EncryptedAuthenticated` link, a wrong pin fails with `ConfirmValueFailed`, and Ping, Info,
Print and a full Display frame (written in 20-byte pieces) work. Clients must split writes
at the ATT MTU: the C3 does not accept queued (long) writes.

**Not tested:** the gateway path (`uploader p4 --via-c3 ...`), because the boards are not wired
together. The C3 accepts and forwards such requests. Nothing answers yet.

## Build, flash, use

```sh
./vendor.sh                       # once: patched esp-hal crates for the P4 rev v1.3 (vendor/)
cargo build --release             # host crates (uploader); proto tests: cargo test -p proto

cargo c3                          # build the firmwares (aliases in .cargo/config.toml)
cargo p4
cargo c3-flash                    # first flash over USB: bootloader + partition table + app in ota_0
cargo p4-flash                    # (runner = espflash flash --monitor ... --erase-parts otadata)
```

`cargo build -p c3-sw` from the root does not work: cargo reads `.cargo/config.toml` from the
current directory upwards, not from the package's, so it would build for the host. The aliases
add the target, `-Zbuild-std=core` and (P4) `ESP_HAL_CONFIG_MIN_CHIP_REVISION=100`; the linker
script flags are target-keyed in the root config. Building with `cargo build --release` /
`cargo run --release` inside `c3-sw/` or `p4-sw/` works too. `FW_TAG=v2 cargo c3` puts a tag in
the notifications, so two builds can be told apart after an update.

```sh
U=target/release/uploader
$U c3 monitor                                                   # live notifications
$U c3 ota target/riscv32imc-unknown-none-elf/release/c3-sw      # ELF or .bin; restarts, then monitors
$U p4 monitor
$U p4 ota target/riscv32imafc-unknown-none-elf/release/p4-sw
$U p4 --via-c3 ota ...                                          # through the gateway (once wired)
$U c3 info | ping | restart                                     # also for p4
$U c3 print "hello world"                                       # text on the C3's screen
$U c3 display picture.png [--invert] [--threshold 100]          # image, scaled to 72x40
$U c3 --tcp 10.1.1.51 ota target/riscv32imc-unknown-none-elf/release/c3-sw   # over WiFi
$U p4 --via-c3 --tcp 10.1.1.51 info                             # P4 through the C3, over WiFi
```

Ports are found by USB id: the C3 is Espressif 303a:1001 (`/dev/ttyACM1` here), the P4 is the
CH343 1a86:55d3 (`/dev/ttyACM0`). Use `--port` to override.

## Wiring (for later)

The C3 board's OLED uses GPIO5 (SDA) and GPIO6 (SCL), I2C address 0x3C, so the UART1 TX
moved from GPIO5 to GPIO7.

| C3 | P4 |
|---|---|
| GPIO7 (UART1 TX) | GPIO38 (UART0 RX) |
| GPIO4 (UART1 RX) | GPIO37 (UART0 TX) |
| GND | GND |

## Notes and limitations

- Flash operations block the executor and hold off interrupts. During a C3 self-update, a
  notification from the P4 can be lost in the C3's UART FIFO. This is harmless, because OTA
  replies are stop-and-wait.
- A frame the host does not read stalls the C3's USB FIFO. The C3 drops it after 250 ms, so
  ticks are missing between uploader runs.
- The boot ROM and bootloader of the P4 print at 115200 baud before the app switches UART0 to
  4 Mbaud. That text is garbage at 4 Mbaud and is dropped.
- TCP has no authentication yet: anyone on the LAN can update the C3 and the P4.
- The uploader's `--tcp <host[:port]>` reaches the C3 (and the P4 `--via-c3`) over WiFi.
  Over TCP it waits 15 s before sending a packet again (3 s on serial). It ignores a repeated
  ack of the previous packet, which is what a resent packet produces (before this fix, a
  resend ended the OTA with "unexpected ack").
- `fw-ota` writes the OTA data in two steps when it is blank (first `ota_0`, then the target).
  The reason is that esp-bootloader-esp-idf 0.6 computes sequence number 0 when it selects
  `ota_1` straight from blank OTA data. Sequence numbers start at 1, and both the crate and the
  bootloader decode the slot as `(seq - 1) % count`, which underflows for 0.
