# ota-test: OTA, commands and notifications for the C3 gateway and the P4

```text
  host  <-- USB serial (later TCP / BLE) -->  ESP32-C3  <-- UART1 / UART0, 4 Mbaud -->  ESP32-P4
         proto::c3::{ToC3, FromC3}                      proto::p4::{ToP4, FromP4}
```

Both firmwares use plain esp-hal 1.2.3 and Embassy (through `esp-rtos` 0.4). The P4 is a
rev v1.3, so it uses the patched esp-hal crates and the rev < v3 memory map of
`../plain-esp32-hal` (see its README).

| Crate | What |
|---|---|
| `proto` | `no_std` message enums (serde + postcard), COBS framing, image header check. Unit tests: `cargo test -p proto`. |
| `fw-ota` | Firmware side of the OTA protocol, shared by both firmwares: partition table, slot selection, erase/write/verify, OTA data, boot confirmation. |
| `c3-sw` | C3 firmware: host link on USB-Serial-JTAG, C3 OTA, gateway to the P4 on UART1, 1 Hz notification. |
| `p4-sw` | P4 firmware: link on UART0, P4 OTA, 1 Hz notification. |
| `uploader` | Host CLI: OTA, commands, live notifications, for both boards. |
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
```

Ports are found by USB id: the C3 is Espressif 303a:1001 (`/dev/ttyACM1` here), the P4 is the
CH343 1a86:55d3 (`/dev/ttyACM0`). Use `--port` to override.

## Wiring (for later)

| C3 | P4 |
|---|---|
| GPIO5 (UART1 TX) | GPIO38 (UART0 RX) |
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
- TCP and BLE transports are not written yet. `c3-sw::host_loop` is generic over
  `embedded_io_async::Read`, and the framing is transport-independent.
- `fw-ota` writes the OTA data in two steps when it is blank (first `ota_0`, then the target).
  The reason is that esp-bootloader-esp-idf 0.6 computes sequence number 0 when it selects
  `ota_1` straight from blank OTA data. Sequence numbers start at 1, and both the crate and the
  bootloader decode the slot as `(seq - 1) % count`, which underflows for 0.
