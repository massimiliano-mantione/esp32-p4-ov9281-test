# ota-test: OTA / command / notification protocol for the C3 gateway and the P4 (rev v1.3)

README.md has the design, the protocol, the measurements and the usage: read it first. The P4
uses the patched esp-hal of ../plain-esp32-hal (its README lists the rev < v3 traps).

- Firmwares: `cargo c3` / `cargo p4` (build) and `cargo c3-flash` / `cargo p4-flash` (first
  flash) from the root, or plain `cargo build --release` inside `c3-sw/` / `p4-sw/`.
  `cargo build -p c3-sw` from the root builds for the host and fails. Keep `rustflags` only in
  the root `.cargo/config.toml`: cargo concatenates arrays across config files, so a copy in a
  subfolder config would pass the linker script twice.
- Non-interactive first flash, e.g. P4: `espflash flash --port /dev/ttyACM0 --non-interactive
  --bootloader ../bootloader/bootloader-esp32p4.bin --partition-table ../partitions.csv
  --erase-parts otadata ../target/riscv32imafc-unknown-none-elf/release/p4-sw` (C3: ACM1,
  bootloader-esp32c3.bin, target/riscv32imc-unknown-none-elf). After that, update with
  `target/release/uploader <c3|p4> ota <elf>`, and watch with `uploader <board> monitor --seconds N`.
- The C3 needs `c3-sw/secrets.rs` (gitignored; template `secrets.rs.example`; ../secrets.txt
  has the values). The C3 is built with `-Zbuild-std=core,alloc` (esp-radio needs alloc).
  The C3 (riscv32imc) has no atomic read-modify-write: use load/store, not `fetch_add`/`swap`.
- Ports: C3 = USB-Serial-JTAG 303a:1001, P4 = CH343 1a86:55d3 (ACM numbers follow plug order).
- `proto::P4_BAUD` is shared by the P4 UART0, the C3 UART1 and the uploader: change it, then
  rebuild and reflash all three.
- Inherent sync methods of esp-hal drivers (e.g. `UartTx::flush`) shadow the
  embedded-io-async trait methods: call `Write::flush(&mut tx).await` explicitly.
