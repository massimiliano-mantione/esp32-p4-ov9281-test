# OV9281 vision firmware on plain esp-hal (ESP32-P4 rev v1.3, bare metal)

Port of `../with-esp-idf` (read its CLAUDE.md for the robot, optics, ring format and sensor
facts: all still apply) to esp-hal 1.2.3 without ESP-IDF or an RTOS. README.md has the
results, the layout, and the list of rev < v3 problems and their fixes: read it first.

## Program structure
- Core 0 (`main`): init (360 MHz clocks, heap, ring encoder, LDO, sensor, alarm), starts core 1,
  then CSI/ISP/DMA and streaming, then `report_loop` (1 s report, previews every 10 reports).
  It runs all three interrupt handlers (`on_dma`, `on_alarm`, `on_csi_error`), at one priority
  (`ISR_PRIORITY`): they never nest, which is what makes `SCHEDULE` safe without a lock.
- Core 1 (`processing_core`): enables PIE (CSR 0x7F2), runs `check_ring_encoder` and
  `benchmark_ring_encoder`, sets `PROCESSING_READY`, then busy-polls `READY` and processes
  sections. Previews pass through `PREVIEW_STATE` (IDLE -> WANTED -> READY), no mutex.
- Time base: SYSTIMER unit 0 via `esp_hal::time::Instant` (us); the section alarm is SYSTIMER
  comparator 2 in `camera.rs` (ticks = us * 16).
- Memory: frame buffer (256000 B) and 128 KB heap in `.high_ram` (0x4FF40000..0x4FFA0000), 100 KB
  heap in `.bss` (registered first: the ring encoder's 77 KB go there), core 0 stack = rest of
  the low RAM (~35 KB), core 1 stack 16 KB static.

## Build, flash, run
- `./vendor.sh` once (patched crates into gitignored `vendor/`), then `cargo run --release`.
- Non-interactively: `scratchpad/flash.sh <logname> [seconds]` (gitignored: builds, flashes with
  the rev < v3 bootloader, captures the monitor to `scratchpad/<logname>.log`). Flashing takes
  ~15 s; the first report comes ~1.5 s after boot.
- Plain `espflash` without a terminal needs `--port /dev/ttyACM0 --non-interactive`.

## Traps (learned the hard way)
- Anything esp-hal does may assume rev v3: check against ESP-IDF's `hw_ver1` register headers
  and its `CONFIG_ESP32P4_SELECTS_REV_LESS_V3` code paths before trusting it.
- The vendored crates are patched: never `cargo update` them away; after editing `vendor/`,
  regenerate `patches/` (README.md) or the change is lost on the next `./vendor.sh`.
- Hardware data watchpoints (esp-hal's stack guard) make PIE loads/stores ~1.4x slower: keep
  `ESP_HAL_CONFIG_STACK_GUARD_MONITORING=false`.
- `println!`/`log` take a cross-core spinlock: never print from an interrupt handler (it would
  deadlock if it interrupted a print on the same core). The panic handler prints without it.
- After editing `asm/ring_pie.S` cargo rebuilds it (build.rs `rerun-if-changed`); disassembling
  our ELF shows wrong PIE mnemonics because `.riscv.attributes` is stripped (the bytes are fine).
- The CSI host's registers fault (store access fault) until the bridge enables its clock.
- A SYSTIMER comparator left at target 0 fires as soon as it is enabled: `alarm_init` loads a
  far-future target first.
