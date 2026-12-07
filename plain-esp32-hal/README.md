# OV9281 ring-encoder firmware on plain esp-hal (ESP32-P4 rev v1.3)

A port of `../with-esp-idf` (ESP-IDF + FreeRTOS) to bare-metal Rust on
[esp-hal](https://github.com/esp-rs/esp-hal) 1.2.3: no ESP-IDF, no RTOS. It keeps the original's
sensor mode (640x400 2x2-binned RAW8 at 232.7 fps), section pipeline and checks, PIE ring
encoder, report and previews.

This document records everything found while doing the port: the results, how to build, the
design, every problem met on the board (symptom, cause, how it was found, fix), the hypotheses
that measurements ruled out, and the open caveats. Every fact below was observed on this board
(ESP32-P4 rev v1.3, ECO2 ROM `esp32p4-eco2-20240710`, 40 MHz crystal, 32 MB flash) unless it
is marked as coming from ESP-IDF's sources.

## 1. Results

Measured on the board, against the existing `../with-esp-idf` build flashed on the same day:

| | plain esp-hal | ESP-IDF |
|---|---|---|
| frame rate (1 s windows) | 232-233 fps | 232.7 fps |
| dropped frames, torn / early / skipped sections, CSI errors | 0, 0 / 0 / 0, 0 | 0, 0 / 0 / 0, 0 |
| ring encoder, whole frame (start-up benchmark) | 1279 us (21.8 cycles/pixel) | 1272 us (21.7) |
| profile: bin (cache hot) / horizontal / encode | 243 (172) / 310 / 765 us | 252 (166) / 311 / 770 us |
| ring encoder while streaming | 1261 us/frame | 1265 us/frame |
| core 1 load while streaming | 30.1 % (323 us/section) | 31 % (334 us/section) |
| latency, last pixel in memory -> frame processed (avg / max) | 344 / 346 us | 367 / 375 us |
| latency, section ready -> processing starts (max) | 4-5 us | 17-18 us |

The PIE self-test (the PIE kernels against the scalar reference: 6 synthetic frames, both bin
factors) passes, and the ASCII previews (raw image, ring gray level, ring gradient) print every
10 s. A 75 s and a 40 s run after the final clean-up showed no fault.

## 2. Build and run

Requirements:
- the nightly toolchain pinned in `rust-toolchain.toml` (the build uses `build-std`);
- `espflash`;
- Espressif's `riscv32-esp-elf-gcc`, for the PIE assembly. `build.rs` looks for it in `$ESP_GCC`,
  then on `PATH`, then in the ESP-IDF tools that `../with-esp-idf` installed in its `.embuild`.

```sh
./vendor.sh            # once: patched esp-hal / esp-sync / esp-rom-sys in vendor/ (gitignored)
cargo run --release    # build, flash with the rev < v3 bootloader, open the monitor
```

Without a terminal, `espflash` needs `--port` and `--non-interactive`:

```sh
espflash flash --port /dev/ttyACM0 --monitor --non-interactive \
  --bootloader bootloader/bootloader-p4-rev-less-v3.bin \
  target/riscv32imafc-unknown-none-elf/release/plain-esp32-hal
```

Flashing takes about 15 s; the first report comes about 1.5 s after boot.

`vendor.sh` takes the three crates from cargo's download cache, or else from crates.io. It checks
their SHA-256, keeps pristine copies in `vendor/orig/` and applies `patches/*.patch` to the copies
in `vendor/`, which `Cargo.toml` uses through `[patch.crates-io]`. To change a patch, edit the
crate in `vendor/`, then regenerate the patch against `vendor/orig/`
(`cd vendor && diff -ruN orig/<crate> <crate>`, with `a/` and `b/` path prefixes). Otherwise the
next `./vendor.sh` loses the change.

## 3. Layout

| Path | Contents |
|---|---|
| `src/main.rs` | The pipeline, ported from `../with-esp-idf/src/main.rs`; its module doc lists the differences. |
| `src/camera.rs` | Register-level replacement for esp_ldo, esp_cam_ctlr (CSI) and esp_isp: MIPI PHY LDO, CSI host + D-PHY, CSI bridge, ISP bypass, DW-GDMA, SYSTIMER comparator 2, L1 cache sync. |
| `src/sensor.rs` | OV9281 over I2C (SCCB), with esp_cam_sensor's `MIPI_2lane_24Minput_RAW8_640x400_100fps` table copied verbatim. |
| `src/ring.rs`, `asm/ring_pie.S` | The ring encoder. The assembly is byte-for-byte the original. `ring.rs` differs only in allocation (esp-alloc instead of `heap_caps_*`) and imports. |
| `src/fmath.rs` | `sqrt`, `floor`, `ceil`, `round`, `sin` for `f32` through libm: `core`'s `f32` lacks them (they live in `std`). |
| `src/console.rs` | UART console on the ROM's `uart_tx_one_char`, `println!`, `log` backend, panic handler. |
| `build.rs` | Linker search path; assembles `ring_pie.S` with Espressif GCC into `libring_pie.a`. |
| `ld/p4v1.x`, `ld/memory_p4v1.x` | esp-hal's `linkall.x` with the rev < v3 memory map, plus a `.high_ram` NOLOAD section. |
| `bootloader/bootloader-p4-rev-less-v3.bin` | ESP-IDF's 2nd-stage bootloader built for rev < v3, copied from the `../with-esp-idf` build. |
| `patches/`, `vendor.sh` | The esp-hal, esp-sync and esp-rom-sys fixes for rev < v3. |

## 4. Design of the port

How the parts of ESP-IDF / FreeRTOS that the original used were replaced:

- **Cores and tasks.** The original ran its processing task on core 1 (priority 20, woken by task
  notifications) and its main task on core 0. Here core 1 is started with esp-hal's
  `CpuControl::start_app_core` (16 KB static stack); the returned guard must stay alive, because
  dropping it parks the core. Core 1 does nothing but processing: it enables the PIE, runs the
  self-test and the benchmark, sets `PROCESSING_READY`, then busy-polls the `READY` section
  counter. Core 0 does the start-up, all interrupt handlers and the 1 s report.
- **Interrupts.** The three handlers (`on_dma`: DW-GDMA frame done; `on_alarm`: SYSTIMER
  comparator 2; `on_csi_error`) are bound with `esp_hal::interrupt::bind_handler` on core 0, all
  at one priority (`ISR_PRIORITY`). Because they never preempt each other, the frame `Schedule`
  needs no lock (the original used `interrupt::free`).
- **Time base.** SYSTIMER unit 0 through `esp_hal::time::Instant` (1 us resolution, 16 MHz
  ticks) replaces the 1 MHz GPTimer. The section alarm is SYSTIMER comparator 2, one-shot on
  unit 0, written directly (`camera::alarm_set`, ticks = us x 16).
- **Previews.** The original's `Mutex<Option<...>>` is replaced by an atomic handoff
  (`PREVIEW_STATE`: IDLE -> WANTED by core 0 -> READY by core 1 after filling the static buffers
  -> IDLE by core 0 after printing). Whoever moved the state last owns the buffers.
- **Errors.** `Result<_, String>` instead of `EspError`.
- **Cache maintenance.** `esp_cache_msync` is replaced by the ROM's `Cache_Invalidate_Addr` and
  `Cache_WriteBack_Addr` on `CACHE_MAP_L1_DCACHE` (1 << 4). The L1 data cache is shared by both
  cores. The DMA interrupt does not invalidate the whole frame as ESP-IDF's driver does: each
  section is invalidated right before it is processed.
- **Console.** A cross-core spinlock (`AtomicBool`) serialises messages. A critical section
  would mask interrupts for the ~0.4 s that a preview takes at 115200 baud, and the pipeline's
  interrupts run on the printing core. Consequence: never print from an interrupt handler (it
  would wait forever if it interrupted a print on its own core). The panic handler prints without
  the lock.
- **Waiting on core 0.** `idle_us()` spins on the `mcycle` CSR only and checks its condition
  every 50 us, so core 0's waits touch neither memory nor the SYSTIMER (whose read handshake both
  cores use).
- **Memory.** The original needed `heap_caps_calloc` with internal + DMA capabilities. Here:
  - frame buffer: a 64-byte aligned static of 256000 B in `.high_ram` (0x4FF40000), zeroed at
    start-up;
  - heap: 100 KB static in `.bss`, registered first so that the ring encoder's 77 KB land there,
    plus 128 KB in `.high_ram`;
  - core 0 stack: the rest of the low RAM (~35 KB); core 1 stack: 16 KB static.

## 5. Problems met on the board, and their fixes

esp-hal 1.2 supports the ESP32-P4 only from rev v3.0 (ECO5 ROM, "ESP32-P4 revisions below v3.0
are not supported"). Each item below was a hang, a crash or a wrong result on this rev v1.3
board. Items 1-8 are about running esp-hal at all; 9-13 came up in the camera pipeline.

### 1. Chip revision check
- **Symptom:** `esp_hal::init` refuses the chip.
- **Fix:** `ESP_HAL_CONFIG_MIN_CHIP_REVISION=100` (`.cargo/config.toml`).

### 2. Bootloader
- **Cause:** espflash's bundled P4 bootloader targets rev v3.
- **Fix:** flash with ESP-IDF's bootloader built with `CONFIG_ESP32P4_SELECTS_REV_LESS_V3`,
  passed with `--bootloader` (already in the cargo runner). It sets up a 128 KB L2 cache.

### 3. Memory map
- **Symptom:** after the bootloader, nothing printed, then an LP watchdog reset.
- **Cause:** on rev < v3 the 128 KB L2 cache is at the *top* of the 768 KB L2MEM
  (0x4FFA0000..0x4FFC0000); on v3 it is not. esp-hal's (v3) memory map put the stack inside the
  cache.
- **Fix:** `ld/memory_p4v1.x`:

  | Region | Range | Use |
  |---|---|---|
  | `RAM` | 0x4FF00000..0x4FF2BBD0 | app `.data`, `.bss`, core 0 stack |
  | `dram2_seg` | 0x4FF2BBD0..0x4FF3ABD0 | (the bootloader's own load area) |
  | (reserved) | 0x4FF3ABD0..0x4FF40000 | ROM data |
  | `HIGH` | 0x4FF40000..0x4FFA0000 | `.high_ram`: NOLOAD only, because the bootloader runs from here while loading the app |
  | L2 cache | 0x4FFA0000..0x4FFC0000 | not usable |

### 4. ROM function tables (esp-rom-sys patch)
- **Symptom:** formatting a `u64` printed garbage, then crashed.
- **Cause:** esp-rom-sys links the ECO5 ROM tables. The ECO2 ROM has its libgcc and rvfp helpers
  at other addresses (`__udivdi3` is 0x4fc00844 on ECO2, 0x4fc00838 on ECO5).
- **Fix:** `rom-functions.x` includes the eco0-4 tables (`esp32p4.rom.ld`,
  `esp32p4.rom.libgcc.ld`, `esp32p4.rom.rvfp.ld`), and `syscall_table_ptr` = 0x4ff3ffe4 (ECO5:
  0x4ffbffe4). The addresses used here (`Cache_Invalidate_Addr` 0x4fc003e4,
  `Cache_WriteBack_Addr` 0x4fc003f4, `ets_set_appcpu_boot_addr` 0x4fc000a8, `uart_tx_one_char`)
  are the same in both tables.

### 5. Console
- **Symptom:** esp-println hung on the first character.
- **Cause:** its P4 path calls the ROM's `uart_tx_one_char2`, which never returns on ECO2.
- **Fix:** `console.rs` calls the ROM's `uart_tx_one_char`, with the UART as the bootloader left
  it (115200 baud).

### 6. CLIC threshold (esp-sync and esp-hal patches)
- **Symptom:** an illegal-instruction exception at `csrrw 0x347` in esp-sync's critical section.
- **Cause:** rev < v3 has no `mintthresh` CSR. ESP-IDF (`soc/esp32p4/include/soc/clic_reg.h`,
  `riscv/include/riscv/csr_clic.h`) uses the memory-mapped `CLIC_INT_THRESH_REG` (0x20800008,
  each core sees its own) and keeps the threshold in its **upper byte** (bits 31:24,
  `CLIC_CPU_INT_THRESH_S` = 24). `mintstatus` is CSR 0x346, not 0xFB1.
- **Fix:**
  - esp-sync: the P4-specific critical section (a workaround for a v3 Zcmp bug, built on
    `mintthresh`) is disabled, so the plain RISC-V `mstatus.MIE` path is used. Our target does
    not use Zcmp.
  - esp-hal `clic.rs`: `mintthresh` reads and writes bits 31:24 of 0x20800008, with a read-back
    after the write; `mintstatus` is CSR 0x346.
- **Note:** my first version of this patch used the low byte. It compiled and booted, but the
  threshold never changed and the level read back was wrong, which fed into problem 7.

### 7. Interrupt dispatch: the first interrupt froze the core (esp-hal patch)
- **Symptom:** core 0 stopped dead at the first interrupt of any kind (a single test alarm was
  enough). No panic, no output; core 1 kept running. The handler counters stayed at 0.
- **How it was found:** a temporary `ets_printf` probe in esp-hal's `handle_interrupts`, plus a
  dump of the CLIC registers. Interrupt line 17 had `CLIC_INT_CTRL` = 0x3fc10101: level byte 0x3F
  (priority 2, as configured), attributes 0xC1 (hardware vectored), enabled, pending. Source 55
  (SYSTIMER target 2) was mapped to line 17. Yet `mintstatus` read 0x7f000000: `mil` = 0x7F, which
  is 0x3F shifted left by one bit (plus one). `CLIC_INT_CONFIG` read 3 (`mnlbits` = 3) and
  `CLIC_INT_INFO` 0x00600030 (3 control bits implemented).
- **Cause:** esp-hal's CLIC dispatcher takes the level from `mintstatus.mil` (0x7F decodes as
  priority 4). It then calls only handlers whose line has that priority. None matched, so nothing
  was called, the level-triggered source stayed asserted and the interrupt re-entered forever.
  ESP-IDF never reads `mil` on rev < v3, which is why it does not hit this.
- **Fix:**
  - `handle_interrupts` uses the priority configured for the CPU interrupt line being taken
    (`cpu_intr.level()`) instead of `current_runlevel()`;
  - `mil()` undoes the shift (`>> 1`). This rests on the one observed value, and dispatch no
    longer depends on it.

### 8. CPU clock at 360 MHz
- **Cause:** esp-hal's P4 presets are 400 / 200 / 100 MHz (v3); rev v1 runs at 360.
- **Fix:** `main.rs` passes a custom `ClockConfig`, with the same dividers ESP-IDF uses for 360 MHz
  on rev < v3 (`rtc_clk.c`):
  - CPLL 360, CPU root CPLL, CPU /1 = 360, memory /2 = 180, system /1, APB /2 = 90;
  - IOMUX function clock from PLL_F80M; MPLL left alone.
- **Pitfall:** the LP fast/slow clocks must be given (`RcFast`, `RcSlow`); `None` panics in
  `ClockTree::with(lp_slow_clk_config)`.
- **Verified on the board:**
  - `mcycle` counted against the SYSTIMER gives 360 MHz;
  - the dividers read back as ESP-IDF sets them (`ROOT_CLK_CTRL0..3` = 0, 1, 0x10000, 0).

### 9. CSI host registers fault until the CSI bridge is claimed
- **Symptom:** store access fault, `mtval` = 0x5009f040 (`PHY_SHUTDOWNZ`), on the first CSI host
  write. This happened even though the host's bus clock (`SOC_CLK_CTRL1` bit 11) and reset
  (`HP_RST_EN0` bit 27) were correct.
- **Cause:** the CSI host is clocked through the CSI bridge (`HOST_CTRL.csi_enableclk`, bridge
  offset 0x40). ESP-IDF claims the bridge (`mipi_csi_brg_claim`) before `mipi_csi_hal_init`.
- **Fix:** `csi_bridge_claim()` (bridge bus clock, reset pulse, `csi_enableclk`) runs first.

### 10. SYSTIMER comparator enabled at target 0
- **Cause:** a comparator whose target is still 0 matches as soon as it is enabled.
- **Fix:** `alarm_init` loads a far-future target before setting `target2_work_en`.

### 11. D-PHY frequency range
- **Pitfall:** I first wrote the `hsfreqrange` table from memory and got it wrong (0x06 for 400
  Mbps).
- **Fix:** the table is now copied from ESP-IDF's
  `esp_hal_cam/esp32p4/mipi_csi_periph.c`: 400-449 Mbps -> 0x25, written as 0x25 << 1 to D-PHY
  test register 0x44.

### 12. Stack-guard watchpoint makes the PIE 1.4x slower
- **Symptom:** the stream worked, but the ring encoder took 1.81 ms per frame against ESP-IDF's
  1.27 ms. All three kernels were ~1.4x slower (bin 314-325, horizontal 430, encode 1102-1107
  us), and the core 1 load was 42.8 % instead of 31 %.
- **Cause:** esp-hal arms a hardware data watchpoint on the stack guard by default. While a data
  trigger is armed, the PIE's loads and stores run ~1.4x slower. Scalar loads, stores and ALU
  code were not measurably affected (see section 6).
- **Fix:** `ESP_HAL_CONFIG_STACK_GUARD_MONITORING=false` (`.cargo/config.toml`). The encoder then
  takes 1258-1279 us per frame.
- **Cost:** stack overflows are no longer caught.

### 13. LDO calibration differs from the nominal values
- **Observation:** the MIPI PHY LDO (channel 3, 2500 mV) uses the eFuse calibration
  (`EFUSE_RD_MAC_SYS_3`: K, Vos, C), exactly as ESP-IDF's `ldo_ll` does. On this chip the search
  picks `dref` 12, `mul` 4; the nominal values without calibration would be `dref` 9, `mul` 6.
- **Result:** the stream runs with 0 CSI errors, so the calibrated setting is kept.

## 6. Performance investigation: what was ruled out

Problem 12 took several experiments to find. Each hypothesis below was tested on the board and
ruled out, which is useful to know if performance ever diverges again:

| Hypothesis | Test | Result |
|---|---|---|
| CPU not really at 360 MHz | `mcycle` against the SYSTIMER over 10 ms; read the divider registers | 360 MHz, same dividers as ESP-IDF |
| Code executing from flash (XIP) is slower | Kernels moved to RAM (`.rwtext`) | No change (1809 us) |
| Different machine code | Disassembly of both ELFs | Byte-identical kernels, same 8-byte alignment (objdump decodes ours differently only because `.riscv.attributes` is stripped) |
| Heap in the upper L2MEM region is slower | Encoder buffers moved to low RAM (`.bss` heap) | No change (1814 us) |
| Core 1 started differently by esp-hal | Benchmark run on core 0 as well | Same on both cores |
| Core 0 polling memory steals L1 bandwidth | Core 0 waits on `mcycle` only | No change (1812 us) |
| L1 data cache not caching internal RAM | Pointer chase (64-byte stride) through the cached address and the non-cacheable alias (+0x40000000) | 5 cycles/load cached vs 14 uncached: cache works |
| Slow loads or stores in general | Scalar micro-benchmarks | ALU 1.11 cycles/instruction; L1 load and store loops ~6 cycles per 4-instruction iteration; cache misses cheap |
| ESP-IDF's figures inflated by a slow GPTimer (its µs come from a GPTimer, its fps from esp_timer) | TIMG0 timer 0 from PLL_F80M / 80, as ESP-IDF sets it up, against the SYSTIMER | 100005 counts in 100005 us: accurate |
| MHCR (branch prediction) or PIE enable differ | Read MHCR; read ESP-IDF's sources | MHCR = 0x1030 (RS, BFE, BTB) in both; PIE enabled by CSR 0x7F2 = 1 in both |
| Stale baseline in the original CLAUDE.md | Flashed the existing ESP-IDF build (newer than its sources) | 1272 us confirmed |
| **Hardware data watchpoint armed** | `ESP_HAL_CONFIG_STACK_GUARD_MONITORING=false` | **1258 us: the cause** |

## 7. Checked and found identical on rev v1 and v3

These were checked against ESP-IDF's `soc/esp32p4/register/hw_ver1` and `hw_ver3` headers, or
read on the board:
- PMU `CPU_SW_STALL` (0x200) and its stall-code fields, used by esp-hal to start and park core 1.
- Interrupt matrix: status registers from 0x200; map registers for DW-GDMA (0x60, source 25),
  SYSTIMER target 2 (0xDC, source 55), CSI bridge (0x154), CSI (0x15C). The PAC's
  interrupt names and numbers are valid on v1.
- CLIC per-interrupt control registers (0x20801000 + 4n) and `CLIC_INT_CONFIG` layout (`mnlbits`
  in bits 3:0).
- HP_SYS_CLKRST root clock dividers (`ROOT_CLK_CTRL0..3`) and the clock and reset bits used for
  CSI, ISP and DW-GDMA (`SOC_CLK_CTRL0` 0x14, `SOC_CLK_CTRL1` 0x18, `REF_CLK_CTRL1/2` 0x28/0x2C,
  `PERI_CLK_CTRL03/25/26` 0x3C/0xA8/0xAC, `HP_RST_EN0` 0xC0).
- The CSI host (DesignWare CSI-2) and the DW-GDMA register layouts.
- The ROM addresses used by `camera.rs`, `console.rs` and esp-hal's core 1 start-up.

Rev v1 specific (`hw_ver1` layouts used in `camera.rs`): CSI bridge, ISP, PMU LDO registers. The
CSI bridge's color conversion does not exist on v1 (RAW8 in, RAW8 out needs nothing).

## 8. Camera driver: register sequence

`camera.rs` reproduces what ESP-IDF v6.1 does for the original, in this order:

1. **LDO** (`esp_ldo_acquire_channel`, channel 3 -> PMU registers 0x1C0/0x1C4):
   1. current limit on;
   2. `dref` and `mul` from the calibrated search;
   3. `tieh` = 0, software-owned (`force_tieh_sel`), `tieh_sel` = 0;
   4. `en_vdet`, then `xpd`;
   5. current limit off.
2. **CSI bridge claim:** bus clock, reset, `csi_enableclk` (see problem 9).
3. **CSI host + D-PHY** (`mipi_csi_hal_init`):
   1. host bus clock and reset; D-PHY configuration clock from PLL_F20M;
   2. shut down and reset the PHY and the host;
   3. test-interface clear; `hsfreqrange` written to test register 0x44;
   4. release the PHY and the host;
   5. 2 lanes; virtual-channel extension disabled (`VC_EXTENSION` = 1); no scrambling.
4. **CSI bridge configuration:**
   - frame 640 x 400;
   - flow-control almost-full threshold 960;
   - no byte swap;
   - DMA burst length 512;
   - data types 0x12..0x2F.
5. **DW-GDMA channel 0:**
   - controller: clocks, reset, `dmac_en` + `int_en`;
   - flow: peripheral-to-memory with the CSI as flow controller, hardware handshake, peripheral
     1, priority 1, 5 outstanding requests per side;
   - status fetch address 0x50104000;
   - widths and bursts: source fixed on master 0, destination incrementing on master 1, 64-bit
     transfers, 512-item bursts, AXI burst length 16;
   - block size 32000 x 8 bytes;
   - only `DMA_TFR_DONE` signalled. On it, the interrupt handler restarts the channel on the
     same buffer.
6. **CSI host error interrupts:** clear, then unmask (masks 0x3, 0x3, 0xFFFF x 6, 0x30003).
7. **ISP in bypass** (`esp_isp_new_processor` with `bypass_isp`):
   - clock: PLL_F240M / 3 = 80 MHz;
   - input from CSI, `mipi_data_en`;
   - frame 399 / 159 (rows - 1, width / 4 - 1);
   - no line-sync packets.
8. **Start:** arm the DMA block, enable the bridge, then sensor streaming (0x0100 = 1).

Sensor: the esp_cam_sensor table is loaded verbatim, with a 5 ms delay after the 0x0103 soft
reset; the table ends by starting the stream. The program then puts the sensor in standby and
writes:
- HTS 728, VTS 471;
- exposure 200 lines (20-bit, 1/16 line units, 0x3500..0x3502);
- gain 0x80 (0x3509).

Chip ID 0x9281 (0x300A/0x300B); the sensor answers at 0x60 and 0x70, not at 0x10. I2C runs at
400 kHz on GPIO 7 (SDA) / 8 (SCL).

## 9. Open caveats

- **Stack overflow detection:** with the stack guard off (problem 12), overflows are not
  caught. The core 0 stack is ~35 KB, and the original ran its main task in 8 KB.
- **`mil` decoding:** the shift correction in `mil()` (problem 7) is based on one observed value.
  Nothing in this program depends on it.
- **Build warning:** turning off the stack guard leaves one dead-code warning inside the patched
  esp-hal (`watchpoint_hit`). It is harmless.
- **Systimer reads from both cores:** both cores read the SYSTIMER (unit 0 update/valid
  handshake): core 1 a few times per section, core 0 rarely. esp-hal accepts this ("worst case,
  an older time stamp"). No problem was seen, but it is a shared-hardware handshake.
- **Patched dependencies:** the three crates must stay at esp-hal 1.2.3, esp-sync 0.3.0 and
  esp-rom-sys 0.1.5 while the patches target them.
