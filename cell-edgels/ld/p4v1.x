/* Top-level linker script: esp-hal's linkall.x for the ESP32-P4, with the rev < v3 memory map
   (memory_p4v1.x instead of esp-hal's memory.x) and a HIGH region for big NOLOAD buffers. */
INCLUDE "memory_p4v1.x"

/* esp-hal region aliases */
REGION_ALIAS("ROTEXT", ROM);
REGION_ALIAS("RODATA", ROM);

REGION_ALIAS("RWTEXT", RAM);
REGION_ALIAS("RWDATA", RAM);

REGION_ALIAS("RTC_FAST_RWTEXT", RTC_FAST);
REGION_ALIAS("RTC_FAST_RWDATA", RTC_FAST);

/* riscv-rt v0.16+ region aliases (required by upstream riscv-rt link.x) */
REGION_ALIAS("REGION_TEXT", ROM);
REGION_ALIAS("REGION_RODATA", ROM);
REGION_ALIAS("REGION_DATA", RAM);
REGION_ALIAS("REGION_BSS", RAM);
REGION_ALIAS("REGION_HEAP", RAM);
REGION_ALIAS("REGION_STACK", RAM);

INCLUDE "esp32p4.x"
INCLUDE "hal-defaults.x"

/* Statics marked #[link_section = ".high_ram"] (uninitialised: never read before written). */
SECTIONS {
  .high_ram (NOLOAD) : ALIGN(64) {
    *(.high_ram .high_ram.*)
  } > HIGH
}

/* Statics marked #[link_section = ".dram2"]: the 2nd-stage bootloader's area, free once the app
   runs (uninitialised: never read before written). */
SECTIONS {
  .dram2 (NOLOAD) : ALIGN(16) {
    *(.dram2 .dram2.*)
  } > dram2_seg
}
