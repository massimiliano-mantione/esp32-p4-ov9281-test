/* Memory layout of the ESP32-P4 rev v0.x/v1.x (ECO2 ROM) with the ESP-IDF 2nd-stage bootloader
   built with CONFIG_ESP32P4_SELECTS_REV_LESS_V3 and a 128 KB L2 cache
   (bootloader/bootloader-p4-rev-less-v3.bin).

   esp-hal's own memory.x describes rev v3.x, where the L2 cache sits at the BOTTOM of the
   768 KB L2MEM and the ROM reserves its top. On rev < v3 it is the other way round
   (see ESP-IDF components/esp_system/ld/esp32p4/memory.ld.in, REV_LESS_V3 branch):

     0x4FF00000 .. 0x4FF2BBD0   RAM: code copied to RAM, .data, .bss, stack     (sram_low)
     0x4FF2BBD0 .. 0x4FF3ABD0   2nd-stage bootloader (free once the app runs)   (dram2_seg)
     0x4FF3ABD0 .. 0x4FF40000   ROM bss/data/stack: never touch
     0x4FF40000 .. 0x4FFA0000   HIGH: frame buffer and heap (NOLOAD only)       (sram_high)
     0x4FFA0000 .. 0x4FFC0000   L2 cache (128 KB, set by the bootloader)
*/
MEMORY
{
    RAM : ORIGIN = 0x4FF00000, LENGTH = 0x4FF2BBD0 - 0x4FF00000

    /* The bootloader runs from here while it loads the app: only usable for NOLOAD data. */
    dram2_seg ( RW ) : ORIGIN = 0x4FF2BBD0, LENGTH = 0x4FF3ABD0 - 0x4FF2BBD0

    /* Above the ROM-reserved region, below the L2 cache: NOLOAD data only (the bootloader of
       rev < v3 only loads segments into sram_low). */
    HIGH ( RW ) : ORIGIN = 0x4FF40000, LENGTH = 0x4FFA0000 - 0x4FF40000

    /* External flash (XIP via cache); +0x20 skips the IDF app image header. */
    ROM : ORIGIN = 0x40000000 + 0x20, LENGTH = 0x400000 - 0x20

    /* LP SRAM; the end (from 0x5010FA80) is LP ROM data/stack, the first 0x100 bytes are kept
       free as in esp-hal's memory.x. */
    RTC_FAST : ORIGIN = 0x50108000 + 0x100, LENGTH = 0x5010FA80 - 0x50108000 - 0x100
}
