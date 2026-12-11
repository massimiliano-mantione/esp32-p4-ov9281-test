// Helpers for src/bin/spike_embassy.rs: check that the 8 PIE q registers survive awaits,
// interrupts and the esp-rtos scheduler on the camera core.
    .text

// void pie_load_all(const uint8_t *src128);  q0..q7 = 128 bytes at src (16-byte aligned)
    .global pie_load_all
    .type pie_load_all, @function
    .balign 4
pie_load_all:
    esp.vld.128.ip  q0, a0, 16
    esp.vld.128.ip  q1, a0, 16
    esp.vld.128.ip  q2, a0, 16
    esp.vld.128.ip  q3, a0, 16
    esp.vld.128.ip  q4, a0, 16
    esp.vld.128.ip  q5, a0, 16
    esp.vld.128.ip  q6, a0, 16
    esp.vld.128.ip  q7, a0, 16
    ret
    .size pie_load_all, . - pie_load_all

// void pie_store_all(uint8_t *dst128);  128 bytes at dst = q0..q7
    .global pie_store_all
    .type pie_store_all, @function
    .balign 4
pie_store_all:
    esp.vst.128.ip  q0, a0, 16
    esp.vst.128.ip  q1, a0, 16
    esp.vst.128.ip  q2, a0, 16
    esp.vst.128.ip  q3, a0, 16
    esp.vst.128.ip  q4, a0, 16
    esp.vst.128.ip  q5, a0, 16
    esp.vst.128.ip  q6, a0, 16
    esp.vst.128.ip  q7, a0, 16
    ret
    .size pie_store_all, . - pie_store_all
