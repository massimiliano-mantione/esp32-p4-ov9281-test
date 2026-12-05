// 3x3 Sobel edge magnitude of one image row with the ESP32-P4 PIE (128-bit SIMD) instructions.
// Same result as `sobel_row` in src/main.rs: (|Gx| + |Gy|) / 4 saturated to 255, 0 in the first
// and last column.
//
// void sobel_row_pie(const uint8_t *rows, uint8_t *out, int16_t *scratch, uint32_t w);
//   rows:    3 contiguous rows of w bytes (above, at, below), 16-byte aligned
//   out:     w bytes, 16-byte aligned
//   scratch: 2 * (w + 16) int16_t, 16-byte aligned (contents ignored and clobbered)
//   w:       a multiple of 16, >= 16
//
// Pass 1 (vertical), 16 pixels per step: s = above + 2 at + below, d = below - above, as int16 in
// scratch (s, then d), each with 8 lanes of padding on both sides.
// Pass 2 (horizontal), 8 pixels per step: Gx = s(x+1) - s(x-1), Gy = d(x-1) + 2 d(x) + d(x+1).
// The neighbours come from esp.src.q, which extracts 16 bytes at offset SAR_BYTE from the 32-byte
// concatenation of two registers: offset 14 gives lanes x-1..x+6, offset 2 lanes x+1..x+8.
// The magnitude is clamped to 0..1023 and shifted right by 2 with esp.vsr.s32 (32-bit lanes: the
// bits shifted into the top of the lower 16-bit lane do not reach its low byte), then esp.vunzip.8
// keeps the low byte of each lane.
//
// PIE instructions only take x8..x15 (s0, s1, a0..a5) as scalar operands.

    .text
    .global sobel_row_pie
    .type sobel_row_pie, @function
    .balign 4
sobel_row_pie:
    addi    sp, sp, -16
    sw      s0, 12(sp)
    sw      s1, 8(sp)
    mv      t4, a1                  // out
    mv      t5, a2                  // scratch
    mv      t6, a3                  // w
    slli    t0, t6, 1
    addi    t0, t0, 32              // bytes of each scratch array: (w + 16) * 2

    // ---- pass 1 ----
    mv      a1, a0                  // above
    add     a2, a0, t6              // at
    add     a3, a2, t6              // below
    addi    a4, t5, 16              // s, lane 0
    add     a5, a4, t0              // d, lane 0
    srli    t1, t6, 4
1:
    esp.vldext.u8.ip q0, q1, a1, 16
    esp.vldext.u8.ip q2, q3, a2, 16
    esp.vldext.u8.ip q4, q5, a3, 16
    esp.vsub.s16    q6, q4, q0
    esp.vsub.s16    q7, q5, q1
    esp.vst.128.ip  q6, a5, 16
    esp.vst.128.ip  q7, a5, 16
    esp.vadd.s16    q0, q0, q4
    esp.vadd.s16    q1, q1, q5
    esp.vadd.s16    q0, q0, q2
    esp.vadd.s16    q1, q1, q3
    esp.vadd.s16    q0, q0, q2
    esp.vadd.s16    q1, q1, q3
    esp.vst.128.ip  q0, a4, 16
    esp.vst.128.ip  q1, a4, 16
    addi    t1, t1, -1
    bnez    t1, 1b

    // ---- pass 2 ----
    mv      a4, t5                  // s, lane -8
    add     a5, t5, t0              // d, lane -8
    mv      a1, t4                  // out
    li      a2, 14                  // SAR_BYTE for lanes x-1..
    li      a3, 2                   // SAR_BYTE for lanes x+1..; also SAR for the final >> 2
    li      s0, 0                   // clamp range
    li      s1, 1023
    esp.movx.w.sar a3
    // s in q0..q2, d in q3..q5, rotating roles previous/current/next; q6, q7 temporaries.
    esp.vld.128.ip  q0, a4, 16      // s lanes -8..-1 (padding)
    esp.vld.128.ip  q1, a4, 16      // s lanes 0..7
    esp.vld.128.ip  q3, a5, 16
    esp.vld.128.ip  q4, a5, 16

.macro GROUP sp, sc, sn, dp, dc, dn
    esp.vld.128.ip  \sn, a4, 16
    esp.vld.128.ip  \dn, a5, 16
    esp.movx.w.sar.bytes a2
    esp.src.q       q6, \sp, \sc    // s(x-1)
    esp.src.q       q7, \dp, \dc    // d(x-1)
    esp.movx.w.sar.bytes a3
    esp.src.q       \sp, \sc, \sn   // s(x+1) (the previous s is no longer needed)
    esp.src.q       \dp, \dc, \dn   // d(x+1)
    esp.vsub.s16    q6, \sp, q6     // Gx
    esp.vadd.s16    q7, q7, \dp
    esp.vadd.s16    q7, q7, \dc
    esp.vadd.s16    q7, q7, \dc     // Gy
    esp.vabs.16     q6, q6
    esp.vabs.16     q7, q7
    esp.vadd.s16    q6, q6, q7
    esp.vsat.s16    q6, q6, s0, s1
    esp.vsr.s32     q6, q6
    esp.vunzip.8    q6, q7
    esp.vst.l.64.ip q6, a1, 8
.endm

    srli    t1, t6, 3               // groups of 8 pixels
    li      t2, 3
2:
    blt     t1, t2, 3f
    GROUP   q0, q1, q2, q3, q4, q5
    GROUP   q1, q2, q0, q4, q5, q3
    GROUP   q2, q0, q1, q5, q3, q4
    addi    t1, t1, -3
    j       2b
3:
    beqz    t1, 4f
    GROUP   q0, q1, q2, q3, q4, q5
    addi    t1, t1, -1
    beqz    t1, 4f
    GROUP   q1, q2, q0, q4, q5, q3
4:
    sb      zero, 0(t4)
    add     t4, t4, t6
    sb      zero, -1(t4)
    lw      s0, 12(sp)
    lw      s1, 8(sp)
    addi    sp, sp, 16
    ret
    .size sobel_row_pie, . - sobel_row_pie
