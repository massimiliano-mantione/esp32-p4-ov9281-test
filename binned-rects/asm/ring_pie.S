// Ring encoder kernels, with the ESP32-P4 PIE (128-bit SIMD) instructions.
// See src/rects.rs for the data layout, the arithmetic and the scalar reference (`reference_pixel`)
// that these kernels must match exactly.
//
// Instruction semantics relied upon (measured on the chip, see ../no-hardware-binning):
//   esp.vldext.u8.ip qa, qb    16 bytes -> 16 u16 lanes (qa: bytes 0..7, qb: bytes 8..15)
//   esp.src.q qd, qa, qb       16 bytes at offset SAR_BYTE (esp.movx.w.sar.bytes) of qa:qb
//   esp.vmul.s16 qd, qa, qb    (qa * qb) >> SAR (esp.movx.w.sar), arithmetic
//   esp.vunzip.16/8 qa, qb     even elements of qa:qb -> qa, odd ones -> qb
//   esp.vzip.8 qa, qb          interleaved bytes qa0 qb0 qa1 qb1 ... -> qa (first half), qb
//   esp.vsat.s16 qd, qa, lo, hi   clamp to [lo, hi]
// PIE instructions only take x8..x15 (s0, s1, a0..a5) as scalar operands.

    .text

// ---------------------------------------------------------------------------------------------
// void ring_bin_row(const uint8_t *raw, uint32_t stride, int16_t *g, uint32_t n16, uint32_t bin,
//                   const int16_t *k2048);
// One binned row g (16 lanes per step, n16 steps) from `bin` raw rows starting at `raw`
// (16-byte aligned, `stride` bytes apart). bin 2: g = (2x2 sum * 2048) >> 12 = sum / 2 (<= 510);
// bin 1: g = 2 * raw. *k2048 must be 2048. Sets SAR = 12.
    .global ring_bin_row
    .type ring_bin_row, @function
    .balign 4
ring_bin_row:
    addi    sp, sp, -16
    sw      s0, 12(sp)
    sw      s1, 8(sp)
    esp.vldbc.16.ip q7, a5, 0
    li      s0, 12
    esp.movx.w.sar s0
    add     s1, a0, a1              // second raw row
    li      t0, 2
    bne     a4, t0, 2f
1:  // bin 2: 32 raw bytes of 2 rows -> 16 lanes
    esp.vldext.u8.ip q0, q1, a0, 16
    esp.vldext.u8.ip q2, q3, s1, 16
    esp.vadd.s16    q0, q0, q2
    esp.vadd.s16    q1, q1, q3
    esp.vunzip.16   q0, q1
    esp.vadd.s16    q0, q0, q1
    esp.vldext.u8.ip q4, q5, a0, 16
    esp.vldext.u8.ip q2, q3, s1, 16
    esp.vadd.s16    q4, q4, q2
    esp.vadd.s16    q5, q5, q3
    esp.vunzip.16   q4, q5
    esp.vadd.s16    q4, q4, q5
    esp.vmul.s16    q0, q0, q7
    esp.vmul.s16    q4, q4, q7
    esp.vst.128.ip  q0, a2, 16
    esp.vst.128.ip  q4, a2, 16
    addi    a3, a3, -1
    bnez    a3, 1b
    j       3f
2:  // bin 1: 16 raw bytes -> 16 lanes
    esp.vldext.u8.ip q0, q1, a0, 16
    esp.vadd.s16    q0, q0, q0
    esp.vadd.s16    q1, q1, q1
    esp.vst.128.ip  q0, a2, 16
    esp.vst.128.ip  q1, a2, 16
    addi    a3, a3, -1
    bnez    a3, 2b
3:
    lw      s0, 12(sp)
    lw      s1, 8(sp)
    addi    sp, sp, 16
    ret
    .size ring_bin_row, . - ring_bin_row

// ---------------------------------------------------------------------------------------------
// void ring_hpass_row(const int16_t *g, int16_t *h, uint32_t n8);
// Horizontal filters of one binned row, 8 lanes per step:
//   hd = [-1 -2 0 2 1] g   (for dx),   hs = [1 4 6 4 1] g   (for dy),   hg = [1 2 1] g   (gray)
// g points 8 lanes before the first output lane (it reads one vector before and after).
// h points to the row's slot in the first 480-byte block of the H buffer; each block holds, for
// 8 lanes, 2 copies (slots 0..4 and 5..9) of 5 slots of (hd, hs, hg): the row is stored in its slot
// and in the copy 5 slots (240 bytes) later, so that 5 consecutive rows are always contiguous.
    .global ring_hpass_row
    .type ring_hpass_row, @function
    .balign 4
ring_hpass_row:
    addi    sp, sp, -16
    sw      s0, 12(sp)
    mv      t1, a2                  // steps
    li      a3, 12                  // SAR_BYTE: lanes x-2..
    li      a4, 14                  //           lanes x-1..
    li      a5, 2                   //           lanes x+1..
    li      s0, 4                   //           lanes x+2..
    esp.vld.128.ip  q0, a0, 16      // g lanes -8..-1
    esp.vld.128.ip  q1, a0, 16      // g lanes 0..7

.macro HSTEP gp, gc, gn
    esp.vld.128.ip  \gn, a0, 16
    esp.movx.w.sar.bytes a3
    esp.src.q       q3, \gp, \gc    // m2 = g(x-2)
    esp.movx.w.sar.bytes a4
    esp.src.q       q4, \gp, \gc    // m1 = g(x-1)
    esp.movx.w.sar.bytes a5
    esp.src.q       q5, \gc, \gn    // p1 = g(x+1)
    esp.movx.w.sar.bytes s0
    esp.src.q       q6, \gc, \gn    // p2 = g(x+2)
    esp.vadd.s16    q7, q4, q5      // m1 + p1
    esp.vadd.s16    \gp, \gc, \gc   // (the previous vector is no longer needed)
    esp.vadd.s16    \gp, \gp, q7    // hg = m1 + 2 g + p1
    esp.vadd.s16    q7, \gp, \gp
    esp.vadd.s16    q7, q7, q7
    esp.vsub.s16    q7, q7, \gc
    esp.vsub.s16    q7, q7, \gc     // 4 hg - 2 g = 4 m1 + 6 g + 4 p1
    esp.vadd.s16    q7, q7, q3
    esp.vadd.s16    q7, q7, q6      // hs
    esp.vsub.s16    q5, q5, q4
    esp.vadd.s16    q5, q5, q5      // 2 (p1 - m1)
    esp.vsub.s16    q6, q6, q3
    esp.vadd.s16    q6, q6, q5      // hd
    esp.vst.128.ip  q6, a1, 16
    esp.vst.128.ip  q7, a1, 16
    esp.vst.128.ip  \gp, a1, 208    // -> the copy, 240 bytes after the slot
    esp.vst.128.ip  q6, a1, 16
    esp.vst.128.ip  q7, a1, 16
    esp.vst.128.ip  \gp, a1, 208    // -> the same slot in the next block (480 bytes)
.endm

    li      t2, 3
1:
    blt     t1, t2, 2f
    HSTEP   q0, q1, q2
    HSTEP   q1, q2, q0
    HSTEP   q2, q0, q1
    addi    t1, t1, -3
    j       1b
2:
    beqz    t1, 3f
    HSTEP   q0, q1, q2
    addi    t1, t1, -1
    beqz    t1, 3f
    HSTEP   q1, q2, q0
3:
    lw      s0, 12(sp)
    addi    sp, sp, 16
    ret
    .size ring_hpass_row, . - ring_hpass_row

// ---------------------------------------------------------------------------------------------
// void ring_encode_span(const int16_t *h, uint16_t *out, const int16_t *params, uint32_t n8);
// Encodes n8 x 8 output pixels of one row. h: the H buffer block of the first 8 lanes, at the slot
// of the row 2 above (rows v-2..v+2 follow, 48 bytes apart).
// params (int16): K, C1, C2, K, C1, C2, OFF, SC, 1024 (see `KernelParams` in src/rects.rs; the flat
// gain is folded into OFF and SC).
//   dx = [1 4 6 4 1]^T hd,  dy = [-1 -2 0 2 1]^T hs,  s = [1 2 1]^T hg
//   q(d) = sign(d) * min(31, (min(|d|, K) * C1 >> 12) + ((|d| - min(|d|, K)) * C2 >> 12))
//   gray = clamp((s - OFF) * SC >> 12, 0, 15)
//   out = (4 q(dx) + gray / 4) as u8  |  (4 q(dy) + gray % 4) as u8 << 8
    .global ring_encode_span
    .type ring_encode_span, @function
    .balign 4
ring_encode_span:
    addi    sp, sp, -16
    sw      s0, 12(sp)
    sw      s1, 8(sp)
    mv      t1, a3                  // blocks
    mv      a3, a2                  // params
    li      a4, 15
    li      s0, 0
    li      s1, 31
    li      a5, 12
    esp.movx.w.sar a5

// Companding of \d in place (sign mask in \m, temporary \t; K, C1, C2 broadcast in q5, q6, q7).
.macro COMPAND d, m, t
    esp.zero.q      \t
    esp.vcmp.lt.s16 \m, \d, \t      // all ones where d < 0
    esp.vabs.16     \d, \d
    esp.vmin.s16    \t, \d, q5      // fine part
    esp.vsub.s16    \d, \d, \t      // coarse part
    esp.vmul.s16    \t, \t, q6
    esp.vmul.s16    \d, \d, q7
    esp.vadd.s16    \d, \d, \t
    esp.vsat.s16    \d, \d, s0, s1
    esp.xorq        \d, \d, \m
    esp.vsub.s16    \d, \d, \m      // -x = ~x + 1 where negative
.endm

1:
    // vertical combinations; slot k = row v-2+k: hd at +0, hs at +16, hg at +32
    //   dx = hd0 + hd4 + 4 (hd1 + hd2 + hd3) + 2 hd2,   dy = 2 (hs3 - hs1) + hs4 - hs0,
    //   s = hg1 + 2 hg2 + hg3
    esp.vld.128.ip  q0, a0, 16      // hd0
    esp.vld.128.ip  q1, a0, 16      // hs0
    addi    a0, a0, 16
    esp.vld.128.ip  q2, a0, 16      // hd1
    esp.vld.128.ip  q3, a0, 16      // hs1
    esp.vld.128.ip  q4, a0, 16      // hg1
    esp.vld.128.ip  q5, a0, 16      // hd2
    addi    a0, a0, 16
    esp.vld.128.ip  q6, a0, 16      // hg2
    esp.vadd.s16    q2, q2, q5      // hd1 + hd2
    esp.vadd.s16    q4, q4, q6
    esp.vadd.s16    q4, q4, q6      // hg1 + 2 hg2
    esp.vld.128.ip  q6, a0, 16      // hd3
    esp.vld.128.ip  q7, a0, 16      // hs3
    esp.vadd.s16    q2, q2, q6      // hd1 + hd2 + hd3
    esp.vsub.s16    q7, q7, q3      // hs3 - hs1
    esp.vld.128.ip  q3, a0, 16      // hg3
    esp.vadd.s16    q2, q2, q2
    esp.vadd.s16    q2, q2, q2
    esp.vadd.s16    q4, q4, q3      // s
    esp.vadd.s16    q2, q2, q5
    esp.vadd.s16    q2, q2, q5      // 4 (hd1 + hd2 + hd3) + 2 hd2
    esp.vadd.s16    q7, q7, q7
    esp.vadd.s16    q0, q0, q2
    esp.vsub.s16    q7, q7, q1      // 2 (hs3 - hs1) - hs0
    esp.vld.128.ip  q2, a0, 16      // hd4
    esp.vld.128.ip  q3, a0, 16      // hs4
    addi    a0, a0, 256             // skip hg4 (16) and go to the next block (480 from the start)
    esp.vadd.s16    q0, q0, q2      // dx
    esp.vadd.s16    q3, q3, q7      // dy

    esp.vldbc.16.ip q5, a3, 2       // K
    esp.vldbc.16.ip q6, a3, 2       // C1
    esp.vldbc.16.ip q7, a3, 2       // C2
    COMPAND q0, q1, q2
    COMPAND q3, q1, q2
    addi    a3, a3, 6               // -> OFF (params[6])

    // gray
    esp.vldbc.16.ip q6, a3, 2       // OFF
    esp.vsub.s16    q4, q4, q6
    esp.vldbc.16.ip q6, a3, 2       // SC
    esp.vmul.s16    q4, q4, q6
    esp.vsat.s16    q4, q4, s0, a4  // 0..15

    // pack: low byte 4 q(dx) + (gray >> 2), high byte 4 (q(dy) - (gray >> 2)) + gray
    esp.vldbc.16.ip q6, a3, -16     // 1024; back to params[0]
    esp.vmul.s16    q5, q4, q6      // gray >> 2
    esp.vadd.s16    q0, q0, q0
    esp.vadd.s16    q0, q0, q0
    esp.vadd.s16    q0, q0, q5
    esp.vsub.s16    q3, q3, q5
    esp.vadd.s16    q3, q3, q3
    esp.vadd.s16    q3, q3, q3
    esp.vadd.s16    q3, q3, q4      // = 4 q(dy) + (gray & 3)
    esp.vzip.8      q0, q3          // dx0 dy0 (junk) (junk) dx1 dy1 ...
    esp.vunzip.16   q0, q3          // dx0 dy0 dx1 dy1 ...
    esp.vst.128.ip  q0, a1, 16

    addi    t1, t1, -1
    bnez    t1, 1b

    lw      s0, 12(sp)
    lw      s1, 8(sp)
    addi    sp, sp, 16
    ret
    .size ring_encode_span, . - ring_encode_span

// ---------------------------------------------------------------------------------------------
// void edge_count_rows(const uint16_t *out, uint32_t n8, uint32_t rows, const int16_t *params,
//                      int16_t *acc);
// Edge placeholder over `rows` rows of n8 x 8 encoded pixels (16-byte aligned, contiguous).
// params (int16): 1, 0xFCFC, 0x00FF, 4 T - 2  (T = threshold on |q(dx)| + |q(dy)|).
// A pixel is a hit when min(L, L ^ 0xFF) + |H| > 4 T - 2, with L = low byte & 0xFC (unsigned),
// H = (p & 0xFCFC) >> 8 (signed): exact for |q(dx)| + |q(dy)| >= T (a negative q(dx) reads
// 4 |q| - 1). Per lane l (pixels 8 it + l), out to acc (int16, 3 x 8 lanes, overwritten):
//   C = hits,  S = sum over rows of sum over iterations of (hits so far in the row),
//   Y = sum over rows of (hits so far in the call)
// so that sum(it) = n8 C - S and sum(row) = rows C - Y over the hits of the lane. The caller
// keeps rows * n8 (n8 + 1) / 2 and n8 * rows (rows + 1) / 2 below 32768.
    .global edge_count_rows
    .type edge_count_rows, @function
    .balign 4
edge_count_rows:
    li      a5, 8
    esp.movx.w.sar a5
    esp.zero.q      q0
    esp.vst.128.ip  q0, a4, 16      // C total
    esp.vst.128.ip  q0, a4, 16      // S total
    esp.vst.128.ip  q0, a4, -32     // Y
    addi    a3, a3, 2
    esp.vldbc.16.ip q3, a3, 2       // 0xFCFC
    esp.vldbc.16.ip q4, a3, 2       // 0x00FF
    esp.vldbc.16.ip q5, a3, -6      // 4 T - 2; a3 -> the 1
    beqz    a2, 9f
1:  // row
    esp.zero.q      q6              // C (this row)
    esp.zero.q      q7              // S (this row)
    mv      t1, a1
2:
    esp.vld.128.ip  q0, a0, 16
    esp.andq        q0, q0, q3
    esp.vldbc.16.ip q2, a3, 0       // 1
    esp.vmul.s16    q1, q0, q2      // H = 4 q(dy)
    esp.andq        q0, q0, q4      // L
    esp.xorq        q2, q0, q4
    esp.vmin.s16    q0, q0, q2      // 4 |q(dx)| (or 4 |q(dx)| - 1)
    esp.vabs.16     q1, q1
    esp.vadd.s16    q0, q0, q1
    esp.vcmp.lt.s16 q0, q5, q0      // -1 where hit
    esp.vsub.s16    q6, q6, q0
    esp.vadd.s16    q7, q7, q6
    addi    t1, t1, -1
    bnez    t1, 2b
    // row end: C total += C, S total += S, Y += C total
    esp.vld.128.ip  q0, a4, 0
    esp.vadd.s16    q0, q0, q6
    esp.vst.128.ip  q0, a4, 16
    esp.vld.128.ip  q1, a4, 0
    esp.vadd.s16    q1, q1, q7
    esp.vst.128.ip  q1, a4, 16
    esp.vld.128.ip  q1, a4, 0
    esp.vadd.s16    q1, q1, q0
    esp.vst.128.ip  q1, a4, -32
    addi    a2, a2, -1
    bnez    a2, 1b
9:
    ret
    .size edge_count_rows, . - edge_count_rows
