// Edge detector kernels (steps 1 and 2 of src/edges.rs), ESP32-P4 PIE. They must match the scalar
// reference `edges::reference_masks` exactly (checked at start-up by `results::check_edges`).
//
// Instruction semantics relied upon, besides those listed in ring_pie.S (first use here; the
// start-up check covers them):
//   esp.vmul.s8 qd, qa, qb        (qa * qb) >> SAR per byte
//   esp.vcmp.gt/eq.s8 qd, qa, qb  all ones where qa > qb (== qb)
//   esp.vmulas.s16.xacc qa, qb    XACC += sum of the 8 lane products
//   esp.movx.r.xacc.l rd          low 32 bits of XACC
// PIE instructions only take x8..x15 (s0, s1, a0..a5) as scalar operands.

    .text

// ---------------------------------------------------------------------------------------------
// void edge_mag_rows(const uint16_t *out, uint32_t n8, uint32_t rows, uint8_t *map,
//                    uint32_t stride, const uint8_t *params);
// Candidate bytes M (see `edges::candidate`) of `rows` rows of n8 x 8 encoded pixels (contiguous,
// 16-byte aligned) into the map: row j at map + j * stride, 16 bytes per 16 pixels (the last
// group's upper 8 bytes zero if n8 is odd), and 16 zero bytes before each row. Also zeroes rows
// -1 and h and the pads around them (stride + 16 bytes each), which the thinning reads.
// params (bytes): [0] 0xFC, [1] 1, [2] 2 T - 1.
    .global edge_mag_rows
    .type edge_mag_rows, @function
    .balign 4
edge_mag_rows:
    addi    sp, sp, -16
    sw      s0, 12(sp)
    sw      s1, 8(sp)
    esp.vldbc.8.ip  q5, a5, 1       // 0xFC
    esp.vldbc.8.ip  q6, a5, 1       // 1
    esp.vldbc.8.ip  q7, a5, 0       // 2 T - 1
    li      s1, 1
    esp.movx.w.sar s1               // vmul.s8: x * 1 >> 1
    mv      t2, a2                  // rows
    srli    t3, a1, 1               // pairs of vectors per row
    andi    t5, a1, 1               // a last single vector
    mv      t4, a4                  // stride
    // Zero rows -1 and h with the pads around them (the thinning reads them): stride + 16
    // bytes from the pad of row -1, then from the pad of row h (at the end).
    srli    t6, a4, 4
    addi    t6, t6, 1               // vectors in stride + 16 bytes
    sub     s0, a3, a4
    addi    s0, s0, -16
    esp.zero.q      q0
    mv      t1, t6
5:
    esp.vst.128.ip  q0, s0, 16
    addi    t1, t1, -1
    bnez    t1, 5b

// M of 16 pixels: q0 = pixels 0..7, q1 = pixels 8..15 -> q0 (q2, q3 temporaries).
.macro MAG16
    esp.vunzip.8    q0, q1          // q0: low bytes (dx), q1: high bytes (dy)
    esp.andq        q0, q0, q5      // 4 q(dx) (signed byte)
    esp.andq        q1, q1, q5
    esp.vmul.s8     q0, q0, q6      // 2 q(dx)
    esp.vmul.s8     q1, q1, q6
    esp.vabs.8      q0, q0          // ax = 2 |q(dx)|
    esp.vabs.8      q1, q1          // ay
    esp.vcmp.gt.s8  q2, q1, q0      // -1 where ay > ax
    esp.vadd.s8     q0, q0, q1      // s = ax + ay (<= 124)
    esp.vcmp.gt.s8  q3, q0, q7      // s >= 2 T
    esp.vsub.s8     q0, q0, q2      // s + v
    esp.andq        q0, q0, q3
.endm

    beqz    t2, 9f
1:  // row
    addi    s0, a3, -16
    esp.zero.q      q0
    esp.vst.128.ip  q0, s0, 16      // the 16 zero bytes before the row; s0 -> the row
    mv      t1, t3
    beqz    t1, 3f
2:
    esp.vld.128.ip  q0, a0, 16
    esp.vld.128.ip  q1, a0, 16
    MAG16
    esp.vst.128.ip  q0, s0, 16
    addi    t1, t1, -1
    bnez    t1, 2b
3:
    beqz    t5, 4f
    esp.vld.128.ip  q0, a0, 16
    esp.zero.q      q1              // pixels n8 * 8 .. : M = 0
    MAG16
    esp.vst.128.ip  q0, s0, 16
4:
    add     a3, a3, t4
    addi    t2, t2, -1
    bnez    t2, 1b
9:  // a3 = row h
    addi    s0, a3, -16
    esp.zero.q      q0
    mv      t1, t6
6:
    esp.vst.128.ip  q0, s0, 16
    addi    t1, t1, -1
    bnez    t1, 6b
    lw      s0, 12(sp)
    lw      s1, 8(sp)
    addi    sp, sp, 16
    ret
    .size edge_mag_rows, . - edge_mag_rows

// ---------------------------------------------------------------------------------------------
// void edge_nms_rows(const uint8_t *map, uint32_t stride, uint32_t n16, uint32_t rows,
//                    uint16_t *mask, const uint8_t *params);
// Non-maximum suppression over the candidate map written by edge_mag_rows (map: row 0; rows -1
// and `rows` zero, 16 zero bytes between rows): per 16 pixels one mask word, bit b = pixel 2b,
// bit 8 + b = pixel 2b + 1. An edgel: C + 1 > A and C > B, with (A, B) = (left, right) where C is
// even, (up, down) where it is odd; C = 0 never passes (A, B >= 0).
// params: [1] = 1 (byte), [16..32) = s16 weights 1, 2, .. 128.
    .global edge_nms_rows
    .type edge_nms_rows, @function
    .balign 4
edge_nms_rows:
    addi    sp, sp, -16
    sw      s0, 12(sp)
    sw      s1, 8(sp)
    addi    a5, a5, 1
    esp.vldbc.8.ip  q6, a5, 15      // 1 (bytes); a5 -> the weights
    esp.vld.128.ip  q7, a5, 0       // s16 bit weights
    li      t0, 0
    mv      t4, a1                  // stride
    mv      t3, a2                  // n16
    mv      t2, a3                  // rows
    li      a1, 15                  // SAR_BYTE: lanes x-1 ..
    li      a2, 1                   //           lanes x+1 ..
    li      s0, 0
    esp.movx.w.sar s0               // no shift in the accumulation

// One group of 16 pixels: p = the previous group, c = this one, n = the next one (loaded here).
.macro NSTEP p, c, n
    esp.vld.128.ip  \n, a0, 16
    esp.movx.w.sar.bytes a1
    esp.src.q       q3, \p, \c      // L
    esp.vadd.s8     q5, \c, q6      // C + 1
    esp.vcmp.gt.s8  q3, q5, q3      // C + 1 > L
    esp.movx.w.sar.bytes a2
    esp.src.q       q4, \c, \n      // R
    esp.vcmp.gt.s8  q4, \c, q4      // C > R
    esp.andq        q3, q3, q4      // keepH
    esp.vld.128.ip  q4, s0, 16      // U
    esp.vcmp.gt.s8  q4, q5, q4      // C + 1 > U
    esp.vld.128.ip  q5, s1, 16      // D
    esp.vcmp.gt.s8  q5, \c, q5      // C > D
    esp.andq        q4, q4, q5      // keepV
    esp.xorq        q4, q4, q3      // keepV ^ keepH
    esp.andq        q5, \c, q6      // C & 1
    esp.vcmp.eq.s8  q5, q5, q6      // -1 where vertical
    esp.andq        q4, q4, q5
    esp.xorq        q3, q3, q4      // keep = vertical ? keepV : keepH
    esp.andq        q3, q3, q6      // 1 per edgel
    esp.zero.xacc
    esp.vmulas.s16.xacc q3, q7
    esp.movx.r.xacc.l a3
    sh      a3, 0(a4)
    addi    a4, a4, 2
.endm

    beqz    t2, 9f
1:  // row: a0 = its start
    sub     s0, a0, t4              // row above
    add     s1, a0, t4              // row below
    esp.zero.q      q0              // the zero bytes before the row
    esp.vld.128.ip  q1, a0, 16
    mv      t1, t3
    li      t0, 3
2:
    blt     t1, t0, 3f
    NSTEP   q0, q1, q2
    NSTEP   q1, q2, q0
    NSTEP   q2, q0, q1
    addi    t1, t1, -3
    j       2b
3:
    beqz    t1, 4f
    NSTEP   q0, q1, q2
    addi    t1, t1, -1
    beqz    t1, 4f
    NSTEP   q1, q2, q0
4:  // a0 = this row + stride (n16 + 1 vectors loaded) = the next row
    addi    t2, t2, -1
    bnez    t2, 1b
9:
    lw      s0, 12(sp)
    lw      s1, 8(sp)
    addi    sp, sp, 16
    ret
    .size edge_nms_rows, . - edge_nms_rows
