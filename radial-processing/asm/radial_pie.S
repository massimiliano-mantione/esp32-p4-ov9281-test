// Radial processing kernels (src/radial.rs; the spec is tools/radialref.py). The board check
// (src/bin/spike_radial.rs) compares them with the scalar references and the host's results.
//
// Instruction semantics relied upon, besides those listed in ring_pie.S and cells_pie.S:
//   esp.vldbc.16.ip qd, rs, imm   the u16 at rs in every lane, rs += imm
//   esp.vcmp.lt.s16 qd, qa, qb    all ones where qa < qb (signed 16-bit lanes)
// PIE instructions only take x8..x15 (s0, s1, a0..a5) as scalar operands.

    .section .rodata
    .balign 16
// radial_norm's constants, in the order it loads them.
rnorm_k:
    .hword 0x0fff, 0x2000, 8192, 0x3000, 2730, 0x4000, 1366, 4096, 4

    .text

// ---------------------------------------------------------------------------------------------
// void radial_scatter(const uint8_t *px, const uint16_t *lut, uint32_t n, uint16_t *sums);
// sums[lut[i]] += px[i] + 4096 for i < n (scalar; two pixels per step so that the loads of the
// next pixel overlap the read-modify-write of the previous one; in program order, so equal
// consecutive indices are fine).
    .global radial_scatter
    .type radial_scatter, @function
    .balign 4
radial_scatter:
    li      t6, 4096
    srli    t5, a2, 1
    beqz    t5, 2f
1:
    lhu     t0, 0(a1)
    lhu     t1, 2(a1)
    lbu     t2, 0(a0)
    lbu     t3, 1(a0)
    slli    t0, t0, 1
    slli    t1, t1, 1
    add     t0, t0, a3
    add     t1, t1, a3
    lhu     t4, 0(t0)
    add     t2, t2, t6
    add     t3, t3, t6
    addi    a1, a1, 4
    add     t4, t4, t2
    sh      t4, 0(t0)
    lhu     a4, 0(t1)
    addi    a0, a0, 2
    addi    t5, t5, -1
    add     a4, a4, t3
    sh      a4, 0(t1)
    bnez    t5, 1b
2:
    andi    a2, a2, 1
    beqz    a2, 3f
    lhu     t0, 0(a1)
    lbu     t2, 0(a0)
    slli    t0, t0, 1
    add     t0, t0, a3
    lhu     t4, 0(t0)
    add     t2, t2, t6
    add     t4, t4, t2
    sh      t4, 0(t0)
3:
    ret
    .size radial_scatter, .-radial_scatter

// ---------------------------------------------------------------------------------------------
// void radial_norm(uint16_t *sums, uint8_t *out, uint32_t n16);
// n16 steps of 16 samples (sums and out 16-byte aligned): out = ((2t + c) Q[c]) >> 15 with
// t = s & 0xfff, c = s >> 12 (0 as 1), Q = 16384, 8192, 5462, 4096 for c = 1..4; sums = 0.
// Per 8 lanes: masks m2 = s < 0x2000, m3 = s < 0x3000, m4 = s < 0x4000 (all ones = -1);
// c = 4 + m2 + m3 + m4, Q = 4096 + (m4 & 1366) + (m3 & 2730) + (m2 & 8192). Sets SAR = 15.
    .global radial_norm
    .type radial_norm, @function
    .balign 4
radial_norm:
    beqz    a2, 9f
    li      a5, 15
    esp.movx.w.sar a5
    la      a3, rnorm_k
    esp.vldbc.16.ip q7, a3, 2       // 0x0fff; a3 -> 0x2000
    mv      t0, a2

// 8 lanes of sums at a0 -> \dst (u16 lanes); zeroes them, a0 += 16. Uses q0..q5.
.macro HALF dst
    esp.vld.128.ip  q0, a0, 0
    esp.andq        q1, q0, q7      // t
    mv      a4, a3
    esp.vldbc.16.ip q5, a4, 2       // 0x2000
    esp.vcmp.lt.s16 q3, q0, q5      // c = m2
    esp.vldbc.16.ip q5, a4, 2       // 8192
    esp.andq        q2, q3, q5      // Q = m2 & 8192
    esp.vldbc.16.ip q5, a4, 2       // 0x3000
    esp.vcmp.lt.s16 q4, q0, q5      // m3
    esp.vadd.s16    q3, q3, q4
    esp.vldbc.16.ip q5, a4, 2       // 2730
    esp.andq        q4, q4, q5
    esp.vadd.s16    q2, q2, q4
    esp.vldbc.16.ip q5, a4, 2       // 0x4000
    esp.vcmp.lt.s16 q4, q0, q5      // m4
    esp.vadd.s16    q3, q3, q4
    esp.vldbc.16.ip q5, a4, 2       // 1366
    esp.andq        q4, q4, q5
    esp.vadd.s16    q2, q2, q4
    esp.vldbc.16.ip q5, a4, 2       // 4096
    esp.vadd.s16    q2, q2, q5      // Q
    esp.vldbc.16.ip q5, a4, 2       // 4
    esp.vadd.s16    q3, q3, q5      // c
    esp.vadd.s16    q1, q1, q1
    esp.vadd.s16    q1, q1, q3      // 2t + c
    esp.vmul.s16    \dst, q1, q2    // >> 15
    esp.zero.q      q0
    esp.vst.128.ip  q0, a0, 16
.endm

1:
    HALF q6
    HALF q1
    esp.vunzip.8    q6, q1          // low bytes of the 16 lanes
    esp.vst.128.ip  q6, a1, 16
    addi    t0, t0, -1
    bnez    t0, 1b
9:
    ret
    .size radial_norm, .-radial_norm
