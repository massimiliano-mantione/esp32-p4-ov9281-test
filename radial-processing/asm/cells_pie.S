// Cell edgel kernels (block pass), ESP32-P4 PIE. The spec is tools/cellref.py; src/cells.rs has
// the scalar reference and the board check (src/bin/spike_cells.rs) compares both with the
// host's results.
//
// Instruction semantics relied upon, besides those listed in ring_pie.S (first use here; the
// spike's check covers them):
//   esp.vcmp.lt.u8 / gt.u8 qd, qa, qb  all ones where qa < qb (> qb), unsigned bytes
//   esp.vsl.32 qd, qa                  qa << SAR per 32-bit lane (SAR = 1 here)
//   esp.orq qd, qa, qb                 bitwise or
// PIE instructions only take x8..x15 (s0, s1, a0..a5) as scalar operands.

    .section .rodata
    .balign 16
// Lane i: bit 0 for even columns, bit 4 for odd ones (see cell_bits).
cell_col_bits:
    .byte 0x01, 0x10, 0x01, 0x10, 0x01, 0x10, 0x01, 0x10
    .byte 0x01, 0x10, 0x01, 0x10, 0x01, 0x10, 0x01, 0x10

    .text

// ---------------------------------------------------------------------------------------------
// void cell_bits(const uint8_t *src, uint32_t stride, uint32_t ntiles, const uint8_t *thr,
//                uint16_t *out, uint32_t lt, uint8_t *counts);
// One row of 4x4 blocks: the 4 pixel rows at src (16-byte aligned, `stride` bytes apart), ntiles
// tiles of 32 columns (8 blocks each), thr[t] the threshold of tile t. Per block one u16 bitmap
// into out (8 per tile, consecutive), bit c*4 + r = (px < thr) if lt else (px > thr), pixel
// (row r, column c) of the block. If lt, also the number of set bits per block (u8, 8 per tile)
// into counts (8-byte aligned); counts is not used otherwise.
//
// How: per tile and 16-column vector, rows 3, 2, 1, 0: acc = (acc << 1) | (cmp & bits), with
// bits = 0x01 in even lanes and 0x10 in odd ones. After 4 rows, lane i holds the 4 row bits of
// column i, at bits 0-3 (i even) or 4-7 (i odd). vunzip.8 + orq of the tile's two vectors then
// merges each pair of lanes into one byte: byte 2b = columns 0-1 of block b (bits 0-7), byte
// 2b + 1 = columns 2-3 (bits 8-15), i.e. block b's u16 in little-endian order.
// Counts: cnt -= cmp per row (cmp = -1 where set) gives per-column counts; two rounds of
// vunzip.8 + add sum each block's 4 columns.
    .global cell_bits
    .type cell_bits, @function
    .balign 4
cell_bits:
    addi    sp, sp, -16
    sw      s0, 12(sp)
    sw      s1, 8(sp)
    mv      t0, a2                  // tiles
    mv      t1, a1                  // stride
    mv      t2, a5                  // lt
    mv      s0, a3                  // thr
    la      s1, cell_col_bits
    esp.vld.128.ip  q6, s1, 0
    li      s1, 1
    esp.movx.w.sar  s1
    mv      s1, a6                  // counts
    add     a1, a0, t1              // row 1
    add     a2, a1, t1              // row 2
    add     a3, a2, t1              // row 3
    beqz    t0, 9f
    beqz    t2, 2f

// One row of the tile's two vectors: compare, mask (and shift the accumulators unless first);
// with cnt, also count into q4, q5.
.macro ROW ptr, cmp, first, cnt
    esp.vld.128.ip  q2, \ptr, 16
    esp.vld.128.ip  q3, \ptr, 16
    \cmp    q2, q2, q7
    \cmp    q3, q3, q7
    .if \cnt
    .if \first
    esp.zero.q      q4
    esp.zero.q      q5
    .endif
    esp.vsub.s8     q4, q4, q2
    esp.vsub.s8     q5, q5, q3
    .endif
    .if \first
    esp.andq        q0, q2, q6
    esp.andq        q1, q3, q6
    .else
    esp.andq        q2, q2, q6
    esp.andq        q3, q3, q6
    esp.vsl.32      q0, q0
    esp.vsl.32      q1, q1
    esp.orq         q0, q0, q2
    esp.orq         q1, q1, q3
    .endif
.endm

.macro TILE cmp, cnt
    esp.vldbc.8.ip  q7, s0, 1       // this tile's threshold
    ROW     a3, \cmp, 1, \cnt
    ROW     a2, \cmp, 0, \cnt
    ROW     a1, \cmp, 0, \cnt
    ROW     a0, \cmp, 0, \cnt
    esp.vunzip.8    q0, q1
    esp.orq         q0, q0, q1
    esp.vst.128.ip  q0, a4, 16
    .if \cnt
    esp.vunzip.8    q4, q5          // even / odd columns
    esp.vadd.u8     q4, q4, q5      // column pairs 0..15
    esp.zero.q      q5
    esp.vunzip.8    q4, q5          // even pairs (bytes 0..7), odd pairs (bytes 0..7)
    esp.vadd.u8     q4, q4, q5      // blocks 0..7 in bytes 0..7
    esp.vst.l.64.ip q4, s1, 8
    .endif
.endm

1:  // px < thr
    TILE    esp.vcmp.lt.u8, 1
    addi    t0, t0, -1
    bnez    t0, 1b
    j       9f
2:  // px > thr
    TILE    esp.vcmp.gt.u8, 0
    addi    t0, t0, -1
    bnez    t0, 2b
9:
    lw      s0, 12(sp)
    lw      s1, 8(sp)
    addi    sp, sp, 16
    ret
    .size cell_bits, . - cell_bits

// ---------------------------------------------------------------------------------------------
// void cell_sums(const uint8_t *src, uint32_t stride, uint32_t ntiles, uint16_t *out,
//                uint16_t *lohi);
// One row of 4x4 blocks: per block the sum of its 16 pixels (u16, <= 4080), 8 per tile of 32
// columns, consecutive. src: the block row's first pixel row (16-byte aligned). Also the running
// per-lane min and max of each tile's 8 sums (for the thresholds): lohi = per tile 8 u16 minima
// then 8 u16 maxima (16-byte aligned), updated in place.
    .global cell_sums
    .type cell_sums, @function
    .balign 4
cell_sums:
    mv      a5, a4                  // lohi (a4 becomes row 3)
    mv      t0, a2                  // tiles
    mv      t1, a1                  // stride
    add     a1, a0, t1              // row 1
    add     a2, a1, t1              // row 2
    add     a4, a2, t1              // row 3
    beqz    t0, 9f
1:
    esp.vldext.u8.ip q0, q1, a0, 16 // columns 0..7, 8..15 (u16)
    esp.vldext.u8.ip q2, q3, a0, 16 // columns 16..23, 24..31
.irp ptr, a1, a2, a4
    esp.vldext.u8.ip q4, q5, \ptr, 16
    esp.vadd.u16    q0, q0, q4
    esp.vadd.u16    q1, q1, q5
    esp.vldext.u8.ip q4, q5, \ptr, 16
    esp.vadd.u16    q2, q2, q4
    esp.vadd.u16    q3, q3, q5
.endr
    esp.vunzip.16   q0, q1          // even / odd columns 0..15
    esp.vadd.u16    q0, q0, q1      // column pairs 0..7
    esp.vunzip.16   q2, q3
    esp.vadd.u16    q2, q2, q3      // column pairs 8..15
    esp.vunzip.16   q0, q2          // even / odd pairs
    esp.vadd.u16    q0, q0, q2      // blocks 0..7
    esp.vst.128.ip  q0, a3, 16
    esp.vld.128.ip  q1, a5, 16      // minima
    esp.vld.128.ip  q2, a5, -16     // maxima
    esp.vmin.u16    q1, q1, q0
    esp.vmax.u16    q2, q2, q0
    esp.vst.128.ip  q1, a5, 16
    esp.vst.128.ip  q2, a5, 16
    addi    t0, t0, -1
    bnez    t0, 1b
9:
    ret
    .size cell_sums, . - cell_sums

// ---------------------------------------------------------------------------------------------
// void cell_cand(const uint8_t *top, const uint8_t *bot, uint32_t n16, uint8_t *out,
//                const uint8_t *params);
// Cell prefilter of one cell row: top, bot = black counts of the two block rows (16-byte
// aligned, n16 * 16 + 16 bytes readable); out[i] = 0xFF if NB_MIN <= n <= NB_MAX for cell i
// (n = top[i] + top[i+1] + bot[i] + bot[i+1]), else 0; n16 * 16 bytes. Cells whose i + 1 is
// past the row are garbage: the caller ignores them.
// params: [0] NB_MIN - 1, [1] NB_MAX + 1.
    .global cell_cand
    .type cell_cand, @function
    .balign 4
cell_cand:
    esp.vldbc.8.ip  q6, a4, 1       // NB_MIN - 1
    esp.vldbc.8.ip  q7, a4, 0       // NB_MAX + 1
    li      t0, 1
    mv      a4, t0
    esp.movx.w.sar.bytes a4         // src.q: bytes 1..16
    mv      t0, a2
    esp.vld.128.ip  q0, a0, 16
    esp.vld.128.ip  q1, a1, 16
    esp.vadd.u8     q0, q0, q1      // s = column sums
    beqz    t0, 9f

.macro CAND cur, nxt
    esp.vld.128.ip  \nxt, a0, 16
    esp.vld.128.ip  q2, a1, 16
    esp.vadd.u8     \nxt, \nxt, q2
    esp.src.q       q3, \cur, \nxt   // s[i + 1]
    esp.vadd.u8     q3, q3, \cur      // n
    esp.vcmp.gt.u8  q4, q3, q6
    esp.vcmp.lt.u8  q5, q3, q7
    esp.andq        q4, q4, q5
    esp.vst.128.ip  q4, a3, 16
.endm

1:
    CAND    q0, q1
    addi    t0, t0, -1
    beqz    t0, 9f
    CAND    q1, q0
    addi    t0, t0, -1
    bnez    t0, 1b
9:
    ret
    .size cell_cand, . - cell_cand
