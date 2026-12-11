# Radial vs cell approaches: border detection and RANSAC

Comparison of `radial-processing/` (polar resampling, floor/not-floor runs per ray) and
`cell-edgels/` (8x8 cell edgels + radial search over cells, "cell rays"). Both use the same
lens/robot model, the same synthetic fisheye scenes (`testdata/synth/`) and the same circle fit
and obstacle-span code, so the comparison is like for like. Numbers are from the two READMEs
(radial-processing sections 1-3, cell-edgels sections 3-5), as of 2026-12-11.

## Speed (360 MHz, 448x400 at 137 fps)

| | Radial | Cells + cell rays |
|---|---|---|
| Camera core per frame | 4.4-4.6 ms (~65% load), slowest slice 620-750 us | 2.7-3.3 ms (41-49% load) |
| Where the camera core's time goes | scatter ~17 cycles/px (half is cache misses on the 103 KB LUT), normalise, runs | blocks (PIE ~2-3 cycles/px), prefilter, ~240-370 cycles per candidate |
| Core 0: preparation | floor levels 0.45-0.67 ms | ray search 0.14-0.27 ms |
| Core 0: fit from the prior (synthetic) | 0.35-0.95 ms | 0.17-0.18 ms |
| Core 0: fit from scratch with RANSAC (synthetic) | 1.9-3.1 ms | 1.25-1.55 ms |
| Core 0 per frame, tracking | ~0.8-1.6 ms | ~0.4-0.46 ms |
| Room left to cut | runs to core 0, LUT compression, nearest sampling | limit the cell pass to the ring (~1/3 of the pixels): ~0.7 ms expected |

The fit timings are not quite like for like. Cell rays added an early stop to Gauss-Newton
(after a step under 0.05 mm) and RANSAC scores every 2nd point. It also uses 256 rays against
radial's 512. Ported back, those changes would close part of radial's core-0 gap. They would not
close the camera-core gap, which is set by the scatter cost.

**Memory:** radial uses 239 KB of heap (103 KB LUT, sums, a 40.6 KB output double-buffered).
Cells uses a 47 KB output, double-buffered, plus a ray LUT of 8.3 KB. Cells has a lot more
headroom.

## Accuracy (synthetic scenes, both noise draws)

| scene | dohyo centre error, cells / radial | fit rms, cells / radial |
|---|---|---|
| centre, opponent at 251 mm | 0.5-0.6 / 0.7-0.8 mm | 5.4 / 5.0 mm |
| edge, opponent touching | 0.4-0.6 / 0.8-1.0 | 6.1 / 9.5-9.9 |
| edge facing out | 0.1 / 0.4 | 6.7 / 7.0 |
| opponent far (382 mm) | 0.4-0.6 / 1.9-2.0 | 5.8 / 6.8 |

- **Dohyo:** cells is more accurate in every scene, and 3-4x better with the far opponent.
  - That edge depends on two refinements: the sub-cell position taken from the black count, and
    a 0.25 px threshold-bias correction.
  - Without the bias, cells gets 0.6-3.3 mm, which is no better than radial.
  - The bias was checked only on synthetic frames (ideal edges, one contrast level), so this is
    the least proven part of the cells result.
- **Opponent:** the spans and bearings are almost the same. On the nearest distance, cells reads
  197-199 mm against a truth of ~201 (radial 195) for the near opponent. For the far opponent
  cells reads 310-317 mm against ~332, while radial reads 321, so radial wins there.
- **False spans:** none in either approach.

## Other observations

- **Robustness:** the cells approach has one more weak point than radial.
  - Cells needs edgels or black counts. The gray opponent sides (45/36 DN) fall between the two
    black thresholds (tb and tn), so they give almost no edgels. The opponent is found only
    through the black-count fallback.
  - Radial's floor / not-floor test with hysteresis is simpler and treats every intensity the
    same way.
  - On real clutter, radial's output is cleaner (the desk mostly disappears). Cells produces
    edgels on clutter, but the ray search ignores those that don't face the robot.
  - Both read the lamp reflection on the floor as "not floor".
- **What each output can be reused for:**
  - Cells gives a general product: an edgel map, a non-black bitmap and per-block black counts.
    The same output could feed other uses, such as opponent "clouds" or the line follower.
  - Radial gives a polar image suited to one purpose. Its samples have less noise (sigma
    2.2 -> 1.7 from area averaging), but nothing downstream uses that yet.
- **Thresholds:** cells takes its per-tile thresholds from the previous frame on the camera core.
  Radial's floor levels are computed on core 0 and sent back to the camera core, which is an
  extra loop between the cores.
- **What hasn't been tested:** neither approach has seen a real fisheye frame with a dohyo. With
  the current lens no arena is in view, so RANSAC runs every frame live and the "from the prior"
  numbers are synthetic only. The cell-rays search on live frames hasn't been checked against the
  spec on a saved frame (only the spike vectors match).

## Verdict

Cells + cell rays is better on every measure that matters now. It uses about 1.5 ms less
camera-core time per frame, and core 0 tracks the dohyo for about a third of radial's cost. Its
dohyo centre is more accurate, and it uses much less memory. Radial's advantages are a simpler,
more uniform floor test and a slightly better far-opponent distance.

For cells, the next steps would be to confirm the 0.25 px bias on real fisheye frames, or derive
it per tile from the thresholds. After that, limit the cell pass to the ring to bring the camera
core down to ~0.7 ms.
