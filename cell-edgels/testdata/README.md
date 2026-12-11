# Test frames

Raw binned frames (448x400, 8-bit gray, lossless PNG) from the `binned-rects` dump tests
(`tools/slots.py extract`, capture 1 = 16 raw frames): frames 0 and 8 of each dump.
Camera with the provisional (non-fisheye) lens, minisumo settings (HTS 728, VTS 800, exposure
199 lines, gain 0x80).

| dump | scene |
|---|---|
| dump11a | minisumo arena from above, lamp reflection on the floor, desk around it |
| dump8f | minisumo arena at an angle, partly occluded, desk and cables |
| dump7a, dump7e, dump7f, dump7h | a monitor with text, a bright lamp |

`synth/`: synthetic fisheye frames copied from `../radial-processing/testdata/synth` (made by
`tools/fisheye_sim.py`: dohyo, desk, opponent box, two noise draws per scene; `<scene>.json` = truth).
