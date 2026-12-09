//! Host run of the board's edge detector (`src/edges.rs`, included as is) on processed slots
//! exported by `tools/slots.py export`. Prints one line per rectangle and per segment:
//!
//!   R <rect> <x> <y> <w> <h> <bin> <edgels> <chains> <dropped> <fitted> <kept> <found>
//!   E <rect> <x0> <y0> <x1> <y1> <nx> <ny> <edgels> <dark> <bright> <contrast> <rms> <flags>
//!
//! (coordinates in window px x 16, normals x 16384), after a line `F <file>` per input.
//! Rectangles are processed in the board's order (by the 16-row slice that completes them, then
//! by index), with the board's edgel budget per frame (`--budget`, default 3000 as
//! `EDGE_BUDGET`) and at most `--max-edges` (160, `MAX_FRAME_EDGES`) segments per frame.
//! Options: `--param name=value` overrides an `EdgeParams` field.

extern crate alloc;

#[allow(dead_code)]
#[path = "../../../src/edges.rs"]
mod edges;

use edges::{Edge, EdgeDetector, EdgeParams, RectGeom, Tables, MAX_PER_RECT};

fn u16_at(b: &[u8], o: usize) -> u16 {
    u16::from_le_bytes([b[o], b[o + 1]])
}

fn main() {
    let mut params = EdgeParams::default();
    let mut files = Vec::new();
    let (mut budget, mut max_edges) = (3000u32, 160usize);
    let mut args = std::env::args().skip(1);
    while let Some(a) = args.next() {
        if a == "--debug" {
            edges::DEBUG.store(true, core::sync::atomic::Ordering::Relaxed);
        } else if a == "--budget" {
            budget = args.next().and_then(|v| v.parse().ok()).expect("--budget n");
        } else if a == "--max-edges" {
            max_edges = args.next().and_then(|v| v.parse().ok()).expect("--max-edges n");
        } else if a == "--param" {
            let kv = args.next().expect("--param name=value");
            let (k, v) = kv.split_once('=').expect("--param name=value");
            let f: f32 = v.parse().expect("number");
            match k {
                "t1" => params.threshold[0] = f as u8,
                "t2" => params.threshold[1] = f as u8,
                "min_edgels" => params.min_edgels = f as u16,
                "min_length" => params.min_length = f,
                "span_fraction" => params.span_fraction = f,
                "max_rms" => params.max_rms = f,
                "min_coherence" => params.min_coherence = f,
                "link_deg" => params.link_cos = f.to_radians().cos(),
                "side_px" => params.side_px = f,
                "dark_dn" => params.dark_dn = f as u8,
                "dark_bonus" => params.dark_bonus = f,
                _ => panic!("unknown parameter {k}"),
            }
        } else {
            files.push(a);
        }
    }
    eprintln!("{params:?}");
    for f in files {
        let b = std::fs::read(&f).expect("read");
        assert_eq!(&b[..4], b"EDG1", "{f}: not an export");
        let mut params16 = [0i16; 16];
        for (k, p) in params16.iter_mut().enumerate() {
            *p = u16_at(&b, 8 + 2 * k) as i16;
        }
        let n_rects = u16_at(&b, 40) as usize;
        let mut rects = Vec::new();
        for k in 0..n_rects {
            let o = 42 + 10 * k;
            rects.push(RectGeom { x: u16_at(&b, o), y: u16_at(&b, o + 2), w: u16_at(&b, o + 4), h: u16_at(&b, o + 6), bin: u16_at(&b, o + 8) as u8 });
        }
        let o = 42 + 10 * n_rects;
        let tables = Tables::new(&params16);
        let (max_w, max_h) = rects.iter().fold((8, 1), |(w, h), r| (w.max(r.w as usize), h.max(r.h as usize)));
        let mut det = EdgeDetector::new(max_w, max_h);
        println!("F {f}");
        let t = std::time::Instant::now();
        let mut total = 0;
        let mut fitted = 0;
        let mut offsets = Vec::new();
        let mut off = o;
        for r in &rects {
            offsets.push(off);
            off += 2 * r.w as usize * r.h as usize;
        }
        let mut order: Vec<usize> = (0..n_rects).collect();
        order.sort_by_key(|&i| {
            let r = &rects[i];
            let y_end = r.y as usize + r.bin as usize * r.h as usize;
            ((y_end + 2 * r.bin as usize - 1) / 16, i)
        });
        let (mut left, mut n_edges) = (budget, 0usize);
        for i in order {
            let r = &rects[i];
            let n = r.w as usize * r.h as usize;
            let out: Vec<u16> = (0..n).map(|k| u16_at(&b, offsets[i] + 2 * k)).collect();
            let mut found = [Edge::default(); MAX_PER_RECT];
            let mut s = det.detect(r, i as u8, &out, &tables, &params, left, &mut found);
            left -= (s.edgels as u32).min(left);
            s.found = (s.found as usize).min(max_edges - n_edges) as u8;
            n_edges += s.found as usize;
            total += s.edgels as usize;
            fitted += s.fitted_edgels as usize;
            println!(
                "R {i} {} {} {} {} {} {} {} {} {} {} {}",
                r.x, r.y, r.w, r.h, r.bin, s.edgels, s.chains, s.dropped, s.fitted, s.kept, s.found
            );
            for e in &found[..s.found as usize] {
                println!(
                    "E {} {} {} {} {} {} {} {} {} {} {} {} {}",
                    e.rect, e.x0, e.y0, e.x1, e.y1, e.nx, e.ny, e.edgels, e.dark, e.bright, e.contrast, e.rms, e.flags
                );
            }
        }
        eprintln!("{f}: {total} edgels, {fitted} in fitted chains, {:?}", t.elapsed());
    }
}
