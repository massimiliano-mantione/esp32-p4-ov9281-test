//! The ring-shaped useful area of a downward fisheye image: the image circle out to the horizon,
//! minus the robot's own shadow on the floor (lens and robot model). `rects::band_cover` covers it
//! with rectangles.

#[allow(unused_imports)]
use crate::fmath::F32Ext;

/// The area to encode, in raw pixels: the annulus `r_in ..= r_out` around the centre of the image
/// circle, minus what `occluder` hides (if any).
#[derive(Clone, Copy, Debug)]
pub struct RingGeometry {
    pub cx: f32,
    pub cy: f32,
    pub r_in: f32,
    pub r_out: f32,
    pub occluder: Option<Occluder>,
}

/// The robot's own shadow on the floor, for a downward fisheye with an equidistant projection
/// (r = `px_per_rad` * angle from the vertical) at `height` mm above the floor: a pixel is hidden
/// if the floor point it sees lies inside the convex polygon `shadow` (floor mm, x to the right,
/// y forwards; the robot's front is image up). Pixels at or beyond the horizon are always hidden.
#[derive(Clone, Copy, Debug)]
pub struct Occluder {
    pub px_per_rad: f32,
    pub height: f32,
    pub shadow: [(f32, f32); 8],
    pub n: usize,
}

impl Occluder {
    /// Shadow of a `half`-mm half-size square robot `top` mm high, under a camera at its centre
    /// `height` mm above the floor, whose front slopes down from the top at y = `slope_from` to
    /// the floor at the blade tip (y = `half`). Each corner of the robot's outline projects from
    /// the camera onto the floor; lines project to lines, so the shadow is their polygon.
    pub fn sloped_box(px_per_rad: f32, height: f32, half: f32, top: f32, slope_from: f32) -> Self {
        let k = height / (height - top); // projection of the top's outline onto the floor
        let mut shadow = [(0.0, 0.0); 8];
        let pts = [
            (-half * k, -half * k),
            (half * k, -half * k),
            (half * k, slope_from * k),
            (half, half),
            (-half, half),
            (-half * k, slope_from * k),
        ];
        shadow[..pts.len()].copy_from_slice(&pts);
        Self { px_per_rad, height, shadow, n: pts.len() }
    }

    /// True if the floor point seen by the pixel at offset (dx, dy) from the centre is visible.
    pub fn visible(&self, dx: f32, dy: f32) -> bool {
        let r = (dx * dx + dy * dy).sqrt();
        let theta = r / self.px_per_rad;
        if theta >= core::f32::consts::FRAC_PI_2 {
            return false;
        }
        if r < 0.5 {
            return false; // straight down: the robot itself
        }
        let d = self.height * theta.tan() / r;
        let (x, y) = (d * dx, -d * dy);
        // Inside a convex polygon: on the same side of every edge.
        let pts = &self.shadow[..self.n];
        let mut sign = 0.0f32;
        for i in 0..pts.len() {
            let (x1, y1) = pts[i];
            let (x2, y2) = pts[(i + 1) % pts.len()];
            let c = (x2 - x1) * (y - y1) - (y2 - y1) * (x - x1);
            if c == 0.0 {
                continue;
            }
            if sign == 0.0 {
                sign = c.signum();
            } else if c.signum() != sign {
                return true; // outside the shadow
            }
        }
        false
    }
}

impl RingGeometry {
    /// True if the pixel at window coordinates (x, y) is in the area.
    pub fn contains(&self, x: f32, y: f32) -> bool {
        let (dx, dy) = (x - self.cx, y - self.cy);
        let r2 = dx * dx + dy * dy;
        if r2 < self.r_in * self.r_in || r2 > self.r_out * self.r_out {
            return false;
        }
        self.occluder.is_none_or(|o| o.visible(dx, dy))
    }

    /// Distance of window pixel (x, y) from the centre.
    pub fn radius(&self, x: f32, y: f32) -> f32 {
        let (dx, dy) = (x - self.cx, y - self.cy);
        (dx * dx + dy * dy).sqrt()
    }

    /// `inside[u]` = `contains(u, y)` for the pixels u of `range` (others untouched). Coarse to
    /// fine: the test is expensive (~1800 cycles), so it is evaluated every `STEP` pixels, and pixel
    /// by pixel only between two samples that differ (features narrower than STEP can be missed:
    /// the shapes here are an annulus minus a convex shadow).
    pub fn scan_row(&self, y: f32, range: core::ops::Range<usize>, inside: &mut [bool]) {
        const STEP: usize = 8;
        let (mut u, end) = (range.start, range.end - 1);
        let mut prev = self.contains(u as f32, y);
        inside[u] = prev;
        while u < end {
            let next = (u + STEP).min(end);
            let at = self.contains(next as f32, y);
            if at != prev {
                for w in u + 1..next {
                    inside[w] = self.contains(w as f32, y);
                }
            } else {
                inside[u + 1..next].fill(at);
            }
            inside[next] = at;
            (u, prev) = (next, at);
        }
    }
}

