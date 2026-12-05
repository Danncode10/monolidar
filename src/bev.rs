//! Bird's-eye view of a virtual LiDAR scan: the sensor at the bottom, free space as a fan,
//! returns as dots colored by distance (close = bright), range rings at a nice step.

use crate::Frame;
use crate::colormap::Lut;
use crate::draw::{disc, line, triangle};
use crate::lidar::Scan;

const BACKGROUND: [u8; 3] = [11, 11, 16];
const RING: [u8; 3] = [70, 70, 90];
const FREE: [u8; 3] = [255, 150, 60];
const SENSOR: [u8; 3] = [245, 245, 245];

/// Maps scan coordinates (x right, z forward, relative units) to pixels.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct View {
    pub width: usize,
    pub height: usize,
    pub max_range: f32,
    origin: (f32, f32),
    scale: f32,
}

impl View {
    /// A view of `width` x `height` pixels showing ranges up to `max_range`.
    pub fn new(width: usize, height: usize, max_range: f32) -> Self {
        let margin = (height as f32 * 0.06).max(4.0);
        let usable_h = height as f32 - 2.0 * margin;
        let scale =
            (usable_h / max_range.max(1.0)).min(width as f32 / 2.0 / max_range.max(1.0) * 1.6);
        Self {
            width,
            height,
            max_range,
            origin: (width as f32 / 2.0, height as f32 - margin),
            scale,
        }
    }

    /// A view zoomed to the scan's returns: the 90th-percentile return range plus headroom,
    /// rounded up to a nice number, never beyond `max_range`.
    pub fn fit(scan: &Scan, width: usize, height: usize, max_range: f32) -> Self {
        let mut ranges: Vec<f32> = scan
            .beams
            .iter()
            .filter(|b| b.is_return(max_range))
            .map(|b| b.z)
            .collect();
        ranges.sort_by(f32::total_cmp);
        let reach = ranges
            .get(ranges.len() * 9 / 10)
            .map_or(max_range, |r| nice_ceil(r * 1.4));
        Self::new(width, height, reach.clamp(2.0, max_range.max(2.0)))
    }

    /// Distance between range rings: 1, 2 or 5 times a power of ten, about 4 rings.
    pub fn ring_step(&self) -> f32 {
        nice_ceil(self.max_range / 4.0)
    }

    /// Pixel position of a top-down point.
    pub fn to_pixel(&self, x: f32, z: f32) -> (f32, f32) {
        (
            self.origin.0 + x * self.scale,
            self.origin.1 - z * self.scale,
        )
    }
}

/// Rounds up to 1, 2 or 5 times a power of ten.
pub fn nice_ceil(v: f32) -> f32 {
    if v <= 0.0 || !v.is_finite() {
        return 1.0;
    }
    let p = 10f32.powf(v.log10().floor());
    let m = v / p;
    let step = if m <= 1.0 {
        1.0
    } else if m <= 2.0 {
        2.0
    } else if m <= 5.0 {
        5.0
    } else {
        10.0
    };
    step * p
}

/// Renders one scan.
pub fn render(scan: &Scan, view: &View, lut: &Lut) -> Frame {
    let mut f = Frame {
        width: view.width,
        height: view.height,
        data: BACKGROUND
            .iter()
            .copied()
            .cycle()
            .take(view.width * view.height * 3)
            .collect(),
    };
    let origin = view.to_pixel(0.0, 0.0);

    // Range rings as dotted arcs across the forward half-plane.
    let step = view.ring_step();
    let mut r = step;
    while r <= view.max_range + 1e-3 {
        for step in 0..=180 {
            let a = (step as f32).to_radians();
            let (px, py) = view.to_pixel(r * a.cos(), r * a.sin());
            if step % 2 == 0 {
                disc(&mut f, px, py, 0.7, RING, 0.9);
            }
        }
        r += step;
    }

    // Free space: a fan of triangles from the sensor to each pair of neighbouring returns.
    // Beams past the view edge are clipped to it, keeping their direction.
    let ends: Vec<(f32, f32)> = scan
        .beams
        .iter()
        .map(|b| {
            let k = (view.max_range / b.z.max(1e-6)).min(1.0);
            view.to_pixel(b.x * k, b.z * k)
        })
        .collect();
    for pair in ends.windows(2) {
        triangle(&mut f, [origin, pair[0], pair[1]], FREE, 0.16);
    }

    // Field-of-view edges.
    if let (Some(first), Some(last)) = (ends.first(), ends.last()) {
        line(&mut f, origin, *first, 1.0, RING, 1.0);
        line(&mut f, origin, *last, 1.0, RING, 1.0);
    }

    // Returns, colored by closeness.
    for (b, &(px, py)) in scan.beams.iter().zip(&ends) {
        if !b.is_return(view.max_range) || b.z > view.max_range {
            continue;
        }
        let t = 1.0 - (b.range / view.max_range).clamp(0.0, 1.0);
        disc(&mut f, px, py, 2.2, lut.color(0.25 + 0.75 * t), 1.0);
    }

    // The robot.
    disc(&mut f, origin.0, origin.1, 5.0, SENSOR, 1.0);
    f
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::colormap::Palette;
    use crate::lidar::Beam;

    fn beam(x: f32, z: f32) -> Beam {
        Beam {
            column: 0,
            azimuth: x.atan2(z),
            range: (x * x + z * z).sqrt(),
            x,
            z,
        }
    }

    #[test]
    fn origin_is_bottom_center_and_forward_is_up() {
        let v = View::new(200, 100, 20.0);
        let (ox, oy) = v.to_pixel(0.0, 0.0);
        assert_eq!(ox, 100.0);
        assert!(oy > 90.0);
        let (_, fy) = v.to_pixel(0.0, 10.0);
        assert!(fy < oy);
    }

    #[test]
    fn max_range_fits_inside_the_view() {
        let v = View::new(200, 100, 20.0);
        let (_, top) = v.to_pixel(0.0, 20.0);
        assert!(top >= 0.0);
    }

    #[test]
    fn nice_ceil_rounds_to_1_2_5() {
        assert_eq!(nice_ceil(0.7), 1.0);
        assert_eq!(nice_ceil(1.5), 2.0);
        assert_eq!(nice_ceil(3.0), 5.0);
        assert_eq!(nice_ceil(7.0), 10.0);
        assert_eq!(nice_ceil(23.0), 50.0);
        assert_eq!(nice_ceil(-1.0), 1.0);
    }

    #[test]
    fn fit_zooms_to_close_returns() {
        let scan = Scan {
            row: 0,
            beams: vec![beam(0.0, 1.2), beam(0.5, 1.4), beam(0.0, 11.9)],
        };
        let v = View::fit(&scan, 100, 100, 12.0);
        assert_eq!(v.max_range, 2.0);
        let empty = Scan {
            row: 0,
            beams: vec![],
        };
        assert_eq!(View::fit(&empty, 100, 100, 12.0).max_range, 12.0);
    }

    #[test]
    fn no_return_beams_get_no_dot() {
        let v = View::new(120, 80, 20.0);
        let scan = Scan {
            row: 0,
            beams: vec![beam(0.0, 19.9)],
        };
        let f = render(&scan, &v, &Lut::new(Palette::Inferno));
        let (px, py) = v.to_pixel(0.0, 19.9);
        assert!(f.get(px as usize, py as usize)[0] < 120);
    }

    #[test]
    fn render_draws_sensor_and_returns() {
        let v = View::new(120, 80, 20.0);
        let scan = Scan {
            row: 0,
            beams: vec![beam(-5.0, 10.0), beam(0.0, 10.0), beam(5.0, 10.0)],
        };
        let f = render(&scan, &v, &Lut::new(Palette::Inferno));
        let (ox, oy) = v.to_pixel(0.0, 0.0);
        assert_eq!(f.get(ox as usize, oy as usize), SENSOR);
        let (px, py) = v.to_pixel(0.0, 10.0);
        assert_ne!(f.get(px as usize, py as usize), BACKGROUND);
    }
}
