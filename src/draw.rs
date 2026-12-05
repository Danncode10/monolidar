//! Tiny raster drawing kit: alpha-blended pixels, lines, discs and triangles.

use crate::Frame;

/// Blends `rgb` over the pixel at (x, y) with opacity `alpha` (0..1). Off-frame is ignored.
pub fn blend(frame: &mut Frame, x: i32, y: i32, rgb: [u8; 3], alpha: f32) {
    if x < 0 || y < 0 || x as usize >= frame.width || y as usize >= frame.height {
        return;
    }
    let (x, y) = (x as usize, y as usize);
    let a = alpha.clamp(0.0, 1.0);
    let old = frame.get(x, y);
    let mix = |o: u8, n: u8| (o as f32 * (1.0 - a) + n as f32 * a).round() as u8;
    frame.set(
        x,
        y,
        [
            mix(old[0], rgb[0]),
            mix(old[1], rgb[1]),
            mix(old[2], rgb[2]),
        ],
    );
}

/// A filled disc centered at (cx, cy).
pub fn disc(frame: &mut Frame, cx: f32, cy: f32, r: f32, rgb: [u8; 3], alpha: f32) {
    let r = r.max(0.5);
    let (x0, x1) = ((cx - r).floor() as i32, (cx + r).ceil() as i32);
    let (y0, y1) = ((cy - r).floor() as i32, (cy + r).ceil() as i32);
    for y in y0..=y1 {
        for x in x0..=x1 {
            let (dx, dy) = (x as f32 + 0.5 - cx, y as f32 + 0.5 - cy);
            if dx * dx + dy * dy <= r * r {
                blend(frame, x, y, rgb, alpha);
            }
        }
    }
}

/// A straight line of the given thickness, drawn as a row of discs.
pub fn line(
    frame: &mut Frame,
    from: (f32, f32),
    to: (f32, f32),
    width: f32,
    rgb: [u8; 3],
    alpha: f32,
) {
    let (dx, dy) = (to.0 - from.0, to.1 - from.1);
    let steps = dx.abs().max(dy.abs()).ceil().max(1.0) as usize;
    if width <= 1.0 {
        for i in 0..=steps {
            let t = i as f32 / steps as f32;
            blend(
                frame,
                (from.0 + dx * t).floor() as i32,
                (from.1 + dy * t).floor() as i32,
                rgb,
                alpha,
            );
        }
        return;
    }
    // Thick lines: union of discs, so blending each pixel once matters less than speed here.
    let mut mask = vec![false; frame.width * frame.height];
    let r = width / 2.0;
    for i in 0..=steps {
        let t = i as f32 / steps as f32;
        let (cx, cy) = (from.0 + dx * t, from.1 + dy * t);
        for y in (cy - r).floor() as i32..=(cy + r).ceil() as i32 {
            for x in (cx - r).floor() as i32..=(cx + r).ceil() as i32 {
                let (px, py) = (x as f32 + 0.5 - cx, y as f32 + 0.5 - cy);
                if x >= 0
                    && y >= 0
                    && (x as usize) < frame.width
                    && (y as usize) < frame.height
                    && px * px + py * py <= r * r
                {
                    mask[y as usize * frame.width + x as usize] = true;
                }
            }
        }
    }
    for (i, hit) in mask.iter().enumerate() {
        if *hit {
            blend(
                frame,
                (i % frame.width) as i32,
                (i / frame.width) as i32,
                rgb,
                alpha,
            );
        }
    }
}

/// A filled triangle (each pixel blended once).
pub fn triangle(frame: &mut Frame, p: [(f32, f32); 3], rgb: [u8; 3], alpha: f32) {
    let edge = |a: (f32, f32), b: (f32, f32), c: (f32, f32)| {
        (b.0 - a.0) * (c.1 - a.1) - (b.1 - a.1) * (c.0 - a.0)
    };
    let area = edge(p[0], p[1], p[2]);
    if area.abs() < f32::EPSILON {
        return;
    }
    let min_x = p
        .iter()
        .map(|q| q.0)
        .fold(f32::MAX, f32::min)
        .floor()
        .max(0.0) as i32;
    let max_x = p.iter().map(|q| q.0).fold(f32::MIN, f32::max).ceil() as i32;
    let min_y = p
        .iter()
        .map(|q| q.1)
        .fold(f32::MAX, f32::min)
        .floor()
        .max(0.0) as i32;
    let max_y = p.iter().map(|q| q.1).fold(f32::MIN, f32::max).ceil() as i32;
    for y in min_y..=max_y.min(frame.height as i32 - 1) {
        for x in min_x..=max_x.min(frame.width as i32 - 1) {
            let c = (x as f32 + 0.5, y as f32 + 0.5);
            let (w0, w1, w2) = (
                edge(p[1], p[2], c),
                edge(p[2], p[0], c),
                edge(p[0], p[1], c),
            );
            let inside = if area > 0.0 {
                w0 >= 0.0 && w1 >= 0.0 && w2 >= 0.0
            } else {
                w0 <= 0.0 && w1 <= 0.0 && w2 <= 0.0
            };
            if inside {
                blend(frame, x, y, rgb, alpha);
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn blend_mixes_and_ignores_outside() {
        let mut f = Frame::new(2, 2);
        blend(&mut f, 0, 0, [200, 100, 0], 0.5);
        blend(&mut f, -1, 5, [255, 255, 255], 1.0);
        assert_eq!(f.get(0, 0), [100, 50, 0]);
    }

    #[test]
    fn disc_covers_center_not_corners() {
        let mut f = Frame::new(11, 11);
        disc(&mut f, 5.5, 5.5, 3.0, [255, 0, 0], 1.0);
        assert_eq!(f.get(5, 5), [255, 0, 0]);
        assert_eq!(f.get(0, 0), [0, 0, 0]);
    }

    #[test]
    fn thin_line_hits_both_ends() {
        let mut f = Frame::new(10, 10);
        line(&mut f, (0.0, 0.0), (9.0, 9.0), 1.0, [9, 9, 9], 1.0);
        assert_eq!(f.get(0, 0), [9, 9, 9]);
        assert_eq!(f.get(9, 9), [9, 9, 9]);
        assert_eq!(f.get(9, 0), [0, 0, 0]);
    }

    #[test]
    fn thick_line_is_blended_once() {
        let mut f = Frame::new(20, 20);
        line(&mut f, (2.0, 10.0), (18.0, 10.0), 5.0, [200, 200, 200], 0.5);
        assert_eq!(f.get(10, 10), [100, 100, 100]);
        assert_eq!(f.get(10, 9), [100, 100, 100]);
    }

    #[test]
    fn triangle_fills_inside_either_winding() {
        for pts in [
            [(0.0, 0.0), (10.0, 0.0), (0.0, 10.0)],
            [(0.0, 0.0), (0.0, 10.0), (10.0, 0.0)],
        ] {
            let mut f = Frame::new(10, 10);
            triangle(&mut f, pts, [1, 2, 3], 1.0);
            assert_eq!(f.get(1, 1), [1, 2, 3]);
            assert_eq!(f.get(9, 9), [0, 0, 0]);
        }
    }
}
