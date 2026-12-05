//! Bilinear resampling for frames and maps (half-pixel centers, like OpenCV's INTER_LINEAR).

use crate::{Frame, Map};

/// For each output coordinate, the two source indices and the blend weight of the second.
fn axis_taps(src: usize, dst: usize) -> Vec<(usize, usize, f32)> {
    let scale = src as f32 / dst as f32;
    (0..dst)
        .map(|o| {
            let s = ((o as f32 + 0.5) * scale - 0.5).max(0.0);
            let i0 = (s.floor() as usize).min(src - 1);
            let i1 = (i0 + 1).min(src - 1);
            (i0, i1, s - i0 as f32)
        })
        .collect()
}

/// Resizes an RGB frame with bilinear filtering. A zero target size returns the input unchanged.
pub fn resize_frame(src: &Frame, width: usize, height: usize) -> Frame {
    if width == 0 || height == 0 || (width == src.width && height == src.height) {
        return src.clone();
    }
    let xs = axis_taps(src.width, width);
    let ys = axis_taps(src.height, height);
    let mut out = Frame::new(width, height);
    for (y, &(y0, y1, wy)) in ys.iter().enumerate() {
        for (x, &(x0, x1, wx)) in xs.iter().enumerate() {
            let (a, b, c, d) = (
                src.get(x0, y0),
                src.get(x1, y0),
                src.get(x0, y1),
                src.get(x1, y1),
            );
            let mut px = [0u8; 3];
            for ch in 0..3 {
                let top = a[ch] as f32 * (1.0 - wx) + b[ch] as f32 * wx;
                let bot = c[ch] as f32 * (1.0 - wx) + d[ch] as f32 * wx;
                px[ch] = (top * (1.0 - wy) + bot * wy).round().clamp(0.0, 255.0) as u8;
            }
            out.set(x, y, px);
        }
    }
    out
}

/// Resizes a single-channel map with bilinear filtering.
pub fn resize_map(src: &Map, width: usize, height: usize) -> Map {
    if width == 0 || height == 0 || (width == src.width && height == src.height) {
        return src.clone();
    }
    let xs = axis_taps(src.width, width);
    let ys = axis_taps(src.height, height);
    let mut data = Vec::with_capacity(width * height);
    for &(y0, y1, wy) in &ys {
        for &(x0, x1, wx) in &xs {
            let top = src.get(x0, y0) * (1.0 - wx) + src.get(x1, y0) * wx;
            let bot = src.get(x0, y1) * (1.0 - wx) + src.get(x1, y1) * wx;
            data.push(top * (1.0 - wy) + bot * wy);
        }
    }
    Map {
        width,
        height,
        data,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn uniform_frame_stays_uniform() {
        let src = Frame::from_raw(3, 3, vec![100; 27]).unwrap();
        let out = resize_frame(&src, 7, 5);
        assert_eq!((out.width, out.height), (7, 5));
        assert!(out.data.iter().all(|&v| v == 100));
    }

    #[test]
    fn same_size_is_identity() {
        let src = Frame::from_raw(2, 1, vec![1, 2, 3, 4, 5, 6]).unwrap();
        assert_eq!(resize_frame(&src, 2, 1), src);
    }

    #[test]
    fn upscaled_map_interpolates_between_values() {
        let src = Map::from_raw(2, 1, vec![0.0, 1.0]).unwrap();
        let out = resize_map(&src, 4, 1);
        assert_eq!(out.data[0], 0.0);
        assert_eq!(out.data[3], 1.0);
        assert!(out.data[1] > 0.0 && out.data[1] < out.data[2]);
    }

    #[test]
    fn downscale_averages_neighbours() {
        let src = Map::from_raw(2, 1, vec![0.0, 2.0]).unwrap();
        let out = resize_map(&src, 1, 1);
        assert!((out.data[0] - 1.0).abs() < 1e-6);
    }
}
