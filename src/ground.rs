//! Ground estimation. On flat ground seen by a level camera, disparity grows linearly with
//! the image row below the horizon: d(y) = a * y + b. The bottom of a road scene is mostly
//! ground, so a line fitted to each row's median disparity there gives the ground model.

use crate::Map;

/// The fitted ground line, d = slope * row + offset, in normalized disparity.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Ground {
    pub slope: f32,
    pub offset: f32,
}

impl Ground {
    /// Expected ground disparity at a row.
    pub fn disparity_at(&self, row: usize) -> f32 {
        self.slope * row as f32 + self.offset
    }

    /// The row where ground disparity reaches zero: the horizon.
    pub fn horizon(&self) -> Option<f32> {
        (self.slope > f32::EPSILON).then(|| -self.offset / self.slope)
    }
}

fn median(values: &mut [f32]) -> Option<f32> {
    if values.is_empty() {
        return None;
    }
    values.sort_by(f32::total_cmp);
    Some(values[values.len() / 2])
}

/// Least-squares line through (x, y) pairs. None if x has no spread.
fn fit_line(points: &[(f32, f32)]) -> Option<(f32, f32)> {
    let n = points.len() as f32;
    if points.len() < 2 {
        return None;
    }
    let mx = points.iter().map(|p| p.0).sum::<f32>() / n;
    let my = points.iter().map(|p| p.1).sum::<f32>() / n;
    let sxx: f32 = points.iter().map(|p| (p.0 - mx).powi(2)).sum();
    let sxy: f32 = points.iter().map(|p| (p.0 - mx) * (p.1 - my)).sum();
    if sxx <= f32::EPSILON {
        return None;
    }
    let slope = sxy / sxx;
    Some((slope, my - slope * mx))
}

/// Fits the ground line using rows from `from_frac` of the height down to the bottom.
/// Returns None when the result isn't ground-like (disparity must grow downward).
pub fn estimate(norm: &Map, from_frac: f32) -> Option<Ground> {
    let start = ((from_frac.clamp(0.0, 0.95)) * norm.height as f32) as usize;
    let mut row_buf = Vec::with_capacity(norm.width);
    let points: Vec<(f32, f32)> = (start..norm.height)
        .filter_map(|y| {
            row_buf.clear();
            row_buf.extend_from_slice(&norm.data[y * norm.width..(y + 1) * norm.width]);
            median(&mut row_buf).map(|m| (y as f32, m))
        })
        .collect();
    let (slope, offset) = fit_line(&points)?;
    (slope > 0.0).then_some(Ground { slope, offset })
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A synthetic road: disparity rises linearly below a horizon at row 4.
    fn road(w: usize, h: usize) -> Map {
        let data = (0..w * h)
            .map(|i| ((i / w) as f32 - 4.0).max(0.0) / (h as f32 - 4.0))
            .collect();
        Map::from_raw(w, h, data).unwrap()
    }

    #[test]
    fn fits_a_flat_road() {
        let m = road(10, 20);
        let g = estimate(&m, 0.5).unwrap();
        assert!((g.disparity_at(12) - m.get(0, 12)).abs() < 1e-4);
        assert!((g.horizon().unwrap() - 4.0).abs() < 1e-3);
    }

    #[test]
    fn a_car_in_a_few_columns_does_not_move_the_fit() {
        let mut m = road(20, 20);
        for y in 10..20 {
            for x in 8..11 {
                m.data[y * 20 + x] = 1.0;
            }
        }
        let g = estimate(&m, 0.5).unwrap();
        assert!((g.disparity_at(15) - m.get(0, 15)).abs() < 1e-3);
    }

    #[test]
    fn non_ground_scenes_give_none() {
        let flat = Map::from_raw(4, 10, vec![0.5; 40]).unwrap();
        assert!(estimate(&flat, 0.5).is_none());
    }

    #[test]
    fn median_and_line_helpers() {
        assert_eq!(median(&mut [3.0, 1.0, 2.0]), Some(2.0));
        assert_eq!(median(&mut []), None);
        assert_eq!(fit_line(&[(0.0, 1.0), (1.0, 3.0)]), Some((2.0, 1.0)));
        assert_eq!(fit_line(&[(1.0, 1.0), (1.0, 3.0)]), None);
    }
}
