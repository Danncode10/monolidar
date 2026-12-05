//! Temporal smoothing for video. Each frame's raw depth has its own min and max, so plain
//! per-frame normalization makes colors pulse. We low-pass the (min, max) range instead.

use crate::Map;
use crate::depth::{min_max, normalize_range};

/// Exponential moving average of the normalization range.
#[derive(Debug, Clone, PartialEq)]
pub struct RangeSmoother {
    alpha: f32,
    range: Option<(f32, f32)>,
}

impl RangeSmoother {
    /// `alpha` is how much each new frame counts (1 = no smoothing, 0.1 = very smooth).
    pub fn new(alpha: f32) -> Self {
        Self {
            alpha: alpha.clamp(0.01, 1.0),
            range: None,
        }
    }

    /// Updates with a raw depth map and returns the smoothed range.
    pub fn update(&mut self, raw: &Map) -> (f32, f32) {
        let current = min_max(raw).unwrap_or((0.0, 0.0));
        let next = match self.range {
            None => current,
            Some((lo, hi)) => (
                lo + (current.0 - lo) * self.alpha,
                hi + (current.1 - hi) * self.alpha,
            ),
        };
        self.range = Some(next);
        next
    }

    /// Normalizes a raw map with the smoothed range.
    pub fn normalize(&mut self, raw: &Map) -> Map {
        let range = self.update(raw);
        normalize_range(raw, range)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn map(lo: f32, hi: f32) -> Map {
        Map::from_raw(2, 1, vec![lo, hi]).unwrap()
    }

    #[test]
    fn first_frame_uses_its_own_range() {
        let mut s = RangeSmoother::new(0.2);
        assert_eq!(s.update(&map(1.0, 5.0)), (1.0, 5.0));
    }

    #[test]
    fn later_frames_move_part_of_the_way() {
        let mut s = RangeSmoother::new(0.5);
        s.update(&map(0.0, 10.0));
        assert_eq!(s.update(&map(2.0, 20.0)), (1.0, 15.0));
    }

    #[test]
    fn alpha_one_means_no_smoothing() {
        let mut s = RangeSmoother::new(1.0);
        s.update(&map(0.0, 10.0));
        assert_eq!(s.update(&map(3.0, 4.0)), (3.0, 4.0));
    }

    #[test]
    fn normalize_stays_in_unit_range() {
        let mut s = RangeSmoother::new(0.3);
        s.normalize(&map(0.0, 1.0));
        let out = s.normalize(&map(-5.0, 9.0));
        assert!(out.data.iter().all(|v| (0.0..=1.0).contains(v)));
    }
}
