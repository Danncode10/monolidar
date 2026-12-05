//! Post-processing of raw model output. Depth Anything predicts relative inverse depth
//! (disparity): bigger means closer. Values have no unit, so we rescale them to 0..1.

use crate::Map;

/// Smallest and largest finite values in a map, or `None` if it has none.
pub fn min_max(map: &Map) -> Option<(f32, f32)> {
    map.data
        .iter()
        .copied()
        .filter(|v| v.is_finite())
        .fold(None, |acc, v| match acc {
            None => Some((v, v)),
            Some((lo, hi)) => Some((lo.min(v), hi.max(v))),
        })
}

/// Min-max normalization to 0..1: d' = (d - d_min) / (d_max - d_min).
/// A flat map becomes all zeros; non-finite values become 0.
pub fn normalize(map: &Map) -> Map {
    normalize_range(map, min_max(map).unwrap_or((0.0, 0.0)))
}

/// Normalizes with a given (lo, hi) range, clamping to 0..1.
pub fn normalize_range(map: &Map, (lo, hi): (f32, f32)) -> Map {
    let span = hi - lo;
    let data = map
        .data
        .iter()
        .map(|&v| {
            if !v.is_finite() || span <= f32::EPSILON {
                0.0
            } else {
                ((v - lo) / span).clamp(0.0, 1.0)
            }
        })
        .collect();
    Map {
        width: map.width,
        height: map.height,
        data,
    }
}

/// Quantizes a 0..1 map to 0..255, the d' = 255 * (d - min) / (max - min) step.
pub fn to_u8(norm: &Map) -> Vec<u8> {
    norm.data
        .iter()
        .map(|&v| (v.clamp(0.0, 1.0) * 255.0).round() as u8)
        .collect()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn normalize_spans_zero_to_one() {
        let m = Map::from_raw(3, 1, vec![2.0, 4.0, 6.0]).unwrap();
        assert_eq!(normalize(&m).data, vec![0.0, 0.5, 1.0]);
    }

    #[test]
    fn flat_map_is_zero_not_nan() {
        let m = Map::from_raw(2, 1, vec![5.0, 5.0]).unwrap();
        assert_eq!(normalize(&m).data, vec![0.0, 0.0]);
    }

    #[test]
    fn non_finite_values_are_ignored() {
        let m = Map::from_raw(3, 1, vec![f32::NAN, 1.0, 3.0]).unwrap();
        assert_eq!(min_max(&m), Some((1.0, 3.0)));
        assert_eq!(normalize(&m).data[0], 0.0);
    }

    #[test]
    fn to_u8_hits_both_ends() {
        let m = Map::from_raw(2, 1, vec![0.0, 1.0]).unwrap();
        assert_eq!(to_u8(&m), vec![0, 255]);
    }

    #[test]
    fn range_clamps_outliers() {
        let m = Map::from_raw(2, 1, vec![-10.0, 10.0]).unwrap();
        assert_eq!(normalize_range(&m, (0.0, 1.0)).data, vec![0.0, 1.0]);
    }
}
