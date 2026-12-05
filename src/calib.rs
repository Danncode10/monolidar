//! Turning relative depth into approximate metres with one known distance.
//!
//! The model predicts disparity (inverse depth) up to an unknown scale: d = k / z. Point the
//! crosshair at something a known distance away and press C: k = z_known * d. After that,
//! z = k / d for any pixel. The model's scale also drifts a little between frames and it
//! ignores a small offset, so treat the result as an estimate, not a tape measure.

use crate::Map;

/// Median raw disparity in a square patch around (x, y): steadier than one pixel.
pub fn sample(raw: &Map, x: usize, y: usize, radius: usize) -> Option<f32> {
    let mut values: Vec<f32> = (y.saturating_sub(radius)..=(y + radius).min(raw.height - 1))
        .flat_map(|py| {
            (x.saturating_sub(radius)..=(x + radius).min(raw.width - 1)).map(move |px| (px, py))
        })
        .map(|(px, py)| raw.get(px, py))
        .filter(|v| v.is_finite() && *v > 0.0)
        .collect();
    if values.is_empty() {
        return None;
    }
    values.sort_by(f32::total_cmp);
    Some(values[values.len() / 2])
}

/// A metric scale learned from one known distance.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Calibration {
    k: f32,
}

impl Calibration {
    /// Learns the scale: the thing at disparity `disparity` is `metres` away.
    pub fn from_known(disparity: f32, metres: f32) -> Option<Self> {
        (disparity > 0.0 && metres > 0.0 && disparity.is_finite() && metres.is_finite()).then_some(
            Self {
                k: disparity * metres,
            },
        )
    }

    /// Distance in metres for a raw disparity, or None for sky / invalid values.
    pub fn metres(&self, disparity: f32) -> Option<f32> {
        (disparity > 0.0 && disparity.is_finite()).then(|| self.k / disparity)
    }
}

/// Formats a distance the way the live view shows it.
pub fn format_distance(calibration: Option<&Calibration>, disparity: Option<f32>) -> String {
    match (calibration, disparity) {
        (Some(c), Some(d)) => match c.metres(d) {
            Some(m) if m < 1.0 => format!("~{:.0} CM", m * 100.0),
            Some(m) => format!("~{m:.2} M"),
            None => "--".into(),
        },
        (None, Some(d)) => format!("REL {:.1}", 100.0 / d.max(1e-3)),
        _ => "--".into(),
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn calibrated_point_reads_back_its_distance() {
        let c = Calibration::from_known(40.0, 1.5).unwrap();
        assert!((c.metres(40.0).unwrap() - 1.5).abs() < 1e-6);
    }

    #[test]
    fn twice_the_disparity_is_half_the_distance() {
        let c = Calibration::from_known(10.0, 2.0).unwrap();
        assert!((c.metres(20.0).unwrap() - 1.0).abs() < 1e-6);
    }

    #[test]
    fn invalid_inputs_are_rejected() {
        assert!(Calibration::from_known(0.0, 1.0).is_none());
        assert!(Calibration::from_known(5.0, -1.0).is_none());
        let c = Calibration::from_known(5.0, 1.0).unwrap();
        assert!(c.metres(0.0).is_none());
        assert!(c.metres(f32::NAN).is_none());
    }

    #[test]
    fn sample_takes_the_patch_median() {
        let mut m = Map::from_raw(5, 5, vec![2.0; 25]).unwrap();
        m.data[12] = 100.0; // one hot pixel at the center
        assert_eq!(sample(&m, 2, 2, 1), Some(2.0));
        assert_eq!(sample(&m, 0, 0, 1), Some(2.0)); // clipped at the corner
        let zeros = Map::new(3, 3);
        assert_eq!(sample(&zeros, 1, 1, 1), None);
    }

    #[test]
    fn distances_are_formatted_for_the_screen() {
        let c = Calibration::from_known(10.0, 1.0).unwrap();
        assert_eq!(format_distance(Some(&c), Some(10.0)), "~1.00 M");
        assert_eq!(format_distance(Some(&c), Some(20.0)), "~50 CM");
        assert_eq!(format_distance(None, Some(50.0)), "REL 2.0");
        assert_eq!(format_distance(None, None), "--");
    }
}
