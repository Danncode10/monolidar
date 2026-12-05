//! Virtual LiDAR: reads one horizontal band of the depth map as a 2D laser scan, the way a
//! planar LiDAR on a robot sweeps one plane. Depth is relative (no metres), so ranges are in
//! "units" where the closest thing in the scene is about 1 and the far limit is `max_range`.

use crate::Map;
use crate::camera::Camera;
use crate::ground::Ground;

/// Turns normalized disparity (0 = farthest, 1 = closest) into relative forward depth.
/// Disparity is inverse depth, so z = 1 / (d + 1/max_range): d=1 gives ~1, d=0 gives max_range.
pub fn disparity_to_depth(d: f32, max_range: f32) -> f32 {
    let max_range = max_range.max(1.0);
    1.0 / (d.clamp(0.0, 1.0) + 1.0 / max_range)
}

/// Settings for one scan.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ScanConfig {
    /// Scan row as a fraction of the image height (0 = top, 1 = bottom).
    pub row: f32,
    /// Height of the band around the row that is searched, in pixels.
    pub band: usize,
    /// Number of beams across the image width.
    pub beams: usize,
    /// Far limit in relative units.
    pub max_range: f32,
    /// A pixel counts as ground when its disparity is within this fraction of the ground
    /// model's value for its row.
    pub ground_margin: f32,
}

impl Default for ScanConfig {
    fn default() -> Self {
        Self {
            row: 0.74,
            band: 9,
            beams: 181,
            max_range: 12.0,
            ground_margin: 0.12,
        }
    }
}

/// One beam of the scan.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Beam {
    /// Pixel column the beam was read from.
    pub column: usize,
    /// Horizontal angle in radians (negative = left).
    pub azimuth: f32,
    /// Distance along the beam, relative units.
    pub range: f32,
    /// Top-down position: x right, z forward.
    pub x: f32,
    pub z: f32,
}

impl Beam {
    /// True when nothing was hit before the far limit (a real LiDAR reports no return).
    pub fn is_return(&self, max_range: f32) -> bool {
        self.z < max_range * NO_RETURN_FRACTION
    }
}

/// Beams whose forward depth reaches this fraction of `max_range` count as "no return".
pub const NO_RETURN_FRACTION: f32 = 0.95;

/// A full sweep, left to right.
#[derive(Debug, Clone, PartialEq)]
pub struct Scan {
    pub row: usize,
    pub beams: Vec<Beam>,
}

/// The pixel row a config points at, for a map of the given height.
pub fn scan_row(cfg: &ScanConfig, height: usize) -> usize {
    ((cfg.row.clamp(0.0, 1.0) * height as f32) as usize).min(height.saturating_sub(1))
}

/// Sweeps the band of a normalized disparity map. In each column the closest value in the
/// band wins, like the first return of a laser. With a ground model, pixels that look like
/// ground are skipped, so the road isn't reported as an obstacle.
pub fn scan(norm: &Map, cam: &Camera, cfg: &ScanConfig, ground: Option<&Ground>) -> Scan {
    let row = scan_row(cfg, norm.height);
    let half = cfg.band / 2;
    let (top, bottom) = (row.saturating_sub(half), (row + half).min(norm.height - 1));
    let beams = cfg.beams.clamp(1, norm.width);
    let beams = (0..beams)
        .map(|i| {
            let column = if beams == 1 {
                norm.width / 2
            } else {
                i * (norm.width - 1) / (beams - 1)
            };
            let closest = (top..=bottom)
                .map(|y| (y, norm.get(column, y)))
                .filter(|&(y, d)| {
                    ground.is_none_or(|g| d > g.disparity_at(y) * (1.0 + cfg.ground_margin))
                })
                .map(|(_, d)| d)
                .fold(0.0f32, f32::max);
            let z = disparity_to_depth(closest, cfg.max_range);
            let azimuth = cam.azimuth(column as f32 + 0.5);
            Beam {
                column,
                azimuth,
                range: z / azimuth.cos(),
                x: z * azimuth.tan(),
                z,
            }
        })
        .collect();
    Scan { row, beams }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn disparity_maps_to_sane_depths() {
        assert!((disparity_to_depth(0.0, 20.0) - 20.0).abs() < 1e-4);
        assert!((disparity_to_depth(1.0, 20.0) - 1.0 / 1.05).abs() < 1e-4);
        assert!(disparity_to_depth(0.8, 20.0) < disparity_to_depth(0.2, 20.0));
    }

    #[test]
    fn scan_row_is_clamped() {
        let cfg = ScanConfig {
            row: 2.0,
            ..ScanConfig::default()
        };
        assert_eq!(scan_row(&cfg, 100), 99);
    }

    #[test]
    fn closer_object_in_band_gives_shorter_range() {
        // Far everywhere except a close blob in the middle columns.
        let (w, h) = (20, 10);
        let mut m = Map::new(w, h);
        for y in 5..8 {
            for x in 8..12 {
                m.data[y * w + x] = 1.0;
            }
        }
        let cam = Camera::from_hfov(w, h, 90.0);
        let cfg = ScanConfig {
            row: 0.6,
            band: 3,
            beams: 20,
            max_range: 20.0,
            ground_margin: 0.1,
        };
        let s = scan(&m, &cam, &cfg, None);
        assert_eq!(s.beams.len(), 20);
        assert!(s.beams[10].range < 2.0);
        assert!(s.beams[0].range > 19.0);
    }

    #[test]
    fn ground_pixels_are_skipped() {
        // Road everywhere at the scan row, plus one car column that is closer than the road.
        let (w, h) = (10, 10);
        let g = Ground {
            slope: 0.1,
            offset: -0.2,
        };
        let mut m = Map::new(w, h);
        for y in 0..h {
            for x in 0..w {
                m.data[y * w + x] = g.disparity_at(y).max(0.0);
            }
        }
        for y in 0..h {
            m.data[y * w + 5] = 0.95;
        }
        let cam = Camera::from_hfov(w, h, 90.0);
        let cfg = ScanConfig {
            row: 0.6,
            band: 3,
            beams: 10,
            ..ScanConfig::default()
        };
        let s = scan(&m, &cam, &cfg, Some(&g));
        assert!(s.beams[5].is_return(cfg.max_range));
        assert!(!s.beams[0].is_return(cfg.max_range));
        // Without the ground model the road is a wall of returns.
        let s = scan(&m, &cam, &cfg, None);
        assert!(s.beams[0].is_return(cfg.max_range));
    }

    #[test]
    fn far_limit_is_no_return() {
        let near = Beam {
            column: 0,
            azimuth: 0.0,
            range: 3.0,
            x: 0.0,
            z: 3.0,
        };
        let far = Beam {
            z: 19.9,
            range: 19.9,
            ..near
        };
        assert!(near.is_return(20.0));
        assert!(!far.is_return(20.0));
    }

    #[test]
    fn beams_sweep_left_to_right() {
        let m = Map::new(50, 10);
        let cam = Camera::from_hfov(50, 10, 80.0);
        let s = scan(&m, &cam, &ScanConfig::default(), None);
        assert_eq!(s.beams.len(), 50); // capped at image width
        assert!(s.beams.first().unwrap().azimuth < 0.0);
        assert!(s.beams.last().unwrap().azimuth > 0.0);
        assert!(s.beams.first().unwrap().x < 0.0);
    }
}
