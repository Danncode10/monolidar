//! Marks the virtual LiDAR on the camera and depth images, and plots the range profile.

use crate::Frame;
use crate::colormap::Lut;
use crate::draw::{blend, disc, line};
use crate::lidar::Scan;

const WHITE: [u8; 3] = [255, 255, 255];
const PLOT_BG: [u8; 3] = [11, 11, 16];

/// Draws the scan line across a frame (the white line from the reel) and a dot on the
/// closest return.
pub fn scan_line(frame: &mut Frame, scan: &Scan) {
    let y = scan.row as f32 + 0.5;
    line(frame, (0.0, y), (frame.width as f32, y), 2.0, WHITE, 0.85);
    if let Some(near) = scan.beams.iter().min_by(|a, b| a.range.total_cmp(&b.range)) {
        disc(frame, near.column as f32 + 0.5, y, 6.0, WHITE, 1.0);
    }
}

/// A strip chart of range per beam: bars grow upward with closeness, colored by the palette.
pub fn range_profile(scan: &Scan, width: usize, height: usize, max_range: f32, lut: &Lut) -> Frame {
    let mut f = Frame {
        width,
        height,
        data: PLOT_BG
            .iter()
            .copied()
            .cycle()
            .take(width * height * 3)
            .collect(),
    };
    let n = scan.beams.len().max(1);
    for x in 0..width {
        let i = (x * n / width.max(1)).min(n - 1);
        let Some(b) = scan.beams.get(i).filter(|b| b.is_return(max_range)) else {
            continue;
        };
        let closeness = 1.0 - (b.range / max_range).clamp(0.0, 1.0);
        let bar = (closeness * (height as f32 - 2.0)).round() as usize;
        let color = lut.color(closeness);
        for y in height.saturating_sub(bar)..height {
            blend(&mut f, x as i32, y as i32, color, 1.0);
        }
    }
    f
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::colormap::Palette;
    use crate::lidar::Beam;

    fn scan(ranges: &[f32]) -> Scan {
        Scan {
            row: 4,
            beams: ranges
                .iter()
                .enumerate()
                .map(|(i, &r)| Beam {
                    column: i * 2,
                    azimuth: 0.0,
                    range: r,
                    x: 0.0,
                    z: r,
                })
                .collect(),
        }
    }

    #[test]
    fn scan_line_is_drawn_on_the_scan_row() {
        let mut f = Frame::new(20, 10);
        scan_line(&mut f, &scan(&[10.0, 3.0, 10.0]));
        assert!(f.get(15, 4)[0] > 200);
        assert_eq!(f.get(15, 0), [0, 0, 0]);
        // closest return (column 2) gets the dot
        assert_eq!(f.get(2, 4), WHITE);
    }

    #[test]
    fn closer_returns_get_taller_bars() {
        let lut = Lut::new(Palette::Gray);
        let f = range_profile(&scan(&[20.0, 1.0]), 2, 10, 20.0, &lut);
        assert_eq!(f.get(0, 5), PLOT_BG); // far: no bar
        assert_ne!(f.get(1, 5), PLOT_BG); // close: tall bar
    }
}
