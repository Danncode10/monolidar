//! The closest obstacle in a scan, the number a robot's safety stop or a dashcam warning
//! would act on.

use crate::lidar::Scan;

/// Where the obstacle is, in plain words.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Side {
    Left,
    Ahead,
    Right,
}

/// The nearest return of a scan.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Nearest {
    pub range: f32,
    pub bearing_deg: f32,
    pub side: Side,
}

/// Beams within this many degrees of straight ahead count as "ahead".
pub const AHEAD_DEG: f32 = 10.0;

/// The closest beam that hit something, or None if the way is clear.
pub fn nearest(scan: &Scan, max_range: f32) -> Option<Nearest> {
    scan.beams
        .iter()
        .filter(|b| b.is_return(max_range))
        .min_by(|a, b| a.range.total_cmp(&b.range))
        .map(|b| {
            let bearing_deg = b.azimuth.to_degrees();
            let side = if bearing_deg < -AHEAD_DEG {
                Side::Left
            } else if bearing_deg > AHEAD_DEG {
                Side::Right
            } else {
                Side::Ahead
            };
            Nearest {
                range: b.range,
                bearing_deg,
                side,
            }
        })
}

impl std::fmt::Display for Nearest {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        let side = match self.side {
            Side::Left => "left",
            Side::Ahead => "ahead",
            Side::Right => "right",
        };
        write!(
            f,
            "nearest obstacle {side}: {:.2} units at {:+.1} deg",
            self.range, self.bearing_deg
        )
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::lidar::Beam;

    fn beam(deg: f32, range: f32) -> Beam {
        Beam {
            column: 0,
            azimuth: deg.to_radians(),
            range,
            x: 0.0,
            z: range,
        }
    }

    #[test]
    fn picks_the_closest_hit() {
        let scan = Scan {
            row: 0,
            beams: vec![beam(-30.0, 4.0), beam(2.0, 1.5), beam(25.0, 3.0)],
        };
        let n = nearest(&scan, 12.0).unwrap();
        assert_eq!(n.side, Side::Ahead);
        assert_eq!(n.range, 1.5);
    }

    #[test]
    fn sides_follow_the_bearing() {
        let left = Scan {
            row: 0,
            beams: vec![beam(-20.0, 2.0)],
        };
        let right = Scan {
            row: 0,
            beams: vec![beam(20.0, 2.0)],
        };
        assert_eq!(nearest(&left, 12.0).unwrap().side, Side::Left);
        assert_eq!(nearest(&right, 12.0).unwrap().side, Side::Right);
    }

    #[test]
    fn clear_road_has_no_obstacle() {
        let scan = Scan {
            row: 0,
            beams: vec![beam(0.0, 11.9)],
        };
        assert!(nearest(&scan, 12.0).is_none());
    }

    #[test]
    fn display_is_readable() {
        let n = Nearest {
            range: 1.234,
            bearing_deg: -15.0,
            side: Side::Left,
        };
        assert_eq!(
            n.to_string(),
            "nearest obstacle left: 1.23 units at -15.0 deg"
        );
    }
}
