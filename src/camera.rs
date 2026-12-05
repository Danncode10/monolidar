//! Pinhole camera model. Turns pixel columns into ray angles and pixels + depth into 3D points.
//! Without calibration we assume a horizontal field of view (dashcams are ~70-90 degrees).

/// Intrinsics of a pinhole camera, in pixels.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Camera {
    pub fx: f32,
    pub fy: f32,
    pub cx: f32,
    pub cy: f32,
}

/// A 3D point in camera coordinates: x right, y down, z forward.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Point3 {
    pub x: f32,
    pub y: f32,
    pub z: f32,
}

impl Camera {
    /// A camera with square pixels, the principal point at the center, and the given
    /// horizontal field of view in degrees.
    pub fn from_hfov(width: usize, height: usize, hfov_deg: f32) -> Self {
        let hfov = hfov_deg.clamp(1.0, 179.0).to_radians();
        let fx = width as f32 / 2.0 / (hfov / 2.0).tan();
        Self {
            fx,
            fy: fx,
            cx: width as f32 / 2.0,
            cy: height as f32 / 2.0,
        }
    }

    /// Horizontal angle of the ray through pixel column `u`, in radians. 0 = straight ahead,
    /// negative = left.
    pub fn azimuth(&self, u: f32) -> f32 {
        ((u - self.cx) / self.fx).atan()
    }

    /// Back-projects pixel (u, v) at forward depth `z` into a 3D point.
    pub fn unproject(&self, u: f32, v: f32, z: f32) -> Point3 {
        Point3 {
            x: (u - self.cx) / self.fx * z,
            y: (v - self.cy) / self.fy * z,
            z,
        }
    }

    /// Projects a 3D point back to pixel coordinates (None if behind the camera).
    pub fn project(&self, p: Point3) -> Option<(f32, f32)> {
        (p.z > 0.0).then(|| (self.fx * p.x / p.z + self.cx, self.fy * p.y / p.z + self.cy))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn ninety_degree_fov_gives_half_width_focal_length() {
        let c = Camera::from_hfov(640, 480, 90.0);
        assert!((c.fx - 320.0).abs() < 1e-3);
        assert_eq!((c.cx, c.cy), (320.0, 240.0));
    }

    #[test]
    fn azimuth_spans_the_field_of_view() {
        let c = Camera::from_hfov(640, 480, 90.0);
        assert!(c.azimuth(320.0).abs() < 1e-6);
        assert!((c.azimuth(640.0) - 45f32.to_radians()).abs() < 1e-4);
        assert!(c.azimuth(0.0) < 0.0);
    }

    #[test]
    fn unproject_then_project_round_trips() {
        let c = Camera::from_hfov(100, 50, 70.0);
        let p = c.unproject(80.0, 10.0, 3.5);
        let (u, v) = c.project(p).unwrap();
        assert!((u - 80.0).abs() < 1e-3 && (v - 10.0).abs() < 1e-3);
    }

    #[test]
    fn points_behind_do_not_project() {
        let c = Camera::from_hfov(100, 50, 70.0);
        assert!(
            c.project(Point3 {
                x: 0.0,
                y: 0.0,
                z: -1.0
            })
            .is_none()
        );
    }
}
