//! 3D point clouds: every Nth pixel is back-projected through the camera at its relative
//! depth and keeps the camera color. Saved as PLY, which MeshLab, CloudCompare, Blender and
//! Open3D all open.

use std::io::Write;
use std::path::Path;

use crate::camera::{Camera, Point3};
use crate::lidar::{NO_RETURN_FRACTION, disparity_to_depth};
use crate::{Error, Frame, Map, Result};

/// A colored 3D point.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ColoredPoint {
    pub p: Point3,
    pub rgb: [u8; 3],
}

/// Back-projects a normalized disparity map. `step` skips pixels to keep files small; points
/// at the far limit (sky) are dropped.
pub fn build(
    norm: &Map,
    frame: &Frame,
    cam: &Camera,
    max_range: f32,
    step: usize,
) -> Vec<ColoredPoint> {
    let step = step.max(1);
    let mut points = Vec::new();
    for v in (0..norm.height).step_by(step) {
        for u in (0..norm.width).step_by(step) {
            let z = disparity_to_depth(norm.get(u, v), max_range);
            if z >= max_range * NO_RETURN_FRACTION {
                continue;
            }
            points.push(ColoredPoint {
                p: cam.unproject(u as f32 + 0.5, v as f32 + 0.5, z),
                rgb: frame.get(u, v),
            });
        }
    }
    points
}

/// Writes ASCII PLY. Y is flipped so "up" is +Y in viewers, as most expect.
pub fn write_ply(points: &[ColoredPoint], out: &mut impl Write) -> std::io::Result<()> {
    writeln!(out, "ply")?;
    writeln!(out, "format ascii 1.0")?;
    writeln!(
        out,
        "comment monolidar relative-depth point cloud (units are not metres)"
    )?;
    writeln!(out, "element vertex {}", points.len())?;
    for prop in ["x", "y", "z"] {
        writeln!(out, "property float {prop}")?;
    }
    for prop in ["red", "green", "blue"] {
        writeln!(out, "property uchar {prop}")?;
    }
    writeln!(out, "end_header")?;
    for c in points {
        writeln!(
            out,
            "{:.4} {:.4} {:.4} {} {} {}",
            c.p.x, -c.p.y, c.p.z, c.rgb[0], c.rgb[1], c.rgb[2]
        )?;
    }
    Ok(())
}

/// Saves a cloud to a `.ply` file.
pub fn save(points: &[ColoredPoint], path: &Path) -> Result<()> {
    if let Some(dir) = path.parent().filter(|d| !d.as_os_str().is_empty()) {
        std::fs::create_dir_all(dir).map_err(|e| Error::io(dir.display().to_string(), e))?;
    }
    let file = std::fs::File::create(path).map_err(|e| Error::io(path.display().to_string(), e))?;
    let mut w = std::io::BufWriter::new(file);
    write_ply(points, &mut w)
        .and_then(|()| w.flush())
        .map_err(|e| Error::io(path.display().to_string(), e))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn sky_is_dropped_and_step_thins_points() {
        let mut m = Map::new(4, 4);
        m.data[0] = 1.0; // one close pixel, the rest is "sky" (disparity 0)
        let f = Frame::new(4, 4);
        let cam = Camera::from_hfov(4, 4, 90.0);
        assert_eq!(build(&m, &f, &cam, 12.0, 1).len(), 1);
        let near = Map::from_raw(4, 4, vec![1.0; 16]).unwrap();
        assert_eq!(build(&near, &f, &cam, 12.0, 2).len(), 4);
    }

    #[test]
    fn points_keep_camera_color() {
        let m = Map::from_raw(1, 1, vec![1.0]).unwrap();
        let mut f = Frame::new(1, 1);
        f.set(0, 0, [10, 20, 30]);
        let pts = build(&m, &f, &Camera::from_hfov(1, 1, 60.0), 12.0, 1);
        assert_eq!(pts[0].rgb, [10, 20, 30]);
        assert!(pts[0].p.z > 0.0);
    }

    #[test]
    fn ply_header_matches_vertex_count() {
        let pts = vec![
            ColoredPoint {
                p: Point3 {
                    x: 1.0,
                    y: 2.0,
                    z: 3.0
                },
                rgb: [1, 2, 3],
            };
            3
        ];
        let mut buf = Vec::new();
        write_ply(&pts, &mut buf).unwrap();
        let text = String::from_utf8(buf).unwrap();
        assert!(text.contains("element vertex 3"));
        assert!(text.contains("1.0000 -2.0000 3.0000 1 2 3"));
        assert_eq!(text.lines().filter(|l| l.starts_with("1.0000")).count(), 3);
    }
}
