//! End-to-end checks through the public library API, with a synthetic road scene standing in
//! for the neural network (so the tests run without the model file).

#![allow(clippy::expect_used)] // test helpers may stop the test on bad fixtures

use monolidar::Frame;
use monolidar::Map;
use monolidar::camera::Camera;
use monolidar::cloud;
use monolidar::depth::normalize;
use monolidar::ground;
use monolidar::lidar::{ScanConfig, scan};

/// A road scene: ground disparity grows below a horizon, plus a box-shaped car in the middle
/// that is closer than the road around it.
fn street(w: usize, h: usize) -> Map {
    let horizon = h as f32 * 0.4;
    let mut data = vec![0.0f32; w * h];
    for y in 0..h {
        for x in 0..w {
            let ground = ((y as f32 - horizon) / (h as f32 - horizon)).max(0.0);
            data[y * w + x] = ground;
        }
    }
    // The car: rows 0.55..0.8, columns 0.45..0.55, disparity as if it stood at row 0.8.
    let car_d = ((h as f32 * 0.8) - horizon) / (h as f32 - horizon);
    for y in (h * 55 / 100)..(h * 80 / 100) {
        for x in (w * 45 / 100)..(w * 55 / 100) {
            data[y * w + x] = car_d;
        }
    }
    Map::from_raw(w, h, data).expect("valid map")
}

#[test]
fn virtual_lidar_finds_the_car_and_ignores_the_road() {
    let (w, h) = (200, 100);
    let depth = normalize(&street(w, h));
    let cam = Camera::from_hfov(w, h, 80.0);
    let cfg = ScanConfig {
        row: 0.65,
        band: 5,
        beams: 41,
        ..ScanConfig::default()
    };
    let g = ground::estimate(&depth, cfg.row).expect("road is ground-like");
    let s = scan(&depth, &cam, &cfg, Some(&g));

    let hits: Vec<_> = s
        .beams
        .iter()
        .filter(|b| b.is_return(cfg.max_range))
        .collect();
    assert!(!hits.is_empty(), "the car should be detected");
    // Every hit is near the image center, where the car is.
    for b in &hits {
        assert!(
            b.azimuth.abs() < 8f32.to_radians(),
            "hit at {}",
            b.azimuth.to_degrees()
        );
    }
    // The leftmost and rightmost beams see only road.
    assert!(!s.beams[0].is_return(cfg.max_range));
    assert!(!s.beams[40].is_return(cfg.max_range));
}

#[test]
fn point_cloud_puts_the_car_in_front_of_the_camera() {
    let (w, h) = (120, 60);
    let depth = normalize(&street(w, h));
    let frame = Frame::new(w, h);
    let cam = Camera::from_hfov(w, h, 80.0);
    let points = cloud::build(&depth, &frame, &cam, 12.0, 1);
    assert!(!points.is_empty());
    assert!(points.iter().all(|c| c.p.z > 0.0 && c.p.z.is_finite()));
    // Ground points below the horizon are below the camera (y down is positive).
    assert!(points.iter().any(|c| c.p.y > 0.0));
}
