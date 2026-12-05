//! `monolidar live`: the webcam in a window with depth, a virtual LiDAR and the distance at
//! the crosshair, updated as fast as the model runs.
//!
//! Three threads: ffmpeg capture (in `webcam`), a depth worker that always takes the newest
//! frame, and this window loop, which redraws the camera at full rate and the depth panels
//! whenever a new result arrives.

use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Mutex, MutexGuard};
use std::time::{Duration, Instant};

use minifb::{Key, KeyRepeat, Window, WindowOptions};

use crate::bev::{self, View};
use crate::calib::{self, Calibration};
use crate::camera::Camera;
use crate::colormap::{Lut, Palette};
use crate::compose::{hstack, vstack};
use crate::depth::normalize;
use crate::draw::{disc, line};
use crate::estimator::DepthSource;
use crate::font::{draw_label, text_width};
use crate::ground;
use crate::lidar::{ScanConfig, scan};
use crate::obstacle::{Side, nearest};
use crate::overlay;
use crate::webcam::{Webcam, WebcamConfig};
use crate::{Frame, Map, Result, imageio};

/// Settings for the live view.
#[derive(Debug, Clone, PartialEq)]
pub struct LiveOptions {
    pub webcam: WebcamConfig,
    /// Distance in metres used when you press C.
    pub calib_metres: f32,
    pub scan: ScanConfig,
    pub hfov: f32,
    /// Save one view to `out/live_snapshot.png` after this many seconds, then quit.
    pub snapshot_after: Option<f32>,
}

impl Default for LiveOptions {
    fn default() -> Self {
        Self {
            webcam: WebcamConfig::default(),
            calib_metres: 1.0,
            scan: ScanConfig {
                row: 0.6,
                ..ScanConfig::default()
            },
            hfov: 70.0,
            snapshot_after: None,
        }
    }
}

const WHITE: [u8; 3] = [255, 255, 255];
const ACCENT: [u8; 3] = [255, 200, 60];

fn lock<T>(m: &Mutex<T>) -> MutexGuard<'_, T> {
    m.lock().unwrap_or_else(|p| p.into_inner())
}

/// One finished depth result.
#[derive(Debug, Clone)]
pub struct DepthResult {
    pub raw: Map,
    pub took: Duration,
}

/// Packs RGB into the 0RGB words a window buffer wants.
pub fn to_argb(frame: &Frame, out: &mut Vec<u32>) {
    out.clear();
    out.extend(
        frame
            .data
            .as_chunks::<3>()
            .0
            .iter()
            .map(|p| (p[0] as u32) << 16 | (p[1] as u32) << 8 | p[2] as u32),
    );
}

/// Draws a crosshair with a gap in the middle.
pub fn crosshair(frame: &mut Frame, cx: f32, cy: f32) {
    for (dx, dy) in [(1.0, 0.0), (-1.0, 0.0), (0.0, 1.0), (0.0, -1.0)] {
        line(
            frame,
            (cx + dx * 6.0, cy + dy * 6.0),
            (cx + dx * 18.0, cy + dy * 18.0),
            2.0,
            WHITE,
            0.9,
        );
    }
    disc(frame, cx, cy, 2.0, ACCENT, 1.0);
}

/// The depth half of the view, rebuilt whenever a new depth result arrives.
#[derive(Debug, Clone)]
pub struct DepthPanels {
    /// Inferno depth with the scan line.
    pub depth: Frame,
    /// Bird's-eye view, as wide as the whole window.
    pub top_down: Frame,
    /// Text for the nearest obstacle.
    pub nearest: String,
}

/// Builds the depth panels for one result.
pub fn depth_panels(
    raw: &Map,
    opts: &LiveOptions,
    lut: &Lut,
    calibration: Option<&Calibration>,
    bev_size: (usize, usize),
) -> DepthPanels {
    let norm = normalize(raw);
    let mut depth = lut.apply(&norm);
    let cam = Camera::from_hfov(raw.width, raw.height, opts.hfov);
    let g = ground::estimate(&norm, opts.scan.row);
    let sweep = scan(&norm, &cam, &opts.scan, g.as_ref());
    overlay::scan_line(&mut depth, &sweep);
    let view = View::fit(&sweep, bev_size.0, bev_size.1, opts.scan.max_range);
    let top_down = bev::render(&sweep, &view, lut);
    let nearest = match nearest(&sweep, opts.scan.max_range) {
        None => "PATH CLEAR".to_string(),
        Some(n) => {
            let side = match n.side {
                Side::Left => "LEFT",
                Side::Ahead => "AHEAD",
                Side::Right => "RIGHT",
            };
            // Read the obstacle's raw disparity on the scan row to give metres if calibrated.
            let col = sweep
                .beams
                .iter()
                .min_by(|a, b| a.range.total_cmp(&b.range))
                .map_or(raw.width / 2, |b| b.column);
            let d = calib::sample(raw, col, sweep.row, 2);
            format!("NEAREST {side} {}", calib::format_distance(calibration, d))
        }
    };
    DepthPanels {
        depth,
        top_down,
        nearest,
    }
}

/// Puts the whole window together: camera | depth on top, bird's-eye view below, labels.
pub fn compose(
    camera: &Frame,
    panels: Option<&DepthPanels>,
    crosshair_text: &str,
    status: &str,
) -> Frame {
    let mut cam = camera.clone();
    let (cx, cy) = (cam.width as f32 / 2.0, cam.height as f32 / 2.0);
    crosshair(&mut cam, cx, cy);
    draw_label(
        &mut cam,
        cx as i32 + 24,
        cy as i32 - 10,
        crosshair_text,
        3,
        WHITE,
    );

    let blank_depth = Frame::new(cam.width, cam.height);
    let blank_bev = Frame::new(cam.width * 2, cam.height * 3 / 4);
    let (mut depth, top_down) = match panels {
        Some(p) => (p.depth.clone(), p.top_down.clone()),
        None => (blank_depth, blank_bev),
    };
    crosshair(&mut depth, cx, cy);
    if panels.is_none() {
        draw_label(&mut depth, 16, 16, "LOADING DEPTH MODEL...", 2, WHITE);
    }
    let mut out = vstack(&[&hstack(&[&cam, &depth]), &top_down]);
    draw_label(&mut out, 10, 10, status, 2, WHITE);
    if let Some(p) = panels {
        let y = (cam.height + 10) as i32;
        draw_label(&mut out, 10, y, &p.nearest, 2, ACCENT);
    }
    let hint = "C CALIBRATE  UP/DOWN SCAN  S SAVE  Q QUIT";
    let x = out.width.saturating_sub(text_width(hint, 2) + 10) as i32;
    let y = out.height as i32 - 24;
    draw_label(&mut out, x, y, hint, 2, WHITE);
    out
}

/// Opens the camera and the window and runs until the window closes or Q / Esc is pressed.
pub fn run(source: Box<dyn DepthSource + Send>, opts: &LiveOptions) -> Result<()> {
    let webcam = Webcam::open(&opts.webcam)?;
    let (w, h) = webcam.size;
    let lut = Lut::new(Palette::Inferno);

    // Depth worker: always runs on the newest posted frame.
    let inbox: Arc<Mutex<Option<Frame>>> = Arc::default();
    let outbox: Arc<Mutex<Option<std::result::Result<DepthResult, String>>>> = Arc::default();
    let stop = Arc::new(AtomicBool::new(false));
    let worker = {
        let (inbox, outbox, stop) = (Arc::clone(&inbox), Arc::clone(&outbox), Arc::clone(&stop));
        let mut source = source;
        std::thread::spawn(move || {
            while !stop.load(Ordering::Relaxed) {
                let Some(frame) = lock(&inbox).take() else {
                    std::thread::sleep(Duration::from_millis(3));
                    continue;
                };
                let started = Instant::now();
                let result = source
                    .estimate(&frame)
                    .map(|raw| DepthResult {
                        raw,
                        took: started.elapsed(),
                    })
                    .map_err(|e| e.to_string());
                *lock(&outbox) = Some(result);
            }
        })
    };

    let out_size = (w * 2, h + h * 3 / 4);
    let mut window = Window::new(
        "monolidar live",
        out_size.0,
        out_size.1,
        WindowOptions::default(),
    )
    .map_err(|e| crate::Error::Video(format!("could not open a window: {e}")))?;
    // The camera gives ~30 fps; drawing faster only takes CPU away from the depth model.
    window.set_target_fps(30);

    let mut panels: Option<DepthPanels> = None;
    let mut latest_raw: Option<Map> = None;
    let mut calibration: Option<Calibration> = None;
    let mut opts = opts.clone();
    let mut depth_hz = 0.0f32;
    let mut buffer = Vec::new();
    let mut shots = 0;
    let mut error: Option<String> = None;
    let mut drawn_frame = u64::MAX;
    let started = Instant::now();

    while window.is_open() && !window.is_key_down(Key::Escape) && !window.is_key_down(Key::Q) {
        if let Some(e) = webcam.error() {
            error = Some(format!("camera: {e}"));
            break;
        }
        let Some(frame) = webcam.latest() else {
            // Waiting for the first frame (or for camera permission).
            if started.elapsed() > Duration::from_secs(10) {
                error = Some("no video from the camera after 10 s. On macOS, allow camera access for your terminal in System Settings > Privacy & Security > Camera".into());
                break;
            }
            window.update();
            continue;
        };
        {
            let mut slot = lock(&inbox);
            if slot.is_none() {
                *slot = Some(frame.clone());
            }
        }
        let mut rebuild = false;
        if let Some(result) = lock(&outbox).take() {
            match result {
                Ok(r) => {
                    let hz = 1.0 / r.took.as_secs_f32().max(1e-3);
                    depth_hz = if depth_hz == 0.0 {
                        hz
                    } else {
                        depth_hz * 0.8 + hz * 0.2
                    };
                    latest_raw = Some(r.raw);
                    rebuild = true;
                }
                Err(e) => {
                    error = Some(e);
                    break;
                }
            }
        }

        // Keys.
        if window.is_key_pressed(Key::C, KeyRepeat::No)
            && let Some(raw) = &latest_raw
        {
            calibration = calib::sample(raw, w / 2, h / 2, 3)
                .and_then(|d| Calibration::from_known(d, opts.calib_metres));
            rebuild = true;
        }
        if window.is_key_pressed(Key::Up, KeyRepeat::Yes) {
            opts.scan.row = (opts.scan.row - 0.02).max(0.05);
            rebuild = true;
        }
        if window.is_key_pressed(Key::Down, KeyRepeat::Yes) {
            opts.scan.row = (opts.scan.row + 0.02).min(0.95);
            rebuild = true;
        }

        if rebuild && let Some(raw) = &latest_raw {
            panels = Some(depth_panels(
                raw,
                &opts,
                &lut,
                calibration.as_ref(),
                (w * 2, h * 3 / 4),
            ));
        }

        // Nothing new to show: keep the window responsive without redrawing.
        let seen = webcam.frames_seen();
        if seen == drawn_frame && !rebuild {
            window.update();
            continue;
        }
        drawn_frame = seen;

        let center = latest_raw
            .as_ref()
            .and_then(|r| calib::sample(r, w / 2, h / 2, 3));
        let reading = calib::format_distance(calibration.as_ref(), center);
        let status = format!(
            "DEPTH {depth_hz:.1} HZ  {}",
            if calibration.is_some() {
                "CALIBRATED"
            } else {
                "NOT CALIBRATED: AIM AT 1 M, PRESS C"
            }
        );
        let view = compose(&frame, panels.as_ref(), &reading, &status);

        if window.is_key_pressed(Key::S, KeyRepeat::No) {
            shots += 1;
            let path = std::path::PathBuf::from("out").join(format!("live_{shots}.png"));
            imageio::save(&view, &path)?;
        }

        if opts
            .snapshot_after
            .is_some_and(|secs| panels.is_some() && started.elapsed().as_secs_f32() >= secs)
        {
            imageio::save(&view, std::path::Path::new("out/live_snapshot.png"))?;
            break;
        }

        to_argb(&view, &mut buffer);
        window
            .update_with_buffer(&buffer, view.width, view.height)
            .map_err(|e| crate::Error::Video(format!("window update failed: {e}")))?;
    }

    stop.store(true, Ordering::Relaxed);
    let _ = worker.join();
    match error {
        Some(e) => Err(crate::Error::Video(e)),
        None => Ok(()),
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn argb_packing() {
        let f = Frame::from_raw(1, 1, vec![1, 2, 3]).unwrap();
        let mut out = Vec::new();
        to_argb(&f, &mut out);
        assert_eq!(out, vec![0x010203]);
    }

    #[test]
    fn crosshair_leaves_a_gap_and_marks_the_center() {
        let mut f = Frame::new(60, 60);
        crosshair(&mut f, 30.0, 30.0);
        assert_eq!(f.get(30, 30), ACCENT);
        assert_eq!(f.get(33, 30), [0, 0, 0]); // the gap
        assert!(f.get(40, 30)[0] > 200); // the arm
    }

    #[test]
    fn compose_has_room_for_everything() {
        let cam = Frame::new(64, 36);
        let out = compose(&cam, None, "--", "DEPTH 0.0 HZ");
        assert_eq!((out.width, out.height), (128, 36 + 27));
    }

    #[test]
    fn depth_panels_report_something() {
        let raw = Map::from_raw(
            64,
            36,
            (0..64 * 36).map(|i| 1.0 + (i / 64) as f32).collect(),
        )
        .unwrap();
        let p = depth_panels(
            &raw,
            &LiveOptions::default(),
            &Lut::new(Palette::Inferno),
            None,
            (128, 27),
        );
        assert_eq!((p.depth.width, p.depth.height), (64, 36));
        assert_eq!((p.top_down.width, p.top_down.height), (128, 27));
        assert!(p.nearest == "PATH CLEAR" || p.nearest.starts_with("NEAREST"));
    }
}
