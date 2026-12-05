//! Runs a parsed command: picks the image or video pipeline and writes outputs.

use std::path::{Path, PathBuf};

use crate::bev::{self, View};
use crate::camera::Camera;
use crate::cli::{LidarOptions, Options};
use crate::colormap::Lut;
use crate::compose::{crop, vstack};
use crate::estimator::{DepthSource, Estimator};
use crate::ground;
use crate::lidar::{Scan, scan};
use crate::model::DepthModel;
use crate::obstacle::{Nearest, nearest};
use crate::overlay;
use crate::scanlog::ScanLog;
use crate::smooth::RangeSmoother;
use crate::video::{Reader, Writer};
use crate::{Frame, Result, imageio};
use crate::{Map, cloud};

/// What a run produced, for the summary printed by `main`.
#[derive(Debug, Clone, PartialEq)]
pub struct Report {
    pub output: PathBuf,
    pub frames: usize,
    /// Extra files written (scan CSV, point cloud).
    pub extras: Vec<PathBuf>,
    /// The closest obstacle seen in any frame.
    pub nearest: Option<Nearest>,
}

/// Default output path: `out/<stem>_depth.<ext>`.
pub fn default_output(input: &Path, ext: &str) -> PathBuf {
    let stem = input
        .file_stem()
        .map(|s| s.to_string_lossy().into_owned())
        .unwrap_or_else(|| "input".into());
    PathBuf::from("out").join(format!("{stem}_depth.{ext}"))
}

/// Depth for one still image, painted with the chosen palette.
/// Applies `--crop`, then `--width` (shrinking only, never enlarging).
pub fn prepare_input(frame: Frame, opts: &Options) -> Result<Frame> {
    let frame = match opts.crop {
        Some(r) => crop(&frame, r)?,
        None => frame,
    };
    Ok(match opts.width {
        Some(w) if w < frame.width => {
            let h = ((frame.height * w) as f32 / frame.width as f32)
                .round()
                .max(1.0) as usize;
            crate::resize::resize_frame(&frame, w, h)
        }
        _ => frame,
    })
}

pub fn run_image(source: &mut dyn DepthSource, opts: &Options) -> Result<Report> {
    let frame = prepare_input(imageio::load(&opts.input)?, opts)?;
    let mut smoother = RangeSmoother::new(1.0);
    let r = render_frame(
        source,
        &frame,
        &Lut::new(opts.palette),
        opts.lidar,
        &mut smoother,
    )?;
    let mut extras = Vec::new();
    save_cloud(opts, &frame, &r.depth, &mut extras)?;
    if let (Some(path), Some(scan), Some(l)) = (&opts.scan_csv, &r.scan, opts.lidar) {
        let mut log = ScanLog::create(path, l.scan.max_range)?;
        log.write(0, scan)?;
        log.finish()?;
        extras.push(path.clone());
    }
    let near = frame_nearest(&r, opts);
    let painted = r.frame;
    let output = opts
        .output
        .clone()
        .unwrap_or_else(|| default_output(&opts.input, "png"));
    imageio::save(&painted, &output)?;
    Ok(Report {
        output,
        frames: 1,
        extras,
        nearest: near,
    })
}

/// True for file types we treat as still images.
pub fn is_image(path: &Path) -> bool {
    let ext = path
        .extension()
        .map(|e| e.to_string_lossy().to_ascii_lowercase())
        .unwrap_or_default();
    matches!(ext.as_str(), "png" | "jpg" | "jpeg")
}

/// Everything produced for one frame.
#[derive(Debug, Clone)]
pub struct Rendered {
    pub frame: Frame,
    pub depth: Map,
    pub scan: Option<Scan>,
}

/// Keeps whichever obstacle is closer.
fn closer(a: Option<Nearest>, b: Option<Nearest>) -> Option<Nearest> {
    match (a, b) {
        (Some(x), Some(y)) => Some(if y.range < x.range { y } else { x }),
        (x, None) => x,
        (None, y) => y,
    }
}

/// The nearest obstacle in a rendered frame's scan.
fn frame_nearest(r: &Rendered, opts: &Options) -> Option<Nearest> {
    let (scan, l) = (r.scan.as_ref()?, opts.lidar?);
    nearest(scan, l.scan.max_range)
}

/// Writes the point cloud for one frame if `--cloud` was given.
fn save_cloud(opts: &Options, input: &Frame, depth: &Map, extras: &mut Vec<PathBuf>) -> Result<()> {
    let (Some(path), Some(l)) = (&opts.cloud, opts.lidar) else {
        return Ok(());
    };
    let cam = Camera::from_hfov(input.width, input.height, l.hfov);
    let points = cloud::build(depth, input, &cam, l.scan.max_range, opts.cloud_step);
    cloud::save(&points, path)?;
    extras.push(path.clone());
    Ok(())
}

/// One frame turned into the output layout. Without LiDAR: just the depth map for images,
/// camera over depth for videos is handled by the caller. With LiDAR: camera and depth with
/// the scan line, the range profile, and the bird's-eye view, stacked top to bottom.
pub fn render_frame(
    source: &mut dyn DepthSource,
    frame: &Frame,
    lut: &Lut,
    lidar: Option<LidarOptions>,
    smoother: &mut RangeSmoother,
) -> Result<Rendered> {
    let depth = smoother.normalize(&source.estimate(frame)?);
    let mut painted = lut.apply(&depth);
    let Some(l) = lidar else {
        return Ok(Rendered {
            frame: painted,
            depth,
            scan: None,
        });
    };
    let cam = Camera::from_hfov(frame.width, frame.height, l.hfov);
    // Fit the ground below the scan row, where the road dominates.
    let ground = ground::estimate(&depth, l.scan.row);
    let sweep = scan(&depth, &cam, &l.scan, ground.as_ref());
    let mut camera = frame.clone();
    overlay::scan_line(&mut camera, &sweep);
    overlay::scan_line(&mut painted, &sweep);
    let w = frame.width;
    let profile = overlay::range_profile(&sweep, w, (w / 8).max(8), l.scan.max_range, lut);
    let view = View::fit(&sweep, w, (w / 2).max(16), l.scan.max_range);
    let top_down = bev::render(&sweep, &view, lut);
    Ok(Rendered {
        frame: vstack(&[&camera, &painted, &profile, &top_down]),
        depth,
        scan: Some(sweep),
    })
}

/// Depth for every (or every Nth) frame of a video, written as a stacked MP4.
/// `progress` is called with the number of frames written so far.
pub fn run_video(
    source: &mut dyn DepthSource,
    opts: &Options,
    progress: &mut dyn FnMut(usize),
) -> Result<Report> {
    let mut reader = Reader::open(&opts.input)?;
    let fps = reader.info.fps / opts.every as f64;
    let output = opts
        .output
        .clone()
        .unwrap_or_else(|| default_output(&opts.input, "mp4"));
    let lut = Lut::new(opts.palette);
    let mut smoother = RangeSmoother::new(opts.smooth);
    let mut log = match (&opts.scan_csv, opts.lidar) {
        (Some(path), Some(l)) => Some(ScanLog::create(path, l.scan.max_range)?),
        _ => None,
    };
    let mut extras = Vec::new();
    let mut near = None;
    let mut writer: Option<Writer> = None;
    let (mut index, mut written) = (0usize, 0usize);
    while let Some(frame) = reader.next_frame()? {
        index += 1;
        if (index - 1) % opts.every != 0 {
            continue;
        }
        if opts.max_frames.is_some_and(|m| written >= m) {
            break;
        }
        let frame = prepare_input(frame, opts)?;
        let r = render_frame(source, &frame, &lut, opts.lidar, &mut smoother)?;
        if written == 0 {
            save_cloud(opts, &frame, &r.depth, &mut extras)?;
        }
        near = closer(near, frame_nearest(&r, opts));
        if let (Some(log), Some(scan)) = (log.as_mut(), &r.scan) {
            log.write(written, scan)?;
        }
        let out = if opts.lidar.is_some() {
            r.frame
        } else {
            vstack(&[&frame, &r.frame])
        };
        let w = match writer.as_mut() {
            Some(w) => w,
            None => writer.insert(Writer::create(&output, out.width, out.height, fps)?),
        };
        w.write(&out)?;
        written += 1;
        progress(written);
    }
    match writer {
        Some(w) => w.finish()?,
        None => return Err(crate::Error::Video("the video has no frames".into())),
    }
    if let Some(log) = log {
        log.finish()?;
        extras.extend(opts.scan_csv.clone());
    }
    Ok(Report {
        output,
        frames: written,
        extras,
        nearest: near,
    })
}

/// Loads the model and runs the right pipeline for the input.
pub fn run(opts: &Options, progress: &mut dyn FnMut(usize)) -> Result<Report> {
    let model = DepthModel::load(&opts.model, opts.threads)?;
    let mut est = Estimator::new(model, opts.size);
    if is_image(&opts.input) {
        run_image(&mut est, opts)
    } else {
        run_video(&mut est, opts, progress)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::colormap::Palette;
    use crate::{Frame, Map};

    /// Depth that grows towards the bottom of the frame, like a road.
    struct Ramp;
    impl DepthSource for Ramp {
        fn estimate(&mut self, f: &Frame) -> Result<Map> {
            let data = (0..f.width * f.height)
                .map(|i| (i / f.width) as f32)
                .collect();
            Map::from_raw(f.width, f.height, data)
        }
    }

    #[test]
    fn default_output_goes_to_out_folder() {
        assert_eq!(
            default_output(Path::new("clips/street.mp4"), "mp4"),
            PathBuf::from("out/street_depth.mp4")
        );
    }

    #[test]
    fn image_pipeline_writes_painted_depth() {
        let dir = std::env::temp_dir().join(format!("monolidar-app-{}", std::process::id()));
        let input = dir.join("in.png");
        imageio::save(&Frame::new(4, 3), &input).unwrap();
        let opts = Options {
            input: input.clone(),
            output: Some(dir.join("out.png")),
            model: PathBuf::new(),
            size: 518,
            palette: Palette::Gray,
            threads: 0,
            crop: None,
            width: None,
            max_frames: None,
            every: 1,
            smooth: 1.0,
            scan_csv: None,
            cloud: None,
            cloud_step: 2,
            lidar: None,
        };
        let report = run_image(&mut Ramp, &opts).unwrap();
        let out = imageio::load(&report.output).unwrap();
        assert_eq!(out.get(0, 0), [0, 0, 0]);
        assert_eq!(out.get(0, 2), [255, 255, 255]);
        std::fs::remove_dir_all(dir).ok();
    }

    #[test]
    fn image_extensions_are_detected() {
        assert!(is_image(Path::new("a.PNG")));
        assert!(is_image(Path::new("b.jpeg")));
        assert!(!is_image(Path::new("c.mp4")));
        assert!(!is_image(Path::new("noext")));
    }

    #[test]
    fn render_frame_without_lidar_is_just_depth() {
        let f = Frame::new(4, 3);
        let r = render_frame(
            &mut Ramp,
            &f,
            &Lut::new(Palette::Gray),
            None,
            &mut RangeSmoother::new(1.0),
        )
        .unwrap();
        assert_eq!((r.frame.width, r.frame.height), (4, 3));
        assert_eq!(r.frame.get(0, 2), [255, 255, 255]);
        assert!(r.scan.is_none());
    }

    #[test]
    fn render_frame_with_lidar_stacks_all_panels() {
        let f = Frame::new(64, 40);
        let r = render_frame(
            &mut Ramp,
            &f,
            &Lut::new(Palette::Inferno),
            Some(LidarOptions::default()),
            &mut RangeSmoother::new(1.0),
        )
        .unwrap();
        assert_eq!(r.frame.width, 64);
        assert_eq!(r.frame.height, 40 + 40 + 8 + 32);
        assert_eq!(r.scan.unwrap().beams.len(), 64);
    }

    #[test]
    fn video_pipeline_respects_every_and_max_frames() {
        if std::process::Command::new("ffmpeg")
            .arg("-version")
            .output()
            .is_err()
        {
            return;
        }
        let dir = std::env::temp_dir().join(format!("monolidar-appv-{}", std::process::id()));
        let input = dir.join("in.mp4");
        let mut w = Writer::create(&input, 16, 8, 10.0).unwrap();
        for _ in 0..10 {
            w.write(&Frame::new(16, 8)).unwrap();
        }
        w.finish().unwrap();
        let opts = Options {
            input,
            output: Some(dir.join("out.mp4")),
            model: PathBuf::new(),
            size: 518,
            palette: Palette::Inferno,
            threads: 0,
            crop: None,
            width: None,
            max_frames: Some(3),
            every: 2,
            smooth: 0.2,
            scan_csv: None,
            cloud: None,
            cloud_step: 2,
            lidar: None,
        };
        let mut seen = 0;
        let report = run_video(&mut Ramp, &opts, &mut |n| seen = n).unwrap();
        assert_eq!((report.frames, seen), (3, 3));
        let info = crate::video::probe(&report.output).unwrap();
        assert_eq!((info.width, info.height), (16, 16));
        std::fs::remove_dir_all(dir).ok();
    }

    #[test]
    fn image_mode_writes_cloud_and_scan_csv() {
        let dir = std::env::temp_dir().join(format!("monolidar-exp-{}", std::process::id()));
        let input = dir.join("in.png");
        imageio::save(&Frame::new(32, 20), &input).unwrap();
        let opts = Options {
            input,
            output: Some(dir.join("out.png")),
            model: PathBuf::new(),
            size: 518,
            palette: Palette::Inferno,
            threads: 0,
            crop: None,
            width: None,
            max_frames: None,
            every: 1,
            smooth: 1.0,
            scan_csv: Some(dir.join("scan.csv")),
            cloud: Some(dir.join("cloud.ply")),
            cloud_step: 2,
            lidar: Some(LidarOptions::default()),
        };
        let report = run_image(&mut Ramp, &opts).unwrap();
        assert_eq!(report.extras.len(), 2);
        let csv = std::fs::read_to_string(dir.join("scan.csv")).unwrap();
        assert_eq!(csv.lines().count(), 1 + 32);
        let ply = std::fs::read_to_string(dir.join("cloud.ply")).unwrap();
        assert!(ply.starts_with("ply"));
        std::fs::remove_dir_all(dir).ok();
    }

    #[test]
    fn crop_option_is_applied() {
        let opts = Options {
            input: PathBuf::new(),
            output: None,
            model: PathBuf::new(),
            size: 518,
            palette: Palette::Gray,
            threads: 0,
            crop: crate::compose::Rect::parse("1,1,2,2"),
            width: None,
            max_frames: None,
            every: 1,
            smooth: 1.0,
            scan_csv: None,
            cloud: None,
            cloud_step: 2,
            lidar: None,
        };
        let f = prepare_input(Frame::new(4, 4), &opts).unwrap();
        assert_eq!((f.width, f.height), (2, 2));
    }

    #[test]
    fn width_option_shrinks_but_never_enlarges() {
        let mut opts = Options {
            input: PathBuf::new(),
            output: None,
            model: PathBuf::new(),
            size: 518,
            palette: Palette::Gray,
            threads: 0,
            crop: None,
            width: Some(540),
            max_frames: None,
            every: 1,
            smooth: 1.0,
            scan_csv: None,
            cloud: None,
            cloud_step: 2,
            lidar: None,
        };
        let f = prepare_input(Frame::new(1080, 1920), &opts).unwrap();
        assert_eq!((f.width, f.height), (540, 960));
        opts.width = Some(2000);
        let f = prepare_input(Frame::new(100, 50), &opts).unwrap();
        assert_eq!((f.width, f.height), (100, 50));
    }
}
