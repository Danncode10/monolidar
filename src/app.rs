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
use crate::overlay;
use crate::smooth::RangeSmoother;
use crate::video::{Reader, Writer};
use crate::{Frame, Result, imageio};

/// What a run produced, for the summary printed by `main`.
#[derive(Debug, Clone, PartialEq)]
pub struct Report {
    pub output: PathBuf,
    pub frames: usize,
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
/// Applies `--crop` if given.
pub fn prepare_input(frame: Frame, opts: &Options) -> Result<Frame> {
    match opts.crop {
        Some(r) => crop(&frame, r),
        None => Ok(frame),
    }
}

pub fn run_image(source: &mut dyn DepthSource, opts: &Options) -> Result<Report> {
    let frame = prepare_input(imageio::load(&opts.input)?, opts)?;
    let mut smoother = RangeSmoother::new(1.0);
    let (painted, _) = render_frame(
        source,
        &frame,
        &Lut::new(opts.palette),
        opts.lidar,
        &mut smoother,
    )?;
    let output = opts
        .output
        .clone()
        .unwrap_or_else(|| default_output(&opts.input, "png"));
    imageio::save(&painted, &output)?;
    Ok(Report { output, frames: 1 })
}

/// True for file types we treat as still images.
pub fn is_image(path: &Path) -> bool {
    let ext = path
        .extension()
        .map(|e| e.to_string_lossy().to_ascii_lowercase())
        .unwrap_or_default();
    matches!(ext.as_str(), "png" | "jpg" | "jpeg")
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
) -> Result<(Frame, Option<Scan>)> {
    let depth = smoother.normalize(&source.estimate(frame)?);
    let mut painted = lut.apply(&depth);
    let Some(l) = lidar else {
        return Ok((painted, None));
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
    Ok((
        vstack(&[&camera, &painted, &profile, &top_down]),
        Some(sweep),
    ))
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
        let (rendered, _) = render_frame(source, &frame, &lut, opts.lidar, &mut smoother)?;
        let out = if opts.lidar.is_some() {
            rendered
        } else {
            vstack(&[&frame, &rendered])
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
    Ok(Report {
        output,
        frames: written,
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
            max_frames: None,
            every: 1,
            smooth: 1.0,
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
        let (out, scan) = render_frame(
            &mut Ramp,
            &f,
            &Lut::new(Palette::Gray),
            None,
            &mut RangeSmoother::new(1.0),
        )
        .unwrap();
        assert_eq!((out.width, out.height), (4, 3));
        assert_eq!(out.get(0, 2), [255, 255, 255]);
        assert!(scan.is_none());
    }

    #[test]
    fn render_frame_with_lidar_stacks_all_panels() {
        let f = Frame::new(64, 40);
        let (out, scan) = render_frame(
            &mut Ramp,
            &f,
            &Lut::new(Palette::Inferno),
            Some(LidarOptions::default()),
            &mut RangeSmoother::new(1.0),
        )
        .unwrap();
        assert_eq!(out.width, 64);
        assert_eq!(out.height, 40 + 40 + 8 + 32);
        assert_eq!(scan.unwrap().beams.len(), 64);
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
            max_frames: Some(3),
            every: 2,
            smooth: 0.2,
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
    fn crop_option_is_applied() {
        let opts = Options {
            input: PathBuf::new(),
            output: None,
            model: PathBuf::new(),
            size: 518,
            palette: Palette::Gray,
            threads: 0,
            crop: crate::compose::Rect::parse("1,1,2,2"),
            max_frames: None,
            every: 1,
            smooth: 1.0,
            lidar: None,
        };
        let f = prepare_input(Frame::new(4, 4), &opts).unwrap();
        assert_eq!((f.width, f.height), (2, 2));
    }
}
