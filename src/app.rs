//! Runs a parsed command: picks the image or video pipeline and writes outputs.

use std::path::{Path, PathBuf};

use crate::cli::Options;
use crate::colormap::Lut;
use crate::compose::crop;
use crate::depth::normalize;
use crate::estimator::{DepthSource, Estimator};
use crate::model::DepthModel;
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
    let depth = normalize(&source.estimate(&frame)?);
    let painted = Lut::new(opts.palette).apply(&depth);
    let output = opts
        .output
        .clone()
        .unwrap_or_else(|| default_output(&opts.input, "png"));
    imageio::save(&painted, &output)?;
    Ok(Report { output, frames: 1 })
}

/// Loads the model and runs the right pipeline for the input.
pub fn run(opts: &Options) -> Result<Report> {
    let model = DepthModel::load(&opts.model, opts.threads)?;
    let mut est = Estimator::new(model, opts.size);
    run_image(&mut est, opts)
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
        };
        let report = run_image(&mut Ramp, &opts).unwrap();
        let out = imageio::load(&report.output).unwrap();
        assert_eq!(out.get(0, 0), [0, 0, 0]);
        assert_eq!(out.get(0, 2), [255, 255, 255]);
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
        };
        let f = prepare_input(Frame::new(4, 4), &opts).unwrap();
        assert_eq!((f.width, f.height), (2, 2));
    }
}
