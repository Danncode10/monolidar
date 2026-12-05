//! Command-line parsing (no dependencies). Turns `std::env::args` into an `Options` value.

use std::path::PathBuf;

use crate::colormap::Palette;
use crate::compose::Rect;
use crate::lidar::ScanConfig;
use crate::model::DEFAULT_MODEL;
use crate::preprocess::DEFAULT_SHORT_SIDE;
use crate::{Error, Result};

pub const HELP: &str = "\
monolidar: virtual LiDAR from a single camera

USAGE:
    monolidar <INPUT> [OPTIONS]
    monolidar live [LIVE OPTIONS]      open the webcam and show distances in real time

INPUT is an image (.png/.jpg) or a video (anything ffmpeg reads).

OPTIONS:
    -o, --output <PATH>     Output file (default: out/<input name>_depth.<ext>)
    -m, --model <PATH>      ONNX model (default: models/depth_anything_v2_small.onnx)
        --size <N>          Model input short side, rounded to x14 (default: 308).
                            518 is full quality but needs ~8.5 GB of RAM per frame
        --palette <NAME>    inferno | gray (default: inferno)
        --threads <N>       ONNX Runtime threads, 0 = auto (default: 0)
        --crop <X,Y,W,H>    Only use this part of the input (e.g. to cut away borders)
        --width <N>         Shrink frames to this width first, keeping the aspect ratio
        --max-frames <N>    Video: stop after N output frames (default: all)
        --every <N>         Video: use every Nth frame (default: 1)
        --smooth <A>        Video: depth range smoothing, 1 = off, 0.05 = heavy (default: 0.2)

VIRTUAL LIDAR:
        --no-lidar          Only output depth (no scan, profile or bird's-eye view)
        --scan-row <F>      Scan height as a fraction of the image, 0..1 (default: 0.74)
        --beams <N>         Beams per sweep (default: 181)
        --fov <DEG>         Camera horizontal field of view (default: 80)
        --max-range <U>     Far limit in relative units (default: 12)
        --scan-csv <PATH>   Write every scan to a CSV file (one row per beam)
        --cloud <PATH>      Write a colored 3D point cloud (.ply) of the first frame
        --cloud-step <N>    Use every Nth pixel for the cloud (default: 2)

    -h, --help              Show this help

LIVE OPTIONS:
        --camera <ID>       Camera index (macOS/Linux) or name (Windows) (default: 0)
        --size <N>          Model input short side (default: 196, ~10 depth updates/s)
        --calib-m <M>       Distance in metres of what you aim at when pressing C (default: 1)
        --fov <DEG>         Camera horizontal field of view (default: 70)
        --snapshot <SECS>   Save out/live_snapshot.png after SECS seconds and quit
    -m, --model <PATH>      ONNX model
";

/// Everything the user asked for.
#[derive(Debug, Clone, PartialEq)]
pub struct Options {
    pub input: PathBuf,
    pub output: Option<PathBuf>,
    pub model: PathBuf,
    pub size: usize,
    pub palette: Palette,
    pub threads: usize,
    pub crop: Option<Rect>,
    pub width: Option<usize>,
    pub max_frames: Option<usize>,
    pub every: usize,
    pub smooth: f32,
    pub scan_csv: Option<PathBuf>,
    pub cloud: Option<PathBuf>,
    pub cloud_step: usize,
    /// `None` when `--no-lidar` is given.
    pub lidar: Option<LidarOptions>,
}

/// Virtual LiDAR settings.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct LidarOptions {
    pub scan: ScanConfig,
    pub hfov: f32,
}

impl Default for LidarOptions {
    fn default() -> Self {
        Self {
            scan: ScanConfig::default(),
            hfov: 80.0,
        }
    }
}

/// Settings for `monolidar live`.
#[derive(Debug, Clone, PartialEq)]
pub struct LiveCommand {
    pub live: crate::live::LiveOptions,
    pub model: PathBuf,
    pub size: usize,
    pub threads: usize,
}

/// Live mode's default model input: about 100 ms per frame on a laptop CPU.
pub const LIVE_SHORT_SIDE: usize = 196;

/// What `main` should do.
#[derive(Debug, Clone, PartialEq)]
pub enum Command {
    Help,
    Run(Box<Options>),
    Live(Box<LiveCommand>),
}

/// Parses the arguments after `live`.
fn parse_live(mut args: impl Iterator<Item = String>) -> Result<Command> {
    let mut cmd = LiveCommand {
        live: crate::live::LiveOptions::default(),
        model: PathBuf::from(DEFAULT_MODEL),
        size: LIVE_SHORT_SIDE,
        threads: 0,
    };
    while let Some(arg) = args.next() {
        match arg.as_str() {
            "-h" | "--help" => return Ok(Command::Help),
            "--camera" => cmd.live.webcam.device = value(&mut args, &arg)?,
            "--size" => cmd.size = number(&value(&mut args, &arg)?, &arg)?,
            "--calib-m" => {
                cmd.live.calib_metres = fraction(&value(&mut args, &arg)?, &arg, 0.05, 100.0)?
            }
            "--fov" => cmd.live.hfov = fraction(&value(&mut args, &arg)?, &arg, 10.0, 170.0)?,
            "--threads" => cmd.threads = number(&value(&mut args, &arg)?, &arg)?,
            "--snapshot" => {
                cmd.live.snapshot_after =
                    Some(fraction(&value(&mut args, &arg)?, &arg, 0.0, 3600.0)?);
            }
            "-m" | "--model" => cmd.model = value(&mut args, &arg)?.into(),
            other => return Err(Error::Usage(format!("unknown live option `{other}`"))),
        }
    }
    if cmd.size < crate::preprocess::PATCH {
        return Err(Error::Usage("--size must be at least 14".into()));
    }
    Ok(Command::Live(Box::new(cmd)))
}

fn value(args: &mut impl Iterator<Item = String>, flag: &str) -> Result<String> {
    args.next()
        .ok_or_else(|| Error::Usage(format!("{flag} needs a value")))
}

fn number(text: &str, flag: &str) -> Result<usize> {
    text.parse()
        .map_err(|_| Error::Usage(format!("{flag} expects a whole number, got `{text}`")))
}

fn fraction(text: &str, flag: &str, lo: f32, hi: f32) -> Result<f32> {
    match text.parse::<f32>() {
        Ok(v) if v.is_finite() && (lo..=hi).contains(&v) => Ok(v),
        _ => Err(Error::Usage(format!(
            "{flag} expects a number from {lo} to {hi}, got `{text}`"
        ))),
    }
}

fn palette(text: &str) -> Result<Palette> {
    match text.to_ascii_lowercase().as_str() {
        "inferno" => Ok(Palette::Inferno),
        "gray" | "grey" => Ok(Palette::Gray),
        other => Err(Error::Usage(format!("unknown palette `{other}`"))),
    }
}

/// Parses arguments, not counting the program name.
pub fn parse(args: impl IntoIterator<Item = String>) -> Result<Command> {
    let mut args = args.into_iter().peekable();
    if args.peek().is_some_and(|a| a == "live") {
        args.next();
        return parse_live(args);
    }
    let mut input = None;
    let mut opts = Options {
        input: PathBuf::new(),
        output: None,
        model: PathBuf::from(DEFAULT_MODEL),
        size: DEFAULT_SHORT_SIDE,
        palette: Palette::Inferno,
        threads: 0,
        crop: None,
        width: None,
        max_frames: None,
        every: 1,
        smooth: 0.2,
        scan_csv: None,
        cloud: None,
        cloud_step: 2,
        lidar: Some(LidarOptions::default()),
    };
    let mut lidar = LidarOptions::default();
    let mut no_lidar = false;
    while let Some(arg) = args.next() {
        match arg.as_str() {
            "-h" | "--help" => return Ok(Command::Help),
            "-o" | "--output" => opts.output = Some(value(&mut args, &arg)?.into()),
            "-m" | "--model" => opts.model = value(&mut args, &arg)?.into(),
            "--size" => opts.size = number(&value(&mut args, &arg)?, &arg)?,
            "--palette" => opts.palette = palette(&value(&mut args, &arg)?)?,
            "--threads" => opts.threads = number(&value(&mut args, &arg)?, &arg)?,
            "--width" => {
                let w = number(&value(&mut args, &arg)?, &arg)?;
                if w < 16 {
                    return Err(Error::Usage("--width must be at least 16".into()));
                }
                opts.width = Some(w);
            }
            "--max-frames" => opts.max_frames = Some(number(&value(&mut args, &arg)?, &arg)?),
            "--every" => opts.every = number(&value(&mut args, &arg)?, &arg)?.max(1),
            "--smooth" => opts.smooth = fraction(&value(&mut args, &arg)?, &arg, 0.01, 1.0)?,
            "--no-lidar" => no_lidar = true,
            "--scan-csv" => opts.scan_csv = Some(value(&mut args, &arg)?.into()),
            "--cloud" => opts.cloud = Some(value(&mut args, &arg)?.into()),
            "--cloud-step" => opts.cloud_step = number(&value(&mut args, &arg)?, &arg)?.max(1),
            "--scan-row" => lidar.scan.row = fraction(&value(&mut args, &arg)?, &arg, 0.0, 1.0)?,
            "--beams" => lidar.scan.beams = number(&value(&mut args, &arg)?, &arg)?.max(1),
            "--fov" => lidar.hfov = fraction(&value(&mut args, &arg)?, &arg, 10.0, 170.0)?,
            "--max-range" => {
                lidar.scan.max_range = fraction(&value(&mut args, &arg)?, &arg, 2.0, 1000.0)?;
            }
            "--crop" => {
                let text = value(&mut args, &arg)?;
                let rect = Rect::parse(&text).ok_or_else(|| {
                    Error::Usage(format!("--crop expects X,Y,WIDTH,HEIGHT, got `{text}`"))
                })?;
                opts.crop = Some(rect);
            }
            flag if flag.starts_with('-') && flag.len() > 1 => {
                return Err(Error::Usage(format!("unknown option `{flag}`")));
            }
            path if input.is_none() => input = Some(PathBuf::from(path)),
            extra => return Err(Error::Usage(format!("unexpected argument `{extra}`"))),
        }
    }
    if opts.size < crate::preprocess::PATCH {
        return Err(Error::Usage("--size must be at least 14".into()));
    }
    if no_lidar && (opts.scan_csv.is_some() || opts.cloud.is_some()) {
        return Err(Error::Usage(
            "--scan-csv and --cloud need the virtual LiDAR; remove --no-lidar".into(),
        ));
    }
    opts.lidar = (!no_lidar).then_some(lidar);
    opts.input = input.ok_or_else(|| Error::Usage("no input file given".into()))?;
    Ok(Command::Run(Box::new(opts)))
}

#[cfg(test)]
mod tests {
    use super::*;

    fn run(args: &[&str]) -> Result<Command> {
        parse(args.iter().map(|s| s.to_string()))
    }

    fn opts(args: &[&str]) -> Options {
        match run(args).unwrap() {
            Command::Run(o) => *o,
            _ => panic!("expected run"),
        }
    }

    #[test]
    fn defaults_apply() {
        let o = opts(&["street.mp4"]);
        assert_eq!(o.input, PathBuf::from("street.mp4"));
        assert_eq!(o.size, 308);
        assert_eq!(o.palette, Palette::Inferno);
        assert_eq!(o.model, PathBuf::from(DEFAULT_MODEL));
    }

    #[test]
    fn flags_are_read() {
        let o = opts(&["a.png", "-o", "b.png", "--size", "252", "--palette", "gray"]);
        assert_eq!(o.output, Some(PathBuf::from("b.png")));
        assert_eq!(o.size, 252);
        assert_eq!(o.palette, Palette::Gray);
    }

    #[test]
    fn lidar_flags_are_parsed() {
        let o = opts(&["a.mp4", "--scan-row", "0.7", "--beams", "90", "--fov", "70"]);
        let l = o.lidar.unwrap();
        assert_eq!((l.scan.row, l.scan.beams, l.hfov), (0.7, 90, 70.0));
        assert!(opts(&["a.mp4", "--no-lidar"]).lidar.is_none());
        assert!(matches!(
            run(&["a", "--scan-row", "1.5"]),
            Err(Error::Usage(_))
        ));
        assert!(matches!(run(&["a", "--fov", "x"]), Err(Error::Usage(_))));
    }

    #[test]
    fn export_flags_are_parsed() {
        let o = opts(&[
            "a.mp4",
            "--scan-csv",
            "s.csv",
            "--cloud",
            "c.ply",
            "--cloud-step",
            "4",
        ]);
        assert_eq!(o.scan_csv, Some(PathBuf::from("s.csv")));
        assert_eq!(o.cloud, Some(PathBuf::from("c.ply")));
        assert_eq!(o.cloud_step, 4);
        assert!(matches!(
            run(&["a", "--cloud", "c.ply", "--no-lidar"]),
            Err(Error::Usage(_))
        ));
    }

    #[test]
    fn video_limits_are_parsed() {
        let o = opts(&["a.mp4", "--max-frames", "90", "--every", "0"]);
        assert_eq!(o.max_frames, Some(90));
        assert_eq!(o.every, 1);
        assert_eq!(opts(&["a.mp4", "--smooth", "0.5"]).smooth, 0.5);
        assert!(matches!(run(&["a", "--smooth", "0"]), Err(Error::Usage(_))));
    }

    #[test]
    fn width_is_parsed_and_checked() {
        assert_eq!(opts(&["a.mov", "--width", "540"]).width, Some(540));
        assert!(matches!(run(&["a", "--width", "4"]), Err(Error::Usage(_))));
    }

    #[test]
    fn crop_is_parsed_and_validated() {
        let o = opts(&["a.mp4", "--crop", "0,130,720,405"]);
        assert_eq!(o.crop.map(|r| (r.y, r.height)), Some((130, 405)));
        assert!(matches!(run(&["a", "--crop", "1,2"]), Err(Error::Usage(_))));
    }

    #[test]
    fn live_subcommand_is_parsed() {
        match run(&["live", "--camera", "1", "--calib-m", "0.5", "--size", "252"]).unwrap() {
            Command::Live(c) => {
                assert_eq!(c.live.webcam.device, "1");
                assert_eq!(c.live.calib_metres, 0.5);
                assert_eq!(c.size, 252);
            }
            other => panic!("expected live, got {other:?}"),
        }
        match run(&["live"]).unwrap() {
            Command::Live(c) => assert_eq!(c.size, LIVE_SHORT_SIDE),
            other => panic!("expected live, got {other:?}"),
        }
        assert!(matches!(run(&["live", "--nope"]), Err(Error::Usage(_))));
        assert!(matches!(
            run(&["live", "--calib-m", "0"]),
            Err(Error::Usage(_))
        ));
    }

    #[test]
    fn help_wins() {
        assert_eq!(run(&["a.png", "--help"]).unwrap(), Command::Help);
    }

    #[test]
    fn errors_are_usage_errors() {
        assert!(matches!(run(&[]), Err(Error::Usage(_))));
        assert!(matches!(run(&["a", "--size"]), Err(Error::Usage(_))));
        assert!(matches!(run(&["a", "--size", "x"]), Err(Error::Usage(_))));
        assert!(matches!(run(&["a", "--size", "5"]), Err(Error::Usage(_))));
        assert!(matches!(run(&["a", "--bogus"]), Err(Error::Usage(_))));
        assert!(matches!(run(&["a", "b"]), Err(Error::Usage(_))));
        assert!(matches!(
            run(&["a", "--palette", "rainbow"]),
            Err(Error::Usage(_))
        ));
    }
}
