//! Video in and out through the `ffmpeg` / `ffprobe` command-line tools, streaming raw RGB
//! frames over pipes. No native bindings, so any ffmpeg build on PATH works.

use std::io::{ErrorKind, Read};
use std::path::Path;
use std::process::{Child, ChildStdout, Command, Stdio};

use crate::{Error, Frame, Result};

/// Basic facts about a video stream.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct VideoInfo {
    pub width: usize,
    pub height: usize,
    pub fps: f64,
}

/// Parses a frame rate like `30000/1001` or `25`.
pub fn parse_rate(text: &str) -> Option<f64> {
    let text = text.trim();
    let rate = match text.split_once('/') {
        Some((n, d)) => n.trim().parse::<f64>().ok()? / d.trim().parse::<f64>().ok()?,
        None => text.parse().ok()?,
    };
    (rate.is_finite() && rate > 0.0).then_some(rate)
}

/// Parses ffprobe's `width,height,rate` CSV line.
pub fn parse_probe(line: &str) -> Result<VideoInfo> {
    let bad = || Error::Video(format!("could not read video size from ffprobe: `{line}`"));
    let mut parts = line.trim().split(',');
    let width = parts.next().and_then(|v| v.parse().ok()).ok_or_else(bad)?;
    let height = parts.next().and_then(|v| v.parse().ok()).ok_or_else(bad)?;
    let fps = parts.next().and_then(parse_rate).unwrap_or(30.0);
    if width == 0 || height == 0 {
        return Err(bad());
    }
    Ok(VideoInfo { width, height, fps })
}

/// Asks ffprobe for the first video stream's size and frame rate.
pub fn probe(path: &Path) -> Result<VideoInfo> {
    let out = Command::new("ffprobe")
        .args([
            "-v",
            "error",
            "-select_streams",
            "v:0",
            "-show_entries",
            "stream=width,height,r_frame_rate",
            "-of",
            "csv=p=0",
        ])
        .arg(path)
        .output()
        .map_err(|e| Error::Video(format!("ffprobe not found ({e}). Install ffmpeg")))?;
    if !out.status.success() {
        return Err(Error::Video(format!(
            "ffprobe could not read {}: {}",
            path.display(),
            String::from_utf8_lossy(&out.stderr).trim()
        )));
    }
    parse_probe(&String::from_utf8_lossy(&out.stdout))
}

/// Streams decoded RGB frames out of a video file.
#[derive(Debug)]
pub struct Reader {
    child: Child,
    stdout: ChildStdout,
    pub info: VideoInfo,
    buf: Vec<u8>,
}

impl Reader {
    /// Starts ffmpeg decoding `path` to raw RGB24.
    pub fn open(path: &Path) -> Result<Self> {
        let info = probe(path)?;
        let mut child = Command::new("ffmpeg")
            .args(["-v", "error", "-i"])
            .arg(path)
            .args(["-f", "rawvideo", "-pix_fmt", "rgb24", "-"])
            .stdin(Stdio::null())
            .stdout(Stdio::piped())
            .stderr(Stdio::inherit())
            .spawn()
            .map_err(|e| Error::Video(format!("ffmpeg not found ({e}). Install ffmpeg")))?;
        let stdout = child
            .stdout
            .take()
            .ok_or_else(|| Error::Video("ffmpeg gave no output pipe".into()))?;
        Ok(Self {
            child,
            stdout,
            buf: vec![0; info.width * info.height * 3],
            info,
        })
    }

    /// The next frame, or `None` at the end of the video.
    pub fn next_frame(&mut self) -> Result<Option<Frame>> {
        match self.stdout.read_exact(&mut self.buf) {
            Ok(()) => {
                Frame::from_raw(self.info.width, self.info.height, self.buf.clone()).map(Some)
            }
            Err(e) if e.kind() == ErrorKind::UnexpectedEof => Ok(None),
            Err(e) => Err(Error::Video(format!("reading frames failed: {e}"))),
        }
    }
}

impl Drop for Reader {
    fn drop(&mut self) {
        // Stop decoding if we quit early (e.g. --max-frames); ignore errors on the way out.
        let _ = self.child.kill();
        let _ = self.child.wait();
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn rates_parse() {
        assert_eq!(parse_rate("30/1"), Some(30.0));
        assert!((parse_rate("30000/1001").unwrap() - 29.97).abs() < 0.01);
        assert_eq!(parse_rate("25"), Some(25.0));
        assert_eq!(parse_rate("0/0"), None);
        assert_eq!(parse_rate("abc"), None);
    }

    #[test]
    fn probe_line_parses() {
        let info = parse_probe("720,1280,30/1\n").unwrap();
        assert_eq!((info.width, info.height), (720, 1280));
        assert_eq!(info.fps, 30.0);
    }

    #[test]
    fn bad_probe_lines_fail() {
        assert!(parse_probe("").is_err());
        assert!(parse_probe("0,10,30/1").is_err());
        assert!(parse_probe("x,y").is_err());
    }

    #[test]
    fn missing_rate_defaults_to_30() {
        assert_eq!(parse_probe("10,10").unwrap().fps, 30.0);
    }
}
