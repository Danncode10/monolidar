//! Video in and out through the `ffmpeg` / `ffprobe` command-line tools, streaming raw RGB
//! frames over pipes. No native bindings, so any ffmpeg build on PATH works.

use std::io::{ErrorKind, Read, Write};
use std::path::Path;
use std::process::{Child, ChildStdin, ChildStdout, Command, Stdio};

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

/// Parses ffprobe's `key=value` lines (width, height, r_frame_rate, rotation).
/// Phones store portrait video sideways with a rotation tag; ffmpeg turns it upright when
/// decoding, so a quarter turn swaps width and height here too.
pub fn parse_probe(text: &str) -> Result<VideoInfo> {
    let bad = || {
        Error::Video(format!(
            "could not read video size from ffprobe: `{}`",
            text.trim()
        ))
    };
    let (mut width, mut height, mut fps, mut rotation) = (0usize, 0usize, None, 0i64);
    for line in text.lines() {
        let Some((key, value)) = line.trim().split_once('=') else {
            continue;
        };
        match key {
            "width" => width = value.parse().unwrap_or(0),
            "height" => height = value.parse().unwrap_or(0),
            "r_frame_rate" => fps = parse_rate(value),
            "rotation" => rotation = value.parse::<f64>().map_or(0, |r| r.round() as i64),
            _ => {}
        }
    }
    if width == 0 || height == 0 {
        return Err(bad());
    }
    if rotation.rem_euclid(180) == 90 {
        std::mem::swap(&mut width, &mut height);
    }
    Ok(VideoInfo {
        width,
        height,
        fps: fps.unwrap_or(30.0),
    })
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
            "stream=width,height,r_frame_rate:stream_side_data=rotation",
            "-of",
            "default=nw=1",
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

    fn frame_bytes(&self) -> usize {
        self.info.width * self.info.height * 3
    }

    /// The next frame, or `None` at the end of the video.
    pub fn next_frame(&mut self) -> Result<Option<Frame>> {
        match self.stdout.read_exact(&mut self.buf) {
            Ok(()) => {
                // Hand the filled buffer to the frame and start a fresh one: no per-frame copy.
                let fresh = vec![0; self.frame_bytes()];
                let data = std::mem::replace(&mut self.buf, fresh);
                Frame::from_raw(self.info.width, self.info.height, data).map(Some)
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

/// Encodes RGB frames into an H.264 MP4 that plays everywhere.
#[derive(Debug)]
pub struct Writer {
    child: Child,
    stdin: Option<ChildStdin>,
    width: usize,
    height: usize,
}

impl Writer {
    /// Starts ffmpeg writing `path`. Width and height are rounded down to even numbers,
    /// which yuv420p needs; frames are cropped to match.
    pub fn create(path: &Path, width: usize, height: usize, fps: f64) -> Result<Self> {
        let (width, height) = (width & !1, height & !1);
        if width == 0 || height == 0 {
            return Err(Error::Shape("output video would be empty".into()));
        }
        if let Some(dir) = path.parent().filter(|d| !d.as_os_str().is_empty()) {
            std::fs::create_dir_all(dir).map_err(|e| Error::io(dir.display().to_string(), e))?;
        }
        let mut child = Command::new("ffmpeg")
            .args([
                "-v", "error", "-y", "-f", "rawvideo", "-pix_fmt", "rgb24", "-s",
            ])
            .arg(format!("{width}x{height}"))
            .arg("-r")
            .arg(format!("{fps:.3}"))
            .args([
                "-i", "-", "-c:v", "libx264", "-pix_fmt", "yuv420p", "-crf", "18",
            ])
            .args(["-movflags", "+faststart"])
            .arg(path)
            .stdin(Stdio::piped())
            .stdout(Stdio::null())
            .stderr(Stdio::inherit())
            .spawn()
            .map_err(|e| Error::Video(format!("ffmpeg not found ({e}). Install ffmpeg")))?;
        let stdin = child.stdin.take();
        Ok(Self {
            child,
            stdin,
            width,
            height,
        })
    }

    /// Appends one frame (cropped to the writer's even size).
    pub fn write(&mut self, frame: &Frame) -> Result<()> {
        if frame.width < self.width || frame.height < self.height {
            return Err(Error::Shape(format!(
                "frame {}x{} is smaller than the video {}x{}",
                frame.width, frame.height, self.width, self.height
            )));
        }
        let stdin = self
            .stdin
            .as_mut()
            .ok_or_else(|| Error::Video("video already finished".into()))?;
        let row = self.width * 3;
        for y in 0..self.height {
            let start = y * frame.width * 3;
            stdin
                .write_all(&frame.data[start..start + row])
                .map_err(|e| Error::Video(format!("ffmpeg stopped accepting frames: {e}")))?;
        }
        Ok(())
    }

    /// Closes the stream and waits for ffmpeg to finish the file.
    pub fn finish(mut self) -> Result<()> {
        drop(self.stdin.take());
        let status = self
            .child
            .wait()
            .map_err(|e| Error::Video(format!("waiting for ffmpeg failed: {e}")))?;
        if status.success() {
            Ok(())
        } else {
            Err(Error::Video(format!("ffmpeg exited with {status}")))
        }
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
    fn probe_output_parses() {
        let info = parse_probe("width=720\nheight=1280\nr_frame_rate=30/1\n").unwrap();
        assert_eq!((info.width, info.height), (720, 1280));
        assert_eq!(info.fps, 30.0);
    }

    #[test]
    fn iphone_portrait_rotation_swaps_the_size() {
        let text = "width=1920\nheight=1080\nr_frame_rate=30000/1001\nrotation=-90\n";
        let info = parse_probe(text).unwrap();
        assert_eq!((info.width, info.height), (1080, 1920));
        let upside_down = parse_probe("width=1920\nheight=1080\nrotation=180\n").unwrap();
        assert_eq!((upside_down.width, upside_down.height), (1920, 1080));
    }

    #[test]
    fn bad_probe_output_fails() {
        assert!(parse_probe("").is_err());
        assert!(parse_probe("width=0\nheight=10").is_err());
        assert!(parse_probe("width=x\nheight=y").is_err());
    }

    #[test]
    fn missing_rate_defaults_to_30() {
        assert_eq!(parse_probe("width=10\nheight=10").unwrap().fps, 30.0);
    }

    #[test]
    fn writer_and_reader_round_trip_through_ffmpeg() {
        if Command::new("ffmpeg").arg("-version").output().is_err() {
            return; // ffmpeg not installed on this machine
        }
        let dir = std::env::temp_dir().join(format!("monolidar-vid-{}", std::process::id()));
        let path = dir.join("rt.mp4");
        let mut w = Writer::create(&path, 33, 20, 10.0).unwrap();
        let gray = Frame::from_raw(33, 20, vec![128; 33 * 20 * 3]).unwrap();
        for _ in 0..5 {
            w.write(&gray).unwrap();
        }
        w.finish().unwrap();

        let mut r = Reader::open(&path).unwrap();
        assert_eq!((r.info.width, r.info.height), (32, 20));
        let mut count = 0;
        while let Some(f) = r.next_frame().unwrap() {
            assert!((f.get(5, 5)[0] as i32 - 128).abs() < 6);
            count += 1;
        }
        assert_eq!(count, 5);
        std::fs::remove_dir_all(dir).ok();
    }

    #[test]
    fn writer_rejects_small_frames() {
        if Command::new("ffmpeg").arg("-version").output().is_err() {
            return;
        }
        let dir = std::env::temp_dir().join(format!("monolidar-vid2-{}", std::process::id()));
        let mut w = Writer::create(&dir.join("x.mp4"), 16, 16, 10.0).unwrap();
        assert!(w.write(&Frame::new(8, 8)).is_err());
        w.finish().ok();
        std::fs::remove_dir_all(dir).ok();
    }
}
