//! Live camera input through ffmpeg (AVFoundation on macOS, V4L2 on Linux, DirectShow on
//! Windows). A background thread keeps only the newest frame, so a slow consumer never sees
//! old, queued-up video.

use std::io::Read;
use std::process::{Child, Command, Stdio};
use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};
use std::sync::{Arc, Mutex, MutexGuard};
use std::thread::JoinHandle;

use crate::{Error, Frame, Result};

/// Which camera and at what size.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct WebcamConfig {
    /// macOS/Linux: device index ("0"); Windows: the camera's name.
    pub device: String,
    /// Capture size asked from the camera.
    pub capture: (usize, usize),
    /// Size the frames are scaled to before we see them.
    pub output: (usize, usize),
    pub fps: u32,
}

impl Default for WebcamConfig {
    fn default() -> Self {
        Self {
            device: "0".into(),
            capture: (1280, 720),
            output: (640, 360),
            fps: 30,
        }
    }
}

/// The ffmpeg input arguments for this operating system.
pub fn input_args(cfg: &WebcamConfig) -> Vec<String> {
    let size = format!("{}x{}", cfg.capture.0, cfg.capture.1);
    let fps = cfg.fps.to_string();
    let (format, input) = if cfg!(target_os = "macos") {
        ("avfoundation", cfg.device.clone())
    } else if cfg!(target_os = "windows") {
        ("dshow", format!("video={}", cfg.device))
    } else {
        ("v4l2", format!("/dev/video{}", cfg.device))
    };
    [
        "-f",
        format,
        "-framerate",
        &fps,
        "-video_size",
        &size,
        "-i",
        &input,
    ]
    .iter()
    .map(|s| s.to_string())
    .collect()
}

/// Locks a mutex even if another thread panicked while holding it.
fn lock<T>(m: &Mutex<T>) -> MutexGuard<'_, T> {
    m.lock().unwrap_or_else(|poisoned| poisoned.into_inner())
}

/// State shared with the capture thread.
#[derive(Debug, Default)]
struct Shared {
    latest: Mutex<Option<Frame>>,
    error: Mutex<Option<String>>,
    count: AtomicU64,
    stop: AtomicBool,
}

/// A running camera.
#[derive(Debug)]
pub struct Webcam {
    child: Child,
    shared: Arc<Shared>,
    thread: Option<JoinHandle<()>>,
    pub size: (usize, usize),
}

impl Webcam {
    /// Opens the camera. On macOS the first run asks for camera permission for your terminal.
    pub fn open(cfg: &WebcamConfig) -> Result<Self> {
        let (w, h) = cfg.output;
        let mut child = Command::new("ffmpeg")
            .args(["-v", "error", "-fflags", "nobuffer"])
            .args(input_args(cfg))
            .arg("-vf")
            .arg(format!("scale={w}:{h}"))
            .args(["-f", "rawvideo", "-pix_fmt", "rgb24", "-"])
            .stdin(Stdio::null())
            .stdout(Stdio::piped())
            .stderr(Stdio::piped())
            .spawn()
            .map_err(|e| Error::Video(format!("ffmpeg not found ({e}). Install ffmpeg")))?;
        let mut stdout = child
            .stdout
            .take()
            .ok_or_else(|| Error::Video("ffmpeg gave no output pipe".into()))?;
        let mut stderr = child.stderr.take();
        let shared = Arc::new(Shared::default());
        let s = Arc::clone(&shared);
        let thread = std::thread::spawn(move || {
            let mut buf = vec![0u8; w * h * 3];
            while !s.stop.load(Ordering::Relaxed) {
                if stdout.read_exact(&mut buf).is_err() {
                    let mut msg = String::new();
                    if let Some(e) = stderr.as_mut() {
                        let _ = e.read_to_string(&mut msg);
                    }
                    *lock(&s.error) = Some(if msg.trim().is_empty() {
                        "the camera stopped sending video".into()
                    } else {
                        msg.trim().to_string()
                    });
                    break;
                }
                if let Ok(frame) = Frame::from_raw(w, h, buf.clone()) {
                    *lock(&s.latest) = Some(frame);
                    s.count.fetch_add(1, Ordering::Relaxed);
                }
            }
        });
        Ok(Self {
            child,
            shared,
            thread: Some(thread),
            size: (w, h),
        })
    }

    /// The newest frame, if one arrived since the camera opened.
    pub fn latest(&self) -> Option<Frame> {
        lock(&self.shared.latest).clone()
    }

    /// How many frames the camera has delivered so far.
    pub fn frames_seen(&self) -> u64 {
        self.shared.count.load(Ordering::Relaxed)
    }

    /// The camera's error, if it stopped (e.g. permission denied, no such device).
    pub fn error(&self) -> Option<String> {
        lock(&self.shared.error).clone()
    }
}

impl Drop for Webcam {
    fn drop(&mut self) {
        self.shared.stop.store(true, Ordering::Relaxed);
        let _ = self.child.kill();
        let _ = self.child.wait();
        if let Some(t) = self.thread.take() {
            let _ = t.join();
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn input_args_name_the_platform_backend_and_size() {
        let args = input_args(&WebcamConfig::default());
        assert!(args.contains(&"1280x720".to_string()));
        assert!(args.contains(&"30".to_string()));
        let backend = &args[1];
        assert!(["avfoundation", "dshow", "v4l2"].contains(&backend.as_str()));
    }

    #[test]
    fn poisoned_lock_still_opens() {
        let m = Arc::new(Mutex::new(5));
        let m2 = Arc::clone(&m);
        let _ = std::thread::spawn(move || {
            let _g = m2.lock();
            panic!("poison it");
        })
        .join();
        assert_eq!(*lock(&m), 5);
    }
}
