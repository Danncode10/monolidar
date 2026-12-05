//! Reading and writing still images (PNG, JPEG) as `Frame`s.

use std::path::Path;

use crate::{Error, Frame, Result};

/// Loads any PNG or JPEG as an 8-bit RGB frame.
pub fn load(path: &Path) -> Result<Frame> {
    let img = image::open(path)
        .map_err(|e| Error::Image(format!("{}: {e}", path.display())))?
        .to_rgb8();
    let (w, h) = img.dimensions();
    Frame::from_raw(w as usize, h as usize, img.into_raw())
}

/// Saves a frame; the format comes from the file extension.
pub fn save(frame: &Frame, path: &Path) -> Result<()> {
    if let Some(dir) = path.parent().filter(|d| !d.as_os_str().is_empty()) {
        std::fs::create_dir_all(dir).map_err(|e| Error::io(dir.display().to_string(), e))?;
    }
    let img =
        image::RgbImage::from_raw(frame.width as u32, frame.height as u32, frame.data.clone())
            .ok_or_else(|| Error::Shape("frame buffer does not match its size".into()))?;
    img.save(path)
        .map_err(|e| Error::Image(format!("{}: {e}", path.display())))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn png_round_trip_keeps_pixels() {
        let dir = std::env::temp_dir().join(format!("monolidar-io-{}", std::process::id()));
        let path = dir.join("sub/rt.png");
        let mut f = Frame::new(3, 2);
        f.set(2, 1, [10, 200, 30]);
        save(&f, &path).unwrap();
        let back = load(&path).unwrap();
        assert_eq!(back, f);
        std::fs::remove_dir_all(dir).ok();
    }

    #[test]
    fn missing_file_is_an_image_error() {
        let err = load(Path::new("/definitely/not/here.png")).unwrap_err();
        assert!(matches!(err, Error::Image(_)));
    }
}
