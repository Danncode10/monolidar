//! Plain image buffers used across the pipeline: 8-bit RGB frames and f32 single-channel maps.

use crate::{Error, Result};

/// An 8-bit RGB image stored row by row, 3 bytes per pixel.
#[derive(Debug, Clone, PartialEq)]
pub struct Frame {
    pub width: usize,
    pub height: usize,
    pub data: Vec<u8>,
}

impl Frame {
    /// A black frame.
    pub fn new(width: usize, height: usize) -> Self {
        Self {
            width,
            height,
            data: vec![0; width * height * 3],
        }
    }

    /// Wraps raw RGB bytes, checking the length matches the size.
    pub fn from_raw(width: usize, height: usize, data: Vec<u8>) -> Result<Self> {
        if width == 0 || height == 0 {
            return Err(Error::Shape(format!("empty frame {width}x{height}")));
        }
        if data.len() != width * height * 3 {
            return Err(Error::Shape(format!(
                "{width}x{height} RGB needs {} bytes, got {}",
                width * height * 3,
                data.len()
            )));
        }
        Ok(Self {
            width,
            height,
            data,
        })
    }

    /// The RGB value at (x, y). Out-of-range coordinates are clamped to the edge.
    pub fn get(&self, x: usize, y: usize) -> [u8; 3] {
        let x = x.min(self.width.saturating_sub(1));
        let y = y.min(self.height.saturating_sub(1));
        let i = (y * self.width + x) * 3;
        [self.data[i], self.data[i + 1], self.data[i + 2]]
    }

    /// Sets the pixel at (x, y); ignores coordinates outside the frame.
    pub fn set(&mut self, x: usize, y: usize, rgb: [u8; 3]) {
        if x < self.width && y < self.height {
            let i = (y * self.width + x) * 3;
            self.data[i..i + 3].copy_from_slice(&rgb);
        }
    }
}

/// A single-channel f32 map, e.g. a depth map.
#[derive(Debug, Clone, PartialEq)]
pub struct Map {
    pub width: usize,
    pub height: usize,
    pub data: Vec<f32>,
}

impl Map {
    /// A map filled with zeros.
    pub fn new(width: usize, height: usize) -> Self {
        Self {
            width,
            height,
            data: vec![0.0; width * height],
        }
    }

    /// Wraps raw values, checking the length matches the size.
    pub fn from_raw(width: usize, height: usize, data: Vec<f32>) -> Result<Self> {
        if width == 0 || height == 0 || data.len() != width * height {
            return Err(Error::Shape(format!(
                "{width}x{height} map needs {} values, got {}",
                width * height,
                data.len()
            )));
        }
        Ok(Self {
            width,
            height,
            data,
        })
    }

    /// The value at (x, y), clamped to the edge.
    pub fn get(&self, x: usize, y: usize) -> f32 {
        let x = x.min(self.width.saturating_sub(1));
        let y = y.min(self.height.saturating_sub(1));
        self.data[y * self.width + x]
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn from_raw_rejects_wrong_length() {
        assert!(Frame::from_raw(2, 2, vec![0; 11]).is_err());
        assert!(Frame::from_raw(2, 2, vec![0; 12]).is_ok());
    }

    #[test]
    fn from_raw_rejects_empty_size() {
        assert!(Frame::from_raw(0, 2, vec![]).is_err());
        assert!(Map::from_raw(0, 0, vec![]).is_err());
    }

    #[test]
    fn get_clamps_and_set_ignores_outside() {
        let mut f = Frame::new(2, 2);
        f.set(1, 1, [9, 8, 7]);
        f.set(5, 5, [1, 1, 1]);
        assert_eq!(f.get(1, 1), [9, 8, 7]);
        assert_eq!(f.get(10, 10), [9, 8, 7]);
    }

    #[test]
    fn map_get_clamps() {
        let m = Map::from_raw(2, 1, vec![1.0, 2.0]).unwrap();
        assert_eq!(m.get(7, 3), 2.0);
    }
}
