//! Colormaps that turn a 0..1 depth map into an RGB picture. Close = bright, far = dark.

use crate::{Frame, Map};

/// matplotlib's "inferno" at 0.0, 0.1, ..., 1.0.
const INFERNO: [[u8; 3]; 11] = [
    [0x00, 0x00, 0x04],
    [0x16, 0x0b, 0x39],
    [0x42, 0x0a, 0x68],
    [0x6a, 0x17, 0x6e],
    [0x93, 0x26, 0x67],
    [0xbc, 0x37, 0x54],
    [0xdd, 0x51, 0x3a],
    [0xf3, 0x78, 0x19],
    [0xfc, 0xa5, 0x0a],
    [0xf6, 0xd7, 0x46],
    [0xfc, 0xff, 0xa4],
];

/// Which palette to paint depth with.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Palette {
    Inferno,
    Gray,
}

/// A precomputed 256-entry lookup table.
#[derive(Debug, Clone)]
pub struct Lut([[u8; 3]; 256]);

fn lerp(a: u8, b: u8, t: f32) -> u8 {
    (a as f32 + (b as f32 - a as f32) * t).round() as u8
}

fn stops_color(stops: &[[u8; 3]], t: f32) -> [u8; 3] {
    let t = t.clamp(0.0, 1.0) * (stops.len() - 1) as f32;
    let i = (t.floor() as usize).min(stops.len() - 2);
    let f = t - i as f32;
    let (a, b) = (stops[i], stops[i + 1]);
    [
        lerp(a[0], b[0], f),
        lerp(a[1], b[1], f),
        lerp(a[2], b[2], f),
    ]
}

impl Lut {
    /// Builds the table for a palette.
    pub fn new(palette: Palette) -> Self {
        let mut table = [[0u8; 3]; 256];
        for (i, entry) in table.iter_mut().enumerate() {
            let t = i as f32 / 255.0;
            *entry = match palette {
                Palette::Inferno => stops_color(&INFERNO, t),
                Palette::Gray => [i as u8; 3],
            };
        }
        Self(table)
    }

    /// The color for a 0..1 value.
    pub fn color(&self, t: f32) -> [u8; 3] {
        let i = (t.clamp(0.0, 1.0) * 255.0).round() as usize;
        self.0[i.min(255)]
    }

    /// Paints a normalized map.
    pub fn apply(&self, norm: &Map) -> Frame {
        let mut data = Vec::with_capacity(norm.data.len() * 3);
        for &v in &norm.data {
            data.extend_from_slice(&self.color(v));
        }
        Frame {
            width: norm.width,
            height: norm.height,
            data,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn inferno_ends_match_matplotlib() {
        let lut = Lut::new(Palette::Inferno);
        assert_eq!(lut.color(0.0), INFERNO[0]);
        assert_eq!(lut.color(1.0), INFERNO[10]);
    }

    #[test]
    fn inferno_gets_brighter() {
        let lut = Lut::new(Palette::Inferno);
        let lum = |c: [u8; 3]| c[0] as u32 + c[1] as u32 + c[2] as u32;
        assert!(lum(lut.color(0.2)) < lum(lut.color(0.6)));
        assert!(lum(lut.color(0.6)) < lum(lut.color(1.0)));
    }

    #[test]
    fn gray_is_identity() {
        let lut = Lut::new(Palette::Gray);
        assert_eq!(lut.color(0.5), [128, 128, 128]);
    }

    #[test]
    fn apply_keeps_size_and_clamps() {
        let m = Map::from_raw(2, 1, vec![-1.0, 2.0]).unwrap();
        let f = Lut::new(Palette::Gray).apply(&m);
        assert_eq!(f.data, vec![0, 0, 0, 255, 255, 255]);
    }
}
