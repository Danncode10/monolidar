//! Layout helpers for output frames: stacking, cropping and drawing simple shapes.

use crate::{Error, Frame, Result};

/// Puts frames on top of each other (the camera above its depth map, like the reel).
/// Narrower frames are centered on black.
pub fn vstack(frames: &[&Frame]) -> Frame {
    let width = frames.iter().map(|f| f.width).max().unwrap_or(0);
    let height = frames.iter().map(|f| f.height).sum();
    let mut out = Frame::new(width, height);
    let mut top = 0;
    for f in frames {
        let left = (width - f.width) / 2;
        for y in 0..f.height {
            let src = y * f.width * 3;
            let dst = ((top + y) * width + left) * 3;
            out.data[dst..dst + f.width * 3].copy_from_slice(&f.data[src..src + f.width * 3]);
        }
        top += f.height;
    }
    out
}

/// Puts frames side by side, vertically centered.
pub fn hstack(frames: &[&Frame]) -> Frame {
    let width = frames.iter().map(|f| f.width).sum();
    let height = frames.iter().map(|f| f.height).max().unwrap_or(0);
    let mut out = Frame::new(width, height);
    let mut left = 0;
    for f in frames {
        let top = (height - f.height) / 2;
        for y in 0..f.height {
            let src = y * f.width * 3;
            let dst = ((top + y) * width + left) * 3;
            out.data[dst..dst + f.width * 3].copy_from_slice(&f.data[src..src + f.width * 3]);
        }
        left += f.width;
    }
    out
}

/// A rectangle in pixels.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Rect {
    pub x: usize,
    pub y: usize,
    pub width: usize,
    pub height: usize,
}

impl Rect {
    /// Parses `x,y,width,height`.
    pub fn parse(text: &str) -> Option<Self> {
        let v: Vec<usize> = text
            .split(',')
            .map(|p| p.trim().parse().ok())
            .collect::<Option<_>>()?;
        match v.as_slice() {
            &[x, y, width, height] if width > 0 && height > 0 => Some(Self {
                x,
                y,
                width,
                height,
            }),
            _ => None,
        }
    }
}

/// Cuts a rectangle out of a frame. Fails if the rectangle leaves the frame.
pub fn crop(frame: &Frame, r: Rect) -> Result<Frame> {
    if r.x + r.width > frame.width || r.y + r.height > frame.height {
        return Err(Error::Shape(format!(
            "crop {}x{} at {},{} does not fit in a {}x{} frame",
            r.width, r.height, r.x, r.y, frame.width, frame.height
        )));
    }
    let mut data = Vec::with_capacity(r.width * r.height * 3);
    for y in r.y..r.y + r.height {
        let start = (y * frame.width + r.x) * 3;
        data.extend_from_slice(&frame.data[start..start + r.width * 3]);
    }
    Frame::from_raw(r.width, r.height, data)
}

/// Fills a rectangle (clipped to the frame).
pub fn fill_rect(frame: &mut Frame, r: Rect, rgb: [u8; 3]) {
    for y in r.y..(r.y + r.height).min(frame.height) {
        for x in r.x..(r.x + r.width).min(frame.width) {
            frame.set(x, y, rgb);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn solid(w: usize, h: usize, v: u8) -> Frame {
        Frame::from_raw(w, h, vec![v; w * h * 3]).unwrap()
    }

    #[test]
    fn vstack_stacks_and_centers() {
        let out = vstack(&[&solid(4, 1, 10), &solid(2, 1, 20)]);
        assert_eq!((out.width, out.height), (4, 2));
        assert_eq!(out.get(0, 1), [0, 0, 0]);
        assert_eq!(out.get(1, 1), [20, 20, 20]);
        assert_eq!(out.get(3, 0), [10, 10, 10]);
    }

    #[test]
    fn hstack_places_side_by_side() {
        let out = hstack(&[&solid(1, 2, 1), &solid(2, 2, 2)]);
        assert_eq!((out.width, out.height), (3, 2));
        assert_eq!(out.get(2, 1), [2, 2, 2]);
    }

    #[test]
    fn rect_parses() {
        assert_eq!(
            Rect::parse("1, 2,3,4"),
            Some(Rect {
                x: 1,
                y: 2,
                width: 3,
                height: 4
            })
        );
        assert_eq!(Rect::parse("1,2,0,4"), None);
        assert_eq!(Rect::parse("1,2,3"), None);
        assert_eq!(Rect::parse("a,b,c,d"), None);
    }

    #[test]
    fn crop_cuts_and_checks_bounds() {
        let mut f = Frame::new(4, 4);
        f.set(2, 3, [7, 7, 7]);
        let r = Rect::parse("1,2,3,2").unwrap();
        let c = crop(&f, r).unwrap();
        assert_eq!(c.get(1, 1), [7, 7, 7]);
        assert!(crop(&f, Rect::parse("3,3,2,2").unwrap()).is_err());
    }

    #[test]
    fn fill_rect_clips() {
        let mut f = Frame::new(2, 2);
        fill_rect(&mut f, Rect::parse("1,1,5,5").unwrap(), [1, 2, 3]);
        assert_eq!(f.get(1, 1), [1, 2, 3]);
        assert_eq!(f.get(0, 0), [0, 0, 0]);
    }
}
