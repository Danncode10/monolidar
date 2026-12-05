//! Turns a camera frame into the model's input: resized to a multiple of the ViT patch size
//! and normalized with ImageNet statistics, in NCHW float layout.

use crate::Frame;
use crate::resize::resize_frame;

/// Depth Anything is a ViT with 14x14 pixel patches.
pub const PATCH: usize = 14;
/// The short side the model was trained at. Full quality, but one frame peaks at ~8.5 GB.
pub const TRAINED_SHORT_SIDE: usize = 518;
/// Our default: ~2 GB per frame, so it runs on an 8 GB laptop with near-identical depth.
pub const DEFAULT_SHORT_SIDE: usize = 308;
/// ImageNet channel means (RGB).
pub const MEAN: [f32; 3] = [0.485, 0.456, 0.406];
/// ImageNet channel standard deviations (RGB).
pub const STD: [f32; 3] = [0.229, 0.224, 0.225];

/// Rounds `v` up to the next multiple of `m`.
fn ceil_to(v: f32, m: usize) -> usize {
    ((v / m as f32).ceil() as usize).max(1) * m
}

/// The model input size for a frame: the short side becomes `short_side`, the aspect ratio
/// is kept, and both sides are rounded up to a multiple of the patch size.
/// 1920x1080 at 518 gives 924x518.
pub fn input_size(width: usize, height: usize, short_side: usize) -> (usize, usize) {
    let scale = short_side as f32 / width.min(height).max(1) as f32;
    (
        ceil_to(width as f32 * scale, PATCH),
        ceil_to(height as f32 * scale, PATCH),
    )
}

/// A model-ready tensor: shape `[1, 3, height, width]`, stored flat.
#[derive(Debug, Clone)]
pub struct Tensor {
    pub width: usize,
    pub height: usize,
    pub data: Vec<f32>,
}

/// Normalizes an already-resized frame into a planar NCHW tensor: x' = (x/255 - mean) / std.
pub fn normalize(frame: &Frame) -> Tensor {
    let plane = frame.width * frame.height;
    let mut data = vec![0.0f32; plane * 3];
    for (i, px) in frame.data.as_chunks::<3>().0.iter().enumerate() {
        for ch in 0..3 {
            data[ch * plane + i] = (px[ch] as f32 / 255.0 - MEAN[ch]) / STD[ch];
        }
    }
    Tensor {
        width: frame.width,
        height: frame.height,
        data,
    }
}

/// Resize + normalize in one step.
pub fn prepare(frame: &Frame, short_side: usize) -> Tensor {
    let (w, h) = input_size(frame.width, frame.height, short_side);
    normalize(&resize_frame(frame, w, h))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn full_hd_matches_depth_anything_size() {
        assert_eq!(input_size(1920, 1080, TRAINED_SHORT_SIDE), (924, 518));
    }

    #[test]
    fn portrait_keeps_short_side() {
        let (w, h) = input_size(720, 1280, 518);
        assert_eq!(w, 518);
        assert_eq!(h % PATCH, 0);
        assert!(h >= 920);
    }

    #[test]
    fn sizes_are_patch_multiples() {
        for (w, h) in [(640, 480), (1000, 333), (17, 9)] {
            let (a, b) = input_size(w, h, 518);
            assert_eq!(a % PATCH, 0);
            assert_eq!(b % PATCH, 0);
        }
    }

    #[test]
    fn normalize_is_planar_and_uses_imagenet_stats() {
        let f = Frame::from_raw(2, 1, vec![255, 0, 0, 0, 0, 0]).unwrap();
        let t = normalize(&f);
        assert_eq!(t.data.len(), 6);
        // red plane, first pixel
        assert!((t.data[0] - (1.0 - MEAN[0]) / STD[0]).abs() < 1e-5);
        // green plane, first pixel
        assert!((t.data[2] - (-MEAN[1] / STD[1])).abs() < 1e-5);
    }

    #[test]
    fn prepare_outputs_model_shape() {
        let f = Frame::new(64, 36);
        let t = prepare(&f, 28);
        assert_eq!(t.data.len(), 3 * t.width * t.height);
        assert_eq!(t.height, 28);
    }
}
