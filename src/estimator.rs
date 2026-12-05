//! Frame in, depth out: preprocessing, model inference and resizing back to the frame size.

use crate::model::DepthModel;
use crate::preprocess::prepare;
use crate::resize::resize_map;
use crate::{Frame, Map, Result};

/// Anything that can turn a frame into a raw relative-inverse-depth map at frame size.
/// The model implements it; tests use fakes.
pub trait DepthSource {
    fn estimate(&mut self, frame: &Frame) -> Result<Map>;
}

/// Runs the real model at a given input short side.
#[derive(Debug)]
pub struct Estimator {
    model: DepthModel,
    short_side: usize,
}

impl Estimator {
    pub fn new(model: DepthModel, short_side: usize) -> Self {
        Self { model, short_side }
    }
}

impl DepthSource for Estimator {
    fn estimate(&mut self, frame: &Frame) -> Result<Map> {
        let input = prepare(frame, self.short_side);
        let raw = self.model.infer(&input)?;
        // The model works on a small patch grid; upsample its output bilinearly to full size.
        Ok(resize_map(&raw, frame.width, frame.height))
    }
}
