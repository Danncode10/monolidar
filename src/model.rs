//! The Depth Anything V2 ONNX model, run with ONNX Runtime. Input: a normalized NCHW tensor.
//! Output: relative inverse depth at the input resolution.

use std::path::Path;

use ort::session::Session;
use ort::session::builder::GraphOptimizationLevel;
use ort::value::TensorRef;

use crate::preprocess::Tensor;
use crate::{Error, Map, Result};

/// Where `scripts/fetch_model.py` puts the default model.
pub const DEFAULT_MODEL: &str = "models/depth_anything_v2_small.onnx";

fn model_err(e: impl std::fmt::Display) -> Error {
    Error::Model(e.to_string())
}

/// A loaded depth model. Keeps the ONNX Runtime environment alive as long as the session.
#[derive(Debug)]
pub struct DepthModel {
    session: Session,
    input_name: String,
    _env: ort::environment::Environment,
}

impl DepthModel {
    /// Loads an ONNX model file. `threads` = 0 lets ONNX Runtime choose.
    pub fn load(path: &Path, threads: usize) -> Result<Self> {
        if !path.is_file() {
            return Err(Error::Model(format!(
                "model file {} not found. Download it with `python3 scripts/fetch_model.py`",
                path.display()
            )));
        }
        let env = ort::init()
            .with_name("monolidar")
            .build()
            .map_err(model_err)?;
        let mut builder = Session::builder(&env)
            .map_err(model_err)?
            .with_optimization_level(GraphOptimizationLevel::Level3)
            .map_err(model_err)?;
        if threads > 0 {
            builder = builder.with_intra_threads(threads).map_err(model_err)?;
        }
        let session = builder.commit_from_file(path).map_err(model_err)?;
        let input_name = session
            .inputs()
            .first()
            .map(|i| i.name().to_string())
            .ok_or_else(|| Error::Model("model has no inputs".into()))?;
        Ok(Self {
            session,
            input_name,
            _env: env,
        })
    }

    /// Runs the model on one prepared tensor and returns raw relative inverse depth.
    pub fn infer(&mut self, input: &Tensor) -> Result<Map> {
        let shape = [1usize, 3, input.height, input.width];
        let tensor =
            TensorRef::from_array_view((shape, input.data.as_slice())).map_err(model_err)?;
        let outputs = self
            .session
            .run(ort::inputs![self.input_name.as_str() => tensor])
            .map_err(model_err)?;
        let value = outputs
            .values()
            .next()
            .ok_or_else(|| Error::Model("model returned no outputs".into()))?;
        let (out_shape, data) = value.try_extract_tensor::<f32>().map_err(model_err)?;
        // Output is [1, H, W] (some exports add a channel: [1, 1, H, W]).
        let dims: Vec<usize> = out_shape.iter().map(|&d| d.max(0) as usize).collect();
        let (h, w) = match dims.as_slice() {
            [.., h, w] => (*h, *w),
            _ => return Err(Error::Shape(format!("unexpected output shape {dims:?}"))),
        };
        Map::from_raw(w, h, data.to_vec())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn missing_model_explains_how_to_get_it() {
        let err = DepthModel::load(Path::new("nope/model.onnx"), 0).unwrap_err();
        assert!(err.to_string().contains("fetch_model.py"));
    }
}
