//! monolidar library: monocular depth estimation and virtual LiDAR.

pub mod error;
pub mod frame;
pub mod resize;

pub use error::{Error, Result};
pub use frame::{Frame, Map};
