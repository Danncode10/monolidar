//! The one error type for monolidar. Every fallible function returns `Result<T>`.

use std::fmt;

/// Everything that can go wrong, in words a user can act on.
#[derive(Debug)]
pub enum Error {
    /// Bad command-line usage.
    Usage(String),
    /// A file could not be read or written.
    Io {
        path: String,
        source: std::io::Error,
    },
    /// An image could not be decoded or encoded.
    Image(String),
    /// The depth model failed to load or run.
    Model(String),
    /// ffmpeg is missing or failed.
    Video(String),
    /// Input data has the wrong shape or size.
    Shape(String),
}

/// Shorthand used across the crate.
pub type Result<T> = std::result::Result<T, Error>;

impl Error {
    /// Wraps an I/O error with the path it happened on.
    pub fn io(path: impl Into<String>, source: std::io::Error) -> Self {
        Self::Io {
            path: path.into(),
            source,
        }
    }
}

impl fmt::Display for Error {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Usage(m) => write!(f, "{m}\nRun `monolidar --help` for usage."),
            Self::Io { path, source } => write!(f, "could not access {path}: {source}"),
            Self::Image(m) => write!(f, "image error: {m}"),
            Self::Model(m) => write!(f, "depth model error: {m}"),
            Self::Video(m) => write!(f, "video error: {m}"),
            Self::Shape(m) => write!(f, "bad data shape: {m}"),
        }
    }
}

impl std::error::Error for Error {
    fn source(&self) -> Option<&(dyn std::error::Error + 'static)> {
        match self {
            Self::Io { source, .. } => Some(source),
            _ => None,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn usage_error_points_to_help() {
        let e = Error::Usage("missing input".into());
        assert!(e.to_string().contains("--help"));
    }

    #[test]
    fn io_error_names_the_path_and_keeps_source() {
        let e = Error::io("a.png", std::io::Error::other("nope"));
        assert!(e.to_string().contains("a.png"));
        assert!(std::error::Error::source(&e).is_some());
    }
}
