//! CSV log of every scan, one row per beam, for analysis in Python, a spreadsheet or ROS tools.

use std::io::Write;
use std::path::Path;

use crate::lidar::Scan;
use crate::{Error, Result};

/// The CSV header line.
pub const HEADER: &str = "frame,beam,azimuth_deg,range,x,z,hit";

/// Appends scans to a CSV file.
#[derive(Debug)]
pub struct ScanLog<W: Write> {
    out: W,
    max_range: f32,
}

impl ScanLog<std::io::BufWriter<std::fs::File>> {
    /// Creates (or replaces) a CSV file and writes the header.
    pub fn create(path: &Path, max_range: f32) -> Result<Self> {
        if let Some(dir) = path.parent().filter(|d| !d.as_os_str().is_empty()) {
            std::fs::create_dir_all(dir).map_err(|e| Error::io(dir.display().to_string(), e))?;
        }
        let file =
            std::fs::File::create(path).map_err(|e| Error::io(path.display().to_string(), e))?;
        Self::new(std::io::BufWriter::new(file), max_range)
            .map_err(|e| Error::io(path.display().to_string(), e))
    }
}

impl<W: Write> ScanLog<W> {
    /// Wraps any writer and writes the header.
    pub fn new(mut out: W, max_range: f32) -> std::io::Result<Self> {
        writeln!(out, "{HEADER}")?;
        Ok(Self { out, max_range })
    }

    /// Writes one scan.
    pub fn write(&mut self, frame: usize, scan: &Scan) -> Result<()> {
        for (i, b) in scan.beams.iter().enumerate() {
            writeln!(
                self.out,
                "{frame},{i},{:.3},{:.4},{:.4},{:.4},{}",
                b.azimuth.to_degrees(),
                b.range,
                b.x,
                b.z,
                u8::from(b.is_return(self.max_range))
            )
            .map_err(|e| Error::io("scan log", e))?;
        }
        Ok(())
    }

    /// Flushes and returns the writer.
    pub fn finish(mut self) -> Result<W> {
        self.out.flush().map_err(|e| Error::io("scan log", e))?;
        Ok(self.out)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::lidar::Beam;

    #[test]
    fn writes_header_and_one_row_per_beam() {
        let scan = Scan {
            row: 3,
            beams: vec![
                Beam {
                    column: 0,
                    azimuth: 0.0,
                    range: 2.0,
                    x: 0.0,
                    z: 2.0,
                },
                Beam {
                    column: 1,
                    azimuth: 0.1,
                    range: 12.0,
                    x: 1.2,
                    z: 11.9,
                },
            ],
        };
        let mut log = ScanLog::new(Vec::new(), 12.0).unwrap();
        log.write(7, &scan).unwrap();
        let text = String::from_utf8(log.finish().unwrap()).unwrap();
        let lines: Vec<&str> = text.lines().collect();
        assert_eq!(lines[0], HEADER);
        assert_eq!(lines.len(), 3);
        assert!(lines[1].starts_with("7,0,0.000,2.0000"));
        assert!(lines[1].ends_with(",1"));
        assert!(lines[2].ends_with(",0"));
    }
}
