# Changelog

## Unreleased

- `monolidar live`: webcam window with live depth, LiDAR view and crosshair distance;
  press C to calibrate to metres from one known distance.
- Phone videos recorded in portrait are read upright (the rotation tag is respected).
- `--width` shrinks large frames before processing.
- Demo media now comes from our own phone clip.

## 0.1.0 (2026-12-05)

First release.

- Monocular depth for images and videos with Depth Anything V2 Small through ONNX Runtime.
- Inferno and gray depth colormaps, min-max normalization smoothed over time for video.
- Virtual LiDAR: a planar scan of one image band with the ground removed, a range profile,
  and a bird's-eye view that zooms to the nearest returns.
- Nearest obstacle with side and bearing after every run.
- Exports: scans as CSV (`--scan-csv`) and a colored point cloud as PLY (`--cloud`).
- Python helpers: resumable model download, point cloud viewer, scan plotter.
- Defaults sized for an 8 GB laptop (`--size 308`, ~2 GB peak per frame).
