# monolidar

**Virtual LiDAR from a single camera, in Rust.**

A normal camera has no idea how far anything is. monolidar runs a monocular depth network
(Depth Anything V2) on every frame of an ordinary video, then turns the depth into what a
robot would get from a planar LiDAR: a range scan, a bird's-eye view, the nearest obstacle,
and a colored 3D point cloud. No stereo rig, no laser.

<p align="center"><img src="docs/demo.gif" width="240" alt="Camera, depth, range profile and bird's-eye view of a hall filmed on a phone"></p>

A handheld iPhone clip of a hall. Top to bottom: the camera with the scan line, inferno
depth (bright = close), the range profile (taller = closer), and the bird's-eye view with
free space and returns. Made with:

```sh
monolidar IMG_2366.MOV --width 540 --every 2 --scan-row 0.45 --scan-csv out/scans.csv --cloud out/cloud.ply
```

## How it works

```
video ──ffmpeg──▶ RGB frame ──resize to x14 + ImageNet norm──▶ Depth Anything V2 (ONNX Runtime)
   ──▶ relative inverse depth ──bilinear upsample + min-max (smoothed over time)──▶ 0..1 depth
   ──▶ ground line fit (per-row median) ──▶ planar scan of one band, ground removed
   ──▶ range profile · bird's-eye view · nearest obstacle · CSV · PLY point cloud
```

| Step | Module |
|---|---|
| Read and write video through `ffmpeg` pipes | `video.rs` |
| Resize to a multiple of the 14 px ViT patch, ImageNet normalization | `preprocess.rs`, `resize.rs` |
| Run the model with ONNX Runtime | `model.rs`, `estimator.rs` |
| Min-max normalization, temporal smoothing, inferno colormap | `depth.rs`, `smooth.rs`, `colormap.rs` |
| Pinhole camera from a field of view | `camera.rs` |
| Ground estimate and the virtual LiDAR scan | `ground.rs`, `lidar.rs` |
| Bird's-eye view, scan overlay, range profile | `bev.rs`, `overlay.rs`, `draw.rs` |
| Nearest obstacle, CSV scan log, PLY point cloud | `obstacle.rs`, `scanlog.rs`, `cloud.rs` |

**One honest note:** the depth is *relative*. You know what is closer and what is farther,
not the distance in metres. Ranges are in "units" where the closest thing is about 1. For
metric distances you'd need camera calibration or a metric depth model.

## Quick start

Needs Rust (stable), `ffmpeg` on your PATH, and Python 3 for the model download.

```sh
python3 scripts/fetch_model.py                     # Depth Anything V2 Small, ~99 MB
cargo build --release
./target/release/monolidar street.mp4              # -> out/street_depth.mp4
./target/release/monolidar photo.jpg               # -> out/photo_depth.png
```

## Live camera

```sh
monolidar live
```

Opens your webcam in a window: the camera with a crosshair and the distance to whatever it
points at, the depth map, and the bird's-eye LiDAR view, all updating live. Depth runs on its
own thread on the newest frame, so the picture stays smooth while depth updates about 5-6
times a second on an 8 GB MacBook Air (`--size 196`).

| Key | Does |
|---|---|
| C | Calibrate: aim the crosshair at something exactly 1 m away (or `--calib-m`), press C. Distances then show in approximate metres. |
| Up / Down | Move the scan line |
| S | Save a screenshot to `out/` |
| Q / Esc | Quit |

On macOS the first run asks for camera access for your terminal. Other cameras:
`--camera 1` (an iPhone via Continuity Camera shows up as one).

### Options

```
-o, --output <PATH>     output file (default: out/<name>_depth.<ext>)
    --size <N>          model input short side (default 308; 518 = full quality, ~8.5 GB RAM)
    --palette <NAME>    inferno | gray
    --crop <X,Y,W,H>    only use part of the input
    --width <N>         shrink frames to this width first (phone video: try 540)
    --max-frames <N>    video: stop after N frames
    --every <N>         video: use every Nth frame
    --smooth <A>        video: depth range smoothing (1 = off)
    --no-lidar          depth only
    --scan-row <F>      scan height, fraction of the image (default 0.74)
    --beams <N>         beams per sweep (default 181)
    --fov <DEG>         horizontal field of view (default 80)
    --max-range <U>     far limit, relative units (default 12)
    --scan-csv <PATH>   every scan as CSV, one row per beam
    --cloud <PATH>      colored point cloud (.ply) of the first frame
```

## Point cloud and scans

```sh
monolidar street.mp4 --scan-csv out/scans.csv --cloud out/cloud.ply
python3 scripts/view_cloud.py out/cloud.ply -o out/cloud.png
python3 scripts/plot_scans.py out/scans.csv -o out/scans.png --frame 30
```

![Point cloud from one frame](docs/cloud.png)

![Polar scan and range over time](docs/scans.png)

On the left, one sweep: the stage front is the bright curve ahead, the side walls are
behind it. On the right, every sweep of the clip stacked in time; the bright blobs are
things the camera passed close to (a pew at the start, the right side near the end).

## Choosing the scan row

The scan is one horizontal band of the image, like a planar LiDAR mounted at one height.
Put it where obstacles are and the floor isn't: a little below the horizon.

| Footage | `--scan-row` |
|---|---|
| Dashcam, camera level with the road (default) | 0.74 |
| Handheld phone, portrait, indoors | 0.45 |

Phone videos are read upright automatically (the rotation tag is respected).

## Memory

Measured peak memory for one frame with Depth Anything V2 Small on CPU:

| `--size` | 308 | 364 | 420 | 518 |
|---|---|---|---|---|
| Peak RAM | 2.0 GB | 3.1 GB | 4.6 GB | 8.5 GB |

The default of 308 runs on an 8 GB laptop; depth is visually close to 518.

## Development

```sh
./verify.sh    # cargo fmt --check, clippy -D warnings, all tests
```

Tests don't need the model: the pipeline takes any `DepthSource`, and tests use synthetic
road scenes. CI runs the same script on every push.

## Credits

- [Depth Anything V2](https://github.com/DepthAnything/Depth-Anything-V2) (Small, Apache-2.0),
  ONNX export by [onnx-community](https://huggingface.co/onnx-community/depth-anything-v2-small).
- [ONNX Runtime](https://onnxruntime.ai/) through the [`ort`](https://crates.io/crates/ort) crate.
