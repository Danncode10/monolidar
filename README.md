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

## Requirements

| | Minimum | Recommended |
|---|---|---|
| OS | macOS 13.4+ (Apple Silicon or Intel), Windows 10/11 64-bit, Linux 64-bit (x86_64 or ARM64, glibc) | |
| RAM free | 1 GB for `live` (`--size 196` peaks at ~0.8 GB) | 3 GB for videos at the default `--size 308` (~2.3 GB peak) |
| CPU | Any 64-bit CPU (x86_64 or ARM64) | 4+ cores; an Apple M1 gives ~5-6 depth updates/s live |
| Disk | ~100 MB for the model, ~1 GB for the Rust build | |
| Camera (live) | Any webcam ffmpeg can open (built-in, USB, iPhone via Continuity Camera) | |
| Software | Rust 1.92+, `ffmpeg` + `ffprobe` on your PATH, Python 3 (model download) | `numpy` + `matplotlib` for the plotting scripts |

Not supported: 32-bit systems (ONNX Runtime ships no 32-bit ARM/Linux build), macOS before 13.4.

Install the tools:

```sh
# macOS
brew install rust ffmpeg            # or rustup from https://rustup.rs
# Debian / Ubuntu / Raspberry Pi OS
sudo apt install ffmpeg python3 build-essential && curl https://sh.rustup.rs -sSf | sh
# Windows: install Rust from https://rustup.rs and ffmpeg from https://ffmpeg.org (add it to PATH)
```

## Quick start

```sh
git clone https://github.com/Danncode10/monolidar && cd monolidar
python3 scripts/fetch_model.py                     # Depth Anything V2 Small, ~99 MB
cargo build --release                              # first build: a few minutes
./target/release/monolidar live                    # webcam, real time
./target/release/monolidar street.mp4              # -> out/street_depth.mp4
./target/release/monolidar photo.jpg               # -> out/photo_depth.png
```

Run it from the repo folder (the model path `models/...` is relative), or pass `-m <path>`.

## Live camera

```sh
./target/release/monolidar live
```

Opens your webcam in a window and keeps updating:

- **Top left:** the camera with a crosshair and the distance to whatever it points at.
- **Top right:** the depth map (bright = close) with the scan line.
- **Bottom:** the bird's-eye LiDAR view, plus the nearest obstacle and its side.

Depth runs on its own thread on the newest frame, so the camera stays smooth while depth
updates about 5-6 times a second on an M1 MacBook Air with 8 GB.

### Getting real distances (calibration)

Depth from one camera has no unit, so the readout starts as `REL` (relative). To get metres:

1. Put something at a known distance from the camera, e.g. a box exactly 1 m away.
2. Aim the crosshair at it and press **C**.
3. Distances now show as `~1.45 M` or `~60 CM`. If your object was 2 m away, start with
   `--calib-m 2` instead.

Expect roughly 10-30% error, and some drift when the scene changes a lot. Press C again to
re-calibrate.

### Keys

| Key | Does |
|---|---|
| C | Calibrate to metres using what the crosshair points at |
| Up / Down | Move the scan line up or down |
| S | Save a screenshot to `out/live_<n>.png` |
| Q / Esc | Quit |

### Live options

```
monolidar live [OPTIONS]

    --camera <ID>       camera index on macOS/Linux (0 = built-in), camera name on Windows
    --size <N>          model input short side (default 196; 140 = faster, 252 = sharper)
    --calib-m <M>       distance in metres of what you aim at when pressing C (default 1)
    --fov <DEG>         camera horizontal field of view (default 70)
    --threads <N>       ONNX Runtime threads, 0 = auto
    --snapshot <SECS>   save out/live_snapshot.png after SECS seconds and quit
-m, --model <PATH>      ONNX model file
```

List your cameras (macOS): `ffmpeg -f avfoundation -list_devices true -i ""`. On Linux they
are `/dev/video0`, `/dev/video1`, ... (`--camera 1` = `/dev/video1`).

On macOS the first run asks for camera access for your terminal app. If the window says no
video arrived, allow it in System Settings > Privacy & Security > Camera and run again.

## Raspberry Pi

Yes, with limits. It runs on **64-bit Raspberry Pi OS** (Bookworm or newer) on a **Pi 4 or
Pi 5**. ONNX Runtime publishes a ready-made 64-bit ARM Linux build, so nothing has to be
compiled by hand besides monolidar itself. This has not been tested on a real Pi yet; the
numbers below are estimates.

| | Pi 5 (4-8 GB) | Pi 4 (4-8 GB) | Pi 3, Zero 2, 32-bit OS |
|---|---|---|---|
| Works? | Yes | Yes, slowly | No (too slow / no 32-bit ONNX Runtime) |
| Live depth rate, `--size 140` (estimate) | ~2-4 updates/s | ~1 update/s | |
| Live depth rate, `--size 196` (estimate) | ~1-2 updates/s | ~0.5 updates/s | |

Setup on the Pi:

```sh
sudo apt update && sudo apt install -y ffmpeg python3 build-essential git
curl https://sh.rustup.rs -sSf | sh && source ~/.cargo/env
git clone https://github.com/Danncode10/monolidar && cd monolidar
python3 scripts/fetch_model.py
cargo build --release          # slow on a Pi (expect 15-40 min); a 2 GB Pi needs swap
./target/release/monolidar live --size 140
```

Notes:

- **The live window needs the Pi desktop** (Wayland or X11, both supported). On a headless
  Pi, process recorded video instead: `monolidar clip.mp4 --size 140`.
- **USB webcams** work directly (they are `/dev/video0`).
- **The Pi Camera Module** (ribbon cable) uses libcamera, which ffmpeg can't open directly.
  Run monolidar through the libcamera compatibility layer:
  `sudo apt install libcamera-v4l2` then `libcamerify ./target/release/monolidar live --size 140`.
- Cooling helps: a Pi 5 slows down when it gets hot under constant load.

For more speed on small hardware, an NVIDIA Jetson runs the same model on its GPU (ONNX
Runtime has a CUDA build for 64-bit ARM), but monolidar doesn't switch to the GPU yet.

## All options (files)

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

## Memory and speed

Measured on an Apple M1 MacBook Air (8 GB), CPU only, Depth Anything V2 Small:

| `--size` | 140 | 196 | 252 | 308 | 364 | 420 | 518 |
|---|---|---|---|---|---|---|---|
| Peak RAM | 0.43 GB | 0.8 GB | | 2.0 GB | 3.1 GB | 4.6 GB | 8.5 GB |
| Model time per frame | | ~100 ms | ~180 ms | ~340 ms | | | |

`live` defaults to 196; files default to 308, which looks close to the model's native 518.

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
