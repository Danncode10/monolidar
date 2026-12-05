#!/usr/bin/env python3
"""Download the Depth Anything V2 Small ONNX model (Apache-2.0, ~99 MB) into models/.

Standard library only. Resumes a partial download and checks the final size.

    python3 scripts/fetch_model.py
"""

from __future__ import annotations

import sys
import urllib.request
from pathlib import Path

URL = (
    "https://huggingface.co/onnx-community/depth-anything-v2-small"
    "/resolve/main/onnx/model.onnx"
)
EXPECTED_BYTES = 99_060_839
DEST = Path(__file__).resolve().parent.parent / "models" / "depth_anything_v2_small.onnx"
CHUNK = 1 << 20


def progress(done: int, total: int) -> None:
    pct = 100 * done / total if total else 0
    bar = "#" * int(pct / 4)
    sys.stderr.write(f"\r[{bar:<25}] {pct:5.1f}%  {done / 1e6:6.1f} MB")
    sys.stderr.flush()


def download(url: str, dest: Path, expected: int) -> None:
    dest.parent.mkdir(parents=True, exist_ok=True)
    have = dest.stat().st_size if dest.exists() else 0
    if have == expected:
        print(f"already downloaded: {dest}")
        return
    if have > expected:
        dest.unlink()
        have = 0
    request = urllib.request.Request(url, headers={"User-Agent": "monolidar-fetch"})
    if have:
        request.add_header("Range", f"bytes={have}-")
    with urllib.request.urlopen(request, timeout=60) as response:
        resumed = response.status == 206
        mode = "ab" if resumed else "wb"
        done = have if resumed else 0
        with dest.open(mode) as out:
            while chunk := response.read(CHUNK):
                out.write(chunk)
                done += len(chunk)
                progress(done, expected)
    sys.stderr.write("\n")
    size = dest.stat().st_size
    if size != expected:
        raise SystemExit(f"download incomplete: {size} of {expected} bytes. Run again to resume.")
    print(f"saved {dest}")


if __name__ == "__main__":
    try:
        download(URL, DEST, EXPECTED_BYTES)
    except OSError as err:
        raise SystemExit(f"download failed: {err}. Check your connection and run again.")
