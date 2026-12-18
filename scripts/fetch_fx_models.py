#!/usr/bin/env python3
"""
Fetch, SHA-256 verify, and deterministically gzip-compress Studio FX AI matting
models into app/dvbt_cam_rs/assets/fx_models/ for offline bundling.

Bundled Third-Party Models & Runtimes:
  - Google MediaPipe Tasks Vision & Selfie Multiclass TFLite model:
      Apache License 2.0 (https://github.com/google-ai-edge/mediapipe)
"""

import gzip
import hashlib
import pathlib
import sys
import time
import urllib.request

ROOT = pathlib.Path(__file__).resolve().parent.parent
OUT_DIR = ROOT / "app" / "dvbt_cam_rs" / "assets" / "fx_models"

DIRECT_FILES = [
    (
        "vision_bundle.cjs",
        "https://cdn.jsdelivr.net/npm/@mediapipe/tasks-vision@0.10.14/vision_bundle.cjs",
        "52b84244bb64fd460faf89e0fa24711bafd32cfd26e830e574d0fc67bdad7ab7",
    ),
    (
        "vision_wasm_internal.js",
        "https://cdn.jsdelivr.net/npm/@mediapipe/tasks-vision@0.10.14/wasm/vision_wasm_internal.js",
        "9440cf0cc0cea21800e31581ec32aeedcc5fbf9df4509796bbc7d3f99e52ab9c",
    ),
    (
        "vision_wasm_internal.wasm",
        "https://cdn.jsdelivr.net/npm/@mediapipe/tasks-vision@0.10.14/wasm/vision_wasm_internal.wasm",
        "f82a8e6c05e08a44cc9f9e7ec5f845935bcbb1b1500ebe8c2f4812fb4e2917dc",
    ),
    (
        "selfie_multiclass_256x256.tflite",
        "https://storage.googleapis.com/mediapipe-models/image_segmenter/selfie_multiclass_256x256/float32/latest/selfie_multiclass_256x256.tflite",
        "c6748b1253a99067ef71f7e26ca71096cd449baefa8f101900ea23016507e0e0",
    ),
]


def fetch_bytes(url: str) -> bytes:
    last_err = None
    for attempt in range(1, 4):
        try:
            req = urllib.request.Request(url, headers={"User-Agent": "tezuka-dvbt-cam-builder/1.0"})
            with urllib.request.urlopen(req, timeout=60) as resp:
                return resp.read()
        except Exception as e:
            last_err = e
            print(f"  retry {attempt}/3 failed for {url}: {e}", file=sys.stderr)
            time.sleep(attempt * 2)
    raise RuntimeError(f"Failed downloading {url}: {last_err}")


def is_cached(name: str, expected_sha: str) -> bool:
    gz_path = OUT_DIR / f"{name}.gz"
    sha_path = OUT_DIR / f"{name}.sha256"
    return gz_path.is_file() and sha_path.is_file() and sha_path.read_text().strip() == expected_sha


def write_gz(name: str, data: bytes, expected_sha: str) -> None:
    actual = hashlib.sha256(data).hexdigest()
    if actual != expected_sha:
        raise RuntimeError(f"SHA-256 mismatch for {name}: got {actual}, expected {expected_sha}")
    gz_bytes = gzip.compress(data, compresslevel=9, mtime=0)
    tmp = OUT_DIR / f"{name}.gz.tmp"
    tmp.write_bytes(gz_bytes)
    tmp.replace(OUT_DIR / f"{name}.gz")
    (OUT_DIR / f"{name}.sha256").write_text(expected_sha + "\n")
    print(f"  [ok] {name}.gz ({len(data) / 1048576:.2f} MB -> {len(gz_bytes) / 1048576:.2f} MB gz)")


def main() -> int:
    OUT_DIR.mkdir(parents=True, exist_ok=True)
    # Remove any legacy/retired cached assets (e.g. RVM/TFJS)
    wanted = {f"{name}.gz" for name, _, _ in DIRECT_FILES} | {f"{name}.sha256" for name, _, _ in DIRECT_FILES}
    for p in OUT_DIR.iterdir():
        if p.is_file() and p.name not in wanted:
            p.unlink(missing_ok=True)

    for name, url, sha in DIRECT_FILES:
        if is_cached(name, sha):
            sz = (OUT_DIR / f"{name}.gz").stat().st_size
            print(f"  [cached] {name}.gz ({sz / 1048576:.2f} MB)")
            continue
        print(f"  [fetch] {name} ...")
        raw = fetch_bytes(url)
        write_gz(name, raw, sha)

    total = sum(p.stat().st_size for p in OUT_DIR.glob("*.gz"))
    print(f"FX model bundle ready in {OUT_DIR} ({total / 1048576:.2f} MB total gzipped)")
    return 0


if __name__ == "__main__":
    sys.exit(main())
