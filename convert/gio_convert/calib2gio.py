"""Normalize calibration files to a small JSON sidecar for GIO configs.

This is a converter, not an estimator.  It reads the formats already present in
the reference projects:
  * NTU VIRAL / OpenVINS camera YAML (`%YAML:1.0`, `!!opencv-matrix`)
  * KITTI raw `calib_*.txt`
No calibration is solved here.
"""
from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path
from typing import Any

import numpy as np


def _matrix(node) -> list[list[float]]:
    mat = node.mat()
    if mat is None:
        return []
    return np.asarray(mat, dtype=float).tolist()


def read_opencv_yaml(path: Path) -> dict[str, Any]:
    import cv2
    fs = cv2.FileStorage(str(path), cv2.FILE_STORAGE_READ)
    if not fs.isOpened():
        raise ValueError(f"cannot open {path}")
    out: dict[str, Any] = {"source": str(path.resolve())}
    for key in ("dataset_name", "image_topic", "pointcloud_topic"):
        node = fs.getNode(key)
        if not node.empty() and node.isString():
            out[key] = node.string()
    for key in ("camera_model", "model_type", "camera_name"):
        node = fs.getNode(key)
        if not node.empty() and node.isString():
            out[key] = node.string()
    for key in ("image_width", "image_height", "t_shift"):
        node = fs.getNode(key)
        if not node.empty() and node.isReal():
            out[key] = float(node.real())
    for key in ("T_Body_Cam", "T_Body_Lidar", "T_Body_Imu"):
        node = fs.getNode(key)
        if not node.empty():
            out[key] = _matrix(node)
    for group in ("projection_parameters", "distortion_parameters"):
        node = fs.getNode(group)
        if node.empty():
            continue
        values = {}
        for child in ("fx", "fy", "cx", "cy", "k1", "k2", "p1", "p2", "k3"):
            n = node.getNode(child)
            if not n.empty() and n.isReal():
                values[child] = float(n.real())
        if values:
            out[group] = values
    fs.release()
    return out


def read_kitti_calib(path: Path) -> dict[str, Any]:
    out: dict[str, Any] = {"source": str(path.resolve()), "entries": {}}
    for line in path.read_text(encoding="utf-8", errors="replace").splitlines():
        text = line.strip()
        if not text or text.startswith("#") or ":" not in text:
            continue
        key, value = text.split(":", 1)
        values = [float(v) for v in value.split()]
        out["entries"][key.strip()] = values
    return out


def convert(args: argparse.Namespace) -> dict[str, Any]:
    files = [Path(p) for p in args.input]
    result: dict[str, Any] = {"files": []}
    for path in files:
        if path.suffix.lower() in (".yaml", ".yml"):
            entry = read_opencv_yaml(path)
        else:
            entry = read_kitti_calib(path)
        result["files"].append(entry)
    out = Path(args.out)
    out.parent.mkdir(parents=True, exist_ok=True)
    out.write_text(json.dumps(result, indent=2) + "\n", encoding="utf-8")
    return result


def main(argv=None) -> int:
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--input", nargs="+", required=True)
    p.add_argument("--out", required=True)
    args = p.parse_args(argv)
    print(json.dumps(convert(args), indent=2))
    return 0


if __name__ == "__main__":
    sys.exit(main())
