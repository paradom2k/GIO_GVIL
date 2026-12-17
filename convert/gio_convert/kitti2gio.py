"""KITTI raw/odometry -> GIO native dataset.

Supported layout (KITTI raw, synchronised drive):
  <drive>/velodyne_points/data/*.bin + timestamps.txt
  <drive>/image_02/data/*.png + timestamps.txt
  <drive>/image_03/data/*.png + timestamps.txt
  <drive>/oxts/data/*.txt + timestamps.txt

The converter writes the same native layout as bag2gio: 22-byte LiDAR records,
absolute-path image manifests, SI IMU text, and a lidar-inertial GIO config.
KITTI odometry directories with `velodyne/`, `image_2/`, `image_3/` and
`times.txt` are also accepted.
"""
from __future__ import annotations

import argparse
import json
import shutil
import sys
from datetime import datetime, timezone
from pathlib import Path
from typing import Optional

import numpy as np

from .native import (copy_image_sequence, ensure_dir, write_gio_config,
                     write_imu, write_lidar_sequence, write_metadata)


def parse_time(text: str) -> float:
    """KITTI timestamp with nanosecond fraction, as UTC seconds."""
    text = text.strip()
    if not text:
        raise ValueError("empty timestamp")
    if " " not in text:
        return float(text)
    date, clock = text.split(" ", 1)
    if "." in clock:
        whole, frac = clock.split(".", 1)
    else:
        whole, frac = clock, "0"
    dt = datetime.strptime(f"{date} {whole}", "%Y-%m-%d %H:%M:%S")
    return dt.replace(tzinfo=timezone.utc).timestamp() + float("0." + frac)


def _read_times(path: Path) -> list[float]:
    if not path.exists():
        return []
    return [parse_time(line) for line in path.read_text().splitlines() if line.strip()]


def _find_camera_dir(drive: Path, camera: str) -> Optional[Path]:
    for name in (f"image_{camera}", f"image_{int(camera)}", f"image_{camera.zfill(1)}"):
        p = drive / name
        if p.exists():
            return p
    return None


def _lidar_files(drive: Path) -> tuple[list[Path], Optional[Path]]:
    for sub in ("velodyne_points/data", "velodyne"):
        d = drive / sub
        if d.exists():
            files = sorted(d.glob("*.bin"))
            if files:
                return files, drive / ("velodyne_points/timestamps.txt" if "points" in sub else "times.txt")
    return [], None


def _image_files(drive: Path, camera: str) -> tuple[list[Path], Optional[Path]]:
    d = _find_camera_dir(drive, camera)
    if d is None:
        return [], None
    files = sorted(p for p in (d / "data").glob("*") if p.suffix.lower() in (".png", ".jpg", ".jpeg"))
    if not files:
        files = sorted(p for p in d.glob("*") if p.suffix.lower() in (".png", ".jpg", ".jpeg"))
    ts = d / "timestamps.txt"
    if not ts.exists():
        ts = drive / "times.txt"
    return files, ts


def _read_kitti_imu(path: Path) -> Optional[tuple[float, float, float, float, float, float, float]]:
    text = path.read_text().strip()
    if not text:
        return None
    values = [float(v) for v in text.split()]
    if len(values) < 20:
        return None
    # KITTI OXTS: 11..13 acceleration (m/s^2), 17..19 angular rate (rad/s).
    return (values[11], values[12], values[13], values[17], values[18], values[19])


def convert(args: argparse.Namespace) -> dict:
    drive = Path(args.drive)
    if not drive.exists():
        raise SystemExit(f"drive not found: {drive}")
    out = Path(args.out)
    ensure_dir(out)

    lidar_files, lidar_ts = _lidar_files(drive)
    if not lidar_files:
        raise SystemExit(f"no KITTI .bin scans under {drive}")
    lidar_times = _read_times(lidar_ts) if lidar_ts else []
    if len(lidar_times) < len(lidar_files):
        raise SystemExit(f"LiDAR timestamps mismatch: {len(lidar_times)} times, {len(lidar_files)} files")
    t0 = lidar_times[0]

    scans = []
    for i, path in enumerate(lidar_files):
        if args.max_scans and len(scans) >= args.max_scans:
            break
        arr = np.fromfile(path, dtype="<f4")
        if arr.size % 4:
            raise SystemExit(f"{path}: size {arr.size} is not a multiple of 4 floats")
        arr = arr.reshape(-1, 4)
        xyz = arr[:, :3]
        intensity = arr[:, 3]
        valid = np.isfinite(xyz).all(axis=1)
        scans.append((lidar_times[i] - t0, xyz[valid], intensity[valid],
                      np.zeros(valid.sum(), dtype=np.uint16),
                      np.zeros(valid.sum(), dtype=np.float32)))

    images = {"cam0": [], "cam1": []}
    for cam, key, option in (("0", "cam0", args.left_camera), ("1", "cam1", args.right_camera)):
        files, ts_path = _image_files(drive, option)
        times = _read_times(ts_path) if ts_path else []
        if len(times) < len(files):
            print(f"warning: {key} timestamps mismatch: {len(times)} times, {len(files)} files",
                  file=sys.stderr)
        for i, p in enumerate(files):
            if args.max_images and len(images[key]) >= args.max_images:
                break
            stamp = times[i] - t0 if i < len(times) else float(i)
            images[key].append((stamp, p))

    imu_rows = []
    imu_dir = drive / "oxts" / "data"
    oxts_times = _read_times(drive / "oxts" / "timestamps.txt")
    if imu_dir.exists():
        files = sorted(imu_dir.glob("*.txt"))
        for i, p in enumerate(files):
            if args.max_imu and len(imu_rows) >= args.max_imu:
                break
            values = _read_kitti_imu(p)
            if values is None:
                continue
            stamp = oxts_times[i] - t0 if i < len(oxts_times) else float(i) * 0.1
            ax, ay, az, wx, wy, wz = values
            imu_rows.append((stamp, wx, wy, wz, ax, ay, az))

    lidar_dir = out / "lidar"
    n_scans = write_lidar_sequence(lidar_dir, scans, t0=0.0)
    n_left = copy_image_sequence(out / "images" / "cam0",
                                 out / "images" / "cam0_manifest.txt",
                                 [(s, p) for s, p in images["cam0"]])
    n_right = copy_image_sequence(out / "images" / "cam1",
                                  out / "images" / "cam1_manifest.txt",
                                  [(s, p) for s, p in images["cam1"]])
    n_imu = write_imu(out / "imu" / "imu.txt", imu_rows)
    conf = write_gio_config(out, lidar_dir, out / "imu" / "imu.txt",
                            mode=args.mode, imu_frequency=args.imu_frequency,
                            name=f"converted {drive.name}")
    metadata = {
        "source": str(drive.resolve()),
        "source_format": "kitti",
        "lidar": {"files": len(lidar_files), "converted": n_scans},
        "images": {"cam0": n_left, "cam1": n_right},
        "imu_samples": n_imu,
        "duration_s": max([s[0] for s in scans] + [x[0] for x in images["cam0"]] + [x[0] for x in imu_rows]),
        "config": str(conf.resolve()),
    }
    write_metadata(out, **metadata)
    return metadata


def main(argv=None) -> int:
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--drive", required=True)
    p.add_argument("--out", required=True)
    p.add_argument("--left-camera", default="02")
    p.add_argument("--right-camera", default="03")
    p.add_argument("--max-scans", type=int, default=0)
    p.add_argument("--max-images", type=int, default=0)
    p.add_argument("--max-imu", type=int, default=0)
    p.add_argument("--imu-frequency", type=float, default=10.0)
    p.add_argument("--mode", default="lidar-inertial")
    args = p.parse_args(argv)
    result = convert(args)
    print(json.dumps(result, indent=2))
    return 0


if __name__ == "__main__":
    sys.exit(main())
