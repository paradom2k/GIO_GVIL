"""GIO native dataset writer/validator.

Runtime input is deliberately small and explicit:
  * LiDAR: <root>/lidar/timestamps.txt + <root>/lidar/data/<name>, 22 bytes/point:
      x y z float32, intensity float32, ring uint16, rel_time float32
  * images: one file per frame plus a "<stamp> <absolute path>" manifest per camera
  * IMU: "<stamp> gx gy gz ax ay az" per line, SI units
  * GNSS: RINEX 3 rover/base/nav (RTKLIB handles the raw-receiver side offline)
"""
from __future__ import annotations

import json
from pathlib import Path
from typing import Iterable, Optional, Sequence

import numpy as np

LIDAR_DTYPE = np.dtype([
    ("x", "<f4"), ("y", "<f4"), ("z", "<f4"),
    ("intensity", "<f4"), ("ring", "<u2"), ("rel_time", "<f4"),
], align=False)
assert LIDAR_DTYPE.itemsize == 22


def ensure_dir(path: Path) -> Path:
    path.mkdir(parents=True, exist_ok=True)
    return path


def _float32(values, n: int) -> np.ndarray:
    if values is None:
        return np.zeros(n, dtype=np.float32)
    arr = np.asarray(values, dtype=np.float32).reshape(-1)
    if len(arr) < n:
        raise ValueError(f"expected {n} values, got {len(arr)}")
    return arr[:n]


def write_lidar_scan(path: Path, xyz, intensity=None, ring=None, rel_time=None) -> int:
    xyz = np.asarray(xyz, dtype=np.float32)
    if xyz.ndim != 2 or xyz.shape[1] != 3:
        raise ValueError(f"xyz must be Nx3, got {xyz.shape}")
    n = xyz.shape[0]
    arr = np.zeros(n, dtype=LIDAR_DTYPE)
    arr["x"] = xyz[:, 0]
    arr["y"] = xyz[:, 1]
    arr["z"] = xyz[:, 2]
    arr["intensity"] = _float32(intensity, n)
    arr["ring"] = 0 if ring is None else np.asarray(ring, dtype=np.uint16).reshape(-1)[:n]
    arr["rel_time"] = _float32(rel_time, n)
    ensure_dir(path.parent)
    arr.tofile(path)
    return n


def write_lidar_sequence(lidar_dir: Path, frames: Iterable, t0: float) -> int:
    """frames yield (stamp, xyz, intensity, ring, rel_time)."""
    data_dir = ensure_dir(lidar_dir / "data")
    rows = []
    count = 0
    for stamp, xyz, intensity, ring, rel_time in frames:
        name = f"{count:06d}.bin"
        write_lidar_scan(data_dir / name, xyz, intensity, ring, rel_time)
        rows.append(f"{float(stamp) - t0:.9f},{name}\n")
        count += 1
    (lidar_dir / "timestamps.txt").write_text("".join(rows), encoding="utf-8")
    return count


def write_pgm(path: Path, image: np.ndarray) -> None:
    image = np.asarray(image)
    if image.ndim == 3:
        image = image[:, :, 0]
    if image.dtype != np.uint8:
        image = np.clip(image, 0, 255).astype(np.uint8)
    h, w = image.shape
    ensure_dir(path.parent)
    with open(path, "wb") as f:
        f.write(f"P5\n{w} {h}\n255\n".encode("ascii"))
        f.write(np.ascontiguousarray(image).tobytes())


def write_png(path: Path, image: np.ndarray) -> None:
    import cv2
    ensure_dir(path.parent)
    if not cv2.imwrite(str(path), image):
        raise IOError(f"cannot write {path}")


def copy_image_sequence(image_dir: Path, manifest: Path, frames: Iterable) -> int:
    """frames yield (stamp, source image path); files are copied, not re-encoded."""
    import shutil
    ensure_dir(image_dir)
    rows = []
    count = 0
    for stamp, source in frames:
        source = Path(source)
        suffix = source.suffix.lower() or ".png"
        path = image_dir / f"{count:06d}{suffix}"
        shutil.copyfile(source, path)
        rows.append(f"{float(stamp):.9f} {path.resolve()}\n")
        count += 1
    manifest.write_text("".join(rows), encoding="utf-8")
    return count


def write_image_sequence(image_dir: Path, manifest: Path, frames: Iterable,
                         fmt: str = "pgm") -> int:
    """frames yield (stamp, grayscale ndarray). Manifest paths are absolute."""
    ensure_dir(image_dir)
    rows = []
    count = 0
    for stamp, image in frames:
        image = np.asarray(image)
        if image.ndim == 3:
            import cv2
            if image.shape[2] == 3:
                image = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
            elif image.shape[2] == 4:
                image = cv2.cvtColor(image, cv2.COLOR_BGRA2GRAY)
            else:
                image = image[:, :, 0]
        name = f"{count:06d}.{fmt}"
        path = image_dir / name
        if fmt == "pgm":
            write_pgm(path, image)
        else:
            write_png(path, image)
        rows.append(f"{float(stamp):.9f} {path.resolve()}\n")
        count += 1
    manifest.write_text("".join(rows), encoding="utf-8")
    return count


def write_imu(path: Path, samples: Iterable) -> int:
    """samples yield (stamp, gx, gy, gz, ax, ay, az), SI units."""
    ensure_dir(path.parent)
    rows = []
    count = 0
    for stamp, gx, gy, gz, ax, ay, az in samples:
        rows.append(f"{float(stamp):.9f} {gx:.10g} {gy:.10g} {gz:.10g} "
                    f"{ax:.10g} {ay:.10g} {az:.10g}\n")
        count += 1
    path.write_text("".join(rows), encoding="utf-8")
    return count


def read_timestamps(path: Path) -> list[tuple[float, str]]:
    rows = []
    for line in path.read_text(encoding="utf-8", errors="replace").splitlines():
        text = line.strip()
        if not text or text.startswith("#"):
            continue
        if "," in text:
            stamp, name = text.split(",", 1)
        else:
            parts = text.split(None, 1)
            if len(parts) != 2:
                continue
            stamp, name = parts
        rows.append((float(stamp), name.strip()))
    return rows


def validate_dataset(root: Path, expect_scans: Optional[int] = None,
                     expect_images: Optional[int] = None,
                     expect_imu: Optional[int] = None) -> dict:
    root = Path(root)
    report = {"root": str(root.resolve()), "ok": True, "errors": [], "warnings": []}
    stamps_path = root / "lidar" / "timestamps.txt"
    if not stamps_path.exists():
        report["errors"].append("missing lidar/timestamps.txt")
    else:
        rows = read_timestamps(stamps_path)
        stamps = [r[0] for r in rows]
        if not rows:
            report["errors"].append("empty lidar/timestamps.txt")
        elif any(stamps[i + 1] <= stamps[i] for i in range(len(stamps) - 1)):
            report["errors"].append("lidar timestamps are not strictly increasing")
        for _, name in rows:
            p = root / "lidar" / "data" / name
            if not p.exists():
                report["errors"].append(f"missing scan {p}")
                break
            if p.stat().st_size % LIDAR_DTYPE.itemsize != 0:
                report["errors"].append(f"{p} size is not a multiple of 22")
                break
        report["scans"] = len(rows)
        if expect_scans is not None and len(rows) != expect_scans:
            report["warnings"].append(f"scans {len(rows)} != expected {expect_scans}")
    image_counts = {}
    for cam in ("cam0", "cam1"):
        manifest = root / "images" / f"{cam}_manifest.txt"
        if not manifest.exists():
            continue
        rows = []
        for line in manifest.read_text(encoding="utf-8", errors="replace").splitlines():
            parts = line.strip().split(None, 1)
            if len(parts) != 2:
                continue
            rows.append((float(parts[0]), parts[1]))
        image_counts[cam] = len(rows)
        if any(rows[i + 1][0] <= rows[i][0] for i in range(len(rows) - 1)):
            report["errors"].append(f"{cam} timestamps are not strictly increasing")
        if rows and not Path(rows[0][1]).exists():
            report["errors"].append(f"missing image {rows[0][1]}")
    if image_counts:
        report["images"] = image_counts
    if expect_images is not None:
        for cam, n in image_counts.items():
            if n != expect_images:
                report["warnings"].append(f"{cam} images {n} != expected {expect_images}")
    imu_path = root / "imu" / "imu.txt"
    if imu_path.exists():
        lines = [l for l in imu_path.read_text(encoding="utf-8", errors="replace").splitlines()
                 if l.strip() and not l.lstrip().startswith("#")]
        report["imu_samples"] = len(lines)
        stamps = []
        for line in lines:
            try:
                stamps.append(float(line.split()[0]))
            except (ValueError, IndexError):
                report["errors"].append("malformed IMU line")
                break
        if any(stamps[i + 1] <= stamps[i] for i in range(len(stamps) - 1)):
            report["errors"].append("IMU timestamps are not strictly increasing")
        if expect_imu is not None and len(lines) != expect_imu:
            report["warnings"].append(f"IMU samples {len(lines)} != expected {expect_imu}")
    report["ok"] = not report["errors"]
    return report


def write_metadata(root: Path, **fields) -> None:
    payload = {"format": "gio-native-v1", **fields}
    (root / "metadata.json").write_text(json.dumps(payload, indent=2) + "\n", encoding="utf-8")


def write_gio_config(root: Path, lidar_dir: Path, imu_file=None,
                     mode: str = "lidar-inertial", name: str = "converted dataset",
                     r_bl: Sequence[float] = (1, 0, 0, 0, 1, 0, 0, 0, 1),
                     t_bl: Sequence[float] = (0, 0, 0), imu_frequency: float = 200.0,
                     cloud_dir: str = "") -> Path:
    lines = [
        f"name = {name}",
        f"mode = {mode}",
        f"lidar_dir = {lidar_dir.resolve().as_posix()}",
        "lidar_min_range = 1.0",
        "lidar_max_range = 120.0",
        "lidar_scan_voxel = 0.4",
        "lidar_map_voxel = 0.5",
        "lidar_max_iterations = 6",
        "lidar_huber = 0.2",
        "lidar_window_points = 60",
        "lidar_window_point_sigma = 0.10",
        "lidar_window = 45",
        "lidar_window_marginalize = on",
        "lidar_window_persistent = on",
        "lidar_window_output = window",
        "lidar_window_solve_interval = 10",
        "lidar_window_fix_biases = on",
        "lidar_window_prior_trans = 0.05",
        "lidar_window_prior_rot_deg = 0.5",
        ("imu = none" if imu_file is None else f"imu = {Path(imu_file).resolve().as_posix()}"),
        f"imu_frequency = {imu_frequency:g}",
        "imu_gyro_unit = rad/s",
        "imu_accel_unit = m/s^2",
        "imu_noise_gyro = 5.0e-4",
        "imu_noise_acc = 9.0e-3",
        "imu_gyro_walk = 1.9393e-5",
        "imu_acc_walk = 3.0e-3",
        "r_bl = " + " ".join(f"{v:.12g}" for v in r_bl),
        "t_bl = " + " ".join(f"{v:.12g}" for v in t_bl),
        "start_frame = 0",
        "duration = 0",
        "debug_every = 10",
        f"cloud_dir = {cloud_dir}",
    ]
    path = root / "gio_lidar_inertial.conf"
    path.write_text("\n".join(lines) + "\n", encoding="utf-8")
    return path
