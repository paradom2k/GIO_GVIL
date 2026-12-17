"""ROS1/ROS2/MCAP bag -> GIO native dataset.

Uses the Python `rosbags` package, not ROS.  The bag is streamed; only the
selected connections are deserialized.

Example (NTU VIRAL eee_03):
  python -m gio_convert.bag2gio \
    --bag <dataset-root>/eee_03/eee_03.bag \
    --out convert/output/ntu_eee_03 \
    --lidar-topic /os1_cloud_node1/points \
    --left-topic /left/image_raw --right-topic /right/image_raw \
    --imu-topic /imu/imu --duration 20
"""
from __future__ import annotations

import argparse
import json
import sys
import time
from pathlib import Path
from typing import Optional

import cv2
import numpy as np

from .native import (ensure_dir, write_gio_config, write_image_sequence,
                     write_imu, write_lidar_sequence, write_metadata)
from .pointcloud2 import decode, stamp_seconds

try:
    from rosbags.highlevel import AnyReader
except ImportError as exc:  # pragma: no cover
    raise SystemExit("pip install rosbags") from exc


def _image_to_gray(msg) -> Optional[np.ndarray]:
    if hasattr(msg, "format"):  # CompressedImage
        raw = np.frombuffer(bytes(msg.data), dtype=np.uint8)
        return cv2.imdecode(raw, cv2.IMREAD_GRAYSCALE)
    w, h, step = int(msg.width), int(msg.height), int(msg.step)
    raw = np.frombuffer(bytes(msg.data), dtype=np.uint8)
    enc = str(msg.encoding).lower()
    if enc in ("mono8", "8uc1"):
        if len(raw) < step * h:
            return None
        return raw[:step * h].reshape(h, step)[:, :w].copy()
    if enc in ("rgb8", "bgr8", "rgba8", "bgra8"):
        ch = 4 if "a" in enc else 3
        if len(raw) < step * h:
            return None
        arr = raw[:step * h].reshape(h, step)[:, :w * ch].reshape(h, w, ch)
        code = cv2.COLOR_RGB2GRAY if enc.startswith("rgb") else cv2.COLOR_BGR2GRAY
        if ch == 4:
            code = cv2.COLOR_RGBA2GRAY if enc.startswith("rgb") else cv2.COLOR_BGRA2GRAY
        return cv2.cvtColor(arr, code)
    if enc in ("mono16", "16uc1"):
        arr = np.frombuffer(bytes(msg.data), dtype=np.uint16)[:w * h].reshape(h, w)
        return np.clip(arr / 256.0, 0, 255).astype(np.uint8)
    return None


def _imu_sample(msg):
    stamp = stamp_seconds(msg)
    g = msg.angular_velocity
    a = msg.linear_acceleration
    return stamp, g.x, g.y, g.z, a.x, a.y, a.z


def _bag_paths(path: Path) -> list[Path]:
    if path.is_dir():
        return sorted(path.glob("*.bag"))
    return [path]


def convert(args: argparse.Namespace) -> dict:
    bag_paths = _bag_paths(Path(args.bag))
    if not bag_paths:
        raise SystemExit(f"no .bag file under {args.bag}")
    out = Path(args.out)
    ensure_dir(out)

    images = {"cam0": [], "cam1": []}
    scans = []
    imu = []
    selected = {args.lidar_topic, args.left_topic, args.right_topic, args.imu_topic}
    t0: Optional[float] = None
    started = time.time()
    processed = 0

    with AnyReader(bag_paths) as reader:
        connections = [c for c in reader.connections if c.topic in selected]
        if not connections:
            raise SystemExit(f"none of the requested topics exists in {args.bag}")
        for conn, timestamp, raw in reader.messages(connections=connections):
            msg = reader.deserialize(raw, conn.msgtype)
            stamp = stamp_seconds(msg)
            if t0 is None:
                t0 = stamp
            rel = stamp - t0
            if args.start > 0 and rel < args.start:
                continue
            if args.duration > 0 and rel > args.start + args.duration:
                break
            if conn.topic == args.lidar_topic:
                if args.max_scans and len(scans) >= args.max_scans:
                    continue
                cloud = decode(msg)
                scans.append((cloud.stamp - t0, cloud.xyz, cloud.intensity,
                              cloud.ring, cloud.rel_time))
            elif conn.topic == args.left_topic:
                if args.max_images and len(images["cam0"]) >= args.max_images:
                    continue
                image = _image_to_gray(msg)
                if image is not None:
                    images["cam0"].append((rel, image))
            elif conn.topic == args.right_topic:
                if args.max_images and len(images["cam1"]) >= args.max_images:
                    continue
                image = _image_to_gray(msg)
                if image is not None:
                    images["cam1"].append((rel, image))
            elif conn.topic == args.imu_topic:
                if args.max_imu and len(imu) >= args.max_imu:
                    continue
                imu.append((rel,) + _imu_sample(msg)[1:])
            processed += 1
            if processed % 2000 == 0:
                print(f"  {processed} messages, {len(scans)} scans, "
                      f"{len(images['cam0'])}/{len(images['cam1'])} images, {len(imu)} imu")

    if t0 is None:
        raise SystemExit("no selected message in bag")
    if not scans:
        raise SystemExit("no LiDAR frames decoded")

    lidar_dir = out / "lidar"
    n_scans = write_lidar_sequence(lidar_dir, scans, t0=0.0)
    n_left = write_image_sequence(out / "images" / "cam0",
                                  out / "images" / "cam0_manifest.txt",
                                  images["cam0"])
    n_right = write_image_sequence(out / "images" / "cam1",
                                   out / "images" / "cam1_manifest.txt",
                                   images["cam1"])
    n_imu = write_imu(out / "imu" / "imu.txt", imu)
    r_bl = tuple(args.r_bl)
    t_bl = tuple(args.t_bl)
    conf = write_gio_config(out, lidar_dir, out / "imu" / "imu.txt",
                            r_bl=r_bl, t_bl=t_bl,
                            mode=args.mode, imu_frequency=args.imu_frequency,
                            name=f"converted {Path(args.bag).stem}")
    metadata = {
        "source": str(Path(args.bag).resolve()),
        "source_format": "rosbag",
        "topics": {
            "lidar": args.lidar_topic, "left": args.left_topic,
            "right": args.right_topic, "imu": args.imu_topic,
        },
        "t0": t0,
        "duration_s": max([s[0] for s in scans] + [x[0] for x in images["cam0"]] + [x[0] for x in imu]),
        "scans": n_scans,
        "images_cam0": n_left,
        "images_cam1": n_right,
        "imu_samples": n_imu,
        "wall_seconds": time.time() - started,
        "config": str(conf.resolve()),
    }
    write_metadata(out, **metadata)
    return metadata


def main(argv=None) -> int:
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--bag", required=True, help="ROS1/ROS2/MCAP path")
    p.add_argument("--out", required=True)
    p.add_argument("--lidar-topic", default="/os1_cloud_node1/points")
    p.add_argument("--left-topic", default="/left/image_raw")
    p.add_argument("--right-topic", default="/right/image_raw")
    p.add_argument("--imu-topic", default="/imu/imu")
    p.add_argument("--start", type=float, default=0.0)
    p.add_argument("--duration", type=float, default=0.0)
    p.add_argument("--max-scans", type=int, default=0)
    p.add_argument("--max-images", type=int, default=0)
    p.add_argument("--max-imu", type=int, default=0)
    p.add_argument("--imu-frequency", type=float, default=200.0)
    p.add_argument("--mode", default="lidar-inertial")
    p.add_argument("--r-bl", type=float, nargs=9, default=(1, 0, 0, 0, 1, 0, 0, 0, 1))
    p.add_argument("--t-bl", type=float, nargs=3, default=(0, 0, 0))
    args = p.parse_args(argv)
    result = convert(args)
    print(json.dumps(result, indent=2))
    return 0


if __name__ == "__main__":
    sys.exit(main())
