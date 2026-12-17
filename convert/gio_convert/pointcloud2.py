"""sensor_msgs/PointCloud2 decoding without ROS.

The bag transport is handled by `rosbags`; this module only turns the
deserialized message into x/y/z/intensity/ring/relative-time arrays.
"""
from __future__ import annotations

from dataclasses import dataclass
from typing import Optional

import numpy as np

_DATATYPES = {
    1: "int8", 2: "uint8", 3: "int16", 4: "uint16",
    5: "int32", 6: "uint32", 7: "float32", 8: "float64",
}


@dataclass
class Cloud:
    xyz: np.ndarray
    intensity: np.ndarray
    ring: np.ndarray
    rel_time: np.ndarray
    stamp: float


def stamp_seconds(msg) -> float:
    stamp = msg.header.stamp
    return float(stamp.sec) + float(stamp.nanosec) * 1e-9


def _field_names(msg) -> dict:
    return {f.name: f for f in msg.fields}


def _structured(msg) -> np.ndarray:
    data = msg.data
    if isinstance(data, np.ndarray):
        raw = data.tobytes()
    else:
        raw = bytes(data)
    names, formats, offsets = [], [], []
    for i, f in enumerate(msg.fields):
        base = _DATATYPES.get(int(f.datatype))
        if base is None:
            continue
        for k in range(max(1, int(f.count))):
            name = f.name if f.count == 1 else f"{f.name}_{k}"
            names.append(name)
            fmt = np.dtype(base).newbyteorder(">" if msg.is_bigendian else "<").str
            formats.append(fmt)
            offsets.append(int(f.offset) + k * np.dtype(base).itemsize)
    dtype = np.dtype({"names": names, "formats": formats,
                      "offsets": offsets, "itemsize": int(msg.point_step)})
    n = int(msg.width) * int(msg.height)
    need = n * int(msg.point_step)
    if len(raw) < need:
        raise ValueError(f"PointCloud2 data is short: {len(raw)} < {need}")
    return np.frombuffer(raw, dtype=dtype, count=n)


def _time_seconds(values: np.ndarray, field_name: str) -> np.ndarray:
    raw = np.asarray(values)
    is_integer = np.issubdtype(raw.dtype, np.integer)
    values = raw.astype(np.float64)
    name = field_name.lower()
    finite = np.isfinite(values)
    if finite.any():
        valid = values[finite]
        span = float(valid.max() - valid.min())
        # Ouster/Livox `t`/`offset_time` are nanoseconds.  Some writers also put
        # nanoseconds in `timestamp`; a seconds field has a span well below 1000.
        if name in ("t", "offset_time") and is_integer:
            values *= 1e-9
        elif name in ("t", "timestamp", "offset_time") and span > 1e3:
            values *= 1e-9
        values = values - values[finite].min()
    return values.astype(np.float32)


def decode(msg) -> Cloud:
    arr = _structured(msg)
    fields = _field_names(msg)
    for name in ("x", "y", "z"):
        if name not in arr.dtype.names:
            raise ValueError(f"PointCloud2 lacks field {name}")
    xyz = np.column_stack([arr["x"], arr["y"], arr["z"]]).astype(np.float32)

    intensity_name = next((n for n in ("intensity", "reflectivity", "i")
                           if n in arr.dtype.names), None)
    intensity = (arr[intensity_name].astype(np.float32) if intensity_name else
                 np.zeros(len(arr), dtype=np.float32))

    ring_name = next((n for n in ("ring", "channel") if n in arr.dtype.names), None)
    ring = (arr[ring_name].astype(np.uint16) if ring_name else
            np.zeros(len(arr), dtype=np.uint16))

    time_name = next((n for n in ("t", "time", "timestamp", "offset_time")
                      if n in arr.dtype.names), None)
    rel_time = (_time_seconds(arr[time_name], time_name) if time_name else
                np.zeros(len(arr), dtype=np.float32))

    valid = np.isfinite(xyz).all(axis=1)
    return Cloud(xyz=xyz[valid], intensity=intensity[valid],
                 ring=ring[valid], rel_time=rel_time[valid],
                 stamp=stamp_seconds(msg))
