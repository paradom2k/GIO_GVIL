"""Native per-frame PCD/PLY -> GIO 22-byte LiDAR scans.

The input is a directory of per-scan files plus a timestamp manifest:
  <stamp> <path>  or  <stamp>,<path>
When no manifest is given, files are sorted and timed at --rate (default 10 Hz).

Supported:
  PCD: ascii or binary, x/y/z plus optional intensity
  PLY: ascii or binary_little_endian, vertex x/y/z plus optional intensity
"""
from __future__ import annotations

import argparse
import json
import struct
import sys
from pathlib import Path
from typing import Iterable, Optional

import numpy as np

from .native import ensure_dir, write_gio_config, write_lidar_sequence, write_metadata


def _read_manifest(path: Path) -> list[tuple[float, Path]]:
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
        p = Path(name.strip())
        if not p.is_absolute():
            p = path.parent / p
        rows.append((float(stamp), p))
    return rows


def _pcd_dtype(fields, sizes, types, counts, offsets=None) -> np.dtype:
    names, formats, offs = [], [], []
    cursor = 0
    for name, size, typ, count in zip(fields, sizes, types, counts):
        count = int(count)
        base = {"F": "f", "I": "i", "U": "u"}[typ] + str(size)
        for k in range(count):
            n = name if count == 1 else f"{name}_{k}"
            names.append(n)
            formats.append("<" + base)
            offs.append(cursor + k * int(size))
        cursor += int(size) * count
    return np.dtype({"names": names, "formats": formats,
                     "offsets": offs if offsets is None else offsets,
                     "itemsize": cursor})


def read_pcd(path: Path) -> tuple[np.ndarray, Optional[np.ndarray]]:
    with open(path, "rb") as f:
        header = []
        while True:
            line = f.readline()
            if not line:
                raise ValueError(f"{path}: PCD header ended before DATA")
            text = line.decode("ascii", "replace").strip()
            header.append(text)
            if text.upper().startswith("DATA"):
                break
        data_pos = f.tell()
        raw = f.read()
    kv = {}
    for line in header:
        parts = line.split()
        if parts:
            kv[parts[0].upper()] = parts[1:]
    fields = kv["FIELDS"]
    sizes = [int(x) for x in kv["SIZE"]]
    types = kv["TYPE"]
    counts = [int(x) for x in kv.get("COUNT", ["1"] * len(fields))]
    points = int(kv.get("POINTS", ["0"])[0])
    data_kind = kv["DATA"][0].lower()
    dtype = _pcd_dtype(fields, sizes, types, counts)
    if data_kind == "binary":
        arr = np.frombuffer(raw, dtype=dtype, count=points)
    elif data_kind == "ascii":
        text = raw.decode("ascii", "replace").split()
        values = np.asarray([float(v) for v in text], dtype=np.float64)
        row_size = sum(sizes[i] * counts[i] for i in range(len(fields))) // 4
        if row_size * points != values.size:
            raise ValueError(f"{path}: ascii PCD row size mismatch")
        arr = np.zeros(points, dtype=dtype)
        flat = values.reshape(points, -1)
        col = 0
        for name in dtype.names:
            arr[name] = flat[:, col]
            col += 1
    else:
        raise ValueError(f"{path}: unsupported DATA {data_kind}")
    for name in ("x", "y", "z"):
        if name not in arr.dtype.names:
            raise ValueError(f"{path}: PCD lacks {name}")
    xyz = np.column_stack([arr["x"], arr["y"], arr["z"]]).astype(np.float32)
    intensity = (arr["intensity"].astype(np.float32)
                 if "intensity" in arr.dtype.names else None)
    return xyz, intensity


def _ply_type(name: str) -> Optional[str]:
    return {
        "char": "i1", "int8": "i1", "uchar": "u1", "uint8": "u1",
        "short": "<i2", "int16": "<i2", "ushort": "<u2", "uint16": "<u2",
        "int": "<i4", "int32": "<i4", "uint": "<u4", "uint32": "<u4",
        "float": "<f4", "float32": "<f4", "double": "<f8", "float64": "<f8",
    }.get(name)


def read_ply(path: Path) -> tuple[np.ndarray, Optional[np.ndarray]]:
    with open(path, "rb") as f:
        lines = []
        while True:
            line = f.readline()
            if not line:
                raise ValueError(f"{path}: PLY header ended before end_header")
            text = line.decode("ascii", "replace").strip()
            lines.append(text)
            if text == "end_header":
                break
        payload = f.read()
    fmt = None
    vertex_count = 0
    props = []
    in_vertex = False
    for text in lines:
        parts = text.split()
        if not parts:
            continue
        if parts[0] == "format":
            fmt = parts[1]
        elif parts[0] == "element":
            in_vertex = parts[1] == "vertex"
            if in_vertex:
                vertex_count = int(parts[2])
        elif parts[0] == "property" and in_vertex:
            if parts[1] == "list":
                continue
            field = _ply_type(parts[1])
            if field is not None:
                props.append((parts[2], field))
    names = [p[0] for p in props]
    dtype = np.dtype({"names": names, "formats": [p[1] for p in props]})
    if fmt == "ascii":
        text = payload.decode("ascii", "replace").split()
        values = np.asarray([float(v) for v in text], dtype=np.float64)
        nfields = len(props)
        if values.size < vertex_count * nfields:
            raise ValueError(f"{path}: short ascii PLY")
        arr = np.zeros(vertex_count, dtype=dtype)
        flat = values[:vertex_count * nfields].reshape(vertex_count, nfields)
        for i, name in enumerate(names):
            arr[name] = flat[:, i]
    elif fmt in ("binary_little_endian", "binary_big_endian"):
        endian = "<" if fmt == "binary_little_endian" else ">"
        dtype = np.dtype({"names": names,
                          "formats": [endian + p[1][1:] for p in props]})
        arr = np.frombuffer(payload, dtype=dtype, count=vertex_count)
    else:
        raise ValueError(f"{path}: unsupported PLY format {fmt}")
    for name in ("x", "y", "z"):
        if name not in arr.dtype.names:
            raise ValueError(f"{path}: PLY lacks {name}")
    xyz = np.column_stack([arr["x"], arr["y"], arr["z"]]).astype(np.float32)
    intensity = (arr["intensity"].astype(np.float32)
                 if "intensity" in arr.dtype.names else None)
    return xyz, intensity


READERS = {"pcd": read_pcd, "ply": read_ply}


def convert(args: argparse.Namespace) -> dict:
    src = Path(args.dir)
    out = Path(args.out)
    ensure_dir(out)
    fmt = args.format.lower()
    reader = READERS[fmt]
    if args.timestamps:
        files = _read_manifest(Path(args.timestamps))
    else:
        paths = sorted(p for p in src.glob(f"*.{fmt}"))
        if args.rate <= 0:
            raise SystemExit("--rate must be positive when no timestamps manifest is given")
        files = [(i / args.rate, p) for i, p in enumerate(paths)]
    if not files:
        raise SystemExit(f"no .{fmt} files found")
    t0 = files[0][0]

    def frames():
        for stamp, path in files:
            xyz, intensity = reader(path)
            valid = np.isfinite(xyz).all(axis=1)
            yield (stamp, xyz[valid], None if intensity is None else intensity[valid],
                   np.zeros(valid.sum(), dtype=np.uint16),
                   np.zeros(valid.sum(), dtype=np.float32))

    n = write_lidar_sequence(out / "lidar", frames(), t0=t0)
    conf = write_gio_config(out, out / "lidar", None, mode="lidar",
                            name=f"converted {src.name}")
    metadata = {"source": str(src.resolve()), "source_format": fmt,
                "scans": n, "config": str(conf.resolve())}
    write_metadata(out, **metadata)
    return metadata


def main(argv=None) -> int:
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--dir", required=True)
    p.add_argument("--out", required=True)
    p.add_argument("--format", choices=sorted(READERS), required=True)
    p.add_argument("--timestamps", default="")
    p.add_argument("--rate", type=float, default=10.0)
    args = p.parse_args(argv)
    print(json.dumps(convert(args), indent=2))
    return 0


if __name__ == "__main__":
    sys.exit(main())
