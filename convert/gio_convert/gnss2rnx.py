"""Normalize GNSS inputs to RINEX 3 for the GIO reader.

RINEX 2/3 observation files are copied/validated.  Raw receiver logs are passed to
RTKLIB's `convbin` (BSD-2-Clause); GIO itself stays RINEX-only.

Examples:
  python -m gio_convert.gnss2rnx \
    --rover path/to/rover.rnx --base path/to/base.rnx --nav path/to/nav.rnx \
    --out convert/output/gnss

  python -m gio_convert.gnss2rnx \
    --rover raw.ubx --base base.rtcm3 --nav nav.rnx \
    --convbin <RTKLIB-root>/convbin.exe \
    --format ubx --out convert/output/gnss
"""
from __future__ import annotations

import argparse
import shutil
import subprocess
import sys
from pathlib import Path
from typing import Optional

from .native import ensure_dir


def rinex_version(path: Path) -> Optional[str]:
    try:
        with open(path, "r", encoding="ascii", errors="replace") as f:
            first = f.readline()
    except OSError:
        return None
    fields = first.split()
    return fields[0] if fields else None


def ensure_rinex3(path: Path) -> None:
    version = rinex_version(path)
    if version is None:
        raise RuntimeError(f"cannot read RINEX header: {path}")
    if version.startswith("4"):
        raise RuntimeError(f"RINEX 4 is not supported by the RTKLIB 2.5.1 path: {path}")
    if not version.startswith("3."):
        raise RuntimeError(f"expected RINEX 3, got {version}: {path}")


def run_convbin(convbin: Path, source: Path, output_dir: Path, fmt: str) -> tuple[Path, Path]:
    output_dir.mkdir(parents=True, exist_ok=True)
    stem = source.stem
    obs = output_dir / f"{stem}.obs"
    nav = output_dir / f"{stem}.nav"
    cmd = [str(convbin), "-r", fmt, "-v", "3.04", "-o", str(obs), "-n", str(nav), str(source)]
    proc = subprocess.run(cmd, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
    if proc.returncode != 0:
        raise RuntimeError(f"convbin failed ({proc.returncode}):\n{proc.stdout}")
    if not obs.exists():
        raise RuntimeError(f"convbin did not create {obs}")
    return obs, nav


def normalize(source: Path, out_dir: Path, name: str, convbin: Optional[Path],
              fmt: str) -> tuple[Path, Optional[Path]]:
    version = rinex_version(source)
    is_rinex3 = version is not None and version.startswith("3.")
    is_rinex2 = version is not None and version.startswith("2.")
    if convbin is not None and not is_rinex3:
        # RINEX 2 and raw receiver logs both go through convbin; RINEX 4 is rejected below.
        if version is not None and version.startswith("4"):
            raise RuntimeError(f"RINEX 4 is not supported by the RTKLIB 2.5.1 path: {source}")
        obs, nav = run_convbin(convbin, source, out_dir, "rinex" if is_rinex2 else fmt)
        ensure_rinex3(obs)
        target = out_dir / f"{name}.obs"
        if obs != target:
            shutil.copyfile(obs, target)
        return target, (nav if nav.exists() else None)
    ensure_rinex3(source)
    target = out_dir / f"{name}.obs"
    shutil.copyfile(source, target)
    return target, None


def convert(args: argparse.Namespace) -> dict:
    out = ensure_dir(Path(args.out))
    convbin = Path(args.convbin) if args.convbin else None
    rover, rover_nav = normalize(Path(args.rover), out, "rover", convbin, args.format)
    base, _ = normalize(Path(args.base), out, "base", convbin, args.format)
    nav_target = out / "nav.nav"
    if args.nav:
        nav_source = Path(args.nav)
        if convbin is not None and nav_source.suffix.lower() not in (".rnx", ".nav", ".n"):
            _, nav_out = run_convbin(convbin, nav_source, out, args.format)
            if nav_out and nav_out.exists():
                shutil.copyfile(nav_out, nav_target)
        else:
            shutil.copyfile(nav_source, nav_target)
    elif rover_nav and rover_nav.exists():
        shutil.copyfile(rover_nav, nav_target)
    else:
        raise RuntimeError("no navigation file: pass --nav")
    if not nav_target.exists():
        raise RuntimeError(f"missing {nav_target}")
    return {
        "rover": str(rover.resolve()),
        "base": str(base.resolve()),
        "nav": str(nav_target.resolve()),
        "note": "RINEX 3; raw receiver formats are delegated to RTKLIB convbin",
    }


def main(argv=None) -> int:
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--rover", required=True)
    p.add_argument("--base", required=True)
    p.add_argument("--nav", default="")
    p.add_argument("--out", required=True)
    p.add_argument("--convbin", default="", help="RTKLIB convbin executable")
    p.add_argument("--format", default="ubx",
                   choices=["rtcm2", "rtcm3", "ubx", "nov", "sbp", "javad", "binex", "sbf", "rinex"])
    args = p.parse_args(argv)
    import json
    print(json.dumps(convert(args), indent=2))
    return 0


if __name__ == "__main__":
    sys.exit(main())
