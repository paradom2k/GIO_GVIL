"""Validate a GIO native directory and print a JSON report."""
from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

from .native import validate_dataset


def main(argv=None) -> int:
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--root", required=True)
    p.add_argument("--expect-scans", type=int, default=None)
    p.add_argument("--expect-images", type=int, default=None)
    p.add_argument("--expect-imu", type=int, default=None)
    args = p.parse_args(argv)
    report = validate_dataset(Path(args.root), args.expect_scans,
                              args.expect_images, args.expect_imu)
    print(json.dumps(report, indent=2))
    return 0 if report["ok"] else 1


if __name__ == "__main__":
    sys.exit(main())
