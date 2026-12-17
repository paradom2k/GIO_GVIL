import sys
import tempfile
import unittest
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from gio_convert.native import validate_dataset, write_imu, write_lidar_scan, write_pgm


class NativeContractTest(unittest.TestCase):
    def test_scan_record_and_validator(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            scan = root / "lidar" / "data" / "000000.bin"
            xyz = np.array([[1.0, 2.0, 3.0], [4.0, 5.0, 6.0]], dtype=np.float32)
            write_lidar_scan(scan, xyz, intensity=[7, 8], ring=[1, 2], rel_time=[0.0, 0.1])
            self.assertEqual(scan.stat().st_size, 44)
            (root / "lidar" / "timestamps.txt").write_text("0.000000,000000.bin\n")
            write_imu(root / "imu" / "imu.txt", [(0.0, 0.1, 0.2, 0.3, 0.0, 0.0, 9.8)])
            report = validate_dataset(root, expect_scans=1, expect_imu=1)
            self.assertTrue(report["ok"], report)

    def test_pgm_is_readable(self):
        with tempfile.TemporaryDirectory() as tmp:
            p = Path(tmp) / "x.pgm"
            write_pgm(p, np.zeros((2, 3), dtype=np.uint8))
            self.assertEqual(p.read_bytes()[:2], b"P5")


if __name__ == "__main__":
    unittest.main()
