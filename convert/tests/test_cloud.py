import sys
import tempfile
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from gio_convert.cloud2gio import read_pcd, read_ply


PCD = """# .PCD v0.7
VERSION 0.7
FIELDS x y z intensity
SIZE 4 4 4 4
TYPE F F F F
COUNT 1 1 1 1
WIDTH 2
HEIGHT 1
POINTS 2
DATA ascii
1 2 3 10
4 5 6 20
"""

PLY = """ply
format ascii 1.0
element vertex 2
property float x
property float y
property float z
property float intensity
end_header
1 2 3 10
4 5 6 20
"""


class CloudReaderTest(unittest.TestCase):
    def test_pcd(self):
        with tempfile.TemporaryDirectory() as tmp:
            p = Path(tmp) / "a.pcd"
            p.write_text(PCD)
            xyz, intensity = read_pcd(p)
            self.assertEqual(xyz.shape, (2, 3))
            self.assertEqual(intensity.tolist(), [10.0, 20.0])

    def test_ply(self):
        with tempfile.TemporaryDirectory() as tmp:
            p = Path(tmp) / "a.ply"
            p.write_text(PLY)
            xyz, intensity = read_ply(p)
            self.assertEqual(xyz.shape, (2, 3))
            self.assertEqual(intensity.tolist(), [10.0, 20.0])


if __name__ == "__main__":
    unittest.main()
