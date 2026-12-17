# License texts

These are the license texts for the components listed in `thirdparty/README.md`.  They are collected here
so a source-only checkout still carries the notices required by the licenses.

| File | Component | Source |
| --- | --- | --- |
| `ORB-SLAM3-LICENSE.txt` | ORB-SLAM3 1.0 | upstream `LICENSE` (GPLv3) |
| `DBoW2-LICENSE.txt` | DBoW2 | upstream `dorian3d/DBoW2` `LICENSE.txt` |
| `g2o-LICENSE-BSD.txt` | g2o | ORB-SLAM3's `Thirdparty/g2o/license-bsd.txt` |
| `Sophus-LICENSE.txt` | Sophus | ORB-SLAM3's `Thirdparty/Sophus/LICENSE.txt` |
| `OpenCV-LICENSE.txt` | OpenCV 4.6.0 | installed OpenCV `LICENSE` (Apache-2.0) |
| `opencv/` | OpenCV's bundled third-party libraries | installed OpenCV `etc/licenses/` |
| `Eigen-COPYING.MPL2` | Eigen 3.3.5, MPL-2.0 | upstream Eigen `COPYING.MPL2` |
| `Eigen-COPYING.BSD` | Eigen's BSD-3-Clause modules | upstream Eigen `COPYING.BSD` |
| `Boost-LICENSE_1_0.txt` | Boost-compatible headers | BSL-1.0 license text; headers in `thirdparty/boost/` are a project compatibility subset |
| `GLFW-LICENSE.md` | GLFW | upstream GLFW `LICENSE.md` |
| `Ninja-LICENSE.txt` | Ninja 1.12.1, Apache-2.0 | upstream Ninja v1.12.1 `COPYING`; copy kept at `thirdparty/ninja/LICENSE.txt` |
| `RTKLIB-LICENSE.txt` | RTKLIB algorithm reference (not vendored) | upstream RTKLIB 2.5.1 `license.txt` |

The ORB-SLAM3, DBoW2, g2o and Sophus texts are also kept next to their source (where upstream provides
them) so the vendored tree remains self-describing.

If you redistribute a binary build, also include the notices for the OpenCV bundled libraries in
`licenses/opencv/` and the Microsoft runtime terms for the MSVC/OpenMP runtime.  See
`../../THIRD_PARTY_NOTICES.md` for the compatibility analysis and the distributor checklist.
