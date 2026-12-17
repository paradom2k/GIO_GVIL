# Third-party code and licenses

GIO_GVIL uses the components below.  This directory contains the source that is vendored; the license
texts for both vendored and external components are in `thirdparty/licenses/`.

## Vendored source

| Component | Version | License | Location |
| --- | --- | --- | --- |
| ORB-SLAM3 | 1.0 (2022-02-10 snapshot) | GPL-3.0-or-later | `thirdparty/orbslam3/` (source subset: `include/`, `src/`, `Thirdparty/`) |
| DBoW2 | ORB-SLAM3's bundled copy | BSD-style, with an author-notification condition | `thirdparty/orbslam3/Thirdparty/DBoW2/` |
| g2o | ORB-SLAM3's bundled copy | BSD-3-Clause | `thirdparty/orbslam3/Thirdparty/g2o/` |
| Sophus | ORB-SLAM3's bundled copy | MIT | `thirdparty/orbslam3/Thirdparty/Sophus/` |

Upstream projects:

- ORB-SLAM3 — <https://github.com/UZ-SLAMLab/ORB_SLAM3>
- DBoW2 — <https://github.com/dorian3d/DBoW2> (and DLib/DUtils from the same author)
- g2o — <https://github.com/RainerKuemmerle/g2o>
- Sophus — <https://github.com/strasdat/Sophus>
- OpenCV — <https://github.com/opencv/opencv>
- Eigen — <https://gitlab.com/libeigen/eigen>
- Boost — <https://www.boost.org/>
- GLFW — <https://www.glfw.org/>

`thirdparty/orbslam3/` is kept byte-identical to upstream apart from the added
`Thirdparty/DBoW2/LICENSE.txt` (the upstream DBoW2 repository does not ship the file its headers refer to).
GIO's changes are **not** applied in place; they live in `patches/orbslam3/overlay/` and are copied over a
build-tree copy by CMake.  See `patches/orbslam3/README.md`.

ORB-SLAM3's own source also contains permissively licensed code derived from OpenCV's `orb.cpp`, EPnP,
MLPnP, DBoW2's DUtils/DLib, and a public-domain bit-counting snippet.  Those notices are recorded in
`thirdparty/orbslam3/Dependencies.md` and repeated in `THIRD_PARTY_NOTICES.md`.

## External dependencies (not vendored)

These are required to build and run, but are not copied into this repository.  Provide them with the
CMake cache variables shown in the root `README.md`.

| Component | Version used | License | CMake variable |
| --- | --- | --- | --- |
| OpenCV | 4.6.0 | Apache-2.0 (bundled components have their own licenses, copied under `licenses/opencv/`) | `GIO_OPENCV_ROOT` |
| Eigen | 3.3.5 | MPL-2.0 (some modules BSD-3-Clause) | `GIO_EIGEN_ROOT`, `GIO_EIGEN_PARENT` |
| Boost | 1.86.0 | BSL-1.0 | `GIO_BOOST_ROOT` (headers only) |
| GLFW | 3.2.1 headers / matching library | zlib/libpng | `GIO_GLFW_ROOT` |
| OpenMP runtime | MSVC `/openmp:llvm` or platform OpenMP | compiler/runtime terms | — |
| Windows SDK / MSVC runtime | toolchain version | Microsoft terms | — |

### Algorithm references (not vendored)

`src/gnss/lambda.h` is an independent C++/Eigen implementation of LAMBDA/MLAMBDA, following the structure
of RTKLIB 2.5.1 `src/lambda.c` (BSD-2-Clause, Copyright (c) 2007-2020 T. Takasu).  RTKLIB source is not
vendored and is not a build dependency; the license text is kept in `licenses/RTKLIB-LICENSE.txt` for the
algorithm attribution.

Why not vendor them: OpenCV and Boost are much larger than the entire GIO source tree, and shipping
prebuilt binaries would turn a source repository into a platform-specific binary drop.  The license texts
are included here so a source distribution still carries the required notices.

## Not used

- **ROS**: the bag reader/writer is GIO's own implementation; no ROS installation is needed.
- **Pangolin**: `thirdparty/orbslam3`'s viewer files are excluded from the build; small stubs in
  `src/compat/orbslam3/` provide the symbols the core references.
- **OpenSSL**: `System.cc`'s vocabulary checksum uses a self-contained RFC 1321 MD5 in
  `src/compat/orbslam3/openssl/md5.h`.
- **Ceres/glog**: only an include-path parent is referenced for the `eigen3/` include layout; no Ceres
  code is linked.
- **Datasets**: 4Seasons and GREAT are not part of this repository and are not covered by its license;
  obtain and use them under their providers' terms.
