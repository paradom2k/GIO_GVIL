# GIO\_GVIL

GIO\_GVIL is a ROS-free C++14 research codebase for tightly coupled visual, LiDAR, inertial and GNSS
odometry.  It runs several estimator families behind one configuration file, writes a trajectory for
each run, and has a small GLFW window (`gio\_ui`) for selecting a configuration and watching a run.

![GIO_GVIL user interface](figures/ui.png)

The project was developed on the **4Seasons** driving sequences and the **GREAT** campus sequences.

## Quick start

Three demo videos are provided:

- [Quick start](https://github.com/paradom2k/GIO_GVIL/releases/download/video/quick.start.mp4):
  running the GREAT dataset with the prebuilt executables.
- [Build with MSVC](https://github.com/paradom2k/GIO_GVIL/releases/download/video/build.with.MSVC.mp4):
  building from scratch on a Windows 11 virtual machine with MSVC.
- [Build with MinGW-w64](https://github.com/paradom2k/GIO_GVIL/releases/download/video/build.with.mingw64.mp4):
  building from scratch on a Windows 11 virtual machine with MinGW-w64.

### Download

Baidu Pan mirrors (extraction code `QGIO`):

|File|Link|
|-|-|
|`quick start.mp4`|[https://pan.baidu.com/s/1xnUWzrNJNGe1EkhPPKtYdg?pwd=QGIO](https://pan.baidu.com/s/1xnUWzrNJNGe1EkhPPKtYdg?pwd=QGIO) (code: `QGIO`)|
|`build with MSVC.mp4`|[https://pan.baidu.com/s/1Z3dTXeVWNKD6_nhV6rrM9w?pwd=QGIO](https://pan.baidu.com/s/1Z3dTXeVWNKD6_nhV6rrM9w?pwd=QGIO) (code: `QGIO`)|
|`build with mingw64.mp4`|[https://pan.baidu.com/s/1BMt8shlhbwp1ixbrh1J6vQ?pwd=QGIO](https://pan.baidu.com/s/1BMt8shlhbwp1ixbrh1J6vQ?pwd=QGIO) (code: `QGIO`)|

The same versions of CMake and the compilers used in the videos:

- CMake 3.31.2: [cmake-3.31.2-windows-x86_64.msi](https://cmake.org/files/v3.31/cmake-3.31.2-windows-x86_64.msi)
- MSVC Build Tools 2022: [vs_BuildTools.exe](https://aka.ms/vs/17/release/vs_BuildTools.exe)
- MinGW-w64 GCC 13.2.0 (x86_64-posix-seh-ucrt):
  [x86_64-13.2.0-release-posix-seh-ucrt-rt_v11-rev1.7z](https://github.com/niXman/mingw-builds-binaries/releases/download/13.2.0-rt_v11-rev1/x86_64-13.2.0-release-posix-seh-ucrt-rt_v11-rev1.7z)

### GREAT dataset used in the videos

The GREAT datasets used in the demos are packaged on Baidu Pan and match the data used in the videos:

|File|Link|
|-|-|
|`great01.zip`|[https://pan.baidu.com/s/1kTRC4vuhyD2WphGCNekuyA?pwd=QGIO](https://pan.baidu.com/s/1kTRC4vuhyD2WphGCNekuyA?pwd=QGIO) (code: `QGIO`)|
|`great02.zip`|[https://pan.baidu.com/s/1nTViFD3-wPCR99mJwFCZWg?pwd=QGIO](https://pan.baidu.com/s/1nTViFD3-wPCR99mJwFCZWg?pwd=QGIO) (code: `QGIO`)|
|`great03.zip`|[https://pan.baidu.com/s/1CIZuyCdAAqwBVSvY4DjX3g?pwd=QGIO](https://pan.baidu.com/s/1CIZuyCdAAqwBVSvY4DjX3g?pwd=QGIO) (code: `QGIO`)|
|`great04.zip`|[https://pan.baidu.com/s/1s74ylxge0v4zGSa42-SBGw?pwd=QGIO](https://pan.baidu.com/s/1s74ylxge0v4zGSa42-SBGw?pwd=QGIO) (code: `QGIO`)|

They include the GNSS base-station, ephemeris, camera, IMU and LiDAR data obtained from the original
GREAT dataset repository: [https://github.com/GREAT-WHU/GREAT-Dataset/tree/master](https://github.com/GREAT-WHU/GREAT-Dataset/tree/master).
The original dataset does not provide base-station observations.  Our base-station data were obtained
from the following research: "High-rate GNSS observations of the reference station WUH2 (WUH200CHN;
IGS/MGEX station at Wuhan University, Wuhan, China) were obtained from the GNSS data archive of the GFZ
Helmholtz Centre for Geosciences (GFZ Data Services; Ramatschi et al., 2019;
https://doi.org/10.5880/GFZ.1.1.2020.001)."  See the Ramatschi et al. (2019) entry in Citation.

The original dataset does not provide undistorted images. The images in our packaged datasets have been
undistorted, and the provided camera parameters correspond to the undistorted images.

## What runs

|Family|`mode` values|Measurements|Delivered config examples|
|-|-|-|-|
|ORB-SLAM3 visual|`mono`, `mono-inertial`, `stereo`, `stereo-inertial`|ORB features and ORB-SLAM3's own tracking, local mapping and loop closing|built-in modes; no bundled GREAT config|
|Epipolar visual|`epipolar`, `epipolar-inertial`, `epipolar-vio`|stereo point-to-epipolar-line residuals; the VIO variant adds IMU preintegration in a tight window|`conf/fs\_epipolar\_vio.conf`, `conf/great\_campus0\*\_vi.conf`|
|LiDAR|`lidar`, `lidar-inertial`|scan-to-map point-to-plane residuals|`conf/great\_campus0\*\_li.conf`|
|LiDAR + visual + inertial|`lvi`|LiDAR point-to-plane + epipolar point-to-line + IMU in the fixed-lag window|`conf/great\_campus0\*\_liv.conf`|
|GNSS only|`gnss`|DD pseudorange/carrier-phase positions per epoch, no camera/IMU|built-in mode|
|GNSS + INS (1 Hz)|`gnss-inertial`|32-epoch 1 Hz GNSS+IMU window; 15-state body pose/velocity/bias per epoch; DD pseudorange/carrier-phase|`conf/great\_campus0\*\_gi.conf`|
|GNSS + INS + visual (4 s)|`gnss-inertial-epipolar`|45-state 10 Hz image chain + 20 Hz point-line factors + 1 Hz DD interpolated between states|`conf/great\_campus0\*\_gvi.conf`|
|GNSS + INS + LiDAR (4 s)|`gnss-inertial-lidar`|45-state 10 Hz scan chain + rebuildable local point-plane map + 1 Hz DD|`conf/great\_campus0\*\_gli.conf`|
|GNSS + INS + LiDAR + visual (4 s)|`gnss-inertial-lidar-epipolar`|45 scan states + 20 Hz point-line + rebuildable local point-plane map + 1 Hz DD|`conf/great\_campus0\*\_gvil.conf`|

The fused visual/LiDAR/GNSS branches share `src/vio/vio\_window` (a fixed-lag pose/velocity/bias window
solved with g2o).  The ORB-SLAM3 visual modes use ORB-SLAM3's own tracking, local mapping and loop
closing.

The shipped GREAT routes use two window styles:

* **GI** (`gnss-inertial`) is the 1 Hz backbone: one 15-state body frame per GNSS epoch, a 32-epoch
window (`gnss\_gi\_frames = 32`), and DD code/carrier-phase as the only absolute measurement.
* **GLI/GVIL/GVI** use the strict 4 s branch: 45 states on a 10 Hz grid (LiDAR scan states for
GLI/GVIL, 10 Hz image states for GVI), 1 Hz DD interpolated between the same states, and 20 Hz visual
observations attached with interpolation ratios.  There is no 1 Hz epoch state in these three routes.
* **GLI/GVIL** feed `lidar\_scan\_body` points to a local point-plane map that is rebuilt from the
optimized window and recent keyframe poses each solve; scans are loaded lazily and point-to-plane
correspondences are re-associated.  There is no separate full-sequence LiDAR-only pre-pass.  **GVIL**
adds the 20 Hz epipolar point-line factors on every third 10 Hz state (configurable with
`gnss\_lidar\_4s\_visual\_keyframe`).  `gnss\_lidar\_4s\_rebuild\_map` selects the rebuildable local map
(default `on`).  **GVI** is the visual-only counterpart and has no LiDAR map.
* GLI uses a synchronous `VioWindow`; GVIL and GVI use `AsyncVioWindow` with results drained at solve
rate.  The UI and saved PCD maps are rendered from raw scan points at the optimized trajectory poses.
* LI/LVI publish a separate 1 Hz state layer for the trajectory and UI.  When the asynchronous window's
last result is older than 1.5 s (it can fall behind a 10 Hz scan stream), the current scan-to-map pose
fills that sample; this keeps the written trajectory and the UI at an interval no larger than 1 s.

## Algorithm overview

GIO\_GVIL fuses **stereo camera, LiDAR, IMU and GNSS** in a tightly coupled factor graph.  Raw DD
carrier-phase and pseudorange measurements, IMU preintegration, visual point-to-epipolar-line
factors and LiDAR point-to-plane factors constrain the same body poses in ECEF (locally anchored in
ENU).

### States and windows

* GI uses one 15-state body node (position, velocity, attitude, IMU biases) per 1 Hz GNSS epoch in a
32-epoch window.
* GLI/GVIL/GVI use a strict 4 s high-rate window with 45 states at 10 Hz; 1 Hz DD observations are
interpolated onto bracketing states and IMU factors link consecutive states.
* High-rate windows use block-Schur marginalization; the oldest pose supplies the local gauge.

### Tightly coupled GNSS/RTK

* `src/gnss/gnss\_prep.cpp` and `dd.cpp` build intra-system DD observations for GPS, Galileo and
BeiDou (`gnss\_systems = GEC`), with per-system references and atmosphere models.
* A sequential single-epoch RTK filter propagates position, velocity and single-difference phase
biases per satellite/signal arc.  Cycle slips are detected from geometry-free phase, Doppler, LLI
and gaps.  LAMBDA/MLAMBDA partial ambiguity resolution (ratio 3.0) is validated and held with soft
fix-and-hold constraints; prepared phase rows carry their ambiguity value, fixed flag and sigma.
* `EdgeGnssCode` / `EdgeGnssPhase` (and interpolated variants) apply DD factors directly to the body
pose through the GNSS lever arm.  Fixed and float epoch rows use separate ambiguity vertices inside
the window, and fixed phase information is carried into the Schur prior.
* The GI-equivalent 32-epoch GNSS+IMU smoother can run as a streaming worker thread
(`GiSmoothedProvider`) and supply smoothed positions epoch by epoch as the 4 s initializer and,
where configured, an absolute position prior (`gnss\_position\_sigma`).

### Visual and LiDAR factors

* The visual front end follows the SOFT2 stereo point-to-epipolar-line metric of Cvišić et al.
(IEEE T-RO 2023): ORB features, stereo matching and temporal tracking form 2D point-line residuals,
with interpolated edges for 20 Hz images between 10 Hz states.
* LiDAR scans are matched to a local voxel map of planes rebuilt from the optimized window/keyframe
  poses each solve (older routes keep the online persistent map).  `EdgeLidarPlane` / `EdgeBodyPlane`
  form point-to-plane residuals, and an optional mapper-point mode uses range-image normals.

### Routes

* **GVIL** combines all four sensors in one 4 s window; **GLI** omits vision, **GVI** omits LiDAR,
and **GI** is the 32-epoch 1 Hz GNSS+IMU backbone.  The ORB-SLAM3 modes (`mono`, `stereo`, stereo-
inertial) are a separate ORB-SLAM3-based branch.

## Repository layout

|Path|Contents|
|-|-|
|`src/gio/`|configuration parsing, sensor layer, runners, `gio\_run`, `gio\_ui`|
|`src/vio/`|`VioWindow`, point-line/point-plane/IMU/GNSS edges, marginalization, 4-DOF pose graph|
|`src/epipolar/`|stereo epipolar VO and window bundle adjustment|
|`src/lidar/`|scan loading, point-to-plane scan-to-map odometry|
|`src/gnss/`|RINEX input, double-difference construction, SPP/code-DD position, batch ambiguity estimation, LAMBDA/MLAMBDA|
|`src/data/`|ROS1 bag reader/writer, RINEX readers|
|`src/common/`|logging, time, geodesy|
|`src/compat/orbslam3/`|MSVC and MinGW-w64 GCC compatibility shims and viewer stubs for the vendored ORB-SLAM3|
|`convert/`|ROS-free offline converters for bag/KITTI/PCD/PLY/calibration/GNSS inputs|
|`conf/`|delivered configurations (the configuration file is the whole interface)|
|`bin/`|prebuilt Windows x64 `gio\_run`/`gio\_ui` (MSVC) and runtime DLLs|
|`thirdparty/orbslam3/`|unmodified upstream ORB-SLAM3 1.0 source subset|
|`thirdparty/opencv/`, `thirdparty/eigen/`, `thirdparty/glfw/`, `thirdparty/boost/`|bundled OpenCV, Eigen, GLFW and Boost-compatible headers for both toolchains|
|`patches/orbslam3/`|GIO's ORB-SLAM3 overlay, applied to a build-tree copy|
|`sol/`|generated trajectories, one per configuration stem (ignored)|
|`cloud/`|generated LiDAR maps (ignored)|
|`BUILD.md`|source build instructions for both MSVC and MinGW-w64|

Source-build products (`build/`, `build\_mingw/`, `build\_dev/`), trajectories (`sol/`) and maps (`cloud/`)
are generated and ignored; the Windows x64 `bin/` bundle is shipped separately.

## Build dependencies

The project targets **Windows x64 + C++14** and builds with two toolchains: **MSVC** (Visual Studio
2022 / MSVC 14.44, the shipped `bin/` bundle) and **MinGW-w64 GCC** (GCC 13.2.0, `x86\_64-posix-seh`,
tested with Ninja).  See `BUILD.md` for both toolchain configurations and commands.  Only the compiler
and CMake are needed: Ninja, OpenCV, Eigen, GLFW and Boost-compatible headers are bundled under
`thirdparty/`, and CMake selects their paths relative to the repository root.  The code is not tied to
Windows in principle, but the build scripts and compatibility layer are currently written for Windows.

|Dependency|Version used here|License|Notes|
|-|-|-|-|
|CMake|3.20 or newer|BSD-3-Clause|generator: Ninja (bundled) or Visual Studio|
|Ninja|1.12.1|Apache-2.0|bundled Windows x64 binary (`thirdparty/ninja/ninja.exe`)|
|MSVC|Visual Studio 2022 / MSVC 14.44|Microsoft|C++14; Windows SDK required|
|MinGW-w64 GCC|13.2.0 (`x86\_64-posix-seh`)|GPL with runtime exception|-fexceptions, big objects, libgomp|
|OpenCV|4.6.0|Apache-2.0|bundled for MSVC and MinGW (`thirdparty/opencv/`)|
|Eigen|3.3.5|MPL-2.0|bundled headers (`thirdparty/eigen/`)|
|Boost|compatibility headers|BSL-1.0|bundled subset (`thirdparty/boost/`)|
|GLFW|3.2.1 (MSVC) / 3.3.9 (MinGW)|zlib/libpng|bundled (`thirdparty/glfw/`); only for `gio\_ui`, set `-DGIO\_BUILD\_UI=OFF` to skip|
|OpenMP|MSVC `/openmp:llvm` or MinGW `-fopenmp` (libgomp)|compiler/runtime|used by the SOFT2 matcher|

Ninja, OpenCV, Eigen, GLFW and the Boost-compatible headers are vendored under `thirdparty/`; OpenCV
and GLFW have separate trees for MSVC and MinGW.  ORB-SLAM3, DBoW2, g2o and Sophus are vendored under
`thirdparty/orbslam3/`.  ORB-SLAM3 is GPLv3; see the license section below.  DBoW2, g2o and Sophus keep
their own notices.

No ROS, Pangolin, OpenSSL or Ceres runtime is required.

## Run

Headless, one configuration in and one trajectory out:

```bat
build\\gio\_run.exe --config conf\\great\_campus01\_gli.conf
build\\gio\_run.exe --config conf\\great\_campus01\_liv.conf --check-only
build\\gio\_run.exe --config conf\\fs\_epipolar\_vio.conf --duration 60
```

The shipped MSVC bundle is `bin\\gio\_run.exe`; the MinGW build is `build\_mingw\\gio\_run.exe` (add its DLL
directories to `PATH` as described in `BUILD.md`).

`gio\_run` accepts `--config`, `--check-only`, `--duration`, `--start-frame`, `--imu-time-shift`, `--out`,
`--then`, and `--repo`.  The configuration parser prints every field it read; a missing datum fails at
parse time and names the key.  The trajectory is written to `sol/<configuration stem>.txt` unless
`--out` is given.  The first line is a header:

```text
# timestamp x y z qx qy qz qw
```

The GNSS writers use ECEF coordinates and label them:

```text
# timestamp x\_ecef y\_ecef z\_ecef qx qy qz qw
```

## Dense LiDAR map output

LiDAR-enabled runs write a dense map under `cloud/`:

```text
cloud/<config stem>\_<YYYYmmdd\_HHMMSS>/
  map.pcd     # binary PCD: x y z intensity rgb
  map.json    # frame, ENU/local origin, config, mode, point count, intensity range
```

The PCD stores accumulated scan points in the run frame (ENU for GNSS+LiDAR routes; mapper local
world for LiDAR-only/LVI routes), with `intensity` reflectivity and `rgb` its colour ramp.  `cloud\_dir`
selects the output directory (empty disables it); `cloud\_voxel` and `cloud\_max\_points` limit density
and size.  Open the PCD with CloudCompare, Open3D or `pcl\_viewer`; `map.json` records the frame and
origin.

![Dense LiDAR map output](figures/cloud.png)

## ORB-SLAM3 source policy

`thirdparty/orbslam3/` is an upstream ORB-SLAM3 1.0 source subset and is kept unmodified; the only addition
is `Thirdparty/DBoW2/LICENSE.txt`, which the upstream DBoW2 repository omits.  GIO's changes
(MSVC/MinGW port, marginalization module, settings, diagnostics, GIO integration) live in
`patches/orbslam3/overlay/`.  CMake copies the upstream subset into the build tree and overlays those files
there.  `src/compat/orbslam3/` holds the Windows/POSIX stand-ins, not part of ORB-SLAM3.

This keeps the provenance of every changed file explicit and makes the GPLv3 modification notices
reviewable.  See `patches/orbslam3/README.md` for the file-by-file list.

## License

GIO\_GVIL is distributed under the **GNU General Public License, version 3 or later**.  The full text is in
[`LICENSE`](LICENSE).  The project as a whole is GPLv3 because it incorporates and links ORB-SLAM3, which is
GPLv3.

* Third-party components, their versions, copyright lines and license texts are listed in
[`THIRD\_PARTY\_NOTICES.md`](THIRD_PARTY_NOTICES.md) and `thirdparty/licenses/`.
* OpenCV is Apache-2.0; Eigen is MPL-2.0; Boost is BSL-1.0; GLFW is zlib/libpng; g2o is BSD-3-Clause;
Sophus is MIT.  These are compatible with GPLv3 when their notices are kept.
* DBoW2 is a BSD-style license with an author-notification condition.  The full text is included, and
redistributors should notify the author as that license requires.  See the note in
`THIRD\_PARTY\_NOTICES.md`.
* The 4Seasons and GREAT datasets are not covered by this repository's license.  Do not redistribute their
data without checking the dataset terms.
* If you need a closed-source distribution, contact the ORB-SLAM3 authors about their commercial license or
replace ORB-SLAM3 (and DBoW2) with components whose licenses permit it.  This is not legal advice.

## Citation

If you use this repository in academic work, please cite the components it builds on.  There is no separate
GIO\_GVIL paper yet; cite the relevant datasets as well.

The GNSS integer-ambiguity search implements LAMBDA/MLAMBDA (Teunissen, 1995; Chang et al., 2005),
following the structure of RTKLIB 2.5.1 `src/lambda.c`; see `THIRD\_PARTY\_NOTICES.md` for the attribution
and the BSD-2-Clause license text.

```bibtex
@article{campos2021orbslam3,
  author  = {Campos, Carlos and Elvira, Richard and G{\\'o}mez Rodr{\\'i}guez, Juan J. and
             Montiel, Jos{\\'e} M. M. and Tard{\\'o}s, Juan D.},
  title   = {ORB-SLAM3: An Accurate Open-Source Library for Visual, Visual--Inertial,
             and Multimap SLAM},
  journal = {IEEE Transactions on Robotics},
  volume  = {37},
  number  = {6},
  pages   = {1874--1890},
  year    = {2021},
  doi     = {10.1109/TRO.2021.3075644}
}

@article{murartal2017orbslam2,
  author  = {Mur-Artal, Ra{\\'u}l and Tard{\\'o}s, Juan D.},
  title   = {ORB-SLAM2: An Open-Source SLAM System for Monocular, Stereo, and {RGB-D} Cameras},
  journal = {IEEE Transactions on Robotics},
  volume  = {33},
  number  = {5},
  pages   = {1255--1262},
  year    = {2017},
  doi     = {10.1109/TRO.2017.2705103}
}

@article{galvezlopez2012dbow2,
  author  = {G{\\'a}lvez-L{\\'o}pez, Dorian and Tard{\\'o}s, Juan D.},
  title   = {Bags of Binary Words for Fast Place Recognition in Image Sequences},
  journal = {IEEE Transactions on Robotics},
  volume  = {28},
  number  = {5},
  pages   = {1188--1197},
  year    = {2012},
  doi     = {10.1109/TRO.2012.2197158}
}

@inproceedings{kuemmerle2011g2o,
  author    = {K{\\"u}mmerle, Rainer and Grisetti, Giorgio and Strasdat, Hauke and
               Konolige, Kurt and Burgard, Wolfram},
  title     = {g2o: A General Framework for Graph Optimization},
  booktitle = {IEEE International Conference on Robotics and Automation (ICRA)},
  pages     = {3607--3613},
  year      = {2011},
  doi       = {10.1109/ICRA.2011.5979949}
}

@ARTICLE{9835150,
	author={Cvišić, Igor and Marković, Ivan and Petrović, Ivan},
	journal={IEEE Transactions on Robotics}, 
	title={SOFT2: Stereo Visual Odometry for Road Vehicles Based on a Point-to-Epipolar-Line Metric}, 
	year={2023},
	volume={39},
	number={1},
	pages={273-288},
	keywords={Cameras;Uncertainty;Location awareness;Trajectory;Robot vision systems;Feature extraction;Stereo vision;Online calibration;point-to-epipolar-line metric;road vehicle localization;stereo visual odometry},
	doi={10.1109/TRO.2022.3188121}}

@inproceedings{wenzel2020fourseasons,
  author    = {Wenzel, Patrick and Wang, Rui and Yang, Nan and Cremers, Daniel},
  title     = {4Seasons: A Cross-Season Dataset for Multi-Weather SLAM in Autonomous Driving},
  booktitle = {German Conference on Pattern Recognition (GCPR)},
  year      = {2020}
}

@article{li2026great,
  author  = {Li, Xingxing and Chen, Siqi and Xia, Chunxi and Wang, Xuanbin and
             Zhou, Yuxuan and Li, Shengyu},
  title   = {GREAT Dataset: A Multi-Sensor Raw Observation Dataset for High-Precision Urban Navigation},
  journal = {IEEE Transactions on Automation Science and Engineering},
  volume  = {23},
  pages   = {13330--13342},
  year    = {2026},
  doi     = {10.1109/TASE.2026.3715325}
}

@misc{Ramatschi2019GFZ,
  author    = {Ramatschi, Markus and Bradke, Markus and Nischan, Thomas and M{\"a}nnel, Benjamin},
  title     = {GNSS data of the global GFZ tracking network},
  year      = {2019},
  version   = {1},
  publisher = {GFZ Data Services},
  doi       = {10.5880/GFZ.1.1.2020.001},
  url       = {https://doi.org/10.5880/GFZ.1.1.2020.001},
  note      = {Data set, CC BY 4.0}
}
```

The epipolar point-to-epipolar-line visual front end follows SOFT2 by Cvišić et al. (2023),
"SOFT2: Stereo Visual Odometry for Road Vehicles Based on a Point-to-Epipolar-Line Metric"
(IEEE Transactions on Robotics, 39(1):273--288, 2023; DOI 10.1109/TRO.2022.3188121;
BibTeX key `9835150`); see `src/epipolar/epipolar\_vo.h` for the attribution note.

For Sophus, cite or acknowledge the Sophus library by Hauke Strasdat and Steven Lovegrove
([https://github.com/strasdat/Sophus](https://github.com/strasdat/Sophus)).  For the GREAT sequences,
cite Li et al. (2026) and follow the terms supplied by the dataset providers.

