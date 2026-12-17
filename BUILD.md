# Building GIO_GVIL 1.0 from source

This tree targets **Windows x64** and can be built with two independent toolchains:

* **Route A - MSVC (Visual Studio 2022)**; this is the toolchain used for the shipped `bin/` bundle.
* **Route B - MinGW-w64 GCC 13.2.0**; builds the same `gio_run.exe` and `gio_ui.exe` against
  MinGW-built OpenCV and GLFW.

Both routes use CMake (3.20 or newer, Ninja generator recommended), C++14, and the same source tree.
The dataset is not included. CMake copies `thirdparty/orbslam3/` into the build directory and applies
`patches/orbslam3/overlay/` there, so the checked-in upstream tree is never modified.

## Toolchain configurations at a glance

|Item|Route A: MSVC|Route B: MinGW-w64 GCC|
|-|-|-|
|Compiler|Visual Studio 2022, MSVC 14.44, x64|GCC 13.2.0, `x86_64-posix-seh`|
|Compiler location|`vcvars64.bat` from the Visual Studio installation|the MinGW `bin` directory in `PATH`|
|CMake|CMake 3.20+ in `PATH`|same|
|Generator / Ninja|Ninja in `PATH`|Ninja in `PATH`|
|OpenCV|4.6.0, MSVC import libraries (`GIO_OPENCV_ROOT`)|4.6.0, MinGW import libraries and runtime DLLs (`GIO_OPENCV_ROOT`)|
|Eigen|3.3.5 headers (`GIO_EIGEN_ROOT`, `GIO_EIGEN_PARENT`)|same header-only Eigen|
|Boost|1.86 headers only (`GIO_BOOST_ROOT`)|same headers|
|GLFW (UI only)|3.2.1-compatible MSVC library (`GIO_GLFW_ROOT`)|3.3.9 static MinGW library (`GIO_GLFW_ROOT`)|
|OpenMP|`/openmp:llvm` (LLVM OpenMP runtime)|`-fopenmp` (libgomp)|
|Build directory|`build/` (or another local directory)|`build_mingw/`|
|Special flags handled by CMake|`/FI jo_compat.h`, `/bigobj`, `/STACK:67108864`, `/MAP`, `/O1` on three large TUs|`-include jo_compat.h`, `-fexceptions`, `-Wa,-mbig-obj`, `-Wl,--stack,67108864`, `dbghelp`, `gdi32`|

The compatibility layer in `src/compat/orbslam3/` supports both MSVC and MinGW-w64 GCC.

## Shared dependencies and CMake cache variables

The dependency locations depend on the reader's environment and must be supplied to CMake.  The
following cache variables are used:

|Cache variable|Must contain|Example value|
|-|-|-|
|`GIO_OPENCV_ROOT`|OpenCV include headers and import libraries matching the selected toolchain|`<path-to-opencv-install>`|
|`GIO_EIGEN_ROOT`|`Eigen/Core`|`<path-to-eigen-root>`|
|`GIO_EIGEN_PARENT`|directory containing an `eigen3/` subdirectory (g2o includes `<eigen3/Eigen/...>`)|`<path-to-ceres-include>`|
|`GIO_BOOST_ROOT`|Boost headers|`<path-to-boost-root>`|
|`GIO_GLFW_ROOT`|`include/GLFW/glfw3.h` and the GLFW library under `lib/`|`<path-to-glfw-root>`|

`-DGIO_BUILD_UI=OFF` skips GLFW and `gio_ui` entirely and builds only the headless `gio_run.exe`.
ORB-SLAM3, DBoW2, g2o and Sophus are vendored under `thirdparty/orbslam3/`; no ROS, Pangolin or OpenSSL
installation is required.

## Route A: MSVC (Visual Studio 2022)

Install the **Desktop development with C++** workload.  Run the commands from a
**x64 Native Tools Command Prompt for VS 2022**, or call that installation's `vcvars64.bat` first in
`cmd.exe`.

```bat
cd /d <repo-root>

set "TMP=%CD%\build\tmp"
set "TEMP=%TMP%"
if not exist "%TMP%" mkdir "%TMP%"

call "<path-to-vcvars64.bat>"

cmake -S . -B build -G Ninja -DCMAKE_BUILD_TYPE=Release ^
  -DGIO_OPENCV_ROOT="<path-to-opencv-install>" ^
  -DGIO_EIGEN_ROOT="<path-to-eigen-root>" ^
  -DGIO_EIGEN_PARENT="<path-to-ceres-include>" ^
  -DGIO_BOOST_ROOT="<path-to-boost-root>" ^
  -DGIO_GLFW_ROOT="<path-to-glfw-root>"

cmake --build build --target gio_run gio_ui -- -j 8
```

Replace `<repo-root>` with the repository root and each `<path-to-...>` placeholder with the
corresponding local installation path.  The resulting executables are `build\gio_run.exe` and
`build\gio_ui.exe`.  The direct CMake commands above are the portable build sequence; helper scripts
already present in the repository are optional examples.

Notes for the MSVC route:

* On some installations `vcvars64.bat` prints a DevShell module warning; `cl.exe` and `ninja.exe` are
  still configured and the build succeeds.  In PowerShell, run the whole sequence inside `cmd /c`
  because `call` is a `cmd.exe` builtin.
* `GIO_FAST_COMPILE=ON` compiles `vio_window.cpp`, `gio_gnss.cpp` and `gnss_prep.cpp` with `/Od` for fast
  iteration.  The default is `OFF`, which uses `/O1` on those three translation units to avoid extremely
  long MSVC compilation times with `/O2`.  The rest of the targets keep the release optimiser.
* Headless build:

```bat
cmake -S . -B build -G Ninja -DCMAKE_BUILD_TYPE=Release -DGIO_BUILD_UI=OFF
cmake --build build --target gio_run -- -j 8
```

* Before running a source build, add the OpenCV DLL directory and the LLVM OpenMP runtime directory to
  `PATH`, for example:

```bat
set "PATH=<path-to-opencv-install>\bin;<path-to-llvm-openmp-runtime>;%PATH%"
build\gio_run.exe --config conf\great_campus01_gli.conf --check-only
build\gio_ui.exe --self-test
```

## Route B: MinGW-w64 (GCC)

This route was tested with GCC 13.2.0 (`x86_64-posix-seh`) and CMake 3.31 using Ninja.  MSVC import
libraries cannot be linked by GCC, so OpenCV and GLFW must be built with the same MinGW toolchain
(OpenCV 4.6.0 in particular must be configured from a path without spaces, otherwise `windres` fails
on the RC version resource; a directory junction works).

Install the following outside the repository (paths depend on the reader's environment):

* toolchain: MinGW-w64 GCC 13.2.0 (`gcc`, `g++`, `windres`, runtime DLLs)
* Ninja
* OpenCV 4.6.0 built with the same MinGW toolchain (`include/`, `x64\mingw\lib\libopencv_*.dll.a`,
  `x64\mingw\bin\*.dll`)
* GLFW 3.3.9 built with MinGW (`include/GLFW/glfw3.h`, `lib\libglfw3.a`)

Configure and build from the repository root:

```bat
cd /d <repo-root>

set "PATH=<path-to-mingw-bin>;<path-to-ninja-bin>;%PATH%"
set "TMP=%CD%\build_mingw\tmp"
set "TEMP=%TMP%"
if not exist "%TMP%" mkdir "%TMP%"

cmake -S . -B build_mingw -G Ninja -DCMAKE_BUILD_TYPE=Release ^
  -DCMAKE_C_COMPILER=gcc -DCMAKE_CXX_COMPILER=g++ -DCMAKE_RC_COMPILER=windres ^
  -DGIO_OPENCV_ROOT="<path-to-mingw-opencv-install>" ^
  -DGIO_EIGEN_ROOT="<path-to-eigen-root>" ^
  -DGIO_EIGEN_PARENT="<path-to-ceres-include>" ^
  -DGIO_BOOST_ROOT="<path-to-boost-root>" ^
  -DGIO_GLFW_ROOT="<path-to-mingw-glfw-install>"

cmake --build build_mingw --target gio_run gio_ui -- -j 16
```

Helper scripts `build_mingw/configure.bat`, `build_mingw/build.bat` and `build_mingw/build_ui.bat`
mirror the configure/build steps; inspect and edit their dependency paths for your environment before
using them.  At run time the GCC runtime and MinGW OpenCV DLL directories must be on `PATH`:

```bat
set "PATH=<path-to-mingw-bin>;<path-to-mingw-opencv-install>\x64\mingw\bin;%PATH%"
build_mingw\gio_run.exe --config conf\great_campus01_gli.conf --check-only
build_mingw\gio_ui.exe --self-test
```

GCC-specific differences are handled in `CMakeLists.txt`: the compatibility header is force-included with
`-include` instead of `/FI`, the template-heavy ORB-SLAM3/g2o sources get `-fexceptions -Wa,-mbig-obj`,
OpenMP uses `-fopenmp` (libgomp) instead of `/openmp:llvm`, the stack is raised with
`-Wl,--stack,67108864` instead of `/STACK`, and `dbghelp` and `gdi32` are linked explicitly for the crash
handler and static GLFW.  `gio_files.cpp` includes `<cstring>` explicitly because GCC does not provide
`std::strlen` transitively.  `GIO_FAST_COMPILE` is MSVC-only; the MinGW path keeps `-O2`.

## Source layout

* `src/`, `thirdparty/`, `patches/` - source required by the build.
* `conf/` - run configurations.  The dataset paths inside them are environment-specific; edit those
  paths before running.
* `LICENSE`, `README.md`, `THIRD_PARTY_NOTICES.md`, `BUILD.md` - documentation and notices.
* `bin/` - prebuilt Windows x64 `gio_run.exe`, `gio_ui.exe` and runtime DLLs (MSVC bundle).
* `sol/`, `cloud/` - generated run outputs; they are ignored by git and are not needed to build.
* `convert/` - ROS-free Python converters for bag/KITTI/PCD/PLY/calibration/GNSS inputs; they need
  Python 3.10+, NumPy, OpenCV, `rosbags` and PyYAML.  See `convert/README.md`.

## Run the prebuilt bundle

The shipped `bin/` is self-contained for the MSVC toolchain: OpenCV and LLVM OpenMP DLLs are next to
the executables.  Run from the repository root so the relative `conf/` paths resolve:

```bat
bin\gio_run.exe --config conf\great_campus01_gli.conf --check-only
bin\gio_run.exe --config conf\great_campus01_gli.conf --duration 60
bin\gio_ui.exe
```

`gio_run` options: `--config`, `--check-only`, `--duration`, `--start-frame`, `--imu-time-shift`, `--out`,
`--then`, `--repo`.  The trajectory is written to `sol/<config stem>.txt`; LiDAR routes also write
`cloud/<config stem>_<timestamp>/map.pcd` plus `map.json`.

Dataset paths are **not** included.  Before a run, edit the relevant keys in the selected file:

* `bag`, `topic`/`bag_image_topic`, `right_topic`/`bag_image_topic_right` - stereo image bag;
* `images`, `images_right_dir` - image directories;
* `imu` - IMU bag/text file;
* `vocabulary` - ORB vocabulary;
* `lidar_dir` - LiDAR scan directory;
* `gnss_rover`, `gnss_base`, `gnss_nav` - RINEX observation/navigation files; `gnss_truth` - optional
  reference poses for external error evaluation only.  No trajectory or map branch reads it.

## Tests

Synthetic checks and diagnostics are separate CMake targets (no GREAT/4Seasons dataset needed):

```bat
cmake --build build --target vio_edge_test vio_window_test vio_lidar_test vio_highrate_test vio_marg_test ^
  pose_graph_4dof_test gnss_prep_check conf_reset_test bag_writer_test -- -j 8
```

Use `cmake --build build_mingw --target ...` for the MinGW build.  Run the test executables from their
build directory.  `gnss_prep_check` exercises the observation-level GNSS path (SPP bootstrap, robust
code-DD, phase-minus-code and batch ambiguity resolution); pass rover/base/nav RINEX paths and start/end
times to override its defaults.  `gio_ui.exe --self-test` checks the UI layout/hit tests.

## Common problems

* `OpenCV headers not found` - `GIO_OPENCV_ROOT` points at the wrong directory or at an OpenCV built for
  the other toolchain.
* `g2o cannot find eigen3/Eigen/Core` - `GIO_EIGEN_PARENT` must be the directory **containing**
  `eigen3/`, not the Eigen root itself.
* `gio_ui is skipped` - GLFW was not found under `GIO_GLFW_ROOT` (expected `include/GLFW/glfw3.h` and a
  library under `lib/`).
* `gio_ui.exe` fails with a DLL error - add the OpenCV DLL directory and, for MSVC, the LLVM OpenMP
  runtime directory to `PATH`; for MinGW add the MinGW `bin` directory and
  `<path-to-mingw-opencv-install>\x64\mingw\bin`.
* A run immediately fails at configuration parse - a `bag`, `imu`, `lidar_dir`, or GNSS path in the conf
  does not match the local dataset location.  Edit it.
* Linker fails on `TEMP`/`TMP` on MSVC - set both to a writable directory on the same drive as the build
  before configuring and building.
