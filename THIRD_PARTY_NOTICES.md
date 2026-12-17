# Third-party notices

GIO\_GVIL is a combined work that includes and links third-party open-source software.  The project as a
whole is distributed under the **GNU General Public License, version 3 or later** (`LICENSE`), because it
incorporates and links ORB-SLAM3, which is GPLv3.

This file is a notice and a compliance checklist, not legal advice.  If you plan a commercial or
closed-source distribution, have counsel review the obligations and the compatibility note for DBoW2 below.

## 1\. Components included in this repository

|Component|Version / snapshot|License|Location|Copyright|
|-|-|-|-|-|
|ORB-SLAM3|1.0, source files dated 2022-02-10|GPL-3.0-or-later|`thirdparty/orbslam3/`|© 2017-2021 Carlos Campos, Richard Elvira, Juan J. Gómez Rodríguez, José M. M. Montiel, Juan D. Tardós (University of Zaragoza); © 2014-2016 Raúl Mur-Artal, José M. M. Montiel, Juan D. Tardós|
|DBoW2|ORB-SLAM3's bundled copy|BSD-style, four conditions (see note)|`thirdparty/orbslam3/Thirdparty/DBoW2/`|© 2015 Dorian Galvez-Lopez|
|g2o|ORB-SLAM3's bundled copy|BSD-3-Clause|`thirdparty/orbslam3/Thirdparty/g2o/`|© 2011 Rainer Kuemmerle, Giorgio Grisetti, Hauke Strasdat, Kurt Konolige, Wolfram Burgard|
|Sophus|ORB-SLAM3's bundled copy|MIT|`thirdparty/orbslam3/Thirdparty/Sophus/`|© 2011-2017 Hauke Strasdat; © 2012-2017 Steven Lovegrove|
|OpenCV|4.6.0 (MSVC and MinGW builds)|Apache-2.0 (bundled components under `thirdparty/licenses/opencv/`)|`thirdparty/opencv/msvc/`, `thirdparty/opencv/mingw/`|© OpenCV team and contributors|
|Eigen|3.3.5|MPL-2.0; some modules BSD-3-Clause|`thirdparty/eigen/eigen3/`|© 2008-2017 Gael Guennebaud, Benoit Jacob, Jitse Niesen and contributors|
|Boost-compatible headers|project subset|BSL-1.0|`thirdparty/boost/boost/`|Project compatibility subset for the Boost interfaces used by DBoW2; license text in `thirdparty/licenses/`|
|GLFW|3.2.1 (MSVC) / 3.3.9 (MinGW)|zlib/libpng|`thirdparty/glfw/msvc/`, `thirdparty/glfw/mingw/`|© 2002-2006 Marcus Geelnard; © 2006-2019 Camilla Löwy|
|Ninja|1.12.1 (Windows x64 binary)|Apache-2.0|`thirdparty/ninja/ninja.exe`|© 2011 Google Inc. and Ninja contributors|

ORB-SLAM3's `Thirdparty` also contains its own modified copies of DBoW2, g2o and Sophus.  The copies are
part of the ORB-SLAM3 distribution; their upstream projects are credited in ORB-SLAM3's
`Dependencies.md`.

ORB-SLAM3 also incorporates these permissively licensed pieces inside its own `src/` and `include/`:

|Embedded component|Origin|License|
|-|-|-|
|`ORBextractor.cc`|modified from OpenCV `orb.cpp`|BSD|
|`PnPsolver.h`, `PnPsolver.cc`|modified EPnP by Vincent Lepetit|FreeBSD|
|`MLPnPsolver.h`, `MLPnPsolver.cc`|modified MLPnP by Steffen Urban (OpenGV)|BSD|
|`ORBmatcher::DescriptorDistance`|Stanford bit-twiddling hacks|public domain|
|`DBoW2/DUtils`, `DBoW2/DLib`|DLib/DUtils by Dorian Galvez-Lopez|BSD (covered by the DBoW2 license)|

These notices come from `thirdparty/orbslam3/Dependencies.md`; they are compatible with GPLv3 and are
preserved as part of the ORB-SLAM3 source distribution.

`thirdparty/orbslam3/` is an **unmodified upstream source subset**.  GIO's changes are in
`patches/orbslam3/overlay/` and are applied to a build-tree copy by CMake.  Those changed files are
derived from ORB-SLAM3 and are therefore also GPLv3.  The overlay is documented in
`patches/orbslam3/README.md`; GPLv3 section 5(a) change notices are kept in the files and in that README.

The only addition to the upstream **source files** is `Thirdparty/DBoW2/LICENSE.txt`, because the upstream
DBoW2 repository does not ship the license file its headers refer to.  GIO also adds `UPSTREAM.md`,
`README.upstream.md` and the license/notice files described below; these do not change the compiled
upstream code.

## 2\. Toolchain and runtime components (not vendored)

|Component|Version used|License|How it is used|
|-|-|-|-|
|OpenMP runtime|MSVC `/openmp:llvm` or platform OpenMP|compiler/runtime terms|SOFT2 feature matching loops|
|Windows SDK / MSVC runtime|build toolchain|Microsoft terms|Windows build and runtime DLLs|
|MinGW-w64 GCC runtime|GCC 13.2.0|GPL with runtime exception|Windows build and MinGW runtime DLLs|

The compiler, OpenMP runtime, Windows SDK and C/C++ runtime libraries are supplied by the build environment and are not copied into this repository.  Ninja, OpenCV, Eigen, GLFW and the Boost-compatible headers are vendored under `thirdparty/`; their license texts (and OpenCV's bundled third-party notices) are in `thirdparty/licenses/`.  If you distribute a binary, include the applicable notices and the Microsoft runtime terms in addition to GPLv3's source requirement.

### Algorithm references (not vendored, not a build dependency)

`src/gnss/lambda.h` is an independent C++/Eigen implementation of the LAMBDA reduction and MLAMBDA integer
search.  It follows the structure of RTKLIB 2.5.1 `src/lambda.c`
(`Copyright (c) 2007-2020 T. Takasu`, BSD-2-Clause).  No RTKLIB source is vendored and RTKLIB is not
required to build or run GIO\_GVIL.  The reference is recorded in the header and the RTKLIB license text is
kept in `thirdparty/licenses/RTKLIB-LICENSE.txt`.

The underlying algorithms are described by:

* P. J. G. Teunissen, “The least-squares ambiguity decorrelation adjustment: a method for fast GPS
integer ambiguity estimation,” *Journal of Geodesy*, 70, 65–82, 1995.
* X.-W. Chang, X. Yang and T. Zhou, “MLAMBDA: a modified LAMBDA method for integer least-squares
estimation,” *Journal of Geodesy*, 79, 552–565, 2005.

## 3\. GPLv3 compatibility

|Component|License|Compatible with GPLv3?|Note|
|-|-|-|-|
|ORB-SLAM3|GPL-3.0-or-later|Yes — same license family|The combined work must be GPLv3.|
|g2o|BSD-3-Clause|Yes|Permissive; keep copyright/license notice.|
|ORB-SLAM3's embedded ORBextractor / EPnP / MLPnP / DUtils|BSD / FreeBSD / public domain|Yes|Listed in `Dependencies.md`; keep the notices.|
|Sophus|MIT|Yes|Permissive; keep copyright/license notice.|
|OpenCV|Apache-2.0|Yes|Apache-2.0 is GPLv3-compatible; keep the license and notices.|
|Eigen|MPL-2.0|Yes|MPL-2.0 is GPLv3-compatible; file-level copyleft, keep Eigen source notices.|
|Boost|BSL-1.0|Yes|Permissive; keep the license text.|
|GLFW|zlib/libpng|Yes|Permissive; keep the notice.|
|Ninja|Apache-2.0|Yes|Apache-2.0 is GPLv3-compatible; keep the license and notices.|
|DBoW2|BSD-style with author notification|Yes in practice, with an extra obligation — see below|Keep the license and notify the author of redistribution.|
|RTKLIB (algorithm reference only)|BSD-2-Clause|Yes|Keep the copyright/license notice in `thirdparty/licenses/RTKLIB-LICENSE.txt`; no RTKLIB source is distributed.|

Apache-2.0, MPL-2.0, BSD, MIT, BSL-1.0 and zlib are all recognized as compatible with GPLv3.  The
Apache-2.0 patent/termination terms and the MPL-2.0 file-level source obligations remain in force for those
components; they do not change the license of GIO's own files.

### DBoW2 note

ORB-SLAM3's `Dependencies.md` says the bundled DBoW2 files are BSD licensed.  The upstream DBoW2 license
text, which is included in this repository, is a BSD-style license with four conditions.  Condition 3 is:

> The original author of the work must be notified of any redistribution of source code or in binary form.

That is an obligation on the distributor, not a restriction on the rights GPLv3 gives recipients.  GIO
keeps the full DBoW2 license and includes this notice.  **Before a public binary or source release, notify
the DBoW2 author** (contact details are on [https://doriangalvez.com](https://doriangalvez.com) and in the
[https://github.com/dorian3d/DBoW2](https://github.com/dorian3d/DBoW2) repository) and retain the notice in the distribution.

If your legal review treats the notification condition as an additional restriction under GPLv3 section 7,
the conservative alternatives are to obtain a waiver/relicensing from the DBoW2 author or replace DBoW2
with a different place-recognition library.  GIO does not claim to give legal advice on that question.

## 4\. What GIO changes in ORB-SLAM3

The overlay contains GIO's changes, including:

* MSVC/Windows portability: variable-length arrays in `MapPoint.cc` and g2o's sparse block matrix,
a generated g2o configuration, and a separate compatibility layer in `src/compat/orbslam3/`.
* Correctness for repeated runs: per-frame recomputation of ORB-SLAM3's static camera intrinsics.
* The sliding-window marginalization module used by `src/vio/vio\\\\\\\_window.cpp`
(`MarginalizationInfo`, `MarginalizationPrior`, factor Jacobians in `G2oTypes`).
* Optional GIO settings and diagnostics: parallax gate, map-reset switch, IMU initialisation controls,
scale refinement, loop roll/pitch gate, map/tracking accessors, monocular trajectory output.
* Diagnostic prints in the two-view initializer.

Defaults reproduce upstream behaviour unless a GIO configuration enables a change.  The full file list
and rationale are in `patches/orbslam3/README.md`.

## 5\. Compliance checklist for redistribution

1. Include the full `LICENSE` (GPLv3) and this `THIRD\\\\\\\_PARTY\\\\\\\_NOTICES.md`.
2. Include the license texts in `thirdparty/licenses/` (and the notices next to the vendored source).
3. Provide the **corresponding source** of the GPLv3 work, including `patches/orbslam3/overlay/` and the
build scripts needed to reproduce the binaries.  Publishing the repository at the corresponding
revision satisfies this for a source release; for a binary release, link to or ship that source.
4. Keep copyright notices and the GPLv3 change notices in the overlay.
5. Notify the DBoW2 author of redistribution as required by its condition 3.
6. The bundled OpenCV and Ninja trees include binaries; keep their licenses and `thirdparty/licenses/opencv/`.  If you ship MSVC/OpenMP runtime DLLs, include Microsoft's redistributable terms.
7. Keep the RTKLIB BSD-2-Clause notice when redistributing `src/gnss/lambda.h`; no RTKLIB source
is included.
8. Do not add restrictions that contradict GPLv3.  If you need a closed-source distribution, contact the
ORB-SLAM3 authors about their commercial license or replace ORB-SLAM3 and DBoW2 with components whose
licenses permit it.
9. The 4Seasons and GREAT datasets are **not** covered by this repository's license.  Do not redistribute
their images, bags, LiDAR, IMU or ground truth without checking the dataset terms.

## 6\. Full texts

* `LICENSE` — GPLv3 for GIO\_GVIL and its ORB-SLAM3-derived files
* `thirdparty/orbslam3/LICENSE` — upstream ORB-SLAM3 GPLv3
* `thirdparty/orbslam3/Thirdparty/DBoW2/LICENSE.txt` — DBoW2
* `thirdparty/orbslam3/Thirdparty/g2o/license-bsd.txt` — g2o
* `thirdparty/orbslam3/Thirdparty/Sophus/LICENSE.txt` — Sophus
* `thirdparty/opencv/msvc/LICENSE`, `thirdparty/opencv/mingw/LICENSE`, `thirdparty/licenses/OpenCV-LICENSE.txt` and `thirdparty/licenses/opencv/` — OpenCV and its bundled components
* `thirdparty/licenses/Eigen-COPYING.MPL2` and `Eigen-COPYING.BSD` — Eigen (MPL-2.0 and BSD-3-Clause modules)
* `thirdparty/licenses/Boost-LICENSE\\\\\\\_1\\\\\\\_0.txt` — Boost
* `thirdparty/licenses/GLFW-LICENSE.md` — GLFW
* `thirdparty/ninja/LICENSE.txt`, `thirdparty/licenses/Ninja-LICENSE.txt` — Ninja (Apache-2.0)
* `thirdparty/licenses/RTKLIB-LICENSE.txt` — RTKLIB algorithm reference
* `thirdparty/licenses/ORB-SLAM3-LICENSE.txt`, `DBoW2-LICENSE.txt`, `g2o-LICENSE-BSD.txt`,
`Sophus-LICENSE.txt` — duplicate reference copies

The software is provided “as is”, without warranty of any kind, to the extent permitted by the applicable
licenses.  Nothing in this notice is legal advice.
