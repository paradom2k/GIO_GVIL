# GIO_GVIL's ORB-SLAM3 overlay

`thirdparty/orbslam3/` is the **unmodified upstream ORB-SLAM3 1.0 source subset**.  GIO's changes are kept
here, in `overlay/`, and CMake applies them to a disposable copy in the build tree:

```
thirdparty/orbslam3/                 pristine upstream headers, sources and Thirdparty/
        +
patches/orbslam3/overlay/            files GIO changes or adds (same relative layout)
        =
<build>/thirdparty/orbslam3/         the source tree that is compiled
```

The checked-in `thirdparty/orbslam3` tree is never edited by the build.  The only addition to it is
`Thirdparty/DBoW2/LICENSE.txt`, because the upstream DBoW2 repository does not ship the license file its
own headers refer to.

`PATCHES.md` in this directory is the historical route-E engineering log.  It is useful background, but
it describes an earlier directory layout; the authoritative list of applied files is `overlay/`.

## What the overlay changes

### MSVC / Windows port

| File | Change |
| --- | --- |
| `src/MapPoint.cc` | variable-length array replaced by `std::vector` (`C2131` on MSVC) |
| `Thirdparty/g2o/g2o/core/sparse_block_matrix.hpp` | two GCC variable-length arrays replaced by `std::vector` |
| `Thirdparty/g2o/config.h` | CMake-generated g2o configuration, expanded for a standalone MSVC build |

The rest of the Windows/POSIX layer is **not** in this overlay.  It is GIO code and lives in
`src/compat/orbslam3/`: `unistd.h`, `usleep`, `M_PI`, `vasprintf`, the self-contained MD5 used by
`System.cc`, the no-op Pangolin header, the viewer stubs, and the Boost-serialization subset.

### GIO integration and correctness

| File(s) | Change |
| --- | --- |
| `include/Frame.h`, `src/Frame.cc` | recompute the static camera intrinsics and image bounds for every frame, so a UI session can run two different cameras; optional externally supplied keypoints for the corner-frontend A/B |
| `include/ORBextractor.h`, `src/ORBextractor.cc` | expose the descriptor pattern/orientation and accept externally supplied keypoints |
| `include/System.h`, `src/System.cc` | right-image keypoints and map/tracking diagnostics used by `gio_run`; empty-atlas guard; monocular trajectory writer enabled |
| `include/G2oTypes.h`, `src/G2oTypes.cc` | factor Jacobians used by the sliding-window marginalization |
| `include/MarginalizationInfo.h`, `src/MarginalizationInfo.cc`, `include/MarginalizationPrior.h` | Schur-complement marginalization module used by `src/vio/vio_window.cpp` |
| `include/Optimizer.h`, `src/Optimizer.cc` | optional marginalization, bias priors and velocity prior in ORB-SLAM3's local inertial BA |
| `include/Settings.h`, `src/Settings.cc` | read the optional `slam.*` settings keys; defaults reproduce upstream |
| `include/LocalMapping.h`, `src/LocalMapping.cc` | periodic scale refinement, stationary-reset switch, VIBA motion windows, stereo-inertial scale estimation, minimum keyframes |
| `include/Tracking.h`, `src/Tracking.cc` | `IMU.fastInit` read, preintegration tolerance from the IMU rate, map-reset switch, monocular parallax gate, relocalisation before IMU init, visual/inertial pose-tracking switch, scale-estimation switches, diagnostic getters |
| `include/LoopClosing.h`, `src/LoopClosing.cc` | configurable roll/pitch gate for inertial loops |
| `src/TwoViewReconstruction.cc` | diagnostic prints for rejected initialisations |
| `include/GnssAnchor.h` | route-E GNSS anchor support header; currently not referenced by the GIO runtime |

All **settings keys** in the overlay default to upstream behaviour unless a GIO configuration explicitly
asks for something else.  The Windows/portability fixes, the per-frame intrinsics correction and the
diagnostic prints are unconditional.  The overlay is a full-file mirror of the working tree, not a minimal
diff; this keeps the build deterministic and makes the provenance of every changed file explicit.

## Licensing

The files in `overlay/` are derived from ORB-SLAM3 and are distributed under **GPLv3**, like the rest of
the combined work.  See the repository's `LICENSE` and `THIRD_PARTY_NOTICES.md`.  The upstream files they
replace remain under their original ORB-SLAM3 copyright and license in `thirdparty/orbslam3/`.

When changing an overlay file, keep the existing GPL notice and add a short comment saying that GIO_GVIL
modified it and when.  GPLv3 section 5(a) requires modified files to carry prominent change notices.
