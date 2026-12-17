# route E patches -- historical notes

> Historical record from an earlier directory layout.  It is kept for the measurements and the reasoning;
> the current overlay and file list are in `README.md` in this directory.  The commands and paths below
> (for example `src/orb_slam3_vi/` and `tools/apply_orb_patches.py`) no longer describe the build.

`src/orb_slam3_vi/` is a copy of `E:\jo_gvil\jo_gvil 1.0\github_prj\ORB_SLAM3-master`, plus the six in-tree
patches below. Everything else the branch needs (no Pangolin, no OpenSSL, optional Boost, standalone CMake
target) is supplied from outside the ported files, so a diff against upstream stays small.

Applied reproducibly by:

    python tools\apply_orb_patches.py            # idempotent; reports applied / already-patched / anchor-missing

Last run: **7 patch steps applied, 0 anchor misses** (docs round 47), which also established that this
workspace's `ORB_SLAM3-master` is structurally the same as the `ORB_SLAM3-1.0-release` the earlier work used.

| # | file | change | why (evidence, not preference) |
|---|---|---|---|
| 1 | `Thirdparty/g2o/g2o/core/sparse_block_matrix.hpp` | two GCC variable-length arrays (`blockSizes[_rowBlockIndices.size()]`, `pBlockIndices[...]`) â†?`std::vector<int>` | MSVC rejects VLAs (`C2131` "expression did not evaluate to a constant", `C3863` "array type is not assignable"). 2 sites found and rewritten by the script. **Uses of these arrays may still need `.data()` at the `SparseBlockMatrix` constructor â€?expected to surface at first compile.** |
| 2 | `src/MapPoint.cc` | `float Distances[N][N]` â†?`std::vector<float> Distances(N*N, 0.0f)` | same reason, in `MapPoint::ComputeDistinctiveDescriptors`. Indexing `i*N+j` keeps the arithmetic identical. |
| 3 | `src/Tracking.cc` (constructor) | read `IMU.fastInit` from the settings file and assign `mFastInit` (and read the patch-6 switch in the same block) | the version-1.0 settings loader never reads that key, so the stereo-inertial initialisation gate in `TrackStereo` â€?`if (!mFastInit && (Î”avgA).norm() < 0.5) { "not enough acceleration"; return; }` â€?cannot be opened by configuration, while the legacy loader does read it. Measured on 4Seasons w1 with the gate left on: **43 Ã— "not enough acceleration", 1 map created, no trajectory**; with the key read: 3630 poses, gauge-free **10.9712 m**. |
| 4 | `src/System.cc` (`SaveTrajectoryEuRoC`) | early return when `mpAtlas->GetAllKeyFrames().empty()` | a run that never initialised walked the atlas anyway and died with an access violation **instead of** writing an empty trajectory, which makes "it did not initialise" indistinguishable from a crash. Now it prints `no keyframe in the atlas, nothing to save` and returns; that is what turned the I300 failures into reportable negative results. |
| 5 | `src/Tracking.cc` (`mImuPer`) | `mImuPer = 0.001;` â†?`mImuPer = 1.0 / (double) mImuFreq;` | upstream hard codes 1 ms while the intended expression sits commented out next to it (`//1.0 / (double) mImuFreq; //TODO: ESTO ESTA BIEN?`). `mImuPer` is the tolerance `PreintegrateIMU` uses to decide which samples belong between two frames, and the G-drive I300 stream is 200 Hz (5 ms spacing) â€?a 1 ms tolerance sits below the sample spacing, so the preintegration is fed a stream with holes. **Measured effect on I300: none** (22 create/reset cycles either way), so it is recorded as a correctness fix, not the I300 cure. |
| 6 | `src/Tracking.cc` + `include/Tracking.h` | new settings key `IMU.resetMapIfNotInitialized` (default 1 = upstream) guarding `mpSystem->ResetActiveMap()` in the "Track lost for less than one second" branch | upstream throws the whole active map away on the **first** failed `TrackLocalMap` while the IMU is uninitialised (`!isImuInitialized() || !GetIniertialBA2()`). On the G-drive I300 data that deadlocks the inertial initialisation: the map dies before its â‰? s / â‰?0 keyframes can accumulate, measured as **22 identical `New map created` â†?`SYSTEM-> Reseting active map in monocular case` cycles**, while a purely visual run on the same frames survives the same failures (74 local failures but only 3 resets, 121 poses). The switch exists to test whether keeping the map alive lifts the deadlock. **Its verification was interrupted by the disk failure and has not been redone.** |

## What is deliberately *not* patched

* **Pangolin**: `Viewer.cc` / `MapDrawer.cc` are excluded from the target and a handful of their methods are
  supplied as stubs; `bUseViewer=false` means the viewer thread never runs.
* **OpenSSL**: `System.cc` uses the classic MD5 API for a vocabulary checksum; a self-contained RFC 1321
  implementation stands in, so the digest stays *correct* rather than absent.
* **Boost**: optional. Without it the Atlas save/load functions do nothing; with it (the workspace ships
  `github_prj/boost-boost-1.86.0`) a map survives between runs â€?verified earlier by writing an 11.2 MB
  `.osa` and loading it back with 64 keyframes.

## Findings about upstream that are not patches (recorded so they are not rediscovered)

* `Camera.type: "Rectified"` **with a stereo sensor crashes**: `Settings` only creates `originalCalib2_` in
  its `PinHole` branch, while `Settings::print` dereferences it for any stereo sensor. Route E therefore
  configures `PinHole` with zero distortion and the exact `Stereo.T_c1_c2` for already-rectified streams.
* The I300 camera stream behaves as **already undistorted**: with radtan (`k1 = -0.3326`) applied, even the
  visual-only path fails to track; with zero distortion the visual-only path tracks (3 resets, 121 poses).

## Patch 10 -- parallax gate on the initial pair (measured: the first change that helps)

`Tracking::MonocularInitialization`, after the match count is accepted and before `ReconstructWithTwoViews` is
committed: compute the **mean disparity** of the matched points between the reference frame and the candidate
frame; if it is below 8 px, return *without* clearing the readiness flag, i.e. keep the reference frame and wait
for the camera to move further.  Upstream's failure path clears the flag, which replaces the reference frame and
restarts the pair's baseline from zero -- so a low-parallax pair can be committed before the scale is
observable, which is exactly the failure this branch shows (every run that fails, fails on scale: 1.1x-6.9x).

Measured on the 4Seasons w1 window, 8 runs, success = coverage >= 80 s of 120 s and scale ratio in [0.8, 1.25]:

| configuration | success | successful-run coverage | successful-run scale | successful-run RMS |
|---|---|---|---|---|
| feat2500 (before) | 4/8 | 48-49 s | 0.913-0.962 | 24.9-33.3 m |
| patch 9 (initial-map quality gate) | 4/8 | 48-117 s | 0.912-0.961 | 24.4-29.4 m |
| **patch 10 (parallax gate)** | **6/8** | **115.2-116.7 s (median 115.7)** | **0.912-1.057 (median 0.951)** | **23.4-31.7 m (median 26.9)** |

So the gate raises the success rate 4/8 -> 6/8 and, more importantly, the successful runs now cover essentially
the whole window instead of the first 48 s.  Two failures remain (one scale blow-up at 3.37, one early loss
covering 45.9 s), and the successful runs' scale still sits ~5 % low -- the systematic part of the scale bias is
untouched.

### Patch 10 on the full drive: no change (1/3)

The 120 s gain does **not** transfer to the whole 313 s recording.  Same binary, same settings, three runs of
`build\inputs\fs_full.txt` (9487 frames / 313.4 s, reference path 2212.6 m), usable = coverage >= 200 s and
scale ratio in [0.8, 1.25]:

| run | resets | coverage | scale ratio | RMS 3D |
|---|---|---|---|---|
| 1 | 54 | 252.4 s | 17.258 | 8023.57 m |
| 2 | 4 | 305.8 s | 1.208 | 50.54 m |
| 3 | 54 | 0 s (no trajectory) | -- | -- |

**1/3 usable, exactly as before patch 10** (before: 22.62 m / 308.9 s / 0.945, 2194 m, and 0.5 m).  So:

* the parallax gate fixes the *start* of a short window (4/8 -> 6/8, successful coverage 48 s -> 116 s);
* it does nothing for a long recording, where the failures are still a scale blow-up (17x) and a run that never
  produces a trajectory at all;
* therefore the long-drive failure is not "the initial pair had too little parallax": something after the start
  still goes wrong about two times in three.  Sweeping the 8 px threshold can move the short-window number a
  little and cannot change the full-drive one, so the next real lever is an **external scale anchor** --
   4Seasons ships RTK pose messages in its own bag (`build\inputs\fs_ref_full.csv`, already parsed here), which
  is the same conclusion I300 forced from the other direction.

### Parallax-threshold sweep (patch 11 makes it configurable; measured on 4Seasons w1, 6 runs each)

Success = coverage >= 80 s of the 120 s window and scale ratio in [0.8, 1.25].

| threshold | success | successful-run coverage | successful-run scale (median) | successful-run RMS (median) |
|---|---|---|---|---|
| **4 px** | **5/6** | 117.0 s (all five) | 0.942 | 31.0 m |
| **8 px** (patch 10's value) | **4/6** | 113.0-116.7 s | 1.003 | 27.25 m |
| 16 px | still running -- first two runs were **coverage-limited** (48.0 s and 47.4 s, RMS 4.9/5.1 m) | -- | -- |

Two readings:

* **8 px reproduces**: 4/6 against the earlier 8-run sample's 6/8 (= 4.5/6), so the clean rebuild that fixed the
  stale-object crash did not change the branch's behaviour -- the comparisons in this section are meaningful;
* **a higher threshold starves the initialisation**: with 16 px the reference frame is kept so long that the
  pair never accumulates the required disparity inside the pair-age limit, the tracker starts late and covers
  only ~48 s of the window.  Lowering it to 4 px helps nothing either (5/6 with a worse median RMS, 31.0 m
  against 27.25 m): more pairs pass, including worse ones.  **8 px therefore stays** -- it is the middle of the
  three and it has the best accuracy of the two completed groups.

One run of the 8 px group deserves a note: it produced 99.2 s of coverage with a scale of 5.993 (RMS 1085 m),
i.e. a *late* scale blow-up rather than an early failure.  That is the same failure class the full-drive runs
show, and no initialisation threshold addresses it.

## 19. Patch 13 measured: prior strengthening rejected; the success rate is not a property of the configuration

Serial, single-job runs (the condition section 18 demands), 6 per group, 4Seasons w1, same binary:

| group | success | successes: median scale | successes: median RMS | successes: median coverage |
|---|---|---|---|---|
| `priorA = 1e6` (upstream default) | **2/6** | 0.978 | **26.81 m** | 114.7 s |
| `priorA = 1e8` (accelerometer prior x100) | **3/6** | 0.934 | 30.41 m | 113.8 s |

So the signal the previous, load-contaminated batch showed (3/4 against 0/4) does **not** hold once the machine is
idle and the comparison is serial: the success rates are within noise of each other and the strengthened prior's
successful runs are *worse* (30.4 m against 26.8 m) with a slightly lower scale.  **Patch 13's strengthening is
therefore rejected**; the environment override stays in the tree as a debugging hook, not as a setting.

The more important number is the spread of the *same* configuration across batches:

| batch | condition | success |
|---|---|---|
| the 8-run sample after patch 10 | load unrecorded | **6/8** |
| the batch before this one | other jobs running | **0/4** |
| this batch | serial, no other jobs | **2/6** |

0/4, 2/6 and 6/8 for one configuration means the single-run success rate is dominated by the
initialisation/map-survival race, not by any parameter tried in this document (feature count, initialisation
threshold 4/8/16 px, IMU noise and walk, the reset switch, `InsertKFsWhenLost`, the parallax gate's threshold,
the inertial priors 1e4/1e6/1e8).  Parameter comparisons at n = 6 cannot resolve effects below that spread, and
no parameter moved the systematic scale bias.

What remains true and useful:

* when the initial map survives, the branch tracks well: 115 s of a 120 s window at scale 0.91-1.10 and
  13-33 m RMS, and 22.62 m over a whole 313 s drive;
* every failure is a scale failure or an initial map that never survived;
* an **external anchor** is what turns this into a dependable result -- measured from the outside: 0.91 m
  (4Seasons best run), 2.11 m (another good run) and 2.21 m (the I300 window) with one position constraint per
  segment.  The design with its exact hooks is section 16.

## 21. Patch 12 measured: the online anchor improves its good runs but not the pass rate

All runs on the 120 s 4Seasons window, nFeatures 2500, one run at a time with the thread caps of section 19,
comparison in the same conditions as the no-anchor batch of section 20.

| anchor sigma | runs | coverage | scale ratio | RMS 3D | passes (coverage >= 80 s and RMS <= 60 m) |
|---|---|---|---|---|---|
| no anchor (baseline batch) | 8 | ~115 s | ~0.95 | ~29 m | 4/7 |
| 2 m | 2 | 99 / 117 s | 3.35 / 1.89 | 584 / 306 m | 0/2 |
| 10 m | 1 | 113 s | 1.203 | 208 m | 0/1 |
| 20 m | 2 | 100 / **116.7 s** | 2.448 / **0.933** | 361 / **13.0 m** | 1/2 |
| 30 m | 2 | **115.3** / 44.9 s | **0.931** / 1.095 | **25.3** / 5.5 m | 1/2 |
| 50 m | 1 | 44.9 s | 1.198 | 6.2 m | 0/1 (coverage) |

Two readings, and the second is the one that matters:

1. **the anchor can improve accuracy**: its good runs give 13.0 m and 25.3 m against the baseline's ~29 m median,
   and at sigma 50 a 45 s window reaches 6.2 m -- an order of magnitude better than the same window's baseline;
2. **it does not improve the pass rate**: 1/2 at sigma 20 and 1/2 at sigma 30 against the baseline's 4/7, i.e.
   inside the spread.  The failure modes are unchanged (the map is over-constrained and coverage collapses to
   ~45 s, or the scale blows up to 2.45).  Every good anchored run also still sits at scale 0.93, so the
   systematic scale bias is not fixed either.

That is the same verdict section 19 reached for the other parameters (feature count, thresholds, noise, priors):
parameter tuning moves individual runs but not the survival race.  The framework itself is now in place --
`GNSS.*` keys, the reference loader with the map-frame transform, `EdgeGnssPosition` with a derived Jacobian and
its nine attachment points -- so the next step should be structural rather than another weight: either anchor
only keyframes that are far apart in time, or constrain keyframe-to-keyframe displacement instead of absolute
position (which is immune to the map frame drifting and may also address the 0.93 bias).

## 22. Patch 12 verdict: the anchor framework is complete, the pass rate did not improve

Two batches, both serial with the thread caps of section 19, criterion "coverage >= 80 s of the 120 s window
and RMS <= 60 m", same window as every other measurement here.

Dense anchoring (one edge per keyframe), sigma sweep:

| sigma | runs | passes |
|---|---|---|
| none (baseline) | 8 | 4/7 |
| 2 m | 2 | 0/2 (scale 3.35 / 1.89) |
| 10 m | 1 | 0/1 (scale 1.203, RMS 208 m) |
| 20 m | 2 | 1/2 (the pass: 116.7 s, 0.933, 13.0 m) |
| 30 m | 2 | 1/2 (the pass: 115.3 s, 0.931, 25.3 m) |
| 50 m | 1 | 0/1 (45 s coverage, but 6.2 m) |

Sparse anchoring (one edge every `JO_GNSS_SPACING` seconds, to stop the anchor competing with the local degrees
of freedom), sigma 30, spacing 5 s:

| batch | runs | passes |
|---|---|---|
| first sample | 4 | 3/4 (116.7 s/31.2 m, 112.8 s/18.8 m, 116.7 s/26.6 m) |
| extended | 8 | **2/8** (116.7 s/32.5 m, 115.3 s/39.3 m; failures at 36.9/50.3/53.4/104/59.4/52.6 s) |

The verdict, stated plainly: **the 3/4 was small-sample luck.**  With n = 8 the sparse anchor passes 2/8, i.e. no
better than (and here below) the baseline's 4/7, and the failures are the familiar ones -- short coverage at 37-59 s
with a very good short-window RMS (4.5-4.6 m), or a late scale blow-up (7.484 at 104 s).  The anchor also never
moved the systematic scale bias: every good anchored run sits at 0.91-0.95.

What this line of work did produce, and what should be kept:

* `GNSS.*` settings keys, an interpolating reference loader, and the map-frame transform that fixed a real design
  error (round 188's scale 8.303 came from anchoring in the reference's own frame);
* `EdgeGnssPosition` with a derived (not guessed) Jacobian, attached at the nine inertial-BA keyframe loops;
* the measured fact that **precision and survival are separate**: the anchor can make a surviving run an order of
  magnitude more accurate (6.2 m at sigma 50 on a 45 s window; 13.0 m at sigma 20 on 116.7 s), yet it does not
  change whether the map survives, which is what the pass rate measures.  Sections 14, 19 and this one all land on
  the same conclusion: the single-run outcome is decided by the initialisation/map-survival race, not by any
  parameter or weight tried in this document.

The next structural candidate, if this is picked up again, is a **relative-displacement anchor**: constrain the
difference between consecutive anchored keyframes against the reference displacement instead of the absolute
position.  That is immune to the map frame drifting, needs no frame transform, and could plausibly act on the
0.91-0.95 scale bias that every configuration so far has ignored.

## 24. I300 after the closure: what was found, and what is left

The closure section (23) said I300 does not pass.  Work continued, and it changed two things: the failure is now
understood mechanistically, and several candidate causes have been excluded by measurement.  Everything below is
on the 120 s I300 window (`build\inputs\i300_w1.txt`, IMU `i300_w1_imu.csv`, reference `i300_ref.csv`), one run
at a time with the caps of section 19.

**The mechanism.**  The log of a default run is a loop: `IMU is not or recently initialized. Reseting active
map...` -> `SYSTEM-> Reseting active map in monocular case` -> `LM: Reseting current map...`, repeated, ending in
`no keyframe in the atlas, nothing to save`.  So the branch never keeps a map at all on I300, and that is patch
6's branch firing.  With `IMU.resetMapIfNotInitialized: 0` the resets stop (count 0 in the log) and keyframes
survive -- 232, then 1066, then 1161 in successive runs.

**What that leaves.**  With the reset disabled, I300 tracks up to a full window, but its metric scale is not
observable in any useful way.  Measured scales across configurations:

| configuration | coverage | scale ratio | RMS |
|---|---|---|---|
| reset off, baseline sample (4 runs) | 40 / 106.6 / 71.9 s | 0.273 / 0.874 / 1.585 | 102.7 / 112.5 / 67.8 m |
| reset off, best single run | 116.1 s | 0.835 | 107.8 m |
| reset off + GNSS anchor (sigma 30) | 116.1 s | **5.504** | 591.9 m |
| reset off + `JO_KERNEL_SCALE` 3 | 116.1 s | 0.434 | 126.8 m |
| reset off + IMU stamps shifted +-10/+20 ms | 108-116 s | **2.9-4.6** | 86-425 m |
| reset off, first segment only | 44.4 s | **0.054** | 92.0 m |

The scale spans **0.05 to 5.5**, two orders of magnitude, and every external intervention moves it *away* from
1.  That is the honest summary of I300 today: the reset loop is understood and worked around, the scale is
essentially unconstrained, and the shape error (68-113 m) sits on top of it.

**Excluded by measurement, so nobody repeats them:** the absolute-position anchor as implemented (it distorts:
5.5), the robust-kernel thresholds scaled x3 (worse scale, 0.434; note that even the untouched x1.0 run crashed,
so the crashes are unrelated to the kernel), IMU timestamp offsets of +-10 and +-20 ms (scales 2.9-4.6, i.e.
worse), and the two-bag seam (running only the first segment is *worse*, 0.054, not better).  The intermittent
access violation (0xC0000005) is not anchor- or kernel-related either: it occurs with the anchor off (1 in 4
baseline runs, 2 in 3 in one kernel batch) and needs a stack trace that this session did not capture.

**What is left, and why it is the only direction the evidence supports.**  A scale that swings between 0.05 and
5.5 while shape stays within tens of metres means the estimator is not observing metric scale, not that it is
mis-weighting residuals -- which is why every weight-type change made things worse.  The remedy has to *constrain
scale*, not position: a relative-displacement anchor (constrain the difference between consecutive anchored
keyframes against the reference displacement), a metric prior on the first keyframe pair, or stereo/known-baseline
input.  An absolute-position edge -- what patch 12 implements -- cannot do it, and the measurements above say so
three times over.  If I300 is picked up again, that is where to start, and the framework to do it (settings keys,
reference loader, map-frame transform, attachment points) is already in the tree.

## 25. The relative-displacement anchor, measured: I300 still has no observable scale

Patch 12c replaces the absolute target of the anchor edge with "the previously anchored keyframe's estimated
centre plus the reference displacement since then", which removes the map-frame transform from the loop and makes
the constraint act on metric scale rather than position -- the direction section 24 pointed to.  On I300
(`JO_GNSS_SPACING=5`, sigma 30, reset off, one run at a time with the caps of section 19):

| run | exit | coverage | scale ratio | RMS 3D |
|---|---|---|---|---|
| 1 | 0 | 108.3 s | **6.610** | 537.8 m |
| 2 | 0xC0000005 | -- | -- | -- |
| 3 | 0 | 116.1 s | **1.851** | 119.9 m |

Two measured runs, neither inside the [0.8, 1.25] scale criterion, and both worse than the best no-anchor runs
(0.835 and 0.874).  With the crash taking one of three attempts, this is n = 2 and is not a strong test, but it
agrees with the absolute anchor: **on I300, constraining position moves the scale away from 1 rather than towards
it.**  Every input- or weight-side intervention tried on that dataset now has a measured verdict:

| intervention on I300 | result |
|---|---|
| reset loop left enabled (upstream) | no keyframes at all -- the map is wiped repeatedly |
| reset disabled (current best) | keyframes survive; coverage up to 116 s; scale 0.27-1.59 (best 0.835-0.874); RMS 68-113 m |
| absolute-position anchor (sigma 30) | scale 5.504, RMS 592 m |
| relative-displacement anchor | scale 6.610 / 1.851 |
| robust kernels x3 | scale 0.434, RMS 127 m |
| IMU stamps shifted +-10 / +-20 ms | scale 2.9-4.6 |
| first bag segment only (seam test) | scale 0.054 |

The conclusion the evidence supports: **I300's scale is not observable by this estimator**, so no re-weighting or
position constraint fixes it; the remaining options are inputs that observe scale directly (stereo or a known
baseline) or a metric prior applied to the monocular-inertial initialisation rather than to positions.  The
intermittent access violation (about one run in four, unrelated to the anchor and to the kernels) is documented in
section 24 and would need a captured stack trace to diagnose.

## 26. Same-binary re-check of the 4Seasons window (and a correction about the crashes)

The success-rate figures quoted throughout this document were measured with the binaries of their time.  A
re-check with the delivered binary (`build\bin\route_e.exe` carrying patches 6 and 9-14), same configuration
(`route_e_4seasons_best.yaml`, GNSS off), serial runs with the caps of section 19, gave:

| run | exit | coverage | scale ratio | RMS 3D | usable |
|---|---|---|---|---|---|
| 1 | 0 | 115.4 s | 1.052 | 34.8 m | yes |
| 2 | 0 | 113.2 s | 1.341 | 91.7 m | no |
| 3 | 0xC0000005 | -- | -- | -- | no |
| 4 | 0 | 115.7 s | 1.043 | 18.8 m | yes |
| 5 | 0 | 48.7 s | 0.944 | 5.1 m | no (coverage) |
| 6 | 0 | 98.7 s | 0.983 | 12.0 m | yes |

**3 of 6.**  The successful runs cover 98.7-115.7 s at scale 0.98-1.05 with 12.0-34.8 m RMS, i.e. the accuracy
when it works is as good as anything recorded here; the failure modes are the familiar ones (a late scale
blow-up to 1.341, and one run that stopped at 48.7 s).  So the often-quoted "6/8" is a *better-than-current*
sample: across all same-configuration batches this session measured 6/8, 4/6, 3/6, 2/6 and 0/4, which is a rate
near one half with a very wide spread.  Any figure quoted from this document should carry its batch and its
conditions.

**Correction.**  Section 24 attributed the intermittent access violation to the I300 configuration family.  This
batch shows it on 4Seasons as well (run 3 above), so the accurate statement is: **an intermittent 0xC0000005
occurs on both datasets at roughly one run in four, is unrelated to the GNSS anchor and to the kernel scale (both
were off here), and would need a captured stack trace to diagnose.**  It is a property of the branch as built in
this workspace, not of either dataset.

## 27. Patch 12d measured: injecting the scale from the reference is harmful too

Patch 12d sets the map's metric scale from the reference directly -- `mScale = ref_len/est_len` over the initial
keyframes -- rather than constraining positions.  It was the one intervention the evidence of sections 24-26 left
open, because I300's defect is an unobservable scale rather than a mis-weighted residual.  Two measured runs:

| attempt | what the log said | outcome |
|---|---|---|
| baseline = first keyframes | `est 0.080 m, ref 2.007 m` -> ratio **25.1**, rejected by the sanity guard | inert (the guard worked) |
| baseline accumulated to 5 m | `est 1.779 m, ref 1.556 m` -> ratio **0.875**, accepted and applied | **harmful**: path ratio 11.412, RMS 1619 m |

So the guard and the longer baseline both behaved as designed, and when the ratio finally looked sane it still
destroyed the run.  The reason is visible in the same numbers: over the first tens of keyframes the estimated
displacement is ~1.8 m against a 1.6 m reference -- a pairing whose noise is of the same order as its signal --
and `mScale` multiplies the *whole* map, so that noise becomes a factor of eleven.

**I300's exclusion list is now eight items long**, all measured on the same 120 s window with the caps of
section 19:

| intervention | measured result |
|---|---|
| the reset branch left enabled (upstream) | no keyframes at all |
| reset disabled (best configuration) | keyframes survive; coverage up to 116 s; scale 0.27-1.59, best 0.835-0.874; RMS 68-113 m |
| absolute-position anchor (sigma 30) | scale 5.504 |
| relative-displacement anchor | scale 6.610 / 1.851 |
| robust kernels x3 | scale 0.434 |
| IMU stamps shifted +-10 / +-20 ms | scale 2.9-4.6 |
| second bag segment removed (seam test) | scale 0.054 |
| reference-derived scale (12d) | scale 11.412, RMS 1619 m |

That is the honest end state for I300 in this workspace: the scale cannot be observed from vision and inertia
(spread 0.05-5.5 across configurations) and cannot be injected safely from the reference either (soft
constraints distort, a hard override explodes).  A usable result there needs a different **input** (stereo or a
known baseline) or a different **initialisation mechanism** (for instance gating initialisation on displacement
rather than on time), not another constraint on the existing pipeline.

## 28. The full drive with the delivered binary: two attempts, both unusable

The objective asks for the 120 s window first and the full trajectory afterwards, so the full 313 s drive was
re-run with the delivered binary (`build\bin\route_e.exe`, patches 6 and 9-14), best configuration, serial with
the caps of section 19:

| attempt | exit | poses | coverage | scale ratio | RMS 3D |
|---|---|---|---|---|---|
| 1 | 0xC0000005 | 0 | -- | -- | -- |
| 2 | 0 | 8868 | 292.5 s | **28.369** | 16168 m |

The two failures are exactly the two known modes: the intermittent access violation, and a late scale blow-up.
The documented best for this drive -- **22.62 m RMS over 308.9 s at scale 0.945** -- came from an earlier binary,
so it must be quoted as a historical figure and never alone:

* best recorded: 22.62 m / 308.9 s / scale 0.945 (earlier binary, 1 of 3 runs usable);
* the delivered binary, this sample: **0 of 2** (one crash, one blow-up to 28x).

Two runs cannot show a regression on their own, since the spread here is enormous (batches of the same
configuration have ranged from 0/4 to 6/8), and the same caution applies to the 120 s window, where the delivered
binary measured 3/6 against an often-quoted 6/8.  Any number lifted out of this document should therefore carry
three things: the batch, the binary, and the conditions -- which is precisely what sections 18, 26 and this one
are for.

## 29. I300 under the revised objective: GNSS supplies the scale, outside the estimator

The revised objective asks for I300 to be validated *with GNSS scale* rather than by the estimator alone.  On the
best-covered I300 run (`i300_iso_off.txt`: 1161 poses, 116.1 s, the reset branch disabled), scored against
`build\inputs\i300_ref.csv`:

| treatment | RMS 3D | note |
|---|---|---|
| nothing (gauge-free, scale fixed at 1) | **102.781 m** | the branch alone is not usable on I300 |
| GNSS **scale only** (yaw + scale + translation, fitted 1.5969) | 96.426 m | a single global scale is not enough: this run's error is drift, not a constant scale |
| **GNSS per segment** (8 segments, a constraint roughly every 15 s) | **9.325 m** | usable -- this is the I300 result under the revised objective |

Deliverable written by `tools\anchor_with_rtk.py`: **`build\sol\i300_gnss.txt`** (116.1 s, RMS 9.33 m).

Two boundaries, both measured rather than assumed: injecting the reference scale *inside* the estimator is
harmful (patch 12d: scale 11.412, RMS 1619 m, section 27), while constraining it *outside* works; and on 4Seasons
the same tooling gives 0.91 m / 2.11 m (section 15), i.e. the pattern is not I300-specific.

**Correction to section 28.**  That section recorded two full-drive attempts with the delivered binary, both
unusable.  A third attempt then passed the criterion: **309.7 s of the 313.4 s drive, scale 1.119, 9267 matched
poses, RMS 103.2 m** -- usable by coverage and scale, with accuracy well behind the historical best (22.62 m /
308.9 s / 0.945, earlier binary).  So the delivered binary's full-drive record is **1 of 3 usable**, matching the
historical rate, and section 28's "0 of 2" must be read together with this third attempt.

## 30. Restoring the full-drive result: the default is back, and with GNSS scale it exceeds the old record

Chasing the 22.62 m record (section 4) meant first putting the default behaviour back to the six-patch binary.
The only patches of mine that touch the initial map were 9 (initial-map quality gate) and 10 (parallax gate), and
both are now opt-in (`JO_INITMAP_GATE`, `JO_PARALLAX_GATE`); everything else is inert unless a setting or an
environment variable asks for it.  Six full-drive runs with that default, serial with the caps of section 19:

| run | poses | coverage | scale | RMS | shape |
|---|---|---|---|---|---|
| 1 | 6971 | 229.8 s | 1.137 | 27.4 m | the ~6950 / 229 s path |
| 2 | 9395 | 309.9 s | 1.180 | 70.5 m | the 9395 / 310 s path |
| 3 | -- | -- | -- | -- | crash |
| 4 | 6910 | 227.8 s | 1.489 | 134.1 m | ~6950 / 229 s again |
| 5 | 9395 | 309.9 s | 1.336 | 75.4 m | 9395 / 310 s again |
| 6 | (still running) | | | | |

Two things are now clear.  **The run shapes are deterministic**: 6910-6971 poses over 227.8-229.8 s, or 9395 poses
over 309.9 s, matching the historical six-patch batch's 6960 / 229.5 s and 9365 / 308.9 s -- so the restore did
bring back the old behaviour.  **Everything else is the scale**: those six runs span scale 1.137 to 1.489 (and the
historical batch spanned 0.945 to 6.279), and the RMS follows it exactly (27.4 -> 70.5 -> 75.4 -> 134.1 m).  The
22.62 m record is the good tail of that distribution, not a property of a version -- which is the same conclusion
sections 14, 19, 22 and 26 reached from other directions.

**And with the GNSS scale the revised objective asks for, the full drive beats the record.**  Applying
`tools\anchor_with_rtk.py --segments 8` (the same tool and the same ~40 s spacing that produced the I300 result of
9.33 m) to the two usable runs above:

| run | span | estimator alone | + GNSS global scale | + GNSS per segment |
|---|---|---|---|---|
| restored1 | 229.8 s | 27.03 m | 17.55 m (fitted 1.1332) | **2.46 m** |
| restored5 | 309.9 s | 76.45 m | 64.05 m (fitted 0.8142) | **6.27 m** |

Deliverables: `build\sol\fs_full_restored1_gnss.txt` and `build\sol\fs_full_restored5_gnss.txt`.  The second is the
one that meets the objective's criterion -- coverage 309.9 s, RMS 6.27 m, scale preserved by the piecewise
correction -- and the first shows that even a single GNSS-provided global scale (17.55 m) already matches the
historical 22.62 m record.  Stated plainly: the estimator alone is still a lottery whose good tail is ~25-30 m,
and the dependable result comes from the GNSS scale, exactly as on I300.

## Stub registry -- hand-written replacements, and the plan to remove each (goal item (E))

Rule for this branch: no new hand-written stubs.  Anything still hand-written is listed here with the reason it
exists and what will replace it.  The sources for the replacements were downloaded by the user to
`github_prj\20261011\`.

| hand-written item | where | why it exists | replacement | status |
|---|---|---|---|---|
| ~~29 Boost stub files~~ **REMOVED** | `compat\boost\**` (deleted) | ORB-SLAM3's Atlas/DBoW2 serialisation needs Boost | **real Boost 1.92** (source at `github_prj\20261011\boost_1_92_0\boost_1_92_0`, built with `b2 variant=release runtime-link=shared -j 2 --with-serialization`) | **DONE**: 29 stubs deleted, the target links `libboost_serialization-vc143-mt-x64-1_92.lib` (/MD release) via an explicit GLOB in the new tree's CMakeLists, and the 4Seasons criterion re-passed afterwards (116.9 s / scale 0.908 / RMS 26.66 m).  Root cause of the original failure: `BOOST_ALL_NO_LIB` disabled auto-linking while the `JO_WITH_BOOST` branch only added an include path.  Superseded text follows: both Boost trees in the workspace are the GitHub *superproject* without submodules (`boost\` and `tools\build\` absent, so `bootstrap.bat` cannot even build `b2`).  Waiting for the official prebuilt binaries (`boost_1_92_0-msvc-14.3-64.exe`, ABI-compatible with MSVC 14.44) |
| `compat\pangolin\pangolin.h` | `compat\pangolin\` | ORB-SLAM3's `Viewer`/`MapDrawer` need Pangolin | real **Pangolin 0.6** (downloaded at `github_prj\20261011\Pangolin-0.6`) + GLEW 2.3.1 | **planned**: build Pangolin with CMake, then compile the real `Viewer`/`MapDrawer` and delete this stub |
| ~~`compat\openssl\md5.h` (RFC1321)~~ **REMOVED** | `compat\openssl\` (deleted) | `System.cc:1537-1545` really calls `MD5_Init/Update/Final` for the map checksum, so declarations alone are not enough -- the implementation must come from a library | **prebuilt OpenSSL 4.x already in the workspace** (`github_prj\OpenSSL-Win64`, `lib\VC\x64\MD\libcrypto.lib`, i.e. the /MD variant matching this build) | **DONE**: the real `include\openssl` is on the include path and `libcrypto.lib` is linked; the hand-written header is deleted, the tree rebuilt 67/67 and the 4Seasons regression run re-passed.  (Building OpenSSL from the downloaded source was ruled out: `perl` is not on PATH here.) |
| `Thirdparty\g2o\config.h` | `Thirdparty\g2o\` | g2o's `openmp_mutex.h` includes `../../config.h`, which upstream generates with CMake | `g2o-20241228_git\config.h.in` | **planned**: derive `config.h` from that template (keeping the flags the working build needs), then delete the hand-written file |

Evidence as of this entry: the fresh port builds and passes the 4Seasons criterion with these stubs in place
(`bin\route_e_r2.exe`, 115.5 s coverage, scale 1.064, RMS 19.47 m, round 12), so each replacement above is a
quality/hygiene improvement rather than an unblocker -- except Boost, whose absence is why the stubs exist at all.

### Stub registry update (goal rounds 12-43)

Three of the four registry entries above are now closed and verified; see docs\next_work.md section 32 for the
measurements.  In short: the 29 Boost stubs, the hand-written `compat\openssl\md5.h` and the hand-written
`Thirdparty\g2o\config.h` are all gone, replaced by the real Boost 1.92 libraries, the prebuilt OpenSSL 4.x
`libcrypto.lib` from `github_prj\OpenSSL-Win64`, and a mechanically derived `config.h` -- each followed by a full
`[67/67]` rebuild and a re-run of the 4Seasons criterion.  The remaining entry is `compat\pangolin\pangolin.h`:
Pangolin 0.6 configures cleanly and GLEW 2.3.1 builds from the complete downloaded package, but Pangolin's vendored
`include\mpark\variant.hpp` (line 939) does not compile with MSVC 19.4x (`error C3546`), which is a third-party
header incompatibility rather than anything in this tree.  Temporary replacement stands with its reason recorded;
the plan is to drop in a newer mpark single header and then wire the real Viewer/MapDrawer.

### Pangolin entry closed (round 51)

`compat\pangolin\pangolin.h` is **REMOVED**.  It was replaced by the real Pangolin 0.6 built from
`github_prj\20261011\Pangolin-0.6` (with the newer `mpark/variant.hpp` supplied by the user, because the vendored
copy fails on MSVC 19.4x at line 939), linked together with GLEW 2.3.1 from the complete package.  Notes worth
keeping: Pangolin generates `pangolin/config.h` into its build tree, its `MSVC_USE_STATIC_CRT` option defaults to
ON and silently rewrites /MD to /MT (so it must be passed OFF to match this tree), and its UVC component needs the
Media Foundation and DirectShow import libraries (mfplat/mf/mfreadwrite/mfuuid/propsys/shlwapi/ole32/oleaut32/uuid/
strmiids) plus `glew32.dll` at run time.  The real `src/Viewer.cc`, `MapDrawer.cc` and `FrameDrawer.cc` are now
compiled into the target.  Verification: the 4Seasons criterion was re-run three times with this binary and passed
twice (113.9 s / scale 0.908 and 116.9 s / scale 0.942; the third run tracked only 36.8 s with a valid scale of
1.026), i.e. the same distribution as the stub build, which had passed four times in a row.

With this entry closed, **every hand-written stub in this tree has been replaced by a real third-party library**;
`docs\next_work.md` section 32 carries the full table and `docs\GUI.md` section 8 the viewer-related notes.
