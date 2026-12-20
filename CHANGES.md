# ORB_SLAM3-master — changes made on 2026-12-20

Scope: **only** `/home/ps/SLAM/ORB_SLAM3-master`.
The fusion project (`ORB_SLAM3_clean` + `orb_ws`) was NOT touched — verified:
`orb_ws`, `fast_ws/src`, `ORB_SLAM3_clean` had 0 files modified, and
`ORB_SLAM3_clean/lib/libORB_SLAM3.so` still carries its 2026-11-29 timestamp.

`ORB_SLAM3-master` is **not a git repo**, so there is no diff baseline.
The five touched files are copied next to this manifest (state AFTER the
guardfix revert). Every change carries a greppable marker, see below.

## Files touched (5)

    src/LocalMapping.cc
    src/Tracking.cc
    src/Optimizer.cc
    src/ImuTypes.cc
    include/ImuTypes.h

## Changes

| marker | file | behaviour change? | status |
|---|---|---|---|
| `[F1 VIBA2-PRIOR]` | LocalMapping.cc | **yes** | verified good |
| `[F3 BIAS-GATE]` | LocalMapping.cc | only if \|ba\|>0.3 | no-op in healthy runs |
| `[F2 NaN-GUARD]` | Optimizer.cc (FullInertialBA) | only on non-finite | no-op in healthy runs |
| `[F2b NaN-GUARD]` | Optimizer.cc (LocalInertialBA) | only on non-finite chi2 | no-op |
| `[F2c KF-NaN-GUARD]` | Tracking.cc (CreateNewKeyFrame) | only on non-finite pose | no-op |
| `[F4 HUBER-INERTIAL]` | Optimizer.cc | env `ORB3_INERTIAL_EDGE_HUBER`, default OFF | no-op |
| `[F5a NaN-ANCHOR]` | Tracking.cc (PredictStateIMU, both branches) | only on non-finite anchor | no-op |
| `[F5b NaN-GUARD]` | Optimizer.cc (FullInertialBA + InertialOptimization) | only on non-finite vel/bias | no-op |
| `[F5c NaN-BIAS]` | Optimizer.cc (LocalInertialBA write-back) | only on non-finite | no-op |
| `[A] camera-IMU time offset` | include/ImuTypes.h + src/ImuTypes.cc | **no** (zero call sites) | regression clean |
| `[F6 VELOCITY-GATE]` | Optimizer.cc (both per-frame solves) | env `ORB3_POSE_VEL_CLAMP` | verified fires |
| `[F7 POSE-SOLVE-NaN-GUARD]` | Optimizer.cc (both per-frame solves) | only on non-finite | no-op in healthy runs |
| `[F8 MPCI-NULL-FIX]` | Optimizer.cc (PoseInertialOptimizationLastFrame) | **yes** (was a crash) | VERIFIED by backtrace |
| `[F9 WIDE-RETRY]` | Tracking.cc (SearchLocalPoints) | env `ORB3_WIDE_RETRY` | did not fire in 1 run |
| `[PNP-RESOLVE]` | Tracking.cc (TrackLocalMap) | env `ORB3_PNP_RESOLVE` | verified fires |
| `~MLPnPsolver` definition | MLPnPsolver.cpp | no (link fix) | upstream omission |
| `[DELIBERATE DEVIATION]` | Tracking.cc (Track) | **yes** | restored on purpose |

### F1 VIBA2-PRIOR  (the one real fix)

`InitializeIMU(0.f, 0.f, true)` at VIBA2 made `EdgePriorAcc`/`EdgePriorGyro`
carry ZERO information, while the monocular `VertexScale` is free as well, so
(scale, ba) are near-degenerate.

Measured, CBD_Building_01 monocular VIO:

    before:  ba = -0.1225 ... -0.1295      scale = 1.370 / 0.916 (arm-dependent)
    after :  ba = -0.003 ... +0.0085       scale = 0.995 / 0.997

Now configurable: `ORB3_VIBA2_PRIOR_G` (default 1e2), `ORB3_VIBA2_PRIOR_A` (1e4).

### DELIBERATE DEVIATION  (Tracking.cc, the guard)

Upstream:

    bOK = TrackWithMotionModel();
    if(!bOK) bOK = TrackReferenceKeyFrame();

This tree (tracing line sits between the `if` and its statement, so
`TrackReferenceKeyFrame()` runs on EVERY frame):

    bOK = TrackWithMotionModel();
    if(!bOK)
        AppendPoseTrace("refKF");
    bOK = TrackReferenceKeyFrame();

I "fixed" the braces, measured, and reverted it:

    unconditional (kept) : RECENTLY_LOST 0-1,  poses 1075-1076
    restored guard       : RECENTLY_LOST 26 (22 state flips), poses 1070

Reason: the IMU branch of `TrackWithMotionModel` returns true unconditionally
(`PredictStateIMU(); return true;`), so with the upstream guard
`TrackReferenceKeyFrame` is never called and the tracker is left with the raw
prediction only. The accidental behaviour is a RESCUE.

Known cost: when `TrackReferenceKeyFrame` finds < 15 BoW matches it returns
false and `bOK` becomes false even though the motion model succeeded.

### [A] time-offset capability (Stage A)

`Preintegrated` gained `mvRaw` + `mtIntervalStart/End`,
`SetRawInterval()` and `ReintegrateWithOffset(dtd)`. The four-branch loop is a
verbatim mirror of `Tracking::PreintegrateIMU`, so the baseline integration is
untouched — only the interval it is evaluated on is shifted. No call sites.

### F8 MPCI-NULL-FIX  (THE crash, found by backtrace)

`Optimizer::PoseInertialOptimizationLastFrame`, upstream code:

    if (!pFp->mpcpi)
        Verbose::PrintMess("pFp->mpcpi does not exist!!!...");
    EdgePriorPoseImu* ep = new EdgePriorPoseImu(pFp->mpcpi);   // deref anyway

`EdgePriorPoseImu::EdgePriorPoseImu(ConstraintPoseImu *c)` reads `c->Rwb` as its
first statement -> SIGSEGV at **0x40** (null + member offset).

Backtrace (node's own SIGSEGV handler, `gdb_crash_mono.sh` could NOT capture it:
3/3 runs completed under gdb because gdb changes thread timing):

    EdgePriorPoseImu::EdgePriorPoseImu(ConstraintPoseImu*) + 0x53
    Optimizer::PoseInertialOptimizationLastFrame(Frame*, bool) + 0xedc
    Tracking::TrackLocalMap() / Track() / GrabImageMonocular()

Always immediately after `TRACK_REF_KF: Less than 15 matches` ->
`Fail to track local map` -> `RECENTLY_LOST` (the previous frame has no inertial
constraint left in that state). Fix: build the prior edge only when mpcpi != null;
the reprojection and inertial edges are still added so the frame still gets a pose.
`ep->GetHessian()` later in the same function is guarded with `if(ep)`.

### F9 WIDE-RETRY

`SearchLocalPoints` runs with `th=2 px` once the IMU is initialised (3 before
VIBA2) and computes `matches` only to throw it away — no widened retry, unlike
`TrackWithMotionModel` (`nmatches<20 -> 2*th`). With fx=646.78, a 50 ms offset at
0.2 rad/s projects to ~6.5 px = 3x the window. The knob retries at 15 px when the
tight pass found < 20. In the one run made it never fired: the tight window always
found >= 20 matches, so this is NOT the current bottleneck.

## Ablation logs (fast_ws/results/ab_accwalk/)

| log | what | poses | NaN | crash |
|---|---|---|---|---|
| log_accwalk_3e-3 | AccWalk 1e-2 -> 3e-3 | 1076 | 0 | 0 |
| log_fix2 | F1+F2+F3 (+F2c) | 1076 | 0 | 0 |
| log_fix4 | +F5a/F5b/F5c | 1076 | 0 | 0 |
| log_fix3 | F5a/F5b only (reproduced the NaN) | - | 30 | 1 |
| log_fix_viba2prior | F1+F2+F3 | - | 3 | 1 |
| log_stageA | Stage A, 1st regression | - | 0 | 1 (no-NaN SIGSEGV) |
| log_stageA2 | Stage A, 2nd regression | 1075 | 0 | 0 |
| log_guardfix | upstream guard restored | 1070 | 0 | 26 RECENTLY_LOST |
| log_toff005 | img_time_offset 0.05 | 1074 | 0 | 0 |
| log_mono_control | pure vision control | 266 | 0 | 0 |

## Reverted / disproved

* **AccWalk 1e-2 -> 3e-3**: no effect on `ba` (-0.1225 -> -0.1295). Hypothesis rejected.
* **guardfix**: harmful, see above.
* **"time offset does not matter"**: retracted. The old delta-sweep used a metric
  with an 11 deg noise floor while a 20 ms offset is ~0.23 deg.
* **"the offset is 0.047 s" (MINE): ALSO RETRACTED.** My rotation-consistency
  estimator says the visual rotation matches the gyro at ~0.05 s, but the operator
  estimated 0.10 s with several independent algorithms and the dataset's own
  calibration (FAST-LIVO2 `img_time_offset: 0.1`, "exactly one frame", hard
  triggered) says 0.1. Internal checks of my estimator:
    - optimum is constant at -0.050 s for interval lengths 0.1/0.2/0.4/0.8 s
      (so it is a fixed offset, not a rate/scale artefact);
    - an extrinsic-free test (cross-correlation of ||omega|| magnitude, invariant
      to Rbc) peaks at -0.0575 s -- but ONLY shallowly (corr 0.919 vs 0.912 at 0).
  The 0.05 s discrepancy is exactly HALF A FRAME (10 Hz -> 0.1 s), which points at
  a convention difference (which instant of the exposure a pose "is"), not at a
  physical error. DECISION: keep `img_time_offset = 0.10`; do not change it.
  Open question for later: which convention each estimator measures.
  Consequence: Stage C (td as a BA vertex) is NOT justified right now -- there is
  no evidence that the configured 0.10 is wrong.

## Tools (tools/)

    imu_probe.py            raw /livox/imu magnitude (unit check: it is in g)
    estimate_time_offset.py single-parameter dtd scan (superseded)
    joint_td_bg.py          joint (dtd, bg) fit + covariance/correlation
    mono_seg.tum            IMU-free monocular trajectory segment (257 poses)

---

# Added later on 2026-12-20 (F12-F17 and tools)

| marker | file | behaviour change? | verdict |
|---|---|---|---|
| `[F12 PREV-FRAME-FIX]` | Optimizer.cc (LastFrame) | **yes** (env `ORB3_FIX_PREV_FRAME`, default ON) | gauge freedom, mild positive, n=2 |
| `[F13 SKIP-SCALE-REF]` | LocalMapping.cc | env `ORB3_SKIP_SCALE_REF` | not needed any more (see F14) |
| `[F14 SCALE-REF-SOLVER]` | LocalMapping.cc (ScaleRefinement) | **yes** | **FIXED the visible scale oscillation** |
| `[F15 INIT-PRIOR]` | LocalMapping.cc (first InitializeIMU) | env `ORB3_INIT_PRIOR_A/G` (default 1e10/1e2) | sweep knob |
| `[F16 SCALE-MAPCHECK]` | LocalMapping.cc | no (log only) | proved the scale IS applied correctly |
| `[F17 INIT-MOTION-GATE]` | LocalMapping.cc | env `ORB3_INIT_MIN_SPAN` (default 0=off) | did NOT help |

## F14 — the scale oscillation (the one visible in the Pangolin window)

`ScaleRefinement()` called the 3-ARGUMENT `Optimizer::InertialOptimization(map, Rwg, scale)`:
everything FIXED except (gravity direction, scale); the biases are taken from `vpKFs.front()`
and fixed; Gauss-Newton. With no bias freedom an accelerometer-bias error is absorbed
straight into the scale. Measured: it returned 0.18 / 0.58 / 0.70 / 0.72 / 0.77 / ... and
each one was APPLIED to the whole map (12x per run), while the 8-argument solver (bias
vertices + prior, the one InitializeIMU uses) called the same map 0.998. The two fought:
ScaleRefinement shrank, LocalInertialBA pulled back -> the map "breathing".

Fix: use the 8-argument solver seeded with the current bias. Result, same run:

    before: 0.18156 0.58432 0.69990 0.71668 0.76584 0.77156 ...
    after : 0.97420 0.99969 0.99982 1.00000 0.99999 1.00000   (|mScale-1| -> 0.00000, then "skipped")

## Scale vs the FAST-LIVO2 reference (Sim3, FL2 body->camera via Tbc)

reference: /home/ps/SLAM/orb_deps/results/gt_fastlivo2_CBD_Building_01_full.txt

| config | Sim3 scale | ATE rmse | ATE median | path |
|---|---|---|---|---|
| default (priorA 1e10) | 1.170 | 0.394 | 0.282 | 33.37 |
| `ORB3_INIT_PRIOR_A=1e6` | 1.567 | 0.623 | 0.382 | 28.90 |
| `ORB3_INIT_PRIOR_A=1e4` | 2.693 | 0.218 | **0.049** | 14.38 |
| `ORB3_INIT_PRIOR_A=1e2` | 4.135 | 1.548 | 1.347 | 33.11 |
| `ORB3_INIT_MIN_SPAN=1.0` | 1.900 | 1.436 | 1.174 | 24.34 |
| FL2 reference | - | - | - | 35.8-36.1 |

## RULED OUT for the 15 % scale error

* accelerometer scale: static window says raw |a| = 0.9907 -> imu_acc_scale should be
  9.8986 (0.9 %). Applying it made things WORSE (Sim3 1.17 -> 1.39, ATE 0.39 -> 0.73).
* VIBA2 bias prior: swept 1e3/1e4/1e5/1e6, VIBA2's own scale stays 0.997-0.998, no fix.
* `R_bc`: hand-eye from our trajectory vs FL2 gives 2.74 deg max difference, per-sample
  spread median 1.91 / p95 2.83 deg -> within noise. Translation `t_bc` NOT verifiable
  (hand-eye noise 0.23 m > lever arm 0.11 m).
* `ApplyScaledRotation` application: F16 shows the map radius changes by exactly the
  factor the solver asked for (1.0027 -> x1.0027).
* too little motion at init (F17): postponing to a 1.0 m map radius made it worse.

## CONCLUSION (agreed with the operator)

Monocular VIO scale is only anchored by the IMU, and the IMU's absolute magnitude
(acc bias/scale, gravity) is itself a calibrated quantity -- the two vouch for each
other. NOT a bug: VINS-Mono has the same limitation. The fusion tree (ORB_SLAM3_clean)
does reach ~5 cm ATE because it has the FAST-LIVO2 metric pose as an external scale
anchor (`mbLidarMetricScale`, `VS->setFixed(true)`).

Tools added under tools/: acc_scale_calib.py (static-window accel scale),
joint_td_bg.py, estimate_time_offset.py, imu_probe.py, mono_seg.tum.
Crash tooling: tools/gdb_crash_mono.sh + a SIGSEGV handler inside the node
(fast_ws/src/orbslam3_vio/src/orbslam3_vio_node.cpp) because gdb hides this crash
(3/3 runs completed under gdb) and core dumps are unavailable here.

---

# Added later on 2026-12-20 (evening): pure-STEREO support + IMU A/B

Files touched in this round (in ADDITION to the five above):

    src/Frame.cc            [GUARD-STEREO-FIX]
    src/KeyFrame.cc         [GUARD-STEREO-FIX]
    src/Tracking.cc         [GUARD-STEREO-FIX] (2 spots)
    Examples/Stereo/stereo_tum_vi.cc   [viewer] env-gated, default ON

## [GUARD-STEREO-FIX] — pure stereo crashed at map init

Reproduced with the already-built `Examples/Stereo/stereo_tum_vi` on TUM-VI
corridor4 (`ORB3_VIEWER=0`). gdb backtrace:

    cv::Exception: (-215:Assertion failed) m.dims >= 2 in function 'Mat'
    #11 cv::Mat::Mat(cv::Mat const&, cv::Range const&, cv::Range const&)
    #12 ORB_SLAM3::Frame::GetImuRotation()
    #13 ORB_SLAM3::Tracking::TrackLocalMap()
    #14 ORB_SLAM3::Tracking::Track()

Root cause: `mImuCalib.Tcb` is an EMPTY cv::Mat whenever the sensor has no IMU
(STEREO / RGBD / MONOCULAR), and `emptyMat.rowRange(0,3)` THROWS instead of
returning an empty Mat. `KeyFrame::SetPose()` already tests
`if (!mImuCalib.Tcb.empty())`, the getters did not. Three callers were reachable:

1. `Frame::GetImuPosition/GetImuRotation/GetImuPose` — guarded inside Frame.cc
   with the natural fallback body == camera (Tcb = I).
2. `KeyFrame::GetImuRotation/GetImuPose` — same fallback; `GetImuPosition()`
   returned `Owb`, which SetPose only fills when Tcb is non-empty -> falls back to `Ow`.
3. The **pose plausibility guard** I had added inside `Tracking::TrackLocalMap`
   (ORB3_POSE_GUARD*) compared the solved pose with the IMU prediction via
   `GetImuRotation()` and was NOT restricted to inertial modes -> added
   `guard_inertial = (mSensor==IMU_MONOCULAR || mSensor==IMU_STEREO)`.
4. `Tracking::EstimateTimeOffsetOnline` (F11) called `pKF->GetImuRotation()` ->
   early return for non-inertial modes.

NOTE (still open): `Tracking::AdoptAnchor`'s `ORB3_ANCHOR_MAX_GAP` (default 1.0 m)
is also not sensor-aware. In pure stereo it fired 275x and cost ~0.04 m ATE
(0.1825 with it vs 0.1421 with `ORB3_ANCHOR_MAX_GAP=0`). It never fires in
IMU_STEREO (0 hits both runs).

## A/B: does the IMU matter in STEREO? (TUM-VI corridor4, 512, same binary)

| run | poses | matched | path vs GT | Sim3 scale | ATE rmse | median | max | max step | new maps |
|---|---|---|---|---|---|---|---|---|---|
| STEREO, no IMU (default knobs) | 1690 | 872 | 1.089 | 1.0111 | 0.1825 | 0.1653 | 0.3028 | 0.321 | 4 |
| STEREO, no IMU (`ANCHOR_MAX_GAP=0`) | 1565 | 747 | 1.088 | 1.0077 | **0.1421** | 0.1009 | 0.2940 | 0.214 | 6 |
| **IMU_STEREO, this tree** | 1925 | **1054** | **1.001** | 1.0107 | **0.0827** | **0.0777** | **0.1627** | **0.094** | 2 |
| IMU_STEREO, original ORB-SLAM3 | 1828 | 1010 | 1.005 | 0.9779 | 0.1434 | 0.1267 | 0.3204 | 0.216 | 2 |

Verdict: in stereo the IMU does NOT set the scale (VertexScale stays 1.0000 in
both modes; the 1% Sim3 scale is the same in all four runs) but it does buy
robustness: ATE -42 % against the best IMU-free run, matched frames 747 -> 1054,
max single-frame step 0.214 -> 0.094 m, 0 "Fail to track local map" (pure stereo
loses tracking and re-creates the map 4-6 times).

Why it is worth that much on THIS dataset: `Camera.bf = 19.3079` px,
fx = 190.98 in TUM_512.yaml => baseline ~10 cm and sigma_z ~ z^2*sigma_d/(f*b):
1 px disparity noise is 0.21 m at 2 m, 1.3 m at 5 m, 5.2 m at 10 m. The stereo
pair is only useful below ~2 m; beyond that the run is effectively monocular and
only the IMU constraints hold it together. For comparison f*b is 50 (EuRoC),
~390 (KITTI), ~500 (VBR) -- there IMU adds much less.

Logs: results/tumvi/log_stereo_corridor4.txt, log_stereo_noanchor.txt,
results/tumvi/gdb_stereo.txt (backtrace).

## PRISTINE baseline for the pure-STEREO arm (same day)

`/home/ps/SLAM/ORB_SLAM3_ROS2-main` is NOT upstream ORB-SLAM3: it is a ROS2 wrapper and
its `CMakeModules/FindORB_SLAM3.cmake` hardcodes
`set(ORB_SLAM3_ROOT_DIR "/home/ps/SLAM/ORB_SLAM3-master")`, so `ldd build/stereo-inertial`
resolves libORB_SLAM3.so to OUR tree. The untouched upstream copy is
`/home/ps/SLAM/orig_orbslam3/ORB_SLAM3`, which is what the baseline below uses.

Two build-compat patches were needed there to get through the run (nothing algorithmic):

1. `Examples/Stereo/stereo_tum_vi.cc:95` bUseViewer true -> false (no GL on this box).
2. `src/Optimizer.cc:4000` `Sim3OptimizeProj`: `imread(pKF1->mNameFile)` returns EMPTY in
   the file-based examples (mNameFile is never set) and the unconditional
   `cvtColor(img1,img1,CV_GRAY2BGR)` then aborts with `!_src.empty()` -> SIGABRT at
   t=45 s. Guarded with `if(!img.empty())`. OUR tree already had this guard
   (Optimizer.cc, added for the ROS wrapper) -- so upstream pure stereo cannot finish
   this sequence at all.

### The five-way table (TUM-VI corridor4, 512, identical data/settings)

| run | poses | matched | path ratio | Sim3 scale | ATE rmse | median | max | max step | lost | new maps |
|---|---|---|---|---|---|---|---|---|---|---|
| **upstream STEREO (no IMU)** | 1927 | 1054 | 1.055 | 0.9882 | **0.1517** | 0.1430 | 0.3922 | 0.322 | 0 | 1 |
| this tree STEREO (default) | 1690 | 872 | 1.089 | 1.0111 | 0.1825 | 0.1653 | 0.3028 | 0.321 | 1 | 2 |
| this tree STEREO (`ANCHOR_MAX_GAP=0`) | 1565 | 747 | 1.088 | 1.0077 | 0.1421 | 0.1009 | 0.2940 | 0.214 | 2 | 3 |
| upstream IMU_STEREO | 1828 | 1010 | 1.005 | 0.9779 | 0.1434 | 0.1267 | 0.3204 | 0.216 | 0 | 1 |
| **this tree IMU_STEREO** | 1925 | 1054 | 1.001 | 1.0107 | **0.0827** | 0.0777 | 0.1627 | 0.094 | 0 | 1 |

### What that means

* **In upstream ORB-SLAM3 the IMU buys almost nothing in stereo**: 0.1517 -> 0.1434 (-5 %).
  The "stereo+IMU feels useless" intuition is correct FOR THE UNMODIFIED CODE.
* The 42 % gain of this tree (0.1434 -> 0.0827) is the bug fixes, not "the IMU":
  the inertial path was actively harmful before (mpcpi null deref, NaN, scale
  oscillation, degenerate VIBA prior).
* **REGRESSION, open**: this tree is WORSE than upstream in pure stereo
  (0.1825 / 0.1421 vs 0.1517) and it loses tracking 1-2x where upstream does not.
  Prime suspects: `[DELIBERATE DEVIATION]` (TrackReferenceKeyFrame runs on every frame
  and its return value overwrites bOK, which can skip TrackLocalMap) and
  `ORB3_ANCHOR_MAX_GAP` (fired 275x in pure stereo, 0x in IMU_STEREO).
  NOTE the same deviation is what rescues IMU_MONOCULAR, so it must become sensor-aware,
  not simply reverted.

---

# TIDY 2026-12-20 (late): IMU_STEREO / STEREO hygiene

Two changes, both **sensor gating only** (no algorithmic change for IMU modes):

1. `[DELIBERATE DEVIATION]` in `Tracking::Track` -> new `ORB3_FORCE_REF_KF`.
   Default = `(mSensor==IMU_MONOCULAR || mSensor==IMU_STEREO)`, i.e. **unchanged for
   the two IMU modes** (the rescue stays) and **upstream behaviour restored for
   STEREO/RGBD/MONOCULAR** (where the unconditional TrackReferenceKeyFrame was a
   measured regression: 0.1825 vs upstream 0.1517, 1 lost frame, 2 map re-creations).
2. `Tracking::AdoptAnchor` gap gate (`ORB3_ANCHOR_MAX_GAP`, default 1.0 m) -> only for
   the IMU modes. It protects PredictStateIMU's prediction anchor, which only exists
   with an IMU. Pure stereo: fired 275x, cost ~0.04 m ATE + 2 extra map re-creations.
   IMU_STEREO: fires 0x either way.

New doc: `ORB_SLAM3-master/STEREO_INERTIAL.md` — which code is actually live in
IMU_STEREO, which knobs are default-ON/OFF, and which leftovers are inert
(all `ORB3_LIDAR_*` / `ORB3_DEPTH_*` / `ORB3_VISDEPTH_*` need `System::SetLidarFrame()`,
which the file-based examples never call).

## Measured after the tidy (TUM-VI corridor4, 512)

| run | poses | matched | path ratio | Sim3 | ATE rmse | median | max | max step | lost | maps |
|---|---|---|---|---|---|---|---|---|---|---|
| upstream STEREO | 1927 | 1054 | 1.055 | 0.9882 | 0.1517 | 0.1430 | 0.3922 | 0.322 | 0 | 1 |
| **this tree STEREO (tidied)** | 1927 | 1054 | 1.052 | 1.0175 | **0.1366** | 0.1310 | 0.2518 | 0.130 | 0 | 1 |
| upstream IMU_STEREO | 1828 | 1010 | 1.005 | 0.9779 | 0.1434 | 0.1267 | 0.3204 | 0.216 | 0 | 1 |
| **this tree IMU_STEREO (tidied, 2 runs)** | 1925 | 1054 | **1.000** | 1.0196/1.0190 | **0.0598/0.0561** | 0.0569/0.0541 | 0.1125/0.0948 | 0.084/0.078 | 0 | 1 |

Pure stereo now matches upstream's robustness and beats its accuracy; IMU buys 58 %
(0.1366 -> 0.0575). The earlier "42 %" was measured against a regressed pure-stereo
arm and is superseded.

Logs: results/tumvi/log_stereo_tidy.txt, log_tidy_stereoi.txt, log_tidy_stereoi2.txt,
log_origstereo_corridor4.txt. Trajectories: f_stereo_tidy.txt, f_tidy_stereoi*.txt,
f_origstereo_corridor4.txt.
