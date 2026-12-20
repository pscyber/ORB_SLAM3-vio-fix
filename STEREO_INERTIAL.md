# 双目 + IMU（`System::IMU_STEREO`）配置说明

整理日期：2026-12-20
范围：**只有** `/home/ps/SLAM/ORB_SLAM3-master`。融合工程（`ORB_SLAM3_clean` / `orb_ws` /
`fast_ws/src/fast_livo`）未改动。

本文件回答一个问题：**跑双目+IMU 的时候，这棵树里到底哪些代码在起作用、默认是什么、
哪些是单目/LiDAR 那一摊留下的但对双目+IMU 不起作用。**

回滚记录在
`fast_ws/results/ab_accwalk/orbslam3_master_changes/MANIFEST.md`。

---

## 1. 跑法

```bash
ORB3_VIEWER=0 ./Examples/Stereo-Inertial/stereo_inertial_tum_vi \
  Vocabulary/ORBvoc.txt Examples/Stereo-Inertial/TUM_512.yaml \
  <cam0/data> <cam1/data> <times.txt> <imu.txt> <输出名>
```

- **Pangolin 默认开**；本机没有 GL，必须 `ORB3_VIEWER=0`（例子里已做 env 门控，
  建不出 GL context 时 `System` 构造函数会抛异常，进程在第一帧前就死）。
- 输出 `f_<输出名>.txt`（每帧位姿）与 `kf_<输出名>.txt`（关键帧）。
- 评估：`fast_ws/results/tumvi/eval_tumvi.py`（上游 `evaluate_ate_scale.py` 是 Py2
  缩进，Py3 下 TabError，跑不了）。

## 2. 双目+IMU 下**真正生效**的改动

| 标记 | 位置 | 默认 | 作用 |
|---|---|---|---|
| `[F8 MPCI-NULL-FIX]` | `Optimizer::PoseInertialOptimizationLastFrame` | 常开 | 上游 `if(!pFp->mpcpi) PrintMess(...)` 之后仍解引用 → SIGSEGV@0x40 |
| `[F10 NULL-PREINTEGRATION]` | `Tracking::PreintegrateIMU` / 预测 | 常开 | `pPre->dT` 空指针 → addr (nil) |
| `[F14 SCALE-REF-SOLVER]` | `LocalMapping::ScaleRefinement` | 常开 | 改用 8 参数求解器（带 bias 顶点+先验），修掉「地图放大缩小」 |
| `[F1 VIBA2-PRIOR]` | `LocalMapping::InitializeIMU` | 常开 | `ORB3_VIBA2_PRIOR_G=1e2`, `ORB3_VIBA2_PRIOR_A=1e4` |
| `[F12 PREV-FRAME-FIX]` | `Optimizer::PoseInertialOptimizationLastFrame` | `ORB3_FIX_PREV_FRAME=1` | 上一帧作为规范自由度 |
| `[F11 TD-EST]` | `Tracking::EstimateTimeOffsetOnline` | `ORB3_TD_EST=1` | 在线估计相机-IMU 时间偏移（只报数，不改数据） |
| pose 守卫 | `Tracking::TrackLocalMap` | `ORB3_POSE_GUARD=1`（**仅惯性模式**） | 与 IMU 预测差 >0.35 m / 15° 的位姿被拒绝 |
| anchor 门 | `Tracking::AdoptAnchor` | `ORB3_ANCHOR_MAX_GAP=1.0`（**仅惯性模式**） | 禁止把预测锚点切换到 1 m 以外 |
| `[DELIBERATE DEVIATION]` | `Tracking::Track` | `ORB3_FORCE_REF_KF` 默认 **惯性模式开** | `TrackReferenceKeyFrame` 每帧都跑（救生圈，见 §4） |
| NaN 守卫族 | `F2/F2b/F2c/F5a/F5b/F5c/F7` | 常开 | 只在出现非有限值时触发，健康运行下是空转 |
| 空 `Tcb` 回退 | `Frame::GetImuRotation/Position/Pose`, `KeyFrame::*` | 常开 | 无 IMU 时 `mImuCalib.Tcb` 为空，`rowRange(0,3)` 会抛 cv::Exception |

**默认关**（保留为开关，双目+IMU 下不动）：`ORB3_INERTIAL_EDGE_HUBER`(F4)、
`ORB3_POSE_VEL_CLAMP`(F6)、`ORB3_PNP_RESOLVE`、`ORB3_WIDE_RETRY`、`ORB3_SKIP_SCALE_REF`、
`ORB3_INIT_MIN_SPAN`、`ORB3_SCALE_REF_LEGACY`、`ORB3_PRED_*`、`ORB3_ALLOW_RESET`。

## 3. 双目+IMU 下**不生效**的东西（单目/LiDAR 那一摊的遗留）

- `ORB3_LIDAR_*`、`ORB3_DEPTH_*`、`ORB3_VISDEPTH_*`：全部依赖
  `System::SetLidarFrame()`，文件版 example 从不调用 → `mbHasLidarFrame=false`，
  `mvLidarConstraints` 恒空，整条链路空转。
- `ORB3_PRED_*`：`PredictStateIMU` 的预测来源/限幅，默认全关。

## 4. 为什么留着 `[DELIBERATE DEVIATION]`

上游写的是

```cpp
bOK = TrackWithMotionModel();
if(!bOK) bOK = TrackReferenceKeyFrame();
```

这棵树里（历史遗留的日志行把 `if` 和它的语句拆开了，见 Tracking.cc 注释）变成
`TrackReferenceKeyFrame()` 每帧都跑。

- **惯性模式**：`TrackWithMotionModel` 的 IMU 分支无条件 `return true`，所以按上游写法
  `TrackReferenceKeyFrame` 永远不跑，只剩裸预测。实测（CBD_Building_01 单目 VIO）
  上游写法 `RECENTLY_LOST 26`（22 次状态翻转），现在写法 `RECENTLY_LOST 0–1`。
  → 这是**救生圈**，保留。
- **非惯性模式**：运动模型会老实返回 false，上游的 guard 才是对的，无条件调用是
  **回归**。实测 TUM-VI corridor4 纯双目：上游 guard 1927 帧 / 0 丢 / ATE 0.1517 m，
  无条件调用 1690 帧 / 1 丢 / ATE 0.1825 m。

所以 2026-12-20 整理时加了 `ORB3_FORCE_REF_KF`：**默认只在两个 IMU 模式打开**。
同理 `ORB3_ANCHOR_MAX_GAP` 也加了「仅惯性模式」的限制（纯双目下它触发 275 次、
代价约 0.04 m ATE + 2 次重建地图；IMU_STEREO 下 0 次）。

## 5. 实测（TUM-VI corridor4, 512, 同一条数据/同一份 yaml）

| 运行 | 位姿 | 匹配帧 | 路径比 | Sim3 尺度 | ATE rmse | 中位 | 最大 | 最大单步 | 丢跟踪 | 建图 |
|---|---|---|---|---|---|---|---|---|---|---|
| 上游 纯双目 | 1927 | 1054 | 1.055 | 0.9882 | 0.1517 | 0.1430 | 0.3922 | 0.322 | 0 | 1 |
| **本树 纯双目（整理后）** | 1927 | 1054 | 1.052 | 1.0175 | **0.1366** | 0.1310 | 0.2518 | 0.130 | 0 | 1 |
| 上游 双目+IMU | 1828 | 1010 | 1.005 | 0.9779 | 0.1434 | 0.1267 | 0.3204 | 0.216 | 0 | 1 |
| **本树 双目+IMU（整理后，两次）** | 1925 | 1054 | **1.000** | 1.0196 / 1.0190 | **0.0598 / 0.0561** | 0.0569 / 0.0541 | 0.1125 / 0.0948 | 0.084 / 0.078 | 0 | 1 |

旧值（整理前，含那两个回归）留档：本树纯双目 0.1825（默认）/ 0.1421（关 anchor 门），
本树双目+IMU 0.0827。

注意两点：

1. **ORB-SLAM3 是多线程的，同一配置重复跑会有波动**：整理后双目+IMU 两次是
   0.0598 / 0.0561（±3%），所以别把单次几 cm 的差当结论；0.0827→0.057 这种量级的差
   还是要多跑几次再下判断。
2. 双目下 IMU **不决定尺度**（`VertexScale` 在双目下固定为 1，日志里恒为
   `1.00000000000000000`）；它决定的是**图像不可靠时的存活率与精度**。这条数据
   `Camera.bf = 19.3079`、`fx = 190.98` → 基线约 10 cm，`σ_z ≈ z²σ_d/(f·b)`：
   1 px 视差噪声在 2 m 处 0.21 m、5 m 处 1.3 m、10 m 处 5.2 m。双目只对 2 m 内有效，
   远处等于单目，全靠 IMU 撑。
3. 整理后的净效果：**纯双目追平并略胜上游**（0.1366 vs 0.1517，且帧数/丢跟踪/建图次数
   与上游一致），**双目+IMU 比纯双目好 58%**（0.1366 → 0.0575 均值）。
