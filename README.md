# ORB-SLAM3 — 视觉惯性修复版（stereo-inertial / mono-inertial）

这是 [UZ-SLAMLab/ORB_SLAM3](https://github.com/UZ-SLAMLab/ORB_SLAM3) 的一个分支，
目标是修掉它在**视觉惯性（VI）模式**下的一批实际失效问题。


同一份数据上双目+IMU 是 **0.056–0.060 m**，比纯双目好 ~58%。

| 运行（TUM-VI `corridor4`, 512） | 位姿 | 匹配帧 | 路径比 | ATE rmse | 丢跟踪 | 建图次数 |
|---|---|---|---|---|---|---|
| 上游 纯双目 | 1927 | 1054 | 1.055 | 0.1517 m | 0 | 1 |
| **本分支 纯双目** | 1927 | 1054 | 1.052 | **0.1366 m** | 0 | 1 |
| 上游 双目+IMU | 1828 | 1010 | 1.005 | 0.1434 m | 0 | 1 |
| **本分支 双目+IMU** | 1925 | 1054 | **1.000** | **0.0561 / 0.0598 m**（两次） | 0 | 1 |



---

## 修了什么

### 1. 崩溃（最直接的收获）

| 编号 | 位置 | 问题 |
|---|---|---|
| **F8** | `Optimizer::PoseInertialOptimizationLastFrame` | 上游代码 `if(!pFp->mpcpi) Verbose::PrintMess(...)` 之后**仍然解引用** `pFp->mpcpi` → SIGSEGV @ `0x40`。修法：`mpcpi` 为空时不建 prior 边，重投影边和惯性边照常建，这一帧仍能得到位姿 |
| **F10** | `Tracking::PreintegrateIMU` / 预测分支 | `pPre->dT` 空指针解引用 → 访存地址 `(nil)` |
| — | `MLPnPsolver.cpp` | 上游声明了 `~MLPnPsolver()` 却**没有定义**，补上 |
| — | 空 `mImuCalib.Tcb` | 无 IMU 时 `mImuCalib.Tcb` 是空 `cv::Mat`，`rowRange(0,3)` 会抛 `cv::Exception: m.dims >= 2`（纯双目在初始化后立刻 SIGABRT）。`KeyFrame::SetPose()` 上游已经做了 `if(!Tcb.empty())` 判断，几个 getter 漏了 → 统一加回退（body == camera） |

崩溃率（单目 VIO，某内部数据集）：**6/14 (43%) → 0/15**。

### 2. NaN 传播

`惯性 BA 的位姿/速度/bias 一旦出现非有限值，
会顺着 `EdgeInertial` 扩散到整个地图（日志里表现为 `FAIL LOCAL-INERTIAL BA!!!!`、
`|d_anchor|=-nan`）。这些守卫**只在出现非有限值时触发**，健康运行下是空转。

### 3. 尺度振荡

`LocalMapping::ScaleRefinement()` 上游调用的是 3 参数版本
`Optimizer::InertialOptimization(map, Rwg, scale)`：除了重力方向和尺度，**bias 全被固定**
（取 `vpKFs.front()`）再做 Gauss-Newton。于是加速度计零偏误差**直接跑进尺度里**，实测它
返回 `0.18 / 0.58 / 0.70 / 0.72 / 0.77 …`，而每一次都被应用到整张地图（一轮 12 次）；
同一时刻 8 参数求解器（带 bias 顶点 + 先验，`InitializeIMU` 用的那个）对同一张地图
说的是 `0.998` —— 两个求解器互相拉扯，地图就"呼吸"。

改成用 8 参数求解器、以当前 bias 作初值后：

```
0.18156 0.58432 0.69990 0.71668 0.76584 ...   (before)
0.97420 0.99969 0.99982 1.00000 0.99999 ...   (after, 然后 |mScale-1| -> 0 直接 skipped)
```

### 4. 惯性 BA 的先验 —— F1

`InitializeIMU(0.f, 0.f, true)` 让 VIBA2 那次 `EdgePriorAcc/Gyro` **携带零信息**，而单目下
尺度顶点又是自由的，于是 `(scale, ba)` 近似退化。加上先验后（`ORB3_VIBA2_PRIOR_G=1e2`、
`_A=1e4`），`ba` 从 `-0.1225…-0.1295` 变成 `-0.003…+0.0085`，尺度从 `1.370 / 0.916`
变成 `0.995 / 0.997`。

### 5. 只在需要时启用（传感器 gating）

| 机制 | 默认 | 说明 |
|---|---|---|
| `TrackReferenceKeyFrame` 每帧都跑 | **仅 IMU 模式**（`ORB3_FORCE_REF_KF`） | `TrackWithMotionModel` 的 IMU 分支无条件 `return true`，所以按上游写法 `TrackReferenceKeyFrame` 永不执行，只剩裸预测。实测单目 VIO：上游写法 `RECENTLY_LOST 26`，每帧执行时 `0–1`。但**非惯性模式**下这是回归（纯双目 0.1825 vs 上游 0.1517）→ 改成按传感器模式分支 |
| pose 守卫 | **仅 IMU 模式**（`ORB3_POSE_GUARD`） | 与 IMU 预测差 > 0.35 m / 15° 的位姿被拒绝，沿用预测 |
| anchor 门 | **仅 IMU 模式**（`ORB3_ANCHOR_MAX_GAP=1.0`） | 禁止 `PredictStateIMU` 的预测锚点切到 1 m 以外。纯双目下它触发 275 次、代价约 0.04 m ATE |

所有这些都带 `ORB3_*` 环境变量开关，[`STEREO_INERTIAL.md`](STEREO_INERTIAL.md) 里有完整
的默认值表和「哪些代码在双目+IMU 下其实是空转」的说明。

---

## RUN

```bash
# 构建
chmod +x build.sh && ./build.sh

# 双目 + IMU（TUM-VI）。Pangolin 默认开；无 GL 的机器必须 ORB3_VIEWER=0
ORB3_VIEWER=0 ./Examples/Stereo-Inertial/stereo_inertial_tum_vi \
  Vocabulary/ORBvoc.txt Examples/Stereo-Inertial/TUM_512.yaml \
  <cam0/data> <cam1/data> <times.txt> <imu.txt> <输出名>

# 纯双目（对照组）
ORB3_VIEWER=0 ./Examples/Stereo/stereo_tum_vi \
  Vocabulary/ORBvoc.txt Examples/Stereo/TUM_512.yaml \
  <cam0/data> <cam1/data> <times.txt> <输出名>
```

- 词袋 `Vocabulary/ORBvoc.txt` 不在仓库里（上游约定），跑 `build.sh` 会解压
  `Vocabulary/ORBvoc.txt.tar.gz`。
- 上游自带的 `evaluation/evaluate_ate_scale.py` 是 Python 2 缩进，Py3 下 `TabError`；
  需要自己写评估脚本，做法见 `CHANGES.md`。
- ROS 2 节点在 [`ros2/orbslam3_vio/`](ros2/orbslam3_vio/)，里面的绝对路径是示例，
  按自己的机器改。

---


## 引用

如果你用它做研究，请引用原版 ORB-SLAM3 与相关论文（见 [`README_UPSTREAM.md`](README_UPSTREAM.md)）：

- **[ORB-SLAM3]** Carlos Campos, Richard Elvira, Juan J. Gómez Rodríguez, José M. M. Montiel, Juan D. Tardós, *ORB-SLAM3: An Accurate Open-Source Library for Visual, Visual-Inertial and Multi-Map SLAM*, IEEE T-RO 2021.
- **[IMU-Initialization]** Carlos Campos, José M. M. Montiel, Juan D. Tardós, *Inertial-Only Optimization for Visual-Inertial Initialization*, ICRA 2020.

本分支的代码以 ORB-SLAM3 相同的 **GPLv3** 许可发布（见 [`LICENSE`](LICENSE)）。
