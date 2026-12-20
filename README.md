# ORB-SLAM3 — 视觉惯性修复版（stereo-inertial / mono-inertial）

这是 [UZ-SLAMLab/ORB_SLAM3](https://github.com/UZ-SLAMLab/ORB_SLAM3) 的一个分支，
目标是修掉它在**视觉惯性（VI）模式**下的一批实际失效问题。

原始上游 README 完整保留在 [`README_UPSTREAM.md`](README_UPSTREAM.md)；本文档只讲
「这个分支改了什么、为什么、怎么验证」。逐条改动台账（含所有实测数字、被证伪的
假设、以及回滚说明）在 [`CHANGES.md`](CHANGES.md)，双目+IMU 的配置清单在
[`STEREO_INERTIAL.md`](STEREO_INERTIAL.md)。

---

## 一句话结论

在原版 ORB-SLAM3 上，**双目+IMU 相比纯双目的 ATE 只改善 5%**（0.1517 → 0.1434 m），
所以「双目加 IMU 好像没用」这个直觉在原版上是成立的。修掉惯性路径上的几个 bug 之后，
同一份数据上双目+IMU 是 **0.056–0.060 m**，比纯双目好 ~58%。

| 运行（TUM-VI `corridor4`, 512） | 位姿 | 匹配帧 | 路径比 | ATE rmse | 丢跟踪 | 建图次数 |
|---|---|---|---|---|---|---|
| 上游 纯双目 | 1927 | 1054 | 1.055 | 0.1517 m | 0 | 1 |
| **本分支 纯双目** | 1927 | 1054 | 1.052 | **0.1366 m** | 0 | 1 |
| 上游 双目+IMU | 1828 | 1010 | 1.005 | 0.1434 m | 0 | 1 |
| **本分支 双目+IMU** | 1925 | 1054 | **1.000** | **0.0561 / 0.0598 m**（两次） | 0 | 1 |

> ORB-SLAM3 是多线程的，同一配置重复跑会波动（本分支双目+IMU 两次 0.0598 / 0.0561）。
> 几 cm 级别的差异不要当成结论。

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

`F2 / F2b / F2c / F5a / F5b / F5c / F7`：惯性 BA 的位姿/速度/bias 一旦出现非有限值，
会顺着 `EdgeInertial` 扩散到整个地图（日志里表现为 `FAIL LOCAL-INERTIAL BA!!!!`、
`|d_anchor|=-nan`）。这些守卫**只在出现非有限值时触发**，健康运行下是空转。

### 3. 尺度振荡（Pangolin 里"地图不断放大缩小"）—— F14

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

## 怎么跑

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

## 数据集文件（本仓库**未**发布）

上游 ORB-SLAM3 仓库里 99% 的体积是**数据集文本文件**，不是代码：765 MB 里有 724 MB 是
TUM-VI / EuRoC 的 IMU 测量、图像时间戳、RGB-D 关联文件，以及 EuRoC 真值。本分支把它们
排除掉了（见 `.gitignore` 末尾），仓库从 765 MB 降到 **43 MB**（其中 40.6 MB 是词袋）。

被排除的路径：

```
Examples/*/TUM_IMU/            TUM-VI 原始 IMU（200 Hz，一条序列约 29 万行，共 572 MB）
Examples/*/EuRoC_IMU/          EuRoC IMU（74 MB）
Examples/*/TUM_TimeStamps/     TUM-VI 图像时间戳（23 MB）
Examples/*/EuRoC_TimeStamps/   EuRoC 图像时间戳（2 MB）
Examples/RGB-D/associations/   TUM RGB-D 的 rgb-depth 关联表（1.7 MB）
evaluation/Ground_truth/       EuRoC 真值轨迹（51 MB）
```

**为什么排除不影响使用**：这些文件本来就不足以跑起来 —— 图像（几百 GB）从来不在仓库里。
需要时从上游仓库按相同路径取回即可：

```bash
# 方式一：直接向上游仓库要这些目录
git clone --depth 1 https://github.com/UZ-SLAMLab/ORB_SLAM3 /tmp/orbslam3-upstream
cp -r /tmp/orbslam3-upstream/Examples/Stereo-Inertial/TUM_IMU Examples/Stereo-Inertial/
cp -r /tmp/orbslam3-upstream/Examples/Stereo-Inertial/TUM_TimeStamps Examples/Stereo-Inertial/

# 方式二：自己从下载好的数据集生成
#   TUM-VI 的 dso/imu.txt 与 mav0/imu0/data.csv、mav0/cam0/data.csv 就是上面那些 txt 的来源
```

数据本身：

- **TUM-VI** — https://cvg.cit.tum.de/data/datasets/visual-inertial-dataset
  本仓库的 `Examples/*/TUM_512.yaml` 与 `TUM_512_outdoors.yaml` 就是为它准备的；
  上表所有实测数字都是用 `corridor4` 的 `512_16` 版本跑的。
- **EuRoC** — https://projects.asl.ethz.ch/datasets/doku.php?id=kmavvisualinertialdatasets

评估脚本仍在 `evaluation/`（注意 `evaluate_ate_scale.py` 是 Python 2 缩进，Py3 会
`TabError`）。

---

## 已知局限（别当成已解决）

- **单目 VIO 的尺度问题不是 bug**。尺度只由 IMU 锚定，而加速度计零偏/尺度本身也是
  标定量，两者互相"自洽但错误"。同一个序列上把 `ORB3_INIT_PRIOR_A` 从 `1e10` 扫到
  `1e2`，Sim3 尺度是 `1.170 / 1.567 / 2.693 / 4.135` —— 尺度完全跟着先验走。
  逐条排查过并**证伪**的假设见 `CHANGES.md`（加速度计尺度、VIBA2 先验、`R_bc`、
  尺度应用、初始化时运动不足）。
- **双目下 IMU 不决定尺度**（`VertexScale` 在双目下固定为 1）。它买到的是「图像不可靠
  时还能撑住」。这条数据 `Camera.bf=19.3079`、`fx=190.98`（基线约 10 cm），按
  `σ_z ≈ z²·σ_d/(f·b)`，1 px 视差噪声在 2 m 处 0.21 m、5 m 处 1.3 m、10 m 处 5.2 m
  —— 双目只对 2 m 内有效，远处等同单目。基线大的系统（KITTI `f·b≈390`）上 IMU 的
  边际价值会小得多。
- **时间偏移**：`img_time_offset` 维持数据集标定值不动；`F11` 的在线估计只报数、
  不改数据。一次自研估计给出的 0.047 s 与数据集标定的 0.10 s 差**正好半帧**，
  判断为「位姿取曝光区间哪一瞬」的约定差异，未结论。
- **代码里有 LiDAR/深度注入的实验代码**（`ORB3_LIDAR_*`、`ORB3_DEPTH_*`、
  `ORB3_VISDEPTH_*`，以及 `LidarFeature` / `LidarMap` 两个类）。它们依赖
  `System::SetLidarFrame()`，文件版 example 从不调用，**在双目+IMU 下完全不激活**。
  保留是为了保留可复现的实验痕迹，不是推荐用法。

---

## 引用

如果你用它做研究，请引用原版 ORB-SLAM3 与相关论文（见 [`README_UPSTREAM.md`](README_UPSTREAM.md)）：

- **[ORB-SLAM3]** Carlos Campos, Richard Elvira, Juan J. Gómez Rodríguez, José M. M. Montiel, Juan D. Tardós, *ORB-SLAM3: An Accurate Open-Source Library for Visual, Visual-Inertial and Multi-Map SLAM*, IEEE T-RO 2021.
- **[IMU-Initialization]** Carlos Campos, José M. M. Montiel, Juan D. Tardós, *Inertial-Only Optimization for Visual-Inertial Initialization*, ICRA 2020.

本分支的代码以 ORB-SLAM3 相同的 **GPLv3** 许可发布（见 [`LICENSE`](LICENSE)）。
