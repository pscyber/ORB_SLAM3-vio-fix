// ROS 2 (Jazzy) wrapper for ORB-SLAM3 in monocular-inertial (VIO) mode.
//
// Subscribes an image stream and an IMU stream, feeds ORB-SLAM3's
// System::TrackMonocular(im, t, vImuMeas) the IMU samples that precede each
// image, and republishes the resulting map / trajectory / pose so that rviz2
// (or any ROS 2 tool) can follow it live.
//
// Topics
//   in : <image_topic>  sensor_msgs/Image        (default /left_camera/image)
//        <imu_topic>    sensor_msgs/Imu          (default /livox/imu)
//   out: /orbslam3/path          nav_msgs/Path            camera trajectory
//        /orbslam3/odom          nav_msgs/Odometry        current pose
//        /orbslam3/map_points    sensor_msgs/PointCloud2  tracked map points
//        /orbslam3/image         sensor_msgs/Image        tracked frame
//        /orbslam3/state         std_msgs/String          tracking state

#include <chrono>
#include <Eigen/Geometry>
#include <cstring>
#include <cmath>
#include <limits>
#include <deque>
#include <iomanip>
#include <fstream>
#include <mutex>
#include <string>
#include <vector>

#include <opencv2/opencv.hpp>

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/msg/point_field.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/path.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <std_msgs/msg/string.hpp>
#include <livox_interfaces/msg/custom_msg.hpp>
#include <cv_bridge/cv_bridge.hpp>
#include <tf2_ros/transform_broadcaster.h>

#include "System.h"
#include "LidarMap.h"

namespace {

double stamp2sec(const builtin_interfaces::msg::Time &stamp) {
  return static_cast<double>(stamp.sec) + 1e-9 * static_cast<double>(stamp.nanosec);
}

builtin_interfaces::msg::Time toStamp(double t) {
  builtin_interfaces::msg::Time stamp;
  stamp.sec = static_cast<int32_t>(std::floor(t));
  stamp.nanosec = static_cast<uint32_t>((t - std::floor(t)) * 1e9);
  return stamp;
}

std::string trackingStateName(int state) {
  switch (state) {
    case -1: return "SYSTEM_NOT_READY";
    case 0:  return "NO_IMAGES_YET";
    case 1:  return "NOT_INITIALIZED";
    case 2:  return "OK";
    case 3:  return "RECENTLY_LOST";
    case 4:  return "LOST";
    case 5:  return "OK_KLT";
    default: return "UNKNOWN(" + std::to_string(state) + ")";
  }
}

}  // namespace

class Orbslam3VioNode : public rclcpp::Node {
  // ---- small data holders (declared first: used by member declarations) ----
  /// one LI-DAR point with its absolute acquisition time (FAST-LIVO2 keeps this
  /// in pcl::PointXYZI::curvature; we keep it explicitly in seconds)
  struct LidarPointSample {
    cv::Point3f p;
    double t = 0.0;
    int line = 0;
  };

  /// one Livox sweep.  header.stamp == sweep END in this dataset (verified), and
  /// every point carries offset_time relative to the sweep START.
  struct LidarScan {
    std::vector<LidarPointSample> pts;
    double t_start = 0.0;
    double t_end = 0.0;
  };

  struct ImuSample {
    double t = 0.0;
    Eigen::Vector3d a = Eigen::Vector3d::Zero();   // m/s^2 (already scaled)
    Eigen::Vector3d w = Eigen::Vector3d::Zero();   // rad/s
  };

  struct PropState {                               // one propagated IMU state
    double t = 0.0;
    Eigen::Matrix3d R = Eigen::Matrix3d::Identity();   // world <- body
    Eigen::Vector3d p = Eigen::Vector3d::Zero();
    Eigen::Vector3d v = Eigen::Vector3d::Zero();
    Eigen::Vector3d a_w = Eigen::Vector3d::Zero();
    Eigen::Vector3d w = Eigen::Vector3d::Zero();
  };

  static Eigen::Matrix3d expSO3(const Eigen::Vector3d &w) {
    const double th2 = w.squaredNorm();
    if (th2 < 1e-12) {
      Eigen::Matrix3d W;
      W << 0.0, -w.z(), w.y(), w.z(), 0.0, -w.x(), -w.y(), w.x(), 0.0;
      return Eigen::Matrix3d::Identity() + W;
    }
    const double th = std::sqrt(th2);
    return Eigen::AngleAxisd(th, w / th).toRotationMatrix();
  }

  struct PendingImage {
    cv::Mat image;
    double t_physical = 0.0;
    builtin_interfaces::msg::Time stamp;
  };

 public:
  Orbslam3VioNode() : rclcpp::Node("orbslam3_vio") {
    voc_file_ = declare_parameter<std::string>(
        "voc_file", "/home/ps/SLAM/ORB_SLAM3-master/Vocabulary/ORBvoc.txt");
    settings_file_ = declare_parameter<std::string>(
        "settings_file",
        "/home/ps/SLAM/fast_ws/install/orbslam3_vio/share/orbslam3_vio/config/"
        "CBD_Building_01_mono_inertial.yaml");
    image_topic_ = declare_parameter<std::string>("image_topic", "/left_camera/image");
    imu_topic_ = declare_parameter<std::string>("imu_topic", "/livox/imu");
    image_scale_ = declare_parameter<double>("image_scale", 0.5);
    use_viewer_ = declare_parameter<bool>("use_viewer", false);
    save_trajectory_ = declare_parameter<bool>("save_trajectory", true);
    output_dir_ = declare_parameter<std::string>("output_dir", "Log/orbslam3");
    max_imu_queue_ = declare_parameter<int>("max_imu_queue", 20000);
    // The FAST-LIVO2 dataset needs +0.1 s on the camera stamps to line up with
    // the IMU (same value FAST-LIVO2 uses: time_offset.img_time_offset).
    img_time_offset_ = declare_parameter<double>("img_time_offset", 0.1);
    // "imu_monocular" (VIO) or "monocular" (pure VO, ignores the IMU) - handy to
    // tell a calibration problem apart from an inertial-initialisation problem
    sensor_mode_ = declare_parameter<std::string>("sensor_mode", "imu_monocular");
    // The Livox Avia IMU in this dataset reports acceleration in g, not m/s^2
    // (FAST-LIVO2 rescales it with  acc * 9.81 / |acc| ). ORB-SLAM3 expects m/s^2.
    imu_acc_scale_ = declare_parameter<double>("imu_acc_scale", 9.81);
    use_imu_preinit_ = declare_parameter<bool>("use_imu_preinit", true);

    // ---- diagnostic mode: LiDAR-ONLY pose estimation -----------------------
    // No ORB-SLAM3 at all. The pose comes solely from scan-to-map registration
    // against a LiDAR voxel map (ORB_SLAM3::LidarMap::align = point-to-plane
    // Gauss-Newton), i.e. a minimal LIO. This answers one specific question:
    // "does the LiDAR front-end drift on its own?", isolating the ICP / map
    // maintenance from anything the visual side does.
    lidar_only_ = declare_parameter<bool>("lidar_only", false);
    lio_max_iters_ = declare_parameter<int>("lio_max_iters", 8);
    lio_max_points_ = declare_parameter<int>("lio_max_points", 1200);
    lio_map_leaf_ = declare_parameter<double>("lio_map_leaf", 0.3);
    lio_map_range_ = declare_parameter<double>("lio_map_range", 60.0);
    lio_map_max_age_ = declare_parameter<int>("lio_map_max_age", 300);
    // window over which the deskew velocity is averaged (see processLidarOnly)
    deskew_vel_span_ = declare_parameter<double>("deskew_vel_span", 1.0);

    // ---- LiDAR overlay (project the LiDAR scan into the camera image) ----
    use_lidar_overlay_ = declare_parameter<bool>("use_lidar_overlay", true);
    if (lidar_only_ && !use_lidar_overlay_) {
      // the LiDAR subscription and the deskew/gravity initialisation live in the
      // overlay path; LiDAR-only mode cannot work without it
      use_lidar_overlay_ = true;
      RCLCPP_WARN(get_logger(), "lidar_only forces use_lidar_overlay (needed for the sweep)");
    }
    lidar_topic_ = declare_parameter<std::string>("lidar_topic", "/livox/lidar");
    // which LiDAR frame belongs to a given image: the scan whose stamp is closest
    // to (image_stamp + lidar_assoc_offset). 0.1 because the camera stamp is one
    // frame (100 ms) behind the true exposure time (measured, see README).
    // (no timestamp "pairing" any more: the cloud is cut at the image exposure
    //  time and deskewed to it, exactly like FAST-LIVO2's sync_packages)
    // In this dataset header.stamp == timebase + 100 ms, i.e. the stamp is the END
    // of the sweep (verified: point offset_time spans 0..99.8 ms).
    lidar_sweep_span_ = declare_parameter<double>("lidar_sweep_span", 0.1);
    lidar_stamp_is_end_ = declare_parameter<bool>("lidar_stamp_is_end", true);

    // ---- motion compensation (deskew) ----
    use_lidar_deskew_ = declare_parameter<bool>("use_lidar_deskew", true);
    deskew_invert_ = declare_parameter<bool>("deskew_invert", false);
    // A/B scoring of raw-vs-deskewed projection (slower, debugging only)
    deskew_stats_ = declare_parameter<bool>("deskew_stats", false);
    // Free IMU-only dead reckoning drifts (gravity leaks into the velocity), so the
    // sweep-start velocity comes from the visual poses by default.
    deskew_vel_mode_ = declare_parameter<std::string>("deskew_vel_mode", "visual");
    // Gain of the pose-derived velocity that the deskewer starts from.
    //   1.0 -> replace the estimate by the windowed finite difference of the pose
    //          This is the MEASURED BEST setting for the fused path (A/B, 3 runs
    //          per arm: ATE 0.27/0.49/1.00 m vs 0.05/2.39/crash at 0.1).
    //   0.1 -> nudge towards it. Reads better on paper (it opens the
    //          velocity -> deskew -> pose loop) but a first-order low-pass with a
    //          ~10 frame time constant lags the true velocity by ~1 s, which
    //          under-compensates badly while turning: |v| 0.3-0.4 m/s, points
    //          moved by 40-50 cm on average, and dstate grew from 4-5 cm to
    //          8-12 cm.
    //   0.0 -> pure IMU velocity (no loop, but unbounded drift).
    // The real fix is a filtered velocity from IMU propagation (see
    // PLAN_IESKF.md); neither endpoint of this knob is that.
    deskew_vel_gain_ = declare_parameter<double>("deskew_vel_gain", 1.0);
    deskew_init_time_ = declare_parameter<double>("deskew_init_time", 0.5);
    // LiDAR -> IMU rigid transform (FAST-LIVO2 avia.yaml: identity rotation)
    auto imu_R = declare_parameter<std::vector<double>>(
        "lidar_imu_R", std::vector<double>{1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0});
    auto imu_T = declare_parameter<std::vector<double>>(
        "lidar_imu_T", std::vector<double>{0.04165, 0.02326, -0.0284});
    lidar_imu_R_ = Eigen::Map<const Eigen::Matrix<double, 3, 3, Eigen::RowMajor>>(
        imu_R.data());
    lidar_imu_T_ = Eigen::Vector3d(imu_T[0], imu_T[1], imu_T[2]);
    lidar_max_depth_ = declare_parameter<double>("lidar_max_depth", 20.0);
    lidar_min_depth_ = declare_parameter<double>("lidar_min_depth", 0.3);
    lidar_point_radius_ = declare_parameter<int>("lidar_point_radius", 1);
    lidar_buffer_size_ = declare_parameter<int>("lidar_buffer", 20);
    save_overlay_every_ = declare_parameter<int>("save_overlay_every", 0);

    // camera <- LiDAR extrinsic: calibration.yaml "Retail_Street, CBD_Building_01"
    //   Rcl (row-major 3x3), Pcl (3)   with  p_cam = Rcl * p_lidar + Pcl
    R_cl_ = declare_parameter<std::vector<double>>(
        "Rcl", std::vector<double>{0.00610193, -0.999863, -0.0154172,
                                   -0.00615449, 0.0153796, -0.999863,
                                   0.999962, 0.00619598, -0.0060598});
    t_cl_ = declare_parameter<std::vector<double>>(
        "Pcl", std::vector<double>{0.0194384, 0.104689, -0.0251952});

    RCLCPP_INFO(get_logger(), "vocabulary : %s", voc_file_.c_str());
    RCLCPP_INFO(get_logger(), "settings   : %s", settings_file_.c_str());
    RCLCPP_INFO(get_logger(), "image      : %s (scale %.3f)", image_topic_.c_str(), image_scale_);
    RCLCPP_INFO(get_logger(), "imu        : %s", imu_topic_.c_str());
    RCLCPP_INFO(get_logger(), "image time offset : %+.3f s", img_time_offset_);
    RCLCPP_INFO(get_logger(), "imu accel scale   : %.3f (<- raw gauge factor)", imu_acc_scale_);

    ORB_SLAM3::System::eSensor sensor = ORB_SLAM3::System::IMU_MONOCULAR;
    if (sensor_mode_ == "monocular") {
      sensor = ORB_SLAM3::System::MONOCULAR;
    } else if (sensor_mode_ != "imu_monocular") {
      RCLCPP_WARN(get_logger(), "unknown sensor_mode '%s', using imu_monocular",
                  sensor_mode_.c_str());
    }
    if (use_lidar_overlay_) {
      loadCameraIntrinsics();
      RCLCPP_INFO(get_logger(),
                  "lidar sweep: stamp = %s, span %.0f ms",
                  lidar_stamp_is_end_ ? "END" : "START", lidar_sweep_span_ * 1000.0);
      RCLCPP_INFO(get_logger(),
                  "LiDAR overlay: %s -> /orbslam3/image_overlay  "
                  "(cut+deskew at the image time, depth %.1f..%.1f m)",
                  lidar_topic_.c_str(), lidar_min_depth_, lidar_max_depth_);
    }
    RCLCPP_INFO(get_logger(), "sensor mode: %s",
                sensor == ORB_SLAM3::System::MONOCULAR ? "MONOCULAR (IMU ignored)"
                                                       : "IMU_MONOCULAR (VIO)");
    // The Pangolin viewer needs a working OpenGL/GLX context; if that fails
    // (headless server, sandbox, no driver) fall back to running without it
    // instead of dying at startup.
    if (lidar_only_) {
      lio_map_ = std::make_unique<ORB_SLAM3::LidarMap>(lio_map_leaf_, 24);
      RCLCPP_INFO(get_logger(),
                  "LIDAR-ONLY mode: pose = scan-to-map ICP only, ORB-SLAM3 is NOT "
                  "instantiated (leaf %.2f m, iters %d, pts %d)",
                  lio_map_leaf_, lio_max_iters_, lio_max_points_);
    } else {
    try {
      slam_ = std::make_unique<ORB_SLAM3::System>(voc_file_, settings_file_, sensor,
                                                 use_viewer_);
    } catch (const std::exception &e) {
      if (!use_viewer_) throw;
      RCLCPP_ERROR(get_logger(),
                   "failed to open the Pangolin viewer (%s) - continuing without it",
                   e.what());
      RCLCPP_ERROR(get_logger(),
                   "hint: use USE_RVIZ=1 ./orb_run.sh and watch it in rviz2 instead");
      use_viewer_ = false;
      slam_ = std::make_unique<ORB_SLAM3::System>(voc_file_, settings_file_, sensor,
                                                 false);
    }
    }

    path_msg_.header.frame_id = "orbslam3_world";
    path_pub_ = create_publisher<nav_msgs::msg::Path>("/orbslam3/path", 10);
    odom_pub_ = create_publisher<nav_msgs::msg::Odometry>("/orbslam3/odom", 10);
    map_pub_ = create_publisher<sensor_msgs::msg::PointCloud2>("/orbslam3/map_points", 10);
    image_pub_ = create_publisher<sensor_msgs::msg::Image>("/orbslam3/image", 10);
    state_pub_ = create_publisher<std_msgs::msg::String>("/orbslam3/state", 10);

    tf_broadcaster_ = std::make_shared<tf2_ros::TransformBroadcaster>(*this);

    // deep *reliable* queue: the node runs a little slower than the bag plays,
    // and dropped images create timestamp gaps that break VI initialisation
    const int image_queue = declare_parameter<int>("image_queue", 600);
    auto image_qos = rclcpp::QoS(rclcpp::KeepLast(image_queue)).reliable();
    auto imu_qos = rclcpp::SensorDataQoS().keep_last(500);
    image_sub_ = create_subscription<sensor_msgs::msg::Image>(
        image_topic_, image_qos,
        std::bind(&Orbslam3VioNode::imageCallback, this, std::placeholders::_1));
    imu_sub_ = create_subscription<sensor_msgs::msg::Imu>(
        imu_topic_, imu_qos,
        std::bind(&Orbslam3VioNode::imuCallback, this, std::placeholders::_1));

    if (use_lidar_overlay_) {
      auto lidar_qos = rclcpp::QoS(rclcpp::KeepLast(20)).reliable();
      lidar_sub_ = create_subscription<livox_interfaces::msg::CustomMsg>(
          lidar_topic_, lidar_qos,
          std::bind(&Orbslam3VioNode::lidarCallback, this, std::placeholders::_1));
      overlay_pub_ = create_publisher<sensor_msgs::msg::Image>("/orbslam3/image_overlay", 5);
      buildDepthLut();
    }

    RCLCPP_INFO(get_logger(), "ORB-SLAM3 (IMU_MONOCULAR) ready, waiting for data...");
  }

  ~Orbslam3VioNode() override = default;

  void finish() {
    if (!slam_ && !lidar_only_) return;
    while (!pending_images_.empty()) {      // flush the images still waiting for LiDAR
      PendingImage image = std::move(pending_images_.front());
      pending_images_.pop_front();
      processImage(image);
    }
    RCLCPP_INFO(get_logger(), "%s down and saving trajectories",
                lidar_only_ ? "shutting the LIO" : "shutting ORB-SLAM3");
    const std::string dir = output_dir_.empty() ? std::string("Log/orbslam3") : output_dir_;
    if (std::system(("mkdir -p '" + dir + "'").c_str()) != 0) {
      RCLCPP_WARN(get_logger(), "could not create %s", dir.c_str());
    }
    // write our own complete trajectory first: ORB-SLAM3's teardown can crash
    // when the Pangolin viewer was used with software GL, and its own save
    // functions only keep the map that is active at the end anyway
    writeOwnTrajectory(dir);
    if (slam_) slam_->Shutdown();
    RCLCPP_INFO(get_logger(), "frames processed: %zu, poses published: %zu",
                frame_count_, poses_published_);
    if (lidar_only_) {
      RCLCPP_INFO(get_logger(),
                  "LIO SUMMARY: %d frames, ICP ok %zu / failed %zu (%.1f%% ok), "
                  "final |v| = %.2f m/s",
                  lio_frames_, lio_icp_ok_, lio_icp_fail_,
                  lio_frames_ ? 100.0 * static_cast<double>(lio_icp_ok_) / lio_frames_ : 0.0,
                  lio_v_.norm());
    }
    if (score_count_ > 0) {
      const double b = score_raw_sum_ / static_cast<double>(score_count_);
      const double a = score_deskew_sum_ / static_cast<double>(score_count_);
      RCLCPP_INFO(get_logger(),
                  "DESKEW SUMMARY over %zu scans: LiDAR-camera edge alignment "
                  "raw %.3f -> deskewed %.3f (%+.1f%%)",
                  score_count_, b, a, 100.0 * (a - b) / b);
    }
    if (xsw_count_ > 0) {
      RCLCPP_INFO(get_logger(),
                  "CROSS-SWEEP COMPAT over %zu pairs: mean voxel overlap %.1f%%",
                  xsw_count_, 100.0 * xsw_sum_ / static_cast<double>(xsw_count_));
    }
    if (save_trajectory_ && slam_) {
      slam_->SaveTrajectoryTUM(dir + "/CameraTrajectory.txt");
      slam_->SaveKeyFrameTrajectoryTUM(dir + "/KeyFrameTrajectory.txt");
      slam_->SaveTrajectoryEuRoC(dir + "/CameraTrajectory_EuRoC.txt");
      slam_->SaveKeyFrameTrajectoryEuRoC(dir + "/KeyFrameTrajectory_EuRoC.txt");
        RCLCPP_INFO(get_logger(), "trajectories written to %s", dir.c_str());
    }
    slam_.reset();
    lio_map_.reset();
  }

 private:
  void imuCallback(const sensor_msgs::msg::Imu::SharedPtr msg) {
    const double t = stamp2sec(msg->header.stamp);
    ORB_SLAM3::IMU::Point sample(
        imu_acc_scale_ * msg->linear_acceleration.x,
        imu_acc_scale_ * msg->linear_acceleration.y,
        imu_acc_scale_ * msg->linear_acceleration.z,
        msg->angular_velocity.x, msg->angular_velocity.y, msg->angular_velocity.z, t);
    {
      // history used by the LiDAR deskewer (must not be consumed by the tracker)
      const double ax = imu_acc_scale_ * msg->linear_acceleration.x;
      const double ay = imu_acc_scale_ * msg->linear_acceleration.y;
      const double az = imu_acc_scale_ * msg->linear_acceleration.z;
      std::lock_guard<std::mutex> lock(imu_hist_mutex_);
      imu_hist_.push_back(ImuSample{t, Eigen::Vector3d(ax, ay, az),
                                    Eigen::Vector3d(msg->angular_velocity.x,
                                                    msg->angular_velocity.y,
                                                    msg->angular_velocity.z)});
      while (!imu_hist_.empty() && imu_hist_.front().t < t - 3.0) imu_hist_.pop_front();
      tryInitDeskewLocked();
    }
    // ---- static window detection (only within the first 5 s) --------------
    const double ax = imu_acc_scale_ * msg->linear_acceleration.x;
    const double ay = imu_acc_scale_ * msg->linear_acceleration.y;
    const double az = imu_acc_scale_ * msg->linear_acceleration.z;
    // lidar_only has no ORB-SLAM3 to feed, and the deskew initialiser already
    // measures gravity + gyro bias for the LIO, so skip the static window entirely
    if (use_imu_preinit_ && !imu_preinit_tried_ && !lidar_only_) {
      if (imu_first_t_ < 0.0) imu_first_t_ = t;
      imu_static_buf_.push_back(ImuSampleT{t, Eigen::Vector3d(ax, ay, az),
                                          Eigen::Vector3d(msg->angular_velocity.x,
                                                          msg->angular_velocity.y,
                                                          msg->angular_velocity.z)});
      while (!imu_static_buf_.empty() && imu_static_buf_.front().t < t - 1.2)
        imu_static_buf_.erase(imu_static_buf_.begin());
      const double span = t - imu_static_buf_.front().t;
      if (span >= 1.0 && imu_static_buf_.size() >= 100) {
        size_t n = imu_static_buf_.size();
        Eigen::Vector3d ma = Eigen::Vector3d::Zero(), mg = Eigen::Vector3d::Zero();
        for (const auto &s2 : imu_static_buf_) { ma += s2.a; mg += s2.g; }
        ma /= double(n); mg /= double(n);
        Eigen::Vector3d va = Eigen::Vector3d::Zero(), vg = Eigen::Vector3d::Zero();
        for (const auto &s2 : imu_static_buf_) {
          va += (s2.a - ma).cwiseAbs2();
          vg += (s2.g - mg).cwiseAbs2();
        }
        const double a_std = std::sqrt((va / double(n)).sum());
        const double g_std = std::sqrt((vg / double(n)).sum());
        const double a_norm = ma.norm();
        if (g_std < 0.01 && a_std < 0.10 && std::fabs(a_norm - 9.81) < 0.30) {
          imu_preinit_ok_ = true;
          imu_preinit_tried_ = true;
          const Eigen::Vector3d gdir = -ma.normalized();
          if (slam_)   // lidar_only: no ORB-SLAM3 to hand the pre-initialisation to
            slam_->SetInitialImuState(std::vector<double>{gdir.x(), gdir.y(), gdir.z()},
                                      std::vector<double>{mg.x(), mg.y(), mg.z()},
                                      std::vector<double>{0.0, 0.0, 0.0});
          RCLCPP_INFO(get_logger(),
                      "[IMU-PREINIT] static window %.2f s (t=%.2f): |a|=%.3f m/s2 "
                      "gyro_std=%.4f acc_std=%.3f -> bg=(%.4f %.4f %.4f) g_dir=(%.3f %.3f %.3f)",
                      span, t - imu_first_t_, a_norm, g_std, a_std, mg.x(), mg.y(), mg.z(),
                      gdir.x(), gdir.y(), gdir.z());
        } else if (t - imu_first_t_ > 5.0) {
          imu_preinit_tried_ = true;
          RCLCPP_INFO(get_logger(),
                      "[IMU-PREINIT] skipped: no static window in the first 5 s "
                      "(gyro_std=%.4f acc_std=%.3f |a|=%.3f)",
                      g_std, a_std, a_norm);
        }
      }
    }

    std::lock_guard<std::mutex> lock(imu_mutex_);
    imu_queue_.push_back(sample);
    while (static_cast<int>(imu_queue_.size()) > max_imu_queue_) imu_queue_.pop_front();
  }

  void imageCallback(const sensor_msgs::msg::Image::SharedPtr msg) {
    if (!slam_ && !lidar_only_) return;
    PendingImage pending;
    pending.t_physical = stamp2sec(msg->header.stamp) + img_time_offset_;
    pending.stamp = msg->header.stamp;
    if (lidar_only_) {
      // LiDAR-only mode: the image is used purely as a clock, so skip the decode
      pending_images_.push_back(std::move(pending));
      processPending();
      return;
    }
    try {
      if (msg->encoding == "mono8") {
        pending.image = cv_bridge::toCvCopy(msg, "mono8")->image;
      } else {
        pending.image = cv_bridge::toCvCopy(msg, "bgr8")->image;
      }
    } catch (const std::exception &e) {
      RCLCPP_ERROR(get_logger(), "cv_bridge: %s", e.what());
      return;
    }
    if (image_scale_ != 1.0 && image_scale_ > 0.0) {
      cv::resize(pending.image, pending.image, cv::Size(), image_scale_, image_scale_,
                 cv::INTER_AREA);
    }
    pending_images_.push_back(std::move(pending));
    processPending();
  }

  void processPending() {
    while (!pending_images_.empty()) {
      if (!lidarReadyFor(pending_images_.front().t_physical)) break;
      PendingImage image = std::move(pending_images_.front());
      pending_images_.pop_front();
      processImage(image);
    }
  }

  void processImage(const PendingImage &pending) {
    if (lidar_only_) { processLidarOnly(pending); return; }
    const double t = pending.t_physical;
    std::vector<ORB_SLAM3::IMU::Point> imu_batch;
    {
      std::lock_guard<std::mutex> lock(imu_mutex_);
      while (!imu_queue_.empty() && imu_queue_.front().t <= t) {
        imu_batch.push_back(imu_queue_.front());
        imu_queue_.pop_front();
      }
    }

    // LiDAR -> camera overlay (drawn on a copy, so ORB features stay untouched)
    cv::Mat overlay;
    if (use_lidar_overlay_) {
      overlay = drawLidarOverlay(pending.image, t);
    }

    // LiDAR -> ORB-SLAM3 front-end: give it this frame's deskewed sweep in the
    // IMU/body frame (p_body = R_IL * p_lidar + t_IL)
    if (deskewed_ && !aligned_pts_.empty() && aligned_lines_.size() == aligned_pts_.size()) {
      std::vector<float> xyz;
      xyz.reserve(aligned_pts_.size() * 3);
      for (const auto &pl : aligned_pts_) {
        const Eigen::Vector3d pb = lidar_imu_R_ * Eigen::Vector3d(pl.x, pl.y, pl.z) + lidar_imu_T_;
        xyz.push_back(static_cast<float>(pb.x()));
        xyz.push_back(static_cast<float>(pb.y()));
        xyz.push_back(static_cast<float>(pb.z()));
      }
      slam_->SetLidarFrame(xyz, aligned_lines_);
    }

    const auto t_start = std::chrono::steady_clock::now();
    cv::Mat Tcw = slam_->TrackMonocular(pending.image, t, imu_batch);
    const double ms = std::chrono::duration<double, std::milli>(
                          std::chrono::steady_clock::now() - t_start).count();
    ++frame_count_;
    if (frame_count_ % 20 == 1) {
      RCLCPP_INFO(get_logger(),
                  "frame %4zu  t=%.3f  imu=%zu  %6.1f ms  state=%s  tracked=%zu",
                  frame_count_, t, imu_batch.size(), ms,
                  trackingStateName(slam_->GetTrackingState()).c_str(),
                  slam_->GetTrackedMapPoints().size());
    }

    const int state = slam_->GetTrackingState();
    publishState(state, t);
    publishImage(pending.image, pending.stamp);
    if (use_lidar_overlay_ && !overlay.empty()) {
      std_msgs::msg::Header header;
      header.stamp = pending.stamp;
      header.frame_id = "orbslam3_camera";
      auto out = cv_bridge::CvImage(header, "bgr8", overlay).toImageMsg();
      overlay_pub_->publish(*out);
      if (save_overlay_every_ > 0 && ++overlay_saved_count_ % save_overlay_every_ == 0) {
        const std::string dir = output_dir_.empty() ? std::string(".") : output_dir_;
        std::system(("mkdir -p '" + dir + "'").c_str());
        char name[512];
        const size_t idx = overlay_saved_count_ / save_overlay_every_;
        std::snprintf(name, sizeof(name), "%s/overlay_%04zu.png", dir.c_str(), idx);
        cv::imwrite(name, overlay);
        // also dump the raw frame so the projection can be diffed/verified offline
        std::snprintf(name, sizeof(name), "%s/rawimage_%04zu.png", dir.c_str(), idx);
        cv::Mat raw8 = pending.image;
        if (raw8.channels() == 1) cv::cvtColor(raw8, raw8, cv::COLOR_GRAY2BGR);
        cv::imwrite(name, raw8);
      }
    }
    if (!Tcw.empty()) {
      publishPose(Tcw, t);
      publishMapPoints(pending.stamp);
    } else {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                           "no pose (state=%s, %zu imu samples)",
                           trackingStateName(state).c_str(), imu_batch.size());
    }
  }

  /// World-frame velocity averaged over deskew_vel_span_ seconds, from the pose
  /// history. A per-frame pose difference is dominated by estimation noise (a
  /// 5 cm error over a 0.1 s frame reads as 0.5 m/s) and, because the result
  /// drives the deskewer, it closes a positive feedback loop -- first found in
  /// the LiDAR-only test, where it inflated the path 3.4x. Returns false while
  /// the averaging window is still too short, so the caller can fall back to the
  /// IMU prediction (LIO) or to a one-step difference (VIO).
  bool velocityFromHistory(double t, const Eigen::Vector3d &p_now,
                           Eigen::Vector3d &v_out) {
    pos_hist_.push_back(std::make_pair(t, p_now));
    while (pos_hist_.size() > 2 &&
           pos_hist_.front().first < t - deskew_vel_span_)
      pos_hist_.pop_front();
    const double span = t - pos_hist_.front().first;
    if (span <= 0.4) return false;
    v_out = (p_now - pos_hist_.front().second) / span;
    return true;
  }

  // ------------------------------------------------- LiDAR-only odometry --
  // Diagnostic front-end: the pose is produced by scan-to-map registration
  // (point-to-plane Gauss-Newton, ORB_SLAM3::LidarMap::align) against a LiDAR
  // voxel map built from the previous sweeps. The IMU is used ONLY to predict
  // the initial guess and to deskew the sweep -- never as an absolute pose
  // source -- so a drift seen here is a drift of the LiDAR registration itself.
  void processLidarOnly(const PendingImage &pending) {
    const double t = pending.t_physical;

    // 1) cut the sweeps at this time and deskew every point to it (body frame)
    deskewed_ = buildAlignedCloud(t);
    if (!deskewed_ || aligned_pts_.empty()) return;
    std::vector<Eigen::Vector3d> body;
    body.reserve(aligned_pts_.size());
    for (const auto &pl : aligned_pts_) {
      body.push_back(lidar_imu_R_ * Eigen::Vector3d(pl.x, pl.y, pl.z) + lidar_imu_T_);
    }

    // 2) initial guess: propagate the state with the IMU since the last update
    Eigen::Matrix3d R_pred = lio_R_;
    Eigen::Vector3d p_pred = lio_p_, v_pred = lio_v_;
    if (lio_init_ && t > lio_last_t_ + 1e-6 && deskew_ready_) {
      std::lock_guard<std::mutex> lock(imu_hist_mutex_);
      double tc = lio_last_t_;
      Eigen::Matrix3d Rc = lio_R_;
      Eigen::Vector3d pc = lio_p_, vc = lio_v_;
      for (const auto &s : imu_hist_) {
        if (s.t <= tc) continue;
        if (s.t > t) break;
        const double dt = s.t - tc;
        const Eigen::Vector3d w = s.w - gyr_bias_;
        const Eigen::Matrix3d Rmid = Rc * expSO3(0.5 * dt * w);
        const Eigen::Vector3d a_w = Rmid * s.a + g_world_;
        pc += vc * dt + 0.5 * a_w * dt * dt;
        vc += a_w * dt;
        Rc = Rc * expSO3(dt * w);
        tc = s.t;
      }
      if (t > tc) pc += vc * (t - tc);          // constant-velocity tail
      R_pred = Rc; p_pred = pc; v_pred = vc;
    }

    // 3) scan-to-map registration
    bool reg_ok = false;
    ORB_SLAM3::LidarMap::AlignResult ar;
    const auto t_icp = std::chrono::steady_clock::now();
    const bool have_map = lio_map_ && lio_map_->voxelCount() >= 40;
    if (have_map) {
      ar = lio_map_->align(body, R_pred, p_pred, lio_max_iters_, 0.08,
                           lio_max_points_, 6);
      reg_ok = ar.ok && ar.R.allFinite() && ar.t.allFinite();
    }
    const double icp_ms = std::chrono::duration<double, std::milli>(
                              std::chrono::steady_clock::now() - t_icp).count();

    // 4) update the state (the very first sweep defines the world origin)
    if (!lio_init_) {
      lio_R_ = Eigen::Matrix3d::Identity();
      lio_p_ = Eigen::Vector3d::Zero();
      lio_v_ = Eigen::Vector3d::Zero();
      lio_init_ = true;
      RCLCPP_INFO(get_logger(), "LIO origin set at t=%.3f (%zu points)", t, body.size());
    } else if (reg_ok) {
      lio_R_ = ar.R;
      lio_p_ = ar.t;
      // windowed velocity; same damping as the fused path so that the deskewer
      // does not run on a finite difference of the pose it is helping to produce
      Eigen::Vector3d v_fd;
      if (velocityFromHistory(t, lio_p_, v_fd))
        lio_v_ += deskew_vel_gain_ * (v_fd - lio_v_);
      else
        lio_v_ = v_pred;
      ++lio_icp_ok_;
    } else {
      // NO registration: coast on the IMU prediction. This is exactly the
      // failure mode the test exists to expose, so it is counted and reported.
      lio_R_ = R_pred; lio_p_ = p_pred; lio_v_ = v_pred;
      ++lio_icp_fail_;
    }
    lio_last_t_ = t;
    ++lio_frames_;
    ++frame_count_;

    // 5) the sweep becomes part of the LiDAR local map, placed by this state
    {
      std::vector<Eigen::Vector3d> world;
      world.reserve(body.size());
      for (const auto &pb : body) world.push_back(lio_R_ * pb + lio_p_);
      lio_map_->insert(world, lio_frames_);
      if (lio_frames_ % 10 == 0)
        lio_map_->prune(lio_p_, lio_map_range_, lio_frames_, lio_map_max_age_);
    }

    // 6) publish the BODY pose. T_wb^-1 has exactly the shape publishPose()
    //    treats as Tcw, so Rwc/published translation come out as R_wb / p_wb --
    //    which is the frame FAST-LIVO2 reports, so ATE is directly comparable.
    cv::Mat Twb_inv = cv::Mat::eye(4, 4, CV_32F);
    const Eigen::Matrix3d RwbT = lio_R_.transpose();
    const Eigen::Vector3d twbT = -(RwbT * lio_p_);
    for (int i = 0; i < 3; ++i) {
      for (int j = 0; j < 3; ++j) Twb_inv.at<float>(i, j) = static_cast<float>(RwbT(i, j));
      Twb_inv.at<float>(i, 3) = static_cast<float>(twbT(i));
    }
    publishPose(Twb_inv, t);
    // publishPose() derives a *camera* velocity when given a real Tcw; here the
    // pose is the body pose, so restore the body-frame velocity for the deskewer.
    v_body_vis_ = lio_R_.transpose() * lio_v_;

    if (lio_frames_ % 20 == 1) {
      RCLCPP_INFO(get_logger(),
                  "LIO %4d  t=%.3f  icp=%s corr=%d it=%d rms=%.4f  %5.1f ms  "
                  "pos=(%7.2f %7.2f %7.2f)  |v|=%.2f  vox=%zu  ok/fail=%zu/%zu",
                  lio_frames_, t, reg_ok ? "ok" : "FAIL", ar.n_corr, ar.n_iters,
                  ar.rms, icp_ms,
                  lio_p_.x(), lio_p_.y(), lio_p_.z(), lio_v_.norm(),
                  lio_map_ ? lio_map_->voxelCount() : 0, lio_icp_ok_, lio_icp_fail_);
    }
  }

  // ------------------------------------------------------------------ LiDAR --
  void loadCameraIntrinsics() {
    try {
      cv::FileStorage fs(settings_file_, cv::FileStorage::READ);
      if (!fs.isOpened()) throw std::runtime_error("cannot open " + settings_file_);
      const double fx = fs["Camera.fx"], fy = fs["Camera.fy"];
      const double cx = fs["Camera.cx"], cy = fs["Camera.cy"];
      const double k1 = fs["Camera.k1"], k2 = fs["Camera.k2"];
      const double p1 = fs["Camera.p1"], p2 = fs["Camera.p2"];
      K_ = (cv::Mat_<double>(3, 3) << fx, 0, cx, 0, fy, cy, 0, 0, 1);
      D_ = (cv::Mat_<double>(1, 4) << k1, k2, p1, p2);
      cv::Mat Tbc;
      fs["Tbc"] >> Tbc;
      if (!Tbc.empty() && Tbc.rows == 4) {
        cv::Mat Rbc = Tbc.rowRange(0, 3).colRange(0, 3);
        R_body_cam_ = Eigen::Matrix3d::Identity();
        for (int i = 0; i < 3; ++i)
          for (int j = 0; j < 3; ++j)
            R_body_cam_(i, j) = (Rbc.type() == CV_32F) ? Rbc.at<float>(i, j)
                                                       : Rbc.at<double>(i, j);
        RCLCPP_INFO(get_logger(), "Tbc (body <- camera) rotation loaded from settings");
      }
      RCLCPP_INFO(get_logger(),
                  "camera intrinsics (%s): fx %.2f fy %.2f cx %.2f cy %.2f",
                  settings_file_.c_str(), fx, fy, cx, cy);
    } catch (const std::exception &e) {
      K_ = (cv::Mat_<double>(3, 3) << 646.78, 0.0, 313.46, 0.0, 646.66, 261.40, 0.0, 0.0, 1.0);
      D_ = (cv::Mat_<double>(1, 4) << 0.0, 0.0, 0.0, 0.0);
      RCLCPP_WARN(get_logger(), "cannot read intrinsics from %s (%s)",
                  settings_file_.c_str(), e.what());
    }
    R_cl3_ = cv::Matx33d(R_cl_[0], R_cl_[1], R_cl_[2],
                         R_cl_[3], R_cl_[4], R_cl_[5],
                         R_cl_[6], R_cl_[7], R_cl_[8]);
    t_cl3_ = cv::Vec3d(t_cl_[0], t_cl_[1], t_cl_[2]);
  }

  void buildDepthLut() {
    depth_lut_.resize(256);
    for (int i = 0; i < 256; ++i) {
      const double t = i / 255.0;                      // 0 near, 1 far
      const double r = std::clamp(1.5 - std::abs(4.0 * t - 3.0), 0.0, 1.0);
      const double g = std::clamp(1.5 - std::abs(4.0 * t - 2.0), 0.0, 1.0);
      const double b = std::clamp(1.5 - std::abs(4.0 * t - 1.0), 0.0, 1.0);
      depth_lut_[i] = cv::Scalar(b * 255.0, g * 255.0, r * 255.0);   // BGR
    }
  }

  void lidarCallback(const livox_interfaces::msg::CustomMsg::SharedPtr msg) {
    LidarScan scan;
    scan.t_end = stamp2sec(msg->header.stamp);
    scan.t_start = scan.t_end - lidar_sweep_span_;      // header.stamp is the END
    scan.pts.reserve(msg->points.size());
    for (const auto &p : msg->points) {
      // absolute acquisition time of this point
      const double t = scan.t_start + static_cast<double>(p.offset_time) * 1e-9;
      scan.pts.push_back({cv::Point3f(p.x, p.y, p.z), t, static_cast<int>(p.line)});
    }
    {
      std::lock_guard<std::mutex> lock(lidar_mutex_);
      lidar_scans_.push_back(std::move(scan));
      while (static_cast<int>(lidar_scans_.size()) > lidar_buffer_size_) {
        lidar_scans_.pop_front();
      }
    }
    if (!pending_images_.empty()) processPending();   // a waiting image can go now
  }

  /// True when at least one sweep that ends before t_img is available.
  bool lidarReadyFor(double t_img) {
    if (!use_lidar_overlay_) return true;
    std::lock_guard<std::mutex> lock(lidar_mutex_);
    if (lidar_scans_.empty()) return false;
    if (lidar_scans_.front().t_end <= t_img) return true;
    // don't stall forever if the LiDAR stops
    return (lidar_scans_.front().t_start - t_img) > 3.0 * lidar_sweep_span_;
  }

  /// FAST-LIVO2 style point-cloud re-organisation  (cf. sync_packages +
  /// UndistortPcl):
  ///   * everything acquired between the previous cut and this image's exposure
  ///     time is accumulated (the "cur" cloud, = pcl_proc_cur),
  ///   * every point is pulled to the pose at the image exposure time with the
  ///     IMU forward propagation,
  ///   * points that lie after the cut instant are kept for the next image
  ///     (pcl_proc_next).
  /// Estimate gravity + gyro bias from the first (assumed static) seconds.
  void tryInitDeskewLocked() {
    if (deskew_ready_ || !use_lidar_overlay_) return;
    if (imu_hist_.empty()) return;
    if (imu_hist_.back().t - imu_hist_.front().t < deskew_init_time_) return;
    Eigen::Vector3d a_sum = Eigen::Vector3d::Zero(), w_sum = Eigen::Vector3d::Zero();
    for (const auto &smp : imu_hist_) { a_sum += smp.a; w_sum += smp.w; }
    const Eigen::Vector3d a_mean = a_sum / static_cast<double>(imu_hist_.size());
    gyr_bias_ = w_sum / static_cast<double>(imu_hist_.size());
    g_world_ = -a_mean;                     // at rest the accelerometer reads -g
    deskew_ready_ = true;
    R_carry_ = Eigen::Matrix3d::Identity();
    v_carry_ = Eigen::Vector3d::Zero();
    p_carry_ = Eigen::Vector3d::Zero();
    RCLCPP_INFO(get_logger(),
                "deskew init: |g| = %.3f m/s^2  g_world = (%.2f %.2f %.2f)  "
                "gyro bias = (%.4f %.4f %.4f) rad/s  over %zu samples",
                g_world_.norm(), g_world_.x(), g_world_.y(), g_world_.z(),
                gyr_bias_.x(), gyr_bias_.y(), gyr_bias_.z(), imu_hist_.size());
  }

  bool buildAlignedCloud(double t_img) {
    if (!use_lidar_overlay_) return false;
    if (!cut_init_) {                       // first image: one sweep of history
      last_cut_time_ = t_img - lidar_sweep_span_;
      cut_init_ = true;
    }

    std::vector<LidarPointSample> cur = std::move(carry_pts_);
    carry_pts_.clear();
    int n_scans = 0;
    {
      std::lock_guard<std::mutex> lock(lidar_mutex_);
      while (!lidar_scans_.empty() && lidar_scans_.front().t_end <= t_img) {
        for (const auto &sp : lidar_scans_.front().pts) {
          if (sp.t < t_img) cur.push_back(sp);
          else carry_pts_.push_back(sp);         // pcl_proc_next
        }
        lidar_scans_.pop_front();
        ++n_scans;
      }
    }
    cut_scan_count_ = n_scans;
    if (cur.empty()) return false;

    // ---- forward propagation over [last_cut_time_, t_img] -------------------
    std::vector<ImuSample> imu;
    {
      std::lock_guard<std::mutex> lock(imu_hist_mutex_);
      for (const auto &smp : imu_hist_) {
        if (smp.t >= last_cut_time_ - 0.05 && smp.t <= t_img + 0.05) imu.push_back(smp);
      }
    }

    std::vector<PropState> traj;
    const bool have_prop = use_lidar_deskew_ && deskew_ready_ && imu.size() >= 3;
    if (have_prop) {
      PropState st;
      st.t = last_cut_time_;
      st.R = R_carry_;
      st.v = (deskew_vel_mode_ == "visual") ? R_carry_ * v_body_vis_
            : (deskew_vel_mode_ == "imu")  ? v_carry_
                                           : Eigen::Vector3d::Zero();
      v_used_ = st.v;
      st.p = Eigen::Vector3d::Zero();          // only differences matter here
      traj.reserve(imu.size() + 2);
      traj.push_back(st);
      for (const auto &smp : imu) {
        if (smp.t <= last_cut_time_) continue;
        const double t1 = std::min(smp.t, t_img);
        const double dt = t1 - st.t;
        if (dt <= 1e-9) continue;
        const Eigen::Vector3d w = smp.w - gyr_bias_;
        const Eigen::Matrix3d R_mid = st.R * expSO3(0.5 * dt * w);
        const Eigen::Vector3d a_w = R_mid * smp.a + g_world_;
        PropState nx;
        nx.t = t1;
        nx.p = st.p + st.v * dt + 0.5 * a_w * dt * dt;
        nx.v = st.v + a_w * dt;
        nx.R = st.R * expSO3(dt * w);
        nx.a_w = a_w;
        nx.w = w;
        traj.push_back(nx);
        st = nx;
        if (st.t >= t_img - 1e-9) break;
      }
      if (traj.size() >= 2) {
        if (deskew_vel_mode_ == "imu") v_carry_ = traj.back().v;
        R_carry_ = traj.back().R;
        prop_dp_ = (traj.back().p - traj.front().p).norm();
        const Eigen::Matrix3d dR = traj.front().R.transpose() * traj.back().R;
        prop_dtheta_ = std::acos(std::clamp((dR.trace() - 1.0) * 0.5, -1.0, 1.0)) * 57.29578;
        prev_end_R_ = traj.back().R;
        prev_end_p_ = traj.back().p;
        prev_end_valid_ = true;
      }
    }

    // ---- per-point compensation to the image exposure time ------------------
    aligned_pts_.clear();
    aligned_lines_.clear();
    aligned_pts_.reserve(cur.size());
    aligned_lines_.reserve(cur.size());
    const Eigen::Matrix3d extR = lidar_imu_R_;
    const Eigen::Vector3d extT = lidar_imu_T_;
    const Eigen::Matrix3d extR_inv = extR.transpose();
    double disp_sum = 0.0, disp_max = 0.0;
    size_t k = 0;
    for (const auto &smp : cur) {
      const Eigen::Vector3d P_l(smp.p.x, smp.p.y, smp.p.z);
      if (!have_prop) {
        aligned_pts_.push_back(smp.p);
        aligned_lines_.push_back(smp.line);
        continue;                                   // no IMU yet
      }

      // clamp to the propagated window (points older than the cut use its start)
      const double tp = std::min(std::max(smp.t, traj.front().t), traj.back().t);
      while (k + 2 < traj.size() && traj[k + 1].t <= tp) ++k;
      const PropState &head = traj[k];
      const PropState &ref = traj.back();               // pose at the image time
      const double dt = tp - head.t;
      const Eigen::Matrix3d R_i = head.R * expSO3(dt * head.w);
      const Eigen::Vector3d T_ei =
          head.p + head.v * dt + 0.5 * head.a_w * dt * dt - ref.p;
      const Eigen::Vector3d P_c =
          extR_inv * (ref.R.transpose() * (R_i * (extR * P_l + extT) + T_ei) - extT);
      disp_sum += (P_c - P_l).norm();
      disp_max = std::max(disp_max, (P_c - P_l).norm());
      aligned_pts_.push_back(cv::Point3f(static_cast<float>(P_c.x()),
                                         static_cast<float>(P_c.y()),
                                         static_cast<float>(P_c.z())));
      aligned_lines_.push_back(smp.line);
    }
    deskew_disp_mean_ = disp_sum / static_cast<double>(aligned_pts_.size());
    deskew_disp_max_ = disp_max;
    cut_span_ = t_img - last_cut_time_;
    last_cut_time_ = t_img;                 // FAST-LIVO2: last_lio_update_time
    return true;
  }

  /// Project the aligned (cut + deskewed) cloud into the image, colour = depth.
  cv::Mat drawLidarOverlay(const cv::Mat &image, double t_img) {
    cv::Mat bgr;
    if (image.channels() == 1) {
      cv::cvtColor(image, bgr, cv::COLOR_GRAY2BGR);
    } else {
      bgr = image.clone();
    }
    if (bgr.type() != CV_8UC3) return bgr;

    deskewed_ = buildAlignedCloud(t_img);
    if (!deskewed_) return bgr;

    std::vector<cv::Point3f> cam;
    cam.reserve(aligned_pts_.size());
    for (const auto &p : aligned_pts_) {                    // camera <- LiDAR
      const cv::Vec3d c = R_cl3_ * cv::Vec3d(p.x, p.y, p.z) + t_cl3_;
      cam.emplace_back(float(c[0]), float(c[1]), float(c[2]));
    }
    std::vector<cv::Point2f> uv;
    cv::projectPoints(cam, cv::Vec3d(0, 0, 0), cv::Vec3d(0, 0, 0), K_, D_, uv);

    int in_frame = 0;
    double dmin = 1e9, dmax = -1e9;
    const int h = bgr.rows, w = bgr.cols;
    const int r = std::max(0, lidar_point_radius_);
    for (size_t i = 0; i < uv.size(); ++i) {
      const float z = cam[i].z;
      if (z < lidar_min_depth_ || z > lidar_max_depth_) continue;
      const int u = static_cast<int>(std::lround(uv[i].x));
      const int v = static_cast<int>(std::lround(uv[i].y));
      if (u < r || v < r || u >= w - r || v >= h - r) continue;
      ++in_frame;
      dmin = std::min(dmin, static_cast<double>(z));
      dmax = std::max(dmax, static_cast<double>(z));
      const double tn = (z - lidar_min_depth_) /
                        std::max(lidar_max_depth_ - lidar_min_depth_, 1e-3);
      const cv::Scalar &col = depth_lut_[static_cast<int>(std::clamp(tn, 0.0, 1.0) * 255.0)];
      const cv::Vec3b bgr_col(static_cast<uchar>(col[0]), static_cast<uchar>(col[1]),
                              static_cast<uchar>(col[2]));
      for (int dy = -r; dy <= r; ++dy) {
        cv::Vec3b *row = bgr.ptr<cv::Vec3b>(v + dy);
        for (int dx = -r; dx <= r; ++dx) row[u + dx] = bgr_col;
      }
    }

    ++overlay_count_;
    if (overlay_count_ % 20 == 1) {
      RCLCPP_INFO(get_logger(),
                  "lidar overlay: %d/%zu pts in frame (%.1f%%)  depth %.1f..%.1f m  "
                  "cut=%.4f s (%d sweep%s)  deskew=%s",
                  in_frame, aligned_pts_.size(),
                  100.0 * in_frame / std::max<size_t>(aligned_pts_.size(), 1),
                  in_frame ? dmin : 0.0, in_frame ? dmax : 0.0, cut_span_,
                  cut_scan_count_, cut_scan_count_ == 1 ? "" : "s",
                  deskewed_ ? "on" : "off");
      RCLCPP_INFO(get_logger(),
                  "  deskew moved points: mean %.1f cm, max %.1f cm   |v| = %.2f m/s"
                  "   propagated step: |dp| = %.3f m, dtheta = %.2f deg",
                  100.0 * deskew_disp_mean_, 100.0 * deskew_disp_max_, v_used_.norm(),
                  prop_dp_, prop_dtheta_);
    }
    char text[128];
    std::snprintf(text, sizeof(text), "LiDAR %d pts  %.1f-%.1f m",
                  in_frame, in_frame ? dmin : 0.0, in_frame ? dmax : 0.0);
    cv::putText(bgr, text, cv::Point(8, 20), cv::FONT_HERSHEY_SIMPLEX, 0.5,
                cv::Scalar(0, 255, 255), 1, cv::LINE_AA);
    return bgr;
  }

  /// Complete trajectory across map resets (ORB-SLAM3's own save keeps only the
  /// map that is active at the end). Written before Shutdown() on purpose.
  void writeOwnTrajectory(const std::string &dir) {
    std::ofstream all(dir + "/trajectory_all_tum.txt");
    for (const auto &ps : pose_history_) {
      all << std::fixed << std::setprecision(6) << stamp2sec(ps.header.stamp) << " "
          << std::setprecision(9)
          << ps.pose.position.x << " " << ps.pose.position.y << " " << ps.pose.position.z << " "
          << ps.pose.orientation.x << " " << ps.pose.orientation.y << " "
          << ps.pose.orientation.z << " " << ps.pose.orientation.w << "\n";
    }
    RCLCPP_INFO(get_logger(), "full trajectory (%zu poses) -> %s/trajectory_all_tum.txt",
                pose_history_.size(), dir.c_str());
  }

  void publishState(int state, double t) {
    const std::string name = trackingStateName(state);
    if (name != last_state_) {
      RCLCPP_INFO(get_logger(), "tracking state -> %s (t=%.3f)", name.c_str(), t);
      last_state_ = name;
    }
    std_msgs::msg::String out;
    out.data = name;
    state_pub_->publish(out);
  }

  void publishImage(const cv::Mat &image, const builtin_interfaces::msg::Time &stamp) {
    std_msgs::msg::Header header;
    header.stamp = stamp;
    header.frame_id = "orbslam3_camera";
    auto msg = cv_bridge::CvImage(header, image.channels() == 1 ? "mono8" : "bgr8", image)
                   .toImageMsg();
    image_pub_->publish(*msg);
  }

  void publishPose(const cv::Mat &Tcw, double t) {
    // Tcw = world -> camera ; camera centre in world = -R^T t
    if (Tcw.empty() || Tcw.rows != 4 || Tcw.cols != 4 || !cv::checkRange(Tcw)) {
      return;   // guard against the occasional NaN pose at a map change
    }
    cv::Mat Rwc = Tcw.rowRange(0, 3).colRange(0, 3).t();
    cv::Mat twc = -Rwc * Tcw.rowRange(0, 3).col(3);
    Eigen::Vector3d twc_mat(twc.at<float>(0), twc.at<float>(1), twc.at<float>(2));
    Eigen::Matrix3d Rwc_mat;
    for (int i = 0; i < 3; ++i)
      for (int j = 0; j < 3; ++j) Rwc_mat(i, j) = Rwc.at<float>(i, j);

    // visual body velocity, used as the sweep-start velocity of the deskewer
    {
      const Eigen::Vector3d twc(twc_mat(0), twc_mat(1), twc_mat(2));
      Eigen::Vector3d v_world = Eigen::Vector3d::Zero();
      bool have_v = velocityFromHistory(t, twc, v_world);
      if (!have_v && prev_pose_valid_) {
        // window still filling: a one-step difference is fine for a few frames
        const double dt = t - prev_pose_t_;
        if (dt > 1e-3 && dt < 0.5) {
          v_world = (twc - prev_pose_p_) / dt;
          have_v = true;
        }
      }
      if (have_v) {
        const Eigen::Vector3d v_cam = Rwc_mat.transpose() * v_world;
        const Eigen::Vector3d v_body_raw = R_body_cam_ * v_cam;
        // damped: see deskew_vel_gain above. gain = 1 reproduces the old
        // assignment exactly, so the A/B is a parameter change, not a rebuild.
        v_body_vis_ += deskew_vel_gain_ * (v_body_raw - v_body_vis_);
      }
      prev_pose_p_ = twc;
      prev_pose_t_ = t;
      prev_pose_valid_ = true;
    }

    geometry_msgs::msg::PoseStamped pose;
    pose.header.stamp = toStamp(t);   // image timestamp = dataset clock
    pose.header.frame_id = path_msg_.header.frame_id;
    pose.pose.position.x = twc.at<float>(0);
    pose.pose.position.y = twc.at<float>(1);
    pose.pose.position.z = twc.at<float>(2);

    // rotation matrix -> quaternion
    const double r00 = Rwc.at<float>(0, 0), r01 = Rwc.at<float>(0, 1), r02 = Rwc.at<float>(0, 2);
    const double r10 = Rwc.at<float>(1, 0), r11 = Rwc.at<float>(1, 1), r12 = Rwc.at<float>(1, 2);
    const double r20 = Rwc.at<float>(2, 0), r21 = Rwc.at<float>(2, 1), r22 = Rwc.at<float>(2, 2);
    const double trace = r00 + r11 + r22;
    double qw, qx, qy, qz;
    if (trace > 0.0) {
      const double s = std::sqrt(trace + 1.0) * 2.0;
      qw = 0.25 * s; qx = (r21 - r12) / s; qy = (r02 - r20) / s; qz = (r10 - r01) / s;
    } else if (r00 > r11 && r00 > r22) {
      const double s = std::sqrt(1.0 + r00 - r11 - r22) * 2.0;
      qw = (r21 - r12) / s; qx = 0.25 * s; qy = (r01 + r10) / s; qz = (r02 + r20) / s;
    } else if (r11 > r22) {
      const double s = std::sqrt(1.0 + r11 - r00 - r22) * 2.0;
      qw = (r02 - r20) / s; qx = (r01 + r10) / s; qy = 0.25 * s; qz = (r12 + r21) / s;
    } else {
      const double s = std::sqrt(1.0 + r22 - r00 - r11) * 2.0;
      qw = (r10 - r01) / s; qx = (r02 + r20) / s; qy = (r12 + r21) / s; qz = 0.25 * s;
    }
    pose.pose.orientation.w = qw;
    pose.pose.orientation.x = qx;
    pose.pose.orientation.y = qy;
    pose.pose.orientation.z = qz;

    path_msg_.poses.push_back(pose);
    ++poses_published_;
    pose_history_.push_back(pose);
    path_msg_.header.stamp = pose.header.stamp;
    path_pub_->publish(path_msg_);

    nav_msgs::msg::Odometry odom;
    odom.header = pose.header;
    odom.child_frame_id = "orbslam3_camera";
    odom.pose.pose = pose.pose;
    odom_pub_->publish(odom);

    geometry_msgs::msg::TransformStamped tf;
    tf.header = pose.header;
    tf.child_frame_id = "orbslam3_camera";
    tf.transform.translation.x = pose.pose.position.x;
    tf.transform.translation.y = pose.pose.position.y;
    tf.transform.translation.z = pose.pose.position.z;
    tf.transform.rotation = pose.pose.orientation;
    tf_broadcaster_->sendTransform(tf);
  }

  void publishMapPoints(const builtin_interfaces::msg::Time &stamp) {
    const std::vector<ORB_SLAM3::MapPoint *> points = slam_->GetTrackedMapPoints();
    std::vector<float> data;
    data.reserve(points.size() * 3);
    for (auto *p : points) {
      if (!p || p->isBad()) continue;
      const cv::Mat pos = p->GetWorldPos();
      if (pos.empty() || pos.rows * pos.cols < 3) continue;
      const float *v = pos.ptr<float>(0);
      data.push_back(v[0]);
      data.push_back(v[1]);
      data.push_back(v[2]);
    }
    if (data.empty()) return;

    sensor_msgs::msg::PointCloud2 msg;
    msg.header.stamp = stamp;
    msg.header.frame_id = path_msg_.header.frame_id;
    msg.height = 1;
    msg.width = static_cast<uint32_t>(data.size() / 3);
    msg.is_bigendian = false;
    msg.is_dense = true;
    msg.point_step = 12;
    msg.row_step = msg.point_step * msg.width;
    msg.fields.resize(3);
    const char *names[3] = {"x", "y", "z"};
    for (int i = 0; i < 3; ++i) {
      msg.fields[i].name = names[i];
      msg.fields[i].offset = 4 * i;
      msg.fields[i].datatype = sensor_msgs::msg::PointField::FLOAT32;
      msg.fields[i].count = 1;
    }
    msg.data.resize(data.size() * sizeof(float));
    std::memcpy(msg.data.data(), data.data(), msg.data.size());
    map_pub_->publish(msg);
  }

  std::string voc_file_, settings_file_, image_topic_, imu_topic_, output_dir_;
  std::string sensor_mode_ = "imu_monocular";
  size_t frame_count_ = 0;
  size_t poses_published_ = 0;
  std::vector<geometry_msgs::msg::PoseStamped> pose_history_;
  double image_scale_ = 0.5;
  double img_time_offset_ = 0.1;
  double imu_acc_scale_ = 9.81;
  bool use_viewer_ = false;
  bool save_trajectory_ = true;
  int max_imu_queue_ = 20000;


  // LiDAR overlay
  bool use_lidar_overlay_ = true;
  std::string lidar_topic_;
  // ---- IMU static pre-initialization -------------------------------------
  // If the sequence starts with a stationary window, the gyro bias and the
  // gravity direction can be measured directly instead of being estimated by the
  // visual-inertial initialization. No static window -> silently skip.
  struct ImuSampleT { double t; Eigen::Vector3d a, g; };
  std::vector<ImuSampleT> imu_static_buf_;
  double imu_first_t_ = -1.0;
  bool imu_preinit_tried_ = false;
  bool use_imu_preinit_ = true;
  bool imu_preinit_ok_ = false;

  std::deque<LidarScan> lidar_scans_;      // sweeps not consumed yet
  std::vector<LidarPointSample> carry_pts_; // points after the previous cut
  std::vector<cv::Point3f> aligned_pts_;    // deskewed cloud in the t_img LiDAR frame
  std::vector<int> aligned_lines_;          // scan-line id per aligned point
  double last_cut_time_ = 0.0;             // FAST-LIVO2: meas.last_lio_update_time
  bool cut_init_ = false;
  int cut_scan_count_ = 0;
  double cut_span_ = 0.0;
  double lidar_sweep_span_ = 0.1;
  bool lidar_stamp_is_end_ = true;
  // motion compensation
  bool use_lidar_deskew_ = true;
  bool deskew_invert_ = false;
  bool deskew_stats_ = false;
  std::string deskew_vel_mode_ = "visual";
  double deskew_vel_gain_ = 1.0;
  Eigen::Matrix3d R_body_cam_ = Eigen::Matrix3d::Identity();
  Eigen::Vector3d v_body_vis_ = Eigen::Vector3d::Zero();
  Eigen::Vector3d v_used_ = Eigen::Vector3d::Zero();
  Eigen::Vector3d prev_pose_p_ = Eigen::Vector3d::Zero();
  double prev_pose_t_ = 0.0;
  bool prev_pose_valid_ = false;
  bool deskewed_ = false;
  double deskew_init_time_ = 0.5;
  bool deskew_ready_ = false;
  Eigen::Vector3d g_world_ = Eigen::Vector3d(0.0, 0.0, -9.81);
  Eigen::Vector3d gyr_bias_ = Eigen::Vector3d::Zero();
  Eigen::Vector3d v_carry_ = Eigen::Vector3d::Zero();
  Eigen::Vector3d p_carry_ = Eigen::Vector3d::Zero();
  Eigen::Matrix3d prev_end_R_ = Eigen::Matrix3d::Identity();
  Eigen::Vector3d prev_end_p_ = Eigen::Vector3d::Zero();
  bool prev_end_valid_ = false;
  double prop_dp_ = 0.0;
  double prop_dtheta_ = 0.0;
  Eigen::Matrix3d R_carry_ = Eigen::Matrix3d::Identity();
  Eigen::Matrix3d lidar_imu_R_ = Eigen::Matrix3d::Identity();
  Eigen::Vector3d lidar_imu_T_ = Eigen::Vector3d::Zero();
  std::deque<ImuSample> imu_hist_;
  std::mutex imu_hist_mutex_;
  double deskew_disp_mean_ = 0.0;
  double deskew_disp_max_ = 0.0;
  double xsw_sum_ = 0.0;
  size_t xsw_count_ = 0;
  double score_raw_sum_ = 0.0;
  double score_deskew_sum_ = 0.0;
  size_t score_count_ = 0;
  double lidar_min_depth_ = 0.3;
  double lidar_max_depth_ = 20.0;
  int lidar_point_radius_ = 2;
  int lidar_buffer_size_ = 20;
  int save_overlay_every_ = 0;
  std::deque<PendingImage> pending_images_;
  std::mutex lidar_mutex_;
  double assoc_dt_ = 0.0;
  size_t overlay_count_ = 0;
  size_t overlay_saved_count_ = 0;
  std::vector<double> R_cl_, t_cl_;
  cv::Matx33d R_cl3_ = cv::Matx33d::eye();
  cv::Vec3d t_cl3_ = cv::Vec3d(0.0, 0.0, 0.0);
  cv::Mat K_, D_;
  std::vector<cv::Scalar> depth_lut_;
  rclcpp::Subscription<livox_interfaces::msg::CustomMsg>::SharedPtr lidar_sub_;
  rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr overlay_pub_;

  std::unique_ptr<ORB_SLAM3::System> slam_;

  // ---- LiDAR-only odometry (diagnostic mode, see processLidarOnly) --------
  bool lidar_only_ = false;
  int lio_max_iters_ = 8;
  int lio_max_points_ = 1200;
  double lio_map_leaf_ = 0.3;
  double lio_map_range_ = 60.0;
  int lio_map_max_age_ = 300;
  double deskew_vel_span_ = 1.0;
  std::deque<std::pair<double, Eigen::Vector3d>> pos_hist_;   // for the velocity
  std::unique_ptr<ORB_SLAM3::LidarMap> lio_map_;
  Eigen::Matrix3d lio_R_ = Eigen::Matrix3d::Identity();   // world <- body
  Eigen::Vector3d lio_p_ = Eigen::Vector3d::Zero();
  Eigen::Vector3d lio_v_ = Eigen::Vector3d::Zero();       // world frame
  bool lio_init_ = false;
  double lio_last_t_ = 0.0;
  int lio_frames_ = 0;
  size_t lio_icp_ok_ = 0;
  size_t lio_icp_fail_ = 0;

  std::deque<ORB_SLAM3::IMU::Point> imu_queue_;
  std::mutex imu_mutex_;
  std::string last_state_;

  nav_msgs::msg::Path path_msg_;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr path_pub_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr map_pub_;
  rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr image_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr state_pub_;
  std::shared_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr image_sub_;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub_;
};

// ---- crash handler ---------------------------------------------------------
// The type-II crash (SIGSEGV with no NaN, right after RECENTLY_LOST) does not
// reproduce under gdb: 3/3 gdb runs completed (attempts 2 and 3 reached frame
// 1181, state=OK) against ~43% crashes when run normally. That points at a
// timing/race, and gdb changes thread scheduling enough to hide it. Core dumps
// are not available on this box (core_pattern pipes to apport, `ulimit -c 0`,
// no coredumpctl), so the process reports its own crash instead: a SIGSEGV
// handler on an alternate stack dumps the crashing thread's backtrace and the
// module map, which is what turn_raw_address_into_a_symbol offline needs
//   addr2line -f -C -e <module> <addr - module_base>
#include <execinfo.h>
#include <signal.h>
#include <unistd.h>
#include <fcntl.h>
#include <sys/syscall.h>
#include <ucontext.h>
#include <cstdlib>

namespace {
void *gCrashAltStack = nullptr;

void crashHandler(int sig, siginfo_t *info, void *uctx) {
  const int fd = 2;
  char buf[512];
  int n = std::snprintf(buf, sizeof(buf),
                        "\n[CRASH-HANDLER] signal %d at addr %p, tid %ld, pid %d\n",
                        sig, info ? info->si_addr : nullptr,
                        (long)syscall(SYS_gettid), (int)getpid());
  if (n > 0) { ssize_t w = write(fd, buf, (size_t)n); (void)w; }
#ifdef __x86_64__
  if (uctx) {
    const ucontext_t *uc = static_cast<const ucontext_t *>(uctx);
    n = std::snprintf(buf, sizeof(buf), "[CRASH-HANDLER] rip=%llx rsp=%llx rbp=%llx\n",
                      (unsigned long long)uc->uc_mcontext.gregs[REG_RIP],
                      (unsigned long long)uc->uc_mcontext.gregs[REG_RSP],
                      (unsigned long long)uc->uc_mcontext.gregs[REG_RBP]);
    if (n > 0) { ssize_t w = write(fd, buf, (size_t)n); (void)w; }
  }
#endif
  int mfd = open("/proc/self/maps", O_RDONLY);
  if (mfd >= 0) {
    const char *hdr = "[CRASH-HANDLER] ---- /proc/self/maps ----\n";
    ssize_t w = write(fd, hdr, std::strlen(hdr)); (void)w;
    char mb[4096];
    ssize_t nr;
    while ((nr = read(mfd, mb, sizeof(mb))) > 0) { ssize_t w2 = write(fd, mb, (size_t)nr); (void)w2; }
    close(mfd);
  }
  const char *bh = "[CRASH-HANDLER] ---- backtrace ----\n";
  ssize_t w = write(fd, bh, std::strlen(bh)); (void)w;
  void *frames[64];
  const int nf = backtrace(frames, 64);
  backtrace_symbols_fd(frames, nf, fd);
  _exit(139);
}

void installCrashHandler() {
  gCrashAltStack = std::malloc(SIGSTKSZ * 4);
  if (gCrashAltStack) {
    stack_t ss;
    ss.ss_sp = gCrashAltStack;
    ss.ss_size = SIGSTKSZ * 4;
    ss.ss_flags = 0;
    sigaltstack(&ss, nullptr);
  }
  struct sigaction sa;
  std::memset(&sa, 0, sizeof(sa));
  sa.sa_sigaction = crashHandler;
  sa.sa_flags = SA_SIGINFO | SA_ONSTACK;
  sigemptyset(&sa.sa_mask);
  sigaction(SIGSEGV, &sa, nullptr);
  sigaction(SIGBUS, &sa, nullptr);
  sigaction(SIGABRT, &sa, nullptr);
}
}  // namespace

int main(int argc, char **argv) {
  installCrashHandler();
  rclcpp::init(argc, argv);
  auto node = std::make_shared<Orbslam3VioNode>();
  try {
    rclcpp::spin(node);
  } catch (const std::exception &e) {
    RCLCPP_ERROR(node->get_logger(), "spin stopped: %s", e.what());
  }
  node->finish();
  rclcpp::shutdown();
  return 0;
}
