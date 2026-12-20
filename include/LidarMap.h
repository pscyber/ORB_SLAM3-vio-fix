/**
* This file is part of a ROS 2 / ORB-SLAM3 based LiDAR-Visual-Inertial system.
*
* Front-end LiDAR local map: a voxel-hashed collection of recent LiDAR points
* that answers "give me the best plane / line around this point" queries.
*
* It is deliberately independent from ORB-SLAM3's visual Map: the LiDAR and the
* visual local maps are not fused at this stage, the LiDAR map only provides
* geometric constraints for the current frame pose.
*/

#ifndef LIDAR_MAP_H
#define LIDAR_MAP_H

#include <Eigen/Eigen>
#include <cstdint>
#include <mutex>
#include <unordered_map>
#include <vector>

namespace ORB_SLAM3
{

class LidarMap
{
public:
    struct Plane
    {
        Eigen::Vector3d normal = Eigen::Vector3d(0, 0, 1);
        Eigen::Vector3d point = Eigen::Vector3d::Zero();
        double residual = 0.0;      // |n . (p - q)|
        int n_neighbours = 0;
        // Variance of the fitted plane's offset along its normal, in m^2.
        // This is the cheap scalar form of FAST-LIVO2's plane_var_: with the PCA
        // eigenvalues of the neighbourhood, the smallest one divided by the number
        // of points is exactly the variance with which the plane *position* along
        // the normal is determined. Together with the point/map noise it becomes
        // FAST-LIVO2's sigma_l, i.e. a per-residual weight instead of a constant.
        double sigma2 = 0.0;
        double radius = 0.0;        // sqrt(largest eigenvalue) = plane extent
        // Landmark id of this plane patch, derived from its voxel key. This is
        // what makes a plane a *shared* landmark: every frame that fits a plane
        // in the same voxel gets the same id, so the back-end can group the
        // observations and connect them to several pose vertices at once.
        int64_t lm_id = 0;
    };

    struct Line
    {
        Eigen::Vector3d direction = Eigen::Vector3d(1, 0, 0);
        Eigen::Vector3d point = Eigen::Vector3d::Zero();
        double residual = 0.0;      // distance to the fitted line
        int n_neighbours = 0;
        double sigma2 = 0.0;        // offset variance along the line
        int64_t lm_id = 0;          // landmark id, as for Plane
    };

    LidarMap(double leaf = 0.3, int max_points_per_voxel = 24);

    void clear();
    size_t size() const;                 // number of stored points
    size_t voxelCount() const;           // number of occupied voxels

    /// Insert world-frame points (typically one deskewed sweep).
    void insert(const std::vector<Eigen::Vector3d> &world_points, int frame_id);

    /// Fit a plane from the map points around @p p. Returns false if the
    /// neighbourhood is not planar enough.
    bool queryPlane(const Eigen::Vector3d &p, Plane &plane,
                    int k = 6, double planarity_th = 0.12) const;

    /// Fit a line from the map points around @p p (for corner features).
    bool queryLine(const Eigen::Vector3d &p, Line &line,
                   int k = 6, double linearity_th = 0.35) const;

    struct AlignResult
    {
        bool ok = false;
        Eigen::Matrix3d R = Eigen::Matrix3d::Identity();   // world <- body
        Eigen::Vector3d t = Eigen::Vector3d::Zero();
        int n_corr = 0;
        int n_iters = 0;
        double rms = 0.0;
        // Normal equations of the last iteration (left/world perturbation, the
        // ordering is [omega, v]). Buildings constrain only a few directions --
        // the rest is free sliding -- so callers can project the correction onto
        // the well conditioned subspace instead of trusting all 6 DoFs.
        Eigen::Matrix<double, 6, 6> H = Eigen::Matrix<double, 6, 6>::Zero();
        Eigen::Matrix<double, 6, 1> lambda = Eigen::Matrix<double, 6, 1>::Zero();
        double cond = -1.0;                       // lambda_min / lambda_max
    };

    /// Scan-to-map registration (point-to-plane Gauss-Newton) of a body-frame
    /// sweep against the local map, starting from T_wb = (R_init, t_init).
    /// This is the visual-independent pose source used when visual tracking
    /// fails, so it also reports how many correspondences and the final RMS.
    AlignResult align(const std::vector<Eigen::Vector3d> &body_points,
                      const Eigen::Matrix3d &R_init, const Eigen::Vector3d &t_init,
                      int max_iters = 6, double huber = 0.08,
                      int max_points = 900, int k_nb = 6) const;

    /// Copy the stored points within @p radius of @p center (world frame).
    void exportPointsNear(const Eigen::Vector3d &center, double radius,
                          std::vector<Eigen::Vector3d> &out) const;

    /// March along a ray and return the range of the first accumulated surface
    /// (~2 points within @p radius of the ray). Suited to a sparse, non-repetitive
    /// Livox scan, where single-sweep angular binning has too few points per cell
    /// but the accumulated voxel map is dense.
    bool raycast(const Eigen::Vector3d &origin, const Eigen::Vector3d &direction,
                 double tmax, double step, double radius, double &t_hit) const;

    /// Apply the same global transform (p' = s*R*p + t) that ORB-SLAM3 applied to
    /// its own map, so that both products stay in the same world frame.
    void transform(const Eigen::Matrix3d &R, const Eigen::Vector3d &t, double s);

    /// Sliding window: drop voxels farther than @p radius from @p center, and
    /// voxels not touched for more than @p max_frame_age frames.
    void prune(const Eigen::Vector3d &center, double radius, int current_frame,
               int max_frame_age);

    double leafSize() const { return mLeaf; }

private:
    struct Voxel
    {
        std::vector<Eigen::Vector3d> pts;
        int last_frame = -1;
    };

    struct Key
    {
        int64_t x, y, z;
        bool operator==(const Key &o) const { return x == o.x && y == o.y && z == o.z; }
    };

    struct KeyHash
    {
        size_t operator()(const Key &k) const
        {
            // simple but well mixed 64-bit hash
            uint64_t h = static_cast<uint64_t>(k.x) * 73856093ull ^
                         static_cast<uint64_t>(k.y) * 19349663ull ^
                         static_cast<uint64_t>(k.z) * 83492791ull;
            return static_cast<size_t>(h);
        }
    };

    Key keyOf(const Eigen::Vector3d &p) const;
    static int64_t landmarkIdOf(const Key &k);
    void collectNeighbours(const Eigen::Vector3d &p, int k,
                           std::vector<const Eigen::Vector3d *> &out) const;

    double mLeaf;
    int mMaxPerVoxel;
    mutable std::mutex mMutex;
    std::unordered_map<Key, Voxel, KeyHash> mVoxels;
    size_t mTotalPoints = 0;
};

}  // namespace ORB_SLAM3

#endif  // LIDAR_MAP_H
