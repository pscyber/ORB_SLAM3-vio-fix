/**
* This file is part of a ROS 2 / ORB-SLAM3 based LiDAR-Visual-Inertial system.
*
* Voxel-hashed LiDAR local map with local plane / line fitting.
*/

#include "LidarMap.h"

#include <algorithm>
#include <cmath>

namespace ORB_SLAM3
{

LidarMap::LidarMap(double leaf, int max_points_per_voxel)
    : mLeaf(leaf > 1e-3 ? leaf : 0.3), mMaxPerVoxel(max_points_per_voxel)
{
}

void LidarMap::clear()
{
    std::lock_guard<std::mutex> lock(mMutex);
    mVoxels.clear();
    mTotalPoints = 0;
}

size_t LidarMap::size() const
{
    std::lock_guard<std::mutex> lock(mMutex);
    return mTotalPoints;
}

size_t LidarMap::voxelCount() const
{
    std::lock_guard<std::mutex> lock(mMutex);
    return mVoxels.size();
}

int64_t LidarMap::landmarkIdOf(const LidarMap::Key &k)
{
    // 21 bits per axis is ±1 km at 0.3 m resolution: enough for one sequence.
    return ((k.x & 0x1FFFFF) << 42) | ((k.y & 0x1FFFFF) << 21) | (k.z & 0x1FFFFF);
}

LidarMap::Key LidarMap::keyOf(const Eigen::Vector3d &p) const
{
    Key k;
    k.x = static_cast<int64_t>(std::floor(p.x() / mLeaf));
    k.y = static_cast<int64_t>(std::floor(p.y() / mLeaf));
    k.z = static_cast<int64_t>(std::floor(p.z() / mLeaf));
    return k;
}

void LidarMap::insert(const std::vector<Eigen::Vector3d> &world_points, int frame_id)
{
    if (world_points.empty()) return;
    std::lock_guard<std::mutex> lock(mMutex);
    for (const Eigen::Vector3d &p : world_points)
    {
        Voxel &v = mVoxels[keyOf(p)];
        v.last_frame = frame_id;
        if (static_cast<int>(v.pts.size()) >= mMaxPerVoxel) continue;
        v.pts.push_back(p);
        ++mTotalPoints;
    }
}

void LidarMap::collectNeighbours(const Eigen::Vector3d &p, int k,
                                 std::vector<const Eigen::Vector3d *> &out) const
{
    out.clear();
    const Key c = keyOf(p);
    // 3x3x3 neighbourhood
    for (int dx = -1; dx <= 1; ++dx)
        for (int dy = -1; dy <= 1; ++dy)
            for (int dz = -1; dz <= 1; ++dz)
            {
                const Key kk{c.x + dx, c.y + dy, c.z + dz};
                auto it = mVoxels.find(kk);
                if (it == mVoxels.end()) continue;
                for (const Eigen::Vector3d &q : it->second.pts) out.push_back(&q);
            }
    if (static_cast<int>(out.size()) > k)
    {
        std::nth_element(out.begin(), out.begin() + k, out.end(),
                         [&p](const Eigen::Vector3d *a, const Eigen::Vector3d *b) {
                             return (*a - p).squaredNorm() < (*b - p).squaredNorm();
                         });
        out.resize(k);
    }
}

bool LidarMap::queryPlane(const Eigen::Vector3d &p, Plane &plane,
                          int k, double planarity_th) const
{
    std::vector<const Eigen::Vector3d *> nb;
    {
        std::lock_guard<std::mutex> lock(mMutex);
        collectNeighbours(p, k, nb);
        if (static_cast<int>(nb.size()) < std::max(k, 4)) return false;

        Eigen::Vector3d mean = Eigen::Vector3d::Zero();
        for (const auto *q : nb) mean += *q;
        mean /= static_cast<double>(nb.size());

        Eigen::Matrix3d cov = Eigen::Matrix3d::Zero();
        for (const auto *q : nb)
        {
            const Eigen::Vector3d d = *q - mean;
            cov += d * d.transpose();
        }
        Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> es(cov);
        if (es.info() != Eigen::Success) return false;
        const Eigen::Vector3d ev = es.eigenvalues();   // ascending
        if (ev(1) <= 1e-12) return false;
        if (ev(0) / ev(1) > planarity_th) return false;   // not flat enough
        plane.normal = es.eigenvectors().col(0).normalized();
        plane.point = mean;
        plane.residual = std::abs(plane.normal.dot(p - mean));
        plane.n_neighbours = static_cast<int>(nb.size());
        // FAST-LIVO2 voxel_map.cpp: init_plane() -> plane_var_, reduced to the
        // scalar that actually gates the residual: the offset uncertainty.
        plane.sigma2 = ev(0) / static_cast<double>(nb.size());
        plane.radius = std::sqrt(std::max(0.0, ev(2)));
        plane.lm_id = landmarkIdOf(keyOf(p));
        return true;
    }
}

bool LidarMap::queryLine(const Eigen::Vector3d &p, Line &line,
                         int k, double linearity_th) const
{
    std::vector<const Eigen::Vector3d *> nb;
    {
        std::lock_guard<std::mutex> lock(mMutex);
        collectNeighbours(p, k, nb);
        if (static_cast<int>(nb.size()) < std::max(k, 4)) return false;

        Eigen::Vector3d mean = Eigen::Vector3d::Zero();
        for (const auto *q : nb) mean += *q;
        mean /= static_cast<double>(nb.size());

        Eigen::Matrix3d cov = Eigen::Matrix3d::Zero();
        for (const auto *q : nb)
        {
            const Eigen::Vector3d d = *q - mean;
            cov += d * d.transpose();
        }
        Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> es(cov);
        if (es.info() != Eigen::Success) return false;
        const Eigen::Vector3d ev = es.eigenvalues();   // ascending
        if (ev(2) <= 1e-12) return false;
        // a line: two eigenvalues small compared with the dominant one
        if (ev(1) / ev(2) > linearity_th) return false;
        line.direction = es.eigenvectors().col(2).normalized();
        line.point = mean;
        const Eigen::Vector3d d = p - mean;
        const Eigen::Vector3d perp = d - line.direction * line.direction.dot(d);
        line.residual = perp.norm();
        line.n_neighbours = static_cast<int>(nb.size());
        line.lm_id = landmarkIdOf(keyOf(p));
        return true;
    }
}

void LidarMap::prune(const Eigen::Vector3d &center, double radius, int current_frame,
                     int max_frame_age)
{
    std::lock_guard<std::mutex> lock(mMutex);
    const double r2 = radius * radius;
    for (auto it = mVoxels.begin(); it != mVoxels.end();)
    {
        const Eigen::Vector3d c((it->first.x + 0.5) * mLeaf,
                                (it->first.y + 0.5) * mLeaf,
                                (it->first.z + 0.5) * mLeaf);
        const bool too_far = (c - center).squaredNorm() > r2;
        const bool too_old = (max_frame_age > 0) && (it->second.last_frame >= 0) &&
                             (current_frame - it->second.last_frame > max_frame_age);
        if (too_far || too_old)
        {
            mTotalPoints -= it->second.pts.size();
            it = mVoxels.erase(it);
        }
        else
        {
            ++it;
        }
    }
}

void LidarMap::exportPointsNear(const Eigen::Vector3d &center, double radius,
                                std::vector<Eigen::Vector3d> &out) const
{
    std::lock_guard<std::mutex> lock(mMutex);
    out.clear();
    const double r2 = radius * radius;
    for (auto it = mVoxels.begin(); it != mVoxels.end(); ++it)
        for (const Eigen::Vector3d &q : it->second.pts)
            if ((q - center).squaredNorm() <= r2) out.push_back(q);
}

bool LidarMap::raycast(const Eigen::Vector3d &origin, const Eigen::Vector3d &direction,
                       double tmax, double step, double radius, double &t_hit) const
{
    std::lock_guard<std::mutex> lock(mMutex);
    std::vector<const Eigen::Vector3d *> nb;
    const Eigen::Vector3d d = direction.normalized();
    for (double t = std::max(0.4, step); t <= tmax; t += step)
    {
        const Eigen::Vector3d p = origin + d * t;
        collectNeighbours(p, 12, nb);
        if (nb.size() < 2) continue;
        std::vector<double> ranges;
        for (const Eigen::Vector3d *q : nb)
        {
            const Eigen::Vector3d v = *q - origin;
            const double along = v.dot(d);
            if (std::fabs(along - t) > 0.25) continue;            // not near this step
            if ((v - d * along).norm() > radius) continue;         // off the ray
            ranges.push_back(along);
        }
        if (ranges.size() < 2) continue;
        std::sort(ranges.begin(), ranges.end());
        t_hit = ranges[ranges.size() / 2];                        // first surface
        return true;
    }
    return false;
}

void LidarMap::transform(const Eigen::Matrix3d &R, const Eigen::Vector3d &t, double s)
{
    std::lock_guard<std::mutex> lock(mMutex);
    std::unordered_map<Key, Voxel, KeyHash> out;
    out.reserve(mVoxels.size());
    size_t total = 0;
    for (typename std::unordered_map<Key, Voxel, KeyHash>::const_iterator it = mVoxels.begin();
         it != mVoxels.end(); ++it)
    {
        for (const Eigen::Vector3d &p : it->second.pts)
        {
            const Eigen::Vector3d q = s * R * p + t;
            Voxel &v = out[keyOf(q)];
            if (static_cast<int>(v.pts.size()) >= mMaxPerVoxel) continue;
            v.pts.push_back(q);
            if (it->second.last_frame > v.last_frame) v.last_frame = it->second.last_frame;
            ++total;
        }
    }
    mVoxels.swap(out);
    mTotalPoints = total;
}

// ---------------------------------------------------------------------------
//  Scan-to-map registration: point-to-plane Gauss-Newton on SE(3)
// ---------------------------------------------------------------------------
LidarMap::AlignResult LidarMap::align(const std::vector<Eigen::Vector3d> &body_points,
                                      const Eigen::Matrix3d &R_init,
                                      const Eigen::Vector3d &t_init,
                                      int max_iters, double huber,
                                      int max_points, int k_nb) const
{
    AlignResult res;
    res.R = R_init;
    res.t = t_init;
    if (body_points.size() < 200) return res;

    // deterministic subsampling (keeps ~max_points points spread over the sweep)
    std::vector<Eigen::Vector3d> samp;
    {
        const size_t stride = std::max<size_t>(1, body_points.size() / std::max(1, max_points));
        samp.reserve(body_points.size() / stride + 1);
        for (size_t i = 0; i < body_points.size(); i += stride) samp.push_back(body_points[i]);
    }
    if (samp.size() < 100) return res;

    std::lock_guard<std::mutex> lock(mMutex);
    for (int it = 0; it < max_iters; ++it)
    {
        Eigen::Matrix<double, 6, 6> H = Eigen::Matrix<double, 6, 6>::Zero();
        Eigen::Matrix<double, 6, 1> b = Eigen::Matrix<double, 6, 1>::Zero();
        int n_corr = 0;
        double ssq = 0.0;
        std::vector<const Eigen::Vector3d *> nb;

        for (const Eigen::Vector3d &pb : samp)
        {
            const Eigen::Vector3d pw = res.R * pb + res.t;
            collectNeighbours(pw, k_nb, nb);
            if (static_cast<int>(nb.size()) < std::max(k_nb, 4)) continue;

            Eigen::Vector3d mean = Eigen::Vector3d::Zero();
            for (const Eigen::Vector3d *q : nb) mean += *q;
            mean /= static_cast<double>(nb.size());
            Eigen::Matrix3d cov = Eigen::Matrix3d::Zero();
            for (const Eigen::Vector3d *q : nb)
            {
                const Eigen::Vector3d d = *q - mean;
                cov += d * d.transpose();
            }
            Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> es(cov);
            if (es.info() != Eigen::Success) continue;
            const Eigen::Vector3d ev = es.eigenvalues();   // ascending
            if (ev(1) <= 1e-12) continue;
            if (ev(0) / ev(1) > 0.12) continue;            // not flat enough
            const Eigen::Vector3d nrm = es.eigenvectors().col(0).normalized();

            const double r = nrm.dot(pw - mean);
            if (!(std::fabs(r) < 0.5)) continue;           // gross outlier gate
            const double ar = std::fabs(r);
            const double w = (ar <= huber) ? 1.0 : (huber / ar);

            Eigen::Matrix<double, 1, 6> J;
            J.head<3>() = pw.cross(nrm).transpose();
            J.tail<3>() = nrm.transpose();
            H += w * J.transpose() * J;
            b += w * J.transpose() * r;
            ssq += r * r;
            ++n_corr;
        }

        res.n_corr = n_corr;
        res.n_iters = it + 1;
        if (n_corr < 40) return res;
        res.rms = std::sqrt(ssq / std::max(1, n_corr));

        H.diagonal().array() += 1e-6;
        {
            Eigen::SelfAdjointEigenSolver<Eigen::Matrix<double, 6, 6> > es6(H);
            if (es6.info() == Eigen::Success)
            {
                res.lambda = es6.eigenvalues();
                const double lmax = res.lambda(5);
                res.cond = (lmax > 1e-12) ? res.lambda(0) / lmax : -1.0;
            }
        }
        res.H = H;
        const Eigen::Matrix<double, 6, 1> xi = H.ldlt().solve(-b);
        if (!xi.allFinite()) return res;

        const Eigen::Vector3d w_rot = xi.head<3>();
        const Eigen::Vector3d v_tr = xi.tail<3>();
        const double th = w_rot.norm();
        Eigen::Matrix3d dR = Eigen::Matrix3d::Identity();
        if (th > 1e-12) dR = Eigen::AngleAxisd(th, w_rot / th).toRotationMatrix();
        res.t = dR * res.t + v_tr;     // T <- Exp(xi) * T
        res.R = dR * res.R;
        if (th < 1e-5 && v_tr.norm() < 1e-4) break;
    }
    res.ok = (res.n_corr >= 60) && (res.rms < 0.06);
    return res;
}

}  // namespace ORB_SLAM3
