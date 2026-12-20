/**
* This file is part of a ROS 2 / ORB-SLAM3 based LiDAR-Visual-Inertial system.
*
* FAST-LIO1 style feature extraction (surf / corner) for multi-line LiDAR
* clouds such as the Livox Avia in the FAST-LIVO2 dataset.
*
* The extraction follows the original FAST-LIO habit of working line by line:
*  - points are grouped by their scan-line id (Livox `line` field),
*  - a curvature is computed from the neighbours along the same line,
*  - points are sorted by curvature: low -> surf, high -> corner,
*  - features are spread over angular sectors and capped per line so that the
*    constraint set stays bounded and evenly distributed.
*/

#ifndef LIDAR_FEATURE_H
#define LIDAR_FEATURE_H

#include <Eigen/Eigen>
#include <vector>

namespace ORB_SLAM3
{

enum LidarFeatureType : int
{
    LIDAR_SURF = 0,     // lies on a locally planar patch  -> point-to-plane
    LIDAR_CORNER = 1    // lies on a locally linear edge   -> point-to-line
};

struct LidarFeature
{
    Eigen::Vector3f p;          // in the LiDAR (or body) frame it was given in
    int line = 0;
    int type = LIDAR_SURF;
    float curvature = 0.f;
};

class LidarFeatureExtractor
{
public:
    struct Options
    {
        float blind_sqr = 0.36f;      // ignore returns closer than 0.6 m
        float max_range_sqr = 900.f;  // ignore returns beyond 30 m
        int curvature_window = 5;     // neighbours per side used for curvature
        float surf_curvature = 0.02f; // below this -> surf candidate
        float corner_curvature = 0.06f;  // above this -> corner candidate
        int surf_per_line = 120;      // max surf features per scan line
        int corner_per_line = 40;     // max corner features per scan line
        int sectors = 6;              // angular sectors per line
        int surf_per_sector = 24;
        int corner_per_sector = 8;
    };

    /// @param pts      points in the frame of the cloud (time-ordered)
    /// @param lines    scan line id per point (same size as pts)
    /// @param n_lines  number of scan lines (Livox Avia: 6)
    static void extract(const std::vector<Eigen::Vector3f> &pts,
                        const std::vector<int> &lines,
                        int n_lines,
                        std::vector<LidarFeature> &out,
                        const Options &opt);
};

}  // namespace ORB_SLAM3

#endif  // LIDAR_FEATURE_H
