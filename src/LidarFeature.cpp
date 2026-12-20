/**
* This file is part of a ROS 2 / ORB-SLAM3 based LiDAR-Visual-Inertial system.
*
* FAST-LIO1 style feature extraction: line-wise curvature, spread over angular
* sectors, capped per line.
*/

#include "LidarFeature.h"

#include <algorithm>
#include <cmath>
#include <numeric>

namespace ORB_SLAM3
{

namespace
{

struct Cand
{
    size_t idx;
    float curv;
    float yaw;
    Eigen::Vector3f p;
};

bool byCurvAsc(const Cand &a, const Cand &b) { return a.curv < b.curv; }
bool byCurvDesc(const Cand &a, const Cand &b) { return a.curv > b.curv; }

}  // namespace

void LidarFeatureExtractor::extract(const std::vector<Eigen::Vector3f> &pts,
                                    const std::vector<int> &lines,
                                    int n_lines,
                                    std::vector<LidarFeature> &out,
                                    const Options &opt)
{
    out.clear();
    if (pts.empty() || pts.size() != lines.size()) return;
    if (n_lines <= 0) n_lines = 1;

    std::vector<std::vector<size_t>> per_line(n_lines);
    for (size_t i = 0; i < pts.size(); ++i)
    {
        int l = lines[i];
        if (l < 0 || l >= n_lines) continue;
        const float r2 = pts[i].squaredNorm();
        if (r2 < opt.blind_sqr || r2 > opt.max_range_sqr) continue;
        per_line[l].push_back(i);
    }

    const int win = std::max(1, opt.curvature_window);
    std::vector<Cand> surf_cands, corner_cands;

    for (int l = 0; l < n_lines; ++l)
    {
        const std::vector<size_t> &v = per_line[l];
        if (v.size() < static_cast<size_t>(2 * win + 1)) continue;

        // ---- line-wise curvature (FAST-LIO1 / LOAM style) ----
        std::vector<Cand> line_surf, line_corner;
        for (size_t k = win; k + win < v.size(); ++k)
        {
            const Eigen::Vector3f &pi = pts[v[k]];
            const float range = pi.norm();
            if (range < 1e-3f) continue;

            Eigen::Vector3f diff_sum = Eigen::Vector3f::Zero();
            for (int j = -win; j <= win; ++j)
            {
                if (j == 0) continue;
                diff_sum += (pts[v[k + j]] - pi);
            }
            // normalised "roughness": large on edges, small on planes
            const float curv = diff_sum.norm() / (2.f * win * range);

            Cand c;
            c.idx = v[k];
            c.curv = curv;
            c.p = pi;
            c.yaw = std::atan2(pi.y(), pi.x());   // for sector spreading
            if (curv <= opt.surf_curvature) line_surf.push_back(c);
            else if (curv >= opt.corner_curvature) line_corner.push_back(c);
        }

        // ---- spread over sectors, keep the most representative ones ----
        auto pick = [&](std::vector<Cand> cands, bool ascending, int per_sector,
                        int per_line_cap, std::vector<Cand> &dst) {
            if (cands.empty()) return;
            std::sort(cands.begin(), cands.end(), ascending ? byCurvAsc : byCurvDesc);
            const int sectors = std::max(1, opt.sectors);
            std::vector<int> taken(sectors, 0);
            int line_taken = 0;
            for (const Cand &c : cands)
            {
                if (line_taken >= per_line_cap) break;
                const float norm_yaw = (c.yaw + static_cast<float>(M_PI)) /
                                       (2.f * static_cast<float>(M_PI));
                int s = static_cast<int>(norm_yaw * sectors);
                s = std::min(std::max(s, 0), sectors - 1);
                if (taken[s] >= per_sector) continue;
                ++taken[s];
                ++line_taken;
                dst.push_back(c);
            }
        };

        std::vector<Cand> s_sel, c_sel;
        pick(line_surf, true, opt.surf_per_sector, opt.surf_per_line, s_sel);
        pick(line_corner, false, opt.corner_per_sector, opt.corner_per_line, c_sel);
        surf_cands.insert(surf_cands.end(), s_sel.begin(), s_sel.end());
        corner_cands.insert(corner_cands.end(), c_sel.begin(), c_sel.end());
    }

    out.reserve(surf_cands.size() + corner_cands.size());
    for (const Cand &c : surf_cands)
    {
        LidarFeature f;
        f.p = c.p;
        f.curvature = c.curv;
        f.type = LIDAR_SURF;
        out.push_back(f);
    }
    for (const Cand &c : corner_cands)
    {
        LidarFeature f;
        f.p = c.p;
        f.curvature = c.curv;
        f.type = LIDAR_CORNER;
        out.push_back(f);
    }
}

}  // namespace ORB_SLAM3
