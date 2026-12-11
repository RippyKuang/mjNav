#include <mjnav_planners/rs_heuristic_lut.hpp>

namespace mjnav_planners
{
    void RsHeuristicLut::build(const RsLutConfig &cfg, unsigned int num_threads)
    {
        cfg_ = cfg;
        half_bins_ = std::max(1, static_cast<int>(std::lround(cfg.max_range_unit / cfg.xy_step_unit)));
        cfg_.max_range_unit = half_bins_ * cfg.xy_step_unit;
        nx_ = 2 * half_bins_ + 1;
        ny_ = half_bins_ + 1;
        nphi_ = cfg.num_theta_bins;

        inv_xy_step_ = 1.0 / cfg_.xy_step_unit;
        inv_phi_step_ = static_cast<double>(nphi_) / (2.0 * M_PI);
        table_.resize(static_cast<std::size_t>(nx_) * ny_ * nphi_);

        auto solve = solveDubins;
        if (cfg.allow_reverse)
            solve = solveReedsShepp;
        const double phi_step = (2.0 * M_PI) / nphi_;
        const mjnav_core::Pose2D origin{0.0, 0.0, 0.0};
        for (int ix = 0; ix < nx_; ix++)
        {
            for (int iy = 0; iy < ny_; iy++)
            {
                for (int iphi = 0; iphi < nphi_; iphi++)
                {
                    double u_x = (ix - half_bins_) * cfg_.xy_step_unit;
                    double u_y = iy * cfg_.xy_step_unit;
                    double phi = iphi * phi_step;

                    CurvePath path = solve(origin, {u_x, u_y, phi}, 1.0, cfg_.unit_weights);
                    table_[flatIndex(ix, iy, iphi)] = static_cast<float>(path.cost);
                }
            }
        }
    }
}
