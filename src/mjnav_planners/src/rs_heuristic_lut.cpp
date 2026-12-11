#include <mjnav_planners/rs_heuristic_lut.hpp>

#include <algorithm>
#include <cmath>
#include <thread>
#include <vector>

namespace mjnav_planners
{
    void RsHeuristicLut::build(const RsLutConfig &cfg)
    {
        if (!(cfg.max_range_unit > 0.0) || !(cfg.xy_step_unit > 0.0) || cfg.num_theta_bins < 4 ||
            !std::isfinite(cfg.max_range_unit) || !std::isfinite(cfg.xy_step_unit))
        {
            table_.clear();
            nx_ = 0;
            ny_ = 0;
            nphi_ = 0;
            half_bins_ = 0;
            return;
        }

        cfg_ = cfg;
        half_bins_ =
            std::max(1, static_cast<int>(std::lround(cfg.max_range_unit / cfg.xy_step_unit)));
        cfg_.max_range_unit = static_cast<double>(half_bins_) * cfg.xy_step_unit;
        nx_ = 2 * half_bins_ + 1;
        ny_ = half_bins_ + 1;
        nphi_ = cfg.num_theta_bins;

        inv_xy_step_ = 1.0 / cfg_.xy_step_unit;
        inv_phi_step_ = static_cast<double>(nphi_) / (2.0 * M_PI);
        table_.resize(static_cast<std::size_t>(nx_) * static_cast<std::size_t>(ny_) *
                      static_cast<std::size_t>(nphi_));

        const auto solve = cfg_.allow_reverse ? solveReedsShepp : solveDubins;
        const double phi_step = (2.0 * M_PI) / static_cast<double>(nphi_);
        const mjnav_core::Pose2D origin{0.0, 0.0, 0.0};

        // 按外层 ix 轴切片：不同线程写入完全不相交的连续内存段，全程零锁竞争
        auto buildSlice = [&](int ix_begin, int ix_end) noexcept
        {
            for (int ix = ix_begin; ix < ix_end; ++ix)
            {
                const double u_x = static_cast<double>(ix - half_bins_) * cfg_.xy_step_unit;
                for (int iy = 0; iy < ny_; ++iy)
                {
                    const double u_y = static_cast<double>(iy) * cfg_.xy_step_unit;
                    const std::size_t base_idx = flatIndex(ix, iy, 0);
                    for (int iphi = 0; iphi < nphi_; ++iphi)
                    {
                        const double phi = static_cast<double>(iphi) * phi_step;
                        const CurvePath path =
                            solve(origin, {u_x, u_y, phi}, 1.0, cfg_.unit_weights);
                        table_[base_idx + static_cast<std::size_t>(iphi)] =
                            static_cast<float>(path.cost);
                    }
                }
            }
        };

        const unsigned int hw_threads = std::max(1u, std::thread::hardware_concurrency());
        const int num_threads =
            std::min(nx_, static_cast<int>(hw_threads));

        std::vector<std::thread> workers;
        workers.reserve(static_cast<std::size_t>(num_threads - 1));

        // 派生 num_threads - 1 个工作线程，主线程亲自跑最后一块，省去 1 次线程创建开销
        for (int t = 0; t < num_threads - 1; ++t)
        {
            const int ix_begin =
                static_cast<int>((static_cast<std::size_t>(t) * static_cast<std::size_t>(nx_)) /
                                 static_cast<std::size_t>(num_threads));
            const int ix_end =
                static_cast<int>((static_cast<std::size_t>(t + 1) * static_cast<std::size_t>(nx_)) /
                                 static_cast<std::size_t>(num_threads));
            workers.emplace_back(buildSlice, ix_begin, ix_end);
        }

        const int main_begin = static_cast<int>(
            (static_cast<std::size_t>(num_threads - 1) * static_cast<std::size_t>(nx_)) /
            static_cast<std::size_t>(num_threads));
        buildSlice(main_begin, nx_);

        for (std::thread &th : workers)
        {
            th.join();
        }
    }
} // namespace mjnav_planners