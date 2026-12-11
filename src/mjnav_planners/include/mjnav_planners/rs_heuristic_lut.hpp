#pragma once

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

#include "mjnav_core/pnc_types.hpp"
#include "mjnav_planners/dubins_rs_curve.hpp"

namespace mjnav_planners
{

    struct RsLutConfig
    {
        double max_range_unit{20.0};     // ux in [-max, +max], uy in [0, +max]
        double xy_step_unit{0.2};        // 无量纲空间步长
        int num_theta_bins{72};          // [0, 2*pi) 航向分桶数
        bool allow_reverse{true};        // true: Reeds-Shepp 48词, false: Dubins 6词
        CurveCostWeights unit_weights{}; // R=1 下的无量纲惩罚权重
    };

    class RsHeuristicLut
    {
    public:
        RsHeuristicLut() = default;

        void build(const RsLutConfig &cfg = {});

        inline bool ready() const noexcept { return !table_.empty(); }
        inline const RsLutConfig &config() const noexcept { return cfg_; }
        inline std::size_t numEntries() const noexcept { return table_.size(); }

     
        inline double queryUnit(double ux, double uy, double phi_rad) const noexcept
        {
            
            if (!ready() || std::abs(ux) > cfg_.max_range_unit || std::abs(uy) > cfg_.max_range_unit)
                return std::hypot(ux, uy);

            if (uy < 0)
            {
                uy = -uy;
                phi_rad = -phi_rad;
            }

            auto mod2pi = [](double th) noexcept
            {
                constexpr double kTwoPi = 2.0 * M_PI;
                double r = std::fmod(th, kTwoPi);
                if (r < 0.0)
                {
                    r += kTwoPi;
                }
                return (r >= kTwoPi) ? 0.0 : r;
            };
            phi_rad = mod2pi(phi_rad);

            const double fx = (ux + cfg_.max_range_unit) * inv_xy_step_;
            const int ix0 = std::clamp(static_cast<int>(fx), 0, nx_ - 1);
            const int ix1 = (ix0 < nx_ - 1) ? (ix0 + 1) : ix0;
            const double tx = (ix0 < nx_ - 1) ? (fx - static_cast<double>(ix0)) : 0.0;

            const double fy = uy * inv_xy_step_;
            const int iy0 = std::clamp(static_cast<int>(fy), 0, ny_ - 1);
            const int iy1 = (iy0 < ny_ - 1) ? (iy0 + 1) : iy0;
            const double ty = (iy0 < ny_ - 1) ? (fy - static_cast<double>(iy0)) : 0.0;

            const double fphi = phi_rad * inv_phi_step_;
            const int ip0 = static_cast<int>(fphi);
            const int ip1 = (ip0 + 1 >= nphi_) ? 0 : (ip0 + 1);
            const double tp = fphi - static_cast<double>(ip0);
            // 三线性插值
            auto lerp = [](double a, double b, double t) noexcept
            { return a + t * (b - a); };

            double c00 = lerp(table_[flatIndex(ix0, iy0, ip0)], table_[flatIndex(ix0, iy0, ip1)], tp);
            double c01 = lerp(table_[flatIndex(ix0, iy1, ip0)], table_[flatIndex(ix0, iy1, ip1)], tp);
            double c10 = lerp(table_[flatIndex(ix1, iy0, ip0)], table_[flatIndex(ix1, iy0, ip1)], tp);
            double c11 = lerp(table_[flatIndex(ix1, iy1, ip0)], table_[flatIndex(ix1, iy1, ip1)], tp);

            double c0 = lerp(c00, c01, ty);
            double c1 = lerp(c10, c11, ty);
            return lerp(c0, c1, tx);
        }

      
        inline double query(const mjnav_core::Pose2D &start,
                            const mjnav_core::Pose2D &goal,
                            double radi) const noexcept
        {

            if (!(radi > 0.0) || !std::isfinite(radi))
                return 0.0;

            auto mod2pi = [](double th) noexcept
            {
                constexpr double kTwoPi = 2.0 * M_PI;
                double r = std::fmod(th, kTwoPi);
                if (r < 0.0)
                {
                    r += kTwoPi;
                }
                return (r >= kTwoPi) ? 0.0 : r;
            };

            const auto [x_s, y_s, th_s] = start;
            const auto [x_e, y_e, th_e] = goal;

            const double delta_x = (x_e - x_s) / radi;
            const double delta_y = (y_e - y_s) / radi;
            const double cos_th = std::cos(th_s);
            const double sin_th = std::sin(th_s);
            const double ux = delta_x * cos_th + delta_y * sin_th;
            const double uy = -delta_x * sin_th + delta_y * cos_th;
            const double phi = mod2pi(th_e - th_s);

            return queryUnit(ux, uy, phi) * radi;;
        }

    private:
        inline std::size_t flatIndex(int ix, int iy, int iphi) const noexcept
        {
            return (static_cast<std::size_t>(ix) * static_cast<std::size_t>(ny_) +
                    static_cast<std::size_t>(iy)) *
                       static_cast<std::size_t>(nphi_) +
                   static_cast<std::size_t>(iphi);
        }

        RsLutConfig cfg_{};
        int nx_{0};                // 2 * half_bins_ + 1
        int ny_{0};                // half_bins_ + 1
        int nphi_{0};              // cfg_.num_theta_bins
        int half_bins_{0};         // std::lround(max_range_unit / xy_step_unit)
        double inv_xy_step_{0.0};  // 1.0 / xy_step_unit（热路径用乘法替代除法）
        double inv_phi_step_{0.0}; // nphi_ / (2 * M_PI)
        std::vector<float> table_;
    };

} // namespace mjnav_planners