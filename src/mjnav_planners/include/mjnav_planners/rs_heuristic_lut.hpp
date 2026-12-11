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
        double max_range_unit{20.0};        // ux in [-max, +max], uy in [0, +max]
        double xy_step_unit{0.2};           // 无量纲空间步长
        int num_theta_bins{72};             // [0, 2*pi) 航向分桶数
        bool allow_reverse{true};           // true: Reeds-Shepp 48词, false: Dubins 6词
        CurveCostWeights unit_weights{};    // R=1 下的无量纲惩罚权重
    };

    class RsHeuristicLut
    {
    public:
        RsHeuristicLut() = default;

        // 离线构建 3D 查找表（num_threads = 0 表示自动使用 std::thread::hardware_concurrency()）
        void build(const RsLutConfig &cfg = {}, unsigned int num_threads = 0);

        // 二进制缓存落盘与秒级加载（需校验 Magic Number、版本号及完整 RsLutConfig 一致性）
        bool saveToFile(const std::string &file_path) const;
        bool loadFromFile(const std::string &file_path);

        inline bool ready() const noexcept { return !table_.empty(); }
        inline const RsLutConfig &config() const noexcept { return cfg_; }
        inline std::size_t numEntries() const noexcept { return table_.size(); }

        // 热路径 1：输入局部单位系坐标 (ux, uy, phi_rad)，返回无量纲启发代价 (< 50 ns)
        inline double queryUnit(double ux, double uy, double phi_rad) const noexcept
        {
            // TODO(Step 4.1):
            // 1. 若 !ready() 或包围盒越界 (std::abs(ux) > cfg_.max_range_unit || std::abs(uy) > cfg_.max_range_unit)，
            //    直接返回严格可采纳的欧氏距离下界 std::hypot(ux, uy)。
            // 2. 利用 Reflect 对称性处理下半平面：若 uy < 0，翻转 uy = -uy, phi_rad = -phi_rad；
            //    并将 phi 归一化到 [0, 2*pi)。
            // 3. 计算浮点网格坐标 fx, fy, fphi，拆分整数下标 (ix0, iy0, ip0) 与插值权重 (tx, ty, tp) in [0, 1]：
            //    - 注意 ix0 == nx_ - 1 时 ix1 = ix0, tx = 0（iy 同理，防止右边界越界！）
            //    - 注意航向角是圆周周期轴：ip1 = (ip0 + 1 == nphi_) ? 0 : (ip0 + 1)！
            // 4. 读取 8 个角点 float 值做三线性插值并返回 double。
            (void)ux;
            (void)uy;
            (void)phi_rad;
            return 0.0;
        }

        // 热路径 2：输入真实世界位姿与最小转弯半径 R_min，返回物理启发代价 (单位: m)
        inline double query(const mjnav_core::Pose2D &start,
                            const mjnav_core::Pose2D &goal,
                            double turning_radius_m) const noexcept
        {
            // TODO(Step 4.2):
            // 校验 turning_radius_m > 0，将 (start, goal) 变换到局部无量纲坐标 (ux, uy, phi)，
            // 调用 queryUnit(ux, uy, phi) * turning_radius_m。
            (void)start;
            (void)goal;
            (void)turning_radius_m;
            return 0.0;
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
        int nx_{0};               // 2 * half_bins_ + 1
        int ny_{0};               // half_bins_ + 1
        int nphi_{0};             // cfg_.num_theta_bins
        int half_bins_{0};        // std::lround(max_range_unit / xy_step_unit)
        double inv_xy_step_{0.0}; // 1.0 / xy_step_unit（热路径用乘法替代除法）
        double inv_phi_step_{0.0}; // nphi_ / (2 * M_PI)
        std::vector<float> table_;
    };

} // namespace mjnav_planners