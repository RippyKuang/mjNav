#pragma once

#include <array>
#include <cstdint>
#include <limits>
#include <type_traits>

#include "mjnav_core/pnc_types.hpp"

namespace mjnav_planners
{

    enum class CurveSegType : uint8_t
    {
        kNone = 0,
        kLeft = 1,     // kappa = +1 / R_min
        kStraight = 2, // kappa = 0
        kRight = 3     // kappa = -1 / R_min
    };

    struct CurveCostWeights
    {
        double reverse_penalty{1.0};     // >= 1.0, multiplier on reverse arc length
        double gear_switch_penalty{0.0}; // >= 0.0, fixed penalty per cusp (in meters)
        double steer_penalty{1.0};       // >= 1.0, multiplier on turning segments (L/R)
    };

    // Fixed-capacity 5-segment stack value type (zero heap allocation, trivially copyable)
    struct CurvePath
    {
        static constexpr std::size_t kMaxSegs = 5;
        static constexpr double kEpsLen = 1e-9;

        std::array<CurveSegType, kMaxSegs> types{
            CurveSegType::kNone, CurveSegType::kNone, CurveSegType::kNone,
            CurveSegType::kNone, CurveSegType::kNone};
        // Signed dimensionless lengths: l_i = s_i / turning_radius_m (+: forward, -: reverse)
        std::array<double, kMaxSegs> lengths_unit{0.0, 0.0, 0.0, 0.0, 0.0};

        double turning_radius_m{1.0};
        double total_length_m{std::numeric_limits<double>::infinity()}; // Pure geometric length
        double cost{std::numeric_limits<double>::infinity()};           // Penalty-weighted cost
        uint8_t num_segs{0};
        uint8_t num_cusps{0};

        inline bool valid() const noexcept
        {
            return num_segs > 0 && std::isfinite(cost);
        }
    };

    static_assert(std::is_trivially_copyable_v<CurvePath>,
                  "CurvePath must remain trivially copyable with zero heap ownership.");

    // Step 1 任务：构造过滤掉 |l_i| < kEpsLen 幽灵微段的规范化 CurvePath，并算出 total_length_m / num_cusps / cost
    CurvePath makeCurvePath(const std::array<CurveSegType, 5> &raw_types,
                            const std::array<double, 5> &raw_lengths_unit,
                            double turning_radius_m,
                            const CurveCostWeights &weights = {}) noexcept;

    // Step 2 任务：单步圆弧/直线解析积分 + 整条路径任意弧长 s_m in [0, total_length_m] 精确求值
    mjnav_core::Pose2D advanceSegment(const mjnav_core::Pose2D &pose,
                                      CurveSegType type,
                                      double signed_len_unit,
                                      double turning_radius_m) noexcept;

    mjnav_core::TrajectoryPoint evaluateCurveAt(const mjnav_core::Pose2D &start,
                                                const CurvePath &path,
                                                double arc_s_m) noexcept;

    // Step 2/4 任务：离散采样进复用的 out_traj（注意在换向尖点处必须精确落点！）
    void sampleCurveTrajectory(const mjnav_core::Pose2D &start,
                               const CurvePath &path,
                               double step_m,
                               mjnav_core::Trajectory &out_traj);

    // Step 3 任务：Dubins (6 族) 与 Reeds-Shepp (48 族对称约简) 最优求解器
    CurvePath solveDubins(const mjnav_core::Pose2D &start,
                          const mjnav_core::Pose2D &goal,
                          double turning_radius_m,
                          const CurveCostWeights &weights = {}) noexcept;

    CurvePath solveReedsShepp(const mjnav_core::Pose2D &start,
                              const mjnav_core::Pose2D &goal,
                              double turning_radius_m,
                              const CurveCostWeights &weights = {}) noexcept;

} // namespace mjnav_planners