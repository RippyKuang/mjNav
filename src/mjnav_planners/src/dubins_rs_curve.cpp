#include <mjnav_planners/dubins_rs_curve.hpp>
#include <cmath>
#include <algorithm>
#include <utility>

namespace mjnav_planners
{

    namespace
    {
        double mod2pi(double th) noexcept
        {
            double r = std::fmod(th, 2 * M_PI);

            return (r < 0.0) ? (r + 2 * M_PI) : r;
        }

        void polar(double x, double y, double &r, double &th)
        {
            r = std::hypot(x, y);
            th = std::atan2(y, x);
        }

        mjnav_core::Pose2D uniform(const mjnav_core::Pose2D &start, const mjnav_core::Pose2D &end, const double radi)
        {
            auto [x_s, y_s, th_s] = start;
            auto [x_e, y_e, th_e] = end;

            const double delta_x = (x_e - x_s) / radi;
            const double delta_y = (y_e - y_s) / radi;
            const double cos_th = std::cos(th_s);
            const double sin_th = std::sin(th_s);
            return {delta_x * cos_th + delta_y * sin_th, -delta_x * sin_th + delta_y * cos_th, mod2pi(th_e - th_s)};
        }

        auto dubinsLSL(const mjnav_core::Pose2D uni_target)
        {
            auto [x, y, phi] = uni_target;
            double u, theta;
            polar(x - std::sin(phi), y - 1 + std::cos(phi), u, theta);
            struct
            {
                double t = 0.0;
                double u = 0.0;
                double v = 0.0;
                bool success = true;
            } result{mod2pi(theta), u, mod2pi(phi - theta)};

            return result;
        }

        auto dubinsLSR(const mjnav_core::Pose2D uni_target)
        {
            auto [x, y, phi] = uni_target;
            double rho, theta;

            struct
            {
                double t = 0.0;
                double u = 0.0;
                double v = 0.0;
                bool success = true;
            } result;

            polar(x + std::sin(phi), y - 1 - std::cos(phi), rho, theta);
            if (rho < 2)
            {
                result.success = false;
                return result;
            }

            result.u = std::sqrt(std::max(0.0, rho * rho - 4));
            result.t = mod2pi(theta + std::atan2(2.0, result.u));
            result.v = mod2pi(result.t - phi);

            return result;
        }

        auto dubinsLRL(const mjnav_core::Pose2D uni_target)
        {
            auto [x, y, phi] = uni_target;
            double rho, theta;

            struct
            {
                double t = 0.0;
                double u = 0.0;
                double v = 0.0;
                bool success = true;
            } result;

            polar(x - std::sin(phi), y - 1 + std::cos(phi), rho, theta);
            if (rho > 4)
            {
                result.success = false;
                return result;
            }

            result.u = 2.0 * M_PI - 2.0 * std::asin(std::clamp(rho / 4.0, 0.0, 1.0));
            result.t = mod2pi(theta + result.u / 2);
            result.v = mod2pi(phi - result.t + result.u);

            return result;
        }

        constexpr CurveSegType flipSeg(CurveSegType s) noexcept
        {
            return (s == CurveSegType::kLeft) ? CurveSegType::kRight : (s == CurveSegType::kRight) ? CurveSegType::kLeft
                                                                                                   : CurveSegType::kStraight;
        }

        template <auto Solver, CurveSegType S1, CurveSegType S2, CurveSegType S3>
        struct DubinsWord
        {
            template <bool Reflected, typename Callback>
            static void trySolve(const mjnav_core::Pose2D &uni_target, Callback &&on_valid)
            {
                const auto [t, u, v, ok] = [&]
                {
                    if constexpr (Reflected)
                    {
                        const auto [x, y, phi] = uni_target;
                        return Solver(mjnav_core::Pose2D{x, -y, mod2pi(-phi)});
                    }
                    else
                    {
                        return Solver(uni_target);
                    }
                }();

                if (!ok)
                    return;

                constexpr std::array<CurveSegType, 3> types = Reflected
                                                                  ? std::array{flipSeg(S1), flipSeg(S2), flipSeg(S3)}
                                                                  : std::array{S1, S2, S3};

                on_valid(types, std::array{t, u, v});
            }
        };

        template <typename... Words, typename Callback>
        void runWithReflect(const mjnav_core::Pose2D &uni_target, Callback &&on_valid)
        {
            ((Words::template trySolve<false>(uni_target, on_valid),
              Words::template trySolve<true>(uni_target, on_valid)),
             ...);
        }

    }

    CurvePath makeCurvePath(const std::array<CurveSegType, 5> &raw_types,
                            const std::array<double, 5> &raw_lengths_unit,
                            double turning_radius_m,
                            const CurveCostWeights &weights) noexcept
    {
        CurvePath path;
        path.turning_radius_m = turning_radius_m;
        path.total_length_m = 0;
        path.cost = 0;

        double last_length = 0;
        uint8_t curr_seg = 0;
        for (std::size_t i = 0; i < CurvePath::kMaxSegs; i++)
        {
            if (raw_types[i] == CurveSegType::kNone)
                continue;

            const CurveSegType type = raw_types[i];
            const double raw_len_unit = raw_lengths_unit[i];
            const double abs_len_unit = std::abs(raw_lengths_unit[i]);

            if (abs_len_unit > CurvePath::kEpsLen)
            {
                path.types[curr_seg] = type;
                path.lengths_unit[curr_seg] = raw_len_unit;
                if (curr_seg > 0 && std::signbit(raw_len_unit) != std::signbit(last_length))
                    path.num_cusps++;

                path.total_length_m += abs_len_unit;

                double weight_reverse = raw_len_unit < 0 ? weights.reverse_penalty : 1;
                double weight_steer = (type != CurveSegType::kStraight) ? weights.steer_penalty : 1.0;

                path.cost += weight_reverse * weight_steer * abs_len_unit;
                last_length = raw_len_unit;
                curr_seg++;
            }
        }

        path.num_segs = curr_seg;

        if (path.num_segs == 0)
        {
            path.types[0] = CurveSegType::kStraight;
            path.num_segs = 1;

            return path;
        }
        path.total_length_m *= turning_radius_m;
        path.cost = path.cost * turning_radius_m + path.num_cusps * weights.gear_switch_penalty;

        return path;
    }

    mjnav_core::Pose2D advanceSegment(const mjnav_core::Pose2D &pose,
                                      CurveSegType type,
                                      double signed_len_unit,
                                      double turning_radius_m) noexcept

    {
        const double x0 = pose.x;
        const double y0 = pose.y;

        const auto sc = [](double theta)
        {
            return std::make_pair(std::sin(theta), std::cos(theta));
        };

        const double theta = pose.theta;
        double theta_;
        const auto [s_theta, c_theta] = sc(theta);

        switch (type)
        {
        case CurveSegType::kStraight:
        {
            double step = signed_len_unit * turning_radius_m;
            return mjnav_core::Pose2D{x0 + step * c_theta, y0 + step * s_theta, std::atan2(s_theta, c_theta)};
        }
        case CurveSegType::kLeft:
        {
            theta_ = theta + signed_len_unit;
            const auto [s_, c_] = sc(theta_);
            return mjnav_core::Pose2D{x0 + turning_radius_m * (s_ - s_theta), y0 - turning_radius_m * (c_ - c_theta), std::atan2(s_, c_)};
        }
        case CurveSegType::kRight:
        {
            theta_ = theta - signed_len_unit;
            const auto [_s, _c] = sc(theta_);
            return mjnav_core::Pose2D{x0 - turning_radius_m * (_s - s_theta), y0 + turning_radius_m * (_c - c_theta), std::atan2(_s, _c)};
        }
        default:
            return pose;
        }
    }

    mjnav_core::TrajectoryPoint evaluateCurveAt(const mjnav_core::Pose2D &start,
                                                const CurvePath &path,
                                                double arc_s_m) noexcept
    {
        double s = std::clamp(arc_s_m, 0.0, path.total_length_m);
        mjnav_core::Pose2D curr_pos = start;
        mjnav_core::Pose2D end_pose = {};
        mjnav_core::TrajectoryPoint pt;
        double rem_m = s;

        const double r = path.turning_radius_m;
        for (int i = 0; i < path.num_segs; i++)
        {
            const CurveSegType type = path.types[i];
            const double l_i = path.lengths_unit[i];
            const double curr_len = std::abs(l_i) * r;

            if (rem_m > curr_len && i < path.num_segs - 1)
            {
                curr_pos = advanceSegment(curr_pos, type, l_i, r);
                rem_m -= curr_len;
            }
            else
            {
                double part_l = std::copysign(rem_m / r, l_i);
                end_pose = advanceSegment(curr_pos, type, part_l, r);
                pt.x = end_pose.x;
                pt.y = end_pose.y;
                pt.theta = end_pose.theta;
                pt.s = s;
                pt.direction = (l_i > 0 || std::abs(l_i) < path.kEpsLen) ? 1 : -1;
                switch (type)
                {
                case CurveSegType::kLeft:
                    pt.kappa = +1.0 / r;
                    break;
                case CurveSegType::kRight:
                    pt.kappa = -1.0 / r;
                    break;
                default:
                    break;
                }

                return pt;
            }
        }

        return pt;
    }

    void sampleCurveTrajectory(const mjnav_core::Pose2D &start,
                               const CurvePath &path,
                               double step_m,
                               mjnav_core::Trajectory &out_traj)
    {
        out_traj.clear();
        if (!path.valid() || step_m <= 0)
            return;
        out_traj.total_length = path.total_length_m;
        out_traj.points.emplace_back(evaluateCurveAt(start, path, 0.0));
        if (path.total_length_m < CurvePath::kEpsLen)
            return;
        mjnav_core::Pose2D seg_pose = start;
        double seg_s0 = 0.0;
        const double r = path.turning_radius_m;
        for (int i = 0; i < path.num_segs; i++)
        {

            const CurveSegType type = path.types[i];
            const double l_i = path.lengths_unit[i];
            const double curr_len = std::abs(l_i) * r;

            int N = std::max(1, static_cast<int>(std::ceil(curr_len / step_m)));
            for (int j = 1; j < N + 1; j++)
            {
                double alpha = static_cast<double>(j) / N;
                const auto p = advanceSegment(seg_pose, type, alpha * l_i, r);
                mjnav_core::TrajectoryPoint pt;

                pt.x = p.x;
                pt.y = p.y;
                pt.theta = p.theta;
                pt.s = seg_s0 + alpha * curr_len;

                pt.direction = (l_i > 0 || std::abs(l_i) < path.kEpsLen) ? 1 : -1;
                switch (type)
                {
                case CurveSegType::kLeft:
                    pt.kappa = +1.0 / r;
                    break;
                case CurveSegType::kRight:
                    pt.kappa = -1.0 / r;
                    break;
                default:
                    break;
                }
                out_traj.points.push_back(pt);
            }

            seg_pose = advanceSegment(seg_pose, type, l_i, r);
            seg_s0 += curr_len;
        }
    }

    CurvePath solveDubins(const mjnav_core::Pose2D &start,
                          const mjnav_core::Pose2D &goal,
                          double turning_radius_m,
                          const CurveCostWeights &weights = {}) noexcept
    {
        if (turning_radius_m <= 0.0)
            return CurvePath{};
        const auto uni_target = uniform(start, goal, turning_radius_m);

        using W_LSL = DubinsWord<&dubinsLSL, CurveSegType::kLeft, CurveSegType::kStraight, CurveSegType::kLeft>;
        using W_LSR = DubinsWord<&dubinsLSR, CurveSegType::kLeft, CurveSegType::kStraight, CurveSegType::kRight>;
        using W_LRL = DubinsWord<&dubinsLRL, CurveSegType::kLeft, CurveSegType::kRight, CurveSegType::kLeft>;

        CurvePath best; 
        runWithReflect<W_LSL, W_LSR, W_LRL>(
            uni_target,
            [&](const auto &types3, const auto &lens3)
            {
                const CurvePath cand = makeCurvePath(
                    {types3[0], types3[1], types3[2], CurveSegType::kNone, CurveSegType::kNone},
                    {lens3[0], lens3[1], lens3[2], 0.0, 0.0},
                    turning_radius_m, weights);
                if (cand.cost < best.cost)
                {
                    best = cand;
                }
            });
        return best;
    }

}