#include <mjnav_planners/dubins_rs_curve.hpp>

#include <algorithm>
#include <cmath>
#include <utility>

namespace mjnav_planners
{

    namespace
    {
        constexpr double kTwoPi = 2.0 * M_PI;

        inline bool isFinitePose(const mjnav_core::Pose2D &p) noexcept
        {
            return std::isfinite(p.x) && std::isfinite(p.y) && std::isfinite(p.theta);
        }

       
        inline double mod2pi(double th) noexcept
        {
            double r = std::fmod(th, kTwoPi);
            if (r < 0.0)
            {
                r += kTwoPi;
            }
            return (r >= kTwoPi) ? 0.0 : r;
        }

       
        inline double wrapToPi(double th) noexcept
        {
            double r = std::fmod(th, kTwoPi);
            if (r <= -M_PI)
            {
                r += kTwoPi;
            }
            else if (r > M_PI)
            {
                r -= kTwoPi;
            }
            return r;
        }

        inline void polar(double x, double y, double &r, double &th) noexcept
        {
            r = std::hypot(x, y);
            th = std::atan2(y, x);
        }

        inline mjnav_core::Pose2D uniform(const mjnav_core::Pose2D &start,
                                          const mjnav_core::Pose2D &end,
                                          const double radi) noexcept
        {
            const auto [x_s, y_s, th_s] = start;
            const auto [x_e, y_e, th_e] = end;

            const double delta_x = (x_e - x_s) / radi;
            const double delta_y = (y_e - y_s) / radi;
            const double cos_th = std::cos(th_s);
            const double sin_th = std::sin(th_s);
            return {delta_x * cos_th + delta_y * sin_th,
                    -delta_x * sin_th + delta_y * cos_th,
                    mod2pi(th_e - th_s)};
        }

        constexpr CurveSegType flipSeg(CurveSegType s) noexcept
        {
            return (s == CurveSegType::kLeft)    ? CurveSegType::kRight
                   : (s == CurveSegType::kRight) ? CurveSegType::kLeft
                                                 : s;
        }

        // ==================== Dubins (Forward-Only 6 Words) ====================

        struct DubinsSol
        {
            double t{0.0};
            double u{0.0};
            double v{0.0};
            bool success{true};
        };

        inline DubinsSol dubinsLSL(const mjnav_core::Pose2D &uni_target) noexcept
        {
            const auto [x, y, phi] = uni_target;
            double u = 0.0, theta = 0.0;
            polar(x - std::sin(phi), y - 1.0 + std::cos(phi), u, theta);
            const double t = mod2pi(theta);
            return {t, u, mod2pi(phi - t), true};
        }

        inline DubinsSol dubinsLSR(const mjnav_core::Pose2D &uni_target) noexcept
        {
            const auto [x, y, phi] = uni_target;
            double rho = 0.0, theta = 0.0;
            polar(x + std::sin(phi), y - 1.0 - std::cos(phi), rho, theta);
            if (rho < 2.0)
            {
                return {0.0, 0.0, 0.0, false};
            }

            const double u = std::sqrt(std::max(0.0, rho * rho - 4.0));
            const double t = mod2pi(theta + std::atan2(2.0, u));
            const double v = mod2pi(t - phi);
            return {t, u, v, true};
        }

        inline DubinsSol dubinsLRL(const mjnav_core::Pose2D &uni_target) noexcept
        {
            const auto [x, y, phi] = uni_target;
            double rho = 0.0, theta = 0.0;
            polar(x - std::sin(phi), y - 1.0 + std::cos(phi), rho, theta);
            if (rho > 4.0)
            {
                return {0.0, 0.0, 0.0, false};
            }

            const double u = kTwoPi - 2.0 * std::asin(std::clamp(rho / 4.0, 0.0, 1.0));
            const double t = mod2pi(theta + 0.5 * u);
            const double v = mod2pi(phi - t + u);
            return {t, u, v, true};
        }

        template <auto Solver, CurveSegType S1, CurveSegType S2, CurveSegType S3>
        struct DubinsWord
        {
            template <bool Reflected, typename Callback>
            static void trySolve(const mjnav_core::Pose2D &uni_target, Callback &&on_valid) noexcept
            {
                const auto [t, u, v, ok] = [&]() noexcept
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
                {
                    return;
                }

                constexpr std::array<CurveSegType, 3> types =
                    Reflected ? std::array{flipSeg(S1), flipSeg(S2), flipSeg(S3)}
                              : std::array{S1, S2, S3};

                on_valid(types, std::array{t, u, v});
            }
        };

        template <typename... Words, typename Callback>
        void runWithReflect(const mjnav_core::Pose2D &uni_target, Callback &&on_valid) noexcept
        {
            ((Words::template trySolve<false>(uni_target, on_valid),
              Words::template trySolve<true>(uni_target, on_valid)),
             ...);
        }

    

        struct RsSol
        {
            double t{0.0};
            double u{0.0};
            double v{0.0};
            double w{0.0};
            double x{0.0};
            bool success{false};
        };

        inline void tauOmega(double u, double v, double xi, double eta, double phi,
                             double &tau, double &omega) noexcept
        {
            const double delta = wrapToPi(u - v);
            const double A = std::sin(u) - std::sin(delta);
            const double B = std::cos(u) - std::cos(delta) - 1.0;
            const double t1 = std::atan2(eta * A - xi * B, xi * A + eta * B);
            const double t2 = 2.0 * (std::cos(delta) - std::cos(v) - std::cos(u)) + 3.0;
            tau = (t2 < 0.0) ? wrapToPi(t1 + M_PI) : wrapToPi(t1);
            omega = wrapToPi(tau - u + v - phi);
        }

        // 1. CSC: L+ S+ L+ (Eq. 8.1)
        inline RsSol rsLpSpLp(const mjnav_core::Pose2D &target) noexcept
        {
            const auto [x, y, phi] = target;
            double u = 0.0, t = 0.0;
            polar(x - std::sin(phi), y - 1.0 + std::cos(phi), u, t);
            if (t >= 0.0)
            {
                const double v = wrapToPi(phi - t);
                if (v >= 0.0)
                {
                    return {t, u, v, 0.0, 0.0, true};
                }
            }
            return {};
        }

        // 2. CSC: L+ S+ R+ (Eq. 8.2)
        inline RsSol rsLpSpRp(const mjnav_core::Pose2D &target) noexcept
        {
            const auto [x, y, phi] = target;
            double rho = 0.0, t1 = 0.0;
            polar(x + std::sin(phi), y - 1.0 - std::cos(phi), rho, t1);
            if (rho * rho >= 4.0)
            {
                const double u = std::sqrt(std::max(0.0, rho * rho - 4.0));
                const double theta = std::atan2(2.0, u);
                const double t = wrapToPi(t1 + theta);
                const double v = wrapToPi(t - phi);
                if (t >= 0.0 && v >= 0.0)
                {
                    return {t, u, v, 0.0, 0.0, true};
                }
            }
            return {};
        }

        // 3. CCC: L+ R- L+- (Eq. 8.3 / 8.4 forward)
        inline RsSol rsLpRmL(const mjnav_core::Pose2D &target) noexcept
        {
            const auto [x, y, phi] = target;
            double rho = 0.0, theta = 0.0;
            polar(x - std::sin(phi), y - 1.0 + std::cos(phi), rho, theta);
            if (rho <= 4.0)
            {
                const double u = -2.0 * std::asin(std::clamp(0.25 * rho, 0.0, 1.0));
                const double t = wrapToPi(theta + 0.5 * u + M_PI);
                const double v = wrapToPi(phi - t + u);
                if (t >= 0.0 && u <= 0.0)
                {
                    return {t, u, v, 0.0, 0.0, true};
                }
            }
            return {};
        }

        // 4. CCC: L+- R- L+ (Eq. 8.4 backwards)
        inline RsSol rsLpRmLBack(const mjnav_core::Pose2D &target) noexcept
        {
            const auto [x, y, phi] = target;
            const double xb = x * std::cos(phi) + y * std::sin(phi);
            const double yb = x * std::sin(phi) - y * std::cos(phi);
            const RsSol s = rsLpRmL({xb, yb, phi});
            if (s.success)
            {
                return {s.v, s.u, s.t, 0.0, 0.0, true};
            }
            return {};
        }

        // 5. CCCC: L+ R+u L-u R- (Eq. 8.7)
        inline RsSol rsLpRupLumRm(const mjnav_core::Pose2D &target) noexcept
        {
            const auto [x, y, phi] = target;
            const double xi = x + std::sin(phi);
            const double eta = y - 1.0 - std::cos(phi);
            const double rho = 0.25 * (2.0 + std::hypot(xi, eta));
            if (rho <= 1.0)
            {
                const double u = std::acos(std::clamp(rho, -1.0, 1.0));
                double t = 0.0, v = 0.0;
                tauOmega(u, -u, xi, eta, phi, t, v);
                if (t >= 0.0 && v <= 0.0)
                {
                    return {t, u, -u, v, 0.0, true};
                }
            }
            return {};
        }

        // 6. CCCC: L+ R-u L-u R+ (Eq. 8.8)
        inline RsSol rsLpRumLumRp(const mjnav_core::Pose2D &target) noexcept
        {
            const auto [x, y, phi] = target;
            const double xi = x + std::sin(phi);
            const double eta = y - 1.0 - std::cos(phi);
            const double rho = (20.0 - xi * xi - eta * eta) / 16.0;
            if (rho >= 0.0 && rho <= 1.0)
            {
                const double u = -std::acos(std::clamp(rho, 0.0, 1.0));
                if (u >= -M_PI_2)
                {
                    double t = 0.0, v = 0.0;
                    tauOmega(u, u, xi, eta, phi, t, v);
                    if (t >= 0.0 && v >= 0.0)
                    {
                        return {t, u, u, v, 0.0, true};
                    }
                }
            }
            return {};
        }

        // 7. CCSC: L+ R-(pi/2) S- L- (Eq. 8.9)
        inline RsSol rsLpRmSmLm(const mjnav_core::Pose2D &target) noexcept
        {
            const auto [x, y, phi] = target;
            const double xi = x - std::sin(phi);
            const double eta = y - 1.0 + std::cos(phi);
            double rho = 0.0, theta = 0.0;
            polar(xi, eta, rho, theta);
            if (rho >= 2.0)
            {
                const double r = std::sqrt(std::max(0.0, rho * rho - 4.0));
                const double u = 2.0 - r;
                const double t = wrapToPi(theta + std::atan2(r, -2.0));
                const double v = wrapToPi(phi - M_PI_2 - t);
                if (t >= 0.0 && u <= 0.0 && v <= 0.0)
                {
                    return {t, -M_PI_2, u, v, 0.0, true};
                }
            }
            return {};
        }

        // 8. CCSC: L+ R-(pi/2) S- R- (Eq. 8.10)
        inline RsSol rsLpRmSmRm(const mjnav_core::Pose2D &target) noexcept
        {
            const auto [x, y, phi] = target;
            const double xi = x + std::sin(phi);
            const double eta = y - 1.0 - std::cos(phi);
            double rho = 0.0, theta = 0.0;
            polar(-eta, xi, rho, theta);
            if (rho >= 2.0)
            {
                const double t = theta;
                const double u = 2.0 - rho;
                const double v = wrapToPi(t + M_PI_2 - phi);
                if (t >= 0.0 && u <= 0.0 && v <= 0.0)
                {
                    return {t, -M_PI_2, u, v, 0.0, true};
                }
            }
            return {};
        }

        // 9. CCSC backwards: L- S- R-(pi/2) L+ (Eq. 8.9 backwards)
        inline RsSol rsLpRmSmLmBack(const mjnav_core::Pose2D &target) noexcept
        {
            const auto [x, y, phi] = target;
            const double xb = x * std::cos(phi) + y * std::sin(phi);
            const double yb = x * std::sin(phi) - y * std::cos(phi);
            const RsSol s = rsLpRmSmLm({xb, yb, phi});
            if (s.success)
            {
                return {s.w, s.v, s.u, s.t, 0.0, true};
            }
            return {};
        }

        // 10. CCSC backwards: R- S- R-(pi/2) L+ (Eq. 8.10 backwards)
        inline RsSol rsLpRmSmRmBack(const mjnav_core::Pose2D &target) noexcept
        {
            const auto [x, y, phi] = target;
            const double xb = x * std::cos(phi) + y * std::sin(phi);
            const double yb = x * std::sin(phi) - y * std::cos(phi);
            const RsSol s = rsLpRmSmRm({xb, yb, phi});
            if (s.success)
            {
                return {s.w, s.v, s.u, s.t, 0.0, true};
            }
            return {};
        }

        // 11. CCSCC: L+ R-(pi/2) S- L-(pi/2) R+ (Eq. 8.11)
        inline RsSol rsLpRmSLmRp(const mjnav_core::Pose2D &target) noexcept
        {
            const auto [x, y, phi] = target;
            const double xi = x + std::sin(phi);
            const double eta = y - 1.0 - std::cos(phi);
            double rho = 0.0, theta = 0.0;
            polar(xi, eta, rho, theta);
            if (rho >= 2.0)
            {
                const double u = 4.0 - std::sqrt(std::max(0.0, rho * rho - 4.0));
                if (u <= 0.0)
                {
                    const double t = wrapToPi(
                        std::atan2((4.0 - u) * xi - 2.0 * eta, -2.0 * xi + (u - 4.0) * eta));
                    const double v = wrapToPi(t - phi);
                    if (t >= 0.0 && v >= 0.0)
                    {
                        return {t, -M_PI_2, u, -M_PI_2, v, true};
                    }
                }
            }
            return {};
        }

        template <auto Solver,
                  CurveSegType S1, CurveSegType S2, CurveSegType S3,
                  CurveSegType S4 = CurveSegType::kNone,
                  CurveSegType S5 = CurveSegType::kNone>
        struct RsWord
        {
            template <bool Timeflip, bool Reflect, typename Callback>
            static void trySolve(mjnav_core::Pose2D target, Callback &&on_valid) noexcept
            {
                if constexpr (Timeflip)
                {
                    target.x = -target.x;
                    target.theta = -target.theta;
                }
                if constexpr (Reflect)
                {
                    target.y = -target.y;
                    target.theta = -target.theta;
                }
                target.theta = wrapToPi(target.theta);

                const RsSol sol = Solver(target);
                if (!sol.success)
                {
                    return;
                }

                std::array<double, 5> lens{sol.t, sol.u, sol.v, sol.w, sol.x};
                if constexpr (Timeflip)
                {
                    for (double &l : lens)
                    {
                        l = -l;
                    }
                }

                constexpr std::array<CurveSegType, 5> types =
                    Reflect ? std::array{flipSeg(S1), flipSeg(S2), flipSeg(S3), flipSeg(S4), flipSeg(S5)}
                            : std::array{S1, S2, S3, S4, S5};

                on_valid(types, lens);
            }
        };

        template <typename... Words, typename Callback>
        void runRsSymmetries(const mjnav_core::Pose2D &uni_target, Callback &&on_valid) noexcept
        {
            ((Words::template trySolve<false, false>(uni_target, on_valid),
              Words::template trySolve<true, false>(uni_target, on_valid),
              Words::template trySolve<false, true>(uni_target, on_valid),
              Words::template trySolve<true, true>(uni_target, on_valid)),
             ...);
        }

    } // namespace

    CurvePath makeCurvePath(const std::array<CurveSegType, 5> &raw_types,
                            const std::array<double, 5> &raw_lengths_unit,
                            double turning_radius_m,
                            const CurveCostWeights &weights) noexcept
    {
        if (!(turning_radius_m > 0.0) || !std::isfinite(turning_radius_m))
        {
            return CurvePath{};
        }

        CurvePath path;
        path.turning_radius_m = turning_radius_m;
        path.total_length_m = 0.0;
        path.cost = 0.0;

        double last_length = 0.0;
        uint8_t curr_seg = 0;
        for (std::size_t i = 0; i < CurvePath::kMaxSegs; i++)
        {
            if (raw_types[i] == CurveSegType::kNone)
            {
                continue;
            }

            const CurveSegType type = raw_types[i];
            const double raw_len_unit = raw_lengths_unit[i];
            if (!std::isfinite(raw_len_unit))
            {
                return CurvePath{};
            }
            const double abs_len_unit = std::abs(raw_len_unit);

            if (abs_len_unit > CurvePath::kEpsLen)
            {
                path.types[curr_seg] = type;
                path.lengths_unit[curr_seg] = raw_len_unit;
                if (curr_seg > 0 && std::signbit(raw_len_unit) != std::signbit(last_length))
                {
                    path.num_cusps++;
                }

                path.total_length_m += abs_len_unit;

                const double weight_reverse = raw_len_unit < 0.0 ? weights.reverse_penalty : 1.0;
                const double weight_steer =
                    (type != CurveSegType::kStraight) ? weights.steer_penalty : 1.0;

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

        const auto sc = [](double theta) noexcept
        {
            return std::make_pair(std::sin(theta), std::cos(theta));
        };

        const double theta = pose.theta;
        const auto [s_theta, c_theta] = sc(theta);

        switch (type)
        {
        case CurveSegType::kStraight:
        {
            const double step = signed_len_unit * turning_radius_m;
            return mjnav_core::Pose2D{
                x0 + step * c_theta, y0 + step * s_theta, std::atan2(s_theta, c_theta)};
        }
        case CurveSegType::kLeft:
        {
            const double theta_ = theta + signed_len_unit;
            const auto [s_, c_] = sc(theta_);
            return mjnav_core::Pose2D{x0 + turning_radius_m * (s_ - s_theta),
                                      y0 - turning_radius_m * (c_ - c_theta),
                                      std::atan2(s_, c_)};
        }
        case CurveSegType::kRight:
        {
            const double theta_ = theta - signed_len_unit;
            const auto [_s, _c] = sc(theta_);
            return mjnav_core::Pose2D{x0 - turning_radius_m * (_s - s_theta),
                                      y0 + turning_radius_m * (_c - c_theta),
                                      std::atan2(_s, _c)};
        }
        default:
            return pose;
        }
    }

    mjnav_core::TrajectoryPoint evaluateCurveAt(const mjnav_core::Pose2D &start,
                                                const CurvePath &path,
                                                double arc_s_m) noexcept
    {
        mjnav_core::TrajectoryPoint pt;
        if (!path.valid())
        {
            pt.x = start.x;
            pt.y = start.y;
            pt.theta = start.theta;
            return pt;
        }

        const double s = std::clamp(arc_s_m, 0.0, path.total_length_m);
        mjnav_core::Pose2D curr_pos = start;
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
                const double part_l = std::copysign(rem_m / r, l_i);
                const mjnav_core::Pose2D end_pose = advanceSegment(curr_pos, type, part_l, r);
                pt.x = end_pose.x;
                pt.y = end_pose.y;
                pt.theta = end_pose.theta;
                pt.s = s;
                pt.direction = (l_i > 0.0 || std::abs(l_i) < path.kEpsLen) ? 1 : -1;
                switch (type)
                {
                case CurveSegType::kLeft:
                    pt.kappa = +1.0 / r;
                    break;
                case CurveSegType::kRight:
                    pt.kappa = -1.0 / r;
                    break;
                default:
                    pt.kappa = 0.0;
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
        if (!path.valid() || step_m <= 0.0)
        {
            return;
        }
        out_traj.total_length = path.total_length_m;
        out_traj.points.emplace_back(evaluateCurveAt(start, path, 0.0));
        if (path.total_length_m < CurvePath::kEpsLen)
        {
            return;
        }

        mjnav_core::Pose2D seg_pose = start;
        double seg_s0 = 0.0;
        const double r = path.turning_radius_m;
        for (int i = 0; i < path.num_segs; i++)
        {
            const CurveSegType type = path.types[i];
            const double l_i = path.lengths_unit[i];
            const double curr_len = std::abs(l_i) * r;

            const int N = std::max(1, static_cast<int>(std::ceil(curr_len / step_m)));
            for (int j = 1; j < N + 1; j++)
            {
                const double alpha = static_cast<double>(j) / N;
                const auto p = advanceSegment(seg_pose, type, alpha * l_i, r);
                mjnav_core::TrajectoryPoint pt;

                pt.x = p.x;
                pt.y = p.y;
                pt.theta = p.theta;
                pt.s = seg_s0 + alpha * curr_len;

                pt.direction = (l_i > 0.0 || std::abs(l_i) < path.kEpsLen) ? 1 : -1;
                switch (type)
                {
                case CurveSegType::kLeft:
                    pt.kappa = +1.0 / r;
                    break;
                case CurveSegType::kRight:
                    pt.kappa = -1.0 / r;
                    break;
                default:
                    pt.kappa = 0.0;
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
                          const CurveCostWeights &weights) noexcept
    {
        if (!(turning_radius_m > 0.0) || !std::isfinite(turning_radius_m) ||
            !isFinitePose(start) || !isFinitePose(goal))
        {
            return CurvePath{};
        }
        const auto uni_target = uniform(start, goal, turning_radius_m);

        using W_LSL = DubinsWord<&dubinsLSL, CurveSegType::kLeft, CurveSegType::kStraight, CurveSegType::kLeft>;
        using W_LSR = DubinsWord<&dubinsLSR, CurveSegType::kLeft, CurveSegType::kStraight, CurveSegType::kRight>;
        using W_LRL = DubinsWord<&dubinsLRL, CurveSegType::kLeft, CurveSegType::kRight, CurveSegType::kLeft>;

        CurvePath best;
        runWithReflect<W_LSL, W_LSR, W_LRL>(
            uni_target,
            [&](const auto &types3, const auto &lens3) noexcept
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

    CurvePath solveReedsShepp(const mjnav_core::Pose2D &start,
                              const mjnav_core::Pose2D &goal,
                              double turning_radius_m,
                              const CurveCostWeights &weights) noexcept
    {
        if (!(turning_radius_m > 0.0) || !std::isfinite(turning_radius_m) ||
            !isFinitePose(start) || !isFinitePose(goal))
        {
            return CurvePath{};
        }
        const auto uni_target = uniform(start, goal, turning_radius_m);

        constexpr auto L = CurveSegType::kLeft;
        constexpr auto S = CurveSegType::kStraight;
        constexpr auto R = CurveSegType::kRight;

        // Complete 48-word Reeds-Shepp sufficient family via Timeflip x Reflect folding
        using W1 = RsWord<&rsLpSpLp, L, S, L>;
        using W2 = RsWord<&rsLpSpRp, L, S, R>;
        using W3 = RsWord<&rsLpRmL, L, R, L>;
        using W4 = RsWord<&rsLpRmLBack, L, R, L>;
        using W5 = RsWord<&rsLpRupLumRm, L, R, L, R>;
        using W6 = RsWord<&rsLpRumLumRp, L, R, L, R>;
        using W7 = RsWord<&rsLpRmSmLm, L, R, S, L>;
        using W8 = RsWord<&rsLpRmSmRm, L, R, S, R>;
        using W9 = RsWord<&rsLpRmSmLmBack, L, S, R, L>;
        using W10 = RsWord<&rsLpRmSmRmBack, R, S, R, L>;
        using W11 = RsWord<&rsLpRmSLmRp, L, R, S, L, R>;

        CurvePath best;
        runRsSymmetries<W1, W2, W3, W4, W5, W6, W7, W8, W9, W10, W11>(
            uni_target,
            [&](const auto &types5, const auto &lens5) noexcept
            {
                const CurvePath cand = makeCurvePath(types5, lens5, turning_radius_m, weights);
                if (cand.cost < best.cost)
                {
                    best = cand;
                }
            });

        // Under non-trivial reverse/cusp penalties, a >pi major-arc forward Dubins loop
        // (excluded from unpenalized RS words) can beat reversing paths (resolves Nav2 #6075).
        if (weights.reverse_penalty > 1.0 || weights.gear_switch_penalty > 0.0)
        {
            const CurvePath fwd_best = solveDubins(start, goal, turning_radius_m, weights);
            if (fwd_best.valid() && fwd_best.cost < best.cost)
            {
                best = fwd_best;
            }
        }
        return best;
    }

} // namespace mjnav_planners