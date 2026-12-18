#include <mjnav_planners/kinodynamic_astar_planner.hpp>
#include <unordered_map>
#include <chrono>

namespace mjnav_planners
{

    void ObvpSolution2D::evaluate(double t,
                                  double &px, double &py,
                                  double &vx, double &vy,
                                  double &ax, double &ay) const noexcept
    {
        const double t_squ = (1.0 / 2.0) * t * t;
        const double t_tri = (1.0 / 3.0) * t_squ * t;
        ax = alpha_x * t + beta_x;
        ay = alpha_y * t + beta_y;
        vx = alpha_x * t_squ + beta_x * t + vx0;
        vy = alpha_y * t_squ + beta_y * t + vy0;
        px = alpha_x * t_tri + beta_x * t_squ + vx0 * t + px0;
        py = alpha_y * t_tri + beta_y * t_squ + vy0 * t + py0;
    }

    int solveDepressedQuarticPositive(double p,
                                      double q,
                                      double r,
                                      std::array<double, 4> &out_roots) noexcept
    {
        int count = 0;
        auto addPolishedRoot = [&](double t) noexcept
        {
            if (!(t > 1e-9) || !std::isfinite(t))
            {
                return;
            }
            // 2 步牛顿法抛光至机器精度 1e-15
            for (int iter = 0; iter < 2; ++iter)
            {
                const double f = ((t * t + p) * t + q) * t + r;
                const double df = (4.0 * t * t + 2.0 * p) * t + q;
                if (std::abs(df) > 1e-12)
                {
                    const double t_next = t - f / df;
                    if (t_next > 1e-9)
                    {
                        t = t_next;
                    }
                }
            }
            out_roots[static_cast<std::size_t>(count++)] = t;
        };

        // q ≈ 0 时退化为关于 u = T^2 的一元二次方程 u^2 + p*u + r = 0
        if (std::abs(q) <= 1e-12 * (1.0 + std::abs(p) + std::abs(r)))
        {
            const double disc = p * p - 4.0 * r;
            if (disc >= 0.0)
            {
                const double sd = std::sqrt(disc);
                const double u1 = 0.5 * (-p + sd);
                const double u2 = 0.5 * (-p - sd);
                if (u1 > 1e-18)
                {
                    addPolishedRoot(std::sqrt(u1));
                }
                if (u2 > 1e-18 && std::abs(u2 - u1) > 1e-15)
                {
                    addPolishedRoot(std::sqrt(u2));
                }
            }
            return count;
        }

        // 费拉里配方法三次预解方程: y^3 - 0.5*p*y^2 - r*y + (0.5*p*r - 0.125*q^2) = 0
        const double a2 = -0.5 * p;
        const double a1 = -r;
        const double a0 = 0.5 * p * r - 0.125 * q * q;
        const double Q = (3.0 * a1 - a2 * a2) / 9.0;
        const double R = (9.0 * a2 * a1 - 27.0 * a0 - 2.0 * a2 * a2 * a2) / 54.0;
        const double D = Q * Q * Q + R * R;

        double y = 0.0;
        if (D >= 0.0)
        {
            const double sd = std::sqrt(D);
            y = std::cbrt(R + sd) + std::cbrt(R - sd) - a2 / 3.0;
        }
        else
        {
            const double theta = std::acos(std::clamp(R / std::sqrt(-Q * Q * Q), -1.0, 1.0));
            const double m = 2.0 * std::sqrt(-Q);
            y = m * std::cos(theta / 3.0) - a2 / 3.0;
            for (int k = 1; k < 3; ++k)
            {
                const double yk =
                    m * std::cos((theta + 2.0 * M_PI * static_cast<double>(k)) / 3.0) - a2 / 3.0;
                if (2.0 * yk - p > 2.0 * y - p)
                {
                    y = yk;
                }
            }
        }

        const double w2 = 2.0 * y - p;
        if (w2 <= 1e-18)
        {
            return 0;
        }
        const double w = std::sqrt(w2);

        for (double sgn : {1.0, -1.0})
        {
            const double b = -sgn * w;
            const double c = y + sgn * (q / (2.0 * w));
            const double disc = b * b - 4.0 * c;
            if (disc >= -1e-12)
            {
                const double sd = std::sqrt(std::max(0.0, disc));
                addPolishedRoot(0.5 * (-b + sd));
                if (sd > 1e-12)
                {
                    addPolishedRoot(0.5 * (-b - sd));
                }
            }
        }
        return count;
    }
    ObvpSolution2D solveObvp2D(double px0, double py0,
                               double vx0, double vy0,
                               double pxf, double pyf,
                               double vxf, double vyf,
                               double time_weight_rho) noexcept
    {

        ObvpSolution2D sol;
        const double delta_px = pxf - px0;
        const double delta_py = pyf - py0;

        const double vx_sum = vx0 + vxf;
        const double vy_sum = vy0 + vyf;

        double c1 = 4 * (vx_sum * vx_sum + vy_sum * vy_sum - vx0 * vxf - vy0 * vyf);
        double c2 = -12 * (delta_px * vx_sum + delta_py * vy_sum);
        double c3 = 12 * (delta_px * delta_px + delta_py * delta_py);

        std::array<double, 4> out_roots{};
        const int num_roots = solveDepressedQuarticPositive(-c1 / time_weight_rho, -2. * c2 / time_weight_rho, -3 * c3 / time_weight_rho, out_roots);

        double min_J = std::numeric_limits<double>::infinity();
        int best_idx = -1;

        double inv_t_squ, inv_t_tri;

        for (int i = 0; i < num_roots; i++)
        {
            const double root = out_roots[i];
            if (root > 0)
            {
                double tinv_t = 1. / root;
                double tinv_t_squ = tinv_t * tinv_t;
                double tinv_t_tri = tinv_t_squ * tinv_t;
                double J = time_weight_rho * root + c1 * tinv_t + c2 * tinv_t_squ + c3 * tinv_t_tri;
                if (J < min_J)
                {
                    best_idx = i;
                    min_J = J;
                    inv_t_squ = tinv_t_squ;
                    inv_t_tri = tinv_t_tri;
                }
            }
        }
        if (best_idx == -1)

        {
            return sol;
        }
        const double T = out_roots[best_idx];

        double delta_px_free = delta_px - vx0 * T;
        double delta_py_free = delta_py - vy0 * T;

        double delta_vx = vxf - vx0;
        double delta_vy = vyf - vy0;

        sol.alpha_x = (-12 * delta_px_free + 6 * T * delta_vx) * inv_t_tri;
        sol.alpha_y = (-12 * delta_py_free + 6 * T * delta_vy) * inv_t_tri;

        sol.beta_x = (6 * delta_px_free - 2 * T * delta_vx) * inv_t_squ;
        sol.beta_y = (6 * delta_py_free - 2 * T * delta_vy) * inv_t_squ;
        sol.valid = true;
        sol.optimal_time = T;
        sol.optimal_cost = min_J;

        sol.px0 = px0;
        sol.py0 = py0;
        sol.vx0 = vx0;
        sol.vy0 = vy0;
        return sol;
    }
    std::size_t KinodynamicAStarPlanner::StateKeyHash::operator()(
        const StateKey4D &k) const noexcept
    {
        std::size_t h = 0;
        auto mix = [&h](uint64_t v) noexcept
        {
            h ^= static_cast<std::size_t>(v + 0x9e3779b97f4a7c15ULL + (h << 6) + (h >> 2));
        };
        mix(static_cast<uint32_t>(k.gx));
        mix(static_cast<uint32_t>(k.gy));
        mix(static_cast<uint16_t>(k.ivx));
        mix(static_cast<uint16_t>(k.ivy));
        return h;
    }

    bool KinodynamicAStarPlanner::isWorldPosFree(double wx, double wy) const noexcept
    {
        int gx = 0;
        int gy = 0;
        return grid_.map().worldToGrid(wx, wy, gx, gy) && grid_.isFree(gx, gy);
    }

    bool KinodynamicAStarPlanner::isObvpDynamicallyAndCollisionFree(
        const ObvpSolution2D &sol) const noexcept
    {
        if (!sol.valid || !std::isfinite(sol.optimal_time))
        {
            return false;
        }
        if (sol.optimal_time <= 1e-9)
        {
            return isWorldPosFree(sol.px0, sol.py0);
        }

        const double v_max_sq = cfg_.max_vel_mps * cfg_.max_vel_mps + 1e-6;
        const double a_max_sq = cfg_.max_acc_mps * cfg_.max_acc_mps + 1e-6;
        const double dt = std::max(1e-3, cfg_.check_dt_s);
        const int steps = std::max(2, static_cast<int>(std::ceil(sol.optimal_time / dt)));

        for (int i = 0; i <= steps; ++i)
        {
            const double t =
                sol.optimal_time * (static_cast<double>(i) / static_cast<double>(steps));
            double px = 0.0, py = 0.0, vx = 0.0, vy = 0.0, ax = 0.0, ay = 0.0;
            sol.evaluate(t, px, py, vx, vy, ax, ay);

            // 检查控制加速度与速度是否在物理极限圆内，且当前位置无碰撞
            if ((ax * ax + ay * ay) > a_max_sq || (vx * vx + vy * vy) > v_max_sq)
            {
                return false;
            }
            if (!isWorldPosFree(px, py))
            {
                return false;
            }
        }
        return true;
    }

    bool KinodynamicAStarPlanner::higherPriority(int lhs, int rhs) const noexcept
    {
        const KinoNode &a = node_pool_[static_cast<std::size_t>(lhs)];
        const KinoNode &b = node_pool_[static_cast<std::size_t>(rhs)];
        if (std::abs(a.f - b.f) > 1e-9)
        {
            return a.f < b.f;
        }
        // f 相近时优先选已走代价 g 更大的节点（深度优先破平，加速冲向终点）
        return a.g > b.g;
    }

    void KinodynamicAStarPlanner::swapHeapEntries(std::size_t a, std::size_t b) noexcept
    {
        std::swap(open_heap_[a], open_heap_[b]);
        node_pool_[static_cast<std::size_t>(open_heap_[a])].heap_pos = static_cast<int>(a);
        node_pool_[static_cast<std::size_t>(open_heap_[b])].heap_pos = static_cast<int>(b);
    }

    void KinodynamicAStarPlanner::pushOrDecrease(int node_idx)
    {
        KinoNode &node = node_pool_[static_cast<std::size_t>(node_idx)];
        if (node.heap_pos < 0)
        {
            node.heap_pos = static_cast<int>(open_heap_.size());
            open_heap_.push_back(node_idx);
        }

        // 上浮 (Sift-Up)：只要比父节点优先级更高，就和父节点换座位
        std::size_t pos = static_cast<std::size_t>(node.heap_pos);
        while (pos > 0)
        {
            const std::size_t parent = (pos - 1) / 2;
            if (!higherPriority(open_heap_[pos], open_heap_[parent]))
            {
                break;
            }
            swapHeapEntries(pos, parent);
            pos = parent;
        }
    }

    int KinodynamicAStarPlanner::popOpen() noexcept
    {
        const int best_idx = open_heap_.front();
        const int last_idx = open_heap_.back();
        open_heap_.pop_back();
        node_pool_[static_cast<std::size_t>(best_idx)].heap_pos = -1;

        // 下沉 (Sift-Down)：把队尾元素放到堆顶，一路与更小的孩子交换直到恢复堆序
        if (!open_heap_.empty())
        {
            open_heap_.front() = last_idx;
            node_pool_[static_cast<std::size_t>(last_idx)].heap_pos = 0;

            std::size_t pos = 0;
            while (pos < open_heap_.size() / 2)
            {
                std::size_t child = 2 * pos + 1;
                if (child + 1 < open_heap_.size() &&
                    higherPriority(open_heap_[child + 1], open_heap_[child]))
                {
                    ++child;
                }
                if (!higherPriority(open_heap_[child], open_heap_[pos]))
                {
                    break;
                }
                swapHeapEntries(pos, child);
                pos = child;
            }
        }
        return best_idx;
    }
    bool KinodynamicAStarPlanner::planImpl(const mjnav_core::Pose2D &start,
                                           const mjnav_core::Pose2D &goal,
                                           std::vector<mjnav_core::Pose2D> &out_path,
                                           mjnav_core::PlanMetrics *metrics)
    {
        out_path.clear();
        mjnav_core::Trajectory traj;
        if (!planKinodynamic(start, 0.0, 0.0, goal, 0.0, 0.0, traj, metrics))
        {
            return false;
        }

        out_path.reserve(traj.points.size());
        for (const mjnav_core::TrajectoryPoint &pt : traj.points)
        {
            out_path.push_back(mjnav_core::Pose2D{pt.x, pt.y, pt.theta});
        }
        if (!out_path.empty())
        {
            out_path.front().theta = start.theta;
            out_path.back().theta = goal.theta;
        }
        return true;
    }

    bool KinodynamicAStarPlanner::planKinodynamic(const mjnav_core::Pose2D &start_pose,
                                                  double start_vx, double start_vy,
                                                  const mjnav_core::Pose2D &goal_pose,
                                                  double goal_vx, double goal_vy,
                                                  mjnav_core::Trajectory &out_traj,
                                                  mjnav_core::PlanMetrics *metrics)
    {
        out_traj.clear();
        node_pool_.clear();
        open_heap_.clear();

        if (metrics != nullptr)
        {
            *metrics = {};
        }
        const auto t0 = std::chrono::steady_clock::now();
        if (isWorldPosFree(start_pose.x, start_pose.y) && isWorldPosFree(goal_pose.x, goal_pose.y))
        {
            std::unordered_map<StateKey4D, int, StateKeyHash> visited_map;
            visited_map.reserve(16384);

            auto makeKey = [&](double wx, double wy, double vx, double vy) -> StateKey4D
            {
                StateKey4D res;
    
                const double pos_bin = std::max(0.20, 4.0 * grid_.map().resolution);
                res.gx = static_cast<int32_t>(std::floor((wx - grid_.map().origin_x) / pos_bin));
                res.gy = static_cast<int32_t>(std::floor((wy - grid_.map().origin_y) / pos_bin));
                res.ivx = static_cast<int16_t>(std::lround(vx / cfg_.vel_bin_res_mps));
                res.ivy = static_cast<int16_t>(std::lround(vy / cfg_.vel_bin_res_mps));

                return res;
            };

            auto computeH = [&](double px, double py, double vx, double vy)
            {
                ObvpSolution2D sol = solveObvp2D(px, py, vx, vy, goal_pose.x, goal_pose.y, goal_vx, goal_vy, cfg_.time_weight_rho);
                return sol.valid ? (cfg_.tie_breaker * sol.optimal_cost) : 0.0;
            };

            auto check = [](double x, double y, double limit)
            {
                return x * x + y * y > limit * limit + 1e-6;
            };

            StateKey4D start_key = makeKey(start_pose.x, start_pose.y, start_vx, start_vy);
            KinoNode start_node(start_pose.x, start_pose.y, start_vx, start_vy);
            start_node.key = start_key;
            start_node.g = 0;
            start_node.f = computeH(start_pose.x, start_pose.y, start_vx, start_vy);
            node_pool_.push_back(start_node);
            visited_map[start_node.key] = 0;
            pushOrDecrease(0);

            std::size_t expanded = 0;
            int goal_node_idx = -1;
            ObvpSolution2D shot;
            bool has_shot = false;
            while (!open_heap_.empty())
            {
                const int curr_idx = popOpen();
                node_pool_[curr_idx].closed = true;
                const KinoNode curr = node_pool_[curr_idx];
                if (++expanded > cfg_.max_expansions)
                {
                    return false;
                }
                double dist_sq = (curr.px - goal_pose.x) * (curr.px - goal_pose.x) + (curr.py - goal_pose.y) * (curr.py - goal_pose.y);
                if ((dist_sq < cfg_.shot_max_dist_m * cfg_.shot_max_dist_m) && (expanded == 1 || expanded % std::max(1, cfg_.shot_interval) == 0))
                {
                    shot = solveObvp2D(curr.px, curr.py, curr.vx, curr.vy, goal_pose.x, goal_pose.y, goal_vx, goal_vy, cfg_.time_weight_rho);
                    if (isObvpDynamicallyAndCollisionFree(shot))
                    {
                        goal_node_idx = curr_idx;
                        has_shot = true;
                        break;
                    }
                }

                const int N = std::max(1, cfg_.acc_samples_per_axis);
                const double tau = cfg_.step_tau_s;
                const int K = std::max(2, int(std::ceil(tau / cfg_.check_dt_s)));
                const double acc_max = cfg_.max_acc_mps;
                const double vel_max = cfg_.max_vel_mps;

                for (int iax = -N; iax < N + 1; iax++)
                {
                    for (int iay = -N; iay < N + 1; iay++)
                    {
                        if (iay == 0 && iax == 0 && (curr.vx * curr.vx + curr.vy * curr.vy) < 1e-8)
                            continue;

                        double ax = (iax / static_cast<double>(N)) * acc_max;
                        double ay = (iay / static_cast<double>(N)) * acc_max;

                        if (check(ax, ay, acc_max))
                            continue;

                        double vxn = curr.vx + ax * tau;
                        double vyn = curr.vy + ay * tau;

                        if (check(vxn, vyn, vel_max))
                            continue;

                        bool collison = false;
                        for (int itau = 0; itau < K + 1; itau++)
                        {
                            double t = (itau / static_cast<double>(K)) * tau;
                            double px = curr.px + curr.vx * t + 0.5 * ax * t * t;
                            double py = curr.py + curr.vy * t + 0.5 * ay * t * t;
                            if (!isWorldPosFree(px, py))
                            {
                                collison = true;
                                break;
                            }
                        }
                        if (collison)
                            continue;

                        double pxn = curr.px + curr.vx * tau + 0.5 * curr.ax * tau * tau;
                        double pyn = curr.py + curr.vy * tau + 0.5 * curr.ay * tau * tau;

                        double step_cost = (ax * ax + ay * ay + cfg_.time_weight_rho) * tau;
                        double new_g = curr.g + step_cost;

                        StateKey4D next_key = makeKey(pxn, pyn, vxn, vyn);
                        auto it = visited_map.find(next_key);
                        if (it != visited_map.end())
                        {
                            int exist_idx = it->second;
                            if (!node_pool_[exist_idx].closed && new_g < node_pool_[exist_idx].g)
                            {
                                node_pool_[exist_idx].ax = ax;
                                node_pool_[exist_idx].ay = ay;
                                node_pool_[exist_idx].px = pxn;
                                node_pool_[exist_idx].py = pyn;
                                node_pool_[exist_idx].vx = vxn;
                                node_pool_[exist_idx].vy = vyn;
                                node_pool_[exist_idx].g = new_g;
                                node_pool_[exist_idx].tau = tau;
                                node_pool_[exist_idx].f = new_g + computeH(pxn, pyn, vxn, vyn);
                                node_pool_[exist_idx].parent = curr_idx;
                                pushOrDecrease(exist_idx);
                            }
                        }
                        else
                        {
                            KinoNode new_node(pxn, pyn, vxn, vyn);
                            new_node.key = next_key;
                            new_node.ax = ax;
                            new_node.ay = ay;
                            new_node.tau = tau;
                            new_node.g = new_g;
                            new_node.f = new_g + computeH(pxn, pyn, vxn, vyn);
                            new_node.parent = curr_idx;
                            int new_idx = node_pool_.size();
                            node_pool_.push_back(new_node);

                            visited_map[next_key] = new_idx;
                            pushOrDecrease(new_idx);
                        }
                    }
                }
            }

            if (has_shot)
            {
                std::vector<int> results;
                for (int idx = goal_node_idx; idx != -1;
                     idx = node_pool_[static_cast<std::size_t>(idx)].parent)
                {
                    results.push_back(idx);
                }
                std::reverse(results.begin(), results.end());

                double curr_t = 0.0;
                double curr_s = 0.0;
                double max_kappa = 0.0;
                double last_theta = start_pose.theta;
                constexpr double kSampleDt = 0.05;

                auto appendSample = [&](double t_abs, double px, double py,
                                        double vx, double vy, double ax, double ay)
                {
                    if (!out_traj.points.empty())
                    {
                        const auto &prev = out_traj.points.back();
                        curr_s += std::hypot(px - prev.x, py - prev.y);
                    }
                    const double speed = std::hypot(vx, vy);
                    if (speed > 1e-3)
                    {
                        last_theta = std::atan2(vy, vx);
                    }

                    double omega = 0.0;
                    double kappa = 0.0;
                    if (speed > 0.05)
                    {
                        omega = (vx * ay - vy * ax) / (speed * speed);
                        kappa = omega / speed;
                        max_kappa = std::max(max_kappa, std::abs(kappa));
                    }

                    mjnav_core::TrajectoryPoint pt;
                    pt.t = t_abs;
                    pt.s = curr_s;
                    pt.x = px;
                    pt.y = py;
                    pt.theta = last_theta;
                    pt.kappa = kappa;
                    pt.v = speed;
                    pt.omega = omega;
                    pt.ax = ax;
                    pt.ay = ay;
                    pt.direction = 1;
                    out_traj.points.push_back(pt);
                };

                // 1) 压入起点 t = 0
                const double ax0 = (results.size() > 1)
                                       ? node_pool_[static_cast<std::size_t>(results[1])].ax
                                       : shot.beta_x;
                const double ay0 = (results.size() > 1)
                                       ? node_pool_[static_cast<std::size_t>(results[1])].ay
                                       : shot.beta_y;
                appendSample(0.0, start_pose.x, start_pose.y, start_vx, start_vy, ax0, ay0);

                // 2) 离散匀加速树各段采样
                for (std::size_t k = 1; k < results.size(); ++k)
                {
                    const KinoNode &prev_node = node_pool_[static_cast<std::size_t>(results[k - 1])];
                    const KinoNode &seg_node = node_pool_[static_cast<std::size_t>(results[k])];
                    const int n_sub =
                        std::max(1, static_cast<int>(std::ceil(seg_node.tau / kSampleDt)));
                    for (int j = 1; j <= n_sub; ++j)
                    {
                        const double dt =
                            seg_node.tau * (static_cast<double>(j) / static_cast<double>(n_sub));
                        const double px =
                            prev_node.px + prev_node.vx * dt + 0.5 * seg_node.ax * dt * dt;
                        const double py =
                            prev_node.py + prev_node.vy * dt + 0.5 * seg_node.ay * dt * dt;
                        const double vx = prev_node.vx + seg_node.ax * dt;
                        const double vy = prev_node.vy + seg_node.ay * dt;
                        appendSample(curr_t + dt, px, py, vx, vy, seg_node.ax, seg_node.ay);
                    }
                    curr_t += seg_node.tau;
                }

                // 3) 末尾 OBVP 解析直连段采样
                if (shot.optimal_time > 1e-9)
                {
                    const int n_sub =
                        std::max(1, static_cast<int>(std::ceil(shot.optimal_time / kSampleDt)));
                    for (int j = 1; j <= n_sub; ++j)
                    {
                        const double dt = shot.optimal_time *
                                          (static_cast<double>(j) / static_cast<double>(n_sub));
                        double px = 0.0, py = 0.0, vx = 0.0, vy = 0.0, ax = 0.0, ay = 0.0;
                        shot.evaluate(dt, px, py, vx, vy, ax, ay);
                        appendSample(curr_t + dt, px, py, vx, vy, ax, ay);
                    }
                    curr_t += shot.optimal_time;
                }

                if (std::hypot(goal_vx, goal_vy) <= 1e-3 && !out_traj.points.empty())
                {
                    out_traj.points.back().theta = goal_pose.theta;
                }
                out_traj.total_duration = curr_t;
                out_traj.total_length = curr_s;

                if (metrics != nullptr)
                {
                    const auto t1 = std::chrono::steady_clock::now();
                    metrics->compute_time_ms =
                        std::chrono::duration<double, std::milli>(t1 - t0).count();
                    metrics->expanded_nodes = expanded;
                    metrics->path_length = curr_s;
                    metrics->max_curvature = max_kappa;
                    metrics->success = true;
                }

                return true;
            }
            else
            {
                return false;
            }
        }
        else
        {
            return false;
        }
    }
}