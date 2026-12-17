#pragma once

#include <array>
#include <limits>
#include <algorithm>

#include "mjnav_core/base_global_planner.hpp"
#include "mjnav_planners/detail/grid_search_utils.hpp"

namespace mjnav_planners
{

    // 2D 双积分 PMP-OBVP 解析最优连接解: u*(t) = alpha * t + beta, t in [0, optimal_time]
    struct ObvpSolution2D
    {
        bool valid{false};
        double optimal_time{0.0};
        double optimal_cost{std::numeric_limits<double>::infinity()};

        double px0{0.0}, py0{0.0};
        double vx0{0.0}, vy0{0.0};
        double alpha_x{0.0}, alpha_y{0.0};
        double beta_x{0.0}, beta_y{0.0};

        // 在 t in [0, optimal_time] 处精确求值位置、速度、加速度
        void evaluate(double t,
                      double &px, double &py,
                      double &vx, double &vy,
                      double &ax, double &ay) const noexcept;
    };

    // 求解缺三次项一元四次方程 T^4 + p*T^2 + q*T + r = 0 的全部正实根 (> 1e-9)，返回正实根个数 [0..4]
    int solveDepressedQuarticPositive(double p,
                                      double q,
                                      double r,
                                      std::array<double, 4> &out_roots) noexcept;

    // 求解 (p0, v0) -> (pf, vf) 的全局最优 OBVP 轨迹
    ObvpSolution2D solveObvp2D(double px0, double py0,
                               double vx0, double vy0,
                               double pxf, double pyf,
                               double vxf, double vyf,
                               double time_weight_rho) noexcept;

    struct KinodynamicAStarConfig
    {
        double inflation_radius_m{0.22};
        double max_vel_mps{1.5};        // 单轴/合速度上限 v_max
        double max_acc_mps{2.0};       // 单轴/合加速度上限 a_max
        double time_weight_rho{5.0};    // J = \int ||u||^2 dt + rho * T 中的时间权重 rho

        int acc_samples_per_axis{2};    // 每轴离散采样 [-a_max, ..., +a_max] -> (2*N+1)^2 个动作 (N=2 即 5x5=25 个)
        double step_tau_s{0.25};        // 单步前向积分时间步长 tau
        double vel_bin_res_mps{0.40};   // 4D 状态剪枝的速度分桶分辨率
        double check_dt_s{0.03};        // 动力学与碰撞密集校验时间步长

        double tie_breaker{1.0001};     // 启发式微破平因子 (1 + 1e-4)
        double shot_max_dist_m{4.0};    // 触发 OBVP 解析直连终点的距离阈值
        int shot_interval{8};           // 每弹出 N 个节点尝试一次 OBVP Shot
        std::size_t max_expansions{60000};
    };

    class KinodynamicAStarPlanner final
        : public mjnav_core::BaseGlobalPlanner<KinodynamicAStarPlanner>
    {
    public:
        explicit KinodynamicAStarPlanner(const KinodynamicAStarConfig &cfg = {}):cfg_(cfg){};

        std::string nameImpl() const { return "KinodynamicAStar"; }

        void setMapImpl(const mjnav_core::GridMapView &map)
        {
            grid_.setMap(map,cfg_.inflation_radius_m);
        }

        // CRTP 标准零初末速度规划接口
        bool planImpl(const mjnav_core::Pose2D &start,
                      const mjnav_core::Pose2D &goal,
                      std::vector<mjnav_core::Pose2D> &out_path,
                      mjnav_core::PlanMetrics *metrics = nullptr);

        // 带任意非零初末速度的完整动力学相空间规划接口（支持重规划热启动！）
        bool planKinodynamic(const mjnav_core::Pose2D &start_pose,
                             double start_vx, double start_vy,
                             const mjnav_core::Pose2D &goal_pose,
                             double goal_vx, double goal_vy,
                             mjnav_core::Trajectory &out_traj,
                             mjnav_core::PlanMetrics *metrics = nullptr);

        const KinodynamicAStarConfig &config() const noexcept { return cfg_; }

    private:
        struct StateKey4D
        {
            int32_t gx{0};
            int32_t gy{0};
            int16_t ivx{0};
            int16_t ivy{0};
            bool operator==(const StateKey4D &o) const noexcept
            {
                return gx == o.gx && gy == o.gy && ivx == o.ivx && ivy == o.ivy;
            }
        };

        struct StateKeyHash
        {
            std::size_t operator()(const StateKey4D &k) const noexcept;
        };

        struct KinoNode
        {
            StateKey4D key{};
            double px{0.0}, py{0.0};
            double vx{0.0}, vy{0.0};
            double ax{0.0}, ay{0.0}; // 从父节点到达本节点施加的常值加速度
            double tau{0.0};         // 该段持续时间
            double g{std::numeric_limits<double>::infinity()};
            double f{std::numeric_limits<double>::infinity()};
            int parent{-1};
            int heap_pos{-1};
            bool closed{false};

            KinoNode(double wx, double wy, double vx, double vy):px(wx),py(wy),vx(vx),vy(vy)
            {
                 
            }
        };

        bool isWorldPosFree(double wx, double wy) const noexcept;
        bool isObvpDynamicallyAndCollisionFree(const ObvpSolution2D &sol) const noexcept;
        bool higherPriority(int lhs, int rhs) const noexcept;
        void swapHeapEntries(std::size_t a, std::size_t b) noexcept;
        void pushOrDecrease(int node_idx);
        int popOpen() noexcept;

        KinodynamicAStarConfig cfg_;
        detail::InflatedGrid grid_;
        std::vector<KinoNode> node_pool_;
        std::vector<int> open_heap_;
        
    };

} // namespace mjnav_planners