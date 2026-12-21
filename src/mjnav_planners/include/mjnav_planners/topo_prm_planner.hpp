#pragma once

#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>
#include <algorithm>

#include "mjnav_core/base_global_planner.hpp"
#include "mjnav_planners/detail/grid_search_utils.hpp"

namespace mjnav_planners
{

    struct TopoPrmConfig
    {
        double inflation_radius_m{0.22};
        int max_sample_num{400};       // 最大随机撒点次数
        int max_raw_paths{120};        // DFS 最多收集的原始候选路径数
        int max_dfs_depth{14};         // DFS 最大节点深度（防环路指数发散）
        std::size_t max_topo_paths{4}; // 最终保留的互不同伦（不同走廊）最短路径条数
        double max_length_ratio{2.2};  // 淘汰比最短路径长超过 2.2 倍的绕远废路径

        double roi_lateral_margin_m{3.5};   // 起终点连线两侧采样盒半宽 (m)
        double roi_longitudinal_pad_m{1.5}; // 起终点连线前后采样盒外扩余量 (m)
        int uvd_check_samples{16};          // UVD 同伦横梁采样点数
        double output_step_m{0.10};         // 最终输出路径点加密采样间距 (m)
        uint32_t rng_seed{67};              // 固定随机种子保证规划与测试 100% 确定可复现
    };

    class TopoPrmPlanner final : public mjnav_core::BaseGlobalPlanner<TopoPrmPlanner>
    {
    public:
        explicit TopoPrmPlanner(const TopoPrmConfig &cfg = {}) : cfg_(cfg) {}

        std::string nameImpl() const { return "TopoPRM"; }

        void setMapImpl(const mjnav_core::GridMapView &map)
        {
            grid_.setMap(map, cfg_.inflation_radius_m);
        }

        // CRTP 标准单路径接口（返回第 0 条最短拓扑路径）
        bool planImpl(const mjnav_core::Pose2D &start,
                      const mjnav_core::Pose2D &goal,
                      std::vector<mjnav_core::Pose2D> &out_path,
                      mjnav_core::PlanMetrics *metrics = nullptr);

        // 多同伦路径核心接口：返回至多 max_topo_paths 条互不同伦、按长度升序排列的拉紧加密路径
        bool planMultiple(const mjnav_core::Pose2D &start,
                          const mjnav_core::Pose2D &goal,
                          std::vector<std::vector<mjnav_core::Pose2D>> &out_paths,
                          mjnav_core::PlanMetrics *metrics = nullptr);

        const TopoPrmConfig &config() const noexcept { return cfg_; }

    private:
        struct Point2D
        {
            double x{0.0};
            double y{0.0};
        };

        struct GraphNode
        {
            Point2D pos{};
            bool is_guard{true};
            std::vector<int> neighbors;
        };

        // Step 1: 三个基础几何原语（线段可见性、折线弧长插值与 UVD 同伦等价判定、橡皮筋拉直）
        bool isPointFree(const Point2D &p) const noexcept;
        bool isSegmentFree(const Point2D &a, const Point2D &b) const noexcept;
        static double polylineLength(const std::vector<Point2D> &path) noexcept;
        static Point2D sampleAlongPolyline(const std::vector<Point2D> &path,
                                           double normalized_s) noexcept;
        bool isSameTopology(const std::vector<Point2D> &path_a,
                            const std::vector<Point2D> &path_b) const noexcept;
        std::vector<Point2D> shortcutPath(const std::vector<Point2D> &raw_path) const;
        static void discretize(const std::vector<Point2D> &in_pts, std::vector<Point2D> &out_pts,double step);

        // Step 2: Guard-Connector 稀疏拓扑图构建 + DFS 搜路 + UVD 聚类输出
        static std::vector<mjnav_core::Pose2D> densifyToPoses(const std::vector<Point2D> &poly,
                                                              const mjnav_core::Pose2D &start,
                                                              const mjnav_core::Pose2D &goal,
                                                              double step_m);

        TopoPrmConfig cfg_;
        detail::InflatedGrid grid_;
    };

} // namespace mjnav_planners