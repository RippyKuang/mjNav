#include <mjnav_planners/topo_prm_planner.hpp>
#include <chrono>
#include <random>

namespace mjnav_planners
{

    bool TopoPrmPlanner::isPointFree(const Point2D &p) const noexcept
    {
        int gx, gy;
        return grid_.map().worldToGrid(p.x, p.y, gx, gy) && grid_.isFree(gx, gy);
    }

    bool TopoPrmPlanner::isSegmentFree(const Point2D &a, const Point2D &b) const noexcept
    {
        double dist = std::hypot(b.x - a.x, b.y - a.y);
        double step = 0.5 * grid_.map().resolution;
        int N = std::max(1, static_cast<int>(std::ceil(dist / step)));

        for (int i = 0; i <= N; ++i)
        {
            const double alpha = static_cast<double>(i) / static_cast<double>(N);
            const double px = a.x + alpha * (b.x - a.x);
            const double py = a.y + alpha * (b.y - a.y);
            if (!isPointFree({px, py}))
                return false;
        }
        return true;
    }

    double TopoPrmPlanner::polylineLength(const std::vector<Point2D> &path) noexcept
    {
        if (path.size() < 2)
            return 0.0;
        double length = 0.0;
        for (auto prev = path.begin(), it = std::next(prev);
             it != path.end(); ++prev, ++it)
        {
            length += std::hypot(prev->x - it->x, prev->y - it->y);
        }
        return length;
    }

    TopoPrmPlanner::Point2D TopoPrmPlanner::sampleAlongPolyline(const std::vector<Point2D> &path,
                                                                double normalized_s) noexcept
    {
        if (path.empty())
            return {};
        if (path.size() == 1)
            return path.front();
        double total_length = polylineLength(path);
        double rem_length = total_length * std::clamp(normalized_s, 0.0, 1.0);

        for (auto prev = path.begin(), it = std::next(prev); it != path.end(); ++prev, ++it)
        {
            const double dx = it->x - prev->x;
            const double dy = it->y - prev->y;
            double seg = std::hypot(dx, dy);
            if (rem_length < seg)
            {
                double ratio = rem_length / seg;
                double x = prev->x + ratio * dx;
                double y = prev->y + ratio * dy;
                return {x, y};
            }
            rem_length -= seg;
        }
        return path.back();
    }

    bool TopoPrmPlanner::isSameTopology(const std::vector<Point2D> &path_a,
                                        const std::vector<Point2D> &path_b) const noexcept
    {
        const int M = std::max(4, cfg_.uvd_check_samples);
        for (int k = 1; k < M; k++)
        {
            double alpha = static_cast<double>(k) / static_cast<double>(M);
            Point2D pa = sampleAlongPolyline(path_a, alpha);
            Point2D pb = sampleAlongPolyline(path_b, alpha);
            if (!isSegmentFree(pa, pb))
                return false;
        }

        return true;
    }

    void TopoPrmPlanner::discretize(const std::vector<Point2D> &in_pts, std::vector<Point2D> &out_pts, double step)
    {
        out_pts.push_back(in_pts.front());
        for (auto prev = in_pts.begin(), it = next(prev); it != in_pts.end(); ++prev, ++it)
        {
            const double dx = it->x - prev->x;
            const double dy = it->y - prev->y;
            const double dist = std::hypot(dx, dy);
            if (dist < step)
            {
                out_pts.push_back(*it);
                continue;
            }
            else
            {
                const int N = static_cast<int>(std::ceil(dist / step));
                const double inv_N = 1. / static_cast<double>(N);
                double ratio = 0;
                for (int i = 1; i < N; i++)
                {
                    ratio += inv_N;
                    double x = prev->x + ratio * dx;
                    double y = prev->y + ratio * dy;
                    out_pts.push_back({x, y});
                }
                out_pts.push_back(*it);
            }
        }
    }

    std::vector<TopoPrmPlanner::Point2D> TopoPrmPlanner::shortcutPath(const std::vector<Point2D> &raw_path) const
    {

        if (raw_path.size() <= 2)
            return raw_path;
        std::vector<Point2D> fine_pts;
        std::vector<Point2D> out;
        discretize(raw_path, fine_pts, cfg_.output_step_m);
        out.push_back(fine_pts.front());

        std::size_t curr = 0;
        while (curr < fine_pts.size() - 1)
        {
            bool advanced = false;
            for (std::size_t j = fine_pts.size() - 1; j > curr; --j)
            {
                if (!isSegmentFree(fine_pts[curr], fine_pts[j]))
                    continue;
                if (j > curr + 1)
                {
                    const std::vector<Point2D> sub(
                        fine_pts.begin() + curr,
                        fine_pts.begin() + j + 1);
                    if (!isSameTopology({fine_pts[curr], fine_pts[j]}, sub))
                        continue;
                }
                out.push_back(fine_pts[j]);
                curr = j;
                advanced = true;
                break;
            }
            if (!advanced)
            {
                out.push_back(fine_pts[++curr]);
            }
        }

        return out;
    }

    std::vector<mjnav_core::Pose2D> TopoPrmPlanner::densifyToPoses(const std::vector<Point2D> &poly,
                                                                   const mjnav_core::Pose2D &start,
                                                                   const mjnav_core::Pose2D &goal,
                                                                   double step_m)
    {
        std::vector<Point2D> out_pts;
        std::vector<mjnav_core::Pose2D> out_pose;
        discretize(poly, out_pts, step_m);
        out_pose.reserve(out_pts.size());
        for (std::size_t i = 0; i < out_pts.size(); ++i)
        {
            const double yaw = (i + 1 < out_pts.size())
                                   ? std::atan2(out_pts[i + 1].y - out_pts[i].y,
                                                out_pts[i + 1].x - out_pts[i].x)
                                   : goal.theta;
            out_pose.push_back({out_pts[i].x, out_pts[i].y, yaw});
        }
        out_pose.front().theta = start.theta;
        out_pose.back().theta = goal.theta;
        return out_pose;
    }

    bool TopoPrmPlanner::planMultiple(const mjnav_core::Pose2D &start,
                                      const mjnav_core::Pose2D &goal,
                                      std::vector<std::vector<mjnav_core::Pose2D>> &out_paths,
                                      mjnav_core::PlanMetrics *metrics)
    {
        out_paths.clear();
        if (metrics != nullptr)
            *metrics = {};
        const auto t0 = std::chrono::steady_clock::now();
        Point2D sp{start.x, start.y}, gp{goal.x, goal.y}, cp{(sp.x + gp.x) / 2, (sp.y + gp.y) / 2};

        if (!isPointFree(sp) || !isPointFree(gp))
            return false;

        std::vector<GraphNode> graph;
        graph.push_back({sp, true, {}});
        graph.push_back({gp, true, {}});
        if (isSegmentFree(sp, gp))
        {
            graph.push_back({cp, false, {0, 1}});
            graph[0].neighbors.push_back(2);
            graph[1].neighbors.push_back(2);
        }

        const double dx = goal.x - start.x;
        const double dy = goal.y - start.y;
        const double dist = std::hypot(dx, dy);
        const double ux = (dist > 1e-6) ? (dx / dist) : 1.0;
        const double uy = (dist > 1e-6) ? (dy / dist) : 0.0;
        const double r_lon = 0.5 * dist + cfg_.roi_longitudinal_pad_m;
        const double r_lat = cfg_.roi_lateral_margin_m;

        std::mt19937 rng(cfg_.rng_seed);
        std::uniform_real_distribution<double> uni(-1.0, 1.0);

        std::vector<int> vis_guards;
        for (int s = 0; s < cfg_.max_sample_num; s++)
        {
            vis_guards.clear();
            const double l_lon = uni(rng) * r_lon;
            const double l_lat = uni(rng) * r_lat;
            const Point2D ps{cp.x + l_lon * ux - l_lat * uy,
                             cp.y + l_lon * uy + l_lat * ux};
            if (!isPointFree(ps))
                continue;
            for (std::size_t i = 0; i < graph.size(); i++)
            {
                if (graph[i].is_guard == true && isSegmentFree(graph[i].pos, ps))
                {
                    vis_guards.push_back(i);
                    if (vis_guards.size() > 2)
                        break;
                }
            }
            if (vis_guards.size() == 0)
            {
                graph.push_back({ps, true, {}});
            }
            if (vis_guards.size() == 2)
            {
                GraphNode &g1 = graph[vis_guards[0]];
                GraphNode &g2 = graph[vis_guards[1]];
                std::vector<Point2D> path1{g1.pos, ps, g2.pos};
                bool distinct = true;
                std::vector<int> shared_neighbors;
                for (auto idx1 : g1.neighbors)
                    for (auto idx2 : g2.neighbors)
                        if (idx1 == idx2)
                            shared_neighbors.push_back(idx2);
                for (auto n : shared_neighbors)
                {
                    std::vector<Point2D> path2{g1.pos, graph[n].pos, g2.pos};
                    if (isSameTopology(path1, path2))
                    {
                        distinct = false;
                        if (polylineLength(path1) < polylineLength(path2))
                        {
                            graph[n].pos = ps;
                        }
                        break;
                    }
                }

                if (distinct)
                {
                    g1.neighbors.push_back(graph.size());
                    g2.neighbors.push_back(graph.size());
                    GraphNode g{ps, false, {}};
                    g.neighbors.push_back(vis_guards[0]);
                    g.neighbors.push_back(vis_guards[1]);
                    graph.push_back(g);
                }
            }
        }

        std::vector<std::vector<Point2D>> raw_paths;
        std::vector<int> vis = {0};
        auto dfs = [&](auto &&self) -> void
        {
            if (static_cast<int>(raw_paths.size()) >= cfg_.max_raw_paths ||
                static_cast<int>(vis.size()) > cfg_.max_dfs_depth)
                return;

            const int cur = vis.back();
            for (int nb : graph[static_cast<std::size_t>(cur)].neighbors)
            {
                if (nb == 1)
                {
                    std::vector<Point2D> p;
                    p.reserve(vis.size() + 1);
                    for (int idx : vis)
                        p.push_back(graph[static_cast<std::size_t>(idx)].pos);
                    p.push_back(graph[1].pos);
                    raw_paths.push_back(std::move(p));
                    if (static_cast<int>(raw_paths.size()) >= cfg_.max_raw_paths)
                        return;
                    continue;
                }
                if (std::find(vis.begin(), vis.end(), nb) != vis.end())
                    continue;

                vis.push_back(nb);
                self(self);
                vis.pop_back();
            }
        };
        dfs(dfs);

        const auto recordMetrics = [&](bool ok, double best_len)
        {
            if (metrics != nullptr)
            {
                const auto t1 = std::chrono::steady_clock::now();
                metrics->compute_time_ms =
                    std::chrono::duration<double, std::milli>(t1 - t0).count();
                metrics->expanded_nodes = graph.size();
                metrics->path_length = ok ? best_len : 0.0;
                metrics->success = ok;
            }
        };
        if (raw_paths.empty())
            return false;

        using Element = std::pair<std::vector<Point2D>, double>;
        std::vector<Element> candidates;
        candidates.reserve(raw_paths.size());
        std::vector<std::vector<Point2D>> uni_polys;
        for (const auto &path : raw_paths)
        {
            std::vector<Point2D> short_poly = shortcutPath(path);
            const double len = polylineLength(short_poly);
            candidates.emplace_back(std::move(short_poly), len);
        }

        std::sort(candidates.begin(), candidates.end(), [](const Element &a, const Element &b)
                  { return a.second < b.second; });
        double min_len = candidates.front().second;
        for (const auto &candi : candidates)
        {
            if (candi.second > min_len * cfg_.max_length_ratio)
                break;
            bool unique = true;
            for (const auto &poly : uni_polys)
                if (isSameTopology(poly, candi.first))
                    unique = false;
            if (unique)
            {
                uni_polys.push_back(candi.first);
                out_paths.push_back(densifyToPoses(candi.first, start, goal, cfg_.output_step_m));
                if (out_paths.size() >= cfg_.max_topo_paths)
                    break;
            }
        }

        const bool ok = !out_paths.empty();
        recordMetrics(ok, min_len);
        return ok;
    }

    bool TopoPrmPlanner::planImpl(const mjnav_core::Pose2D &start,
                                  const mjnav_core::Pose2D &goal,
                                  std::vector<mjnav_core::Pose2D> &out_path,
                                  mjnav_core::PlanMetrics *metrics)
    {
        out_path.clear();
        std::vector<std::vector<mjnav_core::Pose2D>> multi_paths;
        if (!planMultiple(start, goal, multi_paths, metrics) || multi_paths.empty())
        {
            return false;
        }
        out_path = std::move(multi_paths.front());
        return true;
    }

}