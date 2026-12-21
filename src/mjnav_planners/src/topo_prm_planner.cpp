#include <mjnav_planners/topo_prm_planner.hpp>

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

        for (size_t i = 0; i < N; i++)
        {
            double px = a.x + (i / N) * (b.x - a.x);
            double py = a.y + (i / N) * (b.y - a.y);

            if (!isPointFree({px, py}))
                return false;
        }
        return true;
    }

    double TopoPrmPlanner::polylineLength(const std::vector<Point2D> &path) noexcept
    {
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
        double total_length = polylineLength(path);
        double rem_length = total_length * std::clamp(normalized_s, 0.0, 1.0);

        for (auto prev = path.begin(), it = std::next(prev); it != path.end(); ++prev, ++it)
        {
            const double dx = prev->x - it->x;
            const double dy = prev->y - it->y;
            double seg = std::hypot(dx, dy);
            if (rem_length < seg)
            {
                double ratio = rem_length / seg;
                double x = prev->x + ratio * dx;
                double y = prev->y + ratio * dy;
                return {x, y};
            }
        }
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

    std::vector<TopoPrmPlanner::Point2D> TopoPrmPlanner::shortcutPath(const std::vector<Point2D> &raw_path) const
    {
        if (raw_path.size() <= 2)
            return raw_path;
        std::vector<Point2D> out;
        out.push_back(raw_path.front());
        std::size_t curr = 0;
        while (curr < raw_path.size() - 1)
        {
            for (std::size_t j = raw_path.size() - 1; j > curr; j--)
            {
                if (isSegmentFree(raw_path[curr], raw_path[j]))
                {
                    out.push_back(raw_path[j]);
                    curr = j;
                    break;
                }
            }
        }
    }
}