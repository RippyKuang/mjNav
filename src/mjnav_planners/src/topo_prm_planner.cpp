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

    void TopoPrmPlanner::discretize(const std::vector<Point2D> &in_pts, std::vector<Point2D> &out_pts) const
    {
        const double step = cfg_.output_step_m;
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
                const int N = static_cast<int>(std::floor(dist / step));
                const double inv_N = 1. / static_cast<double>(N);
                double ratio = 0;
                for (int i = 1; i < N; i++)
                {
                    ratio += inv_N;
                    double x = prev->x + ratio * dx;
                    double y = prev->y + ratio * dy;
                    out_pts.emplace_back(x, y);
                }
                Point2D last = out_pts.back();
                if ((it->x - last.x) * (it->x - last.x) + (it->y - last.y) * (it->y - last.y) > 1e-4)
                {
                    out_pts.push_back(*it);
                }
            }
        }
    }

    std::vector<TopoPrmPlanner::Point2D> TopoPrmPlanner::shortcutPath(const std::vector<Point2D> &raw_path) const
    {

        if (raw_path.size() <= 2)
            return raw_path;
        std::vector<Point2D> fine_pts;
        std::vector<Point2D> out;
        discretize(raw_path, fine_pts);
        out.push_back(fine_pts.front());

        std::size_t curr = 0;
        while (curr < fine_pts.size() - 1)
        {
            for (std::size_t j = fine_pts.size() - 1; j > curr; j--)
            {
                if (isSegmentFree(fine_pts[curr], fine_pts[j]))
                {
                    out.push_back(fine_pts[j]);
                    curr = j;
                    break;
                }
            }
        }

        return out;
    }
}