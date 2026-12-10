#include <mujoco/mujoco.h>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <fstream>
#include <limits>
#include <sstream>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include <geometry_msgs/msg/pose_stamped.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <nav_msgs/msg/path.hpp>
#include <rclcpp/rclcpp.hpp>

namespace
{

  struct NpyArray2D
  {
    int rows{0};
    int cols{0};
    std::vector<double> data;
  };

  NpyArray2D loadNpy2D(const std::string &path)
  {
    std::ifstream file(path, std::ios::binary);
    if (!file.is_open())
    {
      throw std::runtime_error("Cannot open .npy file: " + path);
    }

    char magic[6];
    file.read(magic, 6);
    if (std::memcmp(magic, "\x93NUMPY", 6) != 0)
    {
      throw std::runtime_error("Invalid .npy magic header: " + path);
    }

    uint8_t maj = 0, min = 0;
    file.read(reinterpret_cast<char *>(&maj), 1);
    file.read(reinterpret_cast<char *>(&min), 1);
    uint32_t hlen = 0;
    if (maj == 1)
    {
      uint16_t l16 = 0;
      file.read(reinterpret_cast<char *>(&l16), 2);
      hlen = l16;
    }
    else
    {
      file.read(reinterpret_cast<char *>(&hlen), 4);
    }

    std::string header(hlen, '\0');
    file.read(&header[0], static_cast<std::streamsize>(hlen));

    const size_t spos = header.find("'shape'");
    const size_t lp = header.find('(', spos);
    const size_t rp = header.find(')', lp);
    if (spos == std::string::npos || lp == std::string::npos || rp == std::string::npos)
    {
      throw std::runtime_error("Malformed .npy shape in " + path);
    }
    std::string shape_str = header.substr(lp + 1, rp - lp - 1);
    for (char &c : shape_str)
    {
      if (c == ',')
        c = ' ';
    }

    NpyArray2D out;
    std::istringstream iss(shape_str);
    if (!(iss >> out.rows >> out.cols) || out.rows <= 0 || out.cols <= 0)
    {
      throw std::runtime_error("Expected 2D .npy shape in " + path + ", got: " + shape_str);
    }

    const size_t dpos = header.find("'descr'");
    const size_t q1 = header.find('\'', dpos + 7);
    const size_t q2 = header.find('\'', q1 + 1);
    if (dpos == std::string::npos || q1 == std::string::npos || q2 == std::string::npos)
    {
      throw std::runtime_error("Malformed .npy descr in " + path);
    }
    const std::string descr = header.substr(q1 + 1, q2 - q1 - 1);

    const size_t n = static_cast<size_t>(out.rows) * static_cast<size_t>(out.cols);
    out.data.resize(n, 0.0);

    if (descr == "|b1" || descr == "|u1")
    {
      std::vector<uint8_t> buf(n);
      file.read(reinterpret_cast<char *>(buf.data()), static_cast<std::streamsize>(n));
      for (size_t i = 0; i < n; ++i)
        out.data[i] = static_cast<double>(buf[i]);
    }
    else if (descr == "|i1")
    {
      std::vector<int8_t> buf(n);
      file.read(reinterpret_cast<char *>(buf.data()), static_cast<std::streamsize>(n));
      for (size_t i = 0; i < n; ++i)
        out.data[i] = static_cast<double>(buf[i]);
    }
    else if (descr == "<i4")
    {
      std::vector<int32_t> buf(n);
      file.read(reinterpret_cast<char *>(buf.data()), static_cast<std::streamsize>(n * 4));
      for (size_t i = 0; i < n; ++i)
        out.data[i] = static_cast<double>(buf[i]);
    }
    else if (descr == "<i8")
    {
      std::vector<int64_t> buf(n);
      file.read(reinterpret_cast<char *>(buf.data()), static_cast<std::streamsize>(n * 8));
      for (size_t i = 0; i < n; ++i)
        out.data[i] = static_cast<double>(buf[i]);
    }
    else if (descr == "<f4")
    {
      std::vector<float> buf(n);
      file.read(reinterpret_cast<char *>(buf.data()), static_cast<std::streamsize>(n * 4));
      for (size_t i = 0; i < n; ++i)
        out.data[i] = static_cast<double>(buf[i]);
    }
    else if (descr == "<f8")
    {
      file.read(reinterpret_cast<char *>(out.data.data()), static_cast<std::streamsize>(n * 8));
    }
    else
    {
      throw std::runtime_error("Unsupported .npy dtype '" + descr + "' in " + path);
    }

    return out;
  }

} // namespace

// Publishes latched /map (OccupancyGrid) and optional /barn_reference_path (nav_msgs/Path)
// aligned with BARN mjcf_worlds, BARN .npy files, or world_demo.xml.
class BarnMapNode : public rclcpp::Node
{
public:
  BarnMapNode() : Node("barn_map_node")
  {
    const std::string world_xml = declare_parameter<std::string>("world_xml", "");
    const std::string npy_path = declare_parameter<std::string>("barn_npy", "");
    const std::string path_npy = declare_parameter<std::string>("barn_path_npy", "");
    const double resolution = declare_parameter<double>("resolution", 0.05);
    const double padding = declare_parameter<double>("padding", 1.5);

    const double cell_size = declare_parameter<double>("cell_size", 0.15);
    const int upsample = declare_parameter<int>("upsample_factor", 3);
    const double origin_x = declare_parameter<double>("origin_x", -2.25);
    const double origin_y = declare_parameter<double>("origin_y", 0.0);

    nav_msgs::msg::OccupancyGrid msg;
    std::string map_source;
    if (!world_xml.empty())
    {
      msg = rasterizeMjcfWorld(world_xml, npy_path, resolution, padding);
      map_source = world_xml;
    }
    else if (!npy_path.empty())
    {
      msg = loadBarnNpy(npy_path, cell_size, upsample, origin_x, origin_y);
      map_source = npy_path;
    }
    else
    {
      msg = buildDemoGrid();
      map_source = "world_demo.xml (built-in)";
    }

    auto qos = rclcpp::QoS(rclcpp::KeepLast(1)).transient_local().reliable();
    map_pub_ = create_publisher<nav_msgs::msg::OccupancyGrid>("/map", qos);
    msg.header.stamp = rclcpp::Time(0, 0, RCL_ROS_TIME);
    map_pub_->publish(msg);

    RCLCPP_INFO(get_logger(), "Published /map (%ux%u @ %.3fm, origin=[%.2f, %.2f]) from %s",
                msg.info.width, msg.info.height, msg.info.resolution,
                msg.info.origin.position.x, msg.info.origin.position.y, map_source.c_str());

    if (!path_npy.empty())
    {
      ref_path_pub_ = create_publisher<nav_msgs::msg::Path>("/barn_reference_path", qos);
      nav_msgs::msg::Path ref_path = loadBarnPathNpy(path_npy, cell_size);
      ref_path_pub_->publish(ref_path);
      RCLCPP_INFO(get_logger(), "Published /barn_reference_path (%zu poses) from %s",
                  ref_path.poses.size(), path_npy.c_str());
    }
  }

private:
  static nav_msgs::msg::OccupancyGrid buildDemoGrid()
  {
    nav_msgs::msg::OccupancyGrid g;
    g.header.frame_id = "map";
    g.info.resolution = 0.05f;
    g.info.width = 160;
    g.info.height = 80;
    g.info.origin.position.x = -1.0;
    g.info.origin.position.y = -2.0;
    g.info.origin.orientation.w = 1.0;
    g.data.assign(static_cast<size_t>(g.info.width) * g.info.height, 0);

    auto addCircle = [&](double cx, double cy, double r)
    {
      for (uint32_t y = 0; y < g.info.height; ++y)
      {
        for (uint32_t x = 0; x < g.info.width; ++x)
        {
          const double wx = g.info.origin.position.x + (x + 0.5) * g.info.resolution;
          const double wy = g.info.origin.position.y + (y + 0.5) * g.info.resolution;
          if (std::hypot(wx - cx, wy - cy) <= r)
          {
            g.data[static_cast<size_t>(y) * g.info.width + x] = 100;
          }
        }
      }
    };
    addCircle(1.5, 0.35, 0.22);
    addCircle(2.8, -0.30, 0.25);
    addCircle(4.2, 0.20, 0.22);
    return g;
  }

  static nav_msgs::msg::OccupancyGrid rasterizeMjcfWorld(const std::string &world_xml,
                                                         const std::string &barn_npy,
                                                         double resolution,
                                                         double padding)
  {
    char err[1024] = {0};
    mjModel *m = mj_loadXML(world_xml.c_str(), nullptr, err, sizeof(err));
    if (!m)
    {
      throw std::runtime_error("barn_map_node mj_loadXML failed for '" + world_xml + "': " + err);
    }

    int cyl_count = 0;
    double min_x = 0.0, max_x = 0.0, min_y = 0.0, max_y = 0.0;
    bool has_obs = false;

    for (int g = 0; g < m->ngeom; ++g)
    {
      if (m->geom_bodyid[g] != 0 || m->geom_type[g] == mjGEOM_PLANE)
        continue;
      const double gx = m->geom_pos[3 * g + 0];
      const double gy = m->geom_pos[3 * g + 1];
      const double r =
          (m->geom_type[g] == mjGEOM_BOX)
              ? std::hypot(m->geom_size[3 * g + 0], m->geom_size[3 * g + 1])
              : m->geom_size[3 * g + 0];
      if (!has_obs)
      {
        min_x = gx - r;
        max_x = gx + r;
        min_y = gy - r;
        max_y = gy + r;
        has_obs = true;
      }
      else
      {
        min_x = std::min(min_x, gx - r);
        max_x = std::max(max_x, gx + r);
        min_y = std::min(min_y, gy - r);
        max_y = std::max(max_y, gy + r);
      }
      if (m->geom_type[g] == mjGEOM_CYLINDER)
      {
        ++cyl_count;
      }
    }

    const bool is_barn = has_obs && cyl_count >= 50 && min_x >= -4.7 && max_x <= 0.2 &&
                         min_y >= -0.1 && max_y <= 9.8;

    // Ensure robot origin (0, 0) or BARN goal zone is covered by /map.
    if (!has_obs)
    {
      min_x = -2.0;
      max_x = 2.0;
      min_y = -2.0;
      max_y = 2.0;
    }
    else if (is_barn)
    {
      min_x = std::min(min_x, -4.5);
      max_x = std::max(max_x, 0.0);
      min_y = std::min(min_y, 0.0);
      max_y = std::max(max_y, 10.5);
    }
    else
    {
      min_x = std::min(min_x, -0.5);
      max_x = std::max(max_x, 0.5);
      min_y = std::min(min_y, -0.5);
      max_y = std::max(max_y, 0.5);
    }

    const double res = std::max(0.01, resolution);
    const double ox = min_x - padding;
    const double oy = min_y - padding;
    const double span_x = (max_x + padding) - ox;
    const double span_y = (max_y + padding) - oy;

    nav_msgs::msg::OccupancyGrid grid;
    grid.header.frame_id = "map";
    grid.info.resolution = static_cast<float>(res);
    grid.info.width = static_cast<uint32_t>(std::ceil(span_x / res));
    grid.info.height = static_cast<uint32_t>(std::ceil(span_y / res));
    grid.info.origin.position.x = ox;
    grid.info.origin.position.y = oy;
    grid.info.origin.orientation.w = 1.0;
    grid.data.assign(static_cast<size_t>(grid.info.width) * grid.info.height, 0);

    const int W = static_cast<int>(grid.info.width);
    const int H = static_cast<int>(grid.info.height);

    for (int g = 0; g < m->ngeom; ++g)
    {
      if (m->geom_bodyid[g] != 0 || m->geom_type[g] == mjGEOM_PLANE)
        continue;

      const double gx = m->geom_pos[3 * g + 0];
      const double gy = m->geom_pos[3 * g + 1];
      const double sx = m->geom_size[3 * g + 0];
      const double sy = m->geom_size[3 * g + 1];

      if (m->geom_type[g] == mjGEOM_CYLINDER || m->geom_type[g] == mjGEOM_SPHERE ||
          m->geom_type[g] == mjGEOM_CAPSULE)
      {
        const int x0 = std::max(0, static_cast<int>(std::floor((gx - sx - ox) / res)));
        const int x1 = std::min(W - 1, static_cast<int>(std::floor((gx + sx - ox) / res)));
        const int y0 = std::max(0, static_cast<int>(std::floor((gy - sx - oy) / res)));
        const int y1 = std::min(H - 1, static_cast<int>(std::floor((gy + sx - oy) / res)));
        for (int iy = y0; iy <= y1; ++iy)
        {
          const double wy = oy + (iy + 0.5) * res;
          for (int ix = x0; ix <= x1; ++ix)
          {
            const double wx = ox + (ix + 0.5) * res;
            if (std::hypot(wx - gx, wy - gy) <= sx)
            {
              grid.data[static_cast<size_t>(iy) * W + ix] = 100;
            }
          }
        }
      }
      else if (m->geom_type[g] == mjGEOM_BOX)
      {
        const double qw = m->geom_quat[4 * g + 0];
        const double qx = m->geom_quat[4 * g + 1];
        const double qy = m->geom_quat[4 * g + 2];
        const double qz = m->geom_quat[4 * g + 3];
        const double yaw =
            std::atan2(2.0 * (qw * qz + qx * qy), 1.0 - 2.0 * (qy * qy + qz * qz));
        const double c = std::cos(yaw);
        const double s = std::sin(yaw);
        const double bound = std::hypot(sx, sy);

        const int x0 = std::max(0, static_cast<int>(std::floor((gx - bound - ox) / res)));
        const int x1 = std::min(W - 1, static_cast<int>(std::floor((gx + bound - ox) / res)));
        const int y0 = std::max(0, static_cast<int>(std::floor((gy - bound - oy) / res)));
        const int y1 = std::min(H - 1, static_cast<int>(std::floor((gy + bound - oy) / res)));
        for (int iy = y0; iy <= y1; ++iy)
        {
          const double wy = oy + (iy + 0.5) * res;
          for (int ix = x0; ix <= x1; ++ix)
          {
            const double wx = ox + (ix + 0.5) * res;
            const double dx = wx - gx;
            const double dy = wy - gy;
            const double lx = c * dx + s * dy;
            const double ly = -s * dx + c * dy;
            if (std::abs(lx) <= sx && std::abs(ly) <= sy)
            {
              grid.data[static_cast<size_t>(iy) * W + ix] = 100;
            }
          }
        }
      }
    }

    mj_deleteModel(m);

    // For BARN worlds, also fill solid obstacle interiors from grid_i.npy if provided.
    if (is_barn && !barn_npy.empty())
    {
      const NpyArray2D arr = loadNpy2D(barn_npy);
      constexpr double kBarnCell = 0.15;
      constexpr double kBarnOx = -4.5;
      constexpr double kBarnOy = 5.1;
      for (int r = 0; r < arr.rows; ++r)
      {
        for (int c = 0; c < arr.cols; ++c)
        {
          if (arr.data[static_cast<size_t>(r) * arr.cols + c] > 0.5)
          {
            const double cx = kBarnOx + (r + 0.5) * kBarnCell;
            const double cy = kBarnOy + (c + 0.5) * kBarnCell;
            const int x0 =
                std::max(0, static_cast<int>(std::floor((cx - 0.5 * kBarnCell - ox) / res)));
            const int x1 =
                std::min(W - 1, static_cast<int>(std::floor((cx + 0.5 * kBarnCell - ox) / res)));
            const int y0 =
                std::max(0, static_cast<int>(std::floor((cy - 0.5 * kBarnCell - oy) / res)));
            const int y1 =
                std::min(H - 1, static_cast<int>(std::floor((cy + 0.5 * kBarnCell - oy) / res)));
            for (int iy = y0; iy <= y1; ++iy)
            {
              const double wy = oy + (iy + 0.5) * res;
              for (int ix = x0; ix <= x1; ++ix)
              {
                const double wx = ox + (ix + 0.5) * res;
                if (std::abs(wx - cx) <= 0.5 * kBarnCell &&
                    std::abs(wy - cy) <= 0.5 * kBarnCell)
                {
                  grid.data[static_cast<size_t>(iy) * W + ix] = 100;
                }
              }
            }
          }
        }
      }
    }

    return grid;
  }

  static nav_msgs::msg::OccupancyGrid loadBarnNpy(const std::string &path,
                                                  double cell_size,
                                                  int upsample,
                                                  double origin_x,
                                                  double origin_y)
  {
    const NpyArray2D arr = loadNpy2D(path);
    const int scale = std::max(1, upsample);
    nav_msgs::msg::OccupancyGrid g;
    g.header.frame_id = "map";
    g.info.resolution = static_cast<float>(cell_size / scale);
    g.info.width = static_cast<uint32_t>(arr.cols * scale);
    g.info.height = static_cast<uint32_t>(arr.rows * scale);
    g.info.origin.position.x = origin_x;
    g.info.origin.position.y = origin_y;
    g.info.origin.orientation.w = 1.0;
    g.data.resize(static_cast<size_t>(g.info.width) * g.info.height, 0);

    for (uint32_t y = 0; y < g.info.height; ++y)
    {
      for (uint32_t x = 0; x < g.info.width; ++x)
      {
        const double val =
            arr.data[static_cast<size_t>(y / scale) * arr.cols + static_cast<size_t>(x / scale)];
        g.data[static_cast<size_t>(y) * g.info.width + x] = (val > 0.5) ? 100 : 0;
      }
    }
    return g;
  }

  static nav_msgs::msg::Path loadBarnPathNpy(const std::string &path_npy, double cell_size)
  {
    const NpyArray2D arr = loadNpy2D(path_npy);
    if (arr.cols != 2)
    {
      throw std::runtime_error("Expected (N, 2) path array in " + path_npy);
    }

    constexpr double kBarnOx = -4.5;
    constexpr double kBarnOy = 5.1;

    std::vector<std::pair<double, double>> pts;
    pts.reserve(static_cast<size_t>(arr.rows));
    for (int i = 0; i < arr.rows; ++i)
    {
      const double r = arr.data[static_cast<size_t>(i) * 2 + 0];
      const double c = arr.data[static_cast<size_t>(i) * 2 + 1];
      const double wx = kBarnOx + (r + 0.5) * cell_size;
      const double wy = kBarnOy + (c + 0.5) * cell_size;
      if (pts.empty() || std::hypot(wx - pts.back().first, wy - pts.back().second) > 1e-6)
      {
        pts.emplace_back(wx, wy);
      }
    }

    nav_msgs::msg::Path path;
    path.header.stamp = rclcpp::Time(0, 0, RCL_ROS_TIME);
    path.header.frame_id = "map";
    path.poses.reserve(pts.size());

    for (size_t i = 0; i < pts.size(); ++i)
    {
      geometry_msgs::msg::PoseStamped ps;
      ps.header = path.header;
      ps.pose.position.x = pts[i].first;
      ps.pose.position.y = pts[i].second;
      ps.pose.position.z = 0.03;
      double yaw = 0.0;
      if (i + 1 < pts.size())
      {
        yaw = std::atan2(pts[i + 1].second - pts[i].second, pts[i + 1].first - pts[i].first);
      }
      else if (i > 0)
      {
        yaw = std::atan2(pts[i].second - pts[i - 1].second, pts[i].first - pts[i - 1].first);
      }
      ps.pose.orientation.w = std::cos(0.5 * yaw);
      ps.pose.orientation.z = std::sin(0.5 * yaw);
      path.poses.push_back(std::move(ps));
    }
    return path;
  }

  rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr map_pub_;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr ref_path_pub_;
};

int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<BarnMapNode>());
  rclcpp::shutdown();
  return 0;
}
