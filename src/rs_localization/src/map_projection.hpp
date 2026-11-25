#pragma once
// 点云 → 占据栅格投影
//  1) 局部地面估计：粗栅格(ground_cell)取第 3 低点，再做 ground_window 邻域最小值（抗大型障碍物遮挡地面）
//     → 地面略倾斜 / 不平 / 建图 z 漂移时，不会把远处地面误投成障碍（全局 z 阈值的问题）
//  2) 障碍：相对局部地面高度 ∈ [min_z, max_z] 的点；每格命中数 ≥ min_points 才算占据（去稀疏噪点/动态拖影）
//  3) 去孤立簇：8 邻域连通块 < min_cluster_cells 的占据格删除
//  4) 自由：观测到地面的格 = free，其余 = unknown（-1），free 可再膨胀 free_dilation 格填补稀疏地面
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <limits>
#include <stdexcept>
#include <vector>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <pcl/filters/radius_outlier_removal.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>

namespace rs_localization
{
namespace projection
{
using Cloud = pcl::PointCloud<pcl::PointXYZ>;

struct Projection
{
  double min_z = 0.15;             // 障碍下限：相对局部地面（m）
  double max_z = 1.5;              // 障碍上限：相对局部地面（m）
  double resolution = 0.05;
  double outlier_radius = 0.25;
  int outlier_neighbors = 0;       // >0 启用半径滤波（慢，一般不需要）
  double ground_cell = 0.5;        // 地面估计粗栅格（m）
  int ground_window = 2;           // 地面邻域最小值半径（粗格数），2 → 2.5 m 窗口
  double ground_tolerance = 0.08;  // 离地面此高度内的点视为地面（free）
  int min_points = 3;              // 占据格最少点数
  int min_cluster_cells = 4;       // 小于此大小的孤立占据块删除
  int free_dilation = 1;           // free 向 unknown 膨胀格数
};

inline nav_msgs::msg::OccupancyGrid project(const Cloud & raw, const Projection & p)
{
  if (!(p.resolution > 0.0) || !(p.ground_cell > 0.0)) {
    throw std::invalid_argument("projection resolution and ground_cell must be positive");
  }
  Cloud::ConstPtr cloud_ptr;
  if (p.outlier_neighbors > 0) {
    auto in = pcl::make_shared<Cloud>(raw);
    auto out = pcl::make_shared<Cloud>();
    pcl::RadiusOutlierRemoval<pcl::PointXYZ> filter;
    filter.setInputCloud(in);
    filter.setRadiusSearch(p.outlier_radius);
    filter.setMinNeighborsInRadius(p.outlier_neighbors);
    filter.filter(*out);
    cloud_ptr = out;
  } else {
    cloud_ptr = pcl::make_shared<Cloud>(raw);
  }
  const Cloud & cloud = *cloud_ptr;

  double min_x = std::numeric_limits<double>::max(), min_y = min_x;
  double max_x = std::numeric_limits<double>::lowest(), max_y = max_x;
  size_t finite = 0;
  for (const auto & pt : cloud) {
    if (!std::isfinite(pt.x) || !std::isfinite(pt.y) || !std::isfinite(pt.z)) {continue;}
    ++finite;
    min_x = std::min(min_x, double(pt.x)); max_x = std::max(max_x, double(pt.x));
    min_y = std::min(min_y, double(pt.y)); max_y = std::max(max_y, double(pt.y));
  }
  if (finite == 0) {throw std::runtime_error("No finite points to project");}
  const double res = p.resolution;
  min_x -= 2 * res; min_y -= 2 * res; max_x += 2 * res; max_y += 2 * res;

  // ---------- 1) 局部地面 ----------
  const double gres = p.ground_cell;
  const int gw = static_cast<int>(std::ceil((max_x - min_x) / gres)) + 1;
  const int gh = static_cast<int>(std::ceil((max_y - min_y) / gres)) + 1;
  constexpr float inf = std::numeric_limits<float>::infinity();
  std::vector<std::array<float, 3>> lows(static_cast<size_t>(gw) * gh, {inf, inf, inf});
  auto gidx = [&](double x, double y) {
      const int i = std::min(gw - 1, std::max(0, static_cast<int>((x - min_x) / gres)));
      const int j = std::min(gh - 1, std::max(0, static_cast<int>((y - min_y) / gres)));
      return static_cast<size_t>(j) * gw + i;
    };
  for (const auto & pt : cloud) {
    if (!std::isfinite(pt.z) || !std::isfinite(pt.x) || !std::isfinite(pt.y)) {continue;}
    auto & l = lows[gidx(pt.x, pt.y)];
    float z = pt.z;
    for (auto & v : l) {if (z < v) {std::swap(z, v);}}   // 保持 3 个最低值（升序）
  }
  std::vector<float> cell_ground(lows.size(), inf);
  for (size_t k = 0; k < lows.size(); ++k) {
    const auto & l = lows[k];
    cell_ground[k] = std::isfinite(l[2]) ? l[2] : (std::isfinite(l[1]) ? l[1] : l[0]);
  }
  std::vector<float> ground(cell_ground.size(), inf);
  const int r = std::max(0, p.ground_window);
  for (int j = 0; j < gh; ++j) {
    for (int i = 0; i < gw; ++i) {
      float m = inf;
      for (int dj = -r; dj <= r; ++dj) {
        for (int di = -r; di <= r; ++di) {
          const int ii = i + di, jj = j + dj;
          if (ii < 0 || jj < 0 || ii >= gw || jj >= gh) {continue;}
          m = std::min(m, cell_ground[static_cast<size_t>(jj) * gw + ii]);
        }
      }
      ground[static_cast<size_t>(j) * gw + i] = m;
    }
  }

  // ---------- 2) 细栅格计数 ----------
  const auto width = static_cast<uint64_t>(std::ceil((max_x - min_x) / res));
  const auto height = static_cast<uint64_t>(std::ceil((max_y - min_y) / res));
  if (width * height > 50'000'000ULL) {throw std::runtime_error("Occupancy grid exceeds 50 million cells");}
  const size_t cells = width * height;
  std::vector<uint16_t> hits(cells, 0);
  std::vector<uint8_t> floor_seen(cells, 0);
  for (const auto & pt : cloud) {
    if (!std::isfinite(pt.z) || !std::isfinite(pt.x) || !std::isfinite(pt.y)) {continue;}
    const auto ix = static_cast<uint64_t>((pt.x - min_x) / res);
    const auto iy = static_cast<uint64_t>((pt.y - min_y) / res);
    if (ix >= width || iy >= height) {continue;}
    const double h = pt.z - ground[gidx(pt.x, pt.y)];
    const size_t k = iy * width + ix;
    if (h < p.ground_tolerance) {
      floor_seen[k] = 1;
    } else if (h >= p.min_z && h <= p.max_z && hits[k] < 65535) {
      ++hits[k];
    }
  }
  std::vector<uint8_t> occ(cells, 0);
  for (size_t k = 0; k < cells; ++k) {occ[k] = hits[k] >= std::max(1, p.min_points);}

  // ---------- 3) 去孤立簇 ----------
  if (p.min_cluster_cells > 1) {
    std::vector<uint8_t> visited(cells, 0);
    std::vector<size_t> stack, comp;
    for (size_t s = 0; s < cells; ++s) {
      if (!occ[s] || visited[s]) {continue;}
      stack.assign(1, s); comp.clear(); visited[s] = 1;
      while (!stack.empty()) {
        const size_t k = stack.back(); stack.pop_back(); comp.push_back(k);
        const int64_t x = k % width, y = k / width;
        for (int dy = -1; dy <= 1; ++dy) {
          for (int dx = -1; dx <= 1; ++dx) {
            const int64_t nx = x + dx, ny = y + dy;
            if (nx < 0 || ny < 0 || nx >= int64_t(width) || ny >= int64_t(height)) {continue;}
            const size_t n = ny * width + nx;
            if (occ[n] && !visited[n]) {visited[n] = 1; stack.push_back(n);}
          }
        }
      }
      if (comp.size() < static_cast<size_t>(p.min_cluster_cells)) {
        for (auto k : comp) {occ[k] = 0;}
      }
    }
  }

  // ---------- 4) free 膨胀 ----------
  std::vector<uint8_t> free_cell = floor_seen;
  for (int it = 0; it < p.free_dilation; ++it) {
    std::vector<uint8_t> next = free_cell;
    for (uint64_t y = 1; y + 1 < height; ++y) {
      for (uint64_t x = 1; x + 1 < width; ++x) {
        const size_t k = y * width + x;
        if (free_cell[k]) {continue;}
        if (free_cell[k - 1] || free_cell[k + 1] || free_cell[k - width] || free_cell[k + width]) {next[k] = 1;}
      }
    }
    free_cell.swap(next);
  }

  nav_msgs::msg::OccupancyGrid grid;
  grid.header.frame_id = "map";
  grid.info.resolution = static_cast<float>(res);
  grid.info.width = static_cast<uint32_t>(width);
  grid.info.height = static_cast<uint32_t>(height);
  grid.info.origin.position.x = min_x;
  grid.info.origin.position.y = min_y;
  grid.info.origin.orientation.w = 1.0;
  grid.data.resize(cells);
  size_t occupied = 0;
  for (size_t k = 0; k < cells; ++k) {
    grid.data[k] = occ[k] ? 100 : (free_cell[k] ? 0 : -1);
    occupied += occ[k];
  }
  if (occupied == 0) {throw std::runtime_error("No obstacle cells after projection; check min_z/max_z");}
  return grid;
}
}  // namespace projection
}  // namespace rs_localization
