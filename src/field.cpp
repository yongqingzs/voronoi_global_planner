// Copyright 2026 Jazzy. Licensed under the Apache License, Version 2.0.
#include "voronoi_global_planner/planner.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <utility>
#include "nav2_costmap_2d/cost_values.hpp"

namespace voronoi_global_planner
{
namespace
{
constexpr double kInfinity = std::numeric_limits<double>::infinity();
struct Transform {std::vector<double> squared; std::vector<int> site;};

// Lower envelope of one-dimensional parabolas. Empty scanlines are allowed.
void transformLine(const std::vector<double> & input, std::vector<double> & output,
  std::vector<int> & nearest, std::vector<int> & sites, std::vector<double> & limits, int n)
{
  int last = -1;
  for (int q = 0; q < n; ++q) {
    if (!std::isfinite(input[q])) {continue;}
    double intersection = -kInfinity;
    while (last >= 0) {
      const int p = sites[last];
      intersection = ((input[q] + double(q) * q) - (input[p] + double(p) * p)) /
        (2.0 * (q - p));
      if (intersection > limits[last]) {break;}
      --last;
    }
    ++last;
    sites[last] = q;
    limits[last] = last == 0 ? -kInfinity : intersection;
    limits[last + 1] = kInfinity;
  }
  int envelope = 0;
  for (int q = 0; q < n; ++q) {
    if (last < 0) {output[q] = kInfinity; nearest[q] = -1; continue;}
    while (envelope < last && limits[envelope + 1] < q) {++envelope;}
    const int p = sites[envelope];
    output[q] = double(q - p) * (q - p) + input[p];
    nearest[q] = p;
  }
}

Transform transform(const std::vector<unsigned char> & seeds, int w, int h,
  const Check & check, bool keep_sites)
{
  const size_t count = size_t(w) * h;
  std::vector<double> intermediate(count);
  std::vector<int> row_sites(keep_sites ? count : 0);
  const int length = std::max(w, h);
  std::vector<double> input(length), output(length), limits(length + 1);
  std::vector<int> nearest(length), sites(length);
  for (int y = 0; y < h; ++y) {
    if (check) {check();}
    for (int x = 0; x < w; ++x) {input[x] = seeds[size_t(y) * w + x] ? 0.0 : kInfinity;}
    const size_t offset = size_t(y) * w;
    transformLine(input, output, nearest, sites, limits, w);
    std::copy_n(output.data(), w, intermediate.data() + offset);
    if (keep_sites) {std::copy_n(nearest.data(), w, row_sites.data() + offset);}
  }
  Transform result{std::vector<double>(count), std::vector<int>(keep_sites ? count : 0, -1)};
  for (int x = 0; x < w; ++x) {
    if (check) {check();}
    for (int y = 0; y < h; ++y) {input[y] = intermediate[size_t(y) * w + x];}
    transformLine(input, output, nearest, sites, limits, h);
    for (int y = 0; y < h; ++y) {
      const size_t i = size_t(y) * w + x;
      result.squared[i] = output[y];
      if (keep_sites && nearest[y] >= 0) {
        result.site[i] = nearest[y] * w + row_sites[size_t(nearest[y]) * w + x];
      }
    }
  }
  return result;
}
}  // namespace

double VoronoiField::clearance(size_t cell) const
{
  return std::max(0.0, obstacleDistance(cell) - resolution_ * std::sqrt(0.5));
}

bool VoronoiField::update(const nav2_costmap_2d::Costmap2D & map, bool allow_unknown,
  const Check & check)
{
  const auto w = map.getSizeInCellsX(), h = map.getSizeInCellsY();
  const auto res = map.getResolution();
  if (w == 0 || h == 0 || !std::isfinite(res) || res <= 0.0 ||
    !std::isfinite(map.getOriginX()) || !std::isfinite(map.getOriginY()) ||
    w > unsigned(std::numeric_limits<int>::max() - 2) ||
    h > unsigned(std::numeric_limits<int>::max() - 2) ||
    (size_t(w) + 2) * (size_t(h) + 2) > size_t(std::numeric_limits<int>::max()))
  {
    throw std::invalid_argument("Invalid or excessively large Voronoi costmap");
  }
  const int pw = w + 2, ph = h + 2;
  const size_t count = size_t(w) * h;
  const auto * costs = map.getCharMap();
  const auto occupied_at = [allow_unknown](unsigned char cost) {
      return cost == nav2_costmap_2d::LETHAL_OBSTACLE ||
             (cost == nav2_costmap_2d::NO_INFORMATION && !allow_unknown);
    };
  if (w == width_ && h == height_ && res == resolution_ &&
    map.getOriginX() == origin_x_ && map.getOriginY() == origin_y_)
  {
    unsigned int y = 0;
    for (; y < h; ++y) {
      if (check) {check();}
      const size_t offset = size_t(y) * w;
      if (!std::equal(costs + offset, costs + offset + w, occupied_.data() + offset,
          [&](unsigned char cost, unsigned char occupied) {return occupied_at(cost) == occupied;}))
      {
        break;
      }
    }
    if (y == h) {return false;}
  }
  // Build transactionally: cancellation must never leave a partially valid cache.
  std::vector<unsigned char> occupied(count);
  std::vector<unsigned char> skeleton(count, 0);
  std::vector<double> obstacles(count);
  {
    std::vector<unsigned char> padded(size_t(pw) * ph, 1);
    for (unsigned int y = 0; y < h; ++y) {
      if (check) {check();}
      const size_t offset = size_t(y) * w;
      auto * row = occupied.data() + offset;
      std::transform(costs + offset, costs + offset + w, row, occupied_at);
      std::copy_n(row, w, padded.data() + size_t(y + 1) * pw + 1);
    }
    const auto edt = transform(padded, pw, ph, check, true);
    for (unsigned int y = 0; y < h; ++y) {
      if (check) {check();}
      for (unsigned int x = 0; x < w; ++x) {
        const size_t i = size_t(y) * w + x, p = size_t(y + 1) * pw + x + 1;
        obstacles[i] = std::sqrt(edt.squared[p]) * res;
        if (occupied[i]) {continue;}
        const int site = edt.site[p], ax = site % pw, ay = site / pw;
        for (int dy = -1; dy <= 1 && !skeleton[i]; ++dy) {
          for (int dx = -1; dx <= 1; ++dx) {
            if (dx == 0 && dy == 0) {continue;}
            const int other = edt.site[size_t(int(y) + 1 + dy) * pw + int(x) + 1 + dx];
            const int bx = other % pw, by = other / pw;
            // Reject adjacent sites on the same wall. Opposing sites indicate
            // a medial-axis ridge; a two-cell envelope needs no fragile thinning.
            const double vx = double(x) + 1 - ax, vy = double(y) + 1 - ay;
            const double ux = double(x) + 1 - bx, uy = double(y) + 1 - by;
            if (double(ax - bx) * (ax - bx) + double(ay - by) * (ay - by) > 4.0 &&
              vx * ux + vy * uy <= 0.0)
            {
              skeleton[i] = 1; break;
            }
          }
        }
      }
    }
  }
  auto to_skeleton = transform(skeleton, w, h, check, false);
  for (size_t i = 0; i < to_skeleton.squared.size(); ++i) {
    if ((i & 4095u) == 0 && check) {check();}
    to_skeleton.squared[i] = std::sqrt(to_skeleton.squared[i]) * res;
  }
  occupied_ = std::move(occupied); skeleton_ = std::move(skeleton);
  obstacle_distance_ = std::move(obstacles);
  skeleton_distance_ = std::move(to_skeleton.squared);
  width_ = w; height_ = h; resolution_ = res;
  origin_x_ = map.getOriginX(); origin_y_ = map.getOriginY();
  ++revision_;
  return true;
}
}  // namespace voronoi_global_planner
