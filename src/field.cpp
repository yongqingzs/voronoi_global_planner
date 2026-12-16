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

// Lower envelope of one-dimensional parabolas. Empty scanlines are allowed.
void transformLine(const std::vector<double> & input, std::vector<int> & nearest, std::vector<int> & sites, std::vector<double> & limits, int n)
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
    if (last < 0) {nearest[q] = -1; continue;}
    while (envelope < last && limits[envelope + 1] < q) {++envelope;}
    nearest[q] = sites[envelope];
  }
}

std::vector<int> nearestSites(const std::vector<unsigned char> & seeds, int w, int h,
  const Check & check)
{
  std::vector<int> labels(size_t(w) * h);
  for (int y = 0; y < h; ++y) {
    if (check) {check();}
    int * row = labels.data() + size_t(y) * w;
    const auto * seed_row = seeds.data() + size_t(y) * w;
    int left = -1;
    for (int x = 0; x < w; ++x) {
      if (seed_row[x]) {left = x;}
      row[x] = left;
    }
    int right = w;
    for (int x = w - 1; x >= 0; --x) {
      if (seed_row[x]) {right = x;}
      if (right < w && (row[x] < 0 || right - x < x - row[x])) {
        row[x] = right;
      }
    }
  }

  // Retain one integer label per cell. Compute horizontal squared distances
  // in double only for the column being processed, then replace the labels.
  const int block_width = std::min(16, w);
  std::vector<int> columns(size_t(block_width) * h);
  std::vector<double> input(h), limits(size_t(h) + 1);
  std::vector<int> nearest(h), sites(h);
  for (int first = 0; first < w; ) {
    const int block = std::min(block_width, w - first);
    for (int y = 0; y < h; ++y) {
      if ((y & 255) == 0 && check) {check();}
      const size_t row = size_t(y) * w + first;
      for (int x = 0; x < block; ++x) {
        columns[size_t(x) * h + y] = labels[row + x];
      }
    }
    for (int x = 0; x < block; ++x) {
      if (check) {check();}
      auto * column = columns.data() + size_t(x) * h;
      for (int y = 0; y < h; ++y) {
        const double delta = double(first + x) - column[y];
        input[y] = column[y] < 0 ? kInfinity : delta * delta;
      }
      transformLine(input, nearest, sites, limits, h);
      for (int y = 0; y < h; ++y) {
        const int row = nearest[y];
        sites[y] = row < 0 ? -1 : row * w + column[row];
      }
      std::copy_n(sites.data(), h, column);
    }
    for (int y = 0; y < h; ++y) {
      if ((y & 255) == 0 && check) {check();}
      const size_t row = size_t(y) * w + first;
      for (int x = 0; x < block; ++x) {
        labels[row + x] = columns[size_t(x) * h + y];
      }
    }
    first += block;
  }
  return labels;
}

double siteDistance(int x, int y, int site_x, int site_y)
{
  const double dx = x - site_x;
  const double dy = y - site_y;
  return std::sqrt(dx * dx + dy * dy);
}
}  // namespace

double VoronoiField::clearance(size_t cell) const
{
  return std::max(0.0, obstacleDistance(cell) - resolution_ * std::sqrt(0.5));
}

bool VoronoiField::matchesGeometry(const nav2_costmap_2d::Costmap2D & map) const
{
  return map.getSizeInCellsX() == width_ && map.getSizeInCellsY() == height_ &&
         map.getResolution() == resolution_ &&
         map.getOriginX() == origin_x_ && map.getOriginY() == origin_y_;
}

void VoronoiField::validateGeometry(const nav2_costmap_2d::Costmap2D & map)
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
}

bool VoronoiField::update(const nav2_costmap_2d::Costmap2D & map, bool allow_unknown,
  const Check & check)
{
  validateGeometry(map);
  const auto w = map.getSizeInCellsX(), h = map.getSizeInCellsY();
  const auto res = map.getResolution();
  const int pw = w + 2, ph = h + 2;
  const size_t count = size_t(w) * h;
  const auto * costs = map.getCharMap();
  const auto occupied_at = [allow_unknown](unsigned char cost) {
      return cost == nav2_costmap_2d::LETHAL_OBSTACLE ||
             (cost == nav2_costmap_2d::NO_INFORMATION && !allow_unknown);
    };
  if (matchesGeometry(map))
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
  std::vector<float> obstacles(count);
  {
    std::vector<unsigned char> padded(size_t(pw) * ph, 1);
    for (unsigned int y = 0; y < h; ++y) {
      if (check) {check();}
      const size_t offset = size_t(y) * w;
      auto * row = occupied.data() + offset;
      std::transform(costs + offset, costs + offset + w, row, occupied_at);
      std::copy_n(row, w, padded.data() + size_t(y + 1) * pw + 1);
    }
    const auto nearest = nearestSites(padded, pw, ph, check);
    for (unsigned int y = 0; y < h; ++y) {
      if (check) {check();}
      for (unsigned int x = 0; x < w; ++x) {
        const size_t i = size_t(y) * w + x, p = size_t(y + 1) * pw + x + 1;
        if (occupied[i]) {continue;}
        const int site = nearest[p], ax = site % pw, ay = site / pw;
        const double distance = siteDistance(x + 1, y + 1, ax, ay);
        const float rounded = static_cast<float>(distance);
        // Preserve the conservative clearance bound after quantization.
        obstacles[i] = rounded > distance ? std::nextafter(rounded, 0.0f) : rounded;
        for (int dy = -1; dy <= 1 && !skeleton[i]; ++dy) {
          for (int dx = -1; dx <= 1; ++dx) {
            if (dx == 0 && dy == 0) {continue;}
            const int other = nearest[size_t(int(y) + 1 + dy) * pw + int(x) + 1 + dx];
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
  const auto to_skeleton = nearestSites(skeleton, w, h, check);
  std::vector<float> skeleton_distance(count);
  for (unsigned int y = 0; y < h; ++y) {
    if (check) {check();}
    for (unsigned int x = 0; x < w; ++x) {
      const size_t i = size_t(y) * w + x;
      const int site = to_skeleton[i];
      skeleton_distance[i] = site < 0 ? std::numeric_limits<float>::infinity() :
        static_cast<float>(siteDistance(x, y, site % int(w), site / int(w)));
    }
  }
  occupied_ = std::move(occupied); skeleton_ = std::move(skeleton);
  obstacle_distance_ = std::move(obstacles);
  skeleton_distance_ = std::move(skeleton_distance);
  width_ = w; height_ = h; resolution_ = res;
  origin_x_ = map.getOriginX(); origin_y_ = map.getOriginY();
  ++revision_;
  return true;
}
}  // namespace voronoi_global_planner
