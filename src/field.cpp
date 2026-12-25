// Copyright 2026 Jazzy
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <stdexcept>
#include <utility>
#include "nav2_costmap_2d/cost_values.hpp"
#include "voronoi_global_planner/planner.hpp"

namespace voronoi_global_planner
{
namespace
{
constexpr double kInfinity = std::numeric_limits<double>::infinity();

constexpr double kNoSite = -1.0;

// Lower envelope of one-dimensional parabolas. Empty scanlines are allowed.
void transformLine(
  const std::vector<double> & input, std::vector<int> & nearest,
  std::vector<int> & sites, std::vector<double> & limits, int n)
{
  int last = -1;
  for (int q = 0; q < n; ++q) {
    if (input[q] == kNoSite) {continue;}
    double intersection = -kInfinity;
    while (last >= 0) {
      const int p = sites[last];
      intersection = ((input[q] + static_cast<double>(q) * q) -
        (input[p] + static_cast<double>(p) * p)) /
        (2.0 * (q - p));
      if (intersection > limits[last]) {break;}
      --last;
    }
    ++last;
    sites[last] = q;
    limits[last] = last == 0 ? -kInfinity : intersection;
    limits[last + 1] = kInfinity;
  }
  if (last < 0) {
    std::fill_n(nearest.data(), n, -1);
    return;
  }
  int envelope = 0;
  for (int q = 0; q < n; ++q) {
    while (envelope < last && limits[envelope + 1] < q) {++envelope;}
    nearest[q] = sites[envelope];
  }
}

std::vector<int> nearestSites(
  const std::vector<unsigned char> & seeds, int w, int h,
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
    if (left < 0) {continue;}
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
  constexpr int block_width = 16;
  const int block_count = (w - 1) / block_width + 1;
  std::vector<int> columns(size_t(std::min(block_width, w)) * h);
  std::vector<double> input(h), limits(size_t(h) + 1);
  std::vector<int> nearest(h), sites(h);
  for (int block_index = 0; block_index < block_count; ++block_index) {
    const int first = block_index * block_width;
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
        const double delta = static_cast<double>(first + x) - column[y];
        input[y] = column[y] < 0 ? kNoSite : delta * delta;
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
  return std::max(0.0, obstacleDistance(cell) - half_diag_);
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

bool VoronoiField::update(
  const nav2_costmap_2d::Costmap2D & map, bool allow_unknown,
  const Check & check)
{
  validateGeometry(map);
  const int w = map.getSizeInCellsX(), h = map.getSizeInCellsY();
  const auto res = map.getResolution();
  const int pw = w + 2, ph = h + 2;
  const size_t count = size_t(w) * h;
  const auto * costs = map.getCharMap();
  const auto occupied_at = [allow_unknown](unsigned char cost) {
      return cost == nav2_costmap_2d::LETHAL_OBSTACLE ||
             (cost == nav2_costmap_2d::NO_INFORMATION && !allow_unknown);
    };
  if (matchesGeometry(map)) {
    int y = 0;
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
    const auto nearest = [&]() {
        std::vector<unsigned char> padded(size_t(pw) * ph, 1);
        for (int y = 0; y < h; ++y) {
          if (check) {check();}
          const size_t offset = size_t(y) * w;
          auto * row = occupied.data() + offset;
          std::transform(costs + offset, costs + offset + w, row, occupied_at);
          std::copy_n(row, w, padded.data() + size_t(y + 1) * pw + 1);
        }
        return nearestSites(padded, pw, ph, check);
      }();
    for (int y = 0; y < h; ++y) {
      if (check) {check();}
      const size_t row = size_t(y) * w;
      const int py = y + 1;
      const auto * padded_row = nearest.data() + size_t(py) * pw;
      int previous_site = -1, ax = 0, ay = 0;
      for (int x = 0; x < w; ++x) {
        const size_t i = row + x;
        if (occupied[i]) {continue;}
        const int px = x + 1;
        const int site = padded_row[px];
        if (site != previous_site) {
          ax = site % pw;
          ay = site / pw;
          previous_site = site;
        }
        const double distance = siteDistance(px, py, ax, ay);
        const float rounded = static_cast<float>(distance);
        // Preserve the conservative clearance bound after quantization.
        obstacles[i] = rounded > distance ? std::nextafter(rounded, 0.0f) : rounded;
        for (int dy = -1; dy <= 1 && !skeleton[i]; ++dy) {
          const auto * neighbor_row = nearest.data() + size_t(py + dy) * pw;
          for (int dx = -1; dx <= 1; ++dx) {
            const int other = neighbor_row[px + dx];
            if (other == site) {continue;}
            const int bx = other % pw, by = other / pw;
            // Reject adjacent sites on the same wall. Opposing sites indicate
            // a medial-axis ridge; a two-cell envelope needs no fragile thinning.
            const int64_t site_dx = ax - bx, site_dy = ay - by;
            if (site_dx * site_dx + site_dy * site_dy > 4) {
              const double vx = px - ax, vy = py - ay;
              const double ux = px - bx, uy = py - by;
              if (vx * ux + vy * uy <= 0.0) {
                skeleton[i] = 1;
                break;
              }
            }
          }
        }
      }
    }
  }
  const auto to_skeleton = nearestSites(skeleton, w, h, check);
  std::vector<float> skeleton_distance(count);
  for (int y = 0; y < h; ++y) {
    if (check) {check();}
    const size_t row = size_t(y) * w;
    int previous_site = -1, sx = 0, sy = 0;
    for (int x = 0; x < w; ++x) {
      const size_t i = row + x;
      const int site = to_skeleton[i];
      if (site < 0) {
        skeleton_distance[i] = std::numeric_limits<float>::infinity();
        continue;
      }
      if (site != previous_site) {
        sx = site % w;
        sy = site / w;
        previous_site = site;
      }
      skeleton_distance[i] = static_cast<float>(siteDistance(x, y, sx, sy));
    }
  }
  occupied_ = std::move(occupied); skeleton_ = std::move(skeleton);
  obstacle_distance_ = std::move(obstacles);
  skeleton_distance_ = std::move(skeleton_distance);
  width_ = w; height_ = h; resolution_ = res;
  half_diag_ = resolution_ * std::sqrt(0.5);
  origin_x_ = map.getOriginX(); origin_y_ = map.getOriginY();
  ++revision_;
  return true;
}
}  // namespace voronoi_global_planner
