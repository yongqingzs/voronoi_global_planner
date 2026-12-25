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

#include "voronoi_global_planner/start_escape.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <limits>
#include <queue>
#include <unordered_map>
#include "nav2_core/planner_exceptions.hpp"
#include "nav2_costmap_2d/cost_values.hpp"

namespace voronoi_global_planner
{
namespace
{
using nav2_costmap_2d::INSCRIBED_INFLATED_OBSTACLE;
using nav2_costmap_2d::LETHAL_OBSTACLE;
using nav2_costmap_2d::NO_INFORMATION;

template<typename Blocked>
bool bresenhamClear(int x, int y, int end_x, int end_y, const Blocked & blocked)
{
  const int dx = std::abs(end_x - x), dy = std::abs(end_y - y);
  const int sx = x < end_x ? 1 : -1, sy = y < end_y ? 1 : -1;
  int64_t error = dx - dy;
  while (!blocked(x, y)) {
    if (x == end_x && y == end_y) {return true;}
    const int64_t twice_error = 2 * error;
    if (twice_error > -dy) {error -= dy; x += sx;}
    if (twice_error < dx) {error += dx; y += sy;}
  }
  return false;
}

// Bresenham uses cell indices. Also check the cells crossed by the actual
// connector, which can start off-center and pass through extra cells.
template<typename Blocked>
bool connectorClear(Point start, int x, int y, int end_x, int end_y, const Blocked & blocked)
{
  const int sx = x < end_x ? 1 : -1, sy = y < end_y ? 1 : -1;
  const double dx = end_x + 0.5 - start.x, dy = end_y + 0.5 - start.y;
  const double infinity = std::numeric_limits<double>::infinity();
  while (x != end_x || y != end_y) {
    const double tx = x == end_x ? infinity : (x + (sx > 0) - start.x) / dx;
    const double ty = y == end_y ? infinity : (y + (sy > 0) - start.y) / dy;
    if (tx <= ty) {x += sx;}
    if (ty <= tx) {y += sy;}
    if (blocked(x, y)) {return false;}
  }
  return true;
}

struct SearchCell
{
  int x, y;
  double distance_squared;
  bool operator<(const SearchCell & other) const
  {
    return distance_squared > other.distance_squared;
  }
};

enum class EscapeEndpoint {Start, Goal};

std::optional<StartEscapeResult> findEscape(
  const nav2_costmap_2d::Costmap2D & map, Point pose, int source_x, int source_y,
  double radius, bool allow_unknown, EscapeEndpoint endpoint, const Check & check)
{
  const double resolution = map.getResolution();
  const double max_cells = std::nextafter(
    radius / resolution, std::numeric_limits<double>::infinity());
  const double max_distance_squared = max_cells * max_cells;
  const Point grid_pose{
    (pose.x - map.getOriginX()) / resolution, (pose.y - map.getOriginY()) / resolution};
  // Start escape uses the source cell center for its radius and ranking.
  const bool from_start = endpoint == EscapeEndpoint::Start;
  const Point reference = from_start ? Point{source_x + 0.5, source_y + 0.5} : grid_pose;
  const int width = map.getSizeInCellsX(), height = map.getSizeInCellsY();
  const auto blocked = [&](int x, int y) {
      const auto cell_cost = map.getCost(x, y);
      return cell_cost == LETHAL_OBSTACLE || (cell_cost == NO_INFORMATION && !allow_unknown);
    };

  constexpr std::array<int, 8> dx{1, -1, 0, 0, 1, 1, -1, -1};
  constexpr std::array<int, 8> dy{0, 0, 1, -1, 1, -1, 1, -1};
  const size_t neighbor_count = from_start ? 4 : dx.size();
  const auto source = map.getIndex(source_x, source_y);
  std::priority_queue<SearchCell> open;
  std::unordered_map<unsigned int, unsigned int> parents;
  open.push({source_x, source_y, 0});
  parents.emplace(source, source);
  std::optional<SearchCell> best;
  std::optional<SearchCell> closest_reachable;
  while (!open.empty()) {
    check();
    const auto cell = open.top();
    open.pop();
    if (map.getCost(cell.x, cell.y) < INSCRIBED_INFLATED_OBSTACLE) {
      if ((!best || cell.distance_squared < best->distance_squared) &&
        (!from_start || bresenhamClear(source_x, source_y, cell.x, cell.y, blocked)) &&
        connectorClear(grid_pose, source_x, source_y, cell.x, cell.y, blocked))
      {
        best = cell;
        // The goal connector provides a route through cells at increasing
        // distances, including diagonal steps at grid corners.
        if (!from_start || cell.distance_squared == 1) {break;}
      }
      if (from_start &&
        (!closest_reachable || cell.distance_squared < closest_reachable->distance_squared))
      {
        closest_reachable = cell;
      }
    }
    // The four-connected start search can require detours through farther cells.
    const auto parent = map.getIndex(cell.x, cell.y);
    for (size_t i = 0; i < neighbor_count; ++i) {
      const int x = cell.x + dx[i], y = cell.y + dy[i];
      if (x < 0 || y < 0 || x >= width || y >= height) {continue;}
      const double offset_x = x + 0.5 - reference.x, offset_y = y + 0.5 - reference.y;
      const double distance_squared = offset_x * offset_x + offset_y * offset_y;
      if (distance_squared <= max_distance_squared && !blocked(x, y) &&
        parents.emplace(map.getIndex(x, y), parent).second)
      {
        open.push({x, y, distance_squared});
      }
    }
  }
  if (best) {return StartEscapeResult{map.getIndex(best->x, best->y), {}};}
  if (!closest_reachable) {return std::nullopt;}

  StartEscapeResult escape{map.getIndex(closest_reachable->x, closest_reachable->y), {}};
  for (auto cell = escape.cell; cell != source; cell = parents.at(cell)) {
    check();
    escape.path_cells.push_back(cell);
  }
  escape.path_cells.push_back(source);
  std::reverse(escape.path_cells.begin(), escape.path_cells.end());
  return escape;
}
}  // namespace

std::optional<StartEscapeResult> computeStartEscape(
  const nav2_costmap_2d::Costmap2D & map, Point start, unsigned int sx, unsigned int sy,
  const Options & options, const Check & check)
{
  const auto cost = map.getCost(sx, sy);
  if (cost == LETHAL_OBSTACLE) {
    throw nav2_core::StartOccupied("Start occupied (COST=254)");
  }
  if (cost == NO_INFORMATION && !options.allow_unknown) {
    throw nav2_core::StartOccupied("Start occupied (cost=255)");
  }
  if (cost != INSCRIBED_INFLATED_OBSTACLE) {return std::nullopt;}
  if (!options.start_escape.enabled) {
    throw nav2_core::StartOccupied("Start occupied (cost=253, start_escape disabled)");
  }

  auto escaped = findEscape(
    map, start, sx, sy, options.start_escape.max_radius, options.allow_unknown,
    EscapeEndpoint::Start, check);
  if (!escaped) {
    throw nav2_core::StartOccupied("Start occupied (cost=253, no escape within radius)");
  }
  return escaped;
}

std::optional<unsigned int> computeGoalEscape(
  const nav2_costmap_2d::Costmap2D & map, Point goal, unsigned int gx, unsigned int gy,
  const Options & options, const Check & check)
{
  const auto escaped = findEscape(
    map, goal, gx, gy, std::max(options.tolerance, options.goal_escape.max_radius),
    options.allow_unknown, EscapeEndpoint::Goal, check);
  if (!escaped) {return std::nullopt;}
  return escaped->cell;
}
}  // namespace voronoi_global_planner
