// Copyright 2026 Jazzy. Licensed under the Apache License, Version 2.0.
#include "voronoi_global_planner/start_escape.hpp"

#include <array>
#include <cmath>
#include <cstdint>
#include <limits>
#include <queue>
#include <unordered_set>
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
  int64_t distance_squared;
  bool operator<(const SearchCell & other) const
  {
    return distance_squared > other.distance_squared;
  }
};
}  // namespace

std::optional<unsigned int> computeStartEscape(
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

  const double resolution = map.getResolution();
  const double max_cells = std::nextafter(
    options.start_escape.max_radius / resolution, std::numeric_limits<double>::infinity());
  const double max_distance_squared = max_cells * max_cells;
  const Point grid_start{
    (start.x - map.getOriginX()) / resolution, (start.y - map.getOriginY()) / resolution};
  const int width = map.getSizeInCellsX(), height = map.getSizeInCellsY();
  const auto blocked = [&](int x, int y) {
      const auto cell_cost = map.getCost(x, y);
      return cell_cost == LETHAL_OBSTACLE ||
             (cell_cost == NO_INFORMATION && !options.allow_unknown);
    };

  constexpr std::array<int, 4> dx{1, -1, 0, 0}, dy{0, 0, 1, -1};
  std::priority_queue<SearchCell> open;
  std::unordered_set<size_t> visited;
  open.push({static_cast<int>(sx), static_cast<int>(sy), 0});
  visited.insert(map.getIndex(sx, sy));
  std::optional<SearchCell> best;
  while (!open.empty()) {
    check();
    const auto cell = open.top();
    open.pop();
    if ((!best || cell.distance_squared < best->distance_squared) &&
      map.getCost(cell.x, cell.y) < INSCRIBED_INFLATED_OBSTACLE &&
      bresenhamClear(sx, sy, cell.x, cell.y, blocked) &&
      connectorClear(grid_start, sx, sy, cell.x, cell.y, blocked))
    {
      best = cell;
      if (cell.distance_squared == 1) {break;}
    }
    // Reaching a closer cell can require a detour through cells farther away.
    for (size_t i = 0; i < dx.size(); ++i) {
      const int x = cell.x + dx[i], y = cell.y + dy[i];
      if (x < 0 || y < 0 || x >= width || y >= height) {continue;}
      const int64_t offset_x = int64_t(x) - sx, offset_y = int64_t(y) - sy;
      const int64_t distance_squared = offset_x * offset_x + offset_y * offset_y;
      if (distance_squared <= max_distance_squared && !blocked(x, y) &&
        visited.insert(map.getIndex(x, y)).second)
      {
        open.push({x, y, distance_squared});
      }
    }
  }
  if (!best) {
    throw nav2_core::StartOccupied("Start occupied (cost=253, no escape within radius)");
  }
  return map.getIndex(best->x, best->y);
}
}  // namespace voronoi_global_planner
