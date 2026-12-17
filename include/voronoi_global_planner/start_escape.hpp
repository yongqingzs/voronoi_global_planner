// Copyright 2026 Jazzy. Licensed under the Apache License, Version 2.0.
#ifndef VORONOI_GLOBAL_PLANNER__START_ESCAPE_HPP_
#define VORONOI_GLOBAL_PLANNER__START_ESCAPE_HPP_

#include "voronoi_global_planner/planner.hpp"

namespace voronoi_global_planner
{
struct StartEscapeResult
{
  unsigned int cell;
  // A fallback path includes the source and destination cells in order.
  // An empty path uses the direct connector to cell.
  std::vector<unsigned int> path_cells;
};

// The caller supplies a validated map and the cell containing start. Returns
// an escape route for cost 253, or throws StartOccupied for a blocked start.
std::optional<StartEscapeResult> computeStartEscape(
  const nav2_costmap_2d::Costmap2D & map, Point start, unsigned int sx, unsigned int sy,
  const Options & options, const Check & check);

// The caller supplies a validated map and an enabled escape from a cost-253 goal.
std::optional<unsigned int> computeGoalEscape(
  const nav2_costmap_2d::Costmap2D & map, Point goal, unsigned int gx, unsigned int gy,
  const Options & options, const Check & check);
}  // namespace voronoi_global_planner

#endif  // VORONOI_GLOBAL_PLANNER__START_ESCAPE_HPP_
