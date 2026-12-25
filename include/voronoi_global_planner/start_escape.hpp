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

#ifndef VORONOI_GLOBAL_PLANNER__START_ESCAPE_HPP_
#define VORONOI_GLOBAL_PLANNER__START_ESCAPE_HPP_

#include <vector>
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
