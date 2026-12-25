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

#ifndef VORONOI_GLOBAL_PLANNER__PLANNER_HPP_
#define VORONOI_GLOBAL_PLANNER__PLANNER_HPP_

#include <algorithm>
#include <cstdint>
#include <functional>
#include <limits>
#include <optional>
#include <queue>
#include <string>
#include <unordered_map>
#include <vector>
#include "voronoi_global_planner/path_processor.hpp"

namespace voronoi_global_planner
{
using Check = std::function<void()>;

// Exact separable Euclidean distance transform, including nearest-site labels.
// Obstacle distances are between cell centers; clearance() is a conservative
// lower bound on distance to occupied cell squares and the map boundary.
class VoronoiField
{
public:
  bool update(
    const nav2_costmap_2d::Costmap2D & map, bool allow_unknown,
    const Check & check = {});
  double obstacleDistance(size_t cell) const {return obstacle_distance_.at(cell) * resolution_;}
  double skeletonDistance(size_t cell) const {return skeleton_distance_.at(cell) * resolution_;}
  double clearance(size_t cell) const;
  const std::vector<unsigned char> & skeleton() const {return skeleton_;}
  size_t revision() const {return revision_;}

private:
  friend class Planner;
  // The planner uses these after establishing that the cell is in the field.
  double obstacleDistanceUnchecked(size_t cell) const
  {
    return obstacle_distance_[cell] * resolution_;
  }
  double skeletonDistanceUnchecked(size_t cell) const
  {
    return skeleton_distance_[cell] * resolution_;
  }
  double clearanceUnchecked(size_t cell) const
  {
    return std::max(0.0, obstacleDistanceUnchecked(cell) - half_diag_);
  }
  static void validateGeometry(const nav2_costmap_2d::Costmap2D & map);
  bool matchesGeometry(const nav2_costmap_2d::Costmap2D & map) const;
  unsigned int width_{0}, height_{0};
  double resolution_{0.0}, origin_x_{0.0}, origin_y_{0.0}, half_diag_{0.0};
  std::vector<unsigned char> occupied_, skeleton_;
  // Store distances in cells so the map resolution can retain its double range.
  std::vector<float> obstacle_distance_, skeleton_distance_;
  size_t revision_{0};
};

struct StartEscapeOptions
{
  bool enabled{true};
  double max_radius{0.4};
};

struct GoalEscapeOptions
{
  bool enabled{true};
  double max_radius{0.4};
};

struct Options
{
  Options()
  {
    // The internal guidance costs include a medial-axis potential. Allow small
    // lateral departures while rounding its discrete ridge.
    straightening.peak_cost_tolerance = 30;
  }
  bool allow_unknown{false};
  bool allow_inscribed_fallback{true};
  bool strict_footprint_validation{false};
  bool use_final_approach_orientation{false};
  bool try_grid_path_first{true};
  double tolerance{0.0};
  double max_planning_time{5.0};
  int max_iterations{1000000};
  int max_on_approach_iterations{1000};
  double cost_travel_multiplier{2.0};
  double voronoi_weight{4.0};
  double clearance_weight{0.5};
  double preferred_clearance{0.8};
  double influence_distance{2.0};
  double turn_penalty{0.05};
  double start_heading_weight{2.5};
  double start_heading_radius{0.6};
  StartEscapeOptions start_escape;
  GoalEscapeOptions goal_escape;
  PathProcessingOptions straightening;
  void validate() const;
};

struct Result
{
  std::vector<Point> points;
  double final_yaw{0.0};
  size_t grid_expanded{0}, raw_points{0}, rounded_corners{0};
  bool field_rebuilt{false}, used_tolerance{false}, used_fallback{false};
  bool guidance_rebuilt{false};
  bool used_inscribed_fallback{false};
  double field_ms{0.0}, guidance_ms{0.0}, grid_search_ms{0.0}, postprocess_ms{0.0};
  std::string fallback_reason;
  std::optional<Point> escaped_start;
  // Number of poses translated at the input yaw before the ordinary route.
  // The last of these poses is the cleared endpoint.
  size_t footprint_escape_poses{0};
  std::optional<Point> escaped_goal;
};

// One instance per plugin, protected by its lifecycle/plan mutex.
class Planner
{
public:
  Result plan(
    const nav2_costmap_2d::Costmap2D & map,
    const std::vector<geometry_msgs::msg::Point> & footprint,
    Point start, double start_yaw, Point goal, double goal_yaw,
    const Options & options, std::function<bool()> cancel_checker = {});
  const VoronoiField & field() const {return field_;}

private:
  struct FootprintEscape
  {
    Point point;
    size_t cell;
  };
  static std::optional<FootprintEscape> computeFootprintEscape(
    const nav2_costmap_2d::Costmap2D & map,
    const std::vector<geometry_msgs::msg::Point> & footprint,
    Point start, double start_yaw, size_t start_cell, Point goal,
    const Options & options, const PathProcessingOptions & safety_options,
    const Check & check, std::string & failure);

  struct Entry
  {
    double f, g;
    size_t state;
    bool operator<(const Entry & other) const;
  };
  struct Queue : std::priority_queue<Entry>
  {
    void clear() {c.clear();}
  };
  struct Record
  {
    double g{std::numeric_limits<double>::infinity()};
    size_t parent{0};
  };
  struct Workspace
  {
    size_t count{0};
    std::optional<Options> guidance_options;
    std::vector<unsigned char> raw_costs;
    std::vector<float> grid_costs;
    std::vector<uint32_t> touched_cells;
    std::vector<uint32_t> grid_parents;
    std::unordered_map<size_t, Record> sparse_costs;
    Queue open;
  };
  VoronoiField field_;
  Workspace workspace_;
};
}  // namespace voronoi_global_planner
#endif  // VORONOI_GLOBAL_PLANNER__PLANNER_HPP_
