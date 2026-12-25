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

#ifndef VORONOI_GLOBAL_PLANNER__PATH_PROCESSOR_HPP_
#define VORONOI_GLOBAL_PLANNER__PATH_PROCESSOR_HPP_

#include <array>
#include <chrono>
#include <functional>
#include <limits>
#include <optional>
#include <string>
#include <vector>
#include "geometry_msgs/msg/point.hpp"
#include "nav2_costmap_2d/costmap_2d.hpp"

namespace voronoi_global_planner
{
struct Point {double x; double y;};
struct PathProcessingOptions
{
  double output_spacing{0.05};
  double collision_check_step{0.025};
  double min_clearance{0.0};
  double max_shortcut_length{20.0};
  double shortcut_candidate_spacing{0.25};
  double max_cost_ratio{1.05};
  double cost_travel_multiplier{10.0};
  int max_center_cost{252};
  int peak_cost_tolerance{5};
  double corner_radius{0.4};
  double min_corner_angle{0.17453292519943295};
  double max_corner_angle{2.6179938779914944};
  double max_shortcut_time{1.0};
  bool allow_unknown{false};
  void validate() const;
};
struct PathProcessingResult
{
  std::vector<Point> points;
  size_t straight_waypoints{0};
  size_t rounded_corners{0};
  bool used_fallback{false};
  bool shortcut_timed_out{false};
};

// Uses a fixed costmap snapshot. Footprint is conservatively convexified.
// Tangent-following translation and in-place orientation changes are checked.
class PathProcessor
{
public:
  using CellCost = unsigned char;
  using CenterCost = std::function<CellCost(size_t)>;

  PathProcessor(
    const nav2_costmap_2d::Costmap2D & map,
    const std::vector<geometry_msgs::msg::Point> & footprint, const PathProcessingOptions & options,
    std::function<bool()> cancel_checker = {});
  // center_costs, when supplied, uses the snapshot's cell order and must outlive this processor.
  PathProcessor(
    const nav2_costmap_2d::Costmap2D & map,
    const std::vector<geometry_msgs::msg::Point> & footprint, const PathProcessingOptions & options,
    std::function<bool()> cancel_checker, const std::vector<unsigned char> & center_costs);
  PathProcessor(
    const nav2_costmap_2d::Costmap2D & map,
    const std::vector<geometry_msgs::msg::Point> & footprint, const PathProcessingOptions & options,
    std::function<bool()> cancel_checker, CenterCost center_cost);
  PathProcessingResult process(
    const std::vector<Point> & input, double start_yaw,
    double final_yaw, bool escape_start_cell = false);
  bool validPath(const std::vector<Point> & path, double start_yaw, double final_yaw) const;
  bool validCenterPath(const std::vector<Point> & path) const;
  bool validStartEscape(const std::vector<Point> & path, double start_yaw, double final_yaw) const;
  bool validPose(Point p, double yaw) const;
  bool footprintOverlapsObstacle(Point p, double yaw) const;
  bool validStartPose(Point p, double yaw) const;
  bool validSweptPose(Point p, double yaw) const;
  const std::string & lastFailure() const {return last_failure_;}
  std::vector<Point> resample(const std::vector<Point> & points) const;

private:
  friend class Planner;
  // The planner's guidance is fixed for the lifetime of one postprocessing pass.
  struct GuidanceEntry
  {
    size_t cell{std::numeric_limits<size_t>::max()};
    unsigned char cost{0};
  };
  using GuidanceCache = std::array<GuidanceEntry, 512>;
  PathProcessor(
    const nav2_costmap_2d::Costmap2D & map,
    const std::vector<geometry_msgs::msg::Point> & footprint, const PathProcessingOptions & options,
    std::function<bool()> cancel_checker, CenterCost center_cost,
    GuidanceCache & guidance_cache);

  struct Metrics {double cost{0.0}; int peak{0}; bool valid{true};};
  const nav2_costmap_2d::Costmap2D & map_;
  const unsigned char * center_costs_{nullptr};
  CenterCost center_cost_;
  GuidanceCache * guidance_cache_{nullptr};
  PathProcessingOptions options_;
  std::vector<Point> footprint_;
  double radius_{0.0};
  double step_{0.0};
  std::function<bool()> cancel_checker_;
  mutable std::string last_failure_;
  std::chrono::steady_clock::time_point deadline_;
  void checkCancel() const;
  void checkDeadline() const;
  unsigned char costAt(size_t cell) const;
  bool blocked(unsigned char cost) const;
  bool validPose(
    Point p, double yaw, double sweep_margin,
    std::optional<size_t> start_cell = {}, std::vector<size_t> * overlaps = nullptr,
    const std::vector<size_t> * allowed_overlaps = nullptr) const;
  bool validFootprintEscape(
    Point start, Point end, double yaw,
    const std::vector<size_t> & initial_overlaps) const;
  bool validRotation(
    Point p, double from, double to, bool refine = false,
    std::optional<size_t> start_cell = {}) const;
  bool validSegment(
    Point a, Point b, bool refine = false,
    std::optional<size_t> start_cell = {}, bool check_center_cells = false) const;
  bool validPath(
    const std::vector<Point> & path, double start_yaw, double final_yaw,
    std::optional<size_t> start_cell) const;
  std::optional<size_t> cellAt(Point p) const;
  bool touchesCell(Point p, size_t cell) const;
  bool validCenterCost(
    unsigned char cost, size_t cell,
    std::optional<size_t> start_cell) const;
  Metrics metrics(const std::vector<Point> & path, std::optional<size_t> start_cell = {}) const;
  Metrics segmentMetrics(Point a, Point b, std::optional<size_t> start_cell = {}) const;
  bool acceptable(const Metrics & candidate, const Metrics & baseline) const;
  std::vector<Point> simplify(
    const std::vector<Point> & path, double start_yaw,
    double final_yaw, std::optional<size_t> start_cell) const;
  std::vector<Point> roundCorners(const std::vector<Point> & path, size_t & rounded) const;
};
}  // namespace voronoi_global_planner
#endif  // VORONOI_GLOBAL_PLANNER__PATH_PROCESSOR_HPP_
