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
#include <limits>
#include <vector>
#include "gtest/gtest.h"
#include "nav2_core/planner_exceptions.hpp"
#include "voronoi_global_planner/path_processor.hpp"

using voronoi_global_planner::PathProcessingOptions;
using voronoi_global_planner::PathProcessor;
using voronoi_global_planner::Point;
using nav2_costmap_2d::Costmap2D;

namespace
{
std::vector<geometry_msgs::msg::Point> rectangle(double x = 0.2, double y = 0.1)
{
  std::vector<geometry_msgs::msg::Point> points(4);
  points[0].x = x; points[0].y = y;
  points[1].x = x; points[1].y = -y;
  points[2].x = -x; points[2].y = -y;
  points[3].x = -x; points[3].y = y;
  return points;
}
void obstacle(Costmap2D & map, double x, double y, unsigned char cost = 254)
{
  unsigned int mx, my;
  ASSERT_TRUE(map.worldToMap(x, y, mx, my));
  map.setCost(mx, my, cost);
}
double length(const std::vector<Point> & points)
{
  double result = 0;
  for (size_t i = 1; i < points.size(); ++i) {
    result += std::hypot(points[i].x - points[i - 1].x, points[i].y - points[i - 1].y);
  }
  return result;
}
}  // namespace

TEST(PathProcessor, OpenSpaceBecomesOneStraightSegment)
{
  Costmap2D map(200, 200, 0.05, 0, 0);
  PathProcessor processor(map, rectangle(), PathProcessingOptions{});
  const std::vector<Point> raw{{1, 1}, {2, 1.2}, {3, 0.9}, {4, 1}};
  const auto result = processor.process(raw, 0, 0);
  EXPECT_EQ(result.straight_waypoints, 2u);
  EXPECT_FALSE(result.used_fallback);
  EXPECT_NEAR(length(result.points), 3.0, 1e-9);
  EXPECT_DOUBLE_EQ(result.points.front().x, 1.0);
  EXPECT_DOUBLE_EQ(result.points.back().x, 4.0);
  for (const auto & p : result.points) {
    EXPECT_NEAR(p.y, 1.0, 1e-9);
                                                                    }
  for (size_t i = 1; i < result.points.size(); ++i) {
    EXPECT_LE(std::hypot(result.points[i].x - result.points[i - 1].x,
      result.points[i].y - result.points[i - 1].y), 0.05 + 1e-9);
  }
}

TEST(PathProcessor, ObstacleInsideFootprintIsDetected)
{
  Costmap2D map(200, 200, 0.05, 0, 0);
  obstacle(map, 2.0, 2.0);
  PathProcessor processor(map, rectangle(0.6, 0.6), PathProcessingOptions{});
  // Center is free, perimeter is free, but the polygon interior is occupied.
  EXPECT_FALSE(processor.validPose({2.25, 2.0}, 0));
}

TEST(PathProcessor, ThinObstacleCannotBeSkippedByLargeRequestedStep)
{
  Costmap2D map(200, 200, 0.05, 0, 0);
  obstacle(map, 2.525, 2.025);
  PathProcessingOptions options;
  options.collision_check_step = 2.0;  // Clamped to half a map cell.
  PathProcessor processor(map, rectangle(0.03, 0.03), options);
  EXPECT_FALSE(processor.validPath({{1, 2.025}, {4, 2.025}}, 0, 0));
  EXPECT_THROW(processor.process({{1, 2.025}, {4, 2.025}}, 0, 0),
    nav2_core::NoValidPathCouldBeFound);
}

TEST(PathProcessor, SafeDetourIsPreserved)
{
  Costmap2D map(200, 200, 0.05, 0, 0);
  for (unsigned int y = 20; y < 65; ++y) {
    map.setCost(60, y, 254);
                                                                  }
  PathProcessor processor(map, rectangle(), PathProcessingOptions{});
  const auto result = processor.process({{1, 2}, {1, 4}, {5, 4}, {5, 2}}, 0, 0);
  EXPECT_GT(result.straight_waypoints, 2u);
  EXPECT_TRUE(processor.validPath(result.points, 0, 0));
  EXPECT_FALSE(result.used_fallback);
}

TEST(PathProcessor, ShortcutDoesNotCutThroughHighCostRegion)
{
  Costmap2D map(200, 200, 0.05, 0, 0);
  for (unsigned int x = 45; x < 75; ++x) {
    for (unsigned int y = 30; y < 60; ++y) {
      map.setCost(x, y, 220);
    }
  }
  PathProcessor processor(map, rectangle(), PathProcessingOptions{});
  const auto result = processor.process({{1, 2}, {1, 4}, {5, 4}, {5, 2}}, 0, 0);
  for (const auto & p : result.points) {
    unsigned int x, y;
    ASSERT_TRUE(map.worldToMap(p.x, p.y, x, y));
    EXPECT_LE(map.getCost(x, y), 5);
  }
}

TEST(PathProcessor, FreeCornerIsRoundedLocally)
{
  Costmap2D map(200, 200, 0.05, 0, 0);
  PathProcessingOptions options;
  options.max_shortcut_length = 0.05;  // Keep the L-shaped skeleton for this test.
  PathProcessor processor(map, rectangle(), options);
  const auto result = processor.process({{1, 2}, {4, 2}, {4, 5}}, 0, 1.5707963267948966);
  EXPECT_EQ(result.rounded_corners, 1u);
  EXPECT_LT(length(result.points), 6.0);
  EXPECT_TRUE(processor.validPath(result.points, 0, 1.5707963267948966));
  EXPECT_DOUBLE_EQ(result.points.front().x, 1);
  EXPECT_DOUBLE_EQ(result.points.back().y, 5);
}

TEST(PathProcessor, UnsafeRoundingRetainsValidatedCorner)
{
  Costmap2D map(200, 200, 0.05, 0, 0);
  obstacle(map, 3.77, 2.23);
  PathProcessingOptions options;
  options.max_shortcut_length = 0.05;
  options.corner_radius = 0.8;
  PathProcessor processor(map, rectangle(0.03, 0.03), options);
  const auto result = processor.process({{1, 2}, {4, 2}, {4, 5}}, 0, 1.5707963267948966);
  EXPECT_EQ(result.rounded_corners, 0u);
  EXPECT_NEAR(length(result.points), 6.0, 1e-9);
  EXPECT_TRUE(processor.validPath(result.points, 0, 1.5707963267948966));
}

TEST(PathProcessor, RotationSweepChecksIntermediateOrientations)
{
  Costmap2D map(200, 200, 0.05, 0, 0);
  obstacle(map, 2.40, 2.40);
  PathProcessor processor(map, rectangle(0.65, 0.06), PathProcessingOptions{});
  EXPECT_TRUE(processor.validPose({2, 2}, 0));
  EXPECT_TRUE(processor.validPose({2, 2}, 1.5707963267948966));
  EXPECT_FALSE(processor.validPath({{2, 2}}, 0, 1.5707963267948966));
}

TEST(PathProcessor, UnknownPolicyAppliesToFootprintInterior)
{
  Costmap2D map(200, 200, 0.05, 0, 0);
  obstacle(map, 2.2, 2.0, 255);
  PathProcessingOptions options;
  EXPECT_FALSE(PathProcessor(map, rectangle(0.5, 0.5), options).validPose({2, 2}, 0));
  options.allow_unknown = true;
  EXPECT_TRUE(PathProcessor(map, rectangle(0.5, 0.5), options).validPose({2, 2}, 0));
}

TEST(PathProcessor, ClearanceAndMapBoundaryAreEnforced)
{
  Costmap2D map(200, 200, 0.05, 0, 0);
  obstacle(map, 2.3, 2.0);
  PathProcessingOptions options;
  options.min_clearance = 0.15;
  PathProcessor processor(map, rectangle(), options);
  EXPECT_FALSE(processor.validPose({2, 2}, 0));
  EXPECT_FALSE(processor.validPose({0.1, 2}, 0));
}

TEST(PathProcessor, ExtraClearanceIsOptIn)
{
  Costmap2D map(200, 200, 0.05, 0, 0);
  obstacle(map, 2.275, 2.025);
  PathProcessingOptions options;
  EXPECT_DOUBLE_EQ(options.min_clearance, 0.0);
  // The gap is 2.5 cm. The static pose allows 2 cm of clearance,
  // but that clearance plus the standard swept margin exceeds the gap.
  EXPECT_TRUE(PathProcessor(map, rectangle(), options).validPose({2.025, 2.025}, 0));
  options.min_clearance = 0.02;
  PathProcessor processor(map, rectangle(), options);
  EXPECT_TRUE(processor.validPose({2.025, 2.025}, 0));
  EXPECT_FALSE(processor.validSweptPose({2.025, 2.025}, 0));
}

TEST(PathProcessor, RefinesNearWallSweepWithoutAllowingRotationIntoWall)
{
  Costmap2D map(60, 40, 0.1, 0, 0);
  for (unsigned int x = 0; x < 60; ++x) {
    map.setCost(x, 20, 254);
                                                                 }
  PathProcessor processor(map, rectangle(), PathProcessingOptions{});
  const Point start{1.05, 1.895};
  ASSERT_TRUE(processor.validPose(start, 0));
  ASSERT_FALSE(processor.validSweptPose(start, 0));
  EXPECT_TRUE(processor.validPath({start, {3.05, start.y}}, 0, 0));
  EXPECT_FALSE(processor.validPath({start, {3.05, start.y}}, 0, 3.141592653589793));
}

TEST(PathProcessor, StartEscapeAllowsOnlyTheInitialVisitToTheStartCell)
{
  Costmap2D map(60, 40, 0.1, 0, 0);
  map.setCost(10, 10, 253);
  PathProcessor processor(map, rectangle(), PathProcessingOptions{});
  const Point start{1.025, 1.05};
  const Point goal{2.05, 1.05};
  EXPECT_FALSE(processor.validPath({start, goal}, 0, 0));
  EXPECT_TRUE(processor.validStartEscape({start, {1.1, 1.05}, goal}, 0, 0));
  EXPECT_FALSE(processor.validStartEscape({start, {1.05, 1.05}}, 0, 0));
  EXPECT_FALSE(processor.validStartEscape({start, goal, start, goal}, 0, 0));
  map.setCost(11, 10, 253);
  EXPECT_FALSE(processor.validStartEscape({start, goal}, 0, 0));
}

TEST(PathProcessor, TimeoutStillValidatesAndResamplesFallback)
{
  Costmap2D map(200, 200, 0.05, 0, 0);
  PathProcessingOptions options;
  options.max_shortcut_time = 1e-12;
  PathProcessor processor(map, rectangle(), options);
  const auto result = processor.process({{1, 2}, {4, 2}}, 0, 0);
  EXPECT_TRUE(result.shortcut_timed_out);
  EXPECT_TRUE(processor.validPath(result.points, 0, 0));
  obstacle(map, 2.5, 2.0);
  EXPECT_THROW(processor.process({{1, 2}, {4, 2}}, 0, 0), nav2_core::NoValidPathCouldBeFound);
}

TEST(PathProcessor, CancellationAndInvalidParametersFailExplicitly)
{
  Costmap2D map(200, 200, 0.05, 0, 0);
  PathProcessor processor(map, rectangle(), PathProcessingOptions{}, [] {return true;});
  EXPECT_THROW(processor.process({{1, 2}, {4, 2}}, 0, 0), nav2_core::PlannerCancelled);
  PathProcessingOptions options;
  options.output_spacing = 0.0;
  EXPECT_THROW(PathProcessor(map, rectangle(), options), std::invalid_argument);
  options.output_spacing = std::numeric_limits<double>::quiet_NaN();
  EXPECT_THROW(PathProcessor(map, rectangle(), options), std::invalid_argument);
}

TEST(PathProcessor, ResamplingCannotInventAPeakCostIncrease)
{
  // The line crosses (10,11) for less than 3 mm. Distance sampling misses
  // that cell in the original segment but hits it after 5 cm resampling.
  for (double origin : {0.0, -3.7}) {
    Costmap2D map(40, 40, 0.1, origin, origin);
    map.setCost(10, 11, 86);
    PathProcessingOptions options;
    options.max_shortcut_length = 0.001;  // Preserve the input geometry.
    options.corner_radius = 0;
    options.peak_cost_tolerance = 0;
    options.max_cost_ratio = 1.0;
    PathProcessor processor(map, rectangle(0.01, 0.01), options);
    std::vector<Point> raw{{origin + 0.9, origin + 1.2},
      {origin + 1.2, origin + 0.905}};
    for (int direction = 0; direction < 2; ++direction) {
      const double yaw = std::atan2(raw.back().y - raw.front().y,
        raw.back().x - raw.front().x);
      const auto result = processor.process(raw, yaw, yaw);
      EXPECT_FALSE(result.used_fallback);
      EXPECT_FALSE(processor.process(result.points, yaw, yaw).used_fallback);
      EXPECT_NEAR(length(result.points), length(raw), 1e-12);
      std::reverse(raw.begin(), raw.end());
    }
  }
}

TEST(PathProcessor, ShortcutCannotMissABriefHighCostCellCrossing)
{
  Costmap2D map(40, 40, 0.1, 0, 0);
  map.setCost(10, 11, 86);
  PathProcessingOptions options;
  options.corner_radius = 0;
  options.peak_cost_tolerance = 0;
  PathProcessor processor(map, rectangle(0.01, 0.01), options);
  // The direct connection briefly enters the costly cell; this detour does
  // not. Reject the connection even though its total cost is lower.
  const auto result = processor.process({{0.9, 1.2}, {0.9, 0.905}, {1.2, 0.905}},
    -1.5707963267948966, 0);
  EXPECT_FALSE(result.used_fallback);
  EXPECT_EQ(result.straight_waypoints, 3u);
}

TEST(PathProcessor, GridEdgeAndCornerCostsSurviveResampling)
{
  for (const auto & raw : std::vector<std::vector<Point>>{
    {{0.85, 1.1}, {1.35, 1.1}}, {{0.85, 0.85}, {1.35, 1.35}}})
  {
    Costmap2D map(40, 40, 0.1, 0, 0);
    map.setCost(10, 11, 86);
    PathProcessingOptions options;
    options.max_shortcut_length = 0.001;
    options.corner_radius = 0;
    options.peak_cost_tolerance = 0;
    options.max_cost_ratio = 1.0;
    PathProcessor processor(map, rectangle(0.01, 0.01), options);
    const double yaw = std::atan2(raw.back().y - raw.front().y,
      raw.back().x - raw.front().x);
    const auto result = processor.process(raw, yaw, yaw);
    EXPECT_FALSE(result.used_fallback);
    EXPECT_FALSE(processor.process(result.points, yaw, yaw).used_fallback);
  }
}
