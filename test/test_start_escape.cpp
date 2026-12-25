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

#include <cmath>
#include <limits>
#include <stdexcept>
#include <vector>
#include "gtest/gtest.h"
#include "nav2_core/planner_exceptions.hpp"
#include "nav2_costmap_2d/cost_values.hpp"
#include "voronoi_global_planner/planner.hpp"

namespace voronoi_global_planner
{
namespace
{
using nav2_costmap_2d::Costmap2D;
using nav2_costmap_2d::FREE_SPACE;
using nav2_costmap_2d::INSCRIBED_INFLATED_OBSTACLE;
using nav2_costmap_2d::LETHAL_OBSTACLE;
using nav2_costmap_2d::NO_INFORMATION;

Point center(const Costmap2D & map, unsigned int x, unsigned int y)
{
  Point point;
  map.mapToWorld(x, y, point.x, point.y);
  return point;
}

class StartEscapeTest : public testing::Test
{
protected:
  Result plan(Point goal, double half_extent = 0.01)
  {
    std::vector<geometry_msgs::msg::Point> footprint(4);
    footprint[0].x = footprint[1].x = half_extent;
    footprint[2].x = footprint[3].x = -half_extent;
    footprint[0].y = footprint[3].y = half_extent;
    footprint[1].y = footprint[2].y = -half_extent;
    return planner.plan(map, footprint, start, 0.0, goal, 0.0, options);
  }

  void expectOccupied(Point goal, const char * message)
  {
    try {
      plan(goal);
      FAIL() << "Expected StartOccupied";
    } catch (const nav2_core::StartOccupied & e) {
      EXPECT_STREQ(e.what(), message);
    }
  }

  Costmap2D map{30, 30, 0.05, 0.0, 0.0, INSCRIBED_INFLATED_OBSTACLE};
  Point start{center(map, 15, 15)};
  Options options;
  Planner planner;
};

TEST_F(StartEscapeTest, RejectsLethalStart)
{
  map.setCost(15, 15, LETHAL_OBSTACLE);
  map.setCost(16, 15, FREE_SPACE);
  expectOccupied(center(map, 16, 15), "Start occupied (COST=254)");
}

TEST_F(StartEscapeTest, UsesNearestVisibleCellAndPrependsStraightConnector)
{
  map.setCost(12, 15, FREE_SPACE);
  for (unsigned int y = 20; y <= 24; ++y) {
    map.setCost(15, y, FREE_SPACE);
                                                                          }
  const auto nearest = plan(center(map, 12, 15));
  ASSERT_TRUE(nearest.escaped_start);
  EXPECT_DOUBLE_EQ(nearest.escaped_start->x, center(map, 12, 15).x);
  EXPECT_DOUBLE_EQ(nearest.escaped_start->y, start.y);

  // The nearer cell is reachable by a detour, but its straight connector crosses 254.
  map.setCost(13, 15, LETHAL_OBSTACLE);
  options.straightening.output_spacing = 0.04;
  start.y += 0.01;
  const Point escaped = center(map, 15, 20);
  const Point goal = center(map, 15, 24);
  for (bool fallback : {false, true}) {
    options.straightening.min_clearance = fallback ? 1.0 : 0.0;
    const auto result = plan(goal);
    EXPECT_EQ(result.used_fallback, fallback);
    ASSERT_TRUE(result.escaped_start);
    EXPECT_DOUBLE_EQ(result.escaped_start->y, escaped.y);
    const auto steps = static_cast<size_t>(
      std::ceil((escaped.y - start.y) / options.straightening.output_spacing));
    ASSERT_GT(result.points.size(), steps + 1);
    EXPECT_DOUBLE_EQ(result.points.front().y, start.y);
    for (size_t i = 0; i <= steps; ++i) {
      EXPECT_DOUBLE_EQ(result.points[i].x, start.x);
      EXPECT_NEAR(result.points[i].y, start.y + (escaped.y - start.y) * i / steps, 1e-12);
    }
    EXPECT_DOUBLE_EQ(result.points.back().y, goal.y);
  }
}

TEST_F(StartEscapeTest, RejectsOffCenterConnectorThatCrossesLethalCell)
{
  start.y += 0.02;
  map.setCost(17, 16, FREE_SPACE);
  map.setCost(15, 16, LETHAL_OBSTACLE);
  map.setCost(15, 12, FREE_SPACE);
  const Point goal = center(map, 15, 12);
  const auto result = plan(goal, 0.001);
  ASSERT_TRUE(result.escaped_start);
  EXPECT_DOUBLE_EQ(result.escaped_start->x, goal.x);
  EXPECT_DOUBLE_EQ(result.escaped_start->y, goal.y);
}

TEST_F(StartEscapeTest, PrependsResampledEscapeAroundLethalCorner)
{
  for (unsigned int y = 14; y <= 17; ++y) {
    for (unsigned int x = 14; x <= 20; ++x) {
      map.setCost(x, y, LETHAL_OBSTACLE);
    }
  }
  map.setCost(15, 15, INSCRIBED_INFLATED_OBSTACLE);
  map.setCost(15, 16, INSCRIBED_INFLATED_OBSTACLE);
  map.setCost(16, 16, INSCRIBED_INFLATED_OBSTACLE);
  for (unsigned int x = 17; x <= 19; ++x) {
    map.setCost(x, 16, FREE_SPACE);
                                                                          }
  const Point escaped = center(map, 17, 16);
  const Point goal = center(map, 19, 16);
  options.start_escape.max_radius = 0.12;
  start.x += 0.01;
  const std::vector<Point> waypoints{
    start, center(map, 15, 15), center(map, 15, 16), center(map, 16, 16), escaped};
  for (double spacing : {0.02, 0.2}) {
    options.straightening.output_spacing = spacing;
    const auto result = plan(goal);
    ASSERT_TRUE(result.escaped_start);
    EXPECT_DOUBLE_EQ(result.escaped_start->x, escaped.x);
    EXPECT_DOUBLE_EQ(result.escaped_start->y, escaped.y);
    size_t index = 0;
    for (size_t i = 0; i < waypoints.size(); ++i) {
      SCOPED_TRACE(i);
      ASSERT_LT(index, result.points.size());
      EXPECT_DOUBLE_EQ(result.points[index].x, waypoints[i].x);
      EXPECT_DOUBLE_EQ(result.points[index].y, waypoints[i].y);
      if (i + 1 < waypoints.size()) {
        const double length = std::hypot(
          waypoints[i + 1].x - waypoints[i].x, waypoints[i + 1].y - waypoints[i].y);
        index += static_cast<size_t>(std::ceil(length / spacing));
      }
    }
    for (size_t i = 0; i <= index; ++i) {
      unsigned int x, y;
      ASSERT_TRUE(map.worldToMap(result.points[i].x, result.points[i].y, x, y));
      EXPECT_NE(map.getCost(x, y), LETHAL_OBSTACLE);
    }
    EXPECT_DOUBLE_EQ(result.points.back().x, goal.x);
    EXPECT_DOUBLE_EQ(result.points.back().y, goal.y);
  }
  map.setCost(15, 16, NO_INFORMATION);
  options.allow_unknown = false;
  expectOccupied(goal, "Start occupied (cost=253, no escape within radius)");
  options.allow_unknown = true;
  EXPECT_TRUE(plan(goal).escaped_start);
}

TEST_F(StartEscapeTest, RejectsDetourThatLeavesRadius)
{
  for (unsigned int y = 14; y <= 17; ++y) {
    for (unsigned int x = 14; x <= 18; ++x) {
      map.setCost(x, y, LETHAL_OBSTACLE);
    }
  }
  map.setCost(15, 15, INSCRIBED_INFLATED_OBSTACLE);
  for (unsigned int x = 15; x <= 17; ++x) {
    map.setCost(x, 16, INSCRIBED_INFLATED_OBSTACLE);
  }
  const Point goal = center(map, 17, 15);
  map.setCost(17, 15, FREE_SPACE);
  options.start_escape.max_radius = 0.1;
  expectOccupied(goal, "Start occupied (cost=253, no escape within radius)");
  options.start_escape.max_radius = 0.12;
  EXPECT_TRUE(plan(goal).escaped_start);
}

TEST_F(StartEscapeTest, RejectsEscapeBeyondRadius)
{
  const Point goal = center(map, 15, 24);
  map.setCost(15, 24, FREE_SPACE);
  const auto message = "Start occupied (cost=253, no escape within radius)";
  expectOccupied(goal, message);
  map.setCost(15, 23, FREE_SPACE);
  const auto boundary = plan(goal);
  ASSERT_TRUE(boundary.escaped_start);
  EXPECT_DOUBLE_EQ(boundary.escaped_start->y, center(map, 15, 23).y);
  options.start_escape.max_radius = 0.0;
  expectOccupied(goal, message);
}

TEST_F(StartEscapeTest, RejectsStartEnclosedByLethalCells)
{
  for (unsigned int y = 14; y <= 16; ++y) {
    for (unsigned int x = 14; x <= 16; ++x) {
      map.setCost(x, y, LETHAL_OBSTACLE);
    }
  }
  map.setCost(15, 15, INSCRIBED_INFLATED_OBSTACLE);
  map.setCost(17, 15, FREE_SPACE);
  expectOccupied(center(map, 17, 15), "Start occupied (cost=253, no escape within radius)");
}

TEST_F(StartEscapeTest, RejectsInscribedStartWhenDisabled)
{
  options.start_escape.enabled = false;
  map.setCost(16, 15, FREE_SPACE);
  expectOccupied(center(map, 16, 15), "Start occupied (cost=253, start_escape disabled)");
}

TEST_F(StartEscapeTest, DoesNotEscapeFromSoftCost)
{
  map.setCost(15, 15, 200);
  map.setCost(16, 15, FREE_SPACE);
  const auto result = plan(center(map, 16, 15));
  EXPECT_FALSE(result.escaped_start);
  ASSERT_FALSE(result.points.empty());
  EXPECT_DOUBLE_EQ(result.points.front().x, start.x);
  EXPECT_DOUBLE_EQ(result.points.front().y, start.y);
}

TEST_F(StartEscapeTest, UnknownPolicyAppliesToStartAndConnector)
{
  const Point goal = center(map, 17, 15);
  map.setCost(17, 15, FREE_SPACE);
  map.setCost(15, 15, NO_INFORMATION);
  expectOccupied(goal, "Start occupied (cost=255)");
  options.allow_unknown = true;
  EXPECT_FALSE(plan(start).escaped_start);

  map.setCost(15, 15, INSCRIBED_INFLATED_OBSTACLE);
  map.setCost(16, 15, NO_INFORMATION);
  map.setCost(14, 15, LETHAL_OBSTACLE);
  map.setCost(15, 14, LETHAL_OBSTACLE);
  map.setCost(15, 16, LETHAL_OBSTACLE);
  options.allow_unknown = false;
  expectOccupied(goal, "Start occupied (cost=253, no escape within radius)");
  options.allow_unknown = true;
  const auto result = plan(goal);
  ASSERT_TRUE(result.escaped_start);
  EXPECT_DOUBLE_EQ(result.escaped_start->x, goal.x);
}

TEST_F(StartEscapeTest, ValidatesRadius)
{
  for (double radius : {-0.1, std::numeric_limits<double>::infinity(),
      std::numeric_limits<double>::quiet_NaN()})
  {
    options.start_escape.max_radius = radius;
    EXPECT_THROW(options.validate(), std::invalid_argument);
  }
}
}  // namespace
}  // namespace voronoi_global_planner
