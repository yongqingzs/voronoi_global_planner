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
#include <random>
#include <stdexcept>
#include <vector>
#include "gtest/gtest.h"
#include "nav2_core/planner_exceptions.hpp"
#include "nav2_costmap_2d/cost_values.hpp"
#include "voronoi_global_planner/planner.hpp"

using nav2_costmap_2d::Costmap2D;
using voronoi_global_planner::Options;
using voronoi_global_planner::Planner;
using voronoi_global_planner::Point;
using voronoi_global_planner::VoronoiField;
namespace
{
std::vector<geometry_msgs::msg::Point> rectangle(double x = 0.12, double y = 0.08)
{
  std::vector<geometry_msgs::msg::Point> p(4);
  p[0].x = x; p[0].y = y; p[1].x = x; p[1].y = -y;
  p[2].x = -x; p[2].y = -y; p[3].x = -x; p[3].y = y;
  return p;
}
Options options()
{
  Options o;
  o.max_planning_time = 15.0;
  o.straightening.max_shortcut_time = 0.5;
  return o;
}
void expectSafe(
  const Costmap2D & map, const std::vector<geometry_msgs::msg::Point> & footprint,
  const Options & o, const voronoi_global_planner::Result & result, double start_yaw = 0)
{
  auto s = o.straightening; s.allow_unknown = o.allow_unknown;
  voronoi_global_planner::PathProcessor processor(map, footprint, s);
  ASSERT_FALSE(result.points.empty());
  ASSERT_TRUE(processor.validPath(result.points, start_yaw, result.final_yaw))
    << processor.lastFailure();
  for (size_t i = 1; i < result.points.size(); ++i) {
    EXPECT_LE(std::hypot(result.points[i].x - result.points[i - 1].x,
      result.points[i].y - result.points[i - 1].y), s.output_spacing + 1e-8);
  }
}

void expectRawFallback(const voronoi_global_planner::Result & result, Point start, Point goal)
{
  EXPECT_TRUE(result.used_fallback) << result.fallback_reason;
  EXPECT_FALSE(result.fallback_reason.empty());
  EXPECT_EQ(result.points.size(), result.raw_points);
  EXPECT_EQ(result.rounded_corners, 0u);
  ASSERT_GE(result.points.size(), 2u);
  EXPECT_DOUBLE_EQ(result.points.front().x, start.x);
  EXPECT_DOUBLE_EQ(result.points.front().y, start.y);
  EXPECT_DOUBLE_EQ(result.points.back().x, goal.x);
  EXPECT_DOUBLE_EQ(result.points.back().y, goal.y);
}

Costmap2D departureLoop()
{
  Costmap2D map(61, 41, 0.1, 0, 0, nav2_costmap_2d::LETHAL_OBSTACLE);
  for (unsigned y = 8; y <= 32; ++y) {
    for (unsigned x = 8; x <= 52; ++x) {
      if (y <= 12 || y >= 28 || x <= 12 || x >= 48) {
        map.setCost(x, y, nav2_costmap_2d::FREE_SPACE);
      }
    }
  }
  return map;
}

void expectDeparture(
  const voronoi_global_planner::Result & result, Point start, double direction)
{
  for (const auto & point : result.points) {
    const double progress = direction * (point.x - start.x);
    ASSERT_GE(progress, -1e-8);
    if (progress >= 0.5) {return;}
  }
  ADD_FAILURE() << "Path did not depart along the expected branch";
}
}  // namespace

TEST(VoronoiField, ExactDistancesMatchBruteForceAndSkeletonCentersCorridor)
{
  Costmap2D map(31, 19, 0.1, -3.2, -0.7);
  std::mt19937 random(42);
  std::vector<Point> sites;
  for (int y = -1; y <= 19; ++y) {
    for (int x = -1; x <= 31; ++x) {
      if (x == -1 || y == -1 || x == 31 || y == 19 || random() % 17 == 0) {
        sites.push_back({static_cast<double>(x), static_cast<double>(y)});
        if (x >= 0 && y >= 0 && x < 31 && y < 19) {map.setCost(x, y, 254);}
      }
    }
  }
  VoronoiField field;
  ASSERT_TRUE(field.update(map, false));
  for (int y = 0; y < 19; ++y) {
    for (int x = 0; x < 31; ++x) {
      double expected = std::numeric_limits<double>::infinity();
      for (const auto & p : sites) {
        expected = std::min(expected, std::hypot(x - p.x, y - p.y));
      }
      const double actual = field.obstacleDistance(y * 31 + x);
      EXPECT_LE(actual, expected * 0.1);
      EXPECT_NEAR(actual, expected * 0.1, expected * 0.1 * std::numeric_limits<float>::epsilon());
    }
  }
  Costmap2D corridor(100, 21, 0.1, 0, 0);
  for (unsigned x = 0; x < 100; ++x) {
    corridor.setCost(x, 0, 254); corridor.setCost(x, 20, 254);
                                                                                                }
  field.update(corridor, false);
  EXPECT_EQ(field.skeleton()[10 * 100 + 50], 1u);
  EXPECT_EQ(field.skeleton()[3 * 100 + 50], 0u);
  EXPECT_NEAR(field.skeletonDistance(3 * 100 + 50), 0.6, 0.100001);
}

TEST(VoronoiField, CacheHandlesObstacleRemovalUnknownPolicyOriginAndSize)
{
  Costmap2D map(30, 20, 0.1, 0, 0);
  VoronoiField field;
  EXPECT_TRUE(field.update(map, false)); EXPECT_FALSE(field.update(map, false));
  map.setCost(10, 10, 200); EXPECT_FALSE(field.update(map, false));
  map.setCost(10, 10, 254); EXPECT_TRUE(field.update(map, false));
  EXPECT_DOUBLE_EQ(field.obstacleDistance(310), 0.0);
  map.setCost(10, 10, 0); EXPECT_TRUE(field.update(map, false));
  EXPECT_GT(field.obstacleDistance(310), 0.0);
  map.setCost(10, 10, 255); EXPECT_TRUE(field.update(map, false));
  EXPECT_TRUE(field.update(map, true)); EXPECT_GT(field.obstacleDistance(310), 0.0);
  map.resizeMap(17, 41, 0.2, -5, 6);
  EXPECT_TRUE(field.update(map, false)); EXPECT_EQ(field.skeleton().size(), 697u);
  EXPECT_FALSE(field.update(map, false));
  map.resizeMap(17, 41, 0.2, -6, 6); EXPECT_TRUE(field.update(map, false));
}

TEST(VoronoiField, CancellationDoesNotCommitPartialCache)
{
  Costmap2D map(80, 70, 0.1, 0, 0);
  VoronoiField field;
  field.update(map, false); map.setCost(30, 30, 254);
  int calls = 0;
  EXPECT_THROW(field.update(map, false, [&]() {
      if (++calls == 100) {throw nav2_core::PlannerCancelled("test");}
  }), nav2_core::PlannerCancelled);
  EXPECT_TRUE(field.update(map, false));
  EXPECT_DOUBLE_EQ(field.obstacleDistance(30 * 80 + 30), 0.0);
}

TEST(VoronoiPlanner, OpenMapStraightensAndPreservesExactEndpoints)
{
  Costmap2D map(80, 60, 0.1, -2, -2);
  Planner planner; auto o = options();
  o.voronoi_weight = 0; o.clearance_weight = 0;
  const auto result = planner.plan(map, rectangle(), {-0.43, 0.17}, 0, {4.13, 0.17}, 0.4, o);
  EXPECT_FALSE(result.used_fallback);
  EXPECT_GT(result.grid_expanded, 0u);
  EXPECT_DOUBLE_EQ(result.points.front().x, -0.43);
  EXPECT_DOUBLE_EQ(result.points.back().x, 4.13);
  EXPECT_DOUBLE_EQ(result.points.back().y, 0.17);
  EXPECT_DOUBLE_EQ(result.final_yaw, 0.4);
  for (const auto & p : result.points) {
    EXPECT_NEAR(p.y, 0.17, 1e-8);
                                                                     }
  expectSafe(map, rectangle(), o, result);
  EXPECT_FALSE(planner.plan(map, rectangle(), {-0.43, 0.17}, 0, {4.13, 0.17}, 0.4,
    o).field_rebuilt);
}

TEST(VoronoiPlanner, DetoursAroundThinWallAndRespondsToObstacleChanges)
{
  Costmap2D map(70, 50, 0.1, 0, 0);
  for (unsigned y = 0; y < 32; ++y) {
    map.setCost(35, y, 254);
                                                             }
  Planner planner; auto o = options(); o.try_grid_path_first = false;
  const auto result = planner.plan(map, rectangle(), {1.05, 2.05}, 0, {5.55, 2.05}, 0, o);
  expectSafe(map, rectangle(), o, result);
  EXPECT_GT(std::max_element(result.points.begin(), result.points.end(),
    [](Point a, Point b) {return a.y < b.y;})->y, 3.2);
  for (unsigned y = 32; y < 50; ++y) {
    map.setCost(35, y, 254);
                                                              }
  EXPECT_THROW(planner.plan(map, rectangle(), {1.05, 2.05}, 0, {5.55, 2.05}, 0, o),
    nav2_core::NoValidPathCouldBeFound);
}

TEST(VoronoiPlanner, StartHeadingSelectsForwardBranchThroughoutDeparture)
{
  const auto map = departureLoop();
  const Point start{2.75, 1.05}, goal{3.05, 3.05};
  const auto footprint = rectangle(0.02, 0.02);
  Planner planner;
  for (bool grid_first : {true, false}) {
    auto o = options();
    o.try_grid_path_first = grid_first;
    const auto east = planner.plan(map, footprint, start, 0, goal, 0, o);
    const auto west = planner.plan(map, footprint, start, std::acos(-1.0), goal, 0, o);
    // The west branch is shorter, so a bias on only the first edge is insufficient.
    expectDeparture(east, start, 1.0);
    expectDeparture(west, start, -1.0);
  }
}

TEST(VoronoiPlanner, StartHeadingAllowsReverseOutOfDeadEnd)
{
  auto map = departureLoop();
  for (unsigned y = 8; y <= 12; ++y) {
    map.setCost(30, y, nav2_costmap_2d::LETHAL_OBSTACLE);
  }
  const Point start{2.85, 1.05}, goal{3.05, 3.05};
  const auto footprint = rectangle(0.02, 0.02);
  Planner planner;
  for (bool grid_first : {true, false}) {
    auto o = options();
    o.try_grid_path_first = grid_first;
    const auto result = planner.plan(map, footprint, start, 0, goal, 0, o);
    expectDeparture(result, start, -1.0);
    EXPECT_DOUBLE_EQ(result.points.back().x, goal.x);
    EXPECT_DOUBLE_EQ(result.points.back().y, goal.y);
  }
}

TEST(VoronoiPlanner, ZeroStartHeadingWeightOrRadiusDisablesBias)
{
  const auto map = departureLoop();
  const Point start{2.75, 1.05}, goal{3.05, 3.05};
  const auto footprint = rectangle(0.02, 0.02);
  Planner planner;
  for (bool grid_first : {true, false}) {
    auto o = options();
    o.try_grid_path_first = grid_first;
    o.start_heading_weight = 0.0;
    expectDeparture(planner.plan(map, footprint, start, 0, goal, 0, o), start, -1.0);
    o.start_heading_weight = Options{}.start_heading_weight;
    o.start_heading_radius = 0.0;
    const auto result = planner.plan(map, footprint, start, 0, goal, 0, o);
    expectDeparture(result, start, -1.0);
    EXPECT_FALSE(result.guidance_rebuilt);
  }
}

TEST(VoronoiPlanner, StartHeadingOptionsMustBeFiniteAndNonnegative)
{
  for (double invalid : {-1.0, std::numeric_limits<double>::infinity(),
      std::numeric_limits<double>::quiet_NaN()})
  {
    auto o = options();
    o.start_heading_weight = invalid;
    EXPECT_THROW(o.validate(), std::invalid_argument);
    o = options();
    o.start_heading_radius = invalid;
    EXPECT_THROW(o.validate(), std::invalid_argument);
  }
}

TEST(VoronoiPlanner, VoronoiPreferenceSurvivesStraighteningWithoutInflation)
{
  Costmap2D map(90, 31, 0.1, 0, 0);
  for (unsigned x = 0; x < 90; ++x) {
    map.setCost(x, 0, 254); map.setCost(x, 30, 254);
                                                                                     }
  Planner planner; auto o = options();
  o.voronoi_weight = 20; o.clearance_weight = 4; o.influence_distance = 3.0;
  const auto result = planner.plan(map, rectangle(), {1.05, 0.55}, 0, {7.55, 0.55}, 0, o);
  expectSafe(map, rectangle(), o, result);
  double middle_sum = 0; size_t middle_count = 0;
  for (const auto & p : result.points) {
    if (p.x > 3 && p.x < 6) {middle_sum += p.y; ++middle_count;}
  }
  ASSERT_GT(middle_count, 0u);
  EXPECT_GT(middle_sum / middle_count, 1.05);
}

TEST(VoronoiPlanner, LongRectanglePassesNarrowCorridorWithoutCircumscribedCircleRejection)
{
  Costmap2D map(70, 30, 0.1, 0, 0);
  for (unsigned x = 0; x < 70; ++x) {
    for (unsigned y = 0; y < 30; ++y) {
      if (y < 11 || y > 18) {
        map.setCost(x, y, 254);
      }
    }
  }
  Planner planner; auto o = options();
  const auto footprint = rectangle(0.5, 0.235);
  const auto result = planner.plan(map, footprint, {1.05, 1.45}, 0, {5.55, 1.45}, 0, o);
  expectSafe(map, footprint, o, result);
  const double requested_yaw = 1.57079632679;
  const auto fallback = planner.plan(map, footprint, {1.05, 1.45}, 0,
      {5.55, 1.45}, requested_yaw, o);
  expectRawFallback(fallback, {1.05, 1.45}, {5.55, 1.45});
  EXPECT_DOUBLE_EQ(fallback.final_yaw, requested_yaw);
  const auto rotation = planner.plan(
    map, footprint, {1.05, 1.45}, 0, {1.05, 1.45}, requested_yaw, o);
  EXPECT_TRUE(rotation.used_fallback);
  EXPECT_FALSE(rotation.fallback_reason.empty());
  EXPECT_EQ(rotation.points.size(), 1u);
  EXPECT_DOUBLE_EQ(rotation.final_yaw, requested_yaw);
  auto strict = o;
  strict.strict_footprint_validation = true;
  EXPECT_THROW(planner.plan(map, footprint, {1.05, 1.45}, 0,
    {1.05, 1.45}, requested_yaw, strict), nav2_core::NoValidPathCouldBeFound);
  o.use_final_approach_orientation = true;
  const auto approach = planner.plan(map, footprint, {1.05, 1.45}, 0, {5.55, 1.45}, 1.57079632679,
    o);
  EXPECT_NEAR(approach.final_yaw, 0, 1e-7);
  expectSafe(map, footprint, o, approach);
}

TEST(VoronoiPlanner, NarrowAisleReturnsRawPathWithExactOffGridEndpoints)
{
  const double resolution = static_cast<double>(0.1f);
  Costmap2D map(250, 150, resolution, 0, 0);
  const unsigned char aisle_costs[] = {253, 253, 240, 178, 132, 97, 132, 178, 240, 253, 253};
  for (unsigned int x = 0; x < map.getSizeInCellsX(); ++x) {
    for (unsigned int y = 0; y < map.getSizeInCellsY(); ++y) {
      map.setCost(x, y, y >= 65 && y <= 75 ? aisle_costs[y - 65] : 254);
    }
  }
  Planner planner;
  auto o = options();
  o.straightening.min_clearance = 0.02;
  const auto footprint = rectangle(0.55, 0.285);
  const Point start{7.0, 6.93}, goal{17.0, 7.13};
  for (int peak : {30, 5}) {
    o.straightening.peak_cost_tolerance = peak;
    const auto fallback = planner.plan(map, footprint, start, 0, goal, 0, o);
    expectRawFallback(fallback, start, goal);
    ASSERT_GT(fallback.points.size(), 2u);
    double x, y;
    unsigned int mx, my;
    ASSERT_TRUE(map.worldToMap(start.x, start.y, mx, my));
    map.mapToWorld(mx, my, x, y);
    EXPECT_DOUBLE_EQ(fallback.points[1].x, x);
    EXPECT_DOUBLE_EQ(fallback.points[1].y, y);
  }
}

TEST(VoronoiPlanner, InscribedFallbackCrossesPinchedDoorway)
{
  using nav2_costmap_2d::INSCRIBED_INFLATED_OBSTACLE;
  using nav2_costmap_2d::LETHAL_OBSTACLE;
  Costmap2D map(40, 24, 0.175, 0, 0);
  // Four inscribed cells fill a 0.7 m opening in a lethal wall.
  for (unsigned int y = 0; y < map.getSizeInCellsY(); ++y) {
    map.setCost(20, y, y >= 10 && y < 14 ? INSCRIBED_INFLATED_OBSTACLE : LETHAL_OBSTACLE);
  }
  Point start, goal;
  map.mapToWorld(8, 11, start.x, start.y);
  map.mapToWorld(32, 11, goal.x, goal.y);
  const auto footprint = rectangle(0.45, 0.22);
  Planner planner;
  auto o = options();
  for (bool grid_first : {true, false}) {
    o.try_grid_path_first = grid_first;
    o.allow_inscribed_fallback = true;
    const auto result = planner.plan(map, footprint, start, 0, goal, 0, o);
    EXPECT_TRUE(result.used_inscribed_fallback);
    ASSERT_FALSE(result.points.empty());
    EXPECT_DOUBLE_EQ(result.points.back().x, goal.x);
    EXPECT_DOUBLE_EQ(result.points.back().y, goal.y);
    auto safety_options = o.straightening;
    safety_options.max_center_cost = INSCRIBED_INFLATED_OBSTACLE;
    voronoi_global_planner::PathProcessor safety(map, footprint, safety_options);
    EXPECT_TRUE(safety.validPath(result.points, 0, result.final_yaw)) << safety.lastFailure();

    auto strict = o;
    strict.strict_footprint_validation = true;
    EXPECT_THROW(planner.plan(map, rectangle(0.45, 0.40), start, 0, goal, 0, strict),
      nav2_core::NoValidPathCouldBeFound);
    o.allow_inscribed_fallback = false;
    EXPECT_THROW(planner.plan(map, footprint, start, 0, goal, 0, o),
      nav2_core::NoValidPathCouldBeFound);
  }
}

TEST(VoronoiPlanner, UnknownWallPolicyAppliesToFullFootprint)
{
  Costmap2D map(55, 30, 0.1, 0, 0);
  for (unsigned y = 0; y < 30; ++y) {
    map.setCost(25, y, 255);
                                                             }
  Planner planner; auto o = options();
  EXPECT_THROW(planner.plan(map, rectangle(), {1.05, 1.55}, 0, {4.05, 1.55}, 0, o),
    nav2_core::NoValidPathCouldBeFound);
  o.allow_unknown = true;
  const auto result = planner.plan(map, rectangle(), {1.05, 1.55}, 0, {4.05, 1.55}, 0, o);
  expectSafe(map, rectangle(), o, result);
}

TEST(VoronoiPlanner, SlantedCorridorUsesValidatedContinuousShortcut)
{
  Costmap2D map(80, 60, 0.1, 0, 0);
  for (unsigned y = 0; y < 60; ++y) {
    for (unsigned x = 0; x < 80; ++x) {
      const double center_y = 1.5 + 0.25 * (x + 0.5) * 0.1;
      if (std::abs((y + 0.5) * 0.1 - center_y) > 0.45) {map.setCost(x, y, 254);}
    }
  }
  Planner planner; auto o = options(); o.voronoi_weight = 0; o.clearance_weight = 0;
  const double yaw = std::atan(0.25);
  const auto footprint = rectangle(0.5, 0.235);
  const auto result = planner.plan(map, footprint, {1.05, 1.7625}, yaw, {6.05, 3.0125}, yaw, o);
  EXPECT_FALSE(result.used_fallback);
  expectSafe(map, footprint, o, result, yaw);
}

TEST(VoronoiPlanner, DiagonalGridConnectionFallsBackAfterFootprintValidationFails)
{
  Costmap2D map(6, 6, 0.1, 0, 0, 254);
  map.setCost(2, 2, 0);
  map.setCost(3, 3, 0);
  Planner planner;
  auto o = options();
  for (bool grid_first : {true, false}) {
    o.try_grid_path_first = grid_first;
    const auto fallback = planner.plan(map, rectangle(0.02, 0.02),
        {0.25, 0.25}, 0, {0.35, 0.35}, 0, o);
    expectRawFallback(fallback, {0.25, 0.25}, {0.35, 0.35});
    EXPECT_EQ(fallback.points.size(), 2u);
  }
}

TEST(VoronoiPlanner, PlansFromNearWallWithSamplingMarginOrFootprintOverlap)
{
  Costmap2D map(80, 30, 0.1, 0, 0);
  for (unsigned int x = 0; x < 80; ++x) {
    map.setCost(x, 4, 254);
    map.setCost(x, 20, 254);
  }
  const auto footprint = rectangle(0.495, 0.245);
  auto o = options();
  o.strict_footprint_validation = true;
  const double yaw = -0.35;
  const Point start{1.05, 1.995 - 0.495 * std::abs(std::sin(yaw)) - 0.245 * std::cos(yaw)};
  const Point goal{5.05, 1.25};
  voronoi_global_planner::PathProcessor safety(map, footprint, o.straightening);
  ASSERT_TRUE(safety.validPose(start, yaw));
  ASSERT_FALSE(safety.validSweptPose(start, yaw));
  Planner planner;
  const auto result = planner.plan(map, footprint, start, yaw, goal, 0, o);
  ASSERT_GT(result.points.size(), 1u);
  EXPECT_DOUBLE_EQ(result.points.front().y, start.y);
  EXPECT_LT(result.points[1].y, start.y);
  EXPECT_DOUBLE_EQ(result.points.back().y, goal.y);

  const Point overlap{start.x, start.y + 0.05};
  ASSERT_FALSE(safety.validPose(overlap, yaw));
  unsigned int x, y;
  ASSERT_TRUE(map.worldToMap(overlap.x, overlap.y, x, y));
  ASSERT_LT(map.getCost(x, y), 253);
  const auto expect_escape = [&](const Options & options) {
      const auto escaped = planner.plan(map, footprint, overlap, yaw, goal, 0, options);
      ASSERT_TRUE(escaped.escaped_start);
      ASSERT_GT(escaped.footprint_escape_poses, 1u);
      EXPECT_DOUBLE_EQ(escaped.points.front().y, overlap.y);
      EXPECT_DOUBLE_EQ(escaped.points.back().y, goal.y);
    };
  expect_escape(o);

  for (unsigned char cost : {254, 255}) {
    map.setCost(x, y, cost);
    EXPECT_THROW(planner.plan(map, footprint, overlap, yaw, goal, 0, o), nav2_core::StartOccupied);
  }
  auto allow_unknown = o;
  allow_unknown.allow_unknown = true;
  expect_escape(allow_unknown);
}

TEST(VoronoiPlanner, EscapesAngledStartFootprintAtActualYaw)
{
  Costmap2D map(120, 70, 0.05, 0, 0);
  map.setCost(80, 30, nav2_costmap_2d::LETHAL_OBSTACLE);
  map.setCost(81, 30, nav2_costmap_2d::LETHAL_OBSTACLE);
  const Point start{4.05, 2.05};
  const Point goal{1.25, 2.0};
  constexpr double start_yaw = 2.05;
  constexpr double goal_yaw = M_PI;
  const auto footprint = rectangle(0.5, 0.25);
  auto o = options();
  o.strict_footprint_validation = true;
  voronoi_global_planner::PathProcessor safety(map, footprint, o.straightening);
  ASSERT_TRUE(safety.footprintOverlapsObstacle(start, start_yaw));
  ASSERT_TRUE(safety.validPose(start, goal_yaw));
  for (const bool grid_first : {true, false}) {
    o.try_grid_path_first = grid_first;
    Planner planner;
    const auto result = planner.plan(map, footprint, start, start_yaw, goal, goal_yaw, o);
    ASSERT_TRUE(result.escaped_start);
    ASSERT_GT(result.footprint_escape_poses, 1u);
    ASSERT_LT(result.footprint_escape_poses, result.points.size());
    EXPECT_DOUBLE_EQ(result.points.front().x, start.x);
    EXPECT_DOUBLE_EQ(result.points.front().y, start.y);
    EXPECT_DOUBLE_EQ(result.points.back().x, goal.x);
    EXPECT_DOUBLE_EQ(result.points.back().y, goal.y);
    EXPECT_DOUBLE_EQ(result.final_yaw, goal_yaw);
    EXPECT_FALSE(result.used_fallback) << result.fallback_reason;
    for (size_t i = 1; i < result.footprint_escape_poses; ++i) {
      const auto p = result.points[i];
      const double dx = p.x - start.x, dy = p.y - start.y;
      EXPECT_LE(std::hypot(dx, dy), o.start_escape.max_radius);
    }
    const auto handoff = result.points.begin() + result.footprint_escape_poses - 1;
    EXPECT_DOUBLE_EQ(handoff->x, result.escaped_start->x);
    EXPECT_DOUBLE_EQ(handoff->y, result.escaped_start->y);
    EXPECT_TRUE(safety.validPath({handoff, result.points.end()}, start_yaw, result.final_yaw))
      << safety.lastFailure();
  }
}

TEST(VoronoiPlanner, OmnidirectionalFootprintEscapeMovesLaterallyFromParallelWall)
{
  Costmap2D map(80, 40, 0.1, 0, 0);
  for (unsigned int x = 0; x < map.getSizeInCellsX(); ++x) {
    map.setCost(x, 7, 254);
                                                                                   }
  const Point start{1.05, 0.65};
  const Point goal{5.05, 0.65};
  Planner planner;
  auto o = options();
  o.start_escape.max_radius = 0.10;
  const auto footprint = rectangle(0.12, 0.08);
  const auto result = planner.plan(map, footprint, start, 0, goal, 0, o);
  ASSERT_TRUE(result.escaped_start);
  EXPECT_DOUBLE_EQ(result.escaped_start->x, start.x);
  EXPECT_LT(result.escaped_start->y, start.y);
  EXPECT_LE(start.y - result.escaped_start->y, o.start_escape.max_radius);
  EXPECT_GT(result.footprint_escape_poses, 1u);
  voronoi_global_planner::PathProcessor safety(map, footprint, o.straightening);
  EXPECT_TRUE(safety.validPose(*result.escaped_start, 0));
  EXPECT_DOUBLE_EQ(result.points.front().x, start.x);
  EXPECT_DOUBLE_EQ(result.points.front().y, start.y);
  EXPECT_DOUBLE_EQ(result.points.back().x, goal.x);
  EXPECT_DOUBLE_EQ(result.points.back().y, goal.y);
}

TEST(VoronoiPlanner, RelaxedFootprintFallbackReturnsRawTopologyAndStrictRejects)
{
  Costmap2D map(80, 40, 0.1, 0, 0);
  for (unsigned int x = 0; x < map.getSizeInCellsX(); ++x) {
    map.setCost(x, 7, 254);
                                                                                   }
  const Point start{1.05, 0.65};
  const Point goal{5.05, 0.65};
  const auto footprint = rectangle(0.12, 0.08);
  Planner planner;
  auto relaxed = options();
  const auto expect_fallback = [&]() {
      const auto fallback = planner.plan(map, footprint, start, 0, goal, 0, relaxed);
      expectRawFallback(fallback, start, goal);
      EXPECT_FALSE(fallback.escaped_start);
      EXPECT_NE(fallback.fallback_reason.find("Start footprint blocked"), std::string::npos);
      for (size_t i = 0; i < fallback.points.size(); ++i) {
        const auto point = fallback.points[i];
        unsigned int x, y;
        ASSERT_TRUE(map.worldToMap(point.x, point.y, x, y));
        EXPECT_LT(map.getCost(x, y), 253);
        if (i > 0) {
          const auto previous = fallback.points[i - 1];
          EXPECT_LE(std::hypot(point.x - previous.x, point.y - previous.y),
            std::sqrt(2.0) * map.getResolution() + 1e-8);
        }
      }
      auto strict = relaxed;
      strict.strict_footprint_validation = true;
      EXPECT_THROW(planner.plan(map, footprint, start, 0, goal, 0, strict),
        nav2_core::StartOccupied);
    };
  for (double radius : {0.01, 0.0}) {
    relaxed.start_escape.max_radius = radius;
    expect_fallback();
  }
  relaxed.start_escape.max_radius = 0.4;
  relaxed.start_escape.enabled = false;
  expect_fallback();
  relaxed.start_escape.enabled = true;
  for (unsigned int x = 0; x < map.getSizeInCellsX(); ++x) {
    map.setCost(x, 7, 255);
                                                                                   }
  expect_fallback();
}

TEST(VoronoiPlanner, RejectsFootprintEscapeThatWouldHitNewCells)
{
  Costmap2D map(100, 80, 0.05, 0, 0);
  const Point start{1.025, 1.025};
  const Point goal{3.025, start.y};
  const auto footprint = rectangle(0.3, 0.1);
  auto o = options();
  for (unsigned int x = 0; x < map.getSizeInCellsX(); ++x) {
    map.setCost(x, 18, 254);
    map.setCost(x, 23, 254);
  }
  Planner planner;
  o.strict_footprint_validation = true;
  const auto expect_blocked = [&]() {
      try {
        planner.plan(map, footprint, start, 0, goal, 0, o);
        FAIL() << "Expected an occupied start footprint";
      } catch (const nav2_core::StartOccupied & e) {
        EXPECT_NE(std::string(e.what()).find("Start footprint blocked"), std::string::npos);
      }
    };
  expect_blocked();
  EXPECT_EQ(planner.field().revision(), 0u);
}

TEST(VoronoiPlanner, RejectsContinuationIntoLethalCellsClearedByEscape)
{
  Costmap2D map(80, 60, 0.05, 0, 0);
  map.setCost(20, 18, 254);
  const Point start{1.025, 1.025};
  const auto footprint = rectangle(0.3, 0.1);
  auto o = options();
  Planner planner;
  ASSERT_TRUE(planner.plan(map, footprint, start, 0, {3.025, start.y}, 0, o).escaped_start);
  const auto fallback = planner.plan(map, footprint, start, 0, start, 0, o);
  ASSERT_TRUE(fallback.escaped_start);
  ASSERT_TRUE(fallback.used_fallback);
  EXPECT_NE(fallback.fallback_reason.find("failed swept-footprint validation"), std::string::npos);
  ASSERT_GT(fallback.points.size(), fallback.footprint_escape_poses);
  EXPECT_DOUBLE_EQ(fallback.points.front().x, start.x);
  EXPECT_DOUBLE_EQ(fallback.points.front().y, start.y);
  EXPECT_DOUBLE_EQ(fallback.points.back().x, start.x);
  EXPECT_DOUBLE_EQ(fallback.points.back().y, start.y);
  o.strict_footprint_validation = true;
  EXPECT_THROW(planner.plan(map, footprint, start, 0, start, 0, o),
    nav2_core::NoValidPathCouldBeFound);
}

TEST(VoronoiPlanner, SoftBlockedStartCanConnectToTraversableGrid)
{
  Costmap2D map(60, 40, 0.1, 0, 0);
  const Point start{1.025, 1.05};
  const Point goal{3.05, 1.05};
  const auto footprint = rectangle();
  auto o = options();
  o.straightening.max_center_cost = 100;
  o.straightening.output_spacing = 0.025;
  Planner planner;
  unsigned int x, y;
  ASSERT_TRUE(map.worldToMap(start.x, start.y, x, y));
  map.setCost(x, y, 150);
  for (bool grid_first : {false, true}) {
    o.try_grid_path_first = grid_first;
    const auto result = planner.plan(map, footprint, start, 0, goal, 0, o);
    ASSERT_GT(result.points.size(), 2u);
    EXPECT_FALSE(result.escaped_start);
    EXPECT_DOUBLE_EQ(result.points.front().x, start.x);
    EXPECT_DOUBLE_EQ(result.points.back().x, goal.x);
    EXPECT_LT(result.points[1].x, 1.1);
    voronoi_global_planner::PathProcessor safety(map, footprint, o.straightening);
    EXPECT_TRUE(safety.validStartEscape(result.points, 0, result.final_yaw));
  }
}

TEST(VoronoiPlanner, GoalToleranceReturnsAReachableNearbyCell)
{
  Costmap2D map(50, 35, 0.1, 0, 0); map.setCost(35, 15, 254);
  Planner planner; auto o = options();
  EXPECT_THROW(planner.plan(map, rectangle(), {1.05, 1.55}, 0, {3.55, 1.55}, 0, o),
    nav2_core::GoalOccupied);
  o.tolerance = 0.5; o.max_on_approach_iterations = 100;
  const auto result = planner.plan(map, rectangle(), {1.05, 1.55}, 0, {3.55, 1.55}, 0, o);
  EXPECT_GT(result.grid_expanded, 0u);
  EXPECT_FALSE(result.escaped_goal);
  EXPECT_TRUE(result.used_tolerance);
  EXPECT_LE(std::hypot(result.points.back().x - 3.55, result.points.back().y - 1.55), 0.5 + 1e-9);
  unsigned int x, y;
  ASSERT_TRUE(map.worldToMap(result.points.back().x, result.points.back().y, x, y));
  EXPECT_LT(map.getCost(x, y), 253);
}

TEST(VoronoiPlanner, InscribedGoalEscapesBeyondTolerance)
{
  Costmap2D map(60, 40, 0.05, 0, 0);
  for (unsigned int y = 0; y < map.getSizeInCellsY(); ++y) {
    for (unsigned int x = 30; x < map.getSizeInCellsX(); ++x) {
      map.setCost(x, y, nav2_costmap_2d::INSCRIBED_INFLATED_OBSTACLE);
    }
  }
  Point goal, escaped;
  map.mapToWorld(34, 20, goal.x, goal.y);
  map.mapToWorld(29, 20, escaped.x, escaped.y);
  ASSERT_NEAR(goal.x - escaped.x, 0.25, 1e-9);
  const Point start{0.525, escaped.y};
  const auto footprint = rectangle(0.01, 0.01);
  Planner planner;
  auto o = options();
  o.tolerance = 0.1;
  for (bool grid_first : {true, false}) {
    o.try_grid_path_first = grid_first;
    const auto result = planner.plan(map, footprint, start, 0, goal, 0, o);
    ASSERT_TRUE(result.escaped_goal);
    EXPECT_TRUE(result.used_tolerance);
    EXPECT_DOUBLE_EQ(result.escaped_goal->x, escaped.x);
    EXPECT_DOUBLE_EQ(result.escaped_goal->y, escaped.y);
    ASSERT_FALSE(result.points.empty());
    EXPECT_DOUBLE_EQ(result.points.back().x, escaped.x);
    EXPECT_DOUBLE_EQ(result.points.back().y, escaped.y);
  }

  // Even when A* starts in the target cell, the route ends at its center.
  const Point off_center_start{escaped.x - 0.01, escaped.y};
  const auto same_cell = planner.plan(map, footprint, off_center_start, 0, goal, 0, o);
  ASSERT_FALSE(same_cell.points.empty());
  EXPECT_DOUBLE_EQ(same_cell.points.front().x, off_center_start.x);
  EXPECT_DOUBLE_EQ(same_cell.points.back().x, escaped.x);

  o.goal_escape.enabled = false;
  EXPECT_THROW(planner.plan(map, footprint, start, 0, goal, 0, o),
    nav2_core::NoValidPathCouldBeFound);
  o.goal_escape.enabled = true;
  o.goal_escape.max_radius = 0.2;
  EXPECT_THROW(planner.plan(map, footprint, start, 0, goal, 0, o),
    nav2_core::NoValidPathCouldBeFound);
  o.tolerance = 0.3;
  EXPECT_TRUE(planner.plan(map, footprint, start, 0, goal, 0, o).escaped_goal);
}

TEST(VoronoiPlanner, InscribedGoalWithZeroToleranceIsOccupied)
{
  Costmap2D map(40, 30, 0.05, 0, 0);
  map.setCost(30, 15, nav2_costmap_2d::INSCRIBED_INFLATED_OBSTACLE);
  Planner planner;
  EXPECT_THROW(planner.plan(map, rectangle(), {0.525, 0.775}, 0, {1.525, 0.775}, 0, options()),
    nav2_core::GoalOccupied);
}

TEST(VoronoiPlanner, GoalEscapeRejectsLethalGoalAndBlockedConnectors)
{
  using nav2_costmap_2d::INSCRIBED_INFLATED_OBSTACLE;
  using nav2_costmap_2d::LETHAL_OBSTACLE;
  using nav2_costmap_2d::NO_INFORMATION;
  Costmap2D map(40, 30, 0.05, 0, 0, INSCRIBED_INFLATED_OBSTACLE);
  for (unsigned int x = 10; x <= 25; ++x) {
    map.setCost(x, 15, 0);
                                                                 }
  const Point start{0.525, 0.775}, goal{1.525, 0.775};
  const auto footprint = rectangle(0.01, 0.01);
  Planner planner;
  auto o = options();
  o.tolerance = 0.1;
  o.strict_footprint_validation = true;
  for (auto blocked : {LETHAL_OBSTACLE, NO_INFORMATION}) {
    map.setCost(30, 15, blocked);
    EXPECT_THROW(planner.plan(map, footprint, start, 0, goal, 0, o),
      nav2_core::NoValidPathCouldBeFound);

    map.setCost(30, 15, INSCRIBED_INFLATED_OBSTACLE);
    map.setCost(27, 15, blocked);
    EXPECT_THROW(planner.plan(map, footprint, start, 0, goal, 0, o),
      nav2_core::NoValidPathCouldBeFound);
    map.setCost(27, 15, INSCRIBED_INFLATED_OBSTACLE);
  }

  // The replacement cell is visible from the goal but disconnected from the start.
  map.setCost(24, 15, LETHAL_OBSTACLE);
  EXPECT_THROW(planner.plan(map, footprint, start, 0, goal, 0, o),
    nav2_core::NoValidPathCouldBeFound);
}

TEST(VoronoiPlanner, ValidatesGoalEscapeRadius)
{
  auto o = options();
  for (double radius : {-0.1, std::numeric_limits<double>::infinity(),
      std::numeric_limits<double>::quiet_NaN()})
  {
    o.goal_escape.max_radius = radius;
    EXPECT_THROW(o.validate(), std::invalid_argument);
  }
}

TEST(VoronoiPlanner, HighCostRegionAndAlternateTopologyRemainAvailable)
{
  Costmap2D map(80, 55, 0.1, 0, 0);
  for (unsigned y = 16; y < 36; ++y) {
    for (unsigned x = 30; x < 50; ++x) {
      map.setCost(x, y, 240);
    }
  }
  Planner planner; auto o = options();
  o.cost_travel_multiplier = 10;
  o.voronoi_weight = 0; o.clearance_weight = 0;
  auto result = planner.plan(map, rectangle(), {1.05, 2.55}, 0, {6.55, 2.55}, 0, o);
  expectSafe(map, rectangle(), o, result);
  for (const auto & p : result.points) {
    unsigned x, y; ASSERT_TRUE(map.worldToMap(p.x, p.y, x, y)); EXPECT_LT(map.getCost(x, y), 240);
  }
  // Give the obstacle island an inscribed inflation band so the center-cell search
  // leaves room for the footprint. Close the chosen side and check the other route.
  for (unsigned y = 14; y < 38; ++y) {
    for (unsigned x = 28; x < 52; ++x) {
      map.setCost(x, y, x >= 30 && x < 50 && y >= 16 && y < 36 ? 254 : 253);
    }
  }
  result = planner.plan(map, rectangle(), {1.05, 2.55}, 0, {6.55, 2.55}, 0, o);
  expectRawFallback(result, {1.05, 2.55}, {6.55, 2.55});
  EXPECT_EQ(result.fallback_reason, "straightening returned a fallback path");
  voronoi_global_planner::PathProcessor safety(map, rectangle(), o.straightening);
  EXPECT_TRUE(safety.validPath(result.points, 0, result.final_yaw)) << safety.lastFailure();
  bool below = false;
  for (const auto & p : result.points) {
    below = below || (p.x > 3 && p.x < 5 && p.y < 1.6);
                                                                                           }
  for (unsigned y = below ? 0 : 36; y < (below ? 16u : 55u); ++y) {
    map.setCost(40, y, 254);
                                                                                           }
  const auto rerouted = planner.plan(map, rectangle(), {1.05, 2.55}, 0, {6.55, 2.55}, 0, o);
  ASSERT_FALSE(rerouted.used_fallback) << rerouted.fallback_reason;
  expectSafe(map, rectangle(), o, rerouted);
  for (const auto & p : rerouted.points) {
    if (p.x > 3.8 && p.x < 4.2) {EXPECT_TRUE(below ? p.y > 3.6 : p.y < 1.6);}
  }
}

TEST(VoronoiPlanner, ToleranceStillPrefersReachableExactGoal)
{
  Costmap2D map(60, 40, 0.1, 0, 0);
  Planner planner; auto o = options(); o.tolerance = 0.3;
  const auto result = planner.plan(map, rectangle(), {1.05, 2.05}, 0, {4.07, 2.13}, 0, o);
  EXPECT_FALSE(result.used_tolerance);
  EXPECT_DOUBLE_EQ(result.points.back().x, 4.07);
  EXPECT_DOUBLE_EQ(result.points.back().y, 2.13);
  expectSafe(map, rectangle(), o, result);
}

TEST(VoronoiPlanner, StartEqualsGoalValidatesRotationAndOutsideBoundsAreTyped)
{
  Costmap2D map(40, 30, 0.1, 0, 0);
  Planner planner; auto o = options();
  const auto result = planner.plan(map, rectangle(), {1.03, 1.07}, 0, {1.03, 1.07}, 1.0, o);
  EXPECT_EQ(result.points.size(), 1u); expectSafe(map, rectangle(), o, result);
  EXPECT_THROW(planner.plan(map, rectangle(), {-1, 1}, 0, {2, 1}, 0, o),
    nav2_core::StartOutsideMapBounds);
  EXPECT_THROW(planner.plan(map, rectangle(), {1, 1}, 0, {8, 1}, 0, o),
    nav2_core::GoalOutsideMapBounds);
}

TEST(VoronoiPlanner, CancellationTimeoutAndInvalidOptionsDoNotReturnPartialPaths)
{
  Costmap2D map(80, 50, 0.1, 0, 0);
  Planner planner; auto o = options();
  EXPECT_THROW(planner.plan(map, rectangle(), {1, 1}, 0, {6, 3}, 0, o, [] {return true;}),
    nav2_core::PlannerCancelled);
  int calls = 0;
  EXPECT_THROW(planner.plan(map, rectangle(), {1, 1}, 0, {6, 3}, 0, o,
    [&] {return ++calls > 300;}), nav2_core::PlannerCancelled);
  o.max_planning_time = 1e-12;
  EXPECT_THROW(planner.plan(map, rectangle(), {1, 1}, 0, {6, 3}, 0, o), nav2_core::PlannerTimedOut);
  o = options(); o.voronoi_weight = -1;
  EXPECT_THROW(o.validate(), std::invalid_argument);
  o = options(); o.influence_distance = std::numeric_limits<double>::quiet_NaN();
  EXPECT_THROW(o.validate(), std::invalid_argument);
  EXPECT_THROW(planner.plan(Costmap2D{}, rectangle(), {1, 1}, 0, {2, 1}, 0, options()),
    std::invalid_argument);
}

TEST(VoronoiPlanner, DoublePenaltyHandlesLargeWeightsAndTinyDistances)
{
  Costmap2D map(40, 30, 0.1, 0, 0, 80);
  Planner planner;
  const Point start{1.05, 1.55}, goal{2.95, 1.55};
  const auto footprint = rectangle();
  const auto run = [&](const Options & o) {
      const auto result = planner.plan(map, footprint, start, 0, goal, 0, o);
      ASSERT_FALSE(result.points.empty());
      EXPECT_FALSE(result.used_fallback);
      EXPECT_DOUBLE_EQ(result.points.front().x, start.x);
      EXPECT_DOUBLE_EQ(result.points.back().x, goal.x);
      expectSafe(map, footprint, o, result);
    };

  auto o = options();
  o.cost_travel_multiplier = 1e40;
  run(o);

  o = options();
  o.influence_distance = std::numeric_limits<double>::min() / 8.0;
  o.preferred_clearance = o.influence_distance;
  run(o);
}

TEST(VoronoiPlanner, GuidanceCacheTracksSoftCostsOptionsAndCanceledBuilds)
{
  Costmap2D map(80, 50, 0.1, 0, 0);
  Planner planner;
  auto o = options();
  const auto run = [&](std::function<bool()> cancel = {}) {
      return planner.plan(map, rectangle(), {1, 1}, 0, {6, 3}, 0, o, cancel);
    };
  EXPECT_TRUE(run().guidance_rebuilt);
  EXPECT_FALSE(run().guidance_rebuilt);
  map.setCost(25, 20, 200);
  const auto soft_cost = run();
  EXPECT_FALSE(soft_cost.field_rebuilt);
  EXPECT_TRUE(soft_cost.guidance_rebuilt);
  EXPECT_FALSE(run().guidance_rebuilt);
  o.voronoi_weight += 1.0;
  EXPECT_TRUE(run().guidance_rebuilt);
  EXPECT_FALSE(run().guidance_rebuilt);

  // Cancel partway through recalculation, then retry on the same snapshot/options.
  o.clearance_weight += 1.0;
  int checks = 0;
  EXPECT_THROW(run([&] {return ++checks == 3;}), nav2_core::PlannerCancelled);
  EXPECT_TRUE(run().guidance_rebuilt);
  EXPECT_FALSE(run().guidance_rebuilt);
}

TEST(VoronoiPlanner, EqualCostBytesCannotHideFieldChanges)
{
  Costmap2D map(80, 50, 0.1, 0, 0);
  map.setCost(25, 40, 255);
  Planner planner;
  auto o = options();
  const auto run = [&](double offset = 0.0) {
      return planner.plan(map, rectangle(), {1 + offset, 1}, 0, {6 + offset, 3}, 0, o);
    };
  EXPECT_TRUE(run().field_rebuilt);
  EXPECT_FALSE(run().field_rebuilt);
  o.allow_unknown = true;
  EXPECT_TRUE(run().field_rebuilt);
  EXPECT_FALSE(run().field_rebuilt);

  map.updateOrigin(0.5, 0.0);
  map.setCost(25, 40, 255);
  map.setCost(20, 40, 0);
  EXPECT_TRUE(run(0.5).field_rebuilt);
  EXPECT_FALSE(run(0.5).field_rebuilt);
}

TEST(VoronoiPlanner, ExactEndpointsDoNotRequireDiagonalCellCenterSnaps)
{
  Costmap2D map(80, 40, 0.1, 0, 0);
  for (unsigned x = 0; x < 80; ++x) {
    for (unsigned y = 0; y < 40; ++y) {
      if (y < 12 || y >= 19) {map.setCost(x, y, 254);}
    }
  }
  const auto footprint = rectangle(0.495, 0.245);
  Planner planner; auto o = options(); o.try_grid_path_first = false;
  o.voronoi_weight = 0.0; o.clearance_weight = 0.0;
  voronoi_global_planner::PathProcessor safety(map, footprint, o.straightening);
  const Point start{1.0, 1.5}, goal{6.0, 1.5};
  ASSERT_TRUE(safety.validPose(start, 0));
  // Both exact endpoints lie at cell corners. Snapping 7 cm diagonally
  // requires a 45 degree rotation that this long rectangle cannot make.
  ASSERT_FALSE(safety.validPath({start, {1.05, 1.55}}, 0, 0.7853981633974483));
  const auto forward = planner.plan(map, footprint, start, 0, goal, 0, o);
  EXPECT_DOUBLE_EQ(forward.points.front().x, start.x);
  EXPECT_DOUBLE_EQ(forward.points.back().x, goal.x);
  EXPECT_DOUBLE_EQ(forward.points.back().y, goal.y);
  EXPECT_FALSE(forward.used_tolerance);
  expectSafe(map, footprint, o, forward);
  const auto reverse = planner.plan(map, footprint, goal, M_PI, start, M_PI, o);
  EXPECT_DOUBLE_EQ(reverse.points.back().x, start.x);
  expectSafe(map, footprint, o, reverse, M_PI);
}

TEST(VoronoiPlanner, EndpointConnectionsCannotJumpAcrossASealedWall)
{
  Costmap2D map(60, 40, 0.1, 0, 0);
  for (unsigned y = 0; y < 40; ++y) {
    map.setCost(29, y, nav2_costmap_2d::INSCRIBED_INFLATED_OBSTACLE);
    map.setCost(30, y, nav2_costmap_2d::LETHAL_OBSTACLE);
  }
  Planner planner; auto o = options();
  o.allow_inscribed_fallback = true;
  for (bool grid_first : {true, false}) {
    o.try_grid_path_first = grid_first;
    EXPECT_THROW(planner.plan(map, rectangle(), {2.65, 2.05}, 0,
      {3.45, 2.05}, 0, o), nav2_core::NoValidPathCouldBeFound);
  }
}
