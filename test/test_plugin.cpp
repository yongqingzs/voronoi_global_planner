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
#include <memory>
#include "gtest/gtest.h"
#include "nav2_core/planner_exceptions.hpp"
#include "pluginlib/class_loader.hpp"
#include "voronoi_global_planner/voronoi_planner.hpp"

TEST(VoronoiPlugin, LifecycleFramesCancellationAndMapResize)
{
  int argc = 0; char ** argv = nullptr; rclcpp::init(argc, argv);
  {
    auto node = std::make_shared<rclcpp_lifecycle::LifecycleNode>("voronoi_test_server");
    auto map_ros = std::make_shared<nav2_costmap_2d::Costmap2DROS>("voronoi_test_costmap");
    map_ros->set_parameter(rclcpp::Parameter("plugins", std::vector<std::string>{}));
    map_ros->set_parameter(rclcpp::Parameter("global_frame", "map"));
    map_ros->set_parameter(rclcpp::Parameter("robot_radius", 0.1));
    ASSERT_EQ(map_ros->on_configure(rclcpp_lifecycle::State{}), nav2_util::CallbackReturn::SUCCESS);
    map_ros->getCostmap()->resizeMap(70, 50, 0.1, 0, 0);
    map_ros->getCostmap()->resetMap(0, 0, 70, 50);
    // No map-update thread or TF is needed: the plugin uses the supplied snapshot.
    node->declare_parameter("veto_test_parameter", false);
    auto veto = node->add_on_set_parameters_callback(
      [](const std::vector<rclcpp::Parameter> & parameters) {
        rcl_interfaces::msg::SetParametersResult result;
        result.successful = std::none_of(parameters.begin(), parameters.end(), [](const auto & p) {
          return p.get_name() == "veto_test_parameter";
          });
        return result;
      });
    pluginlib::ClassLoader<nav2_core::GlobalPlanner> loader("nav2_core",
      "nav2_core::GlobalPlanner");
    auto plugin = loader.createSharedInstance("voronoi_global_planner::VoronoiPlanner");
    plugin->configure(node, "GridBased", nullptr, map_ros); plugin->activate();
    geometry_msgs::msg::PoseStamped start, goal;
    start.header.frame_id = goal.header.frame_id = "map";
    start.pose.position.x = 1.05; start.pose.position.y = 1.55; start.pose.orientation.w = 1;
    goal = start; goal.pose.position.x = 5.05;
    auto path = plugin->createPlan(start, goal, [] {return false;});
    ASSERT_FALSE(path.poses.empty()); EXPECT_EQ(path.header.frame_id, "map");
    EXPECT_DOUBLE_EQ(path.poses.front().pose.position.x, 1.05);
    EXPECT_DOUBLE_EQ(path.poses.back().pose.position.x, 5.05);
    ASSERT_GT(path.poses.size(), 1u);
    EXPECT_NE(path.poses[0].pose.position, path.poses[1].pose.position);
    const std::string clearance = "GridBased.straightening.min_clearance";
    EXPECT_FALSE(node->set_parameters_atomically(
        {rclcpp::Parameter(clearance, 2.0),
          rclcpp::Parameter("veto_test_parameter", true)}).successful);
    EXPECT_FALSE(node->set_parameter(rclcpp::Parameter("GridBased.voronoi_weight",
      -1.0)).successful);
    EXPECT_FALSE(node->set_parameter(rclcpp::Parameter("GridBased.allow_unknown",
      true)).successful);
    const std::string heading_weight = "GridBased.start_heading_weight";
    const std::string heading_radius = "GridBased.start_heading_radius";
    EXPECT_DOUBLE_EQ(node->get_parameter(heading_weight).as_double(), 2.5);
    EXPECT_DOUBLE_EQ(node->get_parameter(heading_radius).as_double(), 0.6);
    EXPECT_FALSE(node->set_parameter(rclcpp::Parameter(heading_weight, -1.0)).successful);
    EXPECT_TRUE(node->set_parameter(rclcpp::Parameter(heading_weight, 0.0)).successful);
    EXPECT_FALSE(node->set_parameter(rclcpp::Parameter(heading_radius, 0.0)).successful);
    EXPECT_TRUE(node->set_parameter(rclcpp::Parameter(heading_weight, 2.5)).successful);
    EXPECT_TRUE(node->get_parameter("GridBased.start_escape.enabled").as_bool());
    EXPECT_FALSE(node->get_parameter("GridBased.strict_footprint_validation").as_bool());
    EXPECT_DOUBLE_EQ(node->get_parameter("GridBased.start_escape.max_radius").as_double(), 0.4);
    EXPECT_FALSE(node->set_parameter(
      rclcpp::Parameter("GridBased.start_escape.enabled", false)).successful);
    EXPECT_FALSE(node->set_parameter(
      rclcpp::Parameter("GridBased.start_escape.max_radius", 0.0)).successful);
    EXPECT_FALSE(plugin->createPlan(start, goal, {}).poses.empty());
    ASSERT_TRUE(node->set_parameters_atomically(
        {rclcpp::Parameter(clearance, 2.0), rclcpp::Parameter("GridBased.voronoi_weight", 5.0),
          rclcpp::Parameter("GridBased.clearance_weight", 3.0)}).successful);
    const auto clearance_fallback = plugin->createPlan(start, goal, {});
    ASSERT_EQ(clearance_fallback.poses.size(), 41u);
    EXPECT_DOUBLE_EQ(clearance_fallback.poses.front().pose.position.x, start.pose.position.x);
    EXPECT_DOUBLE_EQ(clearance_fallback.poses.back().pose.position.x, goal.pose.position.x);
    ASSERT_TRUE(node->set_parameter(rclcpp::Parameter(clearance, 0.0)).successful);
    unsigned int x, y;
    auto * map = map_ros->getCostmap();
    ASSERT_TRUE(map->worldToMap(start.pose.position.x, start.pose.position.y, x, y));
    map->setCost(x, y, 253);
    EXPECT_FALSE(plugin->createPlan(start, goal, {}).poses.empty());
    map->setCost(x, y, 254);
    EXPECT_THROW(plugin->createPlan(start, goal, {}), nav2_core::StartOccupied);
    map->setCost(x, y, 0);
    map->setCost(x - 1, y, 254);
    const auto escaped = plugin->createPlan(start, goal, {});
    ASSERT_GT(escaped.poses.size(), 2u);
    EXPECT_EQ(escaped.poses.front().pose.position, start.pose.position);
    EXPECT_EQ(escaped.poses.back().pose.position, goal.pose.position);
    for (size_t i = 1; i < escaped.poses.size(); ++i) {
      EXPECT_GT(escaped.poses[i].pose.position.x, escaped.poses[i - 1].pose.position.x);
      EXPECT_EQ(escaped.poses[i].pose.orientation, start.pose.orientation);
    }
    auto turning_goal = goal;
    turning_goal.pose.position.y += 1.0;
    const auto turning_escape = plugin->createPlan(start, turning_goal, {});
    ASSERT_GT(turning_escape.poses.size(), 3u);
    ASSERT_GT(turning_escape.poses[1].pose.position.x, start.pose.position.x);
    EXPECT_EQ(turning_escape.poses[1].pose.orientation, start.pose.orientation);
    const auto handoff = std::adjacent_find(turning_escape.poses.begin(),
        turning_escape.poses.end(), [](const auto & a, const auto & b) {
          return a.pose.position == b.pose.position;
        });
    ASSERT_NE(handoff, turning_escape.poses.end());
    EXPECT_GT(handoff->pose.position.x, start.pose.position.x);
    EXPECT_EQ(handoff->pose.orientation, start.pose.orientation);
    EXPECT_NE(handoff->pose.orientation, (handoff + 1)->pose.orientation);
    map->setCost(x - 1, y, 0);
    EXPECT_THROW(plugin->createPlan(start, goal, [] {return true;}), nav2_core::PlannerCancelled);
    goal.header.frame_id = "odom";
    EXPECT_THROW(plugin->createPlan(start, goal, {}), nav2_core::PlannerTFError);
    goal.header.frame_id = "map";
    map_ros->getCostmap()->resizeMap(100, 80, 0.1, -2, -2);
    map_ros->getCostmap()->resetMap(0, 0, 100, 80);
    EXPECT_FALSE(plugin->createPlan(start, goal, {}).poses.empty());
    plugin->deactivate(); plugin->cleanup();
    EXPECT_THROW(plugin->createPlan(start, goal, {}), nav2_core::PlannerException);
    plugin->configure(node, "GridBased", nullptr, map_ros); plugin->activate();
    EXPECT_FALSE(plugin->createPlan(start, goal, {}).poses.empty());
    plugin->deactivate(); plugin->cleanup();
    map_ros->on_cleanup(rclcpp_lifecycle::State{});
  }
  rclcpp::shutdown();
}
