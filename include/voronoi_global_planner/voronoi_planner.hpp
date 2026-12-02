// Copyright 2026 Jazzy. Licensed under the Apache License, Version 2.0.
#ifndef VORONOI_GLOBAL_PLANNER__VORONOI_PLANNER_HPP_
#define VORONOI_GLOBAL_PLANNER__VORONOI_PLANNER_HPP_

#include <memory>
#include <mutex>
#include <string>
#include "nav2_core/global_planner.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "voronoi_global_planner/planner.hpp"

namespace voronoi_global_planner
{
class VoronoiPlanner : public nav2_core::GlobalPlanner
{
public:
  void configure(const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent,
    std::string name, std::shared_ptr<tf2_ros::Buffer> tf,
    std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros) override;
  void activate() override;
  void deactivate() override;
  void cleanup() override;
  nav_msgs::msg::Path createPlan(const geometry_msgs::msg::PoseStamped & start,
    const geometry_msgs::msg::PoseStamped & goal, std::function<bool()> cancel_checker) override;

private:
  struct RuntimeOptions
  {
    std::mutex mutex;
    Options options;
  };
  rclcpp_lifecycle::LifecycleNode::WeakPtr node_;
  std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros_;
  rclcpp_lifecycle::LifecyclePublisher<nav_msgs::msg::OccupancyGrid>::SharedPtr skeleton_pub_;
  std::unique_ptr<Planner> planner_;
  std::shared_ptr<RuntimeOptions> runtime_options_;
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr validate_parameters_;
  rclcpp::node_interfaces::PostSetParametersCallbackHandle::SharedPtr commit_parameters_;
  std::optional<size_t> published_revision_;
  nav2_costmap_2d::Costmap2D snapshot_;
  std::string name_;
  std::mutex mutex_;
};
}  // namespace voronoi_global_planner
#endif
