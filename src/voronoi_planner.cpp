// Copyright 2026 Jazzy. Licensed under the Apache License, Version 2.0.
#include "voronoi_global_planner/voronoi_planner.hpp"

#include <cmath>
#include <limits>
#include <stdexcept>
#include <type_traits>
#include <utility>
#include "nav2_core/planner_exceptions.hpp"
#include "pluginlib/class_list_macros.hpp"

namespace voronoi_global_planner
{
namespace
{
template<typename T>
void read(const rclcpp_lifecycle::LifecycleNode::SharedPtr & node,
  const std::string & key, T & value)
{
  rcl_interfaces::msg::ParameterDescriptor descriptor;
  descriptor.read_only = true;
  if (!node->has_parameter(key)) {
    node->declare_parameter(key, rclcpp::ParameterValue(value), descriptor);
  }
  if constexpr (std::is_same_v<T, int>) {
    const auto v = node->get_parameter(key).as_int();
    if (v < std::numeric_limits<int>::min() || v > std::numeric_limits<int>::max()) {
      throw std::invalid_argument("Integer parameter out of range: " + key);
    }
    value = static_cast<int>(v);
  } else {
    value = node->get_parameter(key).get_value<T>();
  }
}
double yawOf(const geometry_msgs::msg::Quaternion & q)
{
  const double norm = q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w;
  if (!std::isfinite(norm) || norm < 1e-12) {
    throw nav2_core::PlannerException("Invalid start/goal quaternion");
  }
  return std::atan2(2.0 * (q.w * q.z + q.x * q.y), norm - 2.0 * (q.y * q.y + q.z * q.z));
}
}  // namespace

void VoronoiPlanner::configure(const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent,
  std::string name, std::shared_ptr<tf2_ros::Buffer>,
  std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros)
{
  std::lock_guard<std::mutex> lock(mutex_);
  const auto node = parent.lock();
  if (!node || !costmap_ros) {throw nav2_core::PlannerException("Planner dependencies expired");}
  node_ = parent; name_ = std::move(name); costmap_ros_ = std::move(costmap_ros);
  options_ = Options{};
  const auto get = [&](const std::string & key, auto & value) {read(node, name_ + "." + key, value);};
  get("allow_unknown", options_.allow_unknown);
  get("use_final_approach_orientation", options_.use_final_approach_orientation);
  get("try_grid_path_first", options_.try_grid_path_first);
  get("tolerance", options_.tolerance);
  get("max_planning_time", options_.max_planning_time);
  get("max_iterations", options_.max_iterations);
  get("max_on_approach_iterations", options_.max_on_approach_iterations);
  get("cost_travel_multiplier", options_.cost_travel_multiplier);
  get("voronoi_weight", options_.voronoi_weight);
  get("clearance_weight", options_.clearance_weight);
  get("preferred_clearance", options_.preferred_clearance);
  get("influence_distance", options_.influence_distance);
  get("turn_penalty", options_.turn_penalty);
  auto & s = options_.straightening;
  get("straightening.output_spacing", s.output_spacing);
  get("straightening.collision_check_step", s.collision_check_step);
  get("straightening.min_clearance", s.min_clearance);
  get("straightening.max_shortcut_length", s.max_shortcut_length);
  get("straightening.shortcut_candidate_spacing", s.shortcut_candidate_spacing);
  get("straightening.max_cost_ratio", s.max_cost_ratio);
  get("straightening.max_center_cost", s.max_center_cost);
  get("straightening.peak_cost_tolerance", s.peak_cost_tolerance);
  get("straightening.corner_radius", s.corner_radius);
  get("straightening.min_corner_angle", s.min_corner_angle);
  get("straightening.max_corner_angle", s.max_corner_angle);
  get("straightening.max_shortcut_time", s.max_shortcut_time);
  options_.validate();
  bool publish_voronoi = false;
  get("publish_voronoi", publish_voronoi);
  if (publish_voronoi) {
    skeleton_pub_ = node->create_publisher<nav_msgs::msg::OccupancyGrid>(
      name_ + "/voronoi_grid", rclcpp::QoS(1).transient_local().reliable());
  }
  planner_ = std::make_unique<Planner>();
  RCLCPP_INFO(node->get_logger(), "%s: Voronoi field + footprint-aware A* configured", name_.c_str());
}
void VoronoiPlanner::activate()
{
  std::lock_guard<std::mutex> lock(mutex_);
  if (skeleton_pub_) {skeleton_pub_->on_activate();}
}
void VoronoiPlanner::deactivate()
{
  std::lock_guard<std::mutex> lock(mutex_);
  if (skeleton_pub_) {skeleton_pub_->on_deactivate();}
}
void VoronoiPlanner::cleanup()
{
  std::lock_guard<std::mutex> lock(mutex_);
  skeleton_pub_.reset(); planner_.reset(); costmap_ros_.reset(); node_.reset();
}

nav_msgs::msg::Path VoronoiPlanner::createPlan(const geometry_msgs::msg::PoseStamped & start,
  const geometry_msgs::msg::PoseStamped & goal, std::function<bool()> cancel_checker)
{
  std::lock_guard<std::mutex> lock(mutex_);
  const auto node = node_.lock();
  if (!node || !planner_ || !costmap_ros_) {throw nav2_core::PlannerException("Planner not configured");}
  const auto frame = costmap_ros_->getGlobalFrameID();
  if (start.header.frame_id != frame || goal.header.frame_id != frame) {
    throw nav2_core::PlannerTFError("Voronoi start and goal must be in costmap frame " + frame);
  }
  nav2_costmap_2d::Costmap2D snapshot;
  std::vector<geometry_msgs::msg::Point> footprint;
  {
    auto * map = costmap_ros_->getCostmap();
    std::unique_lock<nav2_costmap_2d::Costmap2D::mutex_t> map_lock(*map->getMutex());
    snapshot = *map;
    footprint = costmap_ros_->getRobotFootprint();
  }
  Result result;
  try {
    result = planner_->plan(snapshot, footprint,
      {start.pose.position.x, start.pose.position.y}, yawOf(start.pose.orientation),
      {goal.pose.position.x, goal.pose.position.y}, yawOf(goal.pose.orientation), options_, cancel_checker);
  } catch (const std::invalid_argument & e) {
    throw nav2_core::PlannerException(e.what());
  }
  nav_msgs::msg::Path path;
  path.header.frame_id = frame; path.header.stamp = node->now();
  path.poses.reserve(result.points.size());
  for (size_t i = 0; i < result.points.size(); ++i) {
    geometry_msgs::msg::PoseStamped pose;
    pose.header = path.header;
    pose.pose.position.x = result.points[i].x; pose.pose.position.y = result.points[i].y;
    const double yaw = i + 1 < result.points.size() ?
      std::atan2(result.points[i + 1].y - result.points[i].y,
      result.points[i + 1].x - result.points[i].x) : result.final_yaw;
    pose.pose.orientation.z = std::sin(yaw * 0.5); pose.pose.orientation.w = std::cos(yaw * 0.5);
    path.poses.push_back(pose);
  }
  if (skeleton_pub_ && skeleton_pub_->is_activated()) {
    nav_msgs::msg::OccupancyGrid grid;
    grid.header = path.header; grid.info.map_load_time = path.header.stamp;
    grid.info.width = snapshot.getSizeInCellsX(); grid.info.height = snapshot.getSizeInCellsY();
    grid.info.resolution = snapshot.getResolution();
    grid.info.origin.position.x = snapshot.getOriginX();
    grid.info.origin.position.y = snapshot.getOriginY(); grid.info.origin.orientation.w = 1.0;
    const auto & skeleton = planner_->field().skeleton();
    grid.data.resize(skeleton.size());
    for (size_t i = 0; i < skeleton.size(); ++i) {grid.data[i] = skeleton[i] ? 100 : 0;}
    skeleton_pub_->publish(grid);
  }
  RCLCPP_INFO(node->get_logger(),
    "%s: expanded=%zu distance_expanded=%zu raw=%zu output=%zu rounded=%zu rebuild=%s tolerance=%s fallback=%s grid_candidate=%s candidates=%zu start_connections=%zu goal_connections=%zu",
    name_.c_str(), result.expanded, result.distance_expanded,
    result.raw_points, result.points.size(), result.rounded_corners,
    result.field_rebuilt ? "true" : "false", result.used_tolerance ? "true" : "false",
    result.used_fallback ? "true" : "false", result.used_grid_candidate ? "true" : "false",
    result.grid_candidates, result.start_connections, result.goal_connections);
  return path;
}
}  // namespace voronoi_global_planner

PLUGINLIB_EXPORT_CLASS(voronoi_global_planner::VoronoiPlanner, nav2_core::GlobalPlanner)
