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

#include "voronoi_global_planner/voronoi_planner.hpp"

#include <chrono>
#include <cmath>
#include <cstring>
#include <limits>
#include <stdexcept>
#include <string_view>
#include <type_traits>
#include <utility>
#include "nav2_core/planner_exceptions.hpp"
#include "pluginlib/class_list_macros.hpp"

namespace voronoi_global_planner
{
namespace
{
template<typename T>
void read(
  const rclcpp_lifecycle::LifecycleNode::SharedPtr & node,
  const std::string & key, T & value, bool read_only = true)
{
  rcl_interfaces::msg::ParameterDescriptor descriptor;
  descriptor.read_only = read_only;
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
void applyTuning(
  const std::vector<rclcpp::Parameter> & parameters,
  const std::string & prefix, Options & options)
{
  for (const auto & parameter : parameters) {
    const auto & key = parameter.get_name();
    if (key.compare(0, prefix.size(), prefix) != 0) {continue;}
    const std::string_view suffix(key.data() + prefix.size(), key.size() - prefix.size());
    if (suffix == "cost_travel_multiplier") {
      options.cost_travel_multiplier = parameter.as_double();
    } else if (suffix == "voronoi_weight") {
      options.voronoi_weight = parameter.as_double();
    } else if (suffix == "clearance_weight") {
      options.clearance_weight = parameter.as_double();
    } else if (suffix == "start_heading_weight") {
      options.start_heading_weight = parameter.as_double();
    } else if (suffix == "straightening.min_clearance") {
      options.straightening.min_clearance = parameter.as_double();
    }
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

void VoronoiPlanner::configure(
  const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent,
  std::string name, std::shared_ptr<tf2_ros::Buffer>,
  std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros)
{
  std::lock_guard<std::mutex> lock(mutex_);
  const auto node = parent.lock();
  if (!node || !costmap_ros) {throw nav2_core::PlannerException("Planner dependencies expired");}
  node_ = parent; name_ = std::move(name); costmap_ros_ = std::move(costmap_ros);
  auto runtime = std::make_shared<RuntimeOptions>();
  auto & options = runtime->options;
  const std::string prefix = name_ + ".";
  const auto get = [&](const std::string & key, auto & value, bool read_only = true) {
      read(node, prefix + key, value, read_only);
    };
  get("allow_unknown", options.allow_unknown);
  get("allow_inscribed_fallback", options.allow_inscribed_fallback);
  get("strict_footprint_validation", options.strict_footprint_validation);
  get("use_final_approach_orientation", options.use_final_approach_orientation);
  get("try_grid_path_first", options.try_grid_path_first);
  get("tolerance", options.tolerance);
  get("max_planning_time", options.max_planning_time);
  get("max_iterations", options.max_iterations);
  get("max_on_approach_iterations", options.max_on_approach_iterations);
  get("cost_travel_multiplier", options.cost_travel_multiplier, false);
  get("voronoi_weight", options.voronoi_weight, false);
  get("clearance_weight", options.clearance_weight, false);
  get("preferred_clearance", options.preferred_clearance);
  get("influence_distance", options.influence_distance);
  get("turn_penalty", options.turn_penalty);
  get("start_heading_weight", options.start_heading_weight, false);
  get("start_heading_radius", options.start_heading_radius);
  get("start_escape.enabled", options.start_escape.enabled);
  get("start_escape.max_radius", options.start_escape.max_radius);
  get("goal_escape.enabled", options.goal_escape.enabled);
  get("goal_escape.max_radius", options.goal_escape.max_radius);
  auto & s = options.straightening;
  get("straightening.output_spacing", s.output_spacing);
  get("straightening.collision_check_step", s.collision_check_step);
  get("straightening.min_clearance", s.min_clearance, false);
  get("straightening.max_shortcut_length", s.max_shortcut_length);
  get("straightening.shortcut_candidate_spacing", s.shortcut_candidate_spacing);
  get("straightening.max_cost_ratio", s.max_cost_ratio);
  get("straightening.max_center_cost", s.max_center_cost);
  get("straightening.peak_cost_tolerance", s.peak_cost_tolerance);
  get("straightening.corner_radius", s.corner_radius);
  get("straightening.min_corner_angle", s.min_corner_angle);
  get("straightening.max_corner_angle", s.max_corner_angle);
  get("straightening.max_shortcut_time", s.max_shortcut_time);
  options.validate();
  bool publish_voronoi = false;
  get("publish_voronoi", publish_voronoi);
  if (publish_voronoi) {
    skeleton_pub_ = node->create_publisher<nav_msgs::msg::OccupancyGrid>(
      name_ + "/voronoi_grid", rclcpp::QoS(1).transient_local().reliable());
  }
  planner_ = std::make_unique<Planner>();
  runtime_options_ = runtime;
  validate_parameters_ = node->add_on_set_parameters_callback(
    [runtime, prefix](const std::vector<rclcpp::Parameter> & parameters) {
      std::lock_guard<std::mutex> lock(runtime->mutex);
      auto proposed = runtime->options;
      rcl_interfaces::msg::SetParametersResult result;
      try {
        applyTuning(parameters, prefix, proposed);
        proposed.validate();
        result.successful = true;
      } catch (const std::exception & e) {
        result.reason = e.what();
      }
      return result;
    });
  // A separate post-set callback commits only transactions accepted by the node.
  commit_parameters_ = node->add_post_set_parameters_callback(
    [runtime, prefix](const std::vector<rclcpp::Parameter> & parameters) {
      std::lock_guard<std::mutex> lock(runtime->mutex);
      applyTuning(parameters, prefix, runtime->options);
    });
  RCLCPP_INFO(node->get_logger(), "%s: Voronoi field + footprint-aware A* configured",
      name_.c_str());
}
void VoronoiPlanner::activate()
{
  std::lock_guard<std::mutex> lock(mutex_);
  published_revision_.reset();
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
  commit_parameters_.reset();
  validate_parameters_.reset();
  runtime_options_.reset();
  published_revision_.reset();
  snapshot_ = nav2_costmap_2d::Costmap2D{};
  skeleton_pub_.reset(); planner_.reset(); costmap_ros_.reset(); node_.reset();
}

nav_msgs::msg::Path VoronoiPlanner::createPlan(
  const geometry_msgs::msg::PoseStamped & start,
  const geometry_msgs::msg::PoseStamped & goal, std::function<bool()> cancel_checker)
{
  std::lock_guard<std::mutex> lock(mutex_);
  const auto node = node_.lock();
  if (!node || !planner_ || !costmap_ros_) {
    throw nav2_core::PlannerException("Planner not configured");
  }
  const auto frame = costmap_ros_->getGlobalFrameID();
  if (start.header.frame_id != frame || goal.header.frame_id != frame) {
    throw nav2_core::PlannerTFError("Voronoi start and goal must be in costmap frame " + frame);
  }
  Options options;
  {
    std::lock_guard<std::mutex> options_lock(runtime_options_->mutex);
    options = runtime_options_->options;
  }
  auto & snapshot = snapshot_;
  using Clock = std::chrono::steady_clock;
  double snapshot_ms;
  std::vector<geometry_msgs::msg::Point> footprint;
  {
    auto * map = costmap_ros_->getCostmap();
    std::unique_lock<nav2_costmap_2d::Costmap2D::mutex_t> map_lock(*map->getMutex());
    const auto locked = Clock::now();
    const auto w = map->getSizeInCellsX(), h = map->getSizeInCellsY();
    if (w != snapshot.getSizeInCellsX() || h != snapshot.getSizeInCellsY() ||
      map->getResolution() != snapshot.getResolution() ||
      map->getOriginX() != snapshot.getOriginX() || map->getOriginY() != snapshot.getOriginY())
    {
      snapshot.resizeMap(w, h, map->getResolution(), map->getOriginX(), map->getOriginY());
    }
    if (w && h) {
      std::memcpy(snapshot.getCharMap(), map->getCharMap(), size_t(w) * h);
    }
    footprint = costmap_ros_->getRobotFootprint();
    snapshot_ms = std::chrono::duration<double, std::milli>(Clock::now() - locked).count();
  }
  const double start_yaw = yawOf(start.pose.orientation);
  Result result;
  try {
    result = planner_->plan(snapshot, footprint,
        {start.pose.position.x, start.pose.position.y}, start_yaw,
        {goal.pose.position.x, goal.pose.position.y}, yawOf(goal.pose.orientation), options,
        cancel_checker);
  } catch (const std::invalid_argument & e) {
    throw nav2_core::PlannerException(e.what());
  }
  if (result.escaped_start) {
    const auto & escaped = *result.escaped_start;
    const auto & original = start.pose.position;
    RCLCPP_WARN(node->get_logger(),
      "%s: start escape from (%.3f, %.3f) to (%.3f, %.3f), distance %.3f m",
      name_.c_str(), original.x, original.y, escaped.x, escaped.y,
      std::hypot(escaped.x - original.x, escaped.y - original.y));
  }
  if (result.escaped_goal) {
    const auto & escaped = *result.escaped_goal;
    const auto & original = goal.pose.position;
    RCLCPP_WARN(node->get_logger(),
      "%s: goal escape from (%.3f, %.3f) to (%.3f, %.3f), distance %.3f m",
      name_.c_str(), original.x, original.y, escaped.x, escaped.y,
      std::hypot(escaped.x - original.x, escaped.y - original.y));
  }
  if (result.used_inscribed_fallback) {
    RCLCPP_WARN_THROTTLE(node->get_logger(), *node->get_clock(), 10000,
      "%s: used the inscribed-cost (253) grid search fallback", name_.c_str());
  }
  if (result.used_fallback) {
    RCLCPP_WARN_THROTTLE(node->get_logger(), *node->get_clock(), 10000,
      "%s: keeping original Voronoi grid path (%zu poses) after postprocessing failed: %s",
      name_.c_str(), result.points.size(), result.fallback_reason.c_str());
  }
  nav_msgs::msg::Path path;
  path.header.frame_id = frame; path.header.stamp = node->now();
  path.poses.reserve(result.points.size() + (result.footprint_escape_poses ? 1 : 0));
  const auto set_yaw = [](geometry_msgs::msg::PoseStamped & pose, double yaw) {
      pose.pose.orientation.z = std::sin(yaw * 0.5);
      pose.pose.orientation.w = std::cos(yaw * 0.5);
    };
  for (size_t i = 0; i < result.points.size(); ++i) {
    geometry_msgs::msg::PoseStamped pose;
    pose.header = path.header;
    pose.pose.position.x = result.points[i].x; pose.pose.position.y = result.points[i].y;
    const double yaw = i + 1 < result.points.size() ?
      std::atan2(result.points[i + 1].y - result.points[i].y,
      result.points[i + 1].x - result.points[i].x) : result.final_yaw;
    if (i < result.footprint_escape_poses) {
      set_yaw(pose, start_yaw);
      path.poses.push_back(pose);
      // Preserve the checked in-place rotation where the departure hands
      // off to a continuation with a different yaw.
      if (i + 1 < result.footprint_escape_poses ||
        std::abs(std::remainder(yaw - start_yaw, 2.0 * std::acos(-1.0))) < 1e-9)
      {
        continue;
      }
    }
    set_yaw(pose, yaw);
    path.poses.push_back(pose);
  }
  const auto & field = planner_->field();
  if (skeleton_pub_ && skeleton_pub_->is_activated() && published_revision_ != field.revision()) {
    nav_msgs::msg::OccupancyGrid grid;
    grid.header = path.header; grid.info.map_load_time = path.header.stamp;
    grid.info.width = snapshot.getSizeInCellsX(); grid.info.height = snapshot.getSizeInCellsY();
    grid.info.resolution = snapshot.getResolution();
    grid.info.origin.position.x = snapshot.getOriginX();
    grid.info.origin.position.y = snapshot.getOriginY(); grid.info.origin.orientation.w = 1.0;
    const auto & skeleton = field.skeleton();
    grid.data.resize(skeleton.size());
    for (size_t i = 0; i < skeleton.size(); ++i) {
      grid.data[i] = skeleton[i] ? 100 : 0;
    }
    skeleton_pub_->publish(grid);
    published_revision_ = field.revision();
  }
  RCLCPP_INFO(node->get_logger(),
    "%s: raw=%zu output=%zu rounded=%zu rebuild=%s tolerance=%s fallback=%s "
    "guidance_rebuild=%s snapshot_ms=%.3f field_ms=%.3f guidance_ms=%.3f "
    "grid_expanded=%zu grid_search_ms=%.3f postprocess_ms=%.3f",
    name_.c_str(), result.raw_points, result.points.size(), result.rounded_corners,
    result.field_rebuilt ? "true" : "false", result.used_tolerance ? "true" : "false",
    result.used_fallback ? "true" : "false", result.guidance_rebuilt ? "true" : "false",
    snapshot_ms, result.field_ms, result.guidance_ms, result.grid_expanded, result.grid_search_ms,
    result.postprocess_ms);
  return path;
}
}  // namespace voronoi_global_planner

PLUGINLIB_EXPORT_CLASS(voronoi_global_planner::VoronoiPlanner, nav2_core::GlobalPlanner)
