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

#include "voronoi_global_planner/planner.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstring>
#include <limits>
#include <stdexcept>
#include <string>
#include <type_traits>
#include <unordered_map>
#include <utility>
#include "nav2_core/planner_exceptions.hpp"
#include "nav2_costmap_2d/cost_values.hpp"
#include "voronoi_global_planner/start_escape.hpp"

namespace voronoi_global_planner
{
namespace
{
constexpr double kPi = 3.14159265358979323846;
constexpr double kEpsilon = 1e-9;
constexpr double kInfinity = std::numeric_limits<double>::infinity();
constexpr float kGridInfinity = std::numeric_limits<float>::infinity();
constexpr std::array<int, 8> kDx{{1, 1, 0, -1, -1, -1, 0, 1}};
constexpr std::array<int, 8> kDy{{0, 1, 1, 1, 0, -1, -1, -1}};
double distance(Point a, Point b) {return std::hypot(a.x - b.x, a.y - b.y);}
double heading(Point a, Point b) {return std::atan2(b.y - a.y, b.x - a.x);}
double octileDistance(int dx, int dy, double cardinal_step, double diagonal_step)
{
  const int diagonals = std::min(dx, dy);
  return (std::max(dx, dy) - diagonals) * cardinal_step + diagonals * diagonal_step;
}
using Clock = std::chrono::steady_clock;
double elapsedMs(Clock::time_point start)
{
  return std::chrono::duration<double, std::milli>(Clock::now() - start).count();
}
struct Timer
{
  double & elapsed;
  Clock::time_point start{Clock::now()};
  ~Timer() {elapsed += elapsedMs(start);}
};

struct GridCostReset
{
  std::vector<float> & grid_costs;
  std::vector<uint32_t> & touched_cells;

  ~GridCostReset() {clear();}

  void clear() const
  {
    for (const auto cell : touched_cells) {
      grid_costs[cell] = kGridInfinity;
    }
    touched_cells.clear();
  }
};

struct StartHeadingCost
{
  StartHeadingCost(
    const Options & options, const nav2_costmap_2d::Costmap2D & map, Point start, double start_yaw)
  : weight(options.start_heading_radius > 0.0 ? options.start_heading_weight : 0.0),
    radius_squared(options.start_heading_radius * options.start_heading_radius),
    resolution(map.getResolution()),
    start_offset{start.x - map.getOriginX(), start.y - map.getOriginY()}
  {
    if (weight == 0.0) {return;}
    for (size_t dir = 0; dir < direction_penalty.size(); ++dir) {
      const double delta = std::remainder(dir * kPi / 4.0 - start_yaw, 2.0 * kPi);
      direction_penalty[dir] = 0.5 * (1.0 - std::cos(delta));
    }
  }

  bool applies(int x, int y) const
  {
    if (weight == 0.0) {return false;}
    const double dx = (x + 0.5) * resolution - start_offset.x;
    const double dy = (y + 0.5) * resolution - start_offset.y;
    return dx * dx + dy * dy <= radius_squared;
  }

  double weight, radius_squared, resolution;
  Point start_offset;
  std::array<double, 8> direction_penalty{};
};

void prependStartEscape(
  Result & result, Point original_start, const std::optional<StartEscapeResult> & escape,
  bool footprint_escape, double output_spacing, const std::function<Point(size_t)> & center,
  const Check & check)
{
  if (!escape && !footprint_escape) {return;}
  std::vector<Point> points;
  Point previous = original_start;
  // Sample each leg separately to retain every bend in the connector.
  const auto append_leg = [&](Point end) {
      const double length = distance(previous, end);
      const double segments = std::max(1.0, std::ceil(length / output_spacing));
      if (segments >=
        static_cast<double>(points.max_size() - result.points.size() - points.size()))
      {
        throw nav2_core::PlannerException("Start escape connector exceeds maximum path size");
      }
      const auto steps = static_cast<size_t>(segments);
      for (size_t i = 0; i < steps; ++i) {
        check();
        const double t = static_cast<double>(i) / steps;
        points.push_back({
            previous.x + t * (end.x - previous.x),
            previous.y + t * (end.y - previous.y)});
      }
      previous = end;
    };
  if (footprint_escape || escape->path_cells.empty()) {
    append_leg(*result.escaped_start);
  } else {
    for (const auto cell : escape->path_cells) {
      const auto end = center(cell);
      if (end.x != previous.x || end.y != previous.y) {append_leg(end);}
    }
  }
  if (footprint_escape) {result.footprint_escape_poses = points.size() + 1;}
  points.insert(points.end(), result.points.begin(), result.points.end());
  result.points = std::move(points);
}

std::vector<Point> tryDirectContinuation(
  const PathProcessor & safety,
  const std::vector<Point> & route, double start_yaw, double max_shortcut_length,
  const std::function<double(const std::vector<Point> &)> & final_yaw)
{
  if (route.size() <= 2 || distance(route.front(), route.back()) > max_shortcut_length) {
    return {};
  }
  // A cell-center detour can clip the obstacle beside the handoff pose.
  auto direct = safety.resample({route.front(), route.back()});
  if (!safety.validPath(direct, start_yaw, final_yaw(direct))) {return {};}
  return direct;
}
}  // namespace

bool Planner::Entry::operator<(const Entry & other) const
{
  if (f != other.f) {return f > other.f;}
  if (g != other.g) {return g < other.g;}
  return state > other.state;
}

void Options::validate() const
{
  straightening.validate();
  if (!std::isfinite(start_escape.max_radius) || start_escape.max_radius < 0.0) {
    throw std::invalid_argument("start_escape.max_radius must be finite and non-negative");
  }
  if (!std::isfinite(goal_escape.max_radius) || goal_escape.max_radius < 0.0) {
    throw std::invalid_argument("goal_escape.max_radius must be finite and non-negative");
  }
  const std::vector<double> nonnegative{tolerance, cost_travel_multiplier, voronoi_weight,
    clearance_weight, turn_penalty, start_heading_weight, start_heading_radius};
  for (double v : nonnegative) {
    if (!std::isfinite(v) || v < 0.0) {
      throw std::invalid_argument("Invalid Voronoi weight/tolerance");
    }
  }
  for (double v : {max_planning_time, preferred_clearance, influence_distance}) {
    if (!std::isfinite(v) || v <= 0.0) {
      throw std::invalid_argument("Invalid Voronoi time/distance");
    }
  }
  if (max_iterations <= 0 || max_on_approach_iterations < 0 ||
    !std::isfinite(cost_travel_multiplier + voronoi_weight + clearance_weight))
  {
    throw std::invalid_argument("Invalid Voronoi iteration limit/combined weights");
  }
}

std::optional<Planner::FootprintEscape> Planner::computeFootprintEscape(
  const nav2_costmap_2d::Costmap2D & map,
  const std::vector<geometry_msgs::msg::Point> & footprint,
  Point start, double start_yaw, size_t start_cell, Point goal,
  const Options & options, const PathProcessingOptions & safety_options,
  const Check & check, std::string & failure)
{
  const auto guarded_cancel = [&]() {check(); return false;};
  // Identify the cells touched by the footprint at the input pose.
  auto footprint_options = safety_options;
  footprint_options.min_clearance = 0.0;
  PathProcessor footprint_check(map, footprint, footprint_options, guarded_cancel);
  std::vector<size_t> initial_overlaps;
  footprint_check.validPose(start, start_yaw, 0.0, start_cell, &initial_overlaps);
  if (initial_overlaps.empty()) {return std::nullopt;}

  const auto blocked = [&](const char * reason) -> std::optional<FootprintEscape> {
      if (options.strict_footprint_validation) {throw nav2_core::StartOccupied(reason);}
      failure = reason;
      return std::nullopt;
    };
  if (!options.start_escape.enabled || options.start_escape.max_radius == 0.0) {
    return blocked("Start footprint blocked (start escape disabled)");
  }
  if (std::any_of(initial_overlaps.begin(), initial_overlaps.end(), [&](size_t cell) {
      return map.getCost(cell) != nav2_costmap_2d::LETHAL_OBSTACLE;
    }))
  {
    return blocked("Start footprint blocked by unknown space");
  }
  std::sort(initial_overlaps.begin(), initial_overlaps.end());

  // The connector may overlap the initial lethal cells while translating at the input yaw.
  // The handoff pose must meet the normal safety limits.
  PathProcessor safety(map, footprint, safety_options, guarded_cancel);
  auto departure_options = safety_options;
  departure_options.max_center_cost = nav2_costmap_2d::INSCRIBED_INFLATED_OBSTACLE;
  PathProcessor departure(map, footprint, departure_options, guarded_cancel);
  const Point forward{std::cos(start_yaw), std::sin(start_yaw)};
  const double preference = (goal.x - start.x) * forward.x + (goal.y - start.y) * forward.y;
  const Point preferred = preference < 0.0 ? Point{-forward.x, -forward.y} : forward;
  const Point normal{-preferred.y, preferred.x};
  constexpr double diagonal = 0.7071067811865475244;
  const std::array<Point, 8> directions{{
    preferred, {-preferred.x, -preferred.y}, normal, {-normal.x, -normal.y},
    {diagonal * (preferred.x + normal.x), diagonal * (preferred.y + normal.y)},
    {diagonal * (preferred.x - normal.x), diagonal * (preferred.y - normal.y)},
    {diagonal * (-preferred.x + normal.x), diagonal * (-preferred.y + normal.y)},
    {diagonal * (-preferred.x - normal.x), diagonal * (-preferred.y - normal.y)}}};
  const double step = departure.step_;
  const double resolution = map.getResolution();
  const double limit = std::min(options.start_escape.max_radius,
    std::hypot(map.getSizeInCellsX() * resolution, map.getSizeInCellsY() * resolution));
  std::optional<Point> cleared;
  bool clear_turn = false;
  for (double length = std::min(step, limit); ; length = std::min(length + step, limit)) {
    check();
    for (const auto direction : directions) {
      const Point candidate{start.x + length * direction.x, start.y + length * direction.y};
      if (!safety.validPose(candidate, start_yaw) ||
        !departure.validFootprintEscape(start, candidate, start_yaw, initial_overlaps))
      {
        continue;
      }
      if (!cleared) {cleared = candidate;}
      // Prefer a handoff that can turn toward the goal. Keep the shortest clear
      // translation available for the grid route if no such handoff exists.
      clear_turn = safety.validRotation(candidate, start_yaw, heading(candidate, goal));
      if (clear_turn) {
        cleared = candidate;
        break;
      }
    }
    if (clear_turn || length == limit) {break;}
  }
  if (!cleared) {
    return blocked("Start footprint blocked (no escape within radius)");
  }
  return FootprintEscape{*cleared, *safety.cellAt(*cleared)};
}

Result Planner::plan(
  const nav2_costmap_2d::Costmap2D & map,
  const std::vector<geometry_msgs::msg::Point> & footprint,
  Point start, double start_yaw, Point goal, double goal_yaw,
  const Options & o, std::function<bool()> cancel_checker)
{
  o.validate();
  const auto began = std::chrono::steady_clock::now();
  const auto check_cancel = [&]() {
      if (cancel_checker && cancel_checker()) {
        throw nav2_core::PlannerCancelled("Voronoi planning canceled");
      }
    };
  const Check check = [&]() {
      check_cancel();
      if (std::chrono::duration<double>(Clock::now() - began).count() >=
        o.max_planning_time)
      {
        throw nav2_core::PlannerTimedOut("Voronoi planning budget exceeded");
      }
    };
  const auto guarded_cancel = [&]() {check(); return false;};
  check();
  if (!std::isfinite(start.x) || !std::isfinite(start.y) || !std::isfinite(start_yaw) ||
    !std::isfinite(goal.x) || !std::isfinite(goal.y) || !std::isfinite(goal_yaw))
  {
    throw nav2_core::PlannerException("Nonfinite start/goal pose");
  }
  // Validate geometry before worldToMap (which assumes a valid resolution).
  VoronoiField::validateGeometry(map);
  Result result;
  const auto w = map.getSizeInCellsX(), h = map.getSizeInCellsY();
  const auto center = [&](size_t cell) {
      Point p;
      map.mapToWorld(cell % w, cell / w, p.x, p.y); return p;
    };
  unsigned int sx, sy, gx, gy;
  if (!map.worldToMap(start.x, start.y, sx, sy)) {
    throw nav2_core::StartOutsideMapBounds("Voronoi start is outside the costmap");
  }
  const auto original_start = start;
  auto start_cell = size_t(sy) * w + sx;
  const auto start_cost = map.getCost(sx, sy);
  if (start_cost == nav2_costmap_2d::LETHAL_OBSTACLE ||
    (start_cost == nav2_costmap_2d::NO_INFORMATION && !o.allow_unknown))
  {
    computeStartEscape(map, start, sx, sy, o, check);
  }
  if (!map.worldToMap(goal.x, goal.y, gx, gy)) {
    throw nav2_core::GoalOutsideMapBounds("Voronoi goal is outside the costmap");
  }
  auto safety_options = o.straightening;
  safety_options.allow_unknown = o.allow_unknown;
  safety_options.cost_travel_multiplier = o.cost_travel_multiplier;
  std::string footprint_escape_failure;
  const auto footprint_escape = computeFootprintEscape(
    map, footprint, start, start_yaw, start_cell, goal, o, safety_options, check,
    footprint_escape_failure);
  std::optional<StartEscapeResult> escape;
  if (footprint_escape) {
    start = footprint_escape->point;
    start_cell = footprint_escape->cell;
    result.escaped_start = start;
  } else {
    escape = computeStartEscape(map, start, sx, sy, o, check);
  }
  if (escape) {
    start_cell = escape->cell;
    start = center(start_cell);
    result.escaped_start = start;
  }
  const auto prepend_escape = [&]() {
      prependStartEscape(result, original_start, escape, footprint_escape.has_value(),
        o.straightening.output_spacing, center, check);
    };
  const size_t count = size_t(w) * h;
  // Bound retained storage when switching between large and small maps.
  auto & work = workspace_;
  if (work.count != count) {
    work = Workspace{};
    work.count = count;
  }
  const auto * costs = map.getCharMap();
  bool same_costs;
  {
    const Timer timer{result.field_ms};
    // The guidance snapshot was committed with a valid field. Equal raw costs
    // and the same unknown policy also imply an equal occupancy mask.
    same_costs = work.guidance_options && field_.matchesGeometry(map) &&
      work.raw_costs.size() == count && std::memcmp(work.raw_costs.data(), costs, count) == 0;
    if (!same_costs || work.guidance_options->allow_unknown != o.allow_unknown) {
      result.field_rebuilt = field_.update(map, o.allow_unknown, check);
    }
    if (result.field_rebuilt) {work.guidance_options.reset();}
  }
  size_t goal_cell = size_t(gy) * w + gx;
  const auto traversable = [&](size_t cell) {
      const auto cost = costs[cell];
      return cost == nav2_costmap_2d::NO_INFORMATION ? o.allow_unknown :
             cost < nav2_costmap_2d::INSCRIBED_INFLATED_OBSTACLE;
    };
  bool goal_traversable = traversable(goal_cell);
  if (!goal_traversable && o.tolerance == 0.0) {
    throw nav2_core::GoalOccupied("Voronoi goal center is blocked");
  }
  if (costs[goal_cell] == nav2_costmap_2d::INSCRIBED_INFLATED_OBSTACLE &&
    o.tolerance > 0.0 && o.goal_escape.enabled)
  {
    if (const auto escaped_cell = computeGoalEscape(map, goal, gx, gy, o, check)) {
      goal_cell = *escaped_cell;
      gx = goal_cell % w;
      gy = goal_cell / w;
      map.mapToWorld(gx, gy, goal.x, goal.y);
      goal_traversable = true;
      result.escaped_goal = goal;
      result.used_tolerance = true;
    }
  }
  if (distance(start, goal) < kEpsilon && goal_traversable) {
    result.points = {start};
    result.final_yaw = o.use_final_approach_orientation ? start_yaw : goal_yaw;
    result.raw_points = 1;
    PathProcessor safety(map, footprint, safety_options, guarded_cancel);
    if (!safety.validPath(result.points, start_yaw, result.final_yaw)) {
      if (o.strict_footprint_validation) {
        throw nav2_core::NoValidPathCouldBeFound(
                "In-place goal orientation is infeasible: " + safety.lastFailure());
      }
      result.used_fallback = true;
      result.fallback_reason = safety.lastFailure();
    }
    prepend_escape();
    check();
    return result;
  }

  // Share the medial-axis potential with postprocessing so shortcuts retain
  // the corridor preference even on maps without an InflationLayer.
  const double res = map.getResolution();
  constexpr double float_min = std::numeric_limits<float>::min();
  constexpr double float_max = std::numeric_limits<float>::max();
  const auto fits_float = [](double value) {
      return value >= float_min && value <= float_max;
    };
  const float f_res = fits_float(res) ? static_cast<float>(res) : 0.0f;
  const double inv_influence_cells = f_res / o.influence_distance;
  const double inv_preferred_cells = f_res / o.preferred_clearance;
  const double eps_cells = kEpsilon / res;
  const double total_weight = o.cost_travel_multiplier + o.voronoi_weight + o.clearance_weight;
  // Leave room for rounding in the distance products and for adding two A* penalties.
  const double max_distance_cells = static_cast<double>(w) + h + 2.0;
  const double max_cell_reciprocal = float_max / (2.0 * max_distance_cells);
  const bool use_float_penalty = f_res > 0.0f && fits_float(eps_cells) &&
    fits_float(inv_influence_cells) && fits_float(inv_preferred_cells) &&
    inv_influence_cells <= max_cell_reciprocal && inv_preferred_cells <= max_cell_reciprocal &&
    total_weight <= float_max / 4.0 &&
    (o.cost_travel_multiplier == 0.0 || fits_float(o.cost_travel_multiplier)) &&
    (o.voronoi_weight == 0.0 || fits_float(o.voronoi_weight)) &&
    (o.clearance_weight == 0.0 || fits_float(o.clearance_weight));
  const float f_half_diag = std::sqrt(0.5f);
  const float f_inv_influence = use_float_penalty ? static_cast<float>(inv_influence_cells) : 0.0f;
  const float f_inv_preferred = use_float_penalty ? static_cast<float>(inv_preferred_cells) : 0.0f;
  constexpr float f_inv_252 = 1.0f / 252.0f;
  const float f_cost_mult = use_float_penalty ? static_cast<float>(o.cost_travel_multiplier) : 0.0f;
  const float f_voronoi_w = use_float_penalty ? static_cast<float>(o.voronoi_weight) : 0.0f;
  const float f_clear_w = use_float_penalty ? static_cast<float>(o.clearance_weight) : 0.0f;
  const float f_eps = use_float_penalty ? static_cast<float>(eps_cells) : 0.0f;

  const double inv_influence = 1.0 / o.influence_distance;
  const double inv_preferred = 1.0 / o.preferred_clearance;
  constexpr double inv_252 = 1.0 / 252.0;
  // Keep the search's float precision, scaling only exceptionally large penalties.
  const double penalty_scale = std::max(1.0, total_weight / float_max * 2.0);
  const double inv_penalty_scale = 1.0 / penalty_scale;
  const bool use_inv_influence = std::isfinite(inv_influence);
  const bool use_inv_preferred = std::isfinite(inv_preferred);
  const auto cell_penalty = [&](size_t i) -> double {
      const auto cost = costs[i];
      if (use_float_penalty) {
        const float clearance = std::max(0.0f, field_.obstacle_distance_[i] - f_half_diag);
        const float e = std::max(0.0f, 1.0f - clearance * f_inv_influence);
        const float envelope = e * e;
        float axis = 0.0f;
        if (envelope > 0.0f && f_voronoi_w > 0.0f) {
          const float to_axis = field_.skeleton_distance_[i];
          if (to_axis < kGridInfinity) {
            axis = to_axis / std::max(f_eps, clearance + to_axis);
          }
        }
        const float p = std::max(0.0f, 1.0f - clearance * f_inv_preferred);
        const float normalized = cost == nav2_costmap_2d::NO_INFORMATION ? 1.0f : cost * f_inv_252;
        return f_cost_mult * normalized + f_voronoi_w * axis * envelope + f_clear_w * (p * p);
      }

      const double clearance = field_.clearanceUnchecked(i);
      // A tiny input distance can overflow its reciprocal.
      const double e = std::max(0.0, 1.0 - (use_inv_influence ?
          clearance * inv_influence : clearance / o.influence_distance));
      const double envelope = e * e;
      double axis = 0.0;
      if (envelope > 0.0 && o.voronoi_weight > 0.0) {
        const double to_axis = field_.skeletonDistanceUnchecked(i);
        // Distances are nonnegative and the resolution is finite and positive.
        if (to_axis < kInfinity) {
          axis = to_axis / std::max(kEpsilon, clearance + to_axis);
        }
      }
      const double p = std::max(0.0, 1.0 - (use_inv_preferred ?
          clearance * inv_preferred : clearance / o.preferred_clearance));
      const double proximity = p * p;
      const double normalized = cost == nav2_costmap_2d::NO_INFORMATION ? 1.0 : cost * inv_252;
      return o.cost_travel_multiplier * normalized +
             o.voronoi_weight * axis * envelope + o.clearance_weight * proximity;
    };
  const double guidance_scale = total_weight > 0.0 ? 252.0 / total_weight : 0.0;
  const bool use_guidance_scale = std::isfinite(guidance_scale);
  const auto guidance_cost = [&](size_t i) {
      const auto cost = costs[i];
      if (cost >= nav2_costmap_2d::INSCRIBED_INFLATED_OBSTACLE || total_weight <= 0.0) {
        return cost;
      }
      const double penalty = cell_penalty(i);
      const double scaled = use_guidance_scale ?
        penalty * guidance_scale : 252.0 * (penalty / total_weight);
      return static_cast<unsigned char>(
        std::clamp(static_cast<int>(std::lround(scaled)), 0, safety_options.max_center_cost));
    };
  {
    const Timer timer{result.guidance_ms};
    const auto & cached = work.guidance_options;
    if (!cached || cached->allow_unknown != o.allow_unknown ||
      cached->straightening.max_center_cost != safety_options.max_center_cost ||
      cached->cost_travel_multiplier != o.cost_travel_multiplier ||
      cached->voronoi_weight != o.voronoi_weight ||
      cached->clearance_weight != o.clearance_weight ||
      cached->influence_distance != o.influence_distance ||
      cached->preferred_clearance != o.preferred_clearance ||
      !same_costs)
    {
      result.guidance_rebuilt = true;
      work.guidance_options.reset();
      if (!same_costs) {
        work.raw_costs.assign(costs, costs + count);
      }
    }
  }
  const double cardinal_step = map.getResolution();
  const double diagonal_step = cardinal_step * std::sqrt(2.0);
  const auto estimate = [&](int x, int y) {
      return octileDistance(std::abs(x - static_cast<int>(gx)), std::abs(y - static_cast<int>(gy)),
               cardinal_step, diagonal_step);
    };

  // Both search modes use the same center-cell connectivity as Smac2D.
  // Tracking arrival directions adds a soft turn cost to the same graph.
  const bool track_heading = !o.try_grid_path_first && o.turn_penalty > 0.0;
  const StartHeadingCost start_heading(o, map, start, start_yaw);
  const double search_weight = total_weight + start_heading.weight;
  // Sparse double records also handle scales outside the dense float range.
  bool sparse_records = track_heading ||
    cardinal_step<std::numeric_limits<float>::min() ||
      diagonal_step * (1.0 + search_weight) * o.max_iterations>
    std::numeric_limits<float>::max() / 2.0;
  const size_t stride = track_heading ? kDx.size() : 1;
  const size_t root = start_cell * stride;
  auto & open = work.open;
  open.clear();
  auto & grid_costs = work.grid_costs;
  auto & touched_cells = work.touched_cells;
  const GridCostReset reset_grid_costs{grid_costs, touched_cells};
  auto & grid_parents = work.grid_parents;
  auto & sparse_costs = work.sparse_costs;
  if (sparse_records) {
    sparse_costs.clear();
  } else {
    if (grid_costs.size() != count) {
      grid_costs.assign(count, kGridInfinity);
    }
    grid_parents.resize(count);
  }
  const auto recorded_cost = [&](size_t state) {
      if (!sparse_records) {return static_cast<double>(grid_costs[state]);}
      const auto existing = sparse_costs.find(state);
      return existing == sparse_costs.end() ? kInfinity : existing->second.g;
    };
  const auto enqueue = [&](size_t state, double g, size_t parent, double heuristic) {
      if (sparse_records) {
        sparse_costs.insert_or_assign(state, Record{g, parent});
      } else {
        // Field validation bounds the number of cells below INT_MAX.
        if (grid_costs[state] == kGridInfinity) {
          touched_cells.push_back(static_cast<uint32_t>(state));
        }
        grid_costs[state] = static_cast<float>(g);
        grid_parents[state] = static_cast<uint32_t>(parent);
      }
      open.push({g + heuristic, g, state});
    };

  constexpr size_t missing = std::numeric_limits<size_t>::max();
  size_t terminal = missing, best = missing;
  double best_error = kInfinity;
  size_t first_approach_expansion = 0;
  const auto search_started = Clock::now();
  constexpr double inscribed_penalty = 50.0;
  // Specialize the pass at compile time to keep the primary expansion loop unchanged.
  const auto search = [&](auto allow_inscribed) {
      const auto can_cross = [&](size_t cell) {
          if constexpr (allow_inscribed) {
            return traversable(cell) || costs[cell] == nav2_costmap_2d::INSCRIBED_INFLATED_OBSTACLE;
          }
          return traversable(cell);
        };
      const auto search_penalty = [&](size_t cell) {
          double penalty = cell_penalty(cell);
          if constexpr (allow_inscribed) {
            if (costs[cell] == nav2_costmap_2d::INSCRIBED_INFLATED_OBSTACLE) {
              penalty += inscribed_penalty;
            }
          }
          return static_cast<float>(penalty * inv_penalty_scale);
        };
      enqueue(root, 0.0, root, estimate(start_cell % w, start_cell / w));
      while (!open.empty()) {
        check();
        const auto current = open.top();
        open.pop();
        const double queued_cost =
          sparse_records ? current.g : static_cast<double>(static_cast<float>(current.g));
        if (queued_cost != recorded_cost(current.state)) {continue;}
        const size_t cell = current.state / stride;
        ++result.grid_expanded;
        if (cell == goal_cell && goal_traversable) {
          terminal = current.state;
          break;
        }
        // Crossing inscribed cells leaves the existing goal eligibility policy intact.
        if (o.tolerance > 0.0 && !result.escaped_goal &&
          (!allow_inscribed || traversable(cell)))
        {
          const double error = distance(current.state == root ? start : center(cell), goal);
          if (error <= o.tolerance + kEpsilon && error < best_error) {
            if (best == missing) {first_approach_expansion = result.grid_expanded;}
            best = current.state;
            best_error = error;
          }
        }
        if (best != missing && result.grid_expanded - first_approach_expansion >=
          size_t(o.max_on_approach_iterations))
        {
          break;
        }
        if (result.grid_expanded >= size_t(o.max_iterations)) {
          if (best != missing) {break;}
          throw nav2_core::PlannerTimedOut("Voronoi grid search iteration limit reached");
        }

        const int x = cell % w, y = cell / w;
        const bool bias_departure = start_heading.applies(x, y);
        const double incoming = !track_heading ? 0.0 :
          (current.state == root ? start_yaw : (current.state % stride) * kPi / 4.0);
        const double current_penalty = search_penalty(cell);
        for (size_t dir = 0; dir < kDx.size(); ++dir) {
          const int nx = x + kDx[dir], ny = y + kDy[dir];
          if (nx < 0 || ny < 0 || nx >= static_cast<int>(w) || ny >= static_cast<int>(h)) {
            continue;
          }
          const size_t next = size_t(ny) * w + nx;
          if (next == start_cell || !can_cross(next)) {continue;}
          const size_t state = next * stride + (track_heading ? dir : 0);
          const double step = kDx[dir] && kDy[dir] ? diagonal_step : cardinal_step;
          const double recorded = recorded_cost(state);
          // The next-cell and heading penalties can only increase the candidate cost.
          const double min_candidate = current.g +
            step * (1.0 + current_penalty * 0.5 * penalty_scale);
          const double min_stored =
            sparse_records ? min_candidate : static_cast<double>(static_cast<float>(min_candidate));
          if (min_stored >= recorded) {continue;}
          const double next_penalty = search_penalty(next);
          const double average_penalty = (current_penalty + next_penalty) * 0.5;
          double candidate = current.g + step * (1.0 + average_penalty * penalty_scale);
          if (bias_departure) {
            candidate += step * (start_heading.weight * start_heading.direction_penalty[dir]);
          }
          if (track_heading) {
            const double turn = std::remainder(dir * kPi / 4.0 - incoming, 2.0 * kPi);
            candidate += o.turn_penalty * std::abs(turn);
          }
          // Compare at the stored precision. The queue carries the unrounded
          // cost so long routes do not accumulate float rounding at every step.
          const double stored_cost =
            sparse_records ? candidate : static_cast<double>(static_cast<float>(candidate));
          if (stored_cost < recorded) {
            enqueue(state, candidate, current.state, estimate(nx, ny));
          }
        }
      }
    };
  search(std::false_type{});
  if (terminal == missing && best == missing && o.allow_inscribed_fallback) {
    check();
    reset_grid_costs.clear();
    sparse_costs.clear();
    open.clear();
    // Keep the combined iteration count and the original planning deadline.
    sparse_records = sparse_records ||
      diagonal_step * (1.0 + search_weight + inscribed_penalty) * o.max_iterations >
      std::numeric_limits<float>::max() / 2.0;
    search(std::true_type{});
    if (terminal != missing || best != missing) {
      result.used_inscribed_fallback = true;
      safety_options.max_center_cost = std::max(
        safety_options.max_center_cost,
          static_cast<int>(nav2_costmap_2d::INSCRIBED_INFLATED_OBSTACLE));
    }
  }
  result.grid_search_ms = elapsedMs(search_started);
  const bool reached_target = terminal != missing;
  if (!reached_target) {
    if (best == missing) {
      throw nav2_core::NoValidPathCouldBeFound("Start and goal are in disconnected grid regions");
    }
    terminal = best;
    result.used_tolerance = true;
  }

  // Use the searched cell centers so an off-center input pose cannot bend an
  // edge through an unsearched cell. Exact poses connect inside their own cells.
  std::vector<Point> raw;
  for (size_t state = terminal; ;
    state = sparse_records ? sparse_costs.at(state).parent : grid_parents[state])
  {
    check();
    if (state == root && terminal == root) {break;}
    raw.push_back(center(state / stride));
    if (state == root) {break;}
  }
  std::reverse(raw.begin(), raw.end());
  const bool start_connector = !raw.empty() && distance(raw.front(), start) >= kEpsilon;
  const bool goal_connector = reached_target &&
    (raw.empty() || distance(raw.back(), goal) >= kEpsilon);
  if (raw.empty() || start_connector) {
    raw.insert(raw.begin(), start);
  } else {
    raw.front() = start;
  }
  if (reached_target) {
    if (goal_connector) {raw.push_back(goal);} else {raw.back() = goal;}
  }
  const auto final_yaw = [&](const std::vector<Point> & points) {
      if (!o.use_final_approach_orientation) {return goal_yaw;}
      if (points.size() < 2) {return start_yaw;}
      return heading(points[points.size() - 2], points.back());
    };
  result.raw_points = raw.size();

  const auto post_started = Clock::now();
  const auto route_start_cost = costs[start_cell];
  const bool escape_post_start =
    route_start_cost != nav2_costmap_2d::NO_INFORMATION &&
    route_start_cost > safety_options.max_center_cost;
  try {
    auto post_options = safety_options;
    post_options.cost_travel_multiplier = total_weight;
    PathProcessor::GuidanceCache guidance_cache;
    PathProcessor post(map, footprint, post_options, guarded_cancel, guidance_cost, guidance_cache);
    // The optimizer checks continuous connections, so it can bypass the
    // short cell-center detours at the exact start and goal.
    auto input = raw;
    if (start_connector) {input.erase(input.begin() + 1);}
    if (goal_connector && terminal != root && input.size() > 2) {
      input.erase(input.end() - 2);
    }
    auto processed = post.process(input, start_yaw, final_yaw(input), escape_post_start);
    if (processed.used_fallback) {
      result.fallback_reason = "straightening returned a fallback path";
    } else {
      PathProcessor safety(map, footprint, safety_options, guarded_cancel);
      const double yaw = final_yaw(processed.points);
      const bool valid = escape_post_start ?
        safety.validStartEscape(processed.points, start_yaw, yaw) :
        safety.validPath(processed.points, start_yaw, yaw);
      if (valid) {
        result.points = std::move(processed.points);
        result.final_yaw = yaw;
        result.rounded_corners = processed.rounded_corners;
        result.postprocess_ms = elapsedMs(post_started);
        prepend_escape();
        check();
        if (result.guidance_rebuilt) {work.guidance_options = o;}
        return result;
      }
      result.fallback_reason = safety.lastFailure();
    }
  } catch (const nav2_core::NoValidPathCouldBeFound & e) {
    result.fallback_reason = e.what();
  }

  check();
  result.final_yaw = final_yaw(raw);
  if (result.used_inscribed_fallback || footprint_escape) {
    PathProcessor safety(map, footprint, safety_options, guarded_cancel);
    if (!safety.validPath(raw, start_yaw, result.final_yaw)) {
      const auto raw_failure = safety.lastFailure();
      if (footprint_escape) {
        result.points = tryDirectContinuation(
          safety, raw, start_yaw, safety_options.max_shortcut_length, final_yaw);
      }
      if (result.points.empty()) {
        result.fallback_reason = std::string(footprint_escape ?
          "Route after start footprint escape failed swept-footprint validation: " :
          "Inscribed fallback failed swept-footprint validation: ") + raw_failure;
        if (o.strict_footprint_validation) {
          throw nav2_core::NoValidPathCouldBeFound(result.fallback_reason);
        }
      } else {
        result.final_yaw = final_yaw(result.points);
        result.fallback_reason.clear();
      }
    }
  }
  if (result.points.empty()) {
    result.points = std::move(raw);
    result.used_fallback = true;
    if (!footprint_escape_failure.empty()) {
      if (!result.fallback_reason.empty()) {footprint_escape_failure += "; ";}
      result.fallback_reason = footprint_escape_failure + result.fallback_reason;
    }
  }
  result.postprocess_ms = elapsedMs(post_started);
  prepend_escape();
  check();
  if (result.guidance_rebuilt) {work.guidance_options = o;}
  return result;
}
}  // namespace voronoi_global_planner
