// Copyright 2026 Jazzy. Licensed under the Apache License, Version 2.0.
#include "voronoi_global_planner/planner.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <string>
#include <unordered_map>
#include <utility>
#include "nav2_core/planner_exceptions.hpp"
#include "nav2_costmap_2d/cost_values.hpp"

namespace voronoi_global_planner
{
namespace
{
constexpr double kPi = 3.14159265358979323846;
constexpr double kEpsilon = 1e-9;
constexpr double kInfinity = std::numeric_limits<double>::infinity();
constexpr std::array<int, 8> kDx{{1, 1, 0, -1, -1, -1, 0, 1}};
constexpr std::array<int, 8> kDy{{0, 1, 1, 1, 0, -1, -1, -1}};
double distance(Point a, Point b) {return std::hypot(a.x - b.x, a.y - b.y);}
double heading(Point a, Point b) {return std::atan2(b.y - a.y, b.x - a.x);}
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
  const std::vector<double> nonnegative{tolerance, cost_travel_multiplier, voronoi_weight,
    clearance_weight, turn_penalty};
  for (double v : nonnegative) {
    if (!std::isfinite(v) || v < 0.0) {throw std::invalid_argument("Invalid Voronoi weight/tolerance");}
  }
  for (double v : {max_planning_time, preferred_clearance, influence_distance}) {
    if (!std::isfinite(v) || v <= 0.0) {throw std::invalid_argument("Invalid Voronoi time/distance");}
  }
  if (max_iterations <= 0 || max_on_approach_iterations < 0 ||
    !std::isfinite(cost_travel_multiplier + voronoi_weight + clearance_weight))
  {
    throw std::invalid_argument("Invalid Voronoi iteration limit/combined weights");
  }
}

Result Planner::plan(const nav2_costmap_2d::Costmap2D & map,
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
  Result result;
  const auto w = map.getSizeInCellsX(), h = map.getSizeInCellsY();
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
      std::equal(work.raw_costs.begin(), work.raw_costs.end(), costs);
    if (!same_costs || work.guidance_options->allow_unknown != o.allow_unknown) {
      result.field_rebuilt = field_.update(map, o.allow_unknown, check);
    }
    if (result.field_rebuilt) {work.guidance_options.reset();}
  }
  unsigned int sx, sy, gx, gy;
  if (!map.worldToMap(start.x, start.y, sx, sy)) {
    throw nav2_core::StartOutsideMapBounds("Voronoi start is outside the costmap");
  }
  if (!map.worldToMap(goal.x, goal.y, gx, gy)) {
    throw nav2_core::GoalOutsideMapBounds("Voronoi goal is outside the costmap");
  }
  auto safety_options = o.straightening;
  safety_options.allow_unknown = o.allow_unknown;
  safety_options.cost_travel_multiplier = o.cost_travel_multiplier;
  const size_t start_cell = size_t(sy) * w + sx, goal_cell = size_t(gy) * w + gx;
  const auto traversable = [&](size_t cell) {
      const auto cost = costs[cell];
      return cost == nav2_costmap_2d::NO_INFORMATION ? o.allow_unknown :
             cost < nav2_costmap_2d::INSCRIBED_INFLATED_OBSTACLE;
    };
  const auto start_cost = costs[start_cell];
  if (start_cost == nav2_costmap_2d::LETHAL_OBSTACLE ||
    (start_cost == nav2_costmap_2d::NO_INFORMATION && !o.allow_unknown))
  {
    throw nav2_core::StartOccupied(
            "Voronoi start center is blocked: cost=" + std::to_string(start_cost));
  }
  const bool escape_start_cell = !traversable(start_cell);
  const bool escape_post_start = escape_start_cell ||
    (start_cost != nav2_costmap_2d::NO_INFORMATION && start_cost > safety_options.max_center_cost);
  const bool goal_traversable = traversable(goal_cell);
  if (!goal_traversable && o.tolerance == 0.0) {
    throw nav2_core::GoalOccupied("Voronoi goal center is blocked");
  }
  if (distance(start, goal) < kEpsilon && goal_traversable) {
    result.points = {start};
    result.final_yaw = o.use_final_approach_orientation ? start_yaw : goal_yaw;
    result.raw_points = 1;
    PathProcessor safety(map, footprint, safety_options, guarded_cancel);
    if (!safety.validPath(result.points, start_yaw, result.final_yaw)) {
      throw nav2_core::NoValidPathCouldBeFound(
              "In-place goal orientation is infeasible: " + safety.lastFailure());
    }
    check();
    return result;
  }

  const auto center = [&](size_t cell) {
      Point p;
      map.mapToWorld(cell % w, cell / w, p.x, p.y); return p;
    };

  // A smooth medial-axis potential, with bounded influence in open areas.
  // Store the same field as costs for postprocessing so shortcuts retain the
  // corridor preference even on maps without an InflationLayer.
  const double total_weight = o.cost_travel_multiplier + o.voronoi_weight + o.clearance_weight;
  // Rescale only exceptionally large penalties before storing them in float.
  const double penalty_scale = std::max(
    1.0, total_weight / std::numeric_limits<float>::max() * 2.0);
  auto & travel = work.travel;
  auto & guidance = work.guidance;
  {
    const Timer timer{result.guidance_ms};
    const auto & cached = work.guidance_options;
    if (!cached || cached->allow_unknown != o.allow_unknown ||
      cached->straightening.max_center_cost != safety_options.max_center_cost ||
      cached->cost_travel_multiplier != o.cost_travel_multiplier ||
      cached->voronoi_weight != o.voronoi_weight || cached->clearance_weight != o.clearance_weight ||
      cached->influence_distance != o.influence_distance ||
      cached->preferred_clearance != o.preferred_clearance ||
      !same_costs)
    {
      work.guidance_options.reset();  // A canceled build cannot be reused.
      work.raw_costs.assign(costs, costs + count);
      guidance.assign(costs, costs + count);
      travel.assign(count, 0.0f);
      for (size_t i = 0; i < count; ++i) {
        if ((i & 1023u) == 0) {check();}
        const auto cost = costs[i];
        if (!traversable(i)) {continue;}
        const double clearance = field_.clearance(i), to_axis = field_.skeletonDistance(i);
        const double envelope = std::pow(std::max(0.0, 1.0 - clearance / o.influence_distance), 2);
        const double axis = std::isfinite(to_axis) ?
          to_axis / std::max(kEpsilon, clearance + to_axis) : 0.0;
        const double proximity = std::pow(std::max(0.0, 1.0 - clearance / o.preferred_clearance), 2);
        const double normalized = cost == nav2_costmap_2d::NO_INFORMATION ? 1.0 : cost / 252.0;
        const double penalty = o.cost_travel_multiplier * normalized +
          o.voronoi_weight * axis * envelope + o.clearance_weight * proximity;
        travel[i] = static_cast<float>(penalty / penalty_scale);
        if (cost != nav2_costmap_2d::NO_INFORMATION && total_weight > 0.0) {
          guidance[i] = static_cast<unsigned char>(std::clamp(
              std::lround(penalty_scale == 1.0 ?
                252.0 * penalty / total_weight : 252.0 * (penalty / total_weight)), 0l, long(safety_options.max_center_cost)));
        }
      }
      work.guidance_options = o;
      result.guidance_rebuilt = true;
    }
  }
  const double cardinal_step = map.getResolution();
  const double diagonal_step = cardinal_step * std::sqrt(2.0);
  const auto estimate = [&](size_t cell) {
      const int dx = std::abs(int(cell % w) - int(gx));
      const int dy = std::abs(int(cell / w) - int(gy));
      return (std::max(dx, dy) - std::min(dx, dy)) * cardinal_step +
             std::min(dx, dy) * diagonal_step;
    };

  // Both search modes use the same center-cell connectivity as Smac2D.
  // Tracking arrival directions adds a soft turn cost to the same graph.
  const bool track_heading = !o.try_grid_path_first && o.turn_penalty > 0.0;
  // Sparse double records also handle scales outside the dense float range.
  const bool sparse_records = track_heading ||
    cardinal_step < std::numeric_limits<float>::min() ||
    diagonal_step * (1.0 + total_weight) * o.max_iterations >
    std::numeric_limits<float>::max() / 2.0;
  const size_t stride = track_heading ? kDx.size() : 1;
  const size_t root = start_cell * stride;
  auto & open = work.open;
  open.clear();
  auto & grid_costs = work.grid_costs;
  auto & grid_parents = work.grid_parents;
  auto & sparse_costs = work.sparse_costs;
  if (sparse_records) {
    sparse_costs.clear();
  } else {
    grid_costs.assign(count, std::numeric_limits<float>::infinity());
    grid_parents.resize(count);
  }
  const auto recorded_cost = [&](size_t state) {
      if (!sparse_records) {return double(grid_costs[state]);}
      const auto existing = sparse_costs.find(state);
      return existing == sparse_costs.end() ? kInfinity : existing->second.g;
    };
  const auto enqueue = [&](size_t state, double g, size_t parent) {
      if (sparse_records) {
        sparse_costs.insert_or_assign(state, Record{g, parent});
      } else {
        grid_costs[state] = static_cast<float>(g);
        // Field validation bounds the number of cells below INT_MAX.
        grid_parents[state] = static_cast<uint32_t>(parent);
      }
      open.push({g + estimate(state / stride), g, state});
    };

  constexpr size_t missing = std::numeric_limits<size_t>::max();
  size_t terminal = missing, best = missing;
  double best_error = kInfinity;
  size_t first_approach_expansion = 0;
  const auto search_started = Clock::now();
  enqueue(root, 0.0, root);
  while (!open.empty()) {
    check();
    const auto current = open.top();
    open.pop();
    const double queued_cost = sparse_records ? current.g : double(static_cast<float>(current.g));
    if (queued_cost != recorded_cost(current.state)) {continue;}
    const size_t cell = current.state / stride;
    ++result.grid_expanded;
    if (cell == goal_cell && goal_traversable) {
      terminal = current.state;
      break;
    }
    if (o.tolerance > 0.0 && !(escape_start_cell && cell == start_cell)) {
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
    const double incoming = current.state == root ? start_yaw : (current.state % stride) * kPi / 4.0;
    for (size_t dir = 0; dir < kDx.size(); ++dir) {
      const int nx = x + kDx[dir], ny = y + kDy[dir];
      if (nx < 0 || ny < 0 || nx >= int(w) || ny >= int(h)) {continue;}
      const size_t next = size_t(ny) * w + nx;
      if (next == start_cell || !traversable(next)) {continue;}
      const size_t state = next * stride + (track_heading ? dir : 0);
      const double step = kDx[dir] && kDy[dir] ? diagonal_step : cardinal_step;
      const double average_penalty = (double(travel[cell]) + travel[next]) * 0.5;
      double candidate = current.g + step * (1.0 + average_penalty * penalty_scale);
      if (track_heading) {
        const double turn = std::remainder(dir * kPi / 4.0 - incoming, 2.0 * kPi);
        candidate += o.turn_penalty * std::abs(turn);
      }
      // Compare at the stored precision. The queue carries the unrounded
      // cost so long routes do not accumulate float rounding at every step.
      const double stored_cost = sparse_records ? candidate : double(static_cast<float>(candidate));
      if (stored_cost < recorded_cost(state)) {enqueue(state, candidate, current.state);}
    }
  }
  result.grid_search_ms = elapsedMs(search_started);
  if (terminal == missing) {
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
    if (state == root && (escape_start_cell || terminal == root)) {break;}
    raw.push_back(center(state / stride));
    if (state == root) {break;}
  }
  std::reverse(raw.begin(), raw.end());
  const bool start_connector = !escape_start_cell && !raw.empty() &&
    distance(raw.front(), start) >= kEpsilon;
  const bool goal_connector = !result.used_tolerance &&
    (raw.empty() || distance(raw.back(), goal) >= kEpsilon);
  if (raw.empty() || escape_start_cell || start_connector) {
    raw.insert(raw.begin(), start);
  } else {
    raw.front() = start;
  }
  if (!result.used_tolerance) {
    if (goal_connector) {raw.push_back(goal);} else {raw.back() = goal;}
  }
  const auto final_yaw = [&](const std::vector<Point> & points) {
      if (!o.use_final_approach_orientation) {return goal_yaw;}
      if (points.size() < 2) {return start_yaw;}
      return heading(points[points.size() - 2], points.back());
    };
  result.raw_points = raw.size();

  const auto post_started = Clock::now();
  PathProcessor safety(map, footprint, safety_options, guarded_cancel);
  const auto accept = [&](std::vector<Point> points, size_t rounded_corners, bool fallback) {
      const double yaw = final_yaw(points);
      const bool valid = escape_post_start ?
        safety.validStartEscape(points, start_yaw, yaw) : safety.validPath(points, start_yaw, yaw);
      if (valid) {
        check();
        result.points = std::move(points);
        result.final_yaw = yaw;
        result.rounded_corners = rounded_corners;
        result.used_fallback = fallback;
        result.postprocess_ms = elapsedMs(post_started);
      }
      return valid;
    };
  std::string post_failure;
  try {
    auto post_options = safety_options;
    post_options.cost_travel_multiplier = total_weight;
    PathProcessor post(map, footprint, post_options, guarded_cancel, guidance);
    // The optimizer checks continuous connections, so it can bypass the
    // short cell-center detours at the exact start and goal.
    auto input = raw;
    if (start_connector) {input.erase(input.begin() + 1);}
    if (goal_connector && terminal != root && input.size() > 2) {
      input.erase(input.end() - 2);
    }
    auto processed = post.process(input, start_yaw, final_yaw(input), escape_post_start);
    if (accept(std::move(processed.points), processed.rounded_corners, processed.used_fallback)) {
      return result;
    }
    post_failure = safety.lastFailure();
  } catch (const nav2_core::NoValidPathCouldBeFound & e) {
    post_failure = e.what();
  }
  if (accept(raw, 0, true)) {
    return result;
  }
  const std::string raw_failure = safety.lastFailure();
  // Every continuous candidate starts at the same pose. Keep the grid path
  // when only the centerline can be validated after a start footprint overlap.
  if (terminal != root && safety.footprintOverlapsObstacle(start, start_yaw) &&
    safety.validCenterPath(raw))
  {
    check();
    result.final_yaw = final_yaw(raw);
    result.points = std::move(raw);
    result.used_fallback = true;
    result.postprocess_ms = elapsedMs(post_started);
    result.start_footprint_fallback_reason = safety.lastFailure();
    return result;
  }

  // If the guided route is infeasible, test continuous connections using the real
  // costmap. Prefer the simplest connection and check the heading of each actual leg.
  const Point endpoint = raw.back();
  const double limit = safety_options.max_shortcut_length;
  const auto try_connection = [&](const std::vector<Point> & points) {
      return accept(safety.resample(points), 0, false);
    };
  const double direct_length = distance(start, endpoint);
  if (direct_length <= limit && try_connection({start, endpoint})) {
    return result;
  }
  constexpr size_t max_waypoints = 8;
  const size_t candidates = std::min(max_waypoints, raw.size() > 2 ? raw.size() - 2 : 0);
  for (size_t i = 1; i <= candidates; ++i) {
    const Point waypoint = raw[i * (raw.size() - 1) / (candidates + 1)];
    const double projection =
      (waypoint.x - start.x) * (endpoint.x - start.x) +
      (waypoint.y - start.y) * (endpoint.y - start.y);
    if (projection > 0.0 && projection < direct_length * direct_length &&
      distance(start, waypoint) <= limit && distance(waypoint, endpoint) <= limit &&
      try_connection({start, waypoint, endpoint}))
    {
      return result;
    }
  }
  check();
  throw nav2_core::NoValidPathCouldBeFound(
          "Voronoi postprocessing failed (" + post_failure + "); grid path failed (" +
          raw_failure + "); no valid continuous connection");
}
}  // namespace voronoi_global_planner
