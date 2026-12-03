// Copyright 2026 Jazzy. Licensed under the Apache License, Version 2.0.
#include "voronoi_global_planner/planner.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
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
struct Record {double g; size_t parent;};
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
enum ReverseState : unsigned char {Unvisited, Queued, Settled};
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
  const Check check = [&]() {
      if (cancel_checker && cancel_checker()) {
        throw nav2_core::PlannerCancelled("Voronoi planning canceled");
      }
      if (std::chrono::duration<double>(std::chrono::steady_clock::now() - began).count() >=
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
  std::string candidate_failure;
  const auto w = map.getSizeInCellsX(), h = map.getSizeInCellsY();
  const size_t count = size_t(w) * h, root = count * 8;
  // Bound retained storage when switching between large and small maps.
  auto & work = workspace_;
  if (work.count != count) {
    work = Workspace{};
    work.count = count;
  }
  {
    const Timer timer{result.field_ms};
    result.field_rebuilt = field_.update(map, o.allow_unknown, check);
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
  const auto * costs = map.getCharMap();
  const auto traversable = [&](size_t cell) {
      const auto cost = costs[cell];
      return cost == nav2_costmap_2d::NO_INFORMATION ? o.allow_unknown :
             cost <= safety_options.max_center_cost;
    };
  const auto start_cost = costs[start_cell];
  if (start_cost == nav2_costmap_2d::LETHAL_OBSTACLE ||
    (start_cost == nav2_costmap_2d::NO_INFORMATION && !o.allow_unknown))
  {
    throw nav2_core::StartOccupied(
            "Voronoi start center is blocked: cost=" + std::to_string(start_cost));
  }
  const bool escape_start_cell = !traversable(start_cell);
  PathProcessor safety(map, footprint, safety_options, guarded_cancel);
  const auto valid_from_start = [&](const std::vector<Point> & path, double final_yaw) {
      return escape_start_cell ? safety.validStartEscape(path, start_yaw, final_yaw) :
             safety.validPath(path, start_yaw, final_yaw);
    };
  if (!(escape_start_cell ? safety.validStartPose(start, start_yaw) :
    safety.validPose(start, start_yaw)))
  {
    throw nav2_core::NoValidPathCouldBeFound(
            "Voronoi start footprint is invalid at yaw=" + std::to_string(start_yaw) +
            ": " + safety.lastFailure());
  }
  const bool goal_valid = safety.validSweptPose(goal, goal_yaw);
  if (!goal_valid && o.tolerance == 0.0 && !o.use_final_approach_orientation) {
    throw nav2_core::GoalOccupied("Voronoi goal footprint is in collision");
  }
  if (distance(start, goal) < kEpsilon && valid_from_start({start},
      o.use_final_approach_orientation ? start_yaw : goal_yaw))
  {
    result.points = {start}; result.final_yaw = o.use_final_approach_orientation ? start_yaw : goal_yaw;
    result.raw_points = 1; check(); return result;
  }

  const auto center = [&](size_t cell) {
      Point p;
      map.mapToWorld(cell % w, cell / w, p.x, p.y); return p;
    };

  // A smooth medial-axis potential, with bounded influence in open areas.
  // Store the same field as costs for postprocessing so shortcuts retain the
  // corridor preference even on maps without an InflationLayer.
  const double total_weight = o.cost_travel_multiplier + o.voronoi_weight + o.clearance_weight;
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
      !std::equal(work.raw_costs.begin(), work.raw_costs.end(), costs))
    {
      work.guidance_options.reset();  // A canceled build cannot be reused.
      work.raw_costs.assign(costs, costs + count);
      guidance.assign(costs, costs + count);
      travel.assign(count, 1.0);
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
        travel[i] += penalty;
        if (cost != nav2_costmap_2d::NO_INFORMATION && total_weight > 0.0) {
          guidance[i] = static_cast<unsigned char>(std::clamp(
              std::lround(252.0 * penalty / total_weight), 0l, long(safety_options.max_center_cost)));
        }
      }
      work.guidance_options = o;
      result.guidance_rebuilt = true;
    }
  }
  double radius = 0.0;
  for (const auto & p : footprint) {radius = std::max(radius, std::hypot(p.x, p.y));}
  const double margin = safety_options.min_clearance +
    std::min(safety_options.collision_check_step, map.getResolution() * 0.5) * 0.5 + 1e-8;
  // Lazy reverse Dijkstra gives a cost/obstacle-aware lower bound. Ignoring
  // footprint orientation and turn penalties keeps it admissible. Once the
  // start is settled, most useful forward successors already have exact bounds.
  auto & lower_bound = work.lower_bound;
  auto & reverse_parent = work.reverse_parent;
  auto & reverse_state = work.reverse_state;
  auto & reverse_open = work.reverse_open;
  // Seed only the bounding rectangle. The distance predicate and row-major
  // insertion order match the full-grid scan.
  const auto for_goal_cells = [&](double radius_m, const auto & visit) {
      const double cells = std::ceil(radius_m / map.getResolution()) + 1.0;
      const auto low = [cells](unsigned int cell) {
          return static_cast<int>(std::max(0.0, cell - cells));
        };
      const auto high = [cells](unsigned int cell, unsigned int size) {
          return static_cast<int>(std::min(double(size - 1), cell + cells));
        };
      for (int y = low(gy); y <= high(gy, h); ++y) {
        check();
        for (int x = low(gx); x <= high(gx, w); ++x) {
          const size_t cell = size_t(y) * w + x;
          if (traversable(cell)) {visit(cell);}
        }
      }
    };
  const auto is_grid_goal = [&](size_t cell) {
      return cell == goal_cell ||
             (o.tolerance > 0.0 && distance(center(cell), goal) <= o.tolerance + kEpsilon);
    };
  const auto reset_grid_search = [&]() {
      lower_bound.resize(count);
      reverse_parent.resize(count);
      reverse_state.assign(count, Unvisited);
      reverse_open.clear();
    };
  const auto visit_neighbors = [&](size_t cell, const auto & visit) {
      const int x = cell % w, y = cell / w;
      for (size_t dir = 0; dir < 8; ++dir) {
        const int nx = x + kDx[dir], ny = y + kDy[dir];
        if (nx < 0 || ny < 0 || nx >= int(w) || ny >= int(h)) {continue;}
        const size_t next = size_t(ny) * w + nx;
        if (reverse_state[next] == Settled || !traversable(next)) {continue;}
        const bool diagonal = kDx[dir] && kDy[dir];
        if (diagonal &&
          (!traversable(size_t(y) * w + nx) || !traversable(size_t(ny) * w + x))) {continue;}
        visit(next, diagonal);
      }
    };
  const double cardinal_step = map.getResolution();
  const double diagonal_step = cardinal_step * std::sqrt(2.0);
  const auto grid_cost = [&](size_t from, size_t to, bool diagonal, double g) {
      return g + (diagonal ? diagonal_step : cardinal_step) * (travel[from] + travel[to]) * 0.5;
    };
  const auto enqueue = [&](size_t cell, double g, double h_value) {
      lower_bound[cell] = g;
      reverse_state[cell] = Queued;
      reverse_open.push({g + h_value, g, cell});
    };
  const auto enqueue_if_better = [&](size_t next, double g, size_t parent, const auto & estimate) {
      if (g < (reverse_state[next] == Unvisited ? kInfinity : lower_bound[next])) {
        reverse_parent[next] = static_cast<int>(parent);
        enqueue(next, g, estimate(next));
      }
    };
  const auto zero_estimate = [](size_t) {return 0.0;};
  const auto seed_reverse = [&]() {
      const Timer timer{result.reverse_ms};
      reset_grid_search();
      for_goal_cells(o.tolerance + kEpsilon, [&](size_t cell) {
          if (is_grid_goal(cell)) {
            reverse_parent[cell] = static_cast<int>(cell);
            enqueue(cell, 0.0, 0.0);
          }
        });
    };
  bool track_reverse_parent = true;
  const auto heuristic = [&](size_t requested) {
      if (reverse_state[requested] == Settled) {return lower_bound[requested];}
      const Timer timer{result.reverse_ms};
      while (reverse_state[requested] != Settled && !reverse_open.empty()) {
        if ((result.distance_expanded & 255u) == 0) {check();}
        const auto current = reverse_open.top(); reverse_open.pop();
        const size_t cell = current.state;
        if (reverse_state[cell] == Settled || current.g != lower_bound[cell]) {continue;}
        reverse_state[cell] = Settled; ++result.distance_expanded;
        visit_neighbors(cell, [&](size_t next, bool diagonal) {
            const double candidate = grid_cost(cell, next, diagonal, current.g);
            if (track_reverse_parent) {
              enqueue_if_better(next, candidate, cell, zero_estimate);
            } else if (candidate < (reverse_state[next] == Unvisited ? kInfinity : lower_bound[next])) {
              enqueue(next, candidate, 0.0);
            }
          });
      }
      return reverse_state[requested] == Unvisited ? kInfinity : lower_bound[requested];
    };
  const auto require_connected = [&]() {
      seed_reverse();
      if (!std::isfinite(heuristic(start_cell))) {
        throw nav2_core::NoValidPathCouldBeFound("Start and goal are in disconnected grid regions");
      }
    };
  const auto forward_grid_path = [&]() {
      const Timer timer{result.grid_search_ms};
      reset_grid_search();
      int min_x = int(w), min_y = int(h), max_x = -1, max_y = -1;
      for_goal_cells(o.tolerance + kEpsilon, [&](size_t cell) {
          if (is_grid_goal(cell)) {
            const int x = cell % w, y = cell / w;
            min_x = std::min(min_x, x); max_x = std::max(max_x, x);
            min_y = std::min(min_y, y); max_y = std::max(max_y, y);
          }
        });
      if (max_x < 0) {return std::vector<size_t>{};}
      // Octile distance to the bounding rectangle of valid goal cells. All
      // grid edges cost at least their geometric length, even inside the box.
      const auto estimate = [&](size_t cell) {
          const int x = cell % w, y = cell / w;
          const int dx = std::max({0, min_x - x, x - max_x});
          const int dy = std::max({0, min_y - y, y - max_y});
          return (std::max(dx, dy) - std::min(dx, dy)) * cardinal_step +
                 std::min(dx, dy) * diagonal_step;
        };
      enqueue(start_cell, 0.0, estimate(start_cell));
      while (!reverse_open.empty()) {
        if ((result.grid_expanded & 255u) == 0) {check();}
        const auto current = reverse_open.top(); reverse_open.pop();
        const auto cell = current.state;
        if (reverse_state[cell] == Settled || current.g != lower_bound[cell]) {continue;}
        reverse_state[cell] = Settled;
        ++result.grid_expanded;
        const int x = cell % w, y = cell / w;
        if (x >= min_x && x <= max_x && y >= min_y && y <= max_y && is_grid_goal(cell)) {
          std::vector<size_t> path;
          for (size_t next = cell; next != start_cell; next = size_t(reverse_parent[next])) {
            check();
            path.push_back(next);
          }
          path.push_back(start_cell);
          std::reverse(path.begin(), path.end());
          return path;
        }
        visit_neighbors(cell, [&](size_t next, bool diagonal) {
            enqueue_if_better(next, grid_cost(cell, next, diagonal, current.g), cell, estimate);
          });
      }
      return std::vector<size_t>{};
    };
  const auto finish = [&](const std::vector<Point> & raw, double terminal_yaw) {
      const Timer timer{result.postprocess_ms};
      Result output = result;
      output.raw_points = raw.size();
      auto post_options = safety_options;
      post_options.cost_travel_multiplier = total_weight;
      PathProcessor post(map, footprint, post_options, guarded_cancel, guidance);
      auto processed = post.process(raw, start_yaw, terminal_yaw, escape_start_cell);
      output.points = std::move(processed.points);
      output.rounded_corners = processed.rounded_corners;
      output.used_fallback = processed.used_fallback;
      output.final_yaw = terminal_yaw;
      if (o.use_final_approach_orientation && output.points.size() > 1) {
        output.final_yaw = heading(output.points[output.points.size() - 2], output.points.back());
      }
      const auto check_started = Clock::now();
      if (!valid_from_start(output.points, output.final_yaw)) {
        throw nav2_core::NoValidPathCouldBeFound("Final Voronoi path failed swept-footprint validation");
      }
      output.collision_ms += elapsedMs(check_started);
      check();
      output.postprocess_ms += elapsedMs(timer.start);
      return output;
    };
  // Exact poses are virtual endpoints, rather than compulsory visits to their
  // containing cell centers. A short diagonal snap can require a large rotation
  // even when driving straight out of the pose is collision-free.
  const double connection_radius = std::max({0.5, 2.0 * radius, 4.0 * map.getResolution()});
  const auto nearby_cells = [&](Point p, unsigned int px, unsigned int py) {
      std::vector<size_t> cells;
      const int reach = static_cast<int>(std::ceil(connection_radius / map.getResolution()));
      for (int y = std::max(0, int(py) - reach); y <= std::min(int(h) - 1, int(py) + reach); ++y) {
        check();
        for (int x = std::max(0, int(px) - reach); x <= std::min(int(w) - 1, int(px) + reach); ++x) {
          const size_t cell = size_t(y) * w + x;
          if (traversable(cell) && distance(p, center(cell)) <= connection_radius + kEpsilon) {
            cells.push_back(cell);
          }
        }
      }
      return cells;
    };
  std::vector<size_t> start_connections, goal_connections;
  const auto connect_endpoints = [&]() {
      const Timer timer{result.endpoints_ms};
      for (size_t cell : nearby_cells(start, sx, sy)) {
        check();
        const Point p = center(cell);
        const double yaw = distance(start, p) < kEpsilon ? start_yaw : heading(start, p);
        if (valid_from_start({start, p}, yaw)) {start_connections.push_back(cell);}
      }
      for (size_t cell : nearby_cells(goal, gx, gy)) {
        check();
        const Point p = center(cell);
        const double yaw = distance(p, goal) < kEpsilon ? goal_yaw : heading(p, goal);
        if (safety.validPath({p, goal}, yaw, o.use_final_approach_orientation ? yaw : goal_yaw)) {
          goal_connections.push_back(cell);
        }
      }
      result.start_connections = start_connections.size();
      result.goal_connections = goal_connections.size();
    };
  if (o.try_grid_path_first) {
    // A cell path can become feasible after shortcuts and fillets remove its
    // artificial 45-degree stair-step turns. It is only a candidate: both the
    // processor and the original snapshot must validate the complete output.
    const auto try_grid_candidate = [&](const std::vector<size_t> & cells) -> std::optional<Result> {
        std::vector<Point> candidate{start};
        for (const auto cell : cells) {
          check();
          if (escape_start_cell && cell == start_cell) {continue;}
          candidate.push_back(center(cell));
        }
        // A grid candidate can end at a tolerance cell. Try the exact goal
        // first; heading-aware search can return a tolerated endpoint later.
        candidate.push_back(goal);
        double final = goal_yaw;
        if (o.use_final_approach_orientation) {
          final = start_yaw;
          for (size_t i = candidate.size() - 1; i > 0; --i) {
            if (distance(candidate[i - 1], candidate.back()) > kEpsilon) {
              final = heading(candidate[i - 1], candidate.back()); break;
            }
          }
        }
        try {
          ++result.grid_candidates;
          auto output = finish(candidate, final);
          output.used_grid_candidate = true;
          return output;
        } catch (const nav2_core::NoValidPathCouldBeFound & e) {
          candidate_failure = e.what();
          check();
          return std::nullopt;
        }
      };
    const auto forward = forward_grid_path();
    if (forward.empty() && !escape_start_cell) {
      throw nav2_core::NoValidPathCouldBeFound("Start and goal are in disconnected grid regions");
    }
    if (!forward.empty()) {
      if (auto output = try_grid_candidate(forward)) {return std::move(*output);}
    }

    // Equal-cost routes can have different swept footprints. Give the old
    // reverse search's route a chance before trying other seed/weight choices.
    if (!escape_start_cell) {
      require_connected();
      std::vector<size_t> reverse;
      for (size_t cell = start_cell; ; cell = size_t(reverse_parent[cell])) {
        check();
        reverse.push_back(cell);
        if (reverse_parent[cell] == static_cast<int>(cell)) {break;}
      }
      if (reverse != forward) {
        if (auto output = try_grid_candidate(reverse)) {return std::move(*output);}
      }
    } else {
      // The soft-blocked root is excluded from reverse searches of the traversable grid.
      reset_grid_search();
    }
    connect_endpoints();
    // Seed a second reverse search with approach-compatible goal connections.
    // This can select a different corridor when the cheapest position-only
    // route arrives at the goal from an orientation that cannot turn in place.
    // A length-focused search supplies an alternative to the original soft-cost
    // optimum. This only changes candidate generation; original cost metrics
    // and swept-footprint validation still decide whether it can be returned.
    for (double guidance_scale : {0.25, 0.5, 0.0, 1.0}) {
      if (start_connections.empty() || goal_connections.empty()) {break;}
      auto search_started = Clock::now();
      std::fill(reverse_state.begin(), reverse_state.end(), Unvisited);
      reverse_open.clear();
      for (size_t cell : goal_connections) {
        lower_bound[cell] = distance(center(cell), goal);
        reverse_parent[cell] = static_cast<int>(cell);
        reverse_state[cell] = Queued;
        reverse_open.push({lower_bound[cell], lower_bound[cell], cell});
      }
      std::vector<Point> attempted_starts;
      while (!reverse_open.empty() && attempted_starts.size() < 4) {
        check();
        const auto current = reverse_open.top(); reverse_open.pop();
        const size_t cell = current.state;
        if (reverse_state[cell] == Settled || current.g != lower_bound[cell]) {continue;}
        reverse_state[cell] = Settled; ++result.distance_expanded;
        const Point p = center(cell);
        // Endpoint connections are collected in cell-index order.
        if (std::binary_search(start_connections.begin(), start_connections.end(), cell) &&
          std::all_of(attempted_starts.begin(), attempted_starts.end(),
          [&](Point previous) {return distance(previous, p) >= 2.0 * map.getResolution();}))
        {
          attempted_starts.push_back(p);
          std::vector<Point> alternative{start};
          for (size_t next = cell; ; next = static_cast<size_t>(reverse_parent[next])) {
            check(); alternative.push_back(center(next));
            if (reverse_parent[next] == static_cast<int>(next)) {break;}
          }
          alternative.push_back(goal);
          double final = goal_yaw;
          if (o.use_final_approach_orientation) {
            for (size_t i = alternative.size() - 1; i > 0; --i) {
              if (distance(alternative[i - 1], goal) > kEpsilon) {
                final = heading(alternative[i - 1], goal); break;
              }
            }
          }
          result.reverse_ms += elapsedMs(search_started);
          try {
            ++result.grid_candidates;
            auto output = finish(alternative, final);
            output.used_grid_candidate = true;
            return output;
          } catch (const nav2_core::NoValidPathCouldBeFound & e) {
            candidate_failure = e.what(); check();
            search_started = Clock::now();
          }
        }
        visit_neighbors(cell, [&](size_t next, bool) {
            const double candidate_cost = current.g + distance(p, center(next)) *
              (1.0 + guidance_scale * ((travel[cell] + travel[next]) * 0.5 - 1.0));
            enqueue_if_better(next, candidate_cost, cell, zero_estimate);
          });
      }
      result.reverse_ms += elapsedMs(search_started);
    }
  } else {
    if (escape_start_cell) {
      reset_grid_search();
    } else {
      require_connected();
    }
    connect_endpoints();
  }
  // Each directed translation and heading pair is checked at most once per
  // snapshot. This is particularly important for long polygons in tight turns.
  const auto strict_started = Clock::now();
  const double reverse_before_strict = result.reverse_ms;
  auto & collision = work.collision;
  collision.assign(count, CollisionCache{});
  const auto cached_check = [](uint16_t & bits, size_t dir, const auto & validate) {
      const auto known = static_cast<uint16_t>(1u << dir);
      const auto free = static_cast<uint16_t>(known << 8);
      if (!(bits & known)) {
        bits |= known;
        if (validate()) {bits |= free;}
      }
      return (bits & free) != 0;
    };
  const auto pose_valid = [&](size_t cell, size_t dir) {
      return cached_check(collision[cell].poses, dir,
          [&] {return safety.validSweptPose(center(cell), dir * kPi / 4.0);});
    };
  const auto edge_valid = [&](size_t a_cell, size_t b_cell, size_t from_dir,
      size_t to_dir, double from, double to) {
      // Distance is 1-Lipschitz. This proves the complete swept circumscribed
      // disk free in open space; narrow passages use the actual polygon.
      const Point a = center(a_cell), b = center(b_cell);
      if (std::min(field_.clearance(a_cell), field_.clearance(b_cell)) >
        radius + std::sqrt(2.0) * margin + distance(a, b) * 0.5)
      {
        return true;
      }
      const Timer timer{result.collision_ms};
      if (!pose_valid(a_cell, to_dir) || !pose_valid(b_cell, to_dir)) {return false;}
      if (from_dir < 8 && from_dir != to_dir) {
        // Rotations are symmetric: store each unordered pair in one of 28 bits.
        const auto first = std::min(from_dir, to_dir), second = std::max(from_dir, to_dir);
        const uint32_t bit = uint32_t{1} << (second * (second - 1) / 2 + first);
        auto & cache = collision[a_cell];
        if (!(cache.rotation_known & bit)) {
          const bool valid = pose_valid(a_cell, from_dir) && safety.validPath({a}, from, to);
          cache.rotation_known |= bit;
          if (valid) {cache.rotation_free |= bit;}
        }
        if (!(cache.rotation_free & bit)) {return false;}
      } else if (from_dir >= 8 && !safety.validPath({a}, from, to)) {return false;}
      return cached_check(collision[a_cell].translations, to_dir,
          [&] {return safety.validPath({a, b}, to, to);});
    };
  std::unordered_map<size_t, Record> records;
  auto & open = work.open;
  open.clear();
  // Long exact-goal connections bypass the containing goal cell. Seed all
  // possible terminal cells at zero to keep the lattice heuristic admissible.
  {
    const Timer timer{result.reverse_ms};
    track_reverse_parent = false;
    std::fill(reverse_state.begin(), reverse_state.end(), Unvisited);
    reverse_open.clear();
    const double terminal_radius = std::max(connection_radius, o.tolerance) + kEpsilon;
    for_goal_cells(terminal_radius, [&](size_t cell) {
        if (distance(center(cell), goal) <= terminal_radius) {
          lower_bound[cell] = 0.0;
          reverse_state[cell] = Queued;
          reverse_open.push({0.0, 0.0, cell});
        }
      });
  }
  records.emplace(root, Record{0.0, root});
  open.push({escape_start_cell ? 0.0 : heuristic(start_cell), 0.0, root});
  const size_t missing = std::numeric_limits<size_t>::max();
  size_t best = missing, terminal = missing, first_candidate_expansion = 0;
  double best_error = std::numeric_limits<double>::infinity(), terminal_yaw = goal_yaw;
  Point terminal_point = goal;
  while (!open.empty()) {
    check();
    const auto current = open.top(); open.pop();
    if (current.g != records.at(current.state).g) {continue;}
    const size_t cell = current.state == root ? start_cell : current.state / 8;
    const double incoming = current.state == root ? start_yaw : (current.state % 8) * kPi / 4.0;
    const Point a = current.state == root ? start : center(cell);
    ++result.expanded;
    if (distance(a, goal) <= connection_radius + kEpsilon) {
      const double final = o.use_final_approach_orientation ?
        (distance(a, goal) < kEpsilon ? incoming : heading(a, goal)) : goal_yaw;
      if (current.state == root ? valid_from_start({a, goal}, final) :
        safety.validPath({a, goal}, incoming, final))
      {
        terminal = current.state; terminal_yaw = final; break;
      }
    }
    const double error = distance(a, goal);
    if (!(escape_start_cell && current.state == root) &&
      o.tolerance > 0.0 && error <= o.tolerance + kEpsilon && error < best_error &&
      safety.validPath({a}, incoming, o.use_final_approach_orientation ? incoming : goal_yaw))
    {
      if (best == missing) {first_candidate_expansion = result.expanded;}
      best = current.state; best_error = error;
    }
    if (best != missing && result.expanded - first_candidate_expansion >=
      size_t(o.max_on_approach_iterations)) {break;}
    if (result.expanded >= size_t(o.max_iterations)) {
      if (best != missing) {break;}
      throw nav2_core::NoValidPathCouldBeFound("Voronoi search iteration limit reached; candidates=" +
        std::to_string(result.grid_candidates) + " start_connections=" +
        std::to_string(result.start_connections) + " goal_connections=" +
        std::to_string(result.goal_connections) + "; " + candidate_failure);
    }
    if (current.state == root) {
      // Multiple checked entries into the heading lattice; no cell-center snap.
      for (size_t next : start_connections) {
        check();
        const Point b = center(next);
        const double estimate = heuristic(next);
        if (!std::isfinite(estimate)) {continue;}
        for (size_t dir = 0; dir < 8; ++dir) {
          const double outgoing = dir * kPi / 4.0;
          if (!valid_from_start({start, b}, outgoing)) {continue;}
          const size_t state = next * 8 + dir;
          const double candidate = distance(start, b) * (travel[start_cell] + travel[next]) * 0.5 +
            o.turn_penalty * std::abs(std::remainder(outgoing - start_yaw, 2.0 * kPi));
          records.emplace(state, Record{candidate, root});
          open.push({candidate + estimate, candidate, state});
        }
      }
      continue;
    }
    const int x = cell % w, y = cell / w;
    for (size_t dir = 0; dir < 8; ++dir) {
      const int nx = x + kDx[dir], ny = y + kDy[dir];
      if (nx < 0 || ny < 0 || nx >= int(w) || ny >= int(h)) {continue;}
      const size_t next = size_t(ny) * w + nx, state = next * 8 + dir;
      if (!traversable(next)) {continue;}
      if (kDx[dir] && kDy[dir] &&
        (!traversable(size_t(y) * w + nx) || !traversable(size_t(ny) * w + x))) {continue;}
      const double outgoing = dir * kPi / 4.0;
      const double candidate = current.g + distance(a, center(next)) *
        (travel[cell] + travel[next]) * 0.5 +
        o.turn_penalty * std::abs(std::remainder(outgoing - incoming, 2.0 * kPi));
      const auto existing = records.find(state);
      if (existing != records.end() && candidate >= existing->second.g) {continue;}
      if (!edge_valid(cell, next, current.state == root ? 8 : current.state % 8,
          dir, incoming, outgoing)) {continue;}
      records.insert_or_assign(state, Record{candidate, current.state});
      const double estimate = heuristic(next);
      if (std::isfinite(estimate)) {open.push({candidate + estimate, candidate, state});}
    }
  }
  if (terminal == missing && best != missing) {
    terminal = best; terminal_point = best == root ? start : center(best / 8);
    terminal_yaw = o.use_final_approach_orientation ?
      (best == root ? start_yaw : (best % 8) * kPi / 4.0) : goal_yaw;
    result.used_tolerance = true;
  }
  if (terminal == missing) {
    throw nav2_core::NoValidPathCouldBeFound("No footprint-valid Voronoi-guided grid path; candidates=" +
      std::to_string(result.grid_candidates) + " start_connections=" +
      std::to_string(result.start_connections) + " goal_connections=" +
      std::to_string(result.goal_connections) + "; " + candidate_failure);
  }
  std::vector<Point> raw;
  for (size_t state = terminal; ; state = records.at(state).parent) {
    check(); raw.push_back(state == root ? start : center(state / 8));
    if (state == root) {break;}
  }
  std::reverse(raw.begin(), raw.end()); raw.push_back(terminal_point);
  result.strict_ms = elapsedMs(strict_started) - (result.reverse_ms - reverse_before_strict);
  return finish(raw, terminal_yaw);
}
}  // namespace voronoi_global_planner
