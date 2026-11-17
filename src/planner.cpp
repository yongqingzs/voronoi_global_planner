// Copyright 2026 Jazzy. Licensed under the Apache License, Version 2.0.
#include "voronoi_global_planner/planner.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <limits>
#include <queue>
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
constexpr std::array<int, 8> kDx{{1, 1, 0, -1, -1, -1, 0, 1}};
constexpr std::array<int, 8> kDy{{0, 1, 1, 1, 0, -1, -1, -1}};
double distance(Point a, Point b) {return std::hypot(a.x - b.x, a.y - b.y);}
double heading(Point a, Point b) {return std::atan2(b.y - a.y, b.x - a.x);}
struct Record {double g; size_t parent;};
struct Entry
{
  double f, g;
  size_t state;
  bool operator<(const Entry & b) const
  {
    if (f != b.f) {return f > b.f;}
    if (g != b.g) {return g < b.g;}
    return state > b.state;
  }
};
}  // namespace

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
  result.field_rebuilt = field_.update(map, o.allow_unknown, check);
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
  PathProcessor safety(map, footprint, safety_options, guarded_cancel);
  if (!safety.validPose(start, start_yaw)) {
    throw nav2_core::StartOccupied("Voronoi start footprint is in collision");
  }
  const bool goal_valid = safety.validPose(goal, goal_yaw);
  if (!goal_valid && o.tolerance == 0.0 && !o.use_final_approach_orientation) {
    throw nav2_core::GoalOccupied("Voronoi goal footprint is in collision");
  }
  if (distance(start, goal) < kEpsilon && safety.validPath({start}, start_yaw,
      o.use_final_approach_orientation ? start_yaw : goal_yaw))
  {
    result.points = {start}; result.final_yaw = o.use_final_approach_orientation ? start_yaw : goal_yaw;
    result.raw_points = 1; check(); return result;
  }

  const auto w = map.getSizeInCellsX(), h = map.getSizeInCellsY();
  const size_t count = size_t(w) * h, root = count * 8;
  const size_t start_cell = size_t(sy) * w + sx, goal_cell = size_t(gy) * w + gx;
  const auto center = [&](size_t cell) {
      Point p;
      map.mapToWorld(cell % w, cell / w, p.x, p.y); return p;
    };
  const auto traversable = [&](size_t cell) {
      const auto cost = map.getCharMap()[cell];
      return cost == nav2_costmap_2d::NO_INFORMATION ? o.allow_unknown :
             cost <= safety_options.max_center_cost;
    };

  // A smooth medial-axis potential, with bounded influence in open areas.
  // Store the same field as costs for postprocessing so shortcuts retain the
  // corridor preference even on maps without an InflationLayer.
  nav2_costmap_2d::Costmap2D guidance(map);
  const double total_weight = o.cost_travel_multiplier + o.voronoi_weight + o.clearance_weight;
  std::vector<double> travel(count, 1.0);
  for (size_t i = 0; i < count; ++i) {
    if ((i & 1023u) == 0) {check();}
    const auto cost = map.getCharMap()[i];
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
      guidance.getCharMap()[i] = static_cast<unsigned char>(std::clamp(
          std::lround(252.0 * penalty / total_weight), 0l, long(safety_options.max_center_cost)));
    }
  }
  double radius = 0.0;
  for (const auto & p : footprint) {radius = std::max(radius, std::hypot(p.x, p.y));}
  const double margin = safety_options.min_clearance +
    std::min(safety_options.collision_check_step, map.getResolution() * 0.5) * 0.5 + 1e-8;
  // Lazy reverse Dijkstra gives a cost/obstacle-aware lower bound. Ignoring
  // footprint orientation and turn penalties keeps it admissible. Once the
  // start is settled, most useful forward successors already have exact bounds.
  std::vector<double> lower_bound(count, std::numeric_limits<double>::infinity());
  std::vector<int> reverse_parent(count, -1);
  std::vector<unsigned char> settled(count, 0);
  std::priority_queue<Entry> reverse_open;
  for (size_t cell = 0; cell < count; ++cell) {
    if ((cell & 4095u) == 0) {check();}
    if (traversable(cell) && (cell == goal_cell ||
      (o.tolerance > 0.0 && distance(center(cell), goal) <= o.tolerance + kEpsilon)))
    {
      lower_bound[cell] = 0.0; reverse_parent[cell] = static_cast<int>(cell);
      reverse_open.push({0.0, 0.0, cell});
    }
  }
  const auto heuristic = [&](size_t requested) {
      while (!settled[requested] && !reverse_open.empty()) {
        if ((result.distance_expanded & 255u) == 0) {check();}
        const auto current = reverse_open.top(); reverse_open.pop();
        const size_t cell = current.state;
        if (settled[cell] || current.g != lower_bound[cell]) {continue;}
        settled[cell] = 1; ++result.distance_expanded;
        const int x = cell % w, y = cell / w;
        for (size_t dir = 0; dir < 8; ++dir) {
          const int nx = x + kDx[dir], ny = y + kDy[dir];
          if (nx < 0 || ny < 0 || nx >= int(w) || ny >= int(h)) {continue;}
          const size_t next = size_t(ny) * w + nx;
          if (settled[next] || !traversable(next)) {continue;}
          if (kDx[dir] && kDy[dir] &&
            (!traversable(size_t(y) * w + nx) || !traversable(size_t(ny) * w + x))) {continue;}
          const double step = map.getResolution() * (kDx[dir] && kDy[dir] ? std::sqrt(2.0) : 1.0);
          const double candidate = current.g + step * (travel[cell] + travel[next]) * 0.5;
          if (candidate < lower_bound[next]) {
            lower_bound[next] = candidate; reverse_parent[next] = static_cast<int>(cell);
            reverse_open.push({candidate, candidate, next});
          }
        }
      }
      return lower_bound[requested];
    };
  if (!std::isfinite(heuristic(start_cell))) {
    throw nav2_core::NoValidPathCouldBeFound("Start and goal are in disconnected grid regions");
  }
  const auto finish = [&](const std::vector<Point> & raw, double terminal_yaw) {
      Result output = result;
      output.raw_points = raw.size();
      auto post_options = safety_options;
      post_options.cost_travel_multiplier = total_weight;
      PathProcessor post(guidance, footprint, post_options, guarded_cancel);
      const auto processed = post.process(raw, start_yaw, terminal_yaw);
      output.points = processed.points;
      output.rounded_corners = processed.rounded_corners;
      output.used_fallback = processed.used_fallback;
      output.final_yaw = terminal_yaw;
      if (o.use_final_approach_orientation && output.points.size() > 1) {
        output.final_yaw = heading(output.points[output.points.size() - 2], output.points.back());
      }
      if (!safety.validPath(output.points, start_yaw, output.final_yaw)) {
        throw nav2_core::NoValidPathCouldBeFound("Final Voronoi path failed swept-footprint validation");
      }
      check(); return output;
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
      for (size_t cell : nearby_cells(start, sx, sy)) {
        check();
        const Point p = center(cell);
        const double yaw = distance(start, p) < kEpsilon ? start_yaw : heading(start, p);
        if (safety.validPath({start, p}, start_yaw, yaw)) {start_connections.push_back(cell);}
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
    std::vector<Point> candidate{start};
    size_t cell = start_cell;
    while (true) {
      check(); candidate.push_back(center(cell));
      if (reverse_parent[cell] == static_cast<int>(cell)) {break;}
      cell = static_cast<size_t>(reverse_parent[cell]);
    }
    // Reverse seeds include tolerance cells. Always try connecting to the exact
    // goal first; heading-aware search decides tolerated endpoints if this fails.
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
      check();  // Strict heading-aware search remains available below.
    }
    connect_endpoints();
    // Seed a second reverse search with approach-compatible goal connections.
    // This can select a different corridor when the cheapest position-only
    // route arrives at the goal from an orientation that cannot turn in place.
    // A length-focused search supplies an alternative to the original soft-cost
    // optimum. This only changes candidate generation; original cost metrics
    // and swept-footprint validation still decide whether it can be returned.
    for (double guidance_scale : {0.25, 0.5, 0.0, 1.0}) {
      std::vector<double> costs(count, std::numeric_limits<double>::infinity());
      std::vector<int> parent(count, -1);
      std::vector<unsigned char> closed(count, 0), starts(count, 0);
      std::priority_queue<Entry> queue;
      for (size_t cell : start_connections) {starts[cell] = 1;}
      for (size_t cell : goal_connections) {
        costs[cell] = distance(center(cell), goal); parent[cell] = static_cast<int>(cell);
        queue.push({costs[cell], costs[cell], cell});
      }
      std::vector<Point> attempted_starts;
      while (!start_connections.empty() && !queue.empty() && attempted_starts.size() < 4) {
        check();
        const auto current = queue.top(); queue.pop();
        const size_t cell = current.state;
        if (closed[cell] || current.g != costs[cell]) {continue;}
        closed[cell] = 1; ++result.distance_expanded;
        const Point p = center(cell);
        const bool distinct = std::all_of(attempted_starts.begin(), attempted_starts.end(),
          [&](Point previous) {return distance(previous, p) >= 2.0 * map.getResolution();});
        if (starts[cell] && distinct) {
          attempted_starts.push_back(p);
          std::vector<Point> alternative{start};
          for (size_t next = cell; ; next = static_cast<size_t>(parent[next])) {
            check(); alternative.push_back(center(next));
            if (parent[next] == static_cast<int>(next)) {break;}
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
          try {
            ++result.grid_candidates;
            auto output = finish(alternative, final);
            output.used_grid_candidate = true;
            return output;
          } catch (const nav2_core::NoValidPathCouldBeFound & e) {
            candidate_failure = e.what(); check();
          }
        }
        const int x = cell % w, y = cell / w;
        for (size_t dir = 0; dir < 8; ++dir) {
          const int nx = x + kDx[dir], ny = y + kDy[dir];
          if (nx < 0 || ny < 0 || nx >= int(w) || ny >= int(h)) {continue;}
          const size_t next = size_t(ny) * w + nx;
          if (closed[next] || !traversable(next)) {continue;}
          if (kDx[dir] && kDy[dir] &&
            (!traversable(size_t(y) * w + nx) || !traversable(size_t(ny) * w + x))) {continue;}
          const double candidate_cost = current.g + distance(p, center(next)) *
            (1.0 + guidance_scale * ((travel[cell] + travel[next]) * 0.5 - 1.0));
          if (candidate_cost < costs[next]) {
            costs[next] = candidate_cost; parent[next] = static_cast<int>(cell);
            queue.push({candidate_cost, candidate_cost, next});
          }
        }
      }
    }
  } else {
    connect_endpoints();
  }
  // Each directed translation and heading pair is checked at most once per
  // snapshot. This is particularly important for long polygons in tight turns.
  std::vector<int8_t> pose_cache(count * 8, -1), translation_cache(count * 8, -1);
  std::vector<uint64_t> rotation_known(count, 0), rotation_free(count, 0);
  const auto pose_valid = [&](size_t cell, size_t dir) {
      auto & cached = pose_cache[cell * 8 + dir];
      if (cached < 0) {cached = safety.validPose(center(cell), dir * kPi / 4.0) ? 1 : 0;}
      return cached != 0;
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
      if (!pose_valid(a_cell, to_dir) || !pose_valid(b_cell, to_dir)) {return false;}
      if (from_dir < 8) {
        const uint64_t bit = uint64_t{1} << (from_dir * 8 + to_dir);
        if (!(rotation_known[a_cell] & bit)) {
          const uint64_t reverse_bit = uint64_t{1} << (to_dir * 8 + from_dir);
          const bool valid = pose_valid(a_cell, from_dir) && safety.validPath({a}, from, to);
          rotation_known[a_cell] |= bit | reverse_bit;
          if (valid) {rotation_free[a_cell] |= bit | reverse_bit;}
        }
        if (!(rotation_free[a_cell] & bit)) {return false;}
      } else if (!safety.validPath({a}, from, to)) {return false;}
      auto & cached = translation_cache[a_cell * 8 + to_dir];
      if (cached < 0) {cached = safety.validPath({a, b}, to, to) ? 1 : 0;}
      return cached != 0;
    };
  std::unordered_map<size_t, Record> records;
  std::priority_queue<Entry> open;
  // Long exact-goal connections bypass the old containing goal cell. Seed all
  // possible terminal cells at zero to keep the lattice heuristic admissible.
  std::fill(lower_bound.begin(), lower_bound.end(), std::numeric_limits<double>::infinity());
  std::fill(settled.begin(), settled.end(), 0);
  reverse_open = {};
  for (size_t cell = 0; cell < count; ++cell) {
    if ((cell & 4095u) == 0) {check();}
    if (traversable(cell) && distance(center(cell), goal) <=
      std::max(connection_radius, o.tolerance) + kEpsilon)
    {
      lower_bound[cell] = 0.0;
      reverse_open.push({0.0, 0.0, cell});
    }
  }
  records.emplace(root, Record{0.0, root});
  open.push({heuristic(start_cell), 0.0, root});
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
      if (safety.validPath({a, goal}, incoming, final)) {
        terminal = current.state; terminal_yaw = final; break;
      }
    }
    const double error = distance(a, goal);
    if (o.tolerance > 0.0 && error <= o.tolerance + kEpsilon && error < best_error &&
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
          if (!safety.validPath({start, b}, start_yaw, outgoing)) {continue;}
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
  return finish(raw, terminal_yaw);
}
}  // namespace voronoi_global_planner
