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

#include "voronoi_global_planner/path_processor.hpp"

#include <algorithm>
#include <cassert>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <utility>
#include "nav2_core/planner_exceptions.hpp"
#include "nav2_costmap_2d/cost_values.hpp"

namespace voronoi_global_planner
{
namespace
{
constexpr double kPi = 3.14159265358979323846;
constexpr double kEpsilon = 1e-9;
struct ShortcutTimeout {};
double distance(Point a, Point b) {return std::hypot(b.x - a.x, b.y - a.y);}
double heading(Point a, Point b) {return std::atan2(b.y - a.y, b.x - a.x);}
double angleDiff(double a, double b) {return std::remainder(b - a, 2.0 * kPi);}
Point interpolate(Point a, Point b, double t)
{
  return {a.x + t * (b.x - a.x), a.y + t * (b.y - a.y)};
}
double cross(Point o, Point a, Point b)
{
  return (a.x - o.x) * (b.y - o.y) - (a.y - o.y) * (b.x - o.x);
}
std::vector<Point> convexHull(std::vector<Point> points)
{
  std::sort(points.begin(), points.end(), [](Point a, Point b) {
      return a.x < b.x || (a.x == b.x && a.y < b.y);
  });
  points.erase(std::unique(points.begin(), points.end(), [](Point a, Point b) {
      return distance(a, b) < kEpsilon;
  }), points.end());
  if (points.size() < 3) {throw std::invalid_argument("footprint needs three distinct vertices");}
  std::vector<Point> hull(2 * points.size());
  size_t k = 0;
  for (const auto & p : points) {
    while (k >= 2 && cross(hull[k - 2], hull[k - 1], p) <= 0.0) {--k;}
    hull[k++] = p;
  }
  const size_t lower = k + 1;
  for (size_t i = points.size() - 1; i > 0; --i) {
    const auto & p = points[i - 1];
    while (k >= lower && cross(hull[k - 2], hull[k - 1], p) <= 0.0) {--k;}
    hull[k++] = p;
  }
  hull.resize(k - 1);
  if (hull.size() < 3) {throw std::invalid_argument("footprint must have nonzero area");}
  return hull;
}

// Separating-axis test against a cell rectangle. Covers the polygon interior
// as well as its edges, including obstacles entirely enclosed by the footprint.
bool intersectsCell(
  const std::vector<Point> & polygon,
  double cx, double cy, double half_extent)
{
  for (size_t i = 0; i < polygon.size(); ++i) {
    const auto & a = polygon[i];
    const auto & b = polygon[(i + 1) % polygon.size()];
    const double nx = -(b.y - a.y), ny = b.x - a.x;
    double low = std::numeric_limits<double>::infinity();
    double high = -low;
    for (const auto & p : polygon) {
      const double dot = nx * p.x + ny * p.y;
      low = std::min(low, dot);
      high = std::max(high, dot);
    }
    const double c = nx * cx + ny * cy;
    const double r = half_extent * (std::abs(nx) + std::abs(ny));
    if (high < c - r || low > c + r) {return false;}
  }
  return true;  // x/y separation is already excluded by the caller's bounding box.
}

template<typename CheckPose>
bool validSweep(double motion, size_t samples, const CheckPose & check)
{
  // The midpoint footprint expanded by half the travel bounds this interval.
  // For rotation, motion bounds the arc length of the furthest vertex.
  const auto valid_interval = [&](const auto & self, double begin, double end) -> bool {
      const double middle = (begin + end) * 0.5;
      const double margin = (end - begin) * motion * 0.5;
      if (check(middle, margin)) {return true;}
      // Reject intervals we cannot certify, including at the subdivision limit.
      constexpr double min_interval = 1e-5;
      if (margin <= min_interval * 0.5 || !check(middle, 0.0)) {return false;}
      return self(self, begin, middle) && self(self, middle, end);
    };
  for (size_t i = 0; i < samples; ++i) {
    if (!valid_interval(valid_interval, static_cast<double>(i) / samples,
          static_cast<double>(i + 1) / samples))
    {
      return false;
    }
  }
  return true;
}
}  // namespace

void PathProcessingOptions::validate() const
{
  const auto & options = *this;
  const std::vector<double> positive = {options.output_spacing, options.collision_check_step,
    options.max_shortcut_length, options.shortcut_candidate_spacing, options.max_shortcut_time};
  for (double value : positive) {
    if (!std::isfinite(value) || value <= 0.0) {
      throw std::invalid_argument(
        "spacing, steps, shortcut length and time must be positive finite");
    }
  }
  if (!std::isfinite(options.min_clearance) || options.min_clearance < 0.0 ||
    !std::isfinite(options.corner_radius) || options.corner_radius < 0.0 ||
    !std::isfinite(options.cost_travel_multiplier) || options.cost_travel_multiplier < 0.0 ||
    !std::isfinite(options.max_cost_ratio) || options.max_cost_ratio < 1.0 ||
    options.max_center_cost < 0 ||
    options.max_center_cost > nav2_costmap_2d::INSCRIBED_INFLATED_OBSTACLE ||
    options.peak_cost_tolerance < 0 || options.peak_cost_tolerance > 252 ||
    !std::isfinite(options.min_corner_angle) || !std::isfinite(options.max_corner_angle) ||
    options.min_corner_angle <= 0.0 || options.min_corner_angle >= options.max_corner_angle ||
    options.max_corner_angle >= kPi)
  {
    throw std::invalid_argument("invalid straightening cost, clearance or corner parameters");
  }
}

PathProcessor::PathProcessor(
  const nav2_costmap_2d::Costmap2D & map,
  const std::vector<geometry_msgs::msg::Point> & footprint, const PathProcessingOptions & options,
  std::function<bool()> cancel_checker)
: map_(map), options_(options), cancel_checker_(std::move(cancel_checker))
{
  options.validate();
  if (!std::isfinite(map.getResolution()) || map.getResolution() <= 0.0 ||
    map.getSizeInCellsX() == 0 || map.getSizeInCellsY() == 0)
  {
    throw std::invalid_argument("costmap must be nonempty with positive resolution");
  }
  std::vector<Point> vertices;
  for (const auto & p : footprint) {
    if (!std::isfinite(p.x) || !std::isfinite(p.y)) {
      throw std::invalid_argument("footprint coordinates must be finite");
    }
    vertices.push_back({p.x, p.y});
    radius_ = std::max(radius_, std::hypot(p.x, p.y));
  }
  footprint_ = convexHull(vertices);
  step_ = std::min(options.collision_check_step, map.getResolution() * 0.5);
}

void PathProcessor::checkCancel() const
{
  if (cancel_checker_ && cancel_checker_()) {
    throw nav2_core::PlannerCancelled("Voronoi path processing canceled");
  }
}
void PathProcessor::checkDeadline() const
{
  checkCancel();
  if (std::chrono::steady_clock::now() >= deadline_) {throw ShortcutTimeout{};}
}
PathProcessor::PathProcessor(
  const nav2_costmap_2d::Costmap2D & map,
  const std::vector<geometry_msgs::msg::Point> & footprint, const PathProcessingOptions & options,
  std::function<bool()> cancel_checker, const std::vector<unsigned char> & center_costs)
: PathProcessor(map, footprint, options, std::move(cancel_checker))
{
  if (center_costs.size() != size_t(map.getSizeInCellsX()) * map.getSizeInCellsY()) {
    throw std::invalid_argument("Guidance costs do not match costmap dimensions");
  }
  center_costs_ = center_costs.data();
}

PathProcessor::PathProcessor(
  const nav2_costmap_2d::Costmap2D & map,
  const std::vector<geometry_msgs::msg::Point> & footprint, const PathProcessingOptions & options,
  std::function<bool()> cancel_checker, CenterCost center_cost)
: PathProcessor(map, footprint, options, std::move(cancel_checker))
{
  center_cost_ = std::move(center_cost);
}

PathProcessor::PathProcessor(
  const nav2_costmap_2d::Costmap2D & map,
  const std::vector<geometry_msgs::msg::Point> & footprint, const PathProcessingOptions & options,
  std::function<bool()> cancel_checker, CenterCost center_cost,
  GuidanceCache & guidance_cache)
: PathProcessor(map, footprint, options, std::move(cancel_checker), std::move(center_cost))
{
  guidance_cache_ = &guidance_cache;
}

unsigned char PathProcessor::costAt(size_t cell) const
{
  if (!center_cost_) {return center_costs_ ? center_costs_[cell] : map_.getCost(cell);}
  if (guidance_cache_) {
    // Mix the higher bits so adjacent rows can use distinct entries even when
    // the map width is a multiple of the cache size.
    const size_t slot = (cell ^ (cell / guidance_cache_->size())) % guidance_cache_->size();
    auto & entry = (*guidance_cache_)[slot];
    if (entry.cell != cell) {
      entry = {cell, center_cost_(cell)};
    }
    return entry.cost;
  }
  return center_cost_(cell);
}

bool PathProcessor::blocked(unsigned char cost) const
{
  if (cost == nav2_costmap_2d::NO_INFORMATION) {return !options_.allow_unknown;}
  return cost >= nav2_costmap_2d::LETHAL_OBSTACLE;
}

bool PathProcessor::validPose(Point p, double yaw) const
{
  return validPose(p, yaw, 0.0);
}

std::optional<size_t> PathProcessor::cellAt(Point p) const
{
  unsigned int x, y;
  if (!std::isfinite(p.x) || !std::isfinite(p.y) || !map_.worldToMap(p.x, p.y, x, y)) {
    return std::nullopt;
  }
  return map_.getIndex(x, y);
}

bool PathProcessor::touchesCell(Point p, size_t cell) const
{
  const auto width = map_.getSizeInCellsX();
  const auto touches_axis = [](double coordinate, size_t index) {
      const double epsilon = 64.0 * std::numeric_limits<double>::epsilon() *
        std::max(1.0, std::abs(coordinate));
      return coordinate >= index - epsilon && coordinate <= index + 1.0 + epsilon;
    };
  return touches_axis((p.x - map_.getOriginX()) / map_.getResolution(), cell % width) &&
         touches_axis((p.y - map_.getOriginY()) / map_.getResolution(), cell / width);
}

bool PathProcessor::validCenterCost(
  unsigned char cost, size_t cell,
  std::optional<size_t> start_cell) const
{
  if (cost == nav2_costmap_2d::NO_INFORMATION) {return options_.allow_unknown;}
  if (start_cell == cell) {return cost < nav2_costmap_2d::LETHAL_OBSTACLE;}
  return cost <= options_.max_center_cost;
}

bool PathProcessor::validStartPose(Point p, double yaw) const
{
  return validPose(p, yaw, 0.0, cellAt(p));
}

bool PathProcessor::validSweptPose(Point p, double yaw) const
{
  // The nearest sample is at most half a step away in footprint travel.
  return validPose(p, yaw, step_ * 0.5);
}

bool PathProcessor::footprintOverlapsObstacle(Point p, double yaw) const
{
  std::vector<size_t> overlaps;
  validPose(p, yaw, 0.0, {}, &overlaps);
  return !overlaps.empty();
}

bool PathProcessor::validPose(
  Point p, double yaw, double sweep_margin,
  std::optional<size_t> start_cell, std::vector<size_t> * overlaps,
  const std::vector<size_t> * allowed_overlaps) const
{
  assert(!allowed_overlaps || std::is_sorted(allowed_overlaps->begin(), allowed_overlaps->end()));
  checkCancel();
  if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(yaw)) {return false;}
  unsigned int mx, my;
  if (!map_.worldToMap(p.x, p.y, mx, my)) {
    last_failure_ = "center outside map"; return false;
  }
  const auto cell = map_.getIndex(mx, my);
  const auto center_cost = costAt(cell);
  if (!validCenterCost(center_cost, cell, start_cell)) {
    last_failure_ = "center cost " + std::to_string(center_cost); return false;
  }

  const double c = std::cos(yaw), s = std::sin(yaw);
  const double resolution = map_.getResolution();
  const double margin = options_.min_clearance + sweep_margin + 1e-8;
  double xmin = std::numeric_limits<double>::infinity(), ymin = xmin;
  double xmax = -xmin, ymax = -xmin;
  std::vector<Point> polygon;
  polygon.reserve(footprint_.size());
  for (const auto & v : footprint_) {
    Point q{p.x + c * v.x - s * v.y, p.y + s * v.x + c * v.y};
    polygon.push_back(q);
    xmin = std::min(xmin, q.x); xmax = std::max(xmax, q.x);
    ymin = std::min(ymin, q.y); ymax = std::max(ymax, q.y);
  }
  const double ox = map_.getOriginX(), oy = map_.getOriginY();
  if (xmin - margin < ox || ymin - margin < oy ||
    xmax + margin >= ox + map_.getSizeInCellsX() * resolution ||
    ymax + margin >= oy + map_.getSizeInCellsY() * resolution)
  {
    last_failure_ = "footprint/clearance outside map";
    return false;
  }
  const int x0 = static_cast<int>(std::floor((xmin - margin - ox) / resolution));
  const int y0 = static_cast<int>(std::floor((ymin - margin - oy) / resolution));
  const int x1 = static_cast<int>(std::floor((xmax + margin - ox) / resolution));
  const int y1 = static_cast<int>(std::floor((ymax + margin - oy) / resolution));
  for (int y = y0; y <= y1; ++y) {
    for (int x = x0; x <= x1; ++x) {
      if (blocked(map_.getCost(x, y)) && intersectsCell(polygon,
          ox + (x + 0.5) * resolution, oy + (y + 0.5) * resolution,
          resolution * 0.5 + margin))
      {
        const auto obstacle = map_.getIndex(x, y);
        if (allowed_overlaps &&
          std::binary_search(allowed_overlaps->begin(), allowed_overlaps->end(), obstacle))
        {
          continue;
        }
        if (overlaps) {overlaps->push_back(obstacle);}
        last_failure_ = "footprint overlaps blocked cell (" + std::to_string(x) + "," +
          std::to_string(y) + ") cost=" + std::to_string(map_.getCost(x, y)) +
          " at pose (" + std::to_string(p.x) + "," + std::to_string(p.y) +
          ") yaw=" + std::to_string(yaw);
        if (!overlaps) {return false;}
      }
    }
  }
  return !overlaps || overlaps->empty();
}

bool PathProcessor::validFootprintEscape(
  Point start, Point end, double yaw,
  const std::vector<size_t> & initial_overlaps) const
{
  if (!validPose(end, yaw) || !segmentMetrics(start, end).valid) {return false;}
  const double motion = distance(start, end);
  const size_t samples = std::max<size_t>(1, std::ceil(motion / step_));
  // The orientations of both the footprint and each cell are fixed during
  // this straight translation. Their intersection times form an interval,
  // so an initially intersecting cell cannot be reentered after it clears.
  return validSweep(motion, samples, [&](double t, double margin) {
             return validPose(interpolate(start, end, t), yaw, margin, {}, nullptr,
        &initial_overlaps);
    });
}

bool PathProcessor::validRotation(
  Point p, double from, double to, bool refine,
  std::optional<size_t> start_cell) const
{
  const double delta = angleDiff(from, to);
  const double motion = std::abs(delta) * radius_;
  const size_t n = std::max<size_t>(1, std::ceil(motion / step_));
  if (refine) {
    return validSweep(motion, n, [&](double t, double margin) {
               return validPose(p, from + delta * t, margin, start_cell);
      });
  }
  for (size_t i = 0; i <= n; ++i) {
    if (!validPose(p, from + delta * static_cast<double>(i) / n, step_ * 0.5, start_cell)) {
      return false;
    }
  }
  return true;
}
bool PathProcessor::validSegment(
  Point a, Point b, bool refine,
  std::optional<size_t> start_cell, bool check_center_cells) const
{
  const double yaw = heading(a, b);
  const double motion = distance(a, b);
  const size_t n = std::max<size_t>(1, std::ceil(motion / step_));
  if ((refine || check_center_cells) && !segmentMetrics(a, b, start_cell).valid) {
    last_failure_ = "segment crosses a blocked center cell";
    return false;
  }
  if (refine) {
    return validSweep(motion, n, [&](double t, double margin) {
               return validPose(interpolate(a, b, t), yaw, margin, start_cell);
      });
  }
  for (size_t i = 0; i <= n; ++i) {
    if (!validPose(interpolate(a, b, static_cast<double>(i) / n), yaw, step_ * 0.5, start_cell)) {
      return false;
    }
  }
  return true;
}
bool PathProcessor::validPath(
  const std::vector<Point> & path,
  double start_yaw, double final_yaw) const
{
  return validPath(path, start_yaw, final_yaw, {});
}

bool PathProcessor::validCenterPath(const std::vector<Point> & path) const
{
  return !path.empty() && metrics(path).valid;
}

bool PathProcessor::validStartEscape(
  const std::vector<Point> & path,
  double start_yaw, double final_yaw) const
{
  if (path.empty()) {return false;}
  const auto start_cell = cellAt(path.front());
  if (!start_cell || touchesCell(path.back(), *start_cell)) {
    last_failure_ = "path does not leave the start cell";
    return false;
  }
  return validPath(path, start_yaw, final_yaw, start_cell);
}

bool PathProcessor::validPath(
  const std::vector<Point> & path,
  double start_yaw, double final_yaw, std::optional<size_t> start_cell) const
{
  if (path.empty() || !std::isfinite(final_yaw)) {return false;}
  bool refine = !validPose(path.front(), start_yaw, step_ * 0.5, start_cell);
  if (refine && !validPose(path.front(), start_yaw, 0.0, start_cell)) {return false;}
  const bool escaping = start_cell.has_value();
  double previous_yaw = start_yaw;
  for (size_t i = 1; i < path.size(); ++i) {
    if (distance(path[i - 1], path[i]) < kEpsilon) {continue;}
    const double yaw = heading(path[i - 1], path[i]);
    // Check every center cell on an escape path, including later segments
    // that might cross the original cell again between swept samples.
    if (!validRotation(path[i - 1], previous_yaw, yaw, refine, start_cell) ||
      !validSegment(path[i - 1], path[i], refine, start_cell, escaping))
    {
      last_failure_ = "segment " + std::to_string(i) + ": " + last_failure_;
      return false;
    }
    previous_yaw = yaw;
    // Resampled paths may need a few segments to leave the initial margin.
    if (start_cell && !touchesCell(path[i], *start_cell)) {start_cell.reset();}
    refine = refine && !validPose(path[i], yaw, step_ * 0.5, start_cell);
  }
  return validRotation(path.back(), previous_yaw, final_yaw, refine);
}

PathProcessor::Metrics PathProcessor::segmentMetrics(
  Point a, Point b,
  std::optional<size_t> start_cell) const
{
  Metrics result;
  const double length = distance(a, b);
  unsigned int mx, my;
  if (!map_.worldToMap(a.x, a.y, mx, my) || !map_.worldToMap(b.x, b.y, mx, my)) {
    result.valid = false;
    return result;
  }
  const double resolution = map_.getResolution();
  const auto grid = [&](Point p) {
      return Point{(p.x - map_.getOriginX()) / resolution,
      (p.y - map_.getOriginY()) / resolution};
    };
  const Point start = grid(a), end = grid(b);
  // Split at every grid boundary, rather than sampling at distances tied to
  // the input waypoints. Even a very short crossing of a cell contributes to
  // the peak; inserting collinear resampling points preserves the integral.
  std::vector<double> crossings{0.0, 1.0};
  const auto add_crossings = [&](double from, double to) {
      if (from == to) {return;}
      const double low = std::min(from, to), high = std::max(from, to);
      for (double edge = std::floor(low) + 1.0; edge < high; edge += 1.0) {
        checkCancel();
        crossings.push_back((edge - from) / (to - from));
      }
    };
  add_crossings(start.x, end.x);
  add_crossings(start.y, end.y);
  std::sort(crossings.begin(), crossings.end());
  const auto cell_cost = [&](double t) {
      checkCancel();
      const Point p = interpolate(start, end, t);
      const auto bounds = [](double value) {
          const double nearest = std::round(value);
          const double epsilon = 64.0 * std::numeric_limits<double>::epsilon() *
            std::max(1.0, std::abs(value));
          // Include both cells at an edge (all four at a corner). This also
          // makes a waypoint exactly on a grid boundary independent of which
          // side floating-point interpolation happens to round toward.
          if (std::abs(value - nearest) <= epsilon) {
            const int edge = static_cast<int>(nearest);
            return std::pair<int, int>{edge - 1, edge};
          }
          const int cell = static_cast<int>(std::floor(value));
          return std::pair<int, int>{cell, cell};
        };
      const auto xs = bounds(p.x), ys = bounds(p.y);
      int peak = 0;
      for (int y = ys.first; y <= ys.second; ++y) {
        for (int x = xs.first; x <= xs.second; ++x) {
          if (x < 0 || y < 0 || x >= static_cast<int>(map_.getSizeInCellsX()) ||
            y >= static_cast<int>(map_.getSizeInCellsY())) {continue;}
          const auto cell = map_.getIndex(x, y);
          const auto raw_cost = costAt(cell);
          const int cost = raw_cost == nav2_costmap_2d::NO_INFORMATION &&
            options_.allow_unknown ? 252 : raw_cost;
          peak = std::max(peak, cost);
          if (!validCenterCost(raw_cost, cell, start_cell)) {
            result.valid = false;
          }
        }
      }
      result.peak = std::max(result.peak, peak);
      return peak;
    };
  for (size_t i = 0; i < crossings.size(); ++i) {
    cell_cost(crossings[i]);
    if (i == 0 || crossings[i] == crossings[i - 1]) {continue;}
    const double interval = crossings[i] - crossings[i - 1];
    const int cost = cell_cost(0.5 * (crossings[i] + crossings[i - 1]));
    result.cost += length * interval *
      (1.0 + options_.cost_travel_multiplier * cost / 252.0);
  }
  return result;
}
PathProcessor::Metrics PathProcessor::metrics(
  const std::vector<Point> & path, std::optional<size_t> start_cell) const
{
  Metrics result;
  if (path.size() == 1) {return segmentMetrics(path.front(), path.front(), start_cell);}
  for (size_t i = 1; i < path.size(); ++i) {
    const auto m = segmentMetrics(path[i - 1], path[i], start_cell);
    result.cost += m.cost;
    result.peak = std::max(result.peak, m.peak);
    result.valid = result.valid && m.valid;
    if (start_cell && !touchesCell(path[i], *start_cell)) {start_cell.reset();}
  }
  return result;
}
bool PathProcessor::acceptable(const Metrics & candidate, const Metrics & baseline) const
{
  return candidate.valid && candidate.peak <= baseline.peak + options_.peak_cost_tolerance &&
         candidate.cost <= baseline.cost * options_.max_cost_ratio + kEpsilon;
}

std::vector<Point> PathProcessor::simplify(
  const std::vector<Point> & path,
  double start_yaw, double final_yaw, std::optional<size_t> start_cell) const
{
  std::vector<double> prefix_cost(path.size(), 0.0), prefix_length(path.size(), 0.0);
  std::vector<int> peaks(path.size(), 0);
  for (size_t i = 1; i < path.size(); ++i) {
    checkDeadline();
    const auto m = segmentMetrics(path[i - 1], path[i]);
    prefix_cost[i] = prefix_cost[i - 1] + m.cost;
    prefix_length[i] = prefix_length[i - 1] + distance(path[i - 1], path[i]);
    peaks[i] = m.peak;
  }
  std::vector<Point> output{path.front()};
  size_t current = 0;
  double incoming_yaw = start_yaw;
  bool refine = !validPose(path.front(), start_yaw, step_ * 0.5, start_cell) &&
    validPose(path.front(), start_yaw, 0.0, start_cell);
  while (current + 1 < path.size()) {
    checkDeadline();
    size_t farthest = current + 1;
    while (farthest + 1 < path.size() &&
      prefix_length[farthest + 1] - prefix_length[current] <= options_.max_shortcut_length)
    {
      ++farthest;
    }
    size_t chosen = current + 1;
    double last_candidate_length = std::numeric_limits<double>::infinity();
    for (size_t candidate = farthest; candidate > current + 1; --candidate) {
      checkDeadline();
      if (last_candidate_length - prefix_length[candidate] < options_.shortcut_candidate_spacing) {
        continue;
      }
      last_candidate_length = prefix_length[candidate];
      Metrics baseline;
      baseline.cost = prefix_cost[candidate] - prefix_cost[current];
      baseline.peak = *std::max_element(peaks.begin() + current + 1, peaks.begin() + candidate + 1);
      if (!acceptable(segmentMetrics(path[current], path[candidate], start_cell), baseline)) {
        continue;
      }
      const double yaw = heading(path[current], path[candidate]);
      const double outgoing = candidate + 1 < path.size() ?
        heading(path[candidate], path[candidate + 1]) : final_yaw;
      const auto candidate_start_cell = start_cell && touchesCell(path[candidate], *start_cell) ?
        start_cell : std::nullopt;
      if (validSegment(path[current], path[candidate], refine, start_cell) &&
        validRotation(path[current], incoming_yaw, yaw, refine, start_cell) &&
        validRotation(path[candidate], yaw, outgoing, false, candidate_start_cell))
      {
        chosen = candidate;
        break;
      }
    }
    incoming_yaw = heading(path[current], path[chosen]);
    output.push_back(path[chosen]);
    current = chosen;
    if (start_cell && !touchesCell(path[current], *start_cell)) {start_cell.reset();}
    refine = refine && !validPose(path[current], incoming_yaw, step_ * 0.5, start_cell);
  }
  return output;
}

std::vector<Point> PathProcessor::roundCorners(
  const std::vector<Point> & path,
  size_t & rounded) const
{
  if (path.size() < 3 || options_.corner_radius == 0.0) {return path;}
  std::vector<Point> output{path.front()};
  for (size_t i = 1; i + 1 < path.size(); ++i) {
    checkDeadline();
    const Point a = output.back(), b = path[i], c = path[i + 1];
    const double in = heading(a, b), out = heading(b, c);
    const double delta = angleDiff(in, out), turn = std::abs(delta);
    if (turn < options_.min_corner_angle || turn > options_.max_corner_angle) {
      output.push_back(b);
      continue;
    }
    const double trim = std::min({options_.corner_radius * std::tan(turn * 0.5),
          0.35 * distance(a, b), 0.35 * distance(b, c)});
    const double radius = trim / std::tan(turn * 0.5);
    const double sign = delta > 0.0 ? 1.0 : -1.0;
    const Point entry{b.x - trim * std::cos(in), b.y - trim * std::sin(in)};
    const Point center{entry.x - sign * radius * std::sin(in),
      entry.y + sign * radius * std::cos(in)};
    const double initial_angle = in - sign * kPi * 0.5;
    const size_t n = std::max<size_t>(2, std::ceil(radius * turn / step_));
    std::vector<Point> arc;
    for (size_t j = 0; j <= n; ++j) {
      const double angle = initial_angle + delta * static_cast<double>(j) / n;
      arc.push_back({center.x + radius * std::cos(angle), center.y + radius * std::sin(angle)});
    }
    std::vector<Point> local{a};
    local.insert(local.end(), arc.begin(), arc.end());
    local.push_back(c);
    if (acceptable(metrics(local), metrics({a, b, c})) && validPath(local, in, out)) {
      output.insert(output.end(), arc.begin(), arc.end());
      ++rounded;
    } else {
      output.push_back(b);  // Full final validation checks any retained in-place turn.
    }
  }
  output.push_back(path.back());
  return output;
}

std::vector<Point> PathProcessor::resample(const std::vector<Point> & points) const
{
  if (points.empty()) {return {};}
  std::vector<Point> output{points.front()};
  for (size_t i = 1; i < points.size(); ++i) {
    checkCancel();
    const double length = distance(points[i - 1], points[i]);
    if (length < kEpsilon) {continue;}
    const size_t n = std::max<size_t>(1, std::ceil(length / options_.output_spacing));
    for (size_t j = 1; j <= n; ++j) {
      output.push_back(j == n ? points[i] :
        interpolate(points[i - 1], points[i], static_cast<double>(j) / n));
    }
  }
  return output;
}

PathProcessingResult PathProcessor::process(
  const std::vector<Point> & input, double start_yaw,
  double final_yaw, bool escape_start_cell)
{
  checkCancel();
  std::vector<Point> raw;
  for (const auto & p : input) {
    if (!std::isfinite(p.x) || !std::isfinite(p.y)) {
      throw nav2_core::NoValidPathCouldBeFound("Input path contains nonfinite coordinates");
    }
    if (raw.empty() || distance(raw.back(), p) >= kEpsilon) {raw.push_back(p);}
  }
  if (raw.empty()) {throw nav2_core::NoValidPathCouldBeFound("Input path is empty");}
  const auto start_cell = escape_start_cell ? cellAt(raw.front()) : std::nullopt;
  const auto valid_output = [&](const std::vector<Point> & points) {
      return escape_start_cell ? validStartEscape(points, start_yaw, final_yaw) :
             validPath(points, start_yaw, final_yaw);
    };
  PathProcessingResult result;
  deadline_ = std::chrono::steady_clock::now() +
    std::chrono::duration_cast<std::chrono::steady_clock::duration>(
    std::chrono::duration<double>(options_.max_shortcut_time));
  std::vector<Point> straight = raw;
  std::vector<Point> rounded;
  try {
    straight = simplify(raw, start_yaw, final_yaw, start_cell);
    result.straight_waypoints = straight.size();
    rounded = roundCorners(straight, result.rounded_corners);
  } catch (const ShortcutTimeout &) {
    result.shortcut_timed_out = true;
    result.rounded_corners = 0;
    rounded = straight;
  }
  if (result.straight_waypoints == 0) {result.straight_waypoints = straight.size();}
  result.points = resample(rounded);
  const auto baseline_cost = metrics(raw, start_cell);
  // Mandatory validation is never skipped when the shortcut time budget expires.
  if (acceptable(metrics(result.points, start_cell), baseline_cost) &&
    valid_output(result.points)) {return result;}
  result.rounded_corners = 0;
  result.points = resample(straight);
  if (acceptable(metrics(result.points, start_cell), baseline_cost) &&
    valid_output(result.points)) {return result;}
  result.used_fallback = true;
  result.points = resample(raw);
  if (!valid_output(result.points)) {
    throw nav2_core::NoValidPathCouldBeFound(
            "Neither straightened nor input path passes swept-footprint validation: " +
            last_failure_);
  }
  return result;
}
}  // namespace voronoi_global_planner
