// Copyright 2026 Tarun Tom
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

#ifndef RIGGU_EXPLORATION__FRONTIER_HPP_
#define RIGGU_EXPLORATION__FRONTIER_HPP_

// Frontier search without ROS: occupancy grid -> frontier clusters, a wavefront over the
// costmap -> reachability and travel distance, then a score per frontier.

#include <cmath>
#include <cstdint>
#include <limits>
#include <optional>
#include <vector>

namespace riggu_exploration
{

struct Point
{
  double x{0.0};
  double y{0.0};
};

// Row-major grid in the map frame: cell (i, j) covers
// [origin + i * res, origin + (i + 1) * res) on x, likewise on y (j = row).
template<typename T>
struct Grid
{
  int width{0};
  int height{0};
  double resolution{0.05};
  Point origin;
  std::vector<T> data;

  bool inside(int i, int j) const {return i >= 0 && j >= 0 && i < width && j < height;}
  int index(int i, int j) const {return j * width + i;}
  Point center(int i, int j) const
  {
    return {origin.x + (i + 0.5) * resolution, origin.y + (j + 0.5) * resolution};
  }
  // Cell of a world point; false if outside the grid.
  bool cell(const Point & p, int & i, int & j) const
  {
    if (resolution <= 0.0) {
      return false;
    }
    i = static_cast<int>(std::floor((p.x - origin.x) / resolution));
    j = static_cast<int>(std::floor((p.y - origin.y) / resolution));
    return inside(i, j);
  }
};

// nav_msgs/OccupancyGrid values: -1 unknown, 0..100 occupancy.
using OccupancyGrid = Grid<int8_t>;
// nav2 costmap_raw values: 0 free .. 252 inflated, 253 inscribed, 254 lethal, 255 unknown.
using CostGrid = Grid<uint8_t>;

constexpr uint8_t kInscribed = 253;
constexpr uint8_t kLethal = 254;
constexpr uint8_t kNoInformation = 255;

// Optional exploration bounds, map frame. A point is inside if it is inside every bound
// that is set.
struct Bounds
{
  std::optional<Point> center;   // with max_radius > 0: a circle
  double max_radius{0.0};
  std::vector<Point> polygon;    // >= 3 vertices: a polygon

  bool contains(const Point & p) const;
};

// Circle of goals to avoid (failed goals, goals reached with the frontier still there).
struct Blacklist
{
  std::vector<Point> points;
  double radius{0.5};

  void add(const Point & p) {points.push_back(p);}
  bool contains(const Point & p) const;
};

struct SearchParams
{
  int occupied_threshold{65};  // map cells >= this are occupied; 0 .. threshold free
  double min_frontier_size{0.3};  // m: clusters shorter than this are dropped
  uint8_t max_cost{kInscribed};   // costmap cells >= this block the wavefront
  double size_weight{0.5};        // score = distance - size_weight * size
  double goal_search_radius{0.3};  // m: reachable cells this close to a frontier count
  double escape_distance{0.5};     // m: how far the wavefront may run through cells
                                   // >= max_cost when the robot starts in one
};

struct Frontier
{
  std::vector<Point> cells;     // frontier cell centres
  Point centroid;
  double size{0.0};             // m (cell count * resolution)
  bool reachable{false};
  Point goal;                   // reachable cell nearest the robot
  double distance{std::numeric_limits<double>::infinity()};  // wavefront travel, m
  double score{std::numeric_limits<double>::infinity()};
};

// Travel distance (m) from the robot to every costmap cell, +inf where unreachable.
// Cells at or above max_cost (or unknown) are not entered, except to escape when the
// robot itself starts inside them (inflated cell): then non-lethal cells are allowed
// along paths of cells >= max_cost up to escape_distance long.
std::vector<double> wavefront(
  const CostGrid & costmap, const Point & robot, uint8_t max_cost, double escape_distance = 0.5);

// Free map cells with an unknown 4-neighbour, clustered 8-connected, filtered by size,
// bounds and blacklist (cells inside a bound-out or blacklisted area are dropped first).
std::vector<Frontier> find_frontiers(
  const OccupancyGrid & map, const SearchParams & params, const Bounds & bounds,
  const Blacklist & blacklist);

// Fills reachable/goal/distance/score of every frontier from a wavefront over costmap and
// sorts them, best (lowest score) first; unreachable ones last. Goal cells must be below
// max_cost, inside the bounds and outside the blacklist.
void score_frontiers(
  std::vector<Frontier> & frontiers, const CostGrid & costmap,
  const std::vector<double> & distances, const SearchParams & params, const Bounds & bounds,
  const Blacklist & blacklist);

// Held-button toggle: fires once when every button in `buttons` has been held for `hold`
// seconds; releasing any of them re-arms it.
class HoldToggle
{
public:
  HoldToggle(std::vector<int> buttons, double hold);
  // Returns true on the update that completes a hold.
  bool update(const std::vector<int> & pressed, double now);
  bool configured() const {return !buttons_.empty();}

private:
  std::vector<int> buttons_;
  double hold_;
  std::optional<double> since_;
  bool fired_{false};
};

}  // namespace riggu_exploration

#endif  // RIGGU_EXPLORATION__FRONTIER_HPP_
