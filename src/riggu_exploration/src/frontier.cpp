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

#include "riggu_exploration/frontier.hpp"

#include <algorithm>
#include <cmath>
#include <functional>
#include <limits>
#include <queue>
#include <utility>
#include <vector>

namespace riggu_exploration
{

namespace
{

constexpr double kInf = std::numeric_limits<double>::infinity();
constexpr int kDi[8] = {1, -1, 0, 0, 1, 1, -1, -1};
constexpr int kDj[8] = {0, 0, 1, -1, 1, -1, 1, -1};

bool point_in_polygon(const std::vector<Point> & poly, const Point & p)
{
  bool inside = false;
  for (size_t a = 0, b = poly.size() - 1; a < poly.size(); b = a++) {
    const Point & u = poly[a];
    const Point & v = poly[b];
    if ((u.y > p.y) != (v.y > p.y) &&
      p.x < (v.x - u.x) * (p.y - u.y) / (v.y - u.y) + u.x)
    {
      inside = !inside;
    }
  }
  return inside;
}

}  // namespace

bool Bounds::contains(const Point & p) const
{
  if (center && max_radius > 0.0 &&
    std::hypot(p.x - center->x, p.y - center->y) > max_radius)
  {
    return false;
  }
  return polygon.size() < 3 || point_in_polygon(polygon, p);
}

bool Blacklist::contains(const Point & p) const
{
  return std::any_of(
    points.begin(), points.end(), [&](const Point & b) {
      return std::hypot(p.x - b.x, p.y - b.y) <= radius;
    });
}

std::vector<double> wavefront(
  const CostGrid & costmap, const Point & robot, uint8_t max_cost, double escape_distance)
{
  const int n = costmap.width * costmap.height;
  std::vector<double> dist(static_cast<size_t>(std::max(n, 0)), kInf);
  int si = 0;
  int sj = 0;
  if (n <= 0 || static_cast<int>(costmap.data.size()) != n || !costmap.cell(robot, si, sj)) {
    return dist;
  }
  using Item = std::pair<double, int>;
  std::priority_queue<Item, std::vector<Item>, std::greater<Item>> open;
  const int start = costmap.index(si, sj);
  dist[start] = 0.0;
  open.emplace(0.0, start);
  while (!open.empty()) {
    const auto [d, idx] = open.top();
    open.pop();
    if (d > dist[idx]) {
      continue;
    }
    const int i = idx % costmap.width;
    const int j = idx / costmap.width;
    // escaping: the robot (or this path so far) sits in an inscribed/inflated-blocked cell
    const bool escaping = costmap.data[idx] >= max_cost;
    for (int k = 0; k < 8; ++k) {
      const int ni = i + kDi[k];
      const int nj = j + kDj[k];
      if (!costmap.inside(ni, nj)) {
        continue;
      }
      const int nidx = costmap.index(ni, nj);
      const uint8_t cost = costmap.data[nidx];
      if (cost >= kLethal || (cost >= max_cost && !escaping)) {
        continue;
      }
      const double step = (k < 4 ? 1.0 : M_SQRT2) * costmap.resolution;
      if (cost >= max_cost && d + step > escape_distance) {
        continue;  // escaping, but not along the whole inflated band
      }
      if (d + step < dist[nidx]) {
        dist[nidx] = d + step;
        open.emplace(dist[nidx], nidx);
      }
    }
  }
  return dist;
}

std::vector<Frontier> find_frontiers(
  const OccupancyGrid & map, const SearchParams & params, const Bounds & bounds,
  const Blacklist & blacklist)
{
  std::vector<Frontier> out;
  const int n = map.width * map.height;
  if (n <= 0 || static_cast<int>(map.data.size()) != n) {
    return out;
  }
  auto free = [&](int idx) {
      return map.data[idx] >= 0 && map.data[idx] < params.occupied_threshold;
    };
  std::vector<char> is_frontier(static_cast<size_t>(n), 0);
  for (int j = 0; j < map.height; ++j) {
    for (int i = 0; i < map.width; ++i) {
      const int idx = map.index(i, j);
      if (!free(idx)) {
        continue;
      }
      bool borders_unknown = false;
      for (int k = 0; k < 4 && !borders_unknown; ++k) {
        const int ni = i + kDi[k];
        const int nj = j + kDj[k];
        borders_unknown = map.inside(ni, nj) && map.data[map.index(ni, nj)] < 0;
      }
      if (!borders_unknown) {
        continue;
      }
      const Point c = map.center(i, j);
      if (bounds.contains(c) && !blacklist.contains(c)) {
        is_frontier[idx] = 1;
      }
    }
  }

  std::vector<char> seen(static_cast<size_t>(n), 0);
  std::vector<int> stack;
  for (int idx0 = 0; idx0 < n; ++idx0) {
    if (!is_frontier[idx0] || seen[idx0]) {
      continue;
    }
    Frontier f;
    seen[idx0] = 1;
    stack.assign(1, idx0);
    while (!stack.empty()) {
      const int idx = stack.back();
      stack.pop_back();
      const int i = idx % map.width;
      const int j = idx / map.width;
      f.cells.push_back(map.center(i, j));
      for (int k = 0; k < 8; ++k) {
        const int ni = i + kDi[k];
        const int nj = j + kDj[k];
        if (!map.inside(ni, nj)) {
          continue;
        }
        const int nidx = map.index(ni, nj);
        if (is_frontier[nidx] && !seen[nidx]) {
          seen[nidx] = 1;
          stack.push_back(nidx);
        }
      }
    }
    f.size = static_cast<double>(f.cells.size()) * map.resolution;
    if (f.size + 1e-9 < params.min_frontier_size) {
      continue;
    }
    for (const Point & c : f.cells) {
      f.centroid.x += c.x;
      f.centroid.y += c.y;
    }
    f.centroid.x /= static_cast<double>(f.cells.size());
    f.centroid.y /= static_cast<double>(f.cells.size());
    out.push_back(std::move(f));
  }
  return out;
}

void score_frontiers(
  std::vector<Frontier> & frontiers, const CostGrid & costmap,
  const std::vector<double> & distances, const SearchParams & params, const Bounds & bounds,
  const Blacklist & blacklist)
{
  const int r = costmap.resolution > 0.0 ?
    static_cast<int>(std::ceil(params.goal_search_radius / costmap.resolution)) : 0;
  const bool valid = static_cast<int>(distances.size()) == costmap.width * costmap.height;
  for (Frontier & f : frontiers) {
    f.reachable = false;
    f.distance = kInf;
    f.score = kInf;
    if (!valid) {
      continue;
    }
    for (const Point & c : f.cells) {
      int ci = 0;
      int cj = 0;
      if (!costmap.cell(c, ci, cj)) {
        continue;
      }
      for (int dj = -r; dj <= r; ++dj) {
        for (int di = -r; di <= r; ++di) {
          if (di * di + dj * dj > r * r || !costmap.inside(ci + di, cj + dj)) {
            continue;
          }
          const int idx = costmap.index(ci + di, cj + dj);
          const double d = distances[idx];
          if (d < f.distance && costmap.data[idx] < params.max_cost) {
            const Point g = costmap.center(ci + di, cj + dj);
            if (!bounds.contains(g) || blacklist.contains(g)) {
              continue;
            }
            f.distance = d;
            f.goal = g;
          }
        }
      }
    }
    if (std::isfinite(f.distance)) {
      f.reachable = true;
      f.score = f.distance - params.size_weight * f.size;
    }
  }
  std::stable_sort(
    frontiers.begin(), frontiers.end(), [](const Frontier & a, const Frontier & b) {
      if (a.reachable != b.reachable) {
        return a.reachable;
      }
      return a.score < b.score;
    });
}

HoldToggle::HoldToggle(std::vector<int> buttons, double hold)
: buttons_(std::move(buttons)), hold_(hold)
{
}

bool HoldToggle::update(const std::vector<int> & pressed, double now)
{
  const bool held = configured() && std::all_of(
    buttons_.begin(), buttons_.end(), [&](int b) {
      return b >= 0 && b < static_cast<int>(pressed.size()) && pressed[b] != 0;
    });
  if (!held) {
    since_.reset();
    fired_ = false;
    return false;
  }
  if (!since_) {
    since_ = now;
  }
  if (!fired_ && now - *since_ >= hold_) {
    fired_ = true;
    return true;
  }
  return false;
}

}  // namespace riggu_exploration
