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

#include <gtest/gtest.h>

#include <cmath>
#include <vector>

#include "riggu_exploration/frontier.hpp"

using riggu_exploration::Blacklist;
using riggu_exploration::Bounds;
using riggu_exploration::CostGrid;
using riggu_exploration::Frontier;
using riggu_exploration::HoldToggle;
using riggu_exploration::OccupancyGrid;
using riggu_exploration::Point;
using riggu_exploration::SearchParams;

namespace
{

constexpr double kRes = 0.05;

OccupancyGrid map_grid(int w, int h, int8_t fill)
{
  OccupancyGrid g;
  g.width = w;
  g.height = h;
  g.resolution = kRes;
  g.data.assign(static_cast<size_t>(w * h), fill);
  return g;
}

CostGrid cost_grid(int w, int h, uint8_t fill)
{
  CostGrid g;
  g.width = w;
  g.height = h;
  g.resolution = kRes;
  g.data.assign(static_cast<size_t>(w * h), fill);
  return g;
}

template<typename T>
void set_rect(riggu_exploration::Grid<T> & g, int i0, int j0, int i1, int j1, T v)
{
  for (int j = j0; j <= j1; ++j) {
    for (int i = i0; i <= i1; ++i) {
      g.data[g.index(i, j)] = v;
    }
  }
}

// 40 x 20 map: x < 20 free, the rest unknown -> one frontier on column 19 (1 m long).
OccupancyGrid half_known()
{
  auto map = map_grid(40, 20, -1);
  set_rect<int8_t>(map, 0, 0, 19, 19, 0);
  return map;
}

}  // namespace

TEST(Frontier, FreeNextToUnknownIsOneCluster)
{
  auto frontiers = riggu_exploration::find_frontiers(half_known(), {}, {}, {});
  ASSERT_EQ(frontiers.size(), 1u);
  EXPECT_NEAR(frontiers[0].size, 20 * kRes, 1e-9);
  EXPECT_NEAR(frontiers[0].centroid.x, 19.5 * kRes, 1e-9);
  EXPECT_NEAR(frontiers[0].centroid.y, 10 * kRes, 1e-9);
}

TEST(Frontier, WallBetweenFreeAndUnknownIsNoFrontier)
{
  auto map = half_known();
  set_rect<int8_t>(map, 19, 0, 19, 19, 100);
  EXPECT_TRUE(riggu_exploration::find_frontiers(map, {}, {}, {}).empty());
}

TEST(Frontier, SmallClustersAreDropped)
{
  auto map = map_grid(40, 40, 0);
  map.data[map.index(20, 20)] = -1;  // a 1-cell hole: 4 frontier cells, 0.2 m
  SearchParams params;
  params.min_frontier_size = 0.3;
  EXPECT_TRUE(riggu_exploration::find_frontiers(map, params, {}, {}).empty());
  params.min_frontier_size = 0.2;
  EXPECT_EQ(riggu_exploration::find_frontiers(map, params, {}, {}).size(), 1u);
}

TEST(Frontier, SeparateFrontiersAreSeparateClusters)
{
  auto map = map_grid(40, 20, 0);
  set_rect<int8_t>(map, 0, 0, 2, 19, -1);    // unknown strip on the left
  set_rect<int8_t>(map, 37, 0, 39, 19, -1);  // and on the right
  EXPECT_EQ(riggu_exploration::find_frontiers(map, {}, {}, {}).size(), 2u);
}

TEST(Frontier, EmptyAndMalformedMaps)
{
  EXPECT_TRUE(riggu_exploration::find_frontiers(OccupancyGrid{}, {}, {}, {}).empty());
  auto map = half_known();
  map.data.pop_back();
  EXPECT_TRUE(riggu_exploration::find_frontiers(map, {}, {}, {}).empty());
  EXPECT_TRUE(riggu_exploration::find_frontiers(map_grid(10, 10, -1), {}, {}, {}).empty());
}

TEST(Bounds, RadiusAndPolygon)
{
  Bounds b;
  EXPECT_TRUE(b.contains({100.0, 100.0}));
  b.center = Point{1.0, 1.0};
  b.max_radius = 2.0;
  EXPECT_TRUE(b.contains({2.9, 1.0}));
  EXPECT_FALSE(b.contains({3.1, 1.0}));
  b.max_radius = 0.0;  // 0 = unbounded
  EXPECT_TRUE(b.contains({100.0, 1.0}));
  b.polygon = {{0.0, 0.0}, {2.0, 0.0}, {2.0, 2.0}, {0.0, 2.0}};
  EXPECT_TRUE(b.contains({1.0, 1.5}));
  EXPECT_FALSE(b.contains({2.5, 1.0}));
  b.max_radius = 0.5;  // both: inside both
  EXPECT_FALSE(b.contains({1.0, 1.7}));
}

TEST(Frontier, BoundsAndBlacklistDropCells)
{
  Bounds radius;
  radius.center = Point{0.0, 0.0};
  radius.max_radius = 0.5;  // the frontier is at x ~ 0.97 m
  EXPECT_TRUE(riggu_exploration::find_frontiers(half_known(), {}, radius, {}).empty());

  Blacklist blacklist;
  blacklist.radius = 0.3;
  blacklist.add({0.975, 0.5});  // the middle 0.6 m of the 1 m frontier
  auto frontiers = riggu_exploration::find_frontiers(half_known(), {}, {}, blacklist);
  ASSERT_EQ(frontiers.size(), 0u);  // two 0.2 m stubs are left, under 0.3 m
  SearchParams small;
  small.min_frontier_size = 0.1;
  EXPECT_EQ(riggu_exploration::find_frontiers(half_known(), small, {}, blacklist).size(), 2u);
}

TEST(Wavefront, StraightAndDiagonalDistances)
{
  auto costmap = cost_grid(20, 20, 0);
  auto d = riggu_exploration::wavefront(costmap, costmap.center(0, 0), 253);
  EXPECT_DOUBLE_EQ(d[costmap.index(0, 0)], 0.0);
  EXPECT_NEAR(d[costmap.index(10, 0)], 10 * kRes, 1e-9);
  EXPECT_NEAR(d[costmap.index(10, 10)], 10 * M_SQRT2 * kRes, 1e-9);
}

TEST(Wavefront, WallSplitsReachableFromUnreachable)
{
  auto costmap = cost_grid(20, 20, 0);
  set_rect<uint8_t>(costmap, 10, 0, 10, 19, riggu_exploration::kLethal);
  auto d = riggu_exploration::wavefront(costmap, costmap.center(2, 2), 253);
  EXPECT_TRUE(std::isfinite(d[costmap.index(9, 5)]));
  EXPECT_TRUE(std::isinf(d[costmap.index(11, 5)]));
  // a gap in the wall, but only inscribed cost: blocked
  costmap.data[costmap.index(10, 10)] = riggu_exploration::kInscribed;
  d = riggu_exploration::wavefront(costmap, costmap.center(2, 2), 253);
  EXPECT_TRUE(std::isinf(d[costmap.index(11, 5)]));
  // a real gap
  costmap.data[costmap.index(10, 10)] = 100;
  d = riggu_exploration::wavefront(costmap, costmap.center(2, 2), 253);
  EXPECT_TRUE(std::isfinite(d[costmap.index(11, 5)]));
}

TEST(Wavefront, UnknownIsNotEntered)
{
  auto costmap = cost_grid(20, 20, 0);
  set_rect<uint8_t>(costmap, 10, 0, 10, 19, riggu_exploration::kNoInformation);
  auto d = riggu_exploration::wavefront(costmap, costmap.center(2, 2), 253);
  EXPECT_TRUE(std::isinf(d[costmap.index(10, 5)]));
  EXPECT_TRUE(std::isinf(d[costmap.index(15, 5)]));
}

TEST(Wavefront, RobotInsideInflationEscapes)
{
  auto costmap = cost_grid(20, 20, 0);
  set_rect<uint8_t>(costmap, 0, 0, 4, 19, riggu_exploration::kInscribed);  // band by a wall
  auto d = riggu_exploration::wavefront(costmap, costmap.center(2, 10), 253);
  EXPECT_TRUE(std::isfinite(d[costmap.index(15, 10)]));
  // only out, not along the band: (2, 19) is 0.45 m along it, beyond a 0.2 m escape
  d = riggu_exploration::wavefront(costmap, costmap.center(2, 10), 253, 0.2);
  EXPECT_TRUE(std::isfinite(d[costmap.index(15, 10)]));
  EXPECT_TRUE(std::isinf(d[costmap.index(2, 19)]));
  // never through lethal, even when escaping
  set_rect<uint8_t>(costmap, 3, 0, 3, 19, riggu_exploration::kLethal);
  d = riggu_exploration::wavefront(costmap, costmap.center(2, 10), 253);
  EXPECT_TRUE(std::isinf(d[costmap.index(15, 10)]));
}

TEST(Wavefront, RobotOutsideOrNoCostmap)
{
  auto costmap = cost_grid(20, 20, 0);
  auto d = riggu_exploration::wavefront(costmap, {-1.0, -1.0}, 253);
  ASSERT_EQ(d.size(), 400u);
  EXPECT_TRUE(std::isinf(d[0]));
  EXPECT_TRUE(riggu_exploration::wavefront(CostGrid{}, {0.0, 0.0}, 253).empty());
}

namespace
{

// 60 x 20 free strip with the robot at the left; a short frontier near it at x 1.0 m and a
// long one far away at x 2.5 m (both: unknown blocks inside the free space).
struct TwoFrontiers
{
  OccupancyGrid map = map_grid(60, 20, 0);
  CostGrid costmap = cost_grid(60, 20, 0);
  Point robot{0.1, 0.5};

  TwoFrontiers()
  {
    set_rect<int8_t>(map, 20, 8, 21, 11, -1);    // near: small hole (12 cells, 0.6 m)
    set_rect<int8_t>(map, 50, 0, 59, 19, -1);    // far: unknown end (20 cells, 1.0 m)
  }
};

}  // namespace

TEST(Score, NearestWinsWithoutSizeWeight)
{
  TwoFrontiers w;
  SearchParams params;
  params.size_weight = 0.0;
  auto frontiers = riggu_exploration::find_frontiers(w.map, params, {}, {});
  ASSERT_EQ(frontiers.size(), 2u);
  auto d = riggu_exploration::wavefront(w.costmap, w.robot, params.max_cost);
  riggu_exploration::score_frontiers(frontiers, w.costmap, d, params, {}, {});
  EXPECT_TRUE(frontiers[0].reachable);
  EXPECT_LT(frontiers[0].centroid.x, 1.5);
  EXPECT_LT(frontiers[0].score, frontiers[1].score);
  // the goal is the frontier's reachable cell nearest the robot, within goal_search_radius
  EXPECT_LT(frontiers[0].goal.x, 1.0);
  EXPECT_GT(frontiers[0].goal.x, 1.0 - params.goal_search_radius - kRes);
}

TEST(Score, SizeWeightPrefersLargeFrontiers)
{
  TwoFrontiers w;
  SearchParams params;
  params.size_weight = 10.0;
  auto frontiers = riggu_exploration::find_frontiers(w.map, params, {}, {});
  auto d = riggu_exploration::wavefront(w.costmap, w.robot, params.max_cost);
  riggu_exploration::score_frontiers(frontiers, w.costmap, d, params, {}, {});
  ASSERT_EQ(frontiers.size(), 2u);
  EXPECT_GT(frontiers[0].centroid.x, 2.0);
}

TEST(Score, UnreachableFrontiersSortLast)
{
  TwoFrontiers w;
  SearchParams params;
  params.size_weight = 0.0;
  set_rect<uint8_t>(w.costmap, 10, 0, 10, 19, riggu_exploration::kLethal);
  auto frontiers = riggu_exploration::find_frontiers(w.map, params, {}, {});
  auto d = riggu_exploration::wavefront(w.costmap, w.robot, params.max_cost);
  riggu_exploration::score_frontiers(frontiers, w.costmap, d, params, {}, {});
  ASSERT_EQ(frontiers.size(), 2u);
  EXPECT_FALSE(frontiers[0].reachable);
  EXPECT_FALSE(frontiers[1].reachable);

  // malformed distances: nothing is reachable
  frontiers = riggu_exploration::find_frontiers(w.map, params, {}, {});
  riggu_exploration::score_frontiers(frontiers, w.costmap, {}, params, {}, {});
  EXPECT_FALSE(frontiers[0].reachable);
}

TEST(Score, GoalsAreNeverInsideInflation)
{
  // robot inside a band along the left wall, frontier along the band's far end: the goal
  // must be a free cell, not a band cell reached while escaping
  auto map = map_grid(40, 20, 0);
  set_rect<int8_t>(map, 0, 15, 39, 19, -1);  // unknown strip at the top
  auto costmap = cost_grid(40, 20, 0);
  set_rect<uint8_t>(costmap, 0, 0, 4, 19, riggu_exploration::kInscribed);
  SearchParams params;
  auto frontiers = riggu_exploration::find_frontiers(map, params, {}, {});
  ASSERT_EQ(frontiers.size(), 1u);
  auto d = riggu_exploration::wavefront(costmap, costmap.center(2, 12), params.max_cost, 1.0);
  riggu_exploration::score_frontiers(frontiers, costmap, d, params, {}, {});
  ASSERT_TRUE(frontiers[0].reachable);
  int i = 0;
  int j = 0;
  ASSERT_TRUE(costmap.cell(frontiers[0].goal, i, j));
  EXPECT_LT(costmap.data[costmap.index(i, j)], params.max_cost);
}

TEST(Score, BlacklistedGoalsAreSkipped)
{
  TwoFrontiers w;
  SearchParams params;
  params.size_weight = 0.0;
  auto frontiers = riggu_exploration::find_frontiers(w.map, params, {}, {});
  auto d = riggu_exploration::wavefront(w.costmap, w.robot, params.max_cost);
  Blacklist blacklist;
  blacklist.radius = 0.5;
  blacklist.add({0.8, 0.5});  // around the near frontier's goal cells, not its cells
  riggu_exploration::score_frontiers(frontiers, w.costmap, d, params, {}, blacklist);
  for (const Frontier & f : frontiers) {
    if (f.reachable) {
      EXPECT_FALSE(blacklist.contains(f.goal));
    }
  }
}

TEST(Score, GoalsStayInsideBounds)
{
  TwoFrontiers w;
  SearchParams params;
  params.size_weight = 0.0;
  Bounds bounds;
  bounds.center = w.robot;
  bounds.max_radius = 0.95;  // the near frontier is ~0.9 m from the robot, its goal ~0.6 m
  auto frontiers = riggu_exploration::find_frontiers(w.map, params, {}, {});
  auto d = riggu_exploration::wavefront(w.costmap, w.robot, params.max_cost);
  riggu_exploration::score_frontiers(frontiers, w.costmap, d, params, bounds, {});
  ASSERT_TRUE(frontiers[0].reachable);
  EXPECT_TRUE(bounds.contains(frontiers[0].goal));
  bounds.max_radius = 0.5;  // every goal cell (within 0.3 m of a frontier) is outside
  riggu_exploration::score_frontiers(frontiers, w.costmap, d, params, bounds, {});
  EXPECT_FALSE(frontiers[0].reachable);
}

TEST(HoldToggle, FiresOnceAfterHold)
{
  HoldToggle t({4, 3}, 1.0);
  ASSERT_TRUE(t.configured());
  std::vector<int> both(11, 0);
  both[4] = both[3] = 1;
  std::vector<int> one(11, 0);
  one[4] = 1;
  EXPECT_FALSE(t.update(one, 0.0));
  EXPECT_FALSE(t.update(one, 5.0));     // only LB: never
  EXPECT_FALSE(t.update(both, 5.0));
  EXPECT_FALSE(t.update(both, 5.9));
  EXPECT_TRUE(t.update(both, 6.0));
  EXPECT_FALSE(t.update(both, 9.0));    // still held: no repeat
  EXPECT_FALSE(t.update(one, 9.1));     // release re-arms
  EXPECT_FALSE(t.update(both, 9.2));
  EXPECT_TRUE(t.update(both, 10.3));
  EXPECT_FALSE(t.update({1}, 11.0));    // short buttons array: not held
}

TEST(HoldToggle, UnconfiguredNeverFires)
{
  HoldToggle t({}, 1.0);
  EXPECT_FALSE(t.configured());
  EXPECT_FALSE(t.update({1, 1, 1}, 0.0));
  EXPECT_FALSE(t.update({1, 1, 1}, 10.0));
}
