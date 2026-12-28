// Tests for the gap_fill planner on made-up scans (no ROS, no simulator).
// Each scene is a list of wall segments in the LiDAR's frame (x forward,
// y left); the scan is ray-cast against them like the simulator's LiDAR.

#include <gtest/gtest.h>

#include <chrono>
#include <cmath>
#include <cstdio>
#include <limits>
#include <vector>

#include "gap_fill/gap_fill_core.hpp"

namespace
{
using gap_fill::Planner;
using gap_fill::ScanView;

struct Seg { double x1, y1, x2, y2; };

constexpr int kBeams = 819;
constexpr double kAngleMin = -135.0 * gap_fill::kPi / 180.0;
constexpr double kAngleInc = 270.0 * gap_fill::kPi / 180.0 / (kBeams - 1);
constexpr double kRangeMax = 25.0;

std::vector<float> castScan(const std::vector<Seg> & walls)
{
  std::vector<float> ranges(kBeams, std::numeric_limits<float>::infinity());
  for (int b = 0; b < kBeams; ++b) {
    const double a = kAngleMin + b * kAngleInc;
    const double dx = std::cos(a), dy = std::sin(a);
    double best = kRangeMax + 1.0;
    for (const Seg & w : walls) {
      // ray t*(dx,dy) = w.p1 + u*(w.p2 - w.p1)
      const double ex = w.x2 - w.x1, ey = w.y2 - w.y1;
      const double den = dx * ey - dy * ex;
      if (std::abs(den) < 1e-12) continue;
      const double t = (w.x1 * ey - w.y1 * ex) / den;
      const double u = (w.x1 * dy - w.y1 * dx) / den;
      if (t > 0.0 && u >= 0.0 && u <= 1.0) best = std::min(best, t);
    }
    if (best <= kRangeMax) ranges[static_cast<std::size_t>(b)] = static_cast<float>(best);
  }
  return ranges;
}

// A box as four wall segments
void addBox(std::vector<Seg> & walls, double x1, double y1, double x2, double y2)
{
  walls.push_back({x1, y1, x2, y1});
  walls.push_back({x2, y1, x2, y2});
  walls.push_back({x2, y2, x1, y2});
  walls.push_back({x1, y2, x1, y1});
}

Planner makePlanner()
{
  Planner planner;
  planner.p.max_steering = 0.41;
  planner.p.max_speed = 4.0;
  return planner;
}

gap_fill::Output planOnce(Planner & planner, const std::vector<float> & ranges)
{
  const ScanView view{ranges, kAngleMin, kAngleInc, 0.05, kRangeMax};
  return planner.plan(view, 0.02);
}

// Where does the taut path cross x = at? (NaN if it doesn't get there)
double pathYAt(const std::vector<gap_fill::Point> & path, double at)
{
  for (std::size_t i = 0; i + 1 < path.size(); ++i) {
    const auto & a = path[i];
    const auto & b = path[i + 1];
    if ((a.x - at) * (b.x - at) <= 0.0 && std::abs(b.x - a.x) > 1e-9) {
      return a.y + (at - a.x) / (b.x - a.x) * (b.y - a.y);
    }
  }
  return std::nan("");
}

std::vector<Seg> hallway(double right, double left)
{
  return {{-3.0, right, 40.0, right}, {-3.0, left, 40.0, left}};
}
}  // namespace

// 1. A plain hallway: the exit is straight ahead, the path runs down the middle.
TEST(GapFill, StraightHallwayGoesDownTheMiddle)
{
  Planner planner = makePlanner();
  const auto out = planOnce(planner, castScan(hallway(-0.8, 0.8)));
  ASSERT_FALSE(out.blocked);
  ASSERT_GE(planner.chosenExit(), 0);
  const auto & e = planner.exits()[static_cast<std::size_t>(planner.chosenExit())];
  EXPECT_GT(e.x, 6.0);
  EXPECT_LT(std::abs(e.y), 0.3);
  EXPECT_FALSE(e.shadow);
  EXPECT_LT(std::abs(out.steer), 0.05);
  EXPECT_GT(out.speed, 0.0);
  const double y = pathYAt(planner.tautPath(), 4.0);
  ASSERT_FALSE(std::isnan(y));
  EXPECT_LT(std::abs(y), 0.25);
}

// 2a. A gap narrower than the car + margins: the metal can't get through, so there's no way on.
TEST(GapFill, GapTooNarrowIsBlocked)
{
  Planner planner = makePlanner();
  auto walls = hallway(-0.8, 0.8);
  walls.push_back({3.0, -0.8, 3.0, -0.18});   // a 0.36 m gap; the car is 0.31 m + 2 x 0.05 m
  walls.push_back({3.0, 0.18, 3.0, 0.8});
  const auto out = planOnce(planner, castScan(walls));
  EXPECT_TRUE(out.blocked);
  EXPECT_EQ(out.exits, 0);
  // and nothing beyond the wall was filled
  const auto & g = planner.grid();
  for (int i = 0; i < g.size(); ++i) {
    if (g.filled(i)) { ASSERT_LT(g.cx(i), 3.0); }
  }
}

// 2b. The same wall with a gap the car fits through: the path goes through the gap.
TEST(GapFill, WideEnoughGapIsUsed)
{
  Planner planner = makePlanner();
  auto walls = hallway(-0.8, 0.8);
  walls.push_back({3.0, -0.8, 3.0, -0.35});   // a 0.7 m gap
  walls.push_back({3.0, 0.35, 3.0, 0.8});
  const auto out = planOnce(planner, castScan(walls));
  ASSERT_FALSE(out.blocked);
  const double y = pathYAt(planner.tautPath(), 3.0);
  ASSERT_FALSE(std::isnan(y));
  EXPECT_LT(std::abs(y), 0.35 - 0.155);
}

// 3. A copy of levine_obs's L-shaped bar: a 0.75 m pocket closed at the far
//    end right in front of the car, and a 0.73 m lane above the bar that leads
//    on. The pocket fills but has no exit; the car must take the lane.
TEST(GapFill, DeadEndPocketIsNotChosen)
{
  Planner planner = makePlanner();
  auto walls = hallway(-0.35, 1.33);
  addBox(walls, 3.0, 0.40, 4.8, 0.60);   // the bar
  walls.push_back({4.8, -0.35, 4.8, 0.40});   // the pocket's closed end
  const auto out = planOnce(planner, castScan(walls));
  ASSERT_FALSE(out.blocked);
  const auto & g = planner.grid();
  // The metal does get into the pocket ...
  int i = 0;
  ASSERT_TRUE(g.cellOf(4.0, 0.0, i));
  EXPECT_TRUE(g.filled(i));
  // ... but no usable exit is in it ...
  for (const auto & e : planner.exits()) {
    if (e.usable) { EXPECT_FALSE(e.x > 2.9 && e.x < 4.9 && e.y < 0.4) << "exit in pocket at " << e.x << "," << e.y; }
  }
  // ... and the path goes over the bar.
  const auto & e = planner.exits()[static_cast<std::size_t>(planner.chosenExit())];
  EXPECT_GT(e.y, 0.6);
  const double y = pathYAt(planner.tautPath(), 3.9);
  ASSERT_FALSE(std::isnan(y));
  EXPECT_GT(y, 0.6);
}

// 4. A wall right across the hallway: no exit at all.
TEST(GapFill, WallAheadIsBlocked)
{
  Planner planner = makePlanner();
  auto walls = hallway(-0.8, 0.8);
  walls.push_back({3.0, -0.8, 3.0, 0.8});
  const auto out = planOnce(planner, castScan(walls));
  EXPECT_TRUE(out.blocked);
  EXPECT_EQ(out.speed, 0.0);
}

// 5. The simulated drive never steers past the limit or swings the wheels faster than they can.
TEST(GapFill, SimulatedDriveRespectsSteering)
{
  Planner planner = makePlanner();
  auto walls = hallway(-0.35, 1.33);
  addBox(walls, 3.0, 0.40, 4.8, 0.60);
  walls.push_back({4.8, -0.35, 4.8, 0.40});
  planOnce(planner, castScan(walls));
  const auto & r = planner.rollout();
  ASSERT_GT(r.size(), 10u);
  const double v = std::max(0.0, planner.p.min_speed);
  const double per_step = planner.p.steer_rate / std::max(0.5, v) * planner.p.rollout_step;
  for (std::size_t k = 0; k < r.size(); ++k) {
    EXPECT_LE(std::abs(r[k].steer), planner.p.max_steering + 1e-9);
    if (k > 0) { EXPECT_LE(std::abs(r[k].steer - r[k - 1].steer), per_step + 1e-9); }
  }
}

// 6. A slalom of boxes: there is a way through and the drive gets well along it.
TEST(GapFill, SlalomHasAWayThrough)
{
  Planner planner = makePlanner();
  auto walls = hallway(-0.8, 0.8);
  addBox(walls, 2.0, -0.8, 2.4, 0.0);
  addBox(walls, 4.0, 0.0, 4.4, 0.8);
  const auto out = planOnce(planner, castScan(walls));
  ASSERT_FALSE(out.blocked);
  EXPECT_GT(out.free, 2.5);
}

// 7. Planning time on the L-bar scene (Release build): well inside the 20 ms budget.
TEST(GapFill, PlanTime)
{
  Planner planner = makePlanner();
  auto walls = hallway(-0.35, 1.33);
  addBox(walls, 3.0, 0.40, 4.8, 0.60);
  walls.push_back({4.8, -0.35, 4.8, 0.40});
  const auto ranges = castScan(walls);
  planOnce(planner, ranges);
  const int n = 50;
  double worst = 0.0, total = 0.0;
  for (int k = 0; k < n; ++k) {
    const auto t0 = std::chrono::steady_clock::now();
    planOnce(planner, ranges);
    const double ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
    worst = std::max(worst, ms);
    total += ms;
  }
  std::printf("plan time: avg %.2f ms, worst %.2f ms\n", total / n, worst);
  EXPECT_LT(total / n, 20.0);
}
