// gap_fill_core.hpp
// Lab 4, second planner: pour a medium into the gaps, then drive through the cast.
//
// THE IDEA
// --------
// Pour molten metal into an ant mound and let it set: the cast shows the
// tunnels underneath. Here the "metal" is poured into the free space the LiDAR
// sees, and the cast shows every gap the car could drive into. Then a line is
// drawn through the cast and the car follows it.
//
// EACH PLAN (50 times a second), in the LiDAR's frame (x forward, y left):
//
// 1. GRID. A 5 cm grid around the car (grid_ahead m in front, grid_half_width m
//    to each side). Each cell is OCCUPIED (a LiDAR dot lands in it), FREE (a
//    beam passed through it) or UNKNOWN (in a shadow behind something, or
//    outside the LiDAR's 270 deg view).
// 2. THICKNESS. For every cell, the distance to the nearest dot (a distance
//    transform). That is how thick the metal can be there. A second one also
//    counts unseen cells ahead (shadows), where a surface we can't see yet may
//    be (the top of a box we are level with): lines and the pour's speed keep
//    shadow_slack m of doubt about those.
// 3. POUR. Fill outward from the car's rear axle (Dijkstra). The floor under
//    the car counts as free: the LiDAR can't see it, but the car is on it. The metal is
//    as thick as the car: it only enters FREE cells at least
//    car_half_width + fill_margin from every dot, so it cannot squeeze through
//    a gap the car cannot. It flows faster where the channel is wider (like a
//    stream through rocks), so the cheapest way to any cell runs down the
//    middle of the gaps. Every cell remembers what the metal "cost" to get
//    there and which cell it came from.
//    Near the car the margin starts at 0 and grows over margin_ramp m: the car
//    is already where it is, so the metal must be able to leave it.
// 4. EXITS: where the cast runs off into space the LiDAR cannot see. Either the
//    edge of the grid (the hallway goes on) or a shadow edge (e.g. round a
//    corner, or behind a box).
//    A pocket that the metal fills but cannot leave has no exit: a DEAD END.
//    It is never chosen (this is what the L-shaped bar on levine_obs needs).
//    Exits under min_exit_distance m away only count when there are no others
//    (deep in a slalom the boxes hide everything past a metre or so).
//    Score = how far away the exit is
//            - turning away from the hallway's direction
//            - detours (how much longer/tighter the way there is than a straight line)
//            - shadow exits (less sure than open ones)
//            + sticking with the exit chosen last time (no flip-flopping).
// 5. LINES. Walk back from the chosen exit to the car along the "came from"
//    links (the metal's own route). Two lines are drawn along it:
//    - a RUBBER BAND: pinned to the car (pointing the way the car points) and
//      to the exit, it straightens itself and is pushed off anything closer
//      than car_half_width + band_margin. Through an S-bend of boxes it
//      settles into a smooth S that shares out the room. Copies of it moved
//      sideways by +-nudge, +-2 nudge, ... are tried too: threading a 0.5 m gap
//      comes down to a few cm, and the car's body swings as it turns.
//    - the TAUT line: pulled straight wherever it keeps path_margin of room
//      (or, in a squeeze tighter than that, the room the route itself had).
// 6. CAN THE CAR DRIVE IT? Simulate the car following each line with pure
//    pursuit, with its real steering limit, steering speed (it cannot turn
//    on the spot) and grip (no sharper than the tyres hold at the speed it
//    can be doing there), and check its WHOLE BODY against the LiDAR dots at
//    every step (gap_follow's ghost-car body test). Each line is driven
//    line_extension m on past its end: a line that ends at a shadow edge
//    just before a hairpin must not leave the car pointing at a wall. Four
//    look-ahead distances are tried per line; the drive that gets furthest
//    without contact wins (the first one to get all the way ends the search).
// 7. SPEED along that simulated drive: slow enough for each bend (grip),
//    slower where it is narrow, and always able to stop before the first
//    contact or the end of what we can see, and no faster than lock_speed
//    where the drive needs nearly full lock. The car gets the speed for where
//    it is now, so it is already slow when a tight bend arrives. If no drive
//    gets all the way along the line, it crawls (narrow_speed) until one does.
//    The steering sent is capped by grip at the current speed.
// 8. COMMIT IN CHUNKS. Keep driving the chosen line for commit_distance m
//    (odometry, or dead reckoning without it), as long as its simulated drive is still clean against
//    the current scan; then take the newest line. (The metal is poured every
//    plan anyway: it's cheap.) Taking a brand-new line every 20 ms, the car
//    only ever drives the first bit of each and an S-bend never happens.
// 9. NO WAY FORWARD (no exit, or contact right ahead) for a few plans in a
//    row: stop, then back up along the path just driven (gap_follow's back-up),
//    straight on once that track is used up. Stuck again in the same spot:
//    back up straight instead (retracing sets up the same failed attempt).
//    If neither is clear, the other lock. Every step is checked against the
//    dots seen now and the ones remembered (kept, in odometry's fixed frame,
//    until the car is memory_keep m from them: behind the car is blind).
//
// Pieces copied from gap_follow/src/reactive_node.cpp are marked (from gap_follow).
// No ROS in this file, so the tests can drive it with made-up scans.

#pragma once

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <unordered_map>
#include <functional>
#include <limits>
#include <queue>
#include <utility>
#include <vector>

namespace gap_fill
{
constexpr double kPi = 3.14159265358979323846;
inline double radians(double deg) { return deg * kPi / 180.0; }
inline double degrees(double rad) { return rad * 180.0 / kPi; }
inline double wrapAngle(double a)
{
  while (a > kPi) a -= 2.0 * kPi;
  while (a < -kPi) a += 2.0 * kPi;
  return a;
}

struct Params
{
  // ---- Car shape, measured from the LiDAR (defaults: the simulator's car) (from gap_follow) ----
  double car_half_width = 0.155;      // m
  double lidar_to_front = 0.015;      // LiDAR -> front bumper (m)
  double lidar_to_rear = 0.565;       // LiDAR -> rear bumper (m)
  double lidar_to_rear_axle = 0.446;  // LiDAR -> rear axle, the point the car turns about (m)
  double odom_to_lidar = 0.275;       // odometry frame origin -> LiDAR, along the car (m; sim value, MEASURE on the real car)
  double wheelbase = 0.33;            // m
  double max_steering = 0.34;         // rad
  double steer_rate = 3.2;            // rad/s, how fast the wheels can swing over
  double speed_up_time = 0.20;        // s the car takes to pick up a higher commanded speed
  double slow_down_time = 0.05;       // s it takes to drop to a lower one

  // ---- Body check margins (from gap_follow) ----------------------------------------------
  double hard_margin = 0.05;    // contact margin on each side (m)
  double front_margin = 0.05;   // extra room in front (m)
  double margin_spread = 0.5;   // margins grow from 0 by this many m per m traveled
  double alongside_ahead = 0.5; // dots beside our line up to this far past the bumper only count on real contact (m)

  // ---- The grid -------------------------------------------------------------------------------
  double grid_res = 0.05;         // m per cell
  double grid_ahead = 8.0;        // m in front of the LiDAR
  double grid_behind = 0.7;       // m behind it (must reach the rear axle; the metal never flows behind that)
  double grid_half_width = 4.0;   // m to each side
  double join_gap = 0.5;          // join neighboring beams' dots closer than this into a surface (m)

  // ---- Pouring the medium ------------------------------------------------------------------------
  double fill_margin = 0.05;    // the metal is this much wider than the car on each side (m) ...
  double margin_ramp = 1.0;     // ... growing from 0 at the car over this many m
  double clear_cap = 0.5;       // m: channels with this much room or more all flow equally fast
  double seed_distance = 0.3;   // the margin starts growing this many m in front of the LiDAR

  // ---- Choosing an exit -----------------------------------------------------------------------------
  double min_exit_distance = 2.0;     // ignore exits closer than this (m) ...
  double near_exit_distance = 1.0;    // ... unless there are none that far: then only closer than this
  double exit_max_bearing_deg = 100.0;  // ... or more than this far off the hallway's direction
  double turn_weight = 0.5;           // m of score per rad off the hallway's direction
  double detour_weight = 0.5;         // m of score per m of detour (cost beyond the straight line)
  double shadow_exit_penalty = 0.5;   // m of score taken off exits into a shadow
  double stick_bonus = 1.0;           // m of score for the exit chosen last time ...
  double stick_radius = 1.0;          // ... if an exit is within this many m of it

  // ---- Path and following it ---------------------------------------------------------------------------
  double band_spacing = 0.1;        // m between the rubber band's points
  double band_margin = 0.12;        // the band is pushed away from anything closer than car_half_width + this (m)
  double band_smooth = 0.4;         // how hard the band straightens itself each round (0..1)
  double band_push = 0.5;           // how hard it is pushed off obstacles each round
  double line_extension = 0.8;      // check driving this far straight on past each line's end (m)
  double nudge = 0.03;              // also try the band moved sideways by +-this, +-2x this, ... (m)
  double shadow_slack = 0.10;       // a hidden surface is assumed this far inside unseen space (m)
  double path_margin = 0.08;        // pulling the line taut keeps this much room beyond the car (m)
  double pp_lookahead_time = 0.4;   // pure pursuit look-ahead = speed x this ...
  double pp_lookahead_min = 0.6;    // ... but at least this (m) ...
  double pp_lookahead_max = 2.0;    // ... and at most this (m)
  double rollout_step = 0.05;       // m between simulated poses
  double rollout_max = 10.0;        // m, longest simulated drive
  double commit_distance = 1.0;     // m: keep driving a chosen line this far before taking a new one

  // ---- Speed ----------------------------------------------------------------------------------------------------
  double max_speed = 3.0;
  double min_speed = 0.5;
  double brake_decel = 4.0;         // m/s^2 the car can count on when slowing
  double grip = 7.0;                // m/s^2 sideways the tyres hold: caps steering at speed (sim; MEASURE on the real car)
  double lateral_accel = 5.0;       // m/s^2 allowed sideways in a turn
  double narrow_speed = 0.8;        // m/s with no side room at all ...
  double lock_speed = 1.0;          // m/s at most where the drive needs ...
  double lock_fraction = 0.8;       // ... at least this fraction of max_steering
  double narrow_offset = 0.0;       // ... for each m of side room beyond this (with only a few cm, crawl)
  double narrow_gain = 5.0;         // ... plus this much per m of side room
  double stop_buffer = 0.25;        // m kept in hand when stopping for something
  double emergency_distance = 0.15; // contact closer than this = no way forward

  // ---- Which way the hallway runs (from gap_follow's wall advisor) ----------------------------
  double wall_theta_deg = 50.0;
  double wall_beam_window_deg = 1.0;
  double wall_max_angle_deg = 15.0;   // beyond this the two beams aren't on one wall

  // ---- Backing up (from gap_follow) --------------------------------------------------------------
  double reverse_speed = 0.5;         // m/s
  double reverse_distance = 0.4;      // m for the first back-up; each repeat in the same spot adds this
  double reverse_distance_max = 1.6;  // ... up to this (m)
  double reverse_clearance = 0.25;    // stop backing up with at least this much room behind (m)
  double reverse_brake_decel = 1.0;   // m/s^2 the car slows at when stopping a back-up
  double memory_keep = 3.0;           // m: remember dots (for checking back-ups) while the car is this close to them
  double memory_radius = 1.5;         // m: ... the ones within this of the car

  // ---- Switches / counts (not in the table below) ------------------------------------------------
  bool back_up = true;
  bool use_wall = true;       // use the wall angle to know which way the hallway runs
  double wall_side = -1.0;    // -1 = right wall, +1 = left wall
  int beam_skip = 2;          // use every Nth LiDAR beam for the body checks
  int blocked_plans = 5;      // plans in a row with no way forward before backing up
  int band_iterations = 40;   // rounds the rubber band gets to settle
  int nudge_count = 4;        // ... up to +-nudge_count x nudge
};

// Name -> field table for every decimal parameter (declared and updated live by the node).
struct ParamRef { const char * name; double Params::* field; };
inline const std::vector<ParamRef> & doubleParams()
{
  static const std::vector<ParamRef> table = {
    {"car_half_width", &Params::car_half_width},
    {"lidar_to_front", &Params::lidar_to_front},
    {"lidar_to_rear", &Params::lidar_to_rear},
    {"lidar_to_rear_axle", &Params::lidar_to_rear_axle},
    {"wheelbase", &Params::wheelbase},
    {"max_steering", &Params::max_steering},
    {"steer_rate", &Params::steer_rate},
    {"speed_up_time", &Params::speed_up_time},
    {"slow_down_time", &Params::slow_down_time},
    {"hard_margin", &Params::hard_margin},
    {"front_margin", &Params::front_margin},
    {"margin_spread", &Params::margin_spread},
    {"alongside_ahead", &Params::alongside_ahead},
    {"grid_res", &Params::grid_res},
    {"grid_ahead", &Params::grid_ahead},
    {"grid_behind", &Params::grid_behind},
    {"grid_half_width", &Params::grid_half_width},
    {"join_gap", &Params::join_gap},
    {"fill_margin", &Params::fill_margin},
    {"margin_ramp", &Params::margin_ramp},
    {"clear_cap", &Params::clear_cap},
    {"seed_distance", &Params::seed_distance},
    {"min_exit_distance", &Params::min_exit_distance},
    {"near_exit_distance", &Params::near_exit_distance},
    {"exit_max_bearing_deg", &Params::exit_max_bearing_deg},
    {"turn_weight", &Params::turn_weight},
    {"detour_weight", &Params::detour_weight},
    {"shadow_exit_penalty", &Params::shadow_exit_penalty},
    {"stick_bonus", &Params::stick_bonus},
    {"stick_radius", &Params::stick_radius},
    {"path_margin", &Params::path_margin},
    {"shadow_slack", &Params::shadow_slack},
    {"band_spacing", &Params::band_spacing},
    {"band_margin", &Params::band_margin},
    {"band_smooth", &Params::band_smooth},
    {"band_push", &Params::band_push},
    {"nudge", &Params::nudge},
    {"line_extension", &Params::line_extension},
    {"pp_lookahead_time", &Params::pp_lookahead_time},
    {"pp_lookahead_min", &Params::pp_lookahead_min},
    {"pp_lookahead_max", &Params::pp_lookahead_max},
    {"rollout_step", &Params::rollout_step},
    {"rollout_max", &Params::rollout_max},
    {"commit_distance", &Params::commit_distance},
    {"max_speed", &Params::max_speed},
    {"min_speed", &Params::min_speed},
    {"brake_decel", &Params::brake_decel},
    {"lateral_accel", &Params::lateral_accel},
    {"grip", &Params::grip},
    {"narrow_speed", &Params::narrow_speed},
    {"narrow_gain", &Params::narrow_gain},
    {"narrow_offset", &Params::narrow_offset},
    {"lock_speed", &Params::lock_speed},
    {"lock_fraction", &Params::lock_fraction},
    {"stop_buffer", &Params::stop_buffer},
    {"emergency_distance", &Params::emergency_distance},
    {"wall_theta_deg", &Params::wall_theta_deg},
    {"wall_beam_window_deg", &Params::wall_beam_window_deg},
    {"wall_max_angle_deg", &Params::wall_max_angle_deg},
    {"reverse_speed", &Params::reverse_speed},
    {"reverse_distance", &Params::reverse_distance},
    {"reverse_distance_max", &Params::reverse_distance_max},
    {"reverse_clearance", &Params::reverse_clearance},
    {"reverse_brake_decel", &Params::reverse_brake_decel},
    {"odom_to_lidar", &Params::odom_to_lidar},
    {"memory_keep", &Params::memory_keep},
    {"memory_radius", &Params::memory_radius},
  };
  return table;
}

// The bits of a LaserScan the planner needs (from gap_follow)
struct ScanView
{
  const std::vector<float> & ranges;
  double angle_min, angle_inc, range_min, range_max;
};

struct Point { double x, y; };

// Where the car's rear axle is (LiDAR frame) and which way it faces (cos / sin) (from gap_follow)
struct Pose { double x, y, c, s; };

enum CellState : std::uint8_t { kUnknown = 0, kFree = 1, kOccupied = 2 };
enum ExitKind : std::uint8_t { kNoExit = 0, kOpenExit = 1, kShadowExit = 2 };

// The grid and the cast. Cell (ix, iy) covers x0 + ix*res .. +res, y0 + iy*res .. +res.
struct Grid
{
  int nx = 0, ny = 0;
  double res = 0.05, x0 = 0.0, y0 = 0.0;
  std::vector<std::uint8_t> state;   // CellState
  std::vector<float> clearance;      // m to the nearest dot
  std::vector<float> wary;           // m to the nearest dot or unseen cell ahead (a hidden surface may be there)
  std::vector<float> cost;           // what the metal paid to get here (inf = never reached)
  std::vector<int> parent;           // the cell it came from (-1 = poured here)
  std::vector<std::uint8_t> exit;    // ExitKind

  int size() const { return nx * ny; }
  int index(int ix, int iy) const { return iy * nx + ix; }
  double cx(int i) const { return x0 + (i % nx + 0.5) * res; }
  double cy(int i) const { return y0 + (i / nx + 0.5) * res; }
  bool filled(int i) const { return std::isfinite(cost[static_cast<std::size_t>(i)]); }
  bool cellOf(double x, double y, int & i) const
  {
    const int ix = static_cast<int>(std::floor((x - x0) / res));
    const int iy = static_cast<int>(std::floor((y - y0) / res));
    if (ix < 0 || iy < 0 || ix >= nx || iy >= ny) return false;
    i = index(ix, iy);
    return true;
  }
};

// One exit: a connected stretch of the cast's edge that runs off into the unknown
struct Exit
{
  int cell = -1;        // its target cell: furthest for the least detour, mid-opening (the path goes there)
  double x = 0.0, y = 0.0;
  double reach = 0.0;   // straight-line distance from the LiDAR (m)
  double bearing = 0.0; // rad, + = left
  double cost = 0.0;    // what the metal paid to get there
  double score = 0.0;
  int size = 0;         // cells
  bool shadow = false;  // runs into a shadow (not the open edge of the grid)
  bool usable = false;  // far enough, and not off to the side or behind
};

// One simulated pose of the car following the path (rear axle, LiDAR frame)
struct Step
{
  double x, y, heading;
  double steer;       // wheel angle here (rad)
  double s;           // m driven so far
  double clearance;   // side room of the body here (m, capped at clear_cap)
  double speed;       // speed profile (m/s)
};

struct Output
{
  double steer = 0.0;
  double speed = 0.0;
  const char * mode = "FILL";
  double aim = 0.0;              // which way the hallway runs (rad, + = left)
  double free = 0.0;             // m the simulated drive gets before contact
  double lookahead = 0.0;        // m, pure pursuit look-ahead used
  int filled = 0;                // cells the metal reached
  int exits = 0;                 // usable exits
  bool kept = false;             // still driving the line committed to earlier
  bool blocked = false;          // no way forward this plan
  bool reversing = false;
  bool started_reverse = false;
  double reverse_target = 0.0;   // how far this back-up will go (m)
  bool boxed_in = false;         // no way forward and no room to back up
};

class Planner
{
public:
  Params p;

  // One planning cycle. dt = seconds since the previous cycle.
  Output plan(const ScanView & scan, double dt)
  {
    Output out;
    const double reach = std::hypot(std::max(p.grid_ahead, p.grid_behind), p.grid_half_width) + 1.0;
    collectPoints(scan, reach);
    remember(dt);

    // ---- Backing up: retrace the last stretch we drove (from gap_follow) --------------
    if (reversing_) {
      trackSpeed(-p.reverse_speed, dt);
      const double step = std::max(0.0, -speed_estimate_) * dt;
      reversed_ += step;
      net_progress_ -= step;
      // Retrace our track; once it runs out (earlier back-ups used it up),
      // carry on straight back. reverseFree checks every step either way.
      double steer = reverse_override_ ? reverse_steer_ : 0.0;
      double left = step;
      while (left > 0.0 && !trail_.empty()) {
        steer = reverse_override_ ? reverse_steer_ : trail_.back().steer;
        if (trail_.back().distance > left) {
          trail_.back().distance -= left;
          trail_length_ -= left;
          left = 0.0;
        } else {
          left -= trail_.back().distance;
          trail_length_ -= trail_.back().distance;
          trail_.pop_back();
        }
      }
      lane_heading_ -= speed_estimate_ * std::tan(steer) / std::max(0.01, p.wheelbase) * dt;
      last_cmd_steer_ = steer;
      const double rolling =
        p.reverse_speed * p.reverse_speed / (2.0 * std::max(0.1, p.reverse_brake_decel));
      if (reversed_ + rolling >= reverse_target_ || reverseFree(steer) < p.reverse_clearance + rolling) {
        reversing_ = false;
        blocked_ = 0;
        last_speed_ = 0.0;
        has_last_exit_ = false;   // look at the choice afresh
      } else {
        out.steer = steer;
        out.speed = -p.reverse_speed;
        out.mode = "BACKING UP";
        out.reversing = true;
        return out;
      }
    }

    // ---- Which way does the hallway run? (from gap_follow) ----------------------------------
    lane_heading_ -= speed_estimate_ * std::tan(last_cmd_steer_) / std::max(0.01, p.wheelbase) * dt;
    if (p.use_wall) {
      bool trusted = false;
      const double alpha = wallAngle(scan, trusted);
      if (trusted) lane_heading_ = p.wall_side * alpha;
    }
    if (std::abs(lane_heading_) > radians(75.0)) lane_heading_ = 0.0;  // we've turned a corner
    out.aim = lane_heading_;

    // ---- 1-4. Grid, thickness, pour, exits --------------------------------------------------
    buildGrid(scan);
    distanceTransform();
    out.filled = pour();
    findExits(out.aim);
    chooseExit();
    for (const Exit & e : exits_) out.exits += e.usable ? 1 : 0;

    // ---- 5-7. Path, simulated drive, speed --------------------------------------------------
    raw_path_.clear();
    taut_path_.clear();
    rollout_.clear();
    reached_end_ = false;
    double free = 0.0;
    double target_steer = 0.0;
    if (chosen_ >= 0) {
      tracePath(exits_[static_cast<std::size_t>(chosen_)].cell);
      pullTaut();
    }
    // ---- 8. Commit in chunks: keep driving the line we committed to for
    // commit_distance m, as long as its simulated drive is still clean against
    // what we see now. Re-planning from scratch every 20 ms and taking only
    // the first steering of each new line, the car never actually drives any
    // of them (it keeps "turning now, straightening later").
    bool kept = false;
    if (has_commit_ && odom_dist_ - commit_at_ < p.commit_distance) {
      std::vector<Point> fresh;
      fresh.swap(taut_path_);
      committedInView(taut_path_);
      if (taut_path_.size() >= 2) {
        free = bestRollout(target_steer, out.lookahead, false);
        kept = reached_end_;
      }
      if (!kept) {
        taut_path_.swap(fresh);
        rollout_.clear();
        reached_end_ = false;
        free = 0.0;
      }
    }
    if (!kept) {
      has_commit_ = false;
      if (chosen_ >= 0 && taut_path_.size() >= 2) {
        free = bestRollout(target_steer, out.lookahead, true);
        commit();
      }
    }
    if (!rollout_.empty()) speedProfile(free);
    out.free = free;
    out.kept = kept;
    if (kept) out.mode = "KEEP";

    double speed = 0.0;
    const double grip_lim = gripSteer(speed_estimate_);
    double steer = std::clamp(target_steer, -grip_lim, grip_lim);
    out.blocked = rollout_.empty() || free < p.emergency_distance;
    if (!out.blocked && !rollout_.empty()) {
      speed = std::max(rollout_.front().speed, p.min_speed);
      // No simulated drive gets all the way along the line without touching
      // anything: crawl (precise tracking, time to re-plan) until one does.
      if (!reached_end_) speed = std::min(speed, std::max(p.min_speed, p.narrow_speed));
    }

    // ---- 9. No way forward: stop, then back up (from gap_follow) ----------------------------
    if (out.blocked) {
      out.mode = "BLOCKED";
      speed = 0.0;
      ++blocked_;
      if (blocked_ >= std::max(1, p.blocked_plans)) {
        out.boxed_in = true;
        if (p.back_up) {
          const double rolling =
            p.reverse_speed * p.reverse_speed / (2.0 * std::max(0.1, p.reverse_brake_decel));
          // Retrace our track if we can. If that's blocked (the track was a
          // full-lock turn, and turning back the way we came swings the tail
          // into something), back up straight or on the other lock, whichever
          // has the most room.
          // Stuck again in the same spot: retracing just sets up the same
          // attempt again (and swings the car round as it undoes the turn),
          // so back up straight this time, for a different approach.
          const bool again = net_progress_ <= 1.0 && stuck_streak_ >= 1;
          const double first_steer = trail_.empty() ? 0.0 : trail_.back().steer;
          reverse_override_ = false;
          double best_room = reverseFree(first_steer);
          if (again && reverseFree(0.0) >= p.reverse_clearance + rolling) {
            reverse_override_ = true;
            reverse_steer_ = 0.0;
            best_room = reverseFree(0.0);
          }
          if (best_room < p.reverse_clearance + rolling) {
            reverse_override_ = false;
            for (const double st : {0.0, -first_steer, p.max_steering, -p.max_steering}) {
              const double room = reverseFree(st);
              if (room > best_room + 1e-6) {
                best_room = room;
                reverse_steer_ = st;
                reverse_override_ = true;
              }
            }
          }
          if (best_room >= p.reverse_clearance + rolling) {
            if (net_progress_ > 1.0) stuck_streak_ = 0;
            ++stuck_streak_;
            net_progress_ = 0.0;
            reverse_target_ = std::min(p.reverse_distance * stuck_streak_,
                                       std::max(p.reverse_distance, p.reverse_distance_max));
            reversing_ = true;
            reversed_ = 0.0;
            has_commit_ = false;
            out.started_reverse = true;
            out.reverse_target = reverse_target_;
            out.boxed_in = false;
          }
        }
      }
    } else {
      blocked_ = 0;
    }

    // Remember what we just did, so a back-up can retrace it (from gap_follow).
    trackSpeed(speed, dt);
    if (speed_estimate_ > 0.0) {
      const double moved = speed_estimate_ * dt;
      trail_.push_back({steer, moved});
      trail_length_ += moved;
      net_progress_ += moved;
      while (trail_length_ > p.reverse_distance_max + 1.0 && trail_.size() > 1) {
        trail_length_ -= trail_.front().distance;
        trail_.pop_front();
      }
    }

    last_speed_ = speed;
    last_cmd_steer_ = steer;
    out.steer = steer;
    out.speed = speed;
    return out;
  }

  // ---- For drawing and testing ---------------------------------------------------------------------
  const Grid & grid() const { return grid_; }
  const std::vector<Exit> & exits() const { return exits_; }
  int chosenExit() const { return chosen_; }
  const std::vector<Point> & rawPath() const { return raw_path_; }
  const std::vector<Point> & tautPath() const { return taut_path_; }
  const Point & contact() const { return contact_; }

  // The car's measured pose (the odometry frame's origin, in odometry's fixed
  // frame), for the next plan. Without it the planner dead-reckons.
  void setPose(double x, double y, double yaw)
  {
    ext_x_ = x;
    ext_y_ = y;
    ext_yaw_ = yaw;
    has_ext_pose_ = true;
  }
  const std::vector<Step> & rollout() const { return rollout_; }
  double lastSpeed() const { return last_speed_; }
  double rearOverhang() const { return p.lidar_to_rear - p.lidar_to_rear_axle; }   // axle -> rear bumper
  double frontLength() const { return p.lidar_to_rear_axle + p.lidar_to_front; }   // axle -> front bumper

  // Our best guess of the car's real speed: it follows the commanded speed
  // with a short delay (no odometry here, so we model it) (from gap_follow).
  void trackSpeed(double commanded, double dt)
  {
    const double tau = std::abs(commanded) > std::abs(speed_estimate_)
      ? p.speed_up_time : p.slow_down_time;
    speed_estimate_ += dt / (std::max(0.0, tau) + dt) * (commanded - speed_estimate_);
  }

private:
  // ==== 1. GRID ======================================================================================
  // FREE: closer to the LiDAR than what the beam (and its two neighbors) hit.
  // OCCUPIED: a dot lands in it. Everything else stays UNKNOWN.
  void buildGrid(const ScanView & scan)
  {
    Grid & g = grid_;
    const double res = std::max(0.02, p.grid_res);
    const int nx = std::max(1, static_cast<int>(std::ceil((std::max(0.0, p.grid_behind) + std::max(res, p.grid_ahead)) / res)));
    // Odd, so one row of cells is centered on the car's centerline (y = 0).
    const int ny = 2 * static_cast<int>(std::ceil(std::max(res, p.grid_half_width) / res)) + 1;
    const double x0 = -std::max(0.0, p.grid_behind);
    const double y0 = -ny * res / 2.0;
    const int n_beams = static_cast<int>(scan.ranges.size());
    const bool same = nx == g.nx && ny == g.ny && res == g.res && x0 == g.x0 && y0 == g.y0 &&
      n_beams == lut_beams_ && scan.angle_min == lut_angle_min_ && scan.angle_inc == lut_angle_inc_;
    if (!same) {
      g.nx = nx; g.ny = ny; g.res = res; g.x0 = x0; g.y0 = y0;
      lut_beams_ = n_beams; lut_angle_min_ = scan.angle_min; lut_angle_inc_ = scan.angle_inc;
      const std::size_t n = static_cast<std::size_t>(g.size());
      lut_beam_.assign(n, -1);
      lut_range_.assign(n, 0.0f);
      for (int i = 0; i < g.size(); ++i) {
        const double x = g.cx(i), y = g.cy(i);
        lut_range_[static_cast<std::size_t>(i)] = static_cast<float>(std::hypot(x, y));
        if (scan.angle_inc <= 0.0) continue;
        const int b = static_cast<int>(std::lround((std::atan2(y, x) - scan.angle_min) / scan.angle_inc));
        if (b >= 0 && b < n_beams) lut_beam_[static_cast<std::size_t>(i)] = b;
      }
    }
    const std::size_t n = static_cast<std::size_t>(g.size());
    g.state.assign(n, kUnknown);

    // What each beam hit. No return (inf / past range_max) = open out to range_max.
    hits_.resize(static_cast<std::size_t>(n_beams));
    for (int b = 0; b < n_beams; ++b) {
      const double r = scan.ranges[static_cast<std::size_t>(b)];
      double h = r;
      if (!std::isfinite(r) || r > scan.range_max) h = scan.range_max;
      else if (r < scan.range_min) h = scan.range_min;
      hits_[static_cast<std::size_t>(b)] = static_cast<float>(h);
    }
    const float half_cell = static_cast<float>(0.5 * res);
    for (std::size_t i = 0; i < n; ++i) {
      const int b = lut_beam_[i];
      if (b < 0) continue;
      float h = hits_[static_cast<std::size_t>(b)];
      if (b > 0) h = std::min(h, hits_[static_cast<std::size_t>(b - 1)]);
      if (b + 1 < n_beams) h = std::min(h, hits_[static_cast<std::size_t>(b + 1)]);
      if (lut_range_[i] < h - half_cell) g.state[i] = kFree;
    }
    // Dots, joined to the next beam's dot when they are close: far away, or
    // along a wall seen at a glancing angle, neighboring beams land up to half
    // a meter apart, and the wall would look like a dotted line. A gap the car
    // could use is never spanned by two neighboring beams (that would need a
    // range of ~70 m), so this only fills in surfaces.
    bool have_prev = false;
    double px = 0.0, py = 0.0;
    for (int b = 0; b < n_beams; ++b) {
      const double r = scan.ranges[static_cast<std::size_t>(b)];
      if (!std::isfinite(r) || r < scan.range_min || r > scan.range_max) { have_prev = false; continue; }
      const double a = scan.angle_min + b * scan.angle_inc;
      const double x = r * std::cos(a), y = r * std::sin(a);
      if (ownBody(x, y)) { have_prev = false; continue; }
      int i = 0;
      if (g.cellOf(x, y, i)) g.state[static_cast<std::size_t>(i)] = kOccupied;
      const double gap = std::hypot(x - px, y - py);
      if (have_prev && gap > res && gap <= p.join_gap) {
        const int steps = static_cast<int>(std::ceil(gap / (0.5 * res)));
        for (int k = 1; k < steps; ++k) {
          const double t = static_cast<double>(k) / steps;
          if (g.cellOf(px + t * (x - px), py + t * (y - py), i)) g.state[static_cast<std::size_t>(i)] = kOccupied;
        }
      }
      have_prev = true;
      px = x;
      py = y;
    }
    // The floor under the car: the LiDAR can't see it, but the car is sitting
    // on it, so it is free. The metal is poured from the rear axle in here.
    for (std::size_t i = 0; i < n; ++i) {
      if (g.state[i] != kOccupied && ownBody(g.cx(static_cast<int>(i)), g.cy(static_cast<int>(i)))) g.state[i] = kFree;
    }
  }

  bool ownBody(double x, double y) const
  {
    const double bx = x + p.lidar_to_rear_axle;
    return bx >= -rearOverhang() && bx <= frontLength() && std::abs(y) <= p.car_half_width;
  }

  // ==== 2. THICKNESS: exact Euclidean distance transform (Felzenszwalb & Huttenlocher) ========
  void distanceTransform()
  {
    Grid & g = grid_;
    const std::size_t n = static_cast<std::size_t>(g.size());
    constexpr double kInf = 1e20;
    const int longest = std::max(g.nx, g.ny);
    f_.resize(static_cast<std::size_t>(longest));
    d_.resize(static_cast<std::size_t>(longest));
    v_.resize(static_cast<std::size_t>(longest));
    z_.resize(static_cast<std::size_t>(longest) + 1);
    // Pass 1: distance to the dots. Pass 2: also to unseen cells ahead, i.e.
    // shadows behind things, where a surface we can't see yet (the top of a
    // box we're level with) may be.
    for (int pass = 0; pass < 2; ++pass) {
    dt_.assign(n, kInf);
    for (std::size_t i = 0; i < n; ++i) {
      if (g.state[i] == kOccupied || (pass == 1 && g.state[i] == kUnknown && g.cx(static_cast<int>(i)) > 0.0)) dt_[i] = 0.0;
    }
    for (int iy = 0; iy < g.ny; ++iy) {          // along x
      for (int ix = 0; ix < g.nx; ++ix) f_[static_cast<std::size_t>(ix)] = dt_[static_cast<std::size_t>(g.index(ix, iy))];
      dt1d(g.nx);
      for (int ix = 0; ix < g.nx; ++ix) dt_[static_cast<std::size_t>(g.index(ix, iy))] = d_[static_cast<std::size_t>(ix)];
    }
    for (int ix = 0; ix < g.nx; ++ix) {          // along y
      for (int iy = 0; iy < g.ny; ++iy) f_[static_cast<std::size_t>(iy)] = dt_[static_cast<std::size_t>(g.index(ix, iy))];
      dt1d(g.ny);
      for (int iy = 0; iy < g.ny; ++iy) dt_[static_cast<std::size_t>(g.index(ix, iy))] = d_[static_cast<std::size_t>(iy)];
    }
    std::vector<float> & out = pass == 0 ? g.clearance : g.wary;
    out.resize(n);
    for (std::size_t i = 0; i < n; ++i) {
      out[i] = static_cast<float>(dt_[i] >= kInf * 0.5 ? 1e3 : std::sqrt(dt_[i]) * g.res);
    }
    }
  }

  // Room to plan with at cell i: the room to the dots, but treat an unseen
  // cell ahead as if it might hold a surface shadow_slack m inside it.
  double roomAt(std::size_t i) const
  {
    return std::min(static_cast<double>(grid_.clearance[i]), grid_.wary[i] + p.shadow_slack);
  }

  // 1-D squared distance transform of f_[0..n) into d_[0..n): the lower
  // envelope of the parabolas (x - q)^2 + f(q).
  void dt1d(int n)
  {
    auto at = [this](int q) { return f_[static_cast<std::size_t>(q)] + static_cast<double>(q) * q; };
    int k = 0;
    v_[0] = 0;
    z_[0] = -std::numeric_limits<double>::infinity();
    z_[1] = std::numeric_limits<double>::infinity();
    for (int q = 1; q < n; ++q) {
      int vk = v_[static_cast<std::size_t>(k)];
      double s = (at(q) - at(vk)) / (2.0 * (q - vk));
      while (s <= z_[static_cast<std::size_t>(k)]) {   // z_[0] = -inf stops this at k = 0
        --k;
        vk = v_[static_cast<std::size_t>(k)];
        s = (at(q) - at(vk)) / (2.0 * (q - vk));
      }
      ++k;
      v_[static_cast<std::size_t>(k)] = q;
      z_[static_cast<std::size_t>(k)] = s;
      z_[static_cast<std::size_t>(k) + 1] = std::numeric_limits<double>::infinity();
    }
    k = 0;
    for (int q = 0; q < n; ++q) {
      while (z_[static_cast<std::size_t>(k) + 1] < q) ++k;
      const int vk = v_[static_cast<std::size_t>(k)];
      d_[static_cast<std::size_t>(q)] = static_cast<double>(q - vk) * (q - vk) + f_[static_cast<std::size_t>(vk)];
    }
  }

  // Room the car needs at cell i: its half width plus a margin that grows from
  // 0 at the car to `margin` over margin_ramp m.
  double need(int i, double margin) const
  {
    const double from_car = lut_range_[static_cast<std::size_t>(i)] - p.seed_distance;   // from the LiDAR
    const double ramp = std::clamp(from_car / std::max(0.05, p.margin_ramp), 0.0, 1.0);
    return p.car_half_width + margin * ramp;
  }

  // Could the car's centerline (with this margin) be here? Never behind the
  // rear axle: the car only drives forward through the cast.
  bool passable(int i, double margin) const
  {
    const Grid & g = grid_;
    const std::size_t u = static_cast<std::size_t>(i);
    if (g.state[u] != kFree) return false;
    if (g.cx(i) < -p.lidar_to_rear_axle) return false;
    return g.clearance[u] >= need(i, margin);
  }

  // ==== 3. POUR (Dijkstra). Returns how many cells the metal reached. =============================
  int pour()
  {
    Grid & g = grid_;
    const std::size_t n = static_cast<std::size_t>(g.size());
    g.cost.assign(n, std::numeric_limits<float>::infinity());
    g.parent.assign(n, -1);
    using Item = std::pair<float, int>;
    std::priority_queue<Item, std::vector<Item>, std::greater<Item>> open;
    // Pour at the rear axle, the point pure pursuit steers, so every path
    // starts where the car really is and can head off in any direction.
    int start = 0;
    if (g.cellOf(-p.lidar_to_rear_axle, 0.0, start)) {
      g.cost[static_cast<std::size_t>(start)] = 0.0f;
      open.push({0.0f, start});
    }
    const double cap = std::max(g.res, p.clear_cap);
    const int dx[8] = {1, -1, 0, 0, 1, 1, -1, -1};
    const int dy[8] = {0, 0, 1, -1, 1, -1, 1, -1};
    const double len[8] = {1, 1, 1, 1, std::sqrt(2.0), std::sqrt(2.0), std::sqrt(2.0), std::sqrt(2.0)};
    int reached = 0;
    while (!open.empty()) {
      const auto [c, i] = open.top();
      open.pop();
      if (c > g.cost[static_cast<std::size_t>(i)]) continue;
      ++reached;
      const int ix = i % g.nx, iy = i / g.nx;
      for (int k = 0; k < 8; ++k) {
        const int jx = ix + dx[k], jy = iy + dy[k];
        if (jx < 0 || jy < 0 || jx >= g.nx || jy >= g.ny) continue;
        const int j = g.index(jx, jy);
        if (!passable(j, p.fill_margin)) continue;
        // Faster in wide channels: a step costs its length x (cap / room), so
        // anything with cap of room costs just its length.
        const double room = std::clamp(roomAt(static_cast<std::size_t>(j)), 1e-3, cap);
        const float nc = c + static_cast<float>(len[k] * g.res * cap / room);
        if (nc < g.cost[static_cast<std::size_t>(j)]) {
          g.cost[static_cast<std::size_t>(j)] = nc;
          g.parent[static_cast<std::size_t>(j)] = i;
          open.push({nc, j});
        }
      }
    }
    return reached;
  }

  // ==== 4. EXITS =======================================================================================
  void findExits(double aim)
  {
    Grid & g = grid_;
    const std::size_t n = static_cast<std::size_t>(g.size());
    g.exit.assign(n, kNoExit);
    const int dx[4] = {1, -1, 0, 0};
    const int dy[4] = {0, 0, 1, -1};
    for (int i = 0; i < g.size(); ++i) {
      if (!g.filled(i)) continue;
      const int ix = i % g.nx, iy = i / g.nx;
      std::uint8_t kind = kNoExit;
      for (int k = 0; k < 4 && kind != kOpenExit; ++k) {
        const int jx = ix + dx[k], jy = iy + dy[k];
        if (jx < 0 || jy < 0 || jx >= g.nx || jy >= g.ny) { kind = kOpenExit; break; }  // the hallway goes on
        const int j = g.index(jx, jy);
        if (g.state[static_cast<std::size_t>(j)] != kUnknown) continue;
        const int b = lut_beam_[static_cast<std::size_t>(j)];
        if (b < 0) continue;  // outside the LiDAR's view (behind): not a way forward
        // Unknown because the beam found nothing (open space) or because something is in the way (shadow).
        kind = hits_[static_cast<std::size_t>(b)] >= range_max_ - 0.01 ? kOpenExit : kShadowExit;
      }
      g.exit[static_cast<std::size_t>(i)] = kind;
    }

    // Group touching exit cells into exits.
    exits_.clear();
    seen_.assign(n, 0);
    std::vector<int> stack;
    const double max_bearing = radians(p.exit_max_bearing_deg);
    for (int i = 0; i < g.size(); ++i) {
      if (g.exit[static_cast<std::size_t>(i)] == kNoExit || seen_[static_cast<std::size_t>(i)]) continue;
      Exit e;
      bool any_open = false;
      double best = -std::numeric_limits<double>::infinity();
      stack.assign(1, i);
      seen_[static_cast<std::size_t>(i)] = 1;
      while (!stack.empty()) {
        const int c = stack.back();
        stack.pop_back();
        ++e.size;
        any_open = any_open || g.exit[static_cast<std::size_t>(c)] == kOpenExit;
        // The exit's target cell: the one that gets furthest for the least
        // detour (a long shadow edge would otherwise be aimed at its near
        // end), in the middle of the opening (most room, counted up to
        // 2 x clear_cap so the middle of a ~2 m hallway still stands out).
        const double r = std::hypot(g.cx(c), g.cy(c));
        const double room = std::min(static_cast<double>(g.clearance[static_cast<std::size_t>(c)]), 2.0 * p.clear_cap);
        const double value = r - p.detour_weight * std::max(0.0, g.cost[static_cast<std::size_t>(c)] - r) + room;
        if (value > best) { best = value; e.cell = c; }
        const int cx = c % g.nx, cy = c / g.nx;
        for (int ddy = -1; ddy <= 1; ++ddy) {
          for (int ddx = -1; ddx <= 1; ++ddx) {
            const int jx = cx + ddx, jy = cy + ddy;
            if (jx < 0 || jy < 0 || jx >= g.nx || jy >= g.ny) continue;
            const int j = g.index(jx, jy);
            if (g.exit[static_cast<std::size_t>(j)] == kNoExit || seen_[static_cast<std::size_t>(j)]) continue;
            seen_[static_cast<std::size_t>(j)] = 1;
            stack.push_back(j);
          }
        }
      }
      e.x = g.cx(e.cell);
      e.y = g.cy(e.cell);
      e.reach = std::hypot(e.x, e.y);
      e.bearing = std::atan2(e.y, e.x);
      e.cost = g.cost[static_cast<std::size_t>(e.cell)];
      e.shadow = !any_open;
      const double off = std::abs(wrapAngle(e.bearing - aim));
      e.usable = e.size >= 2 && e.reach >= p.min_exit_distance && off <= max_bearing;
      e.score = e.reach - p.turn_weight * off - p.detour_weight * std::max(0.0, e.cost - e.reach) -
                (e.shadow ? p.shadow_exit_penalty : 0.0);
      exits_.push_back(e);
    }
    // Deep in a squeeze the boxes hide everything past a metre or two. If no
    // exit is min_exit_distance away, take nearer ones (the car then slows to
    // stop at the end of what it can see, and sees more as it creeps on).
    bool any = false;
    for (const Exit & e : exits_) any = any || e.usable;
    if (!any) {
      for (Exit & e : exits_) {
        const double off = std::abs(wrapAngle(e.bearing - aim));
        e.usable = e.size >= 2 && e.reach >= p.near_exit_distance && off <= max_bearing;
      }
    }
  }

  void chooseExit()
  {
    // The exit chosen last time, carried along with our own motion.
    double sx = 0.0, sy = 0.0;
    if (has_last_exit_) {
      const double c = std::cos(odom_th_), s = std::sin(odom_th_);
      const double lx = odom_x_ + p.lidar_to_rear_axle * c;
      const double ly = odom_y_ + p.lidar_to_rear_axle * s;
      const double dx = last_exit_x_ - lx, dy = last_exit_y_ - ly;
      sx = c * dx + s * dy;
      sy = -s * dx + c * dy;
    }
    chosen_ = -1;
    double best = -std::numeric_limits<double>::infinity();
    for (std::size_t k = 0; k < exits_.size(); ++k) {
      Exit & e = exits_[k];
      if (!e.usable) continue;
      if (has_last_exit_ && std::hypot(e.x - sx, e.y - sy) <= p.stick_radius) e.score += p.stick_bonus;
      if (e.score > best) { best = e.score; chosen_ = static_cast<int>(k); }
    }
    has_last_exit_ = chosen_ >= 0;
    if (has_last_exit_) {
      const Exit & e = exits_[static_cast<std::size_t>(chosen_)];
      const double c = std::cos(odom_th_), s = std::sin(odom_th_);
      const double lx = odom_x_ + p.lidar_to_rear_axle * c;
      const double ly = odom_y_ + p.lidar_to_rear_axle * s;
      last_exit_x_ = lx + c * e.x - s * e.y;
      last_exit_y_ = ly + s * e.x + c * e.y;
    }
  }

  // ==== 5. PATH ======================================================================================
  void tracePath(int exit_cell)
  {
    const Grid & g = grid_;
    for (int c = exit_cell; c >= 0; c = g.parent[static_cast<std::size_t>(c)]) {
      raw_path_.push_back({g.cx(c), g.cy(c)});
      if (raw_path_.size() > static_cast<std::size_t>(g.size())) break;  // can't happen; just in case
    }
    std::reverse(raw_path_.begin(), raw_path_.end());
  }

  // Is the straight line a -> b all FREE cells with at least `room` m to the
  // nearest obstacle?
  bool lineClear(const Point & a, const Point & b, double room) const
  {
    const Grid & g = grid_;
    const double length = std::hypot(b.x - a.x, b.y - a.y);
    const int steps = std::max(1, static_cast<int>(std::ceil(length / (0.5 * g.res))));
    for (int k = 0; k <= steps; ++k) {
      const double t = static_cast<double>(k) / steps;
      int i = 0;
      if (!g.cellOf(a.x + t * (b.x - a.x), a.y + t * (b.y - a.y), i)) return false;
      const std::size_t u = static_cast<std::size_t>(i);
      if (g.state[u] != kFree || roomAt(u) < room) return false;
    }
    return true;
  }

  // Pull the line taut: from each kept point, jump to the furthest point still in plain view.
  void pullTaut()
  {
    if (raw_path_.empty()) return;
    // Room the metal itself had at each point of its route.
    std::vector<double> had(raw_path_.size(), 0.0);
    for (std::size_t k = 0; k < raw_path_.size(); ++k) {
      int c = 0;
      if (grid_.cellOf(raw_path_[k].x, raw_path_[k].y, c)) had[k] = grid_.clearance[static_cast<std::size_t>(c)];
    }
    const double room = p.car_half_width + p.path_margin;
    taut_path_.push_back(raw_path_.front());
    std::size_t i = 0;
    while (i + 1 < raw_path_.size()) {
      std::size_t j = i + 1;
      // A shortcut may pass things as closely as the tightest point of the
      // stretch of route it replaces, but no closer (and never closer than
      // path_margin needs elsewhere). Through a squeeze narrower than
      // path_margin wants, the line can still straighten out, so the car isn't
      // asked to weave up into the wide part before it and back down again.
      double tight = std::min(had[i], had[j]);
      while (j + 1 < raw_path_.size()) {
        const double t2 = std::min(tight, had[j + 1]);
        if (!lineClear(raw_path_[i], raw_path_[j + 1], std::min(room, t2 - 0.5 * grid_.res))) break;
        tight = t2;
        ++j;
      }
      taut_path_.push_back(raw_path_[j]);
      i = j;
    }
  }

  // ==== 6. SIMULATED DRIVE: pure pursuit on the taut line ======================================
  // Fills `steps`; returns the steering pure pursuit asks for right now.
  // The most steering the tyres hold at speed v (|tan| <= grip * wheelbase / v^2).
  double gripSteer(double v) const
  {
    const double v2 = std::max(v * v, 1e-6);
    return std::min(p.max_steering, std::atan(std::max(0.0, p.grip) * std::max(0.01, p.wheelbase) / v2));
  }

  double simulate(const std::vector<Point> & path, double lookahead, double v, std::vector<Step> & steps) const
  {
    steps.clear();
    const double ds = std::max(0.01, p.rollout_step);
    const double wb = std::max(0.01, p.wheelbase);
    const double rate = std::max(0.0, p.steer_rate) / std::max(0.5, v) * ds;  // max wheel swing per step
    Step st{-p.lidar_to_rear_axle, 0.0, 0.0, std::clamp(last_cmd_steer_, -p.max_steering, p.max_steering),
            0.0, 0.0, 0.0};
    steps.push_back(st);
    double first = 0.0;
    bool have_first = false;
    std::size_t seg = 0;
    const Point & last = path.back();
    while (st.s < p.rollout_max) {
      if (std::hypot(last.x - st.x, last.y - st.y) < 0.15) break;   // got there
      // Look-ahead point: where the line first gets `lookahead` away from the rear axle.
      Point target = last;
      for (std::size_t j = seg; j + 1 < path.size(); ++j) {
        const Point & a = path[j];
        const Point & b = path[j + 1];
        if (std::hypot(b.x - st.x, b.y - st.y) < lookahead) continue;
        // Solve |a + t (b - a) - car| = lookahead for the t in [0, 1] furthest along.
        const double ex = b.x - a.x, ey = b.y - a.y;
        const double fx = a.x - st.x, fy = a.y - st.y;
        const double qa = ex * ex + ey * ey;
        const double qb = 2.0 * (fx * ex + fy * ey);
        const double qc = fx * fx + fy * fy - lookahead * lookahead;
        double t = 1.0;
        const double disc = qb * qb - 4.0 * qa * qc;
        if (qa > 1e-12 && disc >= 0.0) t = std::clamp((-qb + std::sqrt(disc)) / (2.0 * qa), 0.0, 1.0);
        target = {a.x + t * ex, a.y + t * ey};
        seg = j;
        break;
      }
      const double dx = target.x - st.x, dy = target.y - st.y;
      const double ld2 = std::max(1e-6, dx * dx + dy * dy);
      const double lateral = -std::sin(st.heading) * dx + std::cos(st.heading) * dy;
      // Grip: no sharper than the tyres hold at the speed we can be down to
      // by here (braking hard from v). Without this, a drive that swerves at
      // 5 m/s looks fine to the model and spins the real car.
      const double lim = gripSteer(std::sqrt(std::max(0.0, v * v - 2.0 * std::max(0.1, p.brake_decel) * st.s)));
      const double want = std::clamp(std::atan(2.0 * wb * lateral / ld2), -lim, lim);
      if (!have_first) { first = want; have_first = true; }
      st.steer = std::clamp(st.steer + std::clamp(want - st.steer, -rate, rate), -lim, lim);
      const double mid = st.heading + 0.5 * ds * std::tan(st.steer) / wb;
      st.x += ds * std::cos(mid);
      st.y += ds * std::sin(mid);
      st.heading += ds * std::tan(st.steer) / wb;
      st.s += ds;
      steps.push_back(st);
    }
    return first;
  }

  // Body test along the simulated drive (from gap_follow's ghostFree): how far
  // it gets before the body (+ hard margin) touches a dot. Also fills each
  // step's side clearance.
  // A dot that is ALREADY beside the car's line counts only on real contact (no
  // margin): we're passing it, not heading for it. Without this, squeezing past
  // a box with 5 cm to spare looks like a crash before the car has moved.
  double bodyFree(std::vector<Step> & steps)
  {
    const double rear = rearOverhang();
    const double front = frontLength() + p.front_margin;
    const double cap = std::max(0.0, p.clear_cap);
    const double reach = std::hypot(std::max(rear, front), p.car_half_width + std::max(p.hard_margin, cap)) + 1e-6;
    const double reach2 = reach * reach;
    // "Alongside": beside the car's current line (outside its width, inside the
    // margin), from the rear bumper to `alongside_ahead` m past the front one.
    alongside_.resize(points_.size());
    for (std::size_t j = 0; j < points_.size(); ++j) {
      const double bx0 = points_[j].x + p.lidar_to_rear_axle;
      const double side = std::abs(points_[j].y);
      alongside_[j] = bx0 >= -rearOverhang() && bx0 <= frontLength() + p.alongside_ahead &&
        side > p.car_half_width && side <= p.car_half_width + p.hard_margin + 0.02;
    }
    for (std::size_t k = 0; k < steps.size(); ++k) {
      Step & st = steps[k];
      const Pose g{st.x, st.y, std::cos(st.heading), std::sin(st.heading)};
      const double hard = p.car_half_width + std::min(p.hard_margin, p.margin_spread * st.s);
      double clearance = cap;
      for (std::size_t j = 0; j < points_.size(); ++j) {
        const Point & pt = points_[j];
        const double rx = pt.x - g.x;
        const double ry = pt.y - g.y;
        if (rx * rx + ry * ry > reach2) continue;
        const double bx = g.c * rx + g.s * ry;            // along the body
        if (bx < -rear || bx > front) continue;
        const double by = std::abs(-g.s * rx + g.c * ry); // sideways from its centerline
        if (by <= (alongside_[j] ? p.car_half_width : hard)) {
          contact_ = pt;
          return k == 0 ? 0.0 : steps[k - 1].s;
        }
        if (bx <= front - p.front_margin - 0.10) clearance = std::min(clearance, std::max(0.0, by - p.car_half_width));
      }
      st.clearance = clearance;
    }
    return steps.empty() ? 0.0 : steps.back().s;
  }

  // Remember the line we're about to drive, in the dead-reckoned frame.
  void commit()
  {
    const double c = std::cos(odom_th_), s = std::sin(odom_th_);
    const double lx = odom_x_ + p.lidar_to_rear_axle * c;
    const double ly = odom_y_ + p.lidar_to_rear_axle * s;
    committed_.clear();
    for (const Point & pt : taut_path_) committed_.push_back({lx + c * pt.x - s * pt.y, ly + s * pt.x + c * pt.y});
    commit_at_ = odom_dist_;
    has_commit_ = true;
  }

  // The committed line as seen from where we are now, starting level with the rear axle.
  void committedInView(std::vector<Point> & out) const
  {
    out.clear();
    const double c = std::cos(odom_th_), s = std::sin(odom_th_);
    const double lx = odom_x_ + p.lidar_to_rear_axle * c;
    const double ly = odom_y_ + p.lidar_to_rear_axle * s;
    std::vector<Point> view;
    for (const Point & q : committed_) {
      const double dx = q.x - lx, dy = q.y - ly;
      view.push_back({c * dx + s * dy, -s * dx + c * dy});
    }
    if (view.size() < 2) return;
    // Closest point on the line to the rear axle: drop what's behind it.
    const Point axle{-p.lidar_to_rear_axle, 0.0};
    double best = std::numeric_limits<double>::infinity();
    std::size_t seg = 0;
    Point foot = view.front();
    for (std::size_t j = 0; j + 1 < view.size(); ++j) {
      const double ex = view[j + 1].x - view[j].x, ey = view[j + 1].y - view[j].y;
      const double len2 = ex * ex + ey * ey;
      double t = len2 > 1e-12 ? ((axle.x - view[j].x) * ex + (axle.y - view[j].y) * ey) / len2 : 0.0;
      t = std::clamp(t, 0.0, 1.0);
      const Point f{view[j].x + t * ex, view[j].y + t * ey};
      const double d = std::hypot(f.x - axle.x, f.y - axle.y);
      if (d < best) { best = d; seg = j; foot = f; }
    }
    out.push_back(axle);
    if (std::hypot(foot.x - axle.x, foot.y - axle.y) > 0.02) out.push_back(foot);
    for (std::size_t j = seg + 1; j < view.size(); ++j) out.push_back(view[j]);
  }

  // ---- The rubber band: a smooth line laid in the cast ----------------------------------------
  // Lay a rubber band along the metal's route, pin it to the car (starting
  // along the car's heading, so the car can actually start down it) and to
  // the exit, and let it settle: it pulls itself straight, and is pushed away
  // from anything closer than car_half_width + band_margin. Through an S-bend
  // of boxes it settles into a smooth S that shares out the room, where the
  // taut line hugs one corner after another and asks for more steering than
  // the car has.
  void layBand()
  {
    band_path_.clear();
    if (raw_path_.size() < 2) return;
    const double step = std::max(grid_.res, p.band_spacing);
    // Pins: the rear axle, and a point straight ahead of it.
    band_path_.push_back({-p.lidar_to_rear_axle, 0.0});
    band_path_.push_back({-p.lidar_to_rear_axle + step, 0.0});
    // The route, every `step` m, from where it gets past the second pin.
    double since = 0.0;
    for (std::size_t k = 1; k < raw_path_.size(); ++k) {
      since += std::hypot(raw_path_[k].x - raw_path_[k - 1].x, raw_path_[k].y - raw_path_[k - 1].y);
      if (raw_path_[k].x <= band_path_[1].x + 0.5 * step && k + 1 < raw_path_.size()) continue;
      if (since >= step || k + 1 == raw_path_.size()) {
        band_path_.push_back(raw_path_[k]);
        since = 0.0;
      }
    }
    const std::size_t n = band_path_.size();
    if (n < 4) return;
    const double want = p.car_half_width + p.band_margin;
    const Grid & g = grid_;
    auto roomXY = [&](double x, double y) {
      int i = 0;
      if (!g.cellOf(x, y, i) || g.state[static_cast<std::size_t>(i)] != kFree) return 0.0;
      return roomAt(static_cast<std::size_t>(i));
    };
    for (int it = 0; it < p.band_iterations; ++it) {
      for (std::size_t k = 2; k + 1 < n; ++k) {
        Point & q = band_path_[k];
        double dx = p.band_smooth * (0.5 * (band_path_[k - 1].x + band_path_[k + 1].x) - q.x);
        double dy = p.band_smooth * (0.5 * (band_path_[k - 1].y + band_path_[k + 1].y) - q.y);
        const double r = roomXY(q.x, q.y);
        if (r < want) {
          // Push up the slope of the room (towards more of it).
          const double gx = roomXY(q.x + g.res, q.y) - roomXY(q.x - g.res, q.y);
          const double gy = roomXY(q.x, q.y + g.res) - roomXY(q.x, q.y - g.res);
          const double gl = std::hypot(gx, gy);
          if (gl > 1e-9) {
            dx += p.band_push * (want - r) * gx / gl;
            dy += p.band_push * (want - r) * gy / gl;
          }
        }
        const double nx = q.x + dx, ny = q.y + dy;
        // Never move a point anywhere the metal couldn't go.
        if (roomXY(nx, ny) >= std::min(r, p.car_half_width)) { q.x = nx; q.y = ny; }
      }
    }
  }

  // Try four look-ahead distances on each line; keep the drive that gets
  // furthest (ties: the earlier line, the longest look-ahead). With
  // `alternatives`, the lines are the rubber band and the taut line;
  // without, just taut_path_ (the line we're committed to).
  // The line moved sideways by d m (left +), fading in over its first 0.4 m
  // past the pins, held to 2 m, and fading out by 2.6 m.
  std::vector<Point> nudged(const std::vector<Point> & line, double d) const
  {
    std::vector<Point> out = line;
    double s = 0.0;
    for (std::size_t k = 2; k < line.size(); ++k) {
      s += std::hypot(line[k].x - line[k - 1].x, line[k].y - line[k - 1].y);
      const std::size_t a = k - 1, b = std::min(k + 1, line.size() - 1);
      const double tx = line[b].x - line[a].x, ty = line[b].y - line[a].y;
      const double tl = std::hypot(tx, ty);
      if (tl < 1e-9) continue;
      const double w = std::min({1.0, s / 0.4, std::max(0.0, (2.6 - s) / 0.6)});
      out[k].x -= d * w * ty / tl;
      out[k].y += d * w * tx / tl;
    }
    return out;
  }

  double bestRollout(double & steer, double & used_lookahead, bool alternatives)
  {
    const double v = std::max(speed_estimate_, p.min_speed);
    const double base = std::clamp(v * p.pp_lookahead_time, p.pp_lookahead_min,
                                   std::max(p.pp_lookahead_min, p.pp_lookahead_max));
    band_path_.clear();
    if (alternatives) layBand();
    // The lines to try: the band, then the band nudged sideways (a threading
    // move can come down to a few cm: the band shares out the room, but the
    // car's body swings as it turns), then the taut line.
    lines_.clear();
    if (band_path_.size() >= 2) {
      lines_.push_back(band_path_);
      for (int k = 1; k <= p.nudge_count && p.nudge > 0.0; ++k) {
        lines_.push_back(nudged(band_path_, k * p.nudge));
        lines_.push_back(nudged(band_path_, -k * p.nudge));
      }
    }
    lines_.push_back(taut_path_);
    double best_free = -1.0;
    bool best_whole = false;
    std::size_t best_line = 0;
    // Each line is driven a little past its end, straight on (line_extension
    // m). A line often ends at a shadow edge a metre away, just before a hard
    // turn we can't see yet: a drive that reaches that end pointing at a wall
    // isn't a good one, and the straight-on bit shows it up (the wall is seen).
    // The car is still only given the speed to stop where the line really ends.
    for (std::size_t line = 0; line < lines_.size() && !best_whole; ++line) {
      extended_ = lines_[line];
      const std::size_t m = extended_.size();
      if (m >= 2 && p.line_extension > 0.0) {
        const Point a = extended_[m - 2], b = extended_[m - 1];
        const double l = std::hypot(b.x - a.x, b.y - a.y);
        if (l > 1e-9) extended_.push_back({b.x + p.line_extension * (b.x - a.x) / l, b.y + p.line_extension * (b.y - a.y) / l});
      }
      const std::vector<Point> & path = extended_;
      for (const double f : {1.0, 0.7, 0.45, 0.3}) {
        const double look = std::max(0.25, base * f);
        const double want = simulate(path, look, v, trial_);
        const double free = bodyFree(trial_);
        const bool whole = !trial_.empty() && free >= trial_.back().s - 1e-9;
        if (free > best_free + 0.05) {
          best_free = free;
          rollout_ = trial_;
          steer = want;
          used_lookahead = look;
          best_line = line;
          best_whole = whole;
        }
        if (whole) break;   // drove the whole line without contact: no need to try tighter tracking
      }
    }
    if (best_line + 1 < lines_.size()) taut_path_ = lines_[best_line];   // drive (and commit to) that line
    reached_end_ = best_whole;
    // Only keep the poses up to the first contact.
    while (!rollout_.empty() && rollout_.back().s > best_free + 1e-9) rollout_.pop_back();
    // ... and plan to stop where the line itself ends (the closest pose to it).
    const Point & end = lines_[best_line].back();
    double end_s = best_free, closest = std::numeric_limits<double>::infinity();
    for (const Step & st : rollout_) {
      const double d = std::hypot(st.x - end.x, st.y - end.y);
      if (d < closest) { closest = d; end_s = st.s; }
    }
    return std::max(0.0, std::min(best_free, end_s + 0.15));
  }

  // ==== 7. SPEED along the simulated drive ===========================================================
  void speedProfile(double free)
  {
    if (rollout_.empty()) return;
    const double wb = std::max(0.01, p.wheelbase);
    const double stop_at = free - p.stop_buffer;
    for (Step & st : rollout_) {
      double v = p.max_speed;
      const double k = std::abs(std::tan(st.steer)) / wb;
      if (k > 1e-6) v = std::min(v, std::sqrt(std::max(0.0, p.lateral_accel) / k));
      v = std::min(v, p.narrow_speed + p.narrow_gain * std::max(0.0, st.clearance - p.narrow_offset));
      // Near full lock the simulated drive is only right at low speed (the
      // wheels take time to swing over, the tyres slip): a hairpin around a
      // box, with centimetres to spare, has to be taken slowly.
      if (std::abs(st.steer) >= p.lock_fraction * p.max_steering) v = std::min(v, p.lock_speed);
      if (st.s >= stop_at) v = 0.0;
      st.speed = std::max(0.0, v);
    }
    // Working back from the end: always able to slow down in time. The end of
    // the drive is the end of what we know, so be able to stop there too.
    double next = 0.0;
    for (std::size_t k = rollout_.size(); k-- > 0;) {
      const double ds = k + 1 < rollout_.size() ? rollout_[k + 1].s - rollout_[k].s : std::max(0.0, stop_at - rollout_[k].s);
      const double v = std::sqrt(next * next + 2.0 * std::max(0.1, p.brake_decel) * std::max(0.0, ds));
      rollout_[k].speed = std::min(rollout_[k].speed, v);
      next = rollout_[k].speed;
    }
  }

  // ==== Copied from gap_follow ============================================================================
  // LiDAR beams -> dots near enough to matter. Dots inside our own body are the car seeing itself.
  void collectPoints(const ScanView & scan, double length)
  {
    range_max_ = scan.range_max;
    points_.clear();
    const std::size_t skip = static_cast<std::size_t>(std::max(1, p.beam_skip));
    for (std::size_t i = 0; i < scan.ranges.size(); i += skip) {
      const double r = scan.ranges[i];
      if (!std::isfinite(r) || r < scan.range_min || r > scan.range_max) continue;
      if (r > length) continue;
      const double a = scan.angle_min + static_cast<double>(i) * scan.angle_inc;
      const Point pt{r * std::cos(a), r * std::sin(a)};
      if (!ownBody(pt.x, pt.y)) points_.push_back(pt);
    }
  }

  // Memory: track how the car moved (odometry if the node gives it, else
  // dead reckoning) and keep the nearby dots in that fixed frame, so a
  // back-up can be checked against what is now behind the car.
  void remember(double dt)
  {
    if (has_ext_pose_) {
      // Measured: the rear axle from the odometry frame's pose.
      const double c = std::cos(ext_yaw_), s = std::sin(ext_yaw_);
      const double ahead = p.odom_to_lidar - p.lidar_to_rear_axle;
      const double x = ext_x_ + ahead * c, y = ext_y_ + ahead * s;
      if (!ext_started_) {
        // Switching frames: what we remember in the old one is useless.
        memory_.clear();
        has_commit_ = false;
        has_last_exit_ = false;
        ext_started_ = true;
      } else {
        odom_dist_ += std::hypot(x - odom_x_, y - odom_y_);
      }
      odom_x_ = x;
      odom_y_ = y;
      odom_th_ = ext_yaw_;
    } else {
      // Dead-reckoned from what we told the car to do (drifts in hard turns:
      // the wheels lag the command).
      const double ds = speed_estimate_ * dt;
      odom_dist_ += std::abs(ds);
      odom_th_ += ds * std::tan(last_cmd_steer_) / std::max(0.01, p.wheelbase);
      odom_x_ += ds * std::cos(odom_th_);
      odom_y_ += ds * std::sin(odom_th_);
    }
    clock_ += dt;
    // Forget a dot once the car is memory_keep m from it. Not by time or by
    // distance driven: stuck in a corner, shuffling back and forth for a
    // minute, the car can't see what is behind it and must not forget it.
    if (clock_ - memory_swept_ >= 0.2) {
      memory_swept_ = clock_;
      const double keep2 = p.memory_keep * p.memory_keep;
      for (auto it = memory_.begin(); it != memory_.end();) {
        const double dx = it->second.x - odom_x_, dy = it->second.y - odom_y_;
        if (dx * dx + dy * dy > keep2) it = memory_.erase(it);
        else ++it;
      }
    }
    // One dot per 5 cm cell of the fixed frame (the newest).
    const double c = std::cos(odom_th_);
    const double s = std::sin(odom_th_);
    const double lx = odom_x_ + p.lidar_to_rear_axle * c;
    const double ly = odom_y_ + p.lidar_to_rear_axle * s;
    const double r2 = p.memory_radius * p.memory_radius;
    for (std::size_t i = 0; i < points_.size(); i += 2) {
      const Point & pt = points_[i];
      const double bx = pt.x + p.lidar_to_rear_axle;
      if (bx * bx + pt.y * pt.y > r2) continue;
      const double wx = lx + c * pt.x - s * pt.y, wy = ly + s * pt.x + c * pt.y;
      const auto kx = static_cast<std::int64_t>(std::floor(wx / 0.05));
      const auto ky = static_cast<std::int64_t>(std::floor(wy / 0.05));
      memory_[(kx << 32) ^ (ky & 0xffffffffLL)] = {wx, wy, clock_};
    }
  }

  // How far (up to 0.5 m) the car can back up with this steering before its
  // body reaches a dot, seen now or remembered.
  double reverseFree(double steer) const
  {
    std::vector<Point> check = points_;
    const double c = std::cos(odom_th_);
    const double s = std::sin(odom_th_);
    const double lx = odom_x_ + p.lidar_to_rear_axle * c;
    const double ly = odom_y_ + p.lidar_to_rear_axle * s;
    for (const auto & kv : memory_) {
      const Seen & m = kv.second;
      const double dx = m.x - lx;
      const double dy = m.y - ly;
      check.push_back({c * dx + s * dy, -s * dx + c * dy});
    }
    const double step = 0.05;
    const int steps = 10;
    const double rear = rearOverhang() + 0.05;
    const double front = frontLength();
    for (int k = 1; k <= steps; ++k) {
      const double distance = k * step;
      Pose g{-p.lidar_to_rear_axle - distance, 0.0, 1.0, 0.0};
      if (std::abs(steer) >= 1e-4) {
        const double radius = p.wheelbase / std::tan(std::abs(steer));
        const double phi = distance / radius;
        const double sign = steer > 0.0 ? 1.0 : -1.0;
        g = {-p.lidar_to_rear_axle - radius * std::sin(phi), sign * radius * (1.0 - std::cos(phi)),
             std::cos(-sign * phi), std::sin(-sign * phi)};
      }
      for (const Point & pt : check) {
        const double rx = pt.x - g.x;
        const double ry = pt.y - g.y;
        const double bx = g.c * rx + g.s * ry;
        if (bx < -rear || bx > front) continue;
        const double bx0 = pt.x + p.lidar_to_rear_axle;
        const bool alongside = bx0 >= -rearOverhang() && bx0 <= front;
        const double half = p.car_half_width + (alongside ? 0.0 : 0.03);
        if (std::abs(-g.s * rx + g.c * ry) <= half) return (k - 1) * step;
      }
    }
    return steps * step;
  }

  // Range toward angle_deg (0 = ahead, + = left): median of the beams within
  // +/- wall_beam_window_deg (Lab 3's noise fix).
  double medianRange(const ScanView & scan, double angle_deg) const
  {
    const int n = static_cast<int>(scan.ranges.size());
    if (n == 0 || scan.angle_inc <= 0.0) return scan.range_max;
    const double position = (radians(angle_deg) - scan.angle_min) / scan.angle_inc;
    const int idx = std::clamp(static_cast<int>(std::lround(position)), 0, n - 1);
    const int half = std::max(0, static_cast<int>(std::lround(radians(p.wall_beam_window_deg) / scan.angle_inc)));
    std::vector<double> window;
    for (int i = std::max(0, idx - half); i <= std::min(n - 1, idx + half); ++i) {
      const double r = scan.ranges[static_cast<std::size_t>(i)];
      if (!std::isfinite(r) || r > scan.range_max) window.push_back(scan.range_max);
      else window.push_back(std::max(r, scan.range_min));
    }
    auto middle = window.begin() + static_cast<std::ptrdiff_t>(window.size() / 2);
    std::nth_element(window.begin(), middle, window.end());
    return *middle;
  }

  // The wall's angle to the car (Lab 3's two-beam math). trusted = both beams on one wall.
  double wallAngle(const ScanView & scan, bool & trusted) const
  {
    const double theta = radians(std::clamp(p.wall_theta_deg, 10.0, 70.0));
    const double b = medianRange(scan, p.wall_side * 90.0);
    const double a = medianRange(scan, p.wall_side * (90.0 - degrees(theta)));
    const double alpha = std::atan2(a * std::cos(theta) - b, a * std::sin(theta));
    trusted = std::abs(alpha) <= radians(p.wall_max_angle_deg);
    return alpha;
  }

  // ---- State -------------------------------------------------------------------------------------
  Grid grid_;
  std::vector<int> lut_beam_;      // per cell: the beam that passes through it (-1 = outside the view)
  std::vector<float> lut_range_;   // per cell: distance from the LiDAR (m)
  int lut_beams_ = -1;
  double lut_angle_min_ = 0.0, lut_angle_inc_ = 0.0;
  double range_max_ = 0.0;
  std::vector<float> hits_;        // per beam: what it hit (m)
  std::vector<double> dt_, f_, d_, z_;
  std::vector<int> v_;
  std::vector<std::uint8_t> seen_;

  std::vector<Exit> exits_;
  int chosen_ = -1;
  bool has_last_exit_ = false;
  double last_exit_x_ = 0.0, last_exit_y_ = 0.0;   // dead-reckoned frame
  std::vector<Point> raw_path_, taut_path_;
  std::vector<Step> rollout_, trial_;
  std::vector<Point> band_path_;   // the rubber band laid along the metal's route
  std::vector<std::vector<Point>> lines_;   // the lines tried this plan
  std::vector<Point> extended_;             // one of them, driven on past its end
  Point contact_{0.0, 0.0};   // the dot the last simulated drive ran into   // the metal's own route, thinned out
  bool reached_end_ = false;   // the chosen drive got all the way along the line

  std::vector<Point> points_;
  std::vector<char> alongside_;   // per dot: already beside the car
  double lane_heading_ = 0.0;
  struct Seen { double x, y, t; };   // where (fixed frame), when (clock_)
  std::unordered_map<std::int64_t, Seen> memory_;   // by 5 cm cell
  double memory_swept_ = -1.0;   // clock_ when old dots were last dropped
  double ext_x_ = 0.0, ext_y_ = 0.0, ext_yaw_ = 0.0;   // measured pose (setPose)
  bool has_ext_pose_ = false, ext_started_ = false;
  double reverse_steer_ = 0.0;      // steering for a back-up that can't retrace our track ...
  bool reverse_override_ = false;   // ... when this is set
  double odom_x_ = 0.0, odom_y_ = 0.0, odom_th_ = 0.0;   // rear axle, dead-reckoned
  double odom_dist_ = 0.0;   // m driven in total (either way)
  std::vector<Point> committed_;   // the line we're driving, dead-reckoned frame
  bool has_commit_ = false;
  double commit_at_ = 0.0;   // odom_dist_ when we committed to it
  double clock_ = 0.0;
  double last_cmd_steer_ = 0.0;
  double last_speed_ = 0.0;
  double speed_estimate_ = 0.0;
  bool reversing_ = false;
  double reversed_ = 0.0;
  double reverse_target_ = 0.0;
  int blocked_ = 0;
  int stuck_streak_ = 0;
  double net_progress_ = 0.0;
  struct TrailStep { double steer, distance; };
  std::deque<TrailStep> trail_;
  double trail_length_ = 0.0;
};
}  // namespace gap_fill
