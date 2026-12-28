// gap_fill_node.cpp
// ROS wrapper for the gap_fill planner (include/gap_fill/gap_fill_core.hpp,
// which explains the algorithm): /scan in, /drive out, plus what to look at
// in Foxglove:
//   /gap_fill/cast     nav_msgs/OccupancyGrid: the solid cast. Dark = the metal
//                      got there cheaply, light = it had to squeeze or go round;
//                      black = walls; unfilled free space = 0; unknown = -1.
//   /gap_fill/markers  exits (green = usable, grey = not), the chosen exit
//                      (magenta), the line traced back through the cast
//                      (yellow), the taut line (orange), the simulated drive
//                      (cyan) and the car's body where that drive stops.
// Modeled on gap_follow's ReactiveFollowGap node (parameters, live updates,
// timing report).

#include <algorithm>
#include <atomic>
#include <cstdint>
#include <chrono>
#include <cmath>
#include <memory>
#include <cstdio>
#include <string>
#include <vector>

#include "ackermann_msgs/msg/ackermann_drive_stamped.hpp"
#include "gap_fill/gap_fill_core.hpp"
#include "geometry_msgs/msg/point.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rcl_interfaces/msg/set_parameters_result.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "visualization_msgs/msg/marker.hpp"
#include "visualization_msgs/msg/marker_array.hpp"

class GapFillNode : public rclcpp::Node
{
public:
  GapFillNode() : Node("gap_fill_node")
  {
    gap_fill::Params & p = planner_.p;
    for (const gap_fill::ParamRef & ref : gap_fill::doubleParams()) {
      p.*(ref.field) = declare_parameter<double>(ref.name, p.*(ref.field));
    }
    p.back_up = declare_parameter<bool>("back_up", p.back_up);
    p.use_wall = declare_parameter<bool>("use_wall", p.use_wall);
    setWallSide(declare_parameter<std::string>("wall_side", "right"));
    p.beam_skip = static_cast<int>(declare_parameter<int>("beam_skip", p.beam_skip));
    p.blocked_plans = static_cast<int>(declare_parameter<int>("blocked_plans", p.blocked_plans));
    p.band_iterations = static_cast<int>(declare_parameter<int>("band_iterations", p.band_iterations));
    p.nudge_count = static_cast<int>(declare_parameter<int>("nudge_count", p.nudge_count));
    // The simulator sends scans far faster than a real LiDAR; plan at this rate.
    plan_rate_hz_ = declare_parameter<double>("plan_rate_hz", 50.0);
    // Optional: append every plan's time to this CSV file (for measuring).
    const std::string timing_log = declare_parameter<std::string>("timing_log", "");
    if (!timing_log.empty()) {
      timing_file_ = std::fopen(timing_log.c_str(), "a");
      if (timing_file_ && std::ftell(timing_file_) == 0) std::fprintf(timing_file_, "plan_ms,callback_ms,mode\n");
    }
    // The cast is ~30k cells: send it less often than we plan.
    cast_rate_hz_ = declare_parameter<double>("cast_rate_hz", 10.0);

    param_cb_ = add_on_set_parameters_callback(
      std::bind(&GapFillNode::onParams, this, std::placeholders::_1));

    drive_pub_ = create_publisher<ackermann_msgs::msg::AckermannDriveStamped>("/drive", 10);
    marker_pub_ = create_publisher<visualization_msgs::msg::MarkerArray>("/gap_fill/markers", 10);
    cast_pub_ = create_publisher<nav_msgs::msg::OccupancyGrid>("/gap_fill/cast", 1);
    scan_sub_ = create_subscription<sensor_msgs::msg::LaserScan>(
      "/scan", 10, std::bind(&GapFillNode::onScan, this, std::placeholders::_1));
    // Odometry places the dots we remember (for checking back-ups) and the
    // line we're committed to. Empty: dead-reckon from our own commands
    // instead (drifts in hard turns). The real car publishes /odom.
    const std::string odom_topic = declare_parameter<std::string>("odom_topic", "/ego_racecar/odom");
    if (!odom_topic.empty()) {
      odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
        odom_topic, 10, [this](const nav_msgs::msg::Odometry::SharedPtr m) {
          const auto & q = m->pose.pose.orientation;
          odom_yaw_ = std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z));
          odom_x_ = m->pose.pose.position.x;
          odom_y_ = m->pose.pose.position.y;
          have_odom_ = true;
        });
    }

    // Watchdog: no scan for scan_timeout s (LiDAR or link down): we're
    // driving blind on our last command, so stop.
    scan_timeout_ = declare_parameter<double>("scan_timeout", 0.15);
    // Its own thread (callback group), so it fires even if a plan hangs.
    watchdog_group_ = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    watchdog_ = create_wall_timer(std::chrono::milliseconds(20), [this]() {
      if (!have_scan_ || scan_timeout_ <= 0.0) return;
      const double quiet = 1e-9 * static_cast<double>(
        std::chrono::steady_clock::now().time_since_epoch().count() - last_scan_ns_.load());
      if (quiet < scan_timeout_) return;
      ackermann_msgs::msg::AckermannDriveStamped stop;
      stop.header.stamp = now();
      drive_pub_->publish(stop);
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1000, "No scan for %.2f s: stopping", quiet);
    }, watchdog_group_);

    RCLCPP_INFO(get_logger(),
      "Gap-fill planner: %.0f x %.0f m grid at %.0f cm, car %.2f m wide + %.2f m metal margin, "
      "speed %.1f-%.1f m/s, back-up %s",
      p.grid_ahead + p.grid_behind, 2.0 * p.grid_half_width, 100.0 * p.grid_res,
      2.0 * p.car_half_width, p.fill_margin, p.min_speed, p.max_speed, p.back_up ? "ON" : "OFF");
  }

private:
  void setWallSide(const std::string & side)
  {
    if (side != "right" && side != "left") {
      RCLCPP_WARN(get_logger(), "wall_side must be \"right\" or \"left\"; using right");
    }
    planner_.p.wall_side = (side == "left") ? 1.0 : -1.0;
  }

  // Live tuning: `ros2 param set /gap_fill_node <name> <value>` while driving.
  rcl_interfaces::msg::SetParametersResult onParams(const std::vector<rclcpp::Parameter> & params)
  {
    rcl_interfaces::msg::SetParametersResult result;
    result.successful = true;
    gap_fill::Params & p = planner_.p;
    for (const auto & param : params) {
      const std::string & n = param.get_name();
      if (n == "back_up" || n == "use_wall") {
        if (param.get_type() == rclcpp::ParameterType::PARAMETER_BOOL) {
          (n == "back_up" ? p.back_up : p.use_wall) = param.as_bool();
          RCLCPP_INFO(get_logger(), "Live update: %s = %s", n.c_str(), param.as_bool() ? "true" : "false");
        }
        continue;
      }
      if (n == "wall_side") {
        if (param.get_type() == rclcpp::ParameterType::PARAMETER_STRING) {
          setWallSide(param.as_string());
          RCLCPP_INFO(get_logger(), "Live update: wall_side = %s", p.wall_side < 0.0 ? "right" : "left");
        }
        continue;
      }
      if (n == "beam_skip" || n == "blocked_plans" || n == "band_iterations" || n == "nudge_count") {
        if (param.get_type() == rclcpp::ParameterType::PARAMETER_INTEGER) {
          int & target = n == "beam_skip" ? p.beam_skip : n == "blocked_plans" ? p.blocked_plans : n == "nudge_count" ? p.nudge_count : p.band_iterations;
          target = static_cast<int>(param.as_int());
          RCLCPP_INFO(get_logger(), "Live update: %s = %ld", n.c_str(), param.as_int());
        }
        continue;
      }
      double * target = n == "plan_rate_hz" ? &plan_rate_hz_ : n == "cast_rate_hz" ? &cast_rate_hz_ : nullptr;
      for (const gap_fill::ParamRef & ref : gap_fill::doubleParams()) {
        if (n == ref.name) target = &(p.*(ref.field));
      }
      if (!target) continue;
      if (param.get_type() != rclcpp::ParameterType::PARAMETER_DOUBLE) {
        result.successful = false;
        result.reason = n + " needs a decimal value, e.g. 2.0 instead of 2";
        return result;
      }
      *target = param.as_double();
      RCLCPP_INFO(get_logger(), "Live update: %s = %.3f", n.c_str(), *target);
    }
    return result;
  }

  void onScan(const sensor_msgs::msg::LaserScan & scan)
  {
    if (scan.ranges.empty() || !(scan.angle_increment > 0.0)) return;
    last_scan_ns_ = std::chrono::steady_clock::now().time_since_epoch().count();
    have_scan_ = true;

    // Plan at plan_rate_hz; the last command stays in effect in between.
    const rclcpp::Time stamp(scan.header.stamp);
    double dt = 1.0 / std::max(1.0, plan_rate_hz_);
    if (has_last_plan_) {
      const double since = (stamp - last_plan_).seconds();
      if (since >= 0.0 && since < 0.9 * dt) return;
      if (since > 0.0 && since < 0.5) dt = since;
    }
    last_plan_ = stamp;
    has_last_plan_ = true;

    const gap_fill::ScanView view{scan.ranges, scan.angle_min, scan.angle_increment,
                                  scan.range_min, scan.range_max};
    const double speed_before = planner_.lastSpeed();
    const auto plan_start = std::chrono::steady_clock::now();
    if (have_odom_) planner_.setPose(odom_x_, odom_y_, odom_yaw_);
    const gap_fill::Output out = planner_.plan(view, dt);
    const double plan_ms = std::chrono::duration<double, std::milli>(
      std::chrono::steady_clock::now() - plan_start).count();
    recordPlanTime(plan_ms);
    // With timing_log: one row per plan, written when the callback ends
    // (callback_ms adds publishing the command, markers and so on).
    struct TimingRow
    {
      std::FILE * f;
      std::chrono::steady_clock::time_point t0;
      double plan_ms;
      const char * mode;
      ~TimingRow()
      {
        if (!f) return;
        const double total = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
        std::fprintf(f, "%.4f,%.4f,%s\n", plan_ms, total, mode);
      }
    } timing_row{timing_file_, plan_start, plan_ms, out.mode};
    if (plan_ms > 30.0) {
      RCLCPP_WARN(get_logger(), "Slow plan: %.1f ms (mode %s, %d cells filled)", plan_ms, out.mode, out.filled);
    }

    ackermann_msgs::msg::AckermannDriveStamped command;
    command.header = scan.header;
    command.drive.steering_angle = static_cast<float>(out.steer);
    command.drive.speed = static_cast<float>(out.speed);
    drive_pub_->publish(command);

    if (out.started_reverse) {
      RCLCPP_WARN(get_logger(), "No way forward: stopping, then backing up %.2f m the way we came",
        out.reverse_target);
    }
    if (out.boxed_in) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1000,
        "Boxed in: no way forward%s", planner_.p.back_up ? " and no room to back up" : "");
    }
    if (out.reversing) {
      RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 500,
        "BACKING UP | steer=%+.3f | speed=%.2f", out.steer, out.speed);
      return;
    }

    publishMarkers(scan);
    const double since_cast = (stamp - last_cast_).seconds();
    if (!has_last_cast_ || since_cast < 0.0 || since_cast >= 1.0 / std::max(0.1, cast_rate_hz_)) {
      publishCast(scan);
      last_cast_ = stamp;
      has_last_cast_ = true;
    }

    RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 500,
      "%s | hallway %+.0f deg | %d cells filled, %d exits | drive gets %.2f m (look-ahead %.2f) | "
      "steer=%+.3f | speed=%.2f (was %.2f) | plan %.2f ms "
      "(last %d plans: avg %.2f, worst %.2f; worst ever %.2f; budget %.0f ms)",
      out.mode, gap_fill::degrees(out.aim), out.filled, out.exits, out.free, out.lookahead,
      out.steer, out.speed, speed_before, plan_ms,
      kTimingWindow, window_avg_ms_, window_worst_ms_, worst_ever_ms_,
      1000.0 / std::max(1.0, plan_rate_hz_));
  }

  // ---- Foxglove -------------------------------------------------------------------------------
  void publishCast(const sensor_msgs::msg::LaserScan & scan)
  {
    const gap_fill::Grid & g = planner_.grid();
    if (g.size() == 0 || g.cost.size() != static_cast<std::size_t>(g.size())) return;
    nav_msgs::msg::OccupancyGrid msg;
    msg.header = scan.header;
    msg.info.map_load_time = scan.header.stamp;
    msg.info.resolution = static_cast<float>(g.res);
    msg.info.width = static_cast<std::uint32_t>(g.nx);
    msg.info.height = static_cast<std::uint32_t>(g.ny);
    msg.info.origin.position.x = g.x0;
    msg.info.origin.position.y = g.y0;
    msg.info.origin.orientation.w = 1.0;
    float most = 1e-3f;
    for (int i = 0; i < g.size(); ++i) {
      if (g.filled(i)) most = std::max(most, g.cost[static_cast<std::size_t>(i)]);
    }
    msg.data.resize(static_cast<std::size_t>(g.size()));
    for (int i = 0; i < g.size(); ++i) {
      const std::size_t u = static_cast<std::size_t>(i);
      std::int8_t v = -1;
      if (g.state[u] == gap_fill::kOccupied) v = 100;
      else if (g.filled(i)) v = static_cast<std::int8_t>(20 + std::lround(60.0 * g.cost[u] / most));
      else if (g.state[u] == gap_fill::kFree) v = 0;
      msg.data[u] = v;
    }
    cast_pub_->publish(msg);
  }

  static geometry_msgs::msg::Point point(double x, double y)
  {
    geometry_msgs::msg::Point pt;
    pt.x = x;
    pt.y = y;
    return pt;
  }

  visualization_msgs::msg::Marker marker(const sensor_msgs::msg::LaserScan & scan, int id, int type,
    float r, float g, float b, double scale) const
  {
    visualization_msgs::msg::Marker m;
    m.header = scan.header;
    m.ns = "gap_fill";
    m.id = id;
    m.type = type;
    m.action = visualization_msgs::msg::Marker::ADD;
    m.pose.orientation.w = 1.0;
    m.scale.x = scale;
    m.scale.y = scale;
    m.scale.z = scale;
    m.color.r = r;
    m.color.g = g;
    m.color.b = b;
    m.color.a = 1.0f;
    m.lifetime = rclcpp::Duration::from_seconds(0.25);
    return m;
  }

  void publishMarkers(const sensor_msgs::msg::LaserScan & scan)
  {
    using visualization_msgs::msg::Marker;
    visualization_msgs::msg::MarkerArray markers;

    auto raw = marker(scan, 0, Marker::LINE_STRIP, 1.0f, 1.0f, 0.0f, 0.015);
    for (const auto & pt : planner_.rawPath()) raw.points.push_back(point(pt.x, pt.y));
    auto taut = marker(scan, 1, Marker::LINE_STRIP, 1.0f, 0.6f, 0.0f, 0.03);
    for (const auto & pt : planner_.tautPath()) taut.points.push_back(point(pt.x, pt.y));
    // The simulated drive, drawn at the front bumper like gap_follow's ghost path.
    const gap_fill::Params & p = planner_.p;
    const double front = planner_.frontLength();
    auto drive = marker(scan, 2, Marker::LINE_STRIP, 0.0f, 1.0f, 1.0f, 0.02);
    for (const auto & st : planner_.rollout()) {
      drive.points.push_back(point(st.x + front * std::cos(st.heading), st.y + front * std::sin(st.heading)));
    }
    auto box = marker(scan, 3, Marker::LINE_STRIP, 0.0f, 1.0f, 1.0f, 0.02);
    if (!planner_.rollout().empty()) {
      const auto & st = planner_.rollout().back();
      const double c = std::cos(st.heading), s = std::sin(st.heading);
      const double rear = -planner_.rearOverhang();
      const double w = p.car_half_width;
      const double corners[5][2] = {{front, w}, {front, -w}, {rear, -w}, {rear, w}, {front, w}};
      for (const auto & k : corners) box.points.push_back(point(st.x + k[0] * c - k[1] * s, st.y + k[0] * s + k[1] * c));
    }
    auto usable = marker(scan, 4, Marker::POINTS, 0.0f, 1.0f, 0.0f, 0.12);
    auto unusable = marker(scan, 5, Marker::POINTS, 0.5f, 0.5f, 0.5f, 0.08);
    auto chosen = marker(scan, 6, Marker::SPHERE, 1.0f, 0.0f, 1.0f, 0.25);
    const auto & exits = planner_.exits();
    for (std::size_t k = 0; k < exits.size(); ++k) {
      (exits[k].usable ? usable : unusable).points.push_back(point(exits[k].x, exits[k].y));
    }
    if (planner_.chosenExit() >= 0) {
      const auto & e = exits[static_cast<std::size_t>(planner_.chosenExit())];
      chosen.pose.position = point(e.x, e.y);
    } else {
      chosen.action = Marker::DELETE;
    }
    // An empty LINE_STRIP/POINTS marker is invalid: delete it instead.
    for (Marker * m : {&raw, &taut, &drive, &box, &usable, &unusable}) {
      if (m->points.size() < (m->type == Marker::POINTS ? 1u : 2u)) {
        m->action = Marker::DELETE;
        m->points.clear();
      }
      markers.markers.push_back(*m);
    }
    markers.markers.push_back(chosen);
    marker_pub_->publish(markers);
  }

  // Keep the average and worst planning time over each block of
  // kTimingWindow plans (about one second), plus the worst ever seen (from gap_follow).
  void recordPlanTime(double ms)
  {
    sum_ms_ += ms;
    block_worst_ms_ = std::max(block_worst_ms_, ms);
    worst_ever_ms_ = std::max(worst_ever_ms_, ms);
    if (++block_count_ >= kTimingWindow) {
      window_avg_ms_ = sum_ms_ / block_count_;
      window_worst_ms_ = block_worst_ms_;
      sum_ms_ = 0.0;
      block_worst_ms_ = 0.0;
      block_count_ = 0;
    }
  }

  gap_fill::Planner planner_;
  std::FILE * timing_file_ = nullptr;   // timing_log, if set

public:
  ~GapFillNode() override
  {
    if (timing_file_) std::fclose(timing_file_);
  }

private:
  double plan_rate_hz_ = 50.0;
  double cast_rate_hz_ = 10.0;
  rclcpp::Time last_plan_{0, 0, RCL_ROS_TIME};
  bool has_last_plan_ = false;
  rclcpp::Time last_cast_{0, 0, RCL_ROS_TIME};
  bool has_last_cast_ = false;

  static constexpr int kTimingWindow = 50;
  double sum_ms_ = 0.0, block_worst_ms_ = 0.0;
  int block_count_ = 0;
  double window_avg_ms_ = 0.0, window_worst_ms_ = 0.0, worst_ever_ms_ = 0.0;

  rclcpp::Publisher<ackermann_msgs::msg::AckermannDriveStamped>::SharedPtr drive_pub_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr marker_pub_;
  rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr cast_pub_;
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::CallbackGroup::SharedPtr watchdog_group_;
  rclcpp::TimerBase::SharedPtr watchdog_;
  std::atomic<std::int64_t> last_scan_ns_{0};   // steady clock, when the last scan came in
  std::atomic<bool> have_scan_{false};
  double scan_timeout_ = 0.15;
  double odom_x_ = 0.0, odom_y_ = 0.0, odom_yaw_ = 0.0;
  bool have_odom_ = false;
  OnSetParametersCallbackHandle::SharedPtr param_cb_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  // Two threads: the scan/odometry/parameter callbacks share one (they never
  // run at the same time), the scan watchdog has the other.
  rclcpp::executors::MultiThreadedExecutor executor(rclcpp::ExecutorOptions(), 2);
  auto node = std::make_shared<GapFillNode>();
  executor.add_node(node);
  executor.spin();
  rclcpp::shutdown();
  return 0;
}
