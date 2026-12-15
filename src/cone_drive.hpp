#pragma once

#include <algorithm>
#include <chrono>
#include <cmath>
#include <memory>
#include <optional>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "geometry_msgs/msg/twist_stamped.hpp"

struct Point
{
  double x;
  double y;
};

class ConeDrive : public rclcpp::Node
{
public:
  ConeDrive();

private:
  using Scan = sensor_msgs::msg::LaserScan;
  using Command = geometry_msgs::msg::TwistStamped;
  using Clock = std::chrono::steady_clock;

  const double look_distance_ = 0.65;
  const double min_gap_ = 0.25;
  const double speed_ = 0.05;
  const double kp_ = 1.2;

  Clock::time_point last_scan_ = Clock::now();

  void on_scan(const Scan & scan);
  void stop();
  void watchdog();
  bool obstacle_close(const Scan & scan) const;
  std::vector<Point> front_points(const Scan & scan) const;
  std::optional<Point> widest_gap_center(
    const std::vector<Point> & points) const;

  rclcpp::Subscription<Scan>::SharedPtr scan_sub_;
  rclcpp::Publisher<Command>::SharedPtr cmd_pub_;
  rclcpp::TimerBase::SharedPtr timer_;
};
