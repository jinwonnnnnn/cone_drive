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

// IMPLEMENTATION

ConeDrive::ConeDrive() : Node("cone_drive")
{
  cmd_pub_ = create_publisher<Command>("/cmd_vel", 10);
  scan_sub_ = create_subscription<Scan>(
    "/scan", rclcpp::SensorDataQoS(),
    [this](Scan::ConstSharedPtr msg) { on_scan(*msg); });

  timer_ = create_wall_timer(
    std::chrono::milliseconds(100),
    [this]() { watchdog(); });
}

void ConeDrive::stop()
{
  Command cmd;
  cmd.header.stamp = now();
  cmd_pub_->publish(cmd);
}

void ConeDrive::watchdog()
{
  if (Clock::now() - last_scan_ >
      std::chrono::milliseconds(500)) {
    stop();
  }
}

bool ConeDrive::obstacle_close(const Scan & scan) const
{
  for (std::size_t i = 0; i < scan.ranges.size(); ++i) {
    const double range = scan.ranges[i];
    if (!std::isfinite(range) || range < scan.range_min ||
        range > scan.range_max) {
      continue;
    }
    const double angle =
      scan.angle_min + i * scan.angle_increment;
    const double x = range * std::cos(angle);
    const double y = range * std::sin(angle);

    if (x > 0.0 && x < 0.20 && std::abs(y) < 0.11) {
      return true;
    }
  }
  return false;
}

std::vector<Point> ConeDrive::front_points(
  const Scan & scan) const
{
  std::vector<Point> points;
  for (std::size_t i = 0; i < scan.ranges.size(); ++i) {
    const double range = scan.ranges[i];
    if (!std::isfinite(range) || range < scan.range_min ||
        range > scan.range_max || range < 0.16 ||
        range > look_distance_) {
      continue;
    }

    const double angle =
      scan.angle_min + i * scan.angle_increment;
    const Point point{
      range * std::cos(angle), range * std::sin(angle)};

    if (point.x > 0.0) {
      points.push_back(point);
    }
  }

  std::sort(points.begin(), points.end(),
    [](const Point & left, const Point & right) {
      return std::atan2(left.y, left.x) <
             std::atan2(right.y, right.x);
    });
  return points;
}

std::optional<Point> ConeDrive::widest_gap_center(
  const std::vector<Point> & points) const
{
  std::optional<Point> target;
  double widest_gap = min_gap_;

  for (std::size_t i = 0; i + 1 < points.size(); ++i) {
    const Point & first = points[i];
    const Point & second = points[i + 1];
    const double gap = std::hypot(
      first.x - second.x, first.y - second.y);

    if (gap > widest_gap) {
      widest_gap = gap;
      target = Point{
        (first.x + second.x) / 2.0,
        (first.y + second.y) / 2.0};
    }
  }
  return target;
}

void ConeDrive::on_scan(const Scan & scan)
{
  last_scan_ = Clock::now();
  const auto points = front_points(scan);
  const auto target = widest_gap_center(points);

  if (!target || obstacle_close(scan)) {
    stop();
    RCLCPP_INFO_THROTTLE(
      get_logger(), *get_clock(), 1000,
      "STOP: no valid gap or obstacle");
    return;
  }

  const double heading = std::atan2(target->y, target->x);
  Command cmd;
  cmd.header.stamp = now();
  cmd.twist.linear.x =
    speed_ / (1.0 + 2.0 * std::abs(heading));
  cmd.twist.angular.z =
    std::clamp(kp_ * heading, -0.8, 0.8);

  cmd_pub_->publish(cmd);
  RCLCPP_INFO_THROTTLE(
    get_logger(), *get_clock(), 1000,
    "points=%zu heading=%.2f v=%.2f w=%.2f",
    points.size(), heading,
    cmd.twist.linear.x, cmd.twist.angular.z);
}

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<ConeDrive>());
  rclcpp::shutdown();
  return 0;
}
