// 26회 cone_drive — 앞쪽 가까운 점만 보고, 가장 크게 벌어진 틈의 가운데로 간다. 프로젝트의 출발점이 되는 최소한의 코드
#include <algorithm>
#include <cmath>
#include <memory>
#include <optional>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "geometry_msgs/msg/twist_stamped.hpp"

// 평면 위의 점 하나 (m). x 는 앞, y 는 왼쪽 (25회)
struct Point
{
  double x;
  double y;
};

class ConeDrive : public rclcpp::Node
{
public:
  ConeDrive()
  : Node("cone_drive")
  {
    scan_sub_ = this->create_subscription<sensor_msgs::msg::LaserScan>(
      "/scan", rclcpp::SensorDataQoS(),
      [this](sensor_msgs::msg::LaserScan::ConstSharedPtr msg) { on_scan(*msg); });
    cmd_pub_ = this->create_publisher<geometry_msgs::msg::TwistStamped>("/cmd_vel", 10);
  }

private:
  // 트랙 앞에서 맞춰 볼 숫자 — 여기서 고치고 다시 빌드한다
  const double look_distance_ = 0.50;   // 이보다 가까운 점만 본다 (m)
  const double min_gap_ = 0.10;         // 이웃한 두 점이 이보다 벌어져야 틈으로 본다 (m)
  const double speed_ = 0.05;           // 직진 속도 (m/s)
  const double kp_ = 1.0;               // 틀어진 각(rad)에 곱해 회전 속도(rad/s)로 만든다

  // 스캔 한 장마다 — 앞쪽 가까운 점 → 가장 큰 틈의 가운데 → 속도 명령
  void on_scan(const sensor_msgs::msg::LaserScan & scan)
  {
    const std::vector<Point> points = front_points(scan);
    const std::optional<Point> target = widest_gap_center(points);

    geometry_msgs::msg::TwistStamped cmd;        // 처음엔 전부 0
    cmd.header.stamp = this->now();
    cmd.twist.linear.x = target ? speed_ : 0.0;                 // 틈이 없으면 돌지 않고 곧장 간다
    double heading = 0.0;
    if (target) {
      heading = std::atan2(target->y, target->x);                       // 틈의 가운데가 틀어진 각. 왼쪽이 +
      cmd.twist.angular.z = kp_ * heading;
    }
    cmd_pub_->publish(cmd);

    // 스캔 시각은 스캔에 찍힌 시각이다 — bag 을 다시 돌려도 같은 스캔이면 같은 시각이 찍힌다 (⑥절)
    RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 1000,
                         "스캔 시각 %.2f · 점 %zu개 · %s · 틀어진 각 %.1f도 · 보낸 속도 %.2f m/s, %.2f rad/s",
                         rclcpp::Time(scan.header.stamp).seconds(), points.size(),
                         target ? "틈을 찾았다" : "틈이 없다", heading * 180.0 / M_PI,
                         cmd.twist.linear.x, cmd.twist.angular.z);
  }

  // (1) 앞쪽 반(x > 0)에서 look_distance 안의 점만 모아, 오른쪽(−90도)부터 왼쪽(+90도)까지 각도 순서로 세운다
  std::vector<Point> front_points(const sensor_msgs::msg::LaserScan & scan) const
  {
    std::vector<Point> points;
    for (std::size_t i = 0; i < scan.ranges.size(); ++i) {
      const double r = scan.ranges[i];
      if (!std::isfinite(r) || r < 0.16 || r > look_distance_) {
        continue;                                // NaN · inf 이거나, 사양보다 가깝거나(24회), 멀다
      }
      const double theta = scan.angle_min + i * scan.angle_increment;
      const Point p{r * std::cos(theta), r * std::sin(theta)};
      if (p.x > 0.0) {
        points.push_back(p);                     // 로봇 앞쪽 반만
      }
    }
    // 배열은 정면(0도)에서 시작해 왼쪽으로 돈다 — 앞쪽 반이 배열의 앞과 뒤로 갈려 있으므로 각도 순서로 다시 세운다
    std::sort(points.begin(), points.end(), [](const Point & a, const Point & b) {
      return std::atan2(a.y, a.x) < std::atan2(b.y, b.x);
    });
    return points;
  }

  // (2) 이웃한 두 점 사이가 가장 크게 벌어진 곳의 가운데. min_gap 보다 넓은 틈이 없으면 비어 있다
  std::optional<Point> widest_gap_center(const std::vector<Point> & points) const
  {
    std::optional<Point> center;
    double widest = min_gap_;
    for (std::size_t i = 0; i + 1 < points.size(); ++i) {
      const Point & a = points[i];
      const Point & b = points[i + 1];
      const double gap = std::hypot(a.x - b.x, a.y - b.y);    // 두 점 사이의 거리 (25회)
      if (gap > widest) {
        widest = gap;
        center = Point{(a.x + b.x) / 2.0, (a.y + b.y) / 2.0};
      }
    }
    return center;
  }

  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;
  rclcpp::Publisher<geometry_msgs::msg::TwistStamped>::SharedPtr cmd_pub_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<ConeDrive>());
  rclcpp::shutdown();
  return 0;
}

