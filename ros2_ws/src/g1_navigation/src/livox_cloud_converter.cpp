#include <cmath>
#include <memory>

#include <livox_ros_driver2/msg/custom_msg.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>

class LivoxCloudConverter final : public rclcpp::Node {
 public:
  LivoxCloudConverter() : Node("livox_cloud_converter") {
    min_range_ = declare_parameter("min_range", 0.35);
    max_range_ = declare_parameter("max_range", 12.0);
    pub_ = create_publisher<sensor_msgs::msg::PointCloud2>("/livox/points", rclcpp::SensorDataQoS());
    sub_ = create_subscription<livox_ros_driver2::msg::CustomMsg>(
        "/livox/lidar", rclcpp::SensorDataQoS(),
        [this](livox_ros_driver2::msg::CustomMsg::ConstSharedPtr msg) { convert(*msg); });
  }

 private:
  void convert(const livox_ros_driver2::msg::CustomMsg& input) {
    auto output = std::make_unique<sensor_msgs::msg::PointCloud2>();
    output->header = input.header;  // Livox base timestamp; never replace with now().
    output->header.frame_id = "livox_frame";
    sensor_msgs::PointCloud2Modifier modifier(*output);
    modifier.setPointCloud2FieldsByString(1, "xyz");
    modifier.resize(input.points.size());
    sensor_msgs::PointCloud2Iterator<float> x(*output, "x"), y(*output, "y"), z(*output, "z");
    size_t count = 0;
    const double min_sq = min_range_ * min_range_, max_sq = max_range_ * max_range_;
    for (const auto& point : input.points) {
      // Match FAST-LIO's valid-return tag policy. Keep every valid point so thin legs survive.
      if ((point.tag & 0x30) != 0 && (point.tag & 0x30) != 0x10) continue;
      const double range_sq = double(point.x) * point.x + double(point.y) * point.y + double(point.z) * point.z;
      if (!std::isfinite(range_sq) || range_sq < min_sq || range_sq > max_sq) continue;
      *x = point.x; *y = point.y; *z = point.z;
      ++x; ++y; ++z; ++count;
    }
    modifier.resize(count);
    output->height = 1;
    output->is_dense = true;
    pub_->publish(std::move(output));
  }

  double min_range_, max_range_;
  rclcpp::Subscription<livox_ros_driver2::msg::CustomMsg>::SharedPtr sub_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub_;
};

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<LivoxCloudConverter>());
  rclcpp::shutdown();
  return 0;
}
