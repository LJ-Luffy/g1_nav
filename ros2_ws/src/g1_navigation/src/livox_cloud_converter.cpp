#include <algorithm>
#include <cmath>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

#include <Eigen/Eigenvalues>
#include <pcl/filters/voxel_grid.h>
#include <pcl/segmentation/sac_segmentation.h>
#include <livox_ros_driver2/msg/custom_msg.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>
#include <tf2/LinearMath/Transform.h>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

namespace {
// Keep genuine obstacles outside the configured standing footprint.
bool inside_footprint(double x, double y, const std::vector<double>& polygon) {
  bool inside = false;
  const size_t count = polygon.size() / 2;
  for (size_t i = 0, j = count - 1; i < count; j = i++) {
    const double xi = polygon[2 * i], yi = polygon[2 * i + 1];
    const double xj = polygon[2 * j], yj = polygon[2 * j + 1];
    const double cross = (x - xi) * (yj - yi) - (y - yi) * (xj - xi);
    if (std::abs(cross) < 1e-9 &&
        (x - xi) * (x - xj) + (y - yi) * (y - yj) <= 0.0) return true;
    if ((yi > y) != (yj > y) && x < (xj - xi) * (y - yi) / (yj - yi) + xi) {
      inside = !inside;
    }
  }
  return inside;
}

struct NavigationFilter {
  tf2::Transform sensor_to_footprint;
  tf2::Transform sensor_to_base = tf2::Transform::getIdentity();
  std::vector<double> footprint;
  double min_height = 0.0, max_height = 1.40;
  double obstacle_min_height = 0.12, obstacle_max_height = 1.70;
  Eigen::Vector4f ground = Eigen::Vector4f(0, 0, 1, 0);
};

enum class NavigationCloud { All, Marking, Clearing };

bool fit_ground(const sensor_msgs::msg::PointCloud2& cloud, NavigationFilter& filter,
                size_t& support, std::string* failure = nullptr) {
  support = 0;
  auto reject = [failure](const std::string& reason) {
    if (failure) *failure = reason;
    return false;
  };
  auto candidates = pcl::PointCloud<pcl::PointXYZ>::Ptr(new pcl::PointCloud<pcl::PointXYZ>);
  sensor_msgs::PointCloud2ConstIterator<float> x(cloud, "x"), y(cloud, "y"), z(cloud, "z");
  for (; x != x.end(); ++x, ++y, ++z) {
    // base_footprint fixes z=0 in odom. Fit in the moving base_link frame so
    // accumulated odometry tilt/height does not masquerade as a raised floor.
    const auto body = filter.sensor_to_base * tf2::Vector3(*x, *y, *z);
    const double range = std::hypot(body.x(), body.y());
    if (range >= 0.75 && range <= 6.0 && body.z() >= -0.40 && body.z() <= 0.40) {
      candidates->emplace_back(body.x(), body.y(), body.z());
    }
  }
  if (candidates->size() < 80) return reject("fewer than 80 nearby ground candidates");
  auto reduced = pcl::PointCloud<pcl::PointXYZ>::Ptr(new pcl::PointCloud<pcl::PointXYZ>);
  pcl::VoxelGrid<pcl::PointXYZ> voxel;
  voxel.setInputCloud(candidates);
  voxel.setLeafSize(0.08f, 0.08f, 0.08f);
  voxel.filter(*reduced);
  if (reduced->size() < 80) return reject("fewer than 80 distinct ground samples");
  pcl::SACSegmentation<pcl::PointXYZ> segmentation;
  segmentation.setOptimizeCoefficients(true);
  segmentation.setModelType(pcl::SACMODEL_PERPENDICULAR_PLANE);
  segmentation.setMethodType(pcl::SAC_RANSAC);
  segmentation.setAxis(Eigen::Vector3f::UnitZ());
  segmentation.setEpsAngle(0.174533);
  segmentation.setDistanceThreshold(0.035);
  segmentation.setMaxIterations(100);
  segmentation.setInputCloud(reduced);
  pcl::PointIndices inliers;
  pcl::ModelCoefficients coefficients;
  segmentation.segment(inliers, coefficients);
  support = inliers.indices.size();
  if (support < 80 || support < reduced->size() * 0.55 || coefficients.values.size() != 4) {
    return reject("insufficient plane support: " + std::to_string(support) + "/" + std::to_string(reduced->size()));
  }
  Eigen::Vector4f plane(coefficients.values.data());
  const float norm = plane.head<3>().norm();
  if (!plane.allFinite() || norm < 1e-6f) return reject("invalid ground plane coefficients");
  plane /= norm;
  if (plane.z() < 0) plane = -plane;
  if (plane.z() < std::cos(0.174533)) return reject("ground tilt exceeds ten degrees in base_link");
  if (std::abs(plane.w() / plane.z()) > 0.20) {
    return reject("ground height in base_link exceeds 0.20m: " + std::to_string(-plane.w() / plane.z()));
  }
  // Require a broad nearby surface, rather than an edge or a small object.
  Eigen::Vector2f mean = Eigen::Vector2f::Zero();
  size_t nearby = 0;
  for (int index : inliers.indices) {
    const auto& p = (*reduced)[index];
    mean += Eigen::Vector2f(p.x, p.y);
    if (std::hypot(p.x, p.y) < 2.0) ++nearby;
  }
  if (nearby < 20) return reject("fewer than 20 nearby floor samples");
  mean /= static_cast<float>(support);
  Eigen::Matrix2f covariance = Eigen::Matrix2f::Zero();
  for (int index : inliers.indices) {
    const auto& p = (*reduced)[index];
    const Eigen::Vector2f delta = Eigen::Vector2f(p.x, p.y) - mean;
    covariance += delta * delta.transpose();
  }
  covariance /= static_cast<float>(support);
  const Eigen::SelfAdjointEigenSolver<Eigen::Matrix2f> eigen(covariance);
  if (eigen.info() != Eigen::Success || eigen.eigenvalues().minCoeff() < 0.04f) {
    return reject("ground samples do not cover a broad two-dimensional area");
  }
  filter.ground = plane;
  return true;
}

sensor_msgs::msg::PointCloud2::UniquePtr make_cloud(
    const livox_ros_driver2::msg::CustomMsg& input, double min_range, double max_range,
    const NavigationFilter* filter = nullptr, NavigationCloud kind = NavigationCloud::All) {
  auto output = std::make_unique<sensor_msgs::msg::PointCloud2>();
  output->header = input.header;  // Preserve sensor time for measurement-time TF.
  output->header.frame_id = "livox_frame";
  sensor_msgs::PointCloud2Modifier modifier(*output);
  modifier.setPointCloud2FieldsByString(1, "xyz");
  modifier.resize(input.points.size());
  sensor_msgs::PointCloud2Iterator<float> x(*output, "x"), y(*output, "y"), z(*output, "z");
  size_t count = 0;
  const double min_sq = min_range * min_range, max_sq = max_range * max_range;
  for (const auto& point : input.points) {
    if ((point.tag & 0x30) != 0 && (point.tag & 0x30) != 0x10) continue;
    const double range_sq = double(point.x) * point.x + double(point.y) * point.y + double(point.z) * point.z;
    if (!std::isfinite(range_sq) || range_sq < min_sq || range_sq > max_sq) continue;
    if (filter) {
      const auto body = filter->sensor_to_footprint * tf2::Vector3(point.x, point.y, point.z);
      const auto base = filter->sensor_to_base * tf2::Vector3(point.x, point.y, point.z);
      const auto& ground = filter->ground;
      const double height = base.z() +
          (ground.x() * base.x() + ground.y() * base.y() + ground.w()) / ground.z();
      if (height >= filter->min_height && height <= filter->max_height &&
          inside_footprint(body.x(), body.y(), filter->footprint)) continue;
      if (kind != NavigationCloud::All) {
        const double minimum = kind == NavigationCloud::Marking ? filter->obstacle_min_height : -0.10;
        if (height < minimum || height > filter->obstacle_max_height) continue;
      }
    }
    *x = point.x; *y = point.y; *z = point.z;
    ++x; ++y; ++z; ++count;
  }
  modifier.resize(count);
  output->height = 1;
  output->is_dense = true;
  return output;
}
}  // namespace

class LivoxCloudConverter final : public rclcpp::Node {
 public:
  LivoxCloudConverter() : Node("livox_cloud_converter") {
    min_range_ = declare_parameter("min_range", 0.35);
    max_range_ = declare_parameter("max_range", 12.0);
    navigation_filter_ = declare_parameter("navigation_filter", false);
    if (!std::isfinite(min_range_) || !std::isfinite(max_range_) ||
        min_range_ <= 0.0 || max_range_ <= min_range_) {
      throw std::runtime_error("invalid point cloud range limits");
    }
    pub_ = create_publisher<sensor_msgs::msg::PointCloud2>("/livox/points", rclcpp::SensorDataQoS());
    if (navigation_filter_) {
      filter_.footprint = declare_parameter("self_filter_footprint",
          std::vector<double>{0.10, 0.225, 0.10, -0.225, -0.10, -0.225, -0.10, 0.225});
      filter_.max_height = declare_parameter("self_filter_max_height", 1.40);
      filter_.obstacle_min_height = declare_parameter("obstacle_min_height", 0.12);
      filter_.obstacle_max_height = declare_parameter("obstacle_max_height", 1.70);
      if (filter_.footprint.size() < 6 || filter_.footprint.size() % 2 != 0 ||
          !std::isfinite(filter_.max_height) || filter_.max_height <= 0.0 ||
          !std::isfinite(filter_.obstacle_min_height) || !std::isfinite(filter_.obstacle_max_height) ||
          filter_.obstacle_min_height < 0.0 || filter_.obstacle_max_height <= filter_.obstacle_min_height) {
        throw std::runtime_error("invalid navigation self-filter geometry");
      }
      for (double value : filter_.footprint) {
        if (!std::isfinite(value)) throw std::runtime_error("nonfinite self-filter vertex");
      }
      buffer_ = std::make_unique<tf2_ros::Buffer>(get_clock());
      listener_ = std::make_unique<tf2_ros::TransformListener>(*buffer_);
      nav_pub_ = create_publisher<sensor_msgs::msg::PointCloud2>(
          "/livox/obstacle_points", rclcpp::SensorDataQoS());
      marking_pub_ = create_publisher<sensor_msgs::msg::PointCloud2>(
          "/livox/obstacle_marking_points", rclcpp::SensorDataQoS());
    }
    sub_ = create_subscription<livox_ros_driver2::msg::CustomMsg>(
        "/livox/lidar", rclcpp::SensorDataQoS(),
        [this](livox_ros_driver2::msg::CustomMsg::ConstSharedPtr msg) { convert(*msg); });
  }

 private:
  void convert(const livox_ros_driver2::msg::CustomMsg& input) {
    auto raw = make_cloud(input, min_range_, max_range_);
    pub_->publish(*raw);
    if (!navigation_filter_) return;
    try {
      if (input.header.stamp.sec == 0 && input.header.stamp.nanosec == 0) {
        throw std::runtime_error("point cloud has no measurement timestamp");
      }
      const auto tf = buffer_->lookupTransform("base_footprint", "livox_frame",
          rclcpp::Time(input.header.stamp), rclcpp::Duration::from_seconds(0.15));
      const auto& q = tf.transform.rotation;
      const auto& t = tf.transform.translation;
      tf2::Quaternion rotation(q.x, q.y, q.z, q.w);
      if (!std::isfinite(rotation.length2()) || rotation.length2() < 1e-12 ||
          !std::isfinite(t.x) || !std::isfinite(t.y) || !std::isfinite(t.z)) {
        throw std::runtime_error("invalid sensor-time robot transform");
      }
      rotation.normalize();
      filter_.sensor_to_footprint = tf2::Transform(rotation, tf2::Vector3(t.x, t.y, t.z));
      const auto ground_tf = buffer_->lookupTransform("base_link", "livox_frame",
          rclcpp::Time(input.header.stamp), rclcpp::Duration::from_seconds(0.15));
      const auto& base_q = ground_tf.transform.rotation;
      const auto& base_t = ground_tf.transform.translation;
      tf2::Quaternion base_rotation(base_q.x, base_q.y, base_q.z, base_q.w);
      if (!std::isfinite(base_rotation.length2()) || base_rotation.length2() < 1e-12 ||
          !std::isfinite(base_t.x) || !std::isfinite(base_t.y) || !std::isfinite(base_t.z)) {
        throw std::runtime_error("invalid sensor-time base_link transform");
      }
      base_rotation.normalize();
      filter_.sensor_to_base = tf2::Transform(base_rotation, tf2::Vector3(base_t.x, base_t.y, base_t.z));
      size_t support = 0;
      std::string failure;
      if (!fit_ground(*raw, filter_, support, &failure)) {
        throw std::runtime_error(failure);
      }
      auto clearing = make_cloud(input, min_range_, max_range_, &filter_, NavigationCloud::Clearing);
      auto marking = make_cloud(input, min_range_, max_range_, &filter_, NavigationCloud::Marking);
      RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 10000,
          "Navigation ground in base_link: z0=%.3f m, normal=(%.3f,%.3f,%.3f), support=%zu; marking=%u, clearing=%u",
          -filter_.ground.w() / filter_.ground.z(), filter_.ground.x(), filter_.ground.y(),
          filter_.ground.z(), support, marking->width, clearing->width);
      marking_pub_->publish(std::move(marking));
      nav_pub_->publish(std::move(clearing));
    } catch (const std::exception& e) {
      // Missing measurement-time TF stops filtered updates; the command bridge's
      // filtered-cloud watchdog then stops motion. Never use stale/latest TF.
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 3000,
          "Navigation cloud paused: sensor-time TF or ground unavailable: %s", e.what());
    }
  }

  double min_range_, max_range_;
  bool navigation_filter_;
  NavigationFilter filter_;
  std::unique_ptr<tf2_ros::Buffer> buffer_;
  std::unique_ptr<tf2_ros::TransformListener> listener_;
  rclcpp::Subscription<livox_ros_driver2::msg::CustomMsg>::SharedPtr sub_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr nav_pub_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr marking_pub_;
};

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<LivoxCloudConverter>());
  rclcpp::shutdown();
  return 0;
}
