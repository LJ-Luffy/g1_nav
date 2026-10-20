#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstring>
#include <deque>
#include <memory>
#include <map>
#include <stdexcept>
#include <string>
#include <vector>

#include <Eigen/Eigenvalues>
#include <Eigen/Cholesky>
#include <pcl/filters/voxel_grid.h>
#include <pcl/segmentation/sac_segmentation.h>
#include <livox_ros_driver2/msg/custom_msg.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>
#include <std_msgs/msg/string.hpp>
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

struct SelfShape {
  std::string link;
  tf2::Vector3 low, high, sensor_low, sensor_high;
  tf2::Transform begin, end;
  bool fixed = false;

  bool contains(const tf2::Vector3& point, double fraction, double padding) const {
    for (int axis = 0; axis < 3; ++axis) {
      if (point[axis] < sensor_low[axis] || point[axis] > sensor_high[axis]) return false;
    }
    const auto local = fixed ? begin * point :
        tf2::quatRotate(begin.getRotation().slerp(end.getRotation(), fraction), point) +
        begin.getOrigin() * (1.0 - fraction) + end.getOrigin() * fraction;
    for (int axis = 0; axis < 3; ++axis) {
      if (local[axis] < low[axis] - padding || local[axis] > high[axis] + padding) return false;
    }
    return true;
  }
};

struct NavigationFilter {
  tf2::Transform sensor_to_footprint;
  tf2::Transform sensor_to_base = tf2::Transform::getIdentity();
  std::vector<double> footprint;
  double min_height = 0.0, max_height = 1.40;
  double core_min_height = 0.80;
  double obstacle_min_height = 0.12, obstacle_max_height = 1.70;
  Eigen::Vector4f ground = Eigen::Vector4f(0, 0, 1, 0);
  std::vector<SelfShape> self_shapes;
  tf2::Vector3 self_low, self_high;
  double self_padding = 0.02;
  uint32_t scan_duration_ns = 0;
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
  std::map<std::pair<int, int>, pcl::PointXYZ> lowest;
  std::vector<pcl::PointXYZ> measurements;
  sensor_msgs::PointCloud2ConstIterator<float> x(cloud, "x"), y(cloud, "y"), z(cloud, "z");
  for (; x != x.end(); ++x, ++y, ++z) {
    // base_footprint fixes z=0 in odom. Fit in the moving base_link frame so
    // accumulated odometry tilt/height does not masquerade as a raised floor.
    const auto body = filter.sensor_to_base * tf2::Vector3(*x, *y, *z);
    const double range = std::hypot(body.x(), body.y());
    if (range >= 0.75 && range <= 6.0 && body.z() >= -0.40 && body.z() <= 0.40) {
      measurements.emplace_back(body.x(), body.y(), body.z());
      const auto cell = std::make_pair(static_cast<int>(std::floor(body.x() / 0.10)),
                                       static_cast<int>(std::floor(body.y() / 0.10)));
      auto found = lowest.find(cell);
      if (found == lowest.end() || body.z() < found->second.z) {
        lowest[cell] = pcl::PointXYZ(body.x(), body.y(), body.z());
      }
    }
  }
  // Balance floor evidence by ground area. Dense legs/vertical surfaces must
  // not make a broad floor fail the support ratio merely by point density.
  for (const auto& cell : lowest) candidates->push_back(cell.second);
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
  // Low points are a robust seed, not the final height estimate: selecting
  // minima alone biases a noisy floor downward and creates phantom obstacles.
  // Refit nearby measured inliers with equal weight per XY cell, so dense
  // vertical clutter cannot win by sample count during refinement either.
  for (int iteration = 0; iteration < 3; ++iteration) {
    std::map<std::pair<int, int>, Eigen::Vector4d> sums;
    for (const auto& point : measurements) {
      if (std::abs(plane.x() * point.x + plane.y() * point.y +
                   plane.z() * point.z + plane.w()) > 0.035) continue;
      const auto cell = std::make_pair(static_cast<int>(std::floor(point.x / 0.10)),
                                       static_cast<int>(std::floor(point.y / 0.10)));
      auto sum = sums.emplace(cell, Eigen::Vector4d::Zero()).first;
      sum->second += Eigen::Vector4d(point.x, point.y, point.z, 1.0);
    }
    if (sums.size() < 80) return reject("insufficient spatially balanced floor inliers");
    Eigen::Matrix3d system = Eigen::Matrix3d::Zero();
    Eigen::Vector3d target = Eigen::Vector3d::Zero();
    for (const auto& cell : sums) {
      const Eigen::Vector3d p = cell.second.head<3>() / cell.second.w();
      const Eigen::Vector3d row(p.x(), p.y(), 1.0);
      system += row * row.transpose();
      target += row * p.z();
    }
    const Eigen::LDLT<Eigen::Matrix3d> fit(system);
    const Eigen::Vector3d coefficients = fit.solve(target);
    if (fit.info() != Eigen::Success || !coefficients.allFinite()) {
      return reject("invalid balanced floor fit");
    }
    plane = Eigen::Vector4f(-coefficients.x(), -coefficients.y(), 1.0, -coefficients.z());
    plane /= plane.head<3>().norm();
  }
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
    const NavigationFilter* filter = nullptr, NavigationCloud kind = NavigationCloud::All,
    size_t* self_removed = nullptr) {
  auto output = std::make_unique<sensor_msgs::msg::PointCloud2>();
  output->header = input.header;  // Preserve sensor time for measurement-time TF.
  output->header.frame_id = "livox_frame";
  sensor_msgs::PointCloud2Modifier modifier(*output);
  const bool labelled = filter && kind == NavigationCloud::Clearing;
  if (labelled) {
    modifier.setPointCloud2Fields(4, "x", 1, sensor_msgs::msg::PointField::FLOAT32,
        "y", 1, sensor_msgs::msg::PointField::FLOAT32,
        "z", 1, sensor_msgs::msg::PointField::FLOAT32,
        "obstacle", 1, sensor_msgs::msg::PointField::FLOAT32);
  } else {
    modifier.setPointCloud2FieldsByString(1, "xyz");
  }
  modifier.resize(input.points.size());
  sensor_msgs::PointCloud2Iterator<float> x(*output, "x"), y(*output, "y"), z(*output, "z");
  std::unique_ptr<sensor_msgs::PointCloud2Iterator<float>> label;
  if (labelled) label = std::make_unique<sensor_msgs::PointCloud2Iterator<float>>(*output, "obstacle");
  size_t count = 0;
  const double min_sq = min_range * min_range, max_sq = max_range * max_range;
  for (const auto& point : input.points) {
    if ((point.tag & 0x30) != 0 && (point.tag & 0x30) != 0x10) continue;
    const double range_sq = double(point.x) * point.x + double(point.y) * point.y + double(point.z) * point.z;
    if (!std::isfinite(range_sq) || range_sq < min_sq || range_sq > max_sq) continue;
    bool obstacle = false;
    if (filter) {
      const tf2::Vector3 sensor(point.x, point.y, point.z);
      const auto body = filter->sensor_to_footprint * sensor;
      const auto base = filter->sensor_to_base * sensor;
      const auto& ground = filter->ground;
      const double height = base.z() +
          (ground.x() * base.x() + ground.y() * base.y() + ground.w()) / ground.z();
      // Measured joints complement the known standing body core; do not
      // disable it when a visual mesh misses real shoulder/housing returns.
      // With joints, the fixed core is only above the pelvis, preserving low
      // external obstacles and the open space between the legs.
      const double core_min = filter->self_shapes.empty() ? filter->min_height : filter->core_min_height;
      bool own = height >= core_min && height <= filter->max_height &&
          inside_footprint(body.x(), body.y(), filter->footprint);
      const double fraction = filter->scan_duration_ns ?
          std::clamp(double(point.offset_time) / filter->scan_duration_ns, 0.0, 1.0) : 0.0;
      bool candidate = !own && !filter->self_shapes.empty();
      for (int axis = 0; candidate && axis < 3; ++axis) {
        candidate = sensor[axis] >= filter->self_low[axis] && sensor[axis] <= filter->self_high[axis];
      }
      if (candidate) for (const auto& shape : filter->self_shapes) {
        if (shape.contains(sensor, fraction, filter->self_padding)) { own = true; break; }
      }
      if (own) {
        if (self_removed) ++*self_removed;
        if (kind != NavigationCloud::Clearing) continue;
        // The measured segment BEFORE a body return is still real free-space
        // evidence. Dropping the entire ray strands old sling/person voxels
        // between the sensor and that return. Keep only its actual endpoint,
        // labelled non-obstacle: both consumers stop clearing 5 cm short of
        // it. Never extend the beam through or behind the body, and never
        // manufacture free space from an absent return.
      }
      obstacle = !own && height >= filter->obstacle_min_height && height <= filter->obstacle_max_height;
      if (kind == NavigationCloud::Marking) {
        if (!obstacle) continue;
      }
      // A high wall/low floor endpoint can prove that the ray crossed the old
      // obstacle's height. Keep it for clearing even when it is not an obstacle
      // in the configured collision-height range. Never invent no-return rays.
    }
    *x = point.x; *y = point.y; *z = point.z;
    if (label) { **label = obstacle ? 1.0f : 0.0f; ++(*label); }
    ++x; ++y; ++z; ++count;
  }
  modifier.resize(count);
  output->height = 1;
  output->is_dense = true;
  return output;
}

sensor_msgs::msg::PointCloud2::UniquePtr marking_cloud(const sensor_msgs::msg::PointCloud2& cloud) {
  auto output = std::make_unique<sensor_msgs::msg::PointCloud2>();
  output->header = cloud.header;
  sensor_msgs::PointCloud2Modifier modifier(*output);
  modifier.setPointCloud2FieldsByString(1, "xyz");
  modifier.resize(cloud.width * cloud.height);
  sensor_msgs::PointCloud2Iterator<float> ox(*output, "x"), oy(*output, "y"), oz(*output, "z");
  sensor_msgs::PointCloud2ConstIterator<float> x(cloud, "x"), y(cloud, "y"), z(cloud, "z"), flag(cloud, "obstacle");
  size_t count = 0;
  for (; x != x.end(); ++x, ++y, ++z, ++flag) {
    if (*flag != 1.0f) continue;
    *ox = *x; *oy = *y; *oz = *z;
    ++ox; ++oy; ++oz; ++count;
  }
  modifier.resize(count);
  output->is_dense = true;
  return output;
}
}  // namespace

class LivoxCloudConverter final : public rclcpp::Node {
 public:
  LivoxCloudConverter() : Node("livox_cloud_converter") {
    min_range_ = declare_parameter("min_range", 0.35);
    navigation_min_range_ = declare_parameter("navigation_min_range", 0.20);
    max_range_ = declare_parameter("max_range", 12.0);
    navigation_filter_ = declare_parameter("navigation_filter", false);
    if (!std::isfinite(min_range_) || !std::isfinite(max_range_) ||
        !std::isfinite(navigation_min_range_) || navigation_min_range_ < 0.20 ||
        min_range_ <= 0.0 || max_range_ <= min_range_ || max_range_ <= navigation_min_range_) {
      throw std::runtime_error("invalid point cloud range limits");
    }
    pub_ = create_publisher<sensor_msgs::msg::PointCloud2>("/livox/points", rclcpp::SensorDataQoS());
    if (navigation_filter_) {
      filter_.footprint = declare_parameter("self_filter_footprint",
          std::vector<double>{0.10, 0.225, 0.10, -0.225, -0.10, -0.225, -0.10, 0.225});
      filter_.max_height = declare_parameter("self_filter_max_height", 1.40);
      filter_.core_min_height = declare_parameter("self_filter_core_min_height", 0.80);
      filter_.obstacle_min_height = declare_parameter("obstacle_min_height", 0.12);
      filter_.obstacle_max_height = declare_parameter("obstacle_max_height", 1.70);
      if (filter_.footprint.size() < 6 || filter_.footprint.size() % 2 != 0 ||
          !std::isfinite(filter_.max_height) || filter_.max_height <= 0.0 ||
          !std::isfinite(filter_.core_min_height) || filter_.core_min_height < 0.0 ||
          filter_.core_min_height >= filter_.max_height ||
          !std::isfinite(filter_.obstacle_min_height) || !std::isfinite(filter_.obstacle_max_height) ||
          filter_.obstacle_min_height < 0.0 || filter_.obstacle_max_height <= filter_.obstacle_min_height) {
        throw std::runtime_error("invalid navigation self-filter geometry");
      }
      for (double value : filter_.footprint) {
        if (!std::isfinite(value)) throw std::runtime_error("nonfinite self-filter vertex");
      }
      // The lidar is rigidly attached to base_link. Computing this transform
      // through two dynamic odometry branches unnecessarily waits for FAST-LIO
      // and can accumulate a FIFO of obsolete scans when TF is delayed.
      const auto xyz = declare_parameter("sensor_in_base_translation", std::vector<double>{});
      const auto matrix = declare_parameter("sensor_in_base_rotation", std::vector<double>{});
      if (xyz.size() != 3 || matrix.size() != 9) {
        throw std::runtime_error("navigation filtering requires calibrated sensor_in_base extrinsics");
      }
      Eigen::Matrix3d r;
      for (size_t i = 0; i < 9; ++i) r(i / 3, i % 3) = matrix[i];
      if (!r.allFinite() || !(r.transpose() * r).isApprox(Eigen::Matrix3d::Identity(), 1e-5) ||
          std::abs(r.determinant() - 1.0) > 1e-5 ||
          !std::all_of(xyz.begin(), xyz.end(), [](double v) { return std::isfinite(v); })) {
        throw std::runtime_error("invalid calibrated sensor_in_base extrinsics");
      }
      const tf2::Matrix3x3 rotation(matrix[0], matrix[1], matrix[2], matrix[3], matrix[4],
                                  matrix[5], matrix[6], matrix[7], matrix[8]);
      filter_.sensor_to_base = tf2::Transform(rotation, tf2::Vector3(xyz[0], xyz[1], xyz[2]));
      filter_.sensor_to_footprint = filter_.sensor_to_base;
      const auto links = declare_parameter("self_filter_links", std::vector<std::string>{});
      const auto lows = declare_parameter("self_filter_min", std::vector<double>{});
      const auto highs = declare_parameter("self_filter_max", std::vector<double>{});
      self_sensor_frame_ = declare_parameter("self_filter_sensor_frame", "mid360_link");
      filter_.self_padding = declare_parameter("self_filter_padding", 0.02);
      self_joint_count_ = declare_parameter("self_filter_joint_count", 29);
      if (lows.size() != links.size()*3 || highs.size() != lows.size() ||
          !std::isfinite(filter_.self_padding) || filter_.self_padding < 0 ||
          filter_.self_padding > 0.02 || self_joint_count_ < 1) {
        throw std::runtime_error("invalid articulated self-filter geometry");
      }
      for (size_t i = 0; i < links.size(); ++i) {
        SelfShape shape;
        shape.link = links[i];
        for (size_t axis = 0; axis < 3; ++axis) {
          const size_t k = 3*i+axis;
          if (!std::isfinite(lows[k]) || !std::isfinite(highs[k]) || lows[k] > highs[k]) {
            throw std::runtime_error("invalid self-filter link bounds");
          }
          shape.low[axis] = lows[k]; shape.high[axis] = highs[k];
        }
        self_bounds_.push_back(shape);
      }
      if (!self_bounds_.empty()) {
        self_buffer_ = std::make_unique<tf2_ros::Buffer>(get_clock());
        self_listener_ = std::make_unique<tf2_ros::TransformListener>(*self_buffer_);
        self_source_sub_ = create_subscription<std_msgs::msg::String>(
            "/robot_state_source", rclcpp::QoS(1).reliable().transient_local(),
            [this](std_msgs::msg::String::ConstSharedPtr msg) {
              // Gazebo's explicit simulated source is valid only with a
              // simulation clock. The physical-robot requirement is unchanged.
              real_joint_source_ = msg->data.rfind("REAL:", 0) == 0 ||
                  (get_parameter("use_sim_time").as_bool() && msg->data.rfind("SIMULATED:", 0) == 0);
              self_source_time_ = now();
            });
        joint_sub_ = create_subscription<sensor_msgs::msg::JointState>(
            "/joint_states", rclcpp::SensorDataQoS().keep_last(1),
            [this](sensor_msgs::msg::JointState::ConstSharedPtr msg) {
              const rclcpp::Time stamp(msg->header.stamp);
              const double age = (now()-stamp).seconds();
              if (msg->name.size() != static_cast<size_t>(self_joint_count_) ||
                  msg->position.size() != msg->name.size() || age < -0.2 || age > 0.15 ||
                  !std::all_of(msg->position.begin(), msg->position.end(),
                    [](double v) { return std::isfinite(v); })) {
                continuous_joints_ = false;
                return;
              }
              const double gap = (stamp-last_joint_stamp_).seconds();
              if (gap <= 0) return;
              continuous_joints_ = gap <= 0.15;
              last_joint_stamp_ = stamp;
              last_joint_time_ = now();
            });
        RCLCPP_INFO(get_logger(), "Articulated self-filter: %zu measured link volumes, %.3f m margin",
                    self_bounds_.size(), filter_.self_padding);
      }
      max_cloud_age_ = declare_parameter("max_navigation_cloud_age", 0.4);
      if (!std::isfinite(max_cloud_age_) || max_cloud_age_ <= 0) {
        throw std::runtime_error("max_navigation_cloud_age must be positive");
      }
      // Dense Gazebo scans are fragmented over localhost UDP. Reliable delivery
      // prevents whole-scan drops at the final simulated safety reader; real
      // hardware retains its existing latest-scan SensorDataQoS contract.
      auto output_qos = rclcpp::QoS(rclcpp::SensorDataQoS());
      if (get_parameter("use_sim_time").as_bool()) output_qos.reliable().keep_last(1);
      nav_pub_ = create_publisher<sensor_msgs::msg::PointCloud2>(
          "/livox/obstacle_points", output_qos);
      marking_pub_ = create_publisher<sensor_msgs::msg::PointCloud2>(
          "/livox/obstacle_marking_points", output_qos);
    }
    auto input_qos = rclcpp::SensorDataQoS();
    if (navigation_filter_) input_qos.keep_last(1);
    sub_ = create_subscription<livox_ros_driver2::msg::CustomMsg>(
        "/livox/lidar", input_qos,
        [this](livox_ros_driver2::msg::CustomMsg::ConstSharedPtr msg) { convert(msg); });
    const auto simulated_topic = declare_parameter("simulation_cloud_topic", std::string{});
    if (!simulated_topic.empty()) {
      if (!get_parameter("use_sim_time").as_bool()) {
        throw std::runtime_error("simulation_cloud_topic requires use_sim_time=true");
      }
      const bool simulate_livox = declare_parameter("simulation_livox", false);
      simulation_packets_per_scan_ = declare_parameter("simulation_packets_per_scan", 5);
      if (simulation_packets_per_scan_ < 1 || simulation_packets_per_scan_ > 20)
        throw std::runtime_error("Invalid simulation_packets_per_scan");
      if (simulate_livox) {
        simulated_livox_pub_ = create_publisher<livox_ros_driver2::msg::CustomMsg>(
            "/livox/lidar", rclcpp::QoS(1).reliable());
        // Feed the same completed scan directly to the unchanged conversion
        // path; FAST-LIO receives it over ROS. Avoid converting our own scan twice.
        sub_.reset();
      }
      simulation_sub_ = create_subscription<sensor_msgs::msg::PointCloud2>(
          simulated_topic, rclcpp::QoS(1).reliable(), [this](sensor_msgs::msg::PointCloud2::ConstSharedPtr cloud) {
        // Every GPU packet is instantaneous. Aggregation preserves its actual
        // acquisition time; never assign invented times within that packet.
        if (cloud->is_bigendian || cloud->point_step == 0 ||
            cloud->row_step < size_t(cloud->width) * cloud->point_step ||
            cloud->data.size() < size_t(cloud->height) * cloud->row_step) return;
        std::vector<size_t> offsets;
        for (const auto* name : {"x", "y", "z"}) {
          const auto field = std::find_if(cloud->fields.begin(), cloud->fields.end(),
              [name](const auto& f) { return f.name == name; });
          if (field == cloud->fields.end() || field->datatype != sensor_msgs::msg::PointField::FLOAT32 ||
              field->count != 1 || field->offset + sizeof(float) > cloud->point_step) return;
          offsets.push_back(field->offset);
        }
        const auto stamp = rclcpp::Time(cloud->header.stamp).nanoseconds();
        if (stamp <= 0) return;
        if (simulation_scan_ && (stamp <= simulation_last_stamp_ ||
            stamp - simulation_last_stamp_ > 100000000)) {
          simulation_scan_.reset(); simulation_packet_count_ = 0;
        }
        auto msg = simulated_livox_pub_ && simulation_scan_ ? simulation_scan_ :
            std::make_shared<livox_ros_driver2::msg::CustomMsg>();
        if (msg->points.empty()) {
          msg->header = cloud->header;msg->header.frame_id = "livox_frame";
          msg->timebase = stamp;
          msg->points.reserve(size_t(cloud->width)*cloud->height *
              (simulated_livox_pub_ ? simulation_packets_per_scan_ : 1));
        }
        for (size_t row=0; row<cloud->height; ++row) for (size_t col=0; col<cloud->width; ++col) {
          const auto* data=cloud->data.data()+row*cloud->row_step+col*cloud->point_step;
          float xyz[3];
          for(size_t axis=0;axis<3;++axis) std::memcpy(&xyz[axis],data+offsets[axis],sizeof(float));
          if (!std::isfinite(xyz[0])||!std::isfinite(xyz[1])||!std::isfinite(xyz[2])) continue;
          livox_ros_driver2::msg::CustomPoint p;
          p.x=xyz[0];p.y=xyz[1];p.z=xyz[2];p.reflectivity=100;p.line=row%4;
          p.offset_time=simulated_livox_pub_ ? uint32_t(stamp - msg->timebase) : 0;
          msg->points.push_back(p);
        }
        if (simulated_livox_pub_) {
          simulation_scan_=msg;simulation_last_stamp_=stamp;
          if (++simulation_packet_count_ < simulation_packets_per_scan_) return;
          simulation_scan_.reset();simulation_packet_count_=0;
        }
        msg->point_num=msg->points.size();
        if(msg->point_num) {
          if(simulated_livox_pub_) simulated_livox_pub_->publish(*msg);
          convert(msg);
        }
      });
    }
    if (navigation_filter_) {
      navigation_timer_ = create_wall_timer(std::chrono::milliseconds(10),
          [this]() { process_navigation(); });
    }
  }

 private:
  void prepare_self_filter(const livox_ros_driver2::msg::CustomMsg& input) {
    filter_.self_shapes.clear();
    filter_.scan_duration_ns = 0;
    for (const auto& point : input.points) {
      filter_.scan_duration_ns = std::max(filter_.scan_duration_ns, point.offset_time);
    }
    if (!self_buffer_ || !real_joint_source_ || !continuous_joints_ ||
        (now()-self_source_time_).seconds() > 1.5 ||
        (now()-last_joint_time_).seconds() > 0.15 || filter_.scan_duration_ns > 200000000) return;
    const rclcpp::Time begin(input.header.stamp);
    const rclcpp::Time end = begin + rclcpp::Duration(0, filter_.scan_duration_ns);
    const auto transform = [](const geometry_msgs::msg::Transform& msg) {
      tf2::Quaternion q(msg.rotation.x, msg.rotation.y, msg.rotation.z, msg.rotation.w);
      if (!std::isfinite(q.length2()) || q.length2() < 1e-10 ||
          !std::isfinite(msg.translation.x) || !std::isfinite(msg.translation.y) ||
          !std::isfinite(msg.translation.z)) {
        throw std::runtime_error("invalid self-model transform");
      }
      return tf2::Transform(q.normalized(),
          tf2::Vector3(msg.translation.x, msg.translation.y, msg.translation.z));
    };
    try {
      auto shapes = self_bounds_;
      for (auto& shape : shapes) {
        // Both frames belong to the articulated model. Using its physical
        // LiDAR frame also handles waist motion without involving odom/TF lag.
        shape.begin = transform(self_buffer_->lookupTransform(shape.link, self_sensor_frame_, begin).transform);
        shape.end = transform(self_buffer_->lookupTransform(shape.link, self_sensor_frame_, end).transform);
        shape.fixed = (shape.begin.getOrigin()-shape.end.getOrigin()).length2() < 1e-12 &&
            std::abs(shape.begin.getRotation().dot(shape.end.getRotation())) > 1.0-1e-10;
        shape.sensor_low = tf2::Vector3(1e30, 1e30, 1e30);
        shape.sensor_high = -shape.sensor_low;
        for (double fraction : {0.0, 0.5, 1.0}) {
          const tf2::Transform sensor_to_link(
              shape.begin.getRotation().slerp(shape.end.getRotation(), fraction),
              shape.begin.getOrigin()*(1-fraction)+shape.end.getOrigin()*fraction);
          for (int corner = 0; corner < 8; ++corner) {
            tf2::Vector3 p;
            for (int axis = 0; axis < 3; ++axis) p[axis] = corner & (1 << axis) ?
                shape.high[axis]+filter_.self_padding : shape.low[axis]-filter_.self_padding;
            const auto sensor = sensor_to_link.inverse()*p;
            shape.sensor_low.setMin(sensor); shape.sensor_high.setMax(sensor);
          }
        }
      }
      filter_.self_low = tf2::Vector3(1e30, 1e30, 1e30);
      filter_.self_high = -filter_.self_low;
      for (const auto& shape : shapes) {
        filter_.self_low.setMin(shape.sensor_low); filter_.self_high.setMax(shape.sensor_high);
      }
      filter_.self_shapes = std::move(shapes);
    } catch (const std::exception& e) {
      // An unavailable/stale pose never authorizes erasing an obstacle.
      RCLCPP_DEBUG(get_logger(), "Waiting for measured self-model TF: %s", e.what());
    }
  }

  void convert(livox_ros_driver2::msg::CustomMsg::ConstSharedPtr input) {
    ++received_scans_;
    auto raw = make_cloud(*input, min_range_, max_range_);
    pub_->publish(*raw);
    if (!navigation_filter_) return;
    process_navigation();
    if (pending_navigation_.size() >= 8) {
      RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 3000,
          "Navigation observation queue full; withholding output, raw cloud remains available");
      return;
    }
    pending_navigation_.push_back(PendingNavigation{input, std::move(raw)});
    process_navigation();
  }

  void process_navigation() {
    while (!pending_navigation_.empty()) {
      auto& pending = pending_navigation_.front();
      const auto& input = *pending.input;
      const double age = (now()-rclcpp::Time(input.header.stamp)).seconds();
      if ((input.header.stamp.sec == 0 && input.header.stamp.nanosec == 0) ||
          age < -0.2 || age > max_cloud_age_) {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 3000,
            "Navigation cloud paused: invalid measurement age %.3f s", age);
        pending_navigation_.pop_front();
        continue;
      }
      prepare_self_filter(input);
      if (!self_bounds_.empty() && filter_.self_shapes.empty()) {
        // The last joint TF normally arrives up to one 50 Hz cycle after the
        // LiDAR scan ends. Defer without blocking/spinning or dropping that
        // frame; stale observations never refresh the motion watchdog.
        if (age > 0.25) {
          RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 3000,
              "Navigation cloud waiting for fresh measured joints and scan-time self-model TF");
        }
        return;
      }
      convert_navigation(input, *pending.raw);
      pending_navigation_.pop_front();
    }
  }

  void convert_navigation(const livox_ros_driver2::msg::CustomMsg& input,
                          const sensor_msgs::msg::PointCloud2& raw) {
    const auto started = std::chrono::steady_clock::now();
    try {
      const double age = (now() - rclcpp::Time(input.header.stamp)).seconds();
      if (age < -0.2 || age > max_cloud_age_) {
        throw std::runtime_error("stale navigation scan: " + std::to_string(age) + " seconds");
      }
      size_t support = 0;
      std::string failure;
      if (!fit_ground(raw, filter_, support, &failure)) {
        throw std::runtime_error(failure);
      }
      size_t self_removed = 0;
      auto clearing = make_cloud(input, navigation_min_range_, max_range_, &filter_, NavigationCloud::Clearing,
                                  &self_removed);
      auto marking = marking_cloud(*clearing);
      sensor_msgs::PointCloud2ConstIterator<float> mx(*marking, "x"), my(*marking, "y"), mz(*marking, "z");
      for (; mx != mx.end(); ++mx, ++my, ++mz) {
        const auto body = filter_.sensor_to_base*tf2::Vector3(*mx,*my,*mz);
        if (!inside_footprint(body.x(),body.y(),filter_.footprint)) continue;
        // Keep the return and stop if unsafe; log its actual height so a
        // projected floor-cell alone cannot be mistaken for a foot return.
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 3000,
            "Retained near-body obstacle: base=(%.3f,%.3f,%.3f) m, sensor=(%.3f,%.3f,%.3f) m; not assumed free",
            body.x(),body.y(),body.z(),*mx,*my,*mz);
        break;
      }
      ++published_scans_;
      const double processing_ms = std::chrono::duration<double, std::milli>(
          std::chrono::steady_clock::now()-started).count();
      RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 10000,
          "Navigation ground in base_link: z0=%.3f m, normal=(%.3f,%.3f,%.3f), support=%zu; marking=%u, clearing=%u; self_removed=%zu, joint_model=%s; received=%zu, published=%zu, processing=%.1fms",
          -filter_.ground.w() / filter_.ground.z(), filter_.ground.x(), filter_.ground.y(),
          filter_.ground.z(), support, marking->width, clearing->width, self_removed,
          filter_.self_shapes.empty() ? "unavailable" : "measured",
          received_scans_, published_scans_, processing_ms);
      marking_pub_->publish(std::move(marking));
      nav_pub_->publish(std::move(clearing));
    } catch (const std::exception& e) {
      // Ground failure or obsolete scans must not refresh the motion watchdog.
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 3000,
          "Navigation cloud paused: invalid scan or ground unavailable: %s", e.what());
    }
  }

  double min_range_, navigation_min_range_, max_range_;
  bool navigation_filter_;
  double max_cloud_age_ = 0.4;
  NavigationFilter filter_;
  size_t received_scans_ = 0, published_scans_ = 0;
  struct PendingNavigation {
    livox_ros_driver2::msg::CustomMsg::ConstSharedPtr input;
    sensor_msgs::msg::PointCloud2::UniquePtr raw;
  };
  std::deque<PendingNavigation> pending_navigation_;
  rclcpp::TimerBase::SharedPtr navigation_timer_;
  std::vector<SelfShape> self_bounds_;
  std::string self_sensor_frame_;
  int self_joint_count_ = 29;
  bool real_joint_source_ = false, continuous_joints_ = false;
  rclcpp::Time self_source_time_{0, 0, RCL_ROS_TIME};
  rclcpp::Time last_joint_time_{0, 0, RCL_ROS_TIME};
  rclcpp::Time last_joint_stamp_{0, 0, RCL_ROS_TIME};
  std::unique_ptr<tf2_ros::Buffer> self_buffer_;
  std::unique_ptr<tf2_ros::TransformListener> self_listener_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr self_source_sub_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joint_sub_;
  rclcpp::Subscription<livox_ros_driver2::msg::CustomMsg>::SharedPtr sub_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr simulation_sub_;
  rclcpp::Publisher<livox_ros_driver2::msg::CustomMsg>::SharedPtr simulated_livox_pub_;
  std::shared_ptr<livox_ros_driver2::msg::CustomMsg> simulation_scan_;
  int simulation_packets_per_scan_=5, simulation_packet_count_=0;
  int64_t simulation_last_stamp_=0;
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
