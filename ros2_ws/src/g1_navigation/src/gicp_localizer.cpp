#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>
#include <memory>
#include <mutex>
#include <sstream>
#include <string>

#include <Eigen/Geometry>
#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <pcl/common/transforms.h>
#include <pcl/filters/crop_box.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl/io/pcd_io.h>
#include <pcl/registration/gicp.h>
#include <pcl_conversions/pcl_conversions.h>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <std_msgs/msg/string.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_broadcaster.h>
#include <tf2_ros/transform_listener.h>

using Cloud = pcl::PointCloud<pcl::PointXYZ>;
using Matrix = Eigen::Matrix4f;

static Matrix matrix_from_transform(const geometry_msgs::msg::Transform& t) {
  Eigen::Quaternionf q(t.rotation.w, t.rotation.x, t.rotation.y, t.rotation.z);
  if (!std::isfinite(q.norm()) || q.norm() < 1e-6f) throw std::runtime_error("invalid TF quaternion");
  Matrix out = Matrix::Identity();
  out.block<3, 3>(0, 0) = q.normalized().toRotationMatrix();
  out.block<3, 1>(0, 3) = Eigen::Vector3f(t.translation.x, t.translation.y, t.translation.z);
  return out;
}

static Matrix matrix_from_pose(const geometry_msgs::msg::Pose& pose) {
  geometry_msgs::msg::Transform t;
  t.translation.x = pose.position.x;
  t.translation.y = pose.position.y;
  t.translation.z = pose.position.z;
  t.rotation = pose.orientation;
  return matrix_from_transform(t);
}

struct AlignmentQuality {
  double fitness = std::numeric_limits<double>::infinity();
  double all_points_fitness = std::numeric_limits<double>::infinity();
  double inlier_ratio = 0.0;
  std::size_t inliers = 0;
};

static AlignmentQuality alignment_quality(
    const Cloud& aligned, const pcl::search::KdTree<pcl::PointXYZ>::Ptr& target,
    double squared_correspondence_distance) {
  AlignmentQuality quality;
  if (aligned.empty() || !target) return quality;
  double inlier_sum = 0.0, all_sum = 0.0;
  std::size_t finite_points = 0;
  std::vector<int> indices(1);
  std::vector<float> distances(1);
  for (const auto& point : aligned) {
    if (!pcl::isFinite(point) || target->nearestKSearch(point, 1, indices, distances) != 1 ||
        !std::isfinite(distances[0])) continue;
    all_sum += distances[0];
    ++finite_points;
    // PCL returns squared distances. Evaluate the same correspondences admitted
    // by GICP, rather than penalizing observations outside the saved map.
    if (distances[0] <= squared_correspondence_distance) {
      inlier_sum += distances[0];
      ++quality.inliers;
    }
  }
  if (quality.inliers) quality.fitness = inlier_sum / quality.inliers;
  if (finite_points) quality.all_points_fitness = all_sum / finite_points;
  quality.inlier_ratio = double(quality.inliers) / aligned.size();
  return quality;
}

class GicpLocalizer final : public rclcpp::Node {
 public:
  GicpLocalizer()
      : Node("gicp_localizer"), buffer_(get_clock()), listener_(buffer_), broadcaster_(this) {
    const auto map_path = declare_parameter<std::string>("map_file", "");
    const double map_leaf = declare_parameter("map_voxel_size", 0.05);
    source_leaf_ = declare_parameter("scan_voxel_size", 0.10);
    map_radius_ = declare_parameter("map_radius", 14.0);
    min_height_ = declare_parameter("min_height", 0.12);
    max_height_ = declare_parameter("max_height", 1.70);
    max_range_ = declare_parameter("max_range", 12.0);
    min_interval_ = declare_parameter("min_match_interval", 0.8);
    max_age_ = declare_parameter("max_cloud_age", 2.0);
    max_fitness_ = declare_parameter("max_fitness", 0.18);
    min_inlier_ratio_ = declare_parameter("min_inlier_ratio", 0.70);
    max_correction_ = declare_parameter("max_correction", 2.0);
    max_rotation_ = declare_parameter("max_rotation", 0.7);
    hold_time_ = declare_parameter("transform_hold_time", 3.0);
    const int iterations = declare_parameter("max_iterations", 30);
    const double correspondence = declare_parameter("max_correspondence_distance", 1.5);
    initial_correspondence_=correspondence;
    tracking_correspondence_=declare_parameter("tracking_correspondence_distance",.35);
    if (map_path.empty() || map_leaf <= 0 || source_leaf_ <= 0 || map_radius_ <= 0 ||
        max_age_ <= 0 || min_interval_ <= 0 || hold_time_ <= 0 ||
        !std::isfinite(correspondence) || correspondence <= 0 ||
        !std::isfinite(tracking_correspondence_) || tracking_correspondence_ <= 0 ||
        !std::isfinite(min_inlier_ratio_) || min_inlier_ratio_ <= 0 || min_inlier_ratio_ > 1) {
      throw std::runtime_error("invalid GICP localization parameters");
    }
    auto raw = Cloud::Ptr(new Cloud);
    if (pcl::io::loadPCDFile(map_path, *raw) < 0 || raw->empty()) {
      throw std::runtime_error("cannot load a nonempty optimized map PCD: " + map_path);
    }
    pcl::VoxelGrid<pcl::PointXYZ> voxel;
    voxel.setInputCloud(raw);
    voxel.setLeafSize(map_leaf, map_leaf, map_leaf);
    map_.reset(new Cloud);
    voxel.filter(*map_);
    if (map_->size() < 200) throw std::runtime_error("optimized PCD has too few points");
    RCLCPP_INFO(get_logger(), "GICP map: %zu points, %zu voxels", raw->size(), map_->size());
    gicp_.setMaximumIterations(iterations);
    gicp_.setMaxCorrespondenceDistance(correspondence);
    gicp_.setTransformationEpsilon(1e-4);
    gicp_.setEuclideanFitnessEpsilon(1e-4);
    pose_pub_ = create_publisher<geometry_msgs::msg::PoseWithCovarianceStamped>("/localization_pose", 10);
    quality_pub_ = create_publisher<std_msgs::msg::String>("/localization_status", rclcpp::QoS(1).best_effort());
    scan_sub_ = create_subscription<sensor_msgs::msg::PointCloud2>(
        "/cloud_registered_body", rclcpp::SensorDataQoS(),
        [this](sensor_msgs::msg::PointCloud2::ConstSharedPtr msg) { on_scan(*msg); });
    initial_sub_ = create_subscription<geometry_msgs::msg::PoseWithCovarianceStamped>(
        "/initialpose", 10,
        [this](geometry_msgs::msg::PoseWithCovarianceStamped::ConstSharedPtr msg) { on_initial_pose(*msg); });
    tf_group_=create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    timer_ = create_wall_timer(std::chrono::milliseconds(50), [this]() { publish_tf(); },tf_group_);
    RCLCPP_INFO(get_logger(), "Matching starts from the map/odom identity guess. Send /initialpose to reseed after a restart or relocation.");
  }

 private:
  Matrix lookup(const std::string& target, const std::string& source, const rclcpp::Time& stamp) {
    // Strict measurement-time TF. No tf2::TimePointZero in global localization.
    return matrix_from_transform(buffer_.lookupTransform(
        target, source, stamp, rclcpp::Duration::from_seconds(0.15)).transform);
  }

  void on_initial_pose(const geometry_msgs::msg::PoseWithCovarianceStamped& msg) {
    if (msg.header.frame_id != "map" ||
        (msg.header.stamp.sec == 0 && msg.header.stamp.nanosec == 0)) {
      RCLCPP_WARN(get_logger(), "/initialpose requires frame map and a real timestamp");
      return;
    }
    try {
      const Matrix map_base = matrix_from_pose(msg.pose.pose);
      const Matrix odom_base = lookup("odom", "base_footprint", rclcpp::Time(msg.header.stamp));
      {
        std::lock_guard<std::mutex> lock(state_mutex_);
        map_odom_ = map_base * odom_base.inverse();
        has_match_ = false;  // A seed is only a guess, never localization health.
      }
      last_processed_ = rclcpp::Time(0, 0, RCL_ROS_TIME);
      RCLCPP_INFO(get_logger(), "Received timestamped /initialpose; waiting for GICP confirmation");
    } catch (const std::exception& e) {
      RCLCPP_WARN(get_logger(), "Cannot apply /initialpose at its timestamp: %s", e.what());
    }
  }

  void on_scan(const sensor_msgs::msg::PointCloud2& msg) {
    if (msg.header.frame_id.empty() || (msg.header.stamp.sec == 0 && msg.header.stamp.nanosec == 0)) return;
    const rclcpp::Time stamp(msg.header.stamp);
    const double age = (get_clock()->now() - stamp).seconds();
    if (age < -0.2 || age > max_age_) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
                           "Point cloud clock offset/latency %.2f s; check chrony and MID360 time sync", age);
      return;
    }
    if (last_processed_.nanoseconds() != 0) {
      const double dt = (stamp - last_processed_).seconds();
      if (dt < -0.1) {
        std::lock_guard<std::mutex> lock(state_mutex_);
        has_match_ = false;  // Sensor clock restarted; revalidate alignment.
      }
      if (dt >= 0.0 && dt < min_interval_) return;
    }
    last_processed_ = stamp;
    try {
      const Matrix odom_body = lookup("odom", msg.header.frame_id, stamp);
      const Matrix footprint_body = lookup("base_footprint", msg.header.frame_id, stamp);
      const Matrix odom_base = lookup("odom", "base_footprint", stamp);
      Cloud input;
      pcl::fromROSMsg(msg, input);
      auto filtered = Cloud::Ptr(new Cloud);
      filtered->reserve(input.size());
      const double range_sq_max = max_range_ * max_range_;
      for (const auto& p : input.points) {
        const double range_sq = double(p.x) * p.x + double(p.y) * p.y + double(p.z) * p.z;
        if (!std::isfinite(range_sq) || range_sq > range_sq_max) continue;
        const Eigen::Vector4f v = footprint_body * Eigen::Vector4f(p.x, p.y, p.z, 1.0f);
        if (v.z() >= min_height_ && v.z() <= max_height_) filtered->push_back(p);
      }
      if (filtered->size() < 150) return;
      auto source = Cloud::Ptr(new Cloud);
      pcl::VoxelGrid<pcl::PointXYZ> voxel;
      voxel.setInputCloud(filtered);
      voxel.setLeafSize(source_leaf_, source_leaf_, source_leaf_);
      voxel.filter(*source);
      if (source->size() < 100) return;
      const Matrix guess = map_odom_ * odom_body;
      pcl::CropBox<pcl::PointXYZ> crop;
      crop.setInputCloud(map_);
      crop.setMin(Eigen::Vector4f(guess(0, 3) - map_radius_, guess(1, 3) - map_radius_,
                                  guess(2, 3) - max_height_ - 2.0, 1.0));
      crop.setMax(Eigen::Vector4f(guess(0, 3) + map_radius_, guess(1, 3) + map_radius_,
                                  guess(2, 3) + max_height_ + 2.0, 1.0));
      auto target = Cloud::Ptr(new Cloud);
      crop.filter(*target);
      if (target->size() < 200) return;
      gicp_.setInputSource(source);
      gicp_.setInputTarget(target);
      // Initialization/reseeding needs a broader search. Once odometry gives
      // a close prediction, ignore distant correspondences (e.g. people or
      // another face of nearby furniture) rather than pulling the pose to them.
      const double correspondence=has_match_ ? std::min(initial_correspondence_,tracking_correspondence_) :
                                             initial_correspondence_;
      gicp_.setMaxCorrespondenceDistance(correspondence);
      Cloud aligned;
      gicp_.align(aligned, guess);
      if (!gicp_.hasConverged()) return;
      const auto quality = alignment_quality(
          aligned, gicp_.getSearchMethodTarget(), correspondence*correspondence);
      const double fitness = quality.fitness;
      const Matrix result = gicp_.getFinalTransformation();
      const Matrix correction = result * guess.inverse();
      const Eigen::AngleAxisf angle(correction.block<3, 3>(0, 0));
      const bool rejected = !std::isfinite(fitness) || fitness > max_fitness_ ||
          quality.inliers < 100 || quality.inlier_ratio < min_inlier_ratio_ ||
          correction.block<3, 1>(0, 3).norm() > max_correction_ ||
          std::abs(angle.angle()) > max_rotation_;
      // Small, observational diagnostics only. Keep the acceptance criteria unchanged.
      if (quality_pub_->get_subscription_count() != 0) {
        std::ostringstream text;
        text << "{\"state\":\"" << (rejected ? "rejected" : "matched") << "\",\"fitness_m2\":";
        if (std::isfinite(fitness)) text << fitness; else text << "null";
        text << ",\"inlier_ratio\":" << quality.inlier_ratio
             << ",\"source_stamp_s\":" << std::fixed << stamp.seconds() << "}";
        std_msgs::msg::String status;
        status.data = text.str();
        quality_pub_->publish(status);
      }
      if (rejected) {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 3000,
                             "GICP rejected: fitness %.3f, inliers %.1f%% (%zu/%zu), "
                             "all-points fitness %.3f, correction %.2f m / %.2f rad",
                             fitness, quality.inlier_ratio * 100.0, quality.inliers, aligned.size(),
                             quality.all_points_fitness, correction.block<3, 1>(0, 3).norm(), angle.angle());
        if (!has_match_) {
          RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
              "地图定位尚未初始化，map->odom 暂未发布，机器人模型可能无法显示。请在 RViz 用 2D Pose Estimate 设置实际位置和朝向。");
        }
        return;
      }
      const bool initializing = !has_match_;
      {
        std::lock_guard<std::mutex> lock(state_mutex_);
        map_odom_ = result * odom_body.inverse();
        has_match_ = true;
        last_match_time_ = get_clock()->now();
      }
      publish_pose(stamp, map_odom_ * odom_base, fitness);
      if (initializing) {
        RCLCPP_INFO(get_logger(), "GICP initialized: fitness %.3f, inliers %.1f%% (%zu/%zu)",
                    fitness, quality.inlier_ratio * 100.0, quality.inliers, aligned.size());
      }
    } catch (const std::exception& e) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 3000,
                           "GICP skipped: sensor-time TF or cloud unavailable: %s", e.what());
    }
  }

  void publish_pose(const rclcpp::Time& stamp, const Matrix& map_base, double fitness) {
    geometry_msgs::msg::PoseWithCovarianceStamped msg;
    msg.header.frame_id = "map";
    msg.header.stamp = stamp;
    const Eigen::Quaternionf q(map_base.block<3, 3>(0, 0));
    msg.pose.pose.position.x = map_base(0, 3);
    msg.pose.pose.position.y = map_base(1, 3);
    msg.pose.pose.position.z = map_base(2, 3);
    msg.pose.pose.orientation.x = q.x();
    msg.pose.pose.orientation.y = q.y();
    msg.pose.pose.orientation.z = q.z();
    msg.pose.pose.orientation.w = q.w();
    // Conservative residual-based proxy. GICP's fitness is not a true covariance.
    const double variance = std::max(0.05, fitness);
    for (int i = 0; i < 6; ++i) msg.pose.covariance[i * 6 + i] = variance;
    msg.pose.covariance[14] = variance * 2.0;
    msg.pose.covariance[35] = variance * 2.0;
    pose_pub_->publish(msg);
  }

  void publish_tf() {
    Matrix estimate;
    {
      // Only snapshot the accepted estimate here. Never hold this lock over
      // GICP/TF lookup: fine registration must not starve the 20 Hz publisher.
      std::lock_guard<std::mutex> lock(state_mutex_);
      const double age=(get_clock()->now()-last_match_time_).seconds();
      if (!has_match_ || age<-.2 || age>hold_time_) return;
      estimate=map_odom_;
    }
    geometry_msgs::msg::TransformStamped msg;
    msg.header.frame_id = "map";
    msg.child_frame_id = "odom";
    // The estimate came from exact sensor-time TF. Refresh only its validity stamp for Nav2.
    msg.header.stamp = get_clock()->now();
    msg.transform.translation.x = estimate(0, 3);
    msg.transform.translation.y = estimate(1, 3);
    msg.transform.translation.z = estimate(2, 3);
    const Eigen::Quaternionf q(estimate.block<3, 3>(0, 0));
    msg.transform.rotation.x = q.x();
    msg.transform.rotation.y = q.y();
    msg.transform.rotation.z = q.z();
    msg.transform.rotation.w = q.w();
    broadcaster_.sendTransform(msg);
  }

  double source_leaf_, map_radius_, min_height_, max_height_, max_range_;
  double min_interval_, max_age_, max_fitness_, max_correction_, max_rotation_, hold_time_;
  double min_inlier_ratio_, initial_correspondence_, tracking_correspondence_;
  Cloud::Ptr map_;
  pcl::GeneralizedIterativeClosestPoint<pcl::PointXYZ, pcl::PointXYZ> gicp_;
  tf2_ros::Buffer buffer_;
  tf2_ros::TransformListener listener_;
  tf2_ros::TransformBroadcaster broadcaster_;
  rclcpp::Publisher<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr pose_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr quality_pub_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr scan_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr initial_sub_;
  rclcpp::TimerBase::SharedPtr timer_;
  std::mutex state_mutex_;
  rclcpp::CallbackGroup::SharedPtr tf_group_;
  Matrix map_odom_ = Matrix::Identity();
  rclcpp::Time last_processed_{0, 0, RCL_ROS_TIME};
  rclcpp::Time last_match_time_{0, 0, RCL_ROS_TIME};
  bool has_match_ = false;
};

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  try {
    // Scan/initial-pose callbacks remain serialized in the default group;
    // only the bounded TF publisher runs in parallel, using a locked snapshot.
    auto node=std::make_shared<GicpLocalizer>();
    rclcpp::executors::MultiThreadedExecutor executor(rclcpp::ExecutorOptions(),2);
    executor.add_node(node);
    executor.spin();
  } catch (const std::exception& e) {
    RCLCPP_FATAL(rclcpp::get_logger("gicp_localizer"), "%s", e.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
