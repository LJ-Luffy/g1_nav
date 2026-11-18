#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <limits>
#include <memory>
#include <stdexcept>
#include <vector>
#include <mutex>

#include <nav2_costmap_2d/obstacle_layer.hpp>
#include <pluginlib/class_list_macros.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>
#include <std_msgs/msg/string.hpp>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

namespace g1_navigation {

// tf2_sensor_msgs transforms XYZ but leaves extra fields untouched. These
// explicitly named origins are in odom, regardless of the cloud's target
// frame. Transform them once per scan, not once per return.
bool measuredRayOrigins(const nav2_costmap_2d::Observation& observation,
    const std::string& frame,tf2_ros::Buffer* buffer,std::vector<geometry_msgs::msg::Point>& origins) {
  const auto& cloud=*observation.cloud_;origins.clear();unsigned present=0;
  for(const auto* name:{"ray_odom_x","ray_odom_y","ray_odom_z"}) {
    const auto field=std::find_if(cloud.fields.begin(),cloud.fields.end(),[&](const auto& f){return f.name==name;});
    if(field==cloud.fields.end())continue;
    if(field->datatype!=sensor_msgs::msg::PointField::FLOAT32||field->count!=1||field->offset+4>cloud.point_step)return false;
    ++present;
  }
  if(!present)return true; // Existing instantaneous/synthetic observation.
  if(present!=3)return false;
  tf2::Transform transform=tf2::Transform::getIdentity();
  try {
    if(frame!="odom") {
      if(!buffer)return false;
      tf2::fromMsg(buffer->lookupTransform(frame,"odom",rclcpp::Time(cloud.header.stamp)).transform,transform);
    }
    sensor_msgs::PointCloud2ConstIterator<float> x(cloud,"ray_odom_x"),y(cloud,"ray_odom_y"),z(cloud,"ray_odom_z");
    origins.reserve(size_t(cloud.width)*cloud.height);
    for(;x!=x.end();++x,++y,++z) {
      if(!std::isfinite(*x+*y+*z))return false;
      const auto p=transform*tf2::Vector3(*x,*y,*z);geometry_msgs::msg::Point value;
      value.x=p.x();value.y=p.y();value.z=p.z();origins.push_back(value);
    }
    return true;
  }catch(const std::exception&) {return false;}
}

// Preserve Humble's standard obstacle algorithm. Only its hardcoded
// SensorDataQoS changes for the simulator's reliable dense-cloud publishers.
class ReliableSimulationObstacleLayer final : public nav2_costmap_2d::ObstacleLayer {
 public:
  void onInitialize() override {
    nav2_costmap_2d::ObstacleLayer::onInitialize();
    auto node=node_.lock();
    if (!node || !node->get_parameter("use_sim_time").as_bool())
      throw std::runtime_error("ReliableSimulationObstacleLayer is simulation-only");
    for (const auto& subscriber : observation_subscribers_) {
      const auto cloud=std::dynamic_pointer_cast<message_filters::Subscriber<
          sensor_msgs::msg::PointCloud2,rclcpp_lifecycle::LifecycleNode>>(subscriber);
      if (cloud) cloud->subscribe(node,cloud->getTopic(),rclcpp::QoS(3).reliable().get_rmw_qos_profile());
    }
    RCLCPP_INFO(logger_, "Standard obstacle algorithm with reliable simulation cloud readers");
  }
};

// Keep Nav2's observation buffers, bounds and static-layer composition.
// Mark only fresh observations and require independent, fresh clearing rays
// through that height within a short evidence window. A ray above/below an object,
// an old cached cloud, or an occluded cell is not evidence that it disappeared.
// Near and far cells have separately bounded evidence holds. Fresh hits and
// foreground occlusion refresh the corresponding observation history.
// Expiry of unsupported evidence is not a measurement of free space.
// Hardware and simulation share this evidence policy. A single labelled scan
// provides both occupied endpoints and measured free rays; no cross-topic
// synchronization or independent clearing heartbeat is required.
class ConfirmedObstacleLayer : public nav2_costmap_2d::ObstacleLayer {
 public:
  void onInitialize() override {
    nav2_costmap_2d::ObstacleLayer::onInitialize();
    declareParameter("clearing_confirmations", rclcpp::ParameterValue(1));
    declareParameter("max_observation_age", rclcpp::ParameterValue(0.4));
    declareParameter("clearing_window", rclcpp::ParameterValue(1.5));
    declareParameter("use_obstacle_flag", rclcpp::ParameterValue(true));
    declareParameter("memory_time", rclcpp::ParameterValue(3.0));
    declareParameter("far_memory_time", rclcpp::ParameterValue(0.8));
    declareParameter("near_obstacle_hold_distance", rclcpp::ParameterValue(0.9));
    auto node = node_.lock();
    if (!node) throw std::runtime_error("obstacle layer node expired");
    if (node->get_parameter("use_sim_time").as_bool()) {
      for (const auto& subscriber : observation_subscribers_) {
        const auto cloud=std::dynamic_pointer_cast<message_filters::Subscriber<
            sensor_msgs::msg::PointCloud2,rclcpp_lifecycle::LifecycleNode>>(subscriber);
        if (cloud) cloud->subscribe(node,cloud->getTopic(),rclcpp::QoS(3).reliable().get_rmw_qos_profile());
      }
    }
    node->get_parameter(name_ + ".clearing_confirmations", confirmations_);
    node->get_parameter(name_ + ".max_observation_age", max_age_);
    node->get_parameter(name_ + ".clearing_window", clearing_window_);
    node->get_parameter(name_ + ".use_obstacle_flag", use_obstacle_flag_);
    node->get_parameter(name_ + ".memory_time", memory_time_);
    node->get_parameter(name_ + ".far_memory_time", far_memory_time_);
    node->get_parameter(name_ + ".near_obstacle_hold_distance", near_hold_distance_);
    status_publisher_ = rclcpp::create_publisher<std_msgs::msg::String>(
        node, "/g1_navigation/obstacle_status", rclcpp::QoS(2).best_effort());
    if (confirmations_ < 1 || confirmations_ > 10 || !std::isfinite(max_age_) || max_age_ <= 0 ||
        !std::isfinite(clearing_window_) || clearing_window_ < 0.5 || clearing_window_ > 3.0 ||
        !std::isfinite(memory_time_) || memory_time_ < 1.0 || memory_time_ > 30.0 ||
        !std::isfinite(far_memory_time_) || far_memory_time_ <= 0 || far_memory_time_ > memory_time_ ||
        !std::isfinite(near_hold_distance_) || near_hold_distance_ < 0.0) {
      throw std::runtime_error("invalid obstacle clearing confirmation parameters");
    }
    footprint_clearing_enabled_ = false;
    clearEvidence();
    RCLCPP_INFO(logger_, "3-D obstacle clearing: %d fresh ray confirmation(s), %.2f s evidence window, near/far memory %.2f/%.2f s",
                confirmations_, clearing_window_, memory_time_, far_memory_time_);
  }

  void matchSize() override {
    nav2_costmap_2d::CostmapLayer::matchSize();
    clearEvidence();
  }

  void reset() override {
    std::lock_guard<mutex_t> lock(*getMutex());
    nav2_costmap_2d::ObstacleLayer::reset();
    // Humble's ClearEntireCostmap calls resetLayers(), regardless of
    // isClearable(). Recovery must not erase an unobserved/occluded obstacle.
    // Do not replay a cached pre-reset frame as a new clearing confirmation,
    // or let the base class declare stale observations current for one cycle.
    was_reset_ = false;
    preserveEvidence();
  }

  bool isClearable() override { return false; }

  void clearArea(int x0, int y0, int xn, int yn, bool invert) override {
    std::lock_guard<mutex_t> lock(*getMutex());
    nav2_costmap_2d::CostmapLayer::clearArea(x0, y0, xn, yn, invert);
    preserveEvidence();
  }

  void updateOrigin(double x, double y) override {
    const double old_x = getOriginX(), old_y = getOriginY();
    nav2_costmap_2d::Costmap2D::updateOrigin(x, y);
    const int dx = std::lround((getOriginX() - old_x) / getResolution());
    const int dy = std::lround((getOriginY() - old_y) / getResolution());
    if (dx == 0 && dy == 0) return;
    const int width = getSizeInCellsX(), height = getSizeInCellsY();
    if (columns_.size() != static_cast<size_t>(width * height)) { clearEvidence(); return; }
    std::vector<Column> shifted(columns_.size());
    std::vector<size_t> shifted_active;
    shifted_active.reserve(active_columns_.size());
    for (const size_t index : active_columns_) {
      const int cx = static_cast<int>(index % width) - dx;
      const int cy = static_cast<int>(index / width) - dy;
      if (cx >= 0 && cy >= 0 && cx < width && cy < height) {
        const size_t next = cy * width + cx;
        shifted[next] = std::move(columns_[index]);
        shifted_active.push_back(next);
      }
    }
    columns_.swap(shifted);
    active_columns_.swap(shifted_active);
  }

  void updateBounds(double robot_x, double robot_y, double /*yaw*/,
                    double* min_x, double* min_y, double* max_x, double* max_y) override {
    std::lock_guard<mutex_t> lock(*getMutex());
    if (!enabled_) return;
    const auto start = std::chrono::steady_clock::now();
    robot_x_ = robot_x;
    robot_y_ = robot_y;
    confirmation_radius_=getResolution();
    for(const auto& p:layered_costmap_->getFootprint())
      confirmation_radius_=std::max(confirmation_radius_,std::hypot(p.x,p.y)+getResolution());
    if (rolling_window_) {
      updateOrigin(robot_x - getSizeInMetersX() / 2, robot_y - getSizeInMetersY() / 2);
    }
    if (columns_.size() != getSizeInCellsX() * getSizeInCellsY()) clearEvidence();
    // The walking polygon must not erase a real obstacle inside its margins.
    footprint_clearing_enabled_ = false;
    useExtraBounds(min_x, min_y, max_x, max_y);
    std::vector<nav2_costmap_2d::Observation> observations, clearing;
    const bool marking_current = use_obstacle_flag_ ? true : getMarkingObservations(observations);
    const bool clearing_current = getClearingObservations(clearing);
    for (const auto& observation : observations) rememberMarking(observation);
    for (const auto& observation : clearing) {
      raytraceFreespace(observation, min_x, min_y, max_x, max_y);
    }
    // Do not call the base marking pass: it replays cached/stale observations
    // without a measurement-age check, and uses a different 2-D range test.
    // Every lethal cell in this layer must have a remembered fresh 3-D hit.
    restoreOccupied(min_x, min_y, max_x, max_y);
    // Nav2's buffer freshness is based on receipt time. A delayed TF/message
    // queue must not make an old measurement current again.
    current_ = marking_current && clearing_current && fresh(last_marking_stamp_) && fresh(last_clear_stamp_);
    reportStatus(start);
  }

 protected:
  void raytraceFreespace(const nav2_costmap_2d::Observation& observation,
                        double* min_x, double* min_y, double* max_x, double* max_y) override {
    const auto& cloud = *observation.cloud_;
    const int64_t stamp = rclcpp::Time(cloud.header.stamp).nanoseconds();
    if (!cloud.width || !cloud.height || !fresh(stamp) || stamp <= last_clear_stamp_) return;
    std::vector<geometry_msgs::msg::Point> origins;
    if(!measuredRayOrigins(observation,global_frame_,tf_,origins))return;
    // The classification and all rays belong to this same measurement. Reading
    // two independently queued marking/clearing topics can mix different scans
    // and erase a visible foreground object using a newer background ray.
    if (use_obstacle_flag_ && !rememberMarking(observation)) return;
    checked_in_scan_.resize(columns_.size(), 0);
    for (const size_t index : active_columns_) checked_in_scan_[index] = 0;
    sensor_msgs::PointCloud2ConstIterator<float> x(cloud, "x"), y(cloud, "y"), z(cloud, "z");
    size_t point_index=0;
    for (; x != x.end(); ++x, ++y, ++z,++point_index) {
      if (std::isfinite(*x) && std::isfinite(*y) && std::isfinite(*z)) {
        observeRay(observation, origins.empty()?observation.origin_:origins[point_index], *x, *y, *z, stamp);
      }
    }
    // A ray may never revisit an old height (no background return, sparse
    // coverage or a changed viewpoint). Use the short far-field hold or the
    // longer near-field hold without extending either during a sensor outage.
    // Age only on fresh, validated sensor observations;
    // an input outage must not empty the map. Foreground occlusion extends the
    // memory instead of treating a hidden object as observed free space.
    expireUnobserved(observation, stamp,origins);
    for (const size_t index : active_columns_) {
      auto& column = columns_[index];
      const bool occupied = std::any_of(column.begin(), column.end(), [](const Band& b) { return b.marked; });
      for (auto& band : column) {
        if (band.first_free_stamp && (stamp - band.first_free_stamp) * 1e-9 > clearing_window_) {
          band.count = 0;
          band.first_free_stamp = 0;
        }
        if (band.free_stamp == stamp && band.hit_stamp < stamp) {
          if (!band.count) band.first_free_stamp = stamp;
          ++band.count;
        }
        // MID-360 uses a non-repeating pattern. A frame which does not cross
        // this voxel is unknown, not evidence that the object has returned.
        // New hits reset the count in rememberMarking(); stale/duplicate frames
        // never reach here, and old evidence expires without erasing an object.
      }
      const int required = protectedCell(index) ? std::max(2, confirmations_) : confirmations_;
      column.erase(std::remove_if(column.begin(), column.end(),
          [this, required](const Band& band) {
            if (band.count >= required) { ++ray_cleared_bands_; return true; }
            if (band.expired) { ++expired_bands_; return true; }
            return false;
          }), column.end());
      if (occupied && std::none_of(column.begin(), column.end(), [](const Band& b) { return b.marked; })) {
        // The 2-D Bresenham pass can miss a cell crossed near a corner. Clear
        // the confirmed cell explicitly, including its old inflation bounds.
        costmap_[index] = nav2_costmap_2d::FREE_SPACE;
        double x, y;
        mapToWorld(index % getSizeInCellsX(), index / getSizeInCellsX(), x, y);
        const double half = getResolution() / 2;
        touch(x - half, y - half, min_x, min_y, max_x, max_y);
        touch(x + half, y + half, min_x, min_y, max_x, max_y);
      }
    }
    active_columns_.erase(std::remove_if(active_columns_.begin(), active_columns_.end(),
        [this](size_t index) { return columns_[index].empty(); }), active_columns_.end());
    last_clear_stamp_ = stamp;
    nav2_costmap_2d::ObstacleLayer::raytraceFreespace(observation, min_x, min_y, max_x, max_y);
    restoreOccupied(min_x, min_y, max_x, max_y);
  }

 private:
  struct Band {
    int height;
    int64_t hit_stamp;
    int64_t free_stamp = 0;
    int64_t first_free_stamp = 0;
    int count = 0;
    int64_t occluded_stamp = 0;
    bool expired = false;
    bool marked = false;
    bool repeated = false;
  };
  using Column = std::vector<Band>;
  static constexpr double height_resolution_ = 0.05;

  bool protectedCell(size_t index) const {
    double x, y;
    mapToWorld(index % getSizeInCellsX(), index / getSizeInCellsX(), x, y);
    return std::hypot(x-robot_x_, y-robot_y_) <= near_hold_distance_+getResolution();
  }

  double holdTime(const Band& band, bool nearby) const {
    return nearby && band.repeated ? memory_time_ : far_memory_time_;
  }

  void clearEvidence() {
    columns_.clear();
    columns_.resize(getSizeInCellsX() * getSizeInCellsY());
    active_columns_.clear();
    checked_in_scan_.clear();
    last_marking_stamp_ = last_clear_stamp_ = 0;
  }

  void preserveEvidence() {
    for (const size_t index : active_columns_) {
      for (auto& band : columns_[index]) {
        band.count = 0; band.free_stamp = 0; band.first_free_stamp = 0;
      }
    }
    double min_x = getOriginX(), min_y = getOriginY();
    double max_x = min_x + getSizeInMetersX(), max_y = min_y + getSizeInMetersY();
    restoreOccupied(&min_x, &min_y, &max_x, &max_y);
    addExtraBounds(min_x, min_y, max_x, max_y);
  }

  bool fresh(int64_t stamp) const {
    if (stamp <= 0) return false;
    const double age = (clock_->now().nanoseconds() - stamp) * 1e-9;
    return age >= -0.2 && age <= max_age_;
  }

  bool rememberMarking(const nav2_costmap_2d::Observation& observation) {
    const auto& cloud = *observation.cloud_;
    const int64_t stamp = rclcpp::Time(cloud.header.stamp).nanoseconds();
    if (!fresh(stamp)) return false;
    if (stamp <= last_marking_stamp_) return stamp == last_marking_stamp_;
    std::unique_ptr<sensor_msgs::PointCloud2ConstIterator<float>> label;
    if (use_obstacle_flag_) {
      const auto field = std::find_if(cloud.fields.begin(), cloud.fields.end(),
          [](const auto& f) { return f.name == "obstacle"; });
      if (field == cloud.fields.end() || field->datatype != sensor_msgs::msg::PointField::FLOAT32 ||
          field->count != 1 || field->offset + sizeof(float) > cloud.point_step) return false;
      sensor_msgs::PointCloud2ConstIterator<float> check(cloud, "obstacle");
      for (; check != check.end(); ++check) if (*check != 0.0f && *check != 1.0f) return false;
      label = std::make_unique<sensor_msgs::PointCloud2ConstIterator<float>>(cloud, "obstacle");
    }
    sensor_msgs::PointCloud2ConstIterator<float> x(cloud, "x"), y(cloud, "y"), z(cloud, "z");
    for (; x != x.end(); ++x, ++y, ++z) {
      if (label) {
        const bool obstacle = **label == 1.0f;
        ++(*label);
        if (!obstacle) continue;
      }
      if (!std::isfinite(*x) || !std::isfinite(*y) || !std::isfinite(*z) ||
          *z < min_obstacle_height_ || *z > max_obstacle_height_) continue;
      const auto& origin = observation.origin_;
      const double range = std::sqrt(std::pow(*x - origin.x, 2) + std::pow(*y - origin.y, 2) +
                                     std::pow(*z - origin.z, 2));
      if (range < observation.obstacle_min_range_ || range >= observation.obstacle_max_range_) continue;
      unsigned int mx, my;
      if (!worldToMap(*x, *y, mx, my)) continue;
      const size_t index = getIndex(mx, my);
      auto& column = columns_[index];
      if (column.empty()) active_columns_.push_back(index);
      const int height = std::floor(*z / height_resolution_);
      auto found = std::find_if(column.begin(), column.end(),
          [height](const Band& band) { return band.height == height; });
      if (found == column.end()) {
        Band band{height,stamp};
        band.marked = std::hypot(*x - robot_x_, *y - robot_y_) > confirmation_radius_;
        column.push_back(band);
      } else {
        // Do not flash a whole inflation field for one near-body scan.
        // Require consecutive observed scans: intermittent speckles inside
        // the age window must not confirm one another after a missed hit.
        // The raw velocity guard still acts on its separate first-scan branch.
        if (stamp > found->hit_stamp && (stamp - found->hit_stamp) * 1e-9 <= max_age_ &&
            (found->marked || found->hit_stamp == last_marking_stamp_)) {
          found->marked = true;
          found->repeated = true;
        }
        found->hit_stamp = stamp; found->count = 0; found->first_free_stamp = 0;
      }
    }
    last_marking_stamp_ = stamp;
    return true;
  }

  static bool clipAxis(double origin, double delta, double low, double high,
                       double& enter, double& leave) {
    if (std::abs(delta) < 1e-12) return origin >= low && origin <= high;
    const double a = (low - origin) / delta, b = (high - origin) / delta;
    enter = std::max(enter, std::min(a, b));
    leave = std::min(leave, std::max(a, b));
    return enter <= leave;
  }

  void expireUnobserved(const nav2_costmap_2d::Observation& observation, int64_t stamp,
                       const std::vector<geometry_msgs::msg::Point>& origins) {
    // Most cells are empty or freshly seen. Build an angular index only when
    // old evidence actually needs a decision, keeping the normal update cheap.
    const bool old = std::any_of(active_columns_.begin(), active_columns_.end(), [&](size_t index) {
      const bool nearby = protectedCell(index);
      const auto& column = columns_[index];
      return std::any_of(column.begin(), column.end(), [&](const Band& band) {
        return (stamp - band.hit_stamp) * 1e-9 > holdTime(band, nearby);
      });
    });
    if (!old) return;
    constexpr double angle_step = 0.008726646259971648;  // Half a degree.
    constexpr int azimuth_bins = 720, elevation_bins = 361;
    struct Return { double x, y, z, range; geometry_msgs::msg::Point origin; };
    std::vector<int> return_index(azimuth_bins * elevation_bins, -1);
    std::vector<Return> returns;
    returns.reserve(observation.cloud_->width * observation.cloud_->height);
    double closest_return = std::numeric_limits<double>::infinity();
    const auto& origin = observation.origin_;
    double origin_motion=0.;
    const auto bin = [&](double dx, double dy, double dz) {
      int azimuth = static_cast<int>(std::floor((std::atan2(dy, dx) + M_PI) / angle_step));
      azimuth = (azimuth % azimuth_bins + azimuth_bins) % azimuth_bins;
      const int elevation = std::clamp(static_cast<int>(std::floor(
          (std::atan2(dz, std::hypot(dx, dy)) + M_PI_2) / angle_step)), 0, elevation_bins - 1);
      return std::make_pair(azimuth, elevation);
    };
    sensor_msgs::PointCloud2ConstIterator<float> x(*observation.cloud_, "x"),
        y(*observation.cloud_, "y"), z(*observation.cloud_, "z");
    size_t point_index=0;
    for (; x != x.end(); ++x, ++y, ++z,++point_index) {
      if (!std::isfinite(*x) || !std::isfinite(*y) || !std::isfinite(*z)) continue;
      const double dx = *x - origin.x, dy = *y - origin.y, dz = *z - origin.z;
      const double range = std::sqrt(dx * dx + dy * dy + dz * dz);
      const auto& ray_origin=origins.empty()?origin:origins[point_index];
      origin_motion=std::max(origin_motion,std::hypot(std::hypot(ray_origin.x-origin.x,ray_origin.y-origin.y),ray_origin.z-origin.z));
      if (range < height_resolution_ || range > observation.raytrace_max_range_) continue;
      closest_return = std::min(closest_return, range);
      const auto cell = bin(dx, dy, dz);
      const int key = cell.first * elevation_bins + cell.second;
      auto& slot = return_index[key];
      if (slot < 0) {
        slot = static_cast<int>(returns.size());
        returns.push_back({*x, *y, *z, range,ray_origin});
      } else if (range < returns[slot].range) returns[slot] = {*x, *y, *z, range,ray_origin};
    }
    const double half = getResolution() / 2;
    const double radius = std::sqrt(2 * half * half + height_resolution_ * height_resolution_ / 4);
    size_t expired = 0;
    for (const size_t index : active_columns_) {
      auto& column = columns_[index];
      if (column.empty()) continue;
      const bool nearby = protectedCell(index);
      double cx, cy;
      mapToWorld(index % getSizeInCellsX(), index / getSizeInCellsX(), cx, cy);
      for (auto& band : column) {
        // A fresh hit at one height must not renew another height's memory.
        const double hold = holdTime(band, nearby);
        if ((stamp - band.hit_stamp) * 1e-9 <= hold) continue;
        if (!band.marked) {
          band.expired = true;
          ++expired;
          continue;
        }
        if (confirmations_ == 1 && band.free_stamp == stamp) continue;
        const double bottom = band.height * height_resolution_;
        const double dx = cx - origin.x, dy = cy - origin.y;
        const double dz = bottom + height_resolution_ / 2 - origin.z;
        const double range = std::sqrt(dx * dx + dy * dy + dz * dz);
        const auto direction = bin(dx, dy, dz);
        const int spread = std::min(90, 1 + static_cast<int>(std::ceil(
            std::atan2(radius+origin_motion, std::max(range, radius)) / angle_step)));
        bool occluded = false;
        // No measured foreground can cast a shadow on a nearer voxel. This
        // also bounds work for old points very close to the sensor origin.
        for (int da = -spread; range - radius > closest_return + height_resolution_ &&
             da <= spread && !occluded; ++da) {
          const int azimuth = (direction.first + da + azimuth_bins) % azimuth_bins;
          for (int de = -spread; de <= spread && !occluded; ++de) {
            const int elevation = direction.second + de;
            if (elevation < 0 || elevation >= elevation_bins) continue;
            const int slot = return_index[azimuth * elevation_bins + elevation];
            if (slot < 0 || returns[slot].range + height_resolution_ >= range - radius) continue;
            const auto& p = returns[slot];
            double enter = 0, leave = std::numeric_limits<double>::infinity();
            constexpr double epsilon = 1e-5;  // FLOAT32 ray/TF rounding at voxel faces.
            // Extend the measured ray only to test its shadow; it never counts
            // as a clearing ray or invents a measurement behind the endpoint.
            if (clipAxis(p.origin.x, p.x - p.origin.x, cx - half - epsilon, cx + half + epsilon, enter, leave) &&
                clipAxis(p.origin.y, p.y - p.origin.y, cy - half - epsilon, cy + half + epsilon, enter, leave) &&
                clipAxis(p.origin.z, p.z - p.origin.z, bottom - epsilon, bottom + height_resolution_ + epsilon, enter, leave) &&
                enter > 1.0 + height_resolution_ / p.range) occluded = true;
          }
        }
        if (occluded) band.occluded_stamp = stamp;
        if ((stamp - std::max(band.hit_stamp, band.occluded_stamp)) * 1e-9 > hold) {
          // Use the normal cell-removal path to clear this cell and its
          // inflation bounds. This is aged dynamic evidence, not proved free.
          band.expired = true;
          ++expired;
        }
      }
    }
    if (expired) {
      RCLCPP_INFO_THROTTLE(logger_, *clock_, 2000,
          "Expired %zu unsupported dynamic height cells (near/far hold %.2f/%.2f s); static map remains authoritative",
          expired, memory_time_, far_memory_time_);
    }
  }

  void observeRay(const nav2_costmap_2d::Observation& observation,
                  const geometry_msgs::msg::Point& o,double x, double y, double z, int64_t stamp) {
    const double dx = x - o.x, dy = y - o.y, dz = z - o.z;
    const double length = std::sqrt(dx * dx + dy * dy + dz * dz);
    if (length < height_resolution_) return;
    double enter = std::max(0.0, observation.raytrace_min_range_ / length);
    // Exclude the measured endpoint voxel; a return does not clear itself.
    double leave = std::min(1.0 - height_resolution_ / length, observation.raytrace_max_range_ / length);
    if (leave <= enter || !clipAxis(o.x, dx, getOriginX(),
        getOriginX() + getSizeInCellsX() * getResolution() - 1e-8, enter, leave) ||
        !clipAxis(o.y, dy, getOriginY(),
        getOriginY() + getSizeInCellsY() * getResolution() - 1e-8, enter, leave)) return;
    unsigned int x0, y0, x1, y1;
    if (!worldToMap(o.x + dx * enter, o.y + dy * enter, x0, y0) ||
        !worldToMap(o.x + dx * leave, o.y + dy * leave, x1, y1)) return;
    // Traverse the actual ray, rather than the line between cell centres.
    // Integer Bresenham can skip cells that the real beam crosses, leaving
    // permanent bands even with repeated, geometrically valid clearing rays.
    constexpr double epsilon = 1e-5;  // PointCloud2 float/TF rounding, metres.
    const double time_epsilon = epsilon / std::max({std::abs(dx), std::abs(dy), 1e-12});
    const auto inspect = [&](int mx, int my, double a, double b) {
      if (mx < 0 || my < 0 || mx >= static_cast<int>(getSizeInCellsX()) ||
          my >= static_cast<int>(getSizeInCellsY())) return;
      auto& column = columns_[getIndex(mx, my)];
      if (column.empty()) return;
      const auto index = getIndex(mx, my);
      if (checked_in_scan_[index]) return;
      // DDA already supplies the interval inside this cell. Reusing it avoids
      // intersecting every occupied cell with the same ray a second time.
      a = std::max(enter, a - time_epsilon);
      b = std::min(leave, b + time_epsilon);
      if (b < a) return;
      const double za = o.z + dz * a, zb = o.z + dz * b;
      bool complete = true;
      for (auto& band : column) {
        if (band.hit_stamp >= stamp || band.free_stamp == stamp) continue;
        const double bottom = band.height * height_resolution_;
        if (std::max(za, zb) >= bottom - epsilon &&
            std::min(za, zb) <= bottom + height_resolution_ + epsilon) {
          band.free_stamp = stamp;
        }
        if (band.free_stamp != stamp) complete = false;
      }
      // Hits are immutable for this scan; each old band needs at most one
      // clearing vote per scan. Avoid repeating height tests for dense rays.
      if (complete) checked_in_scan_[index] = 1;
    };
    int mx = x0, my = y0;
    const int sx = dx > 0 ? 1 : -1, sy = dy > 0 ? 1 : -1;
    const double infinity = std::numeric_limits<double>::infinity();
    const double delta_x = std::abs(dx) < 1e-12 ? infinity : getResolution() / std::abs(dx);
    const double delta_y = std::abs(dy) < 1e-12 ? infinity : getResolution() / std::abs(dy);
    double next_x = std::isfinite(delta_x) ?
        (getOriginX() + (mx + (sx > 0 ? 1 : 0)) * getResolution() - o.x) / dx : infinity;
    double next_y = std::isfinite(delta_y) ?
        (getOriginY() + (my + (sy > 0 ? 1 : 0)) * getResolution() - o.y) / dy : infinity;
    const double gx = (o.x - getOriginX()) / getResolution();
    const double gy = (o.y - getOriginY()) / getResolution();
    const int adjacent_x = !std::isfinite(delta_x) &&
        std::abs(gx - std::round(gx)) * getResolution() <= epsilon ?
        (gx - std::floor(gx) < 0.5 ? -1 : 1) : 0;
    const int adjacent_y = !std::isfinite(delta_y) &&
        std::abs(gy - std::round(gy)) * getResolution() <= epsilon ?
        (gy - std::floor(gy) < 0.5 ? -1 : 1) : 0;
    double at = enter;
    for (size_t steps = 0; steps <= getSizeInCellsX() + getSizeInCellsY() + 2; ++steps) {
      const double next = std::min(next_x, next_y);
      const double stop = std::min(leave, next);
      inspect(mx, my, at, stop);
      if (adjacent_x) inspect(mx + adjacent_x, my, at, stop);
      if (adjacent_y) inspect(mx, my + adjacent_y, at, stop);
      if (adjacent_x && adjacent_y) inspect(mx + adjacent_x, my + adjacent_y, at, stop);
      if (next > leave + time_epsilon || !std::isfinite(next)) break;
      const bool cross_x = next_x <= next_y + time_epsilon;
      const bool cross_y = next_y <= next_x + time_epsilon;
      if (cross_x && cross_y) {
        inspect(mx + sx, my, next, next);
        inspect(mx, my + sy, next, next);
      }
      if (cross_x) { mx += sx; next_x += delta_x; }
      if (cross_y) { my += sy; next_y += delta_y; }
      at = next;
      if (mx < 0 || my < 0 || mx >= static_cast<int>(getSizeInCellsX()) ||
          my >= static_cast<int>(getSizeInCellsY())) break;
    }
  }

  void restoreOccupied(double* min_x, double* min_y, double* max_x, double* max_y) {
    for (const size_t index : active_columns_) {
      if (std::none_of(columns_[index].begin(),columns_[index].end(),
          [](const Band& band) { return band.marked; }) ||
          costmap_[index] == nav2_costmap_2d::LETHAL_OBSTACLE) continue;
      costmap_[index] = nav2_costmap_2d::LETHAL_OBSTACLE;
      double x, y;
      mapToWorld(index % getSizeInCellsX(), index / getSizeInCellsX(), x, y);
      const double half = getResolution() / 2;
      touch(x - half, y - half, min_x, min_y, max_x, max_y);
      touch(x + half, y + half, min_x, min_y, max_x, max_y);
    }
  }

  void reportStatus(std::chrono::steady_clock::time_point start) noexcept {
    try {
      const auto now = std::chrono::steady_clock::now();
      const double ms = std::chrono::duration<double, std::milli>(now-start).count();
      update_peak_ms_ = std::max(update_peak_ms_, ms);
      if (!status_publisher_ || now-last_status_report_ < std::chrono::seconds(1)) return;
      last_status_report_ = now;
      size_t retained = 0;
      const int64_t stamp = clock_->now().nanoseconds();
      std::vector<std::pair<double,size_t>> nearest;
      for (const size_t index : active_columns_) {
        if (!protectedCell(index) || costmap_[index]!=nav2_costmap_2d::LETHAL_OBSTACLE) continue;
        double x,y;mapToWorld(index%getSizeInCellsX(),index/getSizeInCellsX(),x,y);
        nearest.emplace_back(std::hypot(x-robot_x_,y-robot_y_),index);
        if (std::none_of(columns_[index].begin(), columns_[index].end(), [this, stamp](const Band& band) {
            return band.marked && (stamp - band.hit_stamp) * 1e-9 <= max_age_;
        })) ++retained;
      }
      const size_t count=std::min(size_t(8),nearest.size());
      std::partial_sort(nearest.begin(),nearest.begin()+count,nearest.end());
      std::string cells="[";
      for(size_t i=0;i<count;++i) {
        const auto index=nearest[i].second;double x,y;
        mapToWorld(index%getSizeInCellsX(),index/getSizeInCellsX(),x,y);
        int low=std::numeric_limits<int>::max(),high=std::numeric_limits<int>::lowest();int64_t latest=0;
        for(const auto& band:columns_[index]) {
          if (!band.marked) continue;
          low=std::min(low,band.height);high=std::max(high,band.height);latest=std::max(latest,band.hit_stamp);
        }
        if(i)cells+=",";
        cells+="["+std::to_string(x)+","+std::to_string(y)+","+
            std::to_string(low*height_resolution_)+","+std::to_string((high+1)*height_resolution_)+","+
            std::to_string((stamp-latest)*1e-9)+"]";
      }
      cells+="]";
      std_msgs::msg::String status;
      status.data = std::string("{\"costmap\":\"") + (rolling_window_ ? "local" : "global") +
          "\",\"layer_update_ms\":" + std::to_string(ms) +
          ",\"layer_peak_ms\":" + std::to_string(update_peak_ms_) +
          ",\"active_cells\":" + std::to_string(active_columns_.size()) +
          ",\"near_retained_cells\":" + std::to_string(retained) +
          ",\"ray_cleared_bands\":" + std::to_string(ray_cleared_bands_) +
          ",\"expired_bands\":" + std::to_string(expired_bands_) +
          ",\"nearby_evidence\":{\"frame\":\""+global_frame_+"\",\"robot_xy\":["+
          std::to_string(robot_x_)+","+std::to_string(robot_y_)+"],\"stamp_s\":"+
          std::to_string(stamp*1e-9)+",\"cells\":"+cells+"}"+
          ",\"current\":" + (current_ ? "true" : "false") + "}";
      status_publisher_->publish(status);
      update_peak_ms_ = 0.0;
    } catch (...) {
      // Diagnostics may be unavailable during shutdown; obstacle evidence stays authoritative.
    }
  }

  std::vector<Column> columns_;
  // Dense lookup for ray traversal, sparse iteration for evidence management.
  // Each nonempty column occurs once; moving/resetting the grid preserves it.
  std::vector<size_t> active_columns_;
  std::vector<uint8_t> checked_in_scan_;
  int confirmations_ = 1;
  double max_age_ = 0.4;
  double clearing_window_ = 1.5;
  double memory_time_ = 3.0;
  double far_memory_time_ = 0.8;
  double near_hold_distance_ = 0.9;
  double robot_x_ = 0.0, robot_y_ = 0.0;
  double confirmation_radius_ = 0.0;
  bool use_obstacle_flag_ = true;
  int64_t last_marking_stamp_ = 0, last_clear_stamp_ = 0;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_publisher_;
  uint64_t ray_cleared_bands_ = 0, expired_bands_ = 0;
  double update_peak_ms_ = 0.0;
  std::chrono::steady_clock::time_point last_status_report_{};
};
}  // namespace g1_navigation

PLUGINLIB_EXPORT_CLASS(g1_navigation::ConfirmedObstacleLayer, nav2_costmap_2d::Layer)
PLUGINLIB_EXPORT_CLASS(g1_navigation::ReliableSimulationObstacleLayer, nav2_costmap_2d::Layer)
