#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstring>
#include <deque>
#include <memory>
#include <optional>
#include <map>
#include <limits>
#include <stdexcept>
#include <sstream>
#include <string>
#include <vector>

#include <Eigen/Eigenvalues>
#include <Eigen/Cholesky>
#include <pcl/filters/voxel_grid.h>
#include <pcl/kdtree/kdtree_flann.h>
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
// Both passes through the door contained isolated Tag=0 returns with signal
// 6 or 7. Treat those as uncertain near the body, too.
constexpr uint8_t near_field_weak_signal=7;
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

bool inside_core(double x,double y,const std::vector<double>& polygon,double padding) {
  if(inside_footprint(x,y,polygon))return true;
  for(size_t i=0,j=polygon.size()/2-1;i<polygon.size()/2;j=i++) {
    const double ax=polygon[2*j],ay=polygon[2*j+1],dx=polygon[2*i]-ax,dy=polygon[2*i+1]-ay;
    const double squared=dx*dx+dy*dy;if(squared<1e-12)continue;
    const double f=std::clamp(((x-ax)*dx+(y-ay)*dy)/squared,0.,1.);
    if(std::hypot(x-ax-f*dx,y-ay-f*dy)<=padding)return true;
  }
  return false;
}

struct SelfShape {
  std::string link;
  tf2::Vector3 low, high, sensor_low, sensor_high;
  tf2::Transform begin, end;
  bool fixed = false;

  tf2::Vector3 local(const tf2::Vector3& point,double fraction) const {
    return fixed ? begin*point :
        tf2::quatRotate(begin.getRotation().slerp(end.getRotation(),fraction),point)+
        begin.getOrigin()*(1.-fraction)+end.getOrigin()*fraction;
  }
  void prepareBounds(double padding) {
    sensor_low=tf2::Vector3(1e30,1e30,1e30);sensor_high=-sensor_low;
    double radius=0.;
    for(int corner=0;corner<8;++corner) {
      tf2::Vector3 p;
      for(int axis=0;axis<3;++axis)p[axis]=corner&(1<<axis)?high[axis]+padding:low[axis]-padding;
      radius=std::max({radius,(p-begin.getOrigin()).length(),(p-end.getOrigin()).length()});
      for(double f:{0.,.5,1.}) {
        const tf2::Transform at(begin.getRotation().slerp(end.getRotation(),f),
            begin.getOrigin()*(1.-f)+end.getOrigin()*f);
        const auto sensor=at.inverse()*p;sensor_low.setMin(sensor);sensor_high.setMax(sensor);
      }
    }
    // Rotation extrema can lie BETWEEN the three samples. Every instant is
    // at most 1/4 scan from a sample; angle*radius + translation bounds its
    // displacement. Enlarge only this cheap prefilter, never the exact model.
    const double angle=begin.getRotation().angleShortestPath(end.getRotation());
    const double extra=fixed?0.:.25*(angle*radius+(end.getOrigin()-begin.getOrigin()).length());
    const tf2::Vector3 envelope(extra,extra,extra);sensor_low-=envelope;sensor_high+=envelope;
  }
  double gap(const tf2::Vector3& point,double fraction,double padding) const {
    const auto p=local(point,fraction);double squared=0.;
    for(int axis=0;axis<3;++axis) {
      const double d=std::max({low[axis]-padding-p[axis],0.,p[axis]-high[axis]-padding});
      squared+=d*d;
    }
    return std::sqrt(squared);
  }

  bool contains(const tf2::Vector3& point, double fraction, double padding) const {
    for (int axis = 0; axis < 3; ++axis) {
      if (point[axis] < sensor_low[axis] || point[axis] > sensor_high[axis]) return false;
    }
    const auto p=local(point,fraction);
    for (int axis = 0; axis < 3; ++axis) {
      if (p[axis] < low[axis] - padding || p[axis] > high[axis] + padding) return false;
    }
    return true;
  }
};

// Bring each return to the scan-end sensor frame, using existing FAST-LIO
// odom/TF poses. TF2 interpolates the measured trajectory; no new odometry
// estimator is introduced. Per-return origins are retained for real rays.
struct ScanMotion {
  std::vector<tf2::Transform> knots;
  tf2::Transform end_in_odom=tf2::Transform::getIdentity();
  builtin_interfaces::msg::Time stamp;
  bool ready=false;
  tf2::Transform at(double fraction) const {
    if(!ready||knots.empty())return tf2::Transform::getIdentity();
    if(knots.size()==1)return knots.front();
    const double position=std::clamp(fraction,0.,1.)*(knots.size()-1);
    const size_t i=std::min(size_t(position),knots.size()-2);const double f=position-i;
    return tf2::Transform(knots[i].getRotation().slerp(knots[i+1].getRotation(),f),
            knots[i].getOrigin()*(1-f)+knots[i+1].getOrigin()*f);
  }
};

// FAST-LIO timestamps its last retained return, not the raw packet tail.
// A short unsupported tail is omitted, never extrapolated or relabelled.
int64_t scan_reference(int64_t begin,int64_t end,int64_t latest) {
  return latest>=begin && latest<end && end-latest<=5000000 ? latest : end;
}

struct NavigationFilter {
  tf2::Transform sensor_to_footprint;
  tf2::Transform sensor_to_base = tf2::Transform::getIdentity();
  // The upper-body core follows the sensor/torso, while height diagnostics
  // and floor fitting use the measured root pose at scan end.
  std::optional<tf2::Transform> sensor_to_core;
  std::vector<double> footprint;
  double min_height = 0.0, max_height = 1.40;
  double core_min_height = 0.80;
  double obstacle_min_height = 0.08, obstacle_max_height = 1.40;
  Eigen::Vector4f ground = Eigen::Vector4f(0, 0, 1, 0);
  std::vector<SelfShape> self_shapes;
  tf2::Vector3 self_low, self_high;
  double self_padding = 0.02;
  uint32_t scan_duration_ns = 0;
  ScanMotion motion;
  std::vector<uint8_t> valid_returns;
};

enum class NavigationCloud { All, Marking, Clearing };

double near_body_range(const livox_ros_driver2::msg::CustomPoint& p,const NavigationFilter* filter) {
  const tf2::Vector3 sensor(p.x,p.y,p.z);
  if(!filter)return sensor.length();
  const auto body=filter->sensor_to_core.value_or(filter->sensor_to_base)*sensor;
  return std::hypot(body.x(),body.y());
}

bool self_return(const NavigationFilter& filter,const tf2::Vector3& sensor,
                 double fraction,double /*height*/) {
  // Test the body at the instant of the return, BEFORE ego-motion deskew.
  // A rigid body return moves with the sensor; treating it as a static world
  // point first can shift it outside its own model during a walking scan.
  // Articulated parts below likewise use acquisition-time joint transforms.
  const auto body=filter.sensor_to_core.value_or(filter.sensor_to_base)*sensor;
  const double core_min=filter.self_shapes.empty()?filter.min_height:filter.core_min_height;
  if(body.z()>=core_min && body.z()<=filter.max_height &&
      inside_core(body.x(),body.y(),filter.footprint,filter.self_padding))return true;
  bool candidate=!filter.self_shapes.empty();
  for(int axis=0;candidate&&axis<3;++axis)
    candidate=sensor[axis]>=filter.self_low[axis]&&sensor[axis]<=filter.self_high[axis];
  if(candidate)for(const auto& shape:filter.self_shapes)
    if(shape.contains(sensor,fraction,filter.self_padding))return true;
  return false;
}

// All three MID-360 confidence groups matter: other (4..5), particles (2..3),
// and glue points (0..1). Low/reserved in ANY group invalidates the whole ray.
// Keep a normal thin chair leg immediately. A medium-confidence return needs
// spatial support in THIS scan: a normal return or three distinct other
// returns within 5 cm. NearFieldSupport then checks cross-scan evidence for
// uncertain near returns.
// Reject the whole unsupported measurement: it cannot clear space either.
std::vector<uint8_t> navigation_return_mask(
    const livox_ros_driver2::msg::CustomMsg& input, double min_range, double max_range,
    int64_t last_offset=std::numeric_limits<int64_t>::max(),const NavigationFilter* filter=nullptr,
    double tracking_min_range=.5) {
  std::vector<uint8_t> valid(input.points.size(), 1);
  auto cloud = pcl::make_shared<pcl::PointCloud<pcl::PointXYZ>>();
  std::vector<size_t> originals;
  std::vector<size_t> medium;
  for (size_t i = 0; i < input.points.size(); ++i) {
    const auto& p = input.points[i];
    const double squared = double(p.x)*p.x + double(p.y)*p.y + double(p.z)*p.z;
    const auto confidence = std::max({(p.tag>>4)&3,(p.tag>>2)&3,p.tag&3});
    if (int64_t(p.offset_time)>last_offset || !std::isfinite(squared) ||
        squared < min_range*min_range || squared > max_range*max_range ||
        confidence >= 2) { valid[i] = 0; continue; }
    if (confidence == 1) medium.push_back(originals.size());
    originals.push_back(i);
  }
  if (medium.empty()) return valid;
  // Normal returns need no neighbourhood index. For ambiguous returns, use
  // one motion-compensated frame rather than mixing acquisition-time frames.
  std::vector<uint8_t> external;external.reserve(originals.size());
  for(size_t i:originals) {
    const auto& p=input.points[i];
    tf2::Vector3 point(p.x,p.y,p.z);
    const double fraction=filter&&filter->scan_duration_ns?
        double(p.offset_time)/filter->scan_duration_ns:0.;
    // Keep body echoes for bounded clearing, but they are not independent
    // evidence that a nearby ambiguous external return is an obstacle.
    external.push_back(!filter || !self_return(*filter,point,fraction,0.));
    if(filter&&filter->motion.ready)point=filter->motion.at(filter->scan_duration_ns?
        double(p.offset_time)/filter->scan_duration_ns:0.)*point;
    cloud->emplace_back(point.x(),point.y(),point.z());
  }
  pcl::KdTreeFLANN<pcl::PointXYZ> tree; tree.setInputCloud(cloud);
  std::vector<int> neighbours; std::vector<float> distances;
  for (size_t at : medium) {
    tree.radiusSearch((*cloud)[at], .05, neighbours, distances);
    bool normal = false; std::vector<tf2::Vector3> distinct;
    for (int j : neighbours) {
      if (size_t(j) == at || !external[j]) continue;
      const auto& p = input.points[originals[j]];
      if ((p.tag & 0x3f) == 0) {
        if(p.reflectivity>near_field_weak_signal || near_body_range(p,filter)>=tracking_min_range) {
          normal = true; break;
        }
      }
      // Weak near returns contribute to a cluster, not an immediate normal
      // anchor. NearFieldSupport confirms that cluster across scans.
      const auto& aligned=(*cloud)[j];
      const tf2::Vector3 point(aligned.x,aligned.y,aligned.z);
      // Repeated copies of a single return do not establish a surface.
      if (std::none_of(distinct.begin(), distinct.end(), [&](const auto& q) {
          return (point-q).length2() < 1e-6;
        })) distinct.push_back(point);
      if (distinct.size() >= 3) break;
    }
    valid[originals[at]] = normal || distinct.size() >= 3;
  }
  return valid;
}

// Tag=0 alone does not establish a reliable surface. In the recorded chair
// cases, isolated weak points and low-signal pairs created near-body obstacles.
// Apply neighbourhood support to weak or medium-confidence near returns.
// A normal-confidence, normal-strength neighbour confirms a surface immediately.
// Uncertain clusters need a second scan; isolated weak points need three.
// A cluster in one scan cannot confirm its own echoes.
// Work in odom using the measured per-return trajectory, never
// sensor coordinates that move with the robot. No old points are republished.
class NearFieldSupport {
 public:
  struct Statistics { size_t candidates=0,rejected=0,spatial=0,temporal=0; };
  Statistics apply(const livox_ros_driver2::msg::CustomMsg& input,
                   NavigationFilter& filter,double tracking_min_range) {
    if (!filter.motion.ready || filter.valid_returns.size()!=input.points.size())
      throw std::runtime_error("near-field support requires current scan geometry");
    const double now=rclcpp::Time(filter.motion.stamp).seconds();
    if (!std::isfinite(now) || now<=0) throw std::runtime_error("invalid near-field scan time");
    if (now<last_stamp_) history_.clear();
    else if (now==last_stamp_) throw std::runtime_error("repeated near-field scan timestamp");
    last_stamp_=now;
    while(!history_.empty() && now-history_.front().stamp>window_)history_.pop_front();
    Statistics stats;
    auto cloud=pcl::make_shared<pcl::PointCloud<pcl::PointXYZ>>();
    auto twice=pcl::make_shared<pcl::PointCloud<pcl::PointXYZ>>();
    std::vector<size_t> originals,candidates;
    for(size_t i=0;i<input.points.size();++i) {
      if(!filter.valid_returns[i])continue;
      const auto& p=input.points[i];const tf2::Vector3 sensor(p.x,p.y,p.z);
      const double range=near_body_range(p,&filter);
      if(range>tracking_min_range+spatial_radius_)continue;
      const double f=filter.scan_duration_ns?double(p.offset_time)/filter.scan_duration_ns:0.;
      const auto aligned=filter.motion.at(f)*sensor;
      const auto base=filter.sensor_to_base*aligned;
      const auto& ground=filter.ground;
      const double height=base.z()+(ground.x()*base.x()+ground.y()*base.y()+ground.w())/ground.z();
      // Body/core returns remain valid bounded clearing rays, but cannot
      // establish that a neighbouring EXTERNAL weak return is an obstacle.
      if(self_return(filter,sensor,f,height))continue;
      // Use the same acquisition-time core as self_return. Deskew describes
      // a stationary WORLD return, not a body-attached one: gait motion must
      // not move an external weak speckle into the immediate-protection band
      // and thereby exempt it from confirmation. Actual near-contact returns
      // retain immediate protection and cannot corroborate other weak points.
      const auto contact=filter.sensor_to_core.value_or(filter.sensor_to_base)*sensor;
      if(inside_core(contact.x(),contact.y(),filter.footprint,filter.self_padding))continue;
      const auto world=filter.motion.end_in_odom*aligned;
      if(range<tracking_min_range && (p.reflectivity<=near_field_weak_signal || (p.tag&0x3f)!=0))
        candidates.push_back(cloud->size());
      cloud->emplace_back(world.x(),world.y(),world.z());originals.push_back(i);
    }
    stats.candidates=candidates.size();
    auto references=*cloud;
    if(!candidates.empty()) {
      pcl::KdTreeFLANN<pcl::PointXYZ> spatial;spatial.setInputCloud(cloud);
      auto previous=pcl::make_shared<pcl::PointCloud<pcl::PointXYZ>>();
      // Intermittent unconfirmed weak speckles must not corroborate one
      // another across gaps. Use only the immediately preceding scan for a
      // new isolated target; an already confirmed surface tolerates a brief
      // observation gap. The gap bound follows the measured scan period.
      const double period=filter.scan_duration_ns?filter.scan_duration_ns*1e-9:.1;
      const double consecutive_gap=std::min(window_,1.5*period);
      for(const auto& frame:history_)*previous+=*frame.confirmed;
      const bool consecutive=!history_.empty()&&now-history_.back().stamp<=consecutive_gap;
      pcl::KdTreeFLANN<pcl::PointXYZ> temporal;
      if(!previous->empty())temporal.setInputCloud(previous);
      pcl::KdTreeFLANN<pcl::PointXYZ> repeated;
      const bool has_twice=consecutive&&!history_.back().twice->empty();
      if(has_twice)repeated.setInputCloud(history_.back().twice);
      pcl::KdTreeFLANN<pcl::PointXYZ> pending;
      if(consecutive&&!history_.back().points->empty())pending.setInputCloud(history_.back().points);
      std::vector<int> neighbours;std::vector<float> distances;
      for(size_t at:candidates) {
        spatial.radiusSearch((*cloud)[at],spatial_radius_,neighbours,distances);
        bool supported=false;std::vector<tf2::Vector3> weak_neighbours;
        for(size_t n=0;n<neighbours.size();++n) {
          if(size_t(neighbours[n])==at || distances[n]<1e-6f)continue;
          const auto& p=input.points[originals[neighbours[n]]];
          if(p.reflectivity>near_field_weak_signal && (p.tag&0x3f)==0){supported=true;break;}
          if(weak_neighbours.size()>=3)continue;
          const auto& q=(*cloud)[neighbours[n]];const tf2::Vector3 point(q.x,q.y,q.z);
          if(std::none_of(weak_neighbours.begin(),weak_neighbours.end(),[&](const auto& other){
              return (point-other).length2()<1e-6;
            }))weak_neighbours.push_back(point);
        }
        // Permit motion of a dark surface between scans (up to 0.8 m/s at
        // 10 Hz). This is evidence matching, not expansion of marked cells.
        if(!supported && weak_neighbours.size()>=3 && consecutive && !history_.back().points->empty()) {
          pending.radiusSearch((*cloud)[at],std::min(.08,period*.8),neighbours,distances);
          std::vector<tf2::Vector3> independent;
          for(int index:neighbours) {
            const auto& p=(*history_.back().points)[index];const tf2::Vector3 point(p.x,p.y,p.z);
            if(std::none_of(independent.begin(),independent.end(),[&](const auto& other){
                return (point-other).length2()<1e-6;
              }))independent.push_back(point);
            if(independent.size()>=3){supported=true;break;}
          }
        }
        if(supported)++stats.spatial;
        else if(has_twice && repeated.radiusSearch(
            (*cloud)[at],temporal_radius_,neighbours,distances,1)>0) {
          supported=true;++stats.temporal;
        }
        else if(!previous->empty() && temporal.radiusSearch(
            (*cloud)[at],temporal_radius_,neighbours,distances,1)>0) {
          supported=true;++stats.temporal;
          // A return borrowing an existing surface keeps THAT reference's
          // position: successive boundary points cannot walk it into free space.
          references[at]=(*previous)[neighbours.front()];
        }
        // Count actual uncertain observations even when an existing surface
        // already supports this return. A normal neighbour is a spatial anchor,
        // not a previous observation of the uncertain point itself.
        if(consecutive&&!history_.back().points->empty()&&pending.radiusSearch(
            (*cloud)[at],temporal_radius_,neighbours,distances,1)>0)
          twice->push_back((*cloud)[at]);
        if(!supported) {
          filter.valid_returns[originals[at]]=0;++stats.rejected;
        }
      }
    }
    // Track uncertain measurements separately from confirmed surface references.
    // Only current measurements are published; these clouds provide evidence.
    auto confirmed=pcl::make_shared<pcl::PointCloud<pcl::PointXYZ>>();
    for(size_t i=0;i<cloud->size();++i)if(filter.valid_returns[originals[i]])
      confirmed->push_back(references[i]);
    auto uncertain=pcl::make_shared<pcl::PointCloud<pcl::PointXYZ>>();
    for(size_t at:candidates)uncertain->push_back((*cloud)[at]);
    history_.push_back({now,uncertain,confirmed,twice});
    while(history_.size()>8)history_.pop_front();
    return stats;
  }
 private:
  struct Frame { double stamp; pcl::PointCloud<pcl::PointXYZ>::Ptr points,confirmed,twice; };
  std::deque<Frame> history_;
  double last_stamp_=-1.;
  static constexpr double spatial_radius_=.05,temporal_radius_=.03,window_=.30;
};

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
    size_t* self_removed = nullptr, size_t* retained_near_body = nullptr) {
  auto output = std::make_unique<sensor_msgs::msg::PointCloud2>();
  output->header = input.header;  // Preserve sensor time for measurement-time TF.
  output->header.frame_id = "livox_frame";
  if(filter&&filter->motion.ready)output->header.stamp=filter->motion.stamp;
  sensor_msgs::PointCloud2Modifier modifier(*output);
  const bool labelled = filter && kind == NavigationCloud::Clearing;
  const bool origins=labelled&&filter->motion.ready;
  if(origins) {
    modifier.setPointCloud2Fields(7,"x",1,sensor_msgs::msg::PointField::FLOAT32,
        "y",1,sensor_msgs::msg::PointField::FLOAT32,"z",1,sensor_msgs::msg::PointField::FLOAT32,
        "obstacle",1,sensor_msgs::msg::PointField::FLOAT32,
        "ray_odom_x",1,sensor_msgs::msg::PointField::FLOAT32,
        "ray_odom_y",1,sensor_msgs::msg::PointField::FLOAT32,
        "ray_odom_z",1,sensor_msgs::msg::PointField::FLOAT32);
  } else if (labelled) {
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
  std::unique_ptr<sensor_msgs::PointCloud2Iterator<float>> ox,oy,oz;
  if (labelled) label = std::make_unique<sensor_msgs::PointCloud2Iterator<float>>(*output, "obstacle");
  if(origins) {
    ox=std::make_unique<sensor_msgs::PointCloud2Iterator<float>>(*output,"ray_odom_x");
    oy=std::make_unique<sensor_msgs::PointCloud2Iterator<float>>(*output,"ray_odom_y");
    oz=std::make_unique<sensor_msgs::PointCloud2Iterator<float>>(*output,"ray_odom_z");
  }
  size_t count = 0;
  const double min_sq = min_range * min_range, max_sq = max_range * max_range;
  if (filter && !filter->valid_returns.empty() && filter->valid_returns.size() != input.points.size())
    throw std::runtime_error("navigation return mask does not match scan");
  for (size_t index = 0; index < input.points.size(); ++index) {
    const auto& point = input.points[index];
    if (filter && !filter->valid_returns.empty() && !filter->valid_returns[index]) continue;
    if ((point.tag & 0x30) != 0 && (point.tag & 0x30) != 0x10) continue;
    const double range_sq = double(point.x) * point.x + double(point.y) * point.y + double(point.z) * point.z;
    if (!std::isfinite(range_sq) || range_sq < min_sq || range_sq > max_sq) continue;
    bool obstacle = false;
    tf2::Vector3 aligned(point.x,point.y,point.z),origin;
    if (filter) {
      const tf2::Vector3 sensor(point.x, point.y, point.z);
      const double fraction = filter->scan_duration_ns ?
          std::clamp(double(point.offset_time) / filter->scan_duration_ns, 0.0, 1.0) : 0.0;
      const auto motion=filter->motion.at(fraction);
      aligned=motion*sensor;
      if(origins)origin=filter->motion.end_in_odom*motion.getOrigin();
      const auto base = filter->sensor_to_base * aligned;
      const auto& ground = filter->ground;
      const double height = base.z() +
          (ground.x() * base.x() + ground.y() * base.y() + ground.w()) / ground.z();
      // Measured joints complement the known standing body core; do not
      // disable it when a visual mesh misses real shoulder/housing returns.
      // With joints, the fixed core is only above the pelvis, preserving low
      // external obstacles and the open space between the legs.
      const bool own=self_return(*filter,sensor,fraction,height);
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
      if (retained_near_body && *retained_near_body == input.points.size() && obstacle &&
          inside_footprint(base.x(),base.y(),filter->footprint)) *retained_near_body=index;
      if (kind == NavigationCloud::Marking) {
        if (!obstacle) continue;
      }
      // A high wall/low floor endpoint can prove that the ray crossed the old
      // obstacle's height. Keep it for clearing even when it is not an obstacle
      // in the configured collision-height range. Never invent no-return rays.
    }
    *x = aligned.x(); *y = aligned.y(); *z = aligned.z();
    if (label) { **label = obstacle ? 1.0f : 0.0f; ++(*label); }
    if(origins) {**ox=origin.x();**oy=origin.y();**oz=origin.z();++(*ox);++(*oy);++(*oz);}
    ++x; ++y; ++z; ++count;
  }
  modifier.resize(count);
  output->height = 1;
  output->is_dense = true;
  return output;
}

sensor_msgs::msg::PointCloud2::UniquePtr marking_cloud(
    const sensor_msgs::msg::PointCloud2& cloud,const tf2::Transform& to_odom) {
  auto output = std::make_unique<sensor_msgs::msg::PointCloud2>();
  output->header = cloud.header;
  output->header.frame_id = "odom";
  sensor_msgs::PointCloud2Modifier modifier(*output);
  modifier.setPointCloud2FieldsByString(1, "xyz");
  modifier.resize(cloud.width * cloud.height);
  sensor_msgs::PointCloud2Iterator<float> ox(*output, "x"), oy(*output, "y"), oz(*output, "z");
  sensor_msgs::PointCloud2ConstIterator<float> x(cloud, "x"), y(cloud, "y"), z(cloud, "z"), flag(cloud, "obstacle");
  size_t count = 0;
  for (; x != x.end(); ++x, ++y, ++z, ++flag) {
    if (*flag != 1.0f) continue;
    const auto world=to_odom*tf2::Vector3(*x,*y,*z);
    *ox = world.x(); *oy = world.y(); *oz = world.z();
    ++ox; ++oy; ++oz; ++count;
  }
  modifier.resize(count);
  output->is_dense = true;
  return output;
}

// Bounded diagnostic evidence retains the ORIGINAL confidence and signal,
// which xyz-only point clouds cannot reconstruct after a false stop. It is
// logged at most once per 10 s, without another topic or full-cloud recording.
std::string near_return_evidence(const livox_ros_driver2::msg::CustomMsg& input,
                                const NavigationFilter& filter) {
  std::vector<std::pair<double,size_t>> nearby;
  for(size_t i=0;i<input.points.size();++i) {
    const auto& p=input.points[i];const tf2::Vector3 sensor(p.x,p.y,p.z);
    if(!std::isfinite(sensor.length2()) || sensor.length2()<.04 || sensor.length2()>.64)continue;
    const double f=filter.scan_duration_ns?double(p.offset_time)/filter.scan_duration_ns:0.;
    const auto body=filter.sensor_to_base*(filter.motion.at(f)*sensor);
    const double height=body.z()+(filter.ground.x()*body.x()+filter.ground.y()*body.y()+filter.ground.w())/filter.ground.z();
    if(height<filter.obstacle_min_height || height>filter.obstacle_max_height ||
        self_return(filter,sensor,f,height))continue;
    nearby.emplace_back(body.x()*body.x()+body.y()*body.y(),i);
  }
  const size_t n=std::min(size_t(8),nearby.size());
  std::sort(nearby.begin(),nearby.end());
  // Very close rejected speckles must not hide every accepted obstacle from
  // the diagnostic. Reserve up to four slots for actual marking candidates.
  std::vector<std::pair<double,size_t>> selected;
  for(const auto& item:nearby) {
    if(item.second<filter.valid_returns.size()&&filter.valid_returns[item.second])selected.push_back(item);
    if(selected.size()==std::min(size_t(4),n))break;
  }
  for(const auto& item:nearby) {
    if(selected.size()>=n)break;
    if(std::find(selected.begin(),selected.end(),item)==selected.end())selected.push_back(item);
  }
  std::sort(selected.begin(),selected.end());
  std::ostringstream out;out.precision(5);out<<"[";
  for(size_t j=0;j<n;++j) {
    const auto i=selected[j].second;const auto& p=input.points[i];
    const double f=filter.scan_duration_ns?double(p.offset_time)/filter.scan_duration_ns:0.;
    const auto body=filter.sensor_to_base*(filter.motion.at(f)*tf2::Vector3(p.x,p.y,p.z));
    const double height=body.z()+(filter.ground.x()*body.x()+filter.ground.y()*body.y()+filter.ground.w())/filter.ground.z();
    const SelfShape* nearest=nullptr;double gap=std::numeric_limits<double>::infinity();
    for(const auto& shape:filter.self_shapes) {
      const double d=shape.gap({p.x,p.y,p.z},f,filter.self_padding);
      if(d<gap){nearest=&shape;gap=d;}
    }
    if(j)out<<",";
    out<<"{\"sensor\":["<<p.x<<","<<p.y<<","<<p.z<<"],\"base\":["<<body.x()<<","<<body.y()<<","<<body.z()
       <<"],\"tag\":"<<int(p.tag)<<",\"reflectivity\":"<<int(p.reflectivity)
       <<",\"accepted\":"<<(i<filter.valid_returns.size()&&filter.valid_returns[i]?"true":"false")
       <<",\"ground_height_m\":"<<height<<",\"offset_ns\":"<<p.offset_time;
    if(nearest)out<<",\"self_link\":\""<<nearest->link<<"\",\"self_gap_m\":"<<gap;
    out<<"}";
  }
  out<<"]";return out.str();
}
}  // namespace

class LivoxCloudConverter final : public rclcpp::Node {
 public:
  explicit LivoxCloudConverter(const rclcpp::NodeOptions& options=rclcpp::NodeOptions())
      : Node("livox_cloud_converter", options) {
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
      filter_.obstacle_min_height = declare_parameter("obstacle_min_height", 0.08);
      filter_.obstacle_max_height = declare_parameter("obstacle_max_height", 1.40);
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
      // Calibrated neutral pose. The upper core follows the torso/sensor;
      // articulated root coordinates below come from measured joint TF.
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
      filter_.sensor_to_core=filter_.sensor_to_base;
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
      const auto neutral=declare_parameter("self_filter_neutral_transform",std::vector<double>{});
      if(!self_bounds_.empty()) {
        if(neutral.size()!=16)throw std::runtime_error("articulated filtering requires the verified neutral model transform");
        Eigen::Matrix4d n;for(size_t i=0;i<16;++i)n(i/4,i%4)=neutral[i];
        const Eigen::Matrix3d nr=n.block<3,3>(0,0);
        if(!n.allFinite()||!n.row(3).isApprox(Eigen::RowVector4d(0.,0.,0.,1.),1e-6)||
           !(nr.transpose()*nr).isApprox(Eigen::Matrix3d::Identity(),1e-6)||std::abs(nr.determinant()-1.)>1e-6)
          throw std::runtime_error("invalid neutral self-filter transform");
        const tf2::Matrix3x3 model_rotation(n(0,0),n(0,1),n(0,2),n(1,0),n(1,1),n(1,2),n(2,0),n(2,1),n(2,2));
        const tf2::Transform model(model_rotation,{n(0,3),n(1,3),n(2,3)});
        self_calibration_=model.inverse()*filter_.sensor_to_base;
      }
      self_buffer_ = std::make_unique<tf2_ros::Buffer>(get_clock());
      self_listener_ = std::make_unique<tf2_ros::TransformListener>(*self_buffer_);
      if (!self_bounds_.empty()) {
        self_source_sub_ = create_subscription<std_msgs::msg::String>(
            "/robot_state_source", rclcpp::QoS(1).reliable().transient_local(),
            [this](std_msgs::msg::String::ConstSharedPtr msg) {
              // The explicit simulated source is valid only with a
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
      // Confirmation follows distance to the robot in XY. The mapping
      // blind range describes a different geometric quantity.
      near_support_range_ = declare_parameter("near_body_support_range", .8);
      if(!std::isfinite(near_support_range_)||near_support_range_<=0)
        throw std::runtime_error("near_body_support_range must be positive");
      if (!std::isfinite(max_cloud_age_) || max_cloud_age_ <= 0) {
        throw std::runtime_error("max_navigation_cloud_age must be positive");
      }
      // Dense simulated scans are fragmented over localhost UDP. Reliable delivery
      // prevents whole-scan drops at the final simulated safety reader; real
      // hardware retains its existing latest-scan SensorDataQoS contract.
      auto output_qos = rclcpp::QoS(rclcpp::SensorDataQoS());
      if (get_parameter("use_sim_time").as_bool()) output_qos.reliable().keep_last(3);
      nav_pub_ = create_publisher<sensor_msgs::msg::PointCloud2>(
          "/livox/obstacle_points", output_qos);
      marking_pub_ = create_publisher<sensor_msgs::msg::PointCloud2>(
          "/livox/obstacle_marking_points", output_qos);
    }
    auto input_qos = rclcpp::SensorDataQoS();
    // The Livox driver and simulated CustomMsg source offer reliable scans.
    // Retain a short burst while filtering/TF callbacks occupy the executor;
    // depth one silently replaces fresh scans during scheduling delays.
    // process_navigation still rejects measurements older than 0.4 s.
    if (navigation_filter_) input_qos.reliable().keep_last(3);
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
  bool prepare_motion(const livox_ros_driver2::msg::CustomMsg& input) {
    filter_.motion=ScanMotion();
    if(filter_.scan_duration_ns>200000000)return false;
    const rclcpp::Time begin(input.header.stamp);
    int64_t reference_ns=begin.nanoseconds()+filter_.scan_duration_ns;
    const auto pose=[&](uint32_t offset) {
      const auto m=self_buffer_->lookupTransform("odom","livox_frame",
          rclcpp::Time(std::min(begin.nanoseconds()+offset,reference_ns),RCL_ROS_TIME)).transform;
      tf2::Quaternion q(m.rotation.x,m.rotation.y,m.rotation.z,m.rotation.w);
      if(!std::isfinite(q.length2()+m.translation.x+m.translation.y+m.translation.z)||q.length2()<1e-10)
        throw std::runtime_error("Invalid scan-motion transform");
      return tf2::Transform(q.normalized(),{m.translation.x,m.translation.y,m.translation.z});
    };
    try {
      // Retained-return gaps of 1--2.3 ms occurred in the cabinet recordings.
      // Waiting for the next 10 Hz pose added an entire scan of latency.
      const auto latest=self_buffer_->lookupTransform("odom","livox_frame",tf2::TimePointZero);
      const int64_t latest_ns=rclcpp::Time(latest.header.stamp).nanoseconds();
      reference_ns=scan_reference(begin.nanoseconds(),reference_ns,latest_ns);
      ScanMotion motion;motion.end_in_odom=pose(filter_.scan_duration_ns);
      const auto reference=motion.end_in_odom.inverse();
      const uint32_t steps=std::max(1u,(filter_.scan_duration_ns+9999999)/10000000);
      for(uint32_t i=0;i<=steps;++i)
        motion.knots.push_back(reference*pose(uint64_t(filter_.scan_duration_ns)*i/steps));
      motion.stamp=rclcpp::Time(reference_ns,RCL_ROS_TIME);motion.ready=true;
      filter_.motion=std::move(motion);return true;
    }catch(const std::exception& e) {
      RCLCPP_DEBUG(get_logger(),"Waiting for scan-motion TF: %s",e.what());return false;
    }
  }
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
      const auto measured_root=transform(self_buffer_->lookupTransform("base_link",self_sensor_frame_,end).transform);
      for (auto& shape : shapes) {
        // Both frames belong to the articulated model. Using its physical
        // LiDAR frame also handles waist motion without involving odom/TF lag.
        shape.begin = transform(self_buffer_->lookupTransform(shape.link, self_sensor_frame_, begin).transform)*self_calibration_;
        shape.end = transform(self_buffer_->lookupTransform(shape.link, self_sensor_frame_, end).transform)*self_calibration_;
        shape.fixed = (shape.begin.getOrigin()-shape.end.getOrigin()).length2() < 1e-12 &&
            std::abs(shape.begin.getRotation().dot(shape.end.getRotation())) > 1.0-1e-10;
        shape.prepareBounds(filter_.self_padding);
      }
      filter_.self_low = tf2::Vector3(1e30, 1e30, 1e30);
      filter_.self_high = -filter_.self_low;
      for (const auto& shape : shapes) {
        filter_.self_low.setMin(shape.sensor_low); filter_.self_high.setMax(shape.sensor_high);
      }
      filter_.self_shapes = std::move(shapes);
      filter_.sensor_to_base=measured_root*self_calibration_;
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
      if(!prepare_motion(input)) {
        // A just-arrived scan normally precedes its matching FAST-LIO TF.
        // Report a prolonged wait, not each harmless pipeline handoff.
        if(age>.25)RCLCPP_WARN_THROTTLE(get_logger(),*get_clock(),3000,
            "Navigation cloud waiting %.3fs for measurement-time odom/TF",age);
        return; // Never fall back to a distorted scan.
      }
      convert_navigation(input, *pending.raw);
      pending_navigation_.pop_front();
    }
  }

  void convert_navigation(const livox_ros_driver2::msg::CustomMsg& input,
                          const sensor_msgs::msg::PointCloud2& /*raw*/) {
    const auto started = std::chrono::steady_clock::now();
    try {
      const double age = (now() - rclcpp::Time(input.header.stamp)).seconds();
      if (age < -0.2 || age > max_cloud_age_) {
        throw std::runtime_error("stale navigation scan: " + std::to_string(age) + " seconds");
      }
      size_t support = 0;
      std::string failure;
      const int64_t covered=rclcpp::Time(filter_.motion.stamp).nanoseconds()-
          rclcpp::Time(input.header.stamp).nanoseconds();
      filter_.valid_returns = navigation_return_mask(input, navigation_min_range_, max_range_, covered,&filter_,near_support_range_);
      const size_t weak_rejected = std::count(filter_.valid_returns.begin(), filter_.valid_returns.end(), uint8_t(0));
      auto aligned=make_cloud(input,navigation_min_range_,max_range_,&filter_,NavigationCloud::All);
      if (!fit_ground(*aligned, filter_, support, &failure)) {
        throw std::runtime_error(failure);
      }
      const auto near=near_field_support_.apply(input,filter_,near_support_range_);
      const double diagnostic_time=now().seconds();
      if(diagnostic_time<last_near_evidence_ || diagnostic_time-last_near_evidence_>=10.) {
        const auto evidence=near_return_evidence(input,filter_);
        RCLCPP_INFO(get_logger(),"Navigation near-field raw evidence: %s",evidence.c_str());
        last_near_evidence_=diagnostic_time;
      }
      size_t self_removed = 0;
      size_t retained=input.points.size();
      const bool log_retained=diagnostic_time<last_retained_near_ || diagnostic_time-last_retained_near_>=3.;
      auto clearing = make_cloud(input, navigation_min_range_, max_range_, &filter_, NavigationCloud::Clearing,
                                  &self_removed,log_retained?&retained:nullptr);
      auto marking = marking_cloud(*clearing,filter_.motion.end_in_odom);
      if (retained<input.points.size()) {
        const auto& point=input.points[retained];
        const tf2::Vector3 sensor(point.x,point.y,point.z);
        const double fraction=filter_.scan_duration_ns?double(point.offset_time)/filter_.scan_duration_ns:0.;
        const auto body=filter_.sensor_to_base*(filter_.motion.at(fraction)*sensor);
        const char* link="unavailable";
        double gap=std::numeric_limits<double>::infinity();
        for (const auto& shape:filter_.self_shapes) {
          const double distance=shape.gap(sensor,fraction,filter_.self_padding);
          if(distance<gap){gap=distance;link=shape.link.c_str();}
        }
        const auto& stamp=filter_.motion.stamp;
        RCLCPP_WARN(get_logger(),
            "Retained near-body obstacle: base=(%.3f,%.3f,%.3f) m, raw_sensor=(%.3f,%.3f,%.3f) m, scan=%d.%09u, offset_ns=%u, tag=%d, reflectivity=%d, self_link=%s, self_gap_m=%.3f",
            body.x(),body.y(),body.z(),sensor.x(),sensor.y(),sensor.z(),stamp.sec,stamp.nanosec,
            point.offset_time,int(point.tag),int(point.reflectivity),link,gap);
        last_retained_near_=diagnostic_time;
      }
      ++published_scans_;
      const double processing_ms = std::chrono::duration<double, std::milli>(
          std::chrono::steady_clock::now()-started).count();
      RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 10000,
          "Navigation ground in base_link: z0=%.3f m, normal=(%.3f,%.3f,%.3f), support=%zu; marking=%u, clearing=%u; self_removed=%zu, joint_model=%s; received=%zu, published=%zu, processing=%.1fms; scan_motion=%.1fcm/%.2fdeg; invalid_or_unsupported=%zu; weak_near=%zu/rejected=%zu/spatial=%zu/temporal=%zu; scan_begin_age=%.1fms, scan_end_age=%.1fms, queued=%zu",
          -filter_.ground.w() / filter_.ground.z(), filter_.ground.x(), filter_.ground.y(),
          filter_.ground.z(), support, marking->width, clearing->width, self_removed,
          filter_.self_shapes.empty() ? "unavailable" : "measured",
          received_scans_, published_scans_, processing_ms,
          100*filter_.motion.knots.front().getOrigin().length(),
          180/M_PI*filter_.motion.knots.front().getRotation().getAngleShortestPath(), weak_rejected,
          near.candidates,near.rejected,near.spatial,near.temporal,
          1000*(now()-rclcpp::Time(input.header.stamp)).seconds(),
          1000*(now()-rclcpp::Time(filter_.motion.stamp)).seconds(),pending_navigation_.size());
      marking_pub_->publish(std::move(marking));
      nav_pub_->publish(std::move(clearing));
    } catch (const std::exception& e) {
      // Ground failure or obsolete scans must not refresh the motion watchdog.
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 3000,
          "Navigation cloud paused: invalid scan or ground unavailable: %s", e.what());
    }
  }

  double min_range_, navigation_min_range_, max_range_;
  double near_support_range_=.8;
  bool navigation_filter_;
  double max_cloud_age_ = 0.4;
  NavigationFilter filter_;
  NearFieldSupport near_field_support_;
  size_t received_scans_ = 0, published_scans_ = 0;
  struct PendingNavigation {
    livox_ros_driver2::msg::CustomMsg::ConstSharedPtr input;
    sensor_msgs::msg::PointCloud2::UniquePtr raw;
  };
  std::deque<PendingNavigation> pending_navigation_;
  rclcpp::TimerBase::SharedPtr navigation_timer_;
  std::vector<SelfShape> self_bounds_;
  tf2::Transform self_calibration_=tf2::Transform::getIdentity();
  std::string self_sensor_frame_;
  int self_joint_count_ = 29;
  double last_near_evidence_ = -std::numeric_limits<double>::infinity();
  double last_retained_near_ = -std::numeric_limits<double>::infinity();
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
