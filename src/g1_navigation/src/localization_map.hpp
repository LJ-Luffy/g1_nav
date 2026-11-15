#pragma once

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include "localization_registration.hpp"

namespace g1_localization {

// Use PCL's own 20-neighbour covariance calculation and regularization, rather
// than introducing a different normal/uncertainty model for the cached path.
class MapFeatureEstimator : public Gicp {
 public:
  static Gicp::MatricesVectorPtr compute(const Cloud::ConstPtr& cloud, const Tree::Ptr& tree) {
    auto result = Gicp::MatricesVectorPtr(new Gicp::MatricesVector);
    MapFeatureEstimator estimator;
    estimator.computeCovariances<pcl::PointXYZ>(cloud, tree, *result);
    return result;
  }
};

inline PreparedTarget prepare_target(const Cloud::ConstPtr& cloud) {
  if (!cloud || cloud->size() < 20) throw std::invalid_argument("map needs at least 20 points");
  for (const auto& point : *cloud)
    if (!pcl::isFinite(point)) throw std::invalid_argument("map contains nonfinite points");
  PreparedTarget out;
  out.cloud = cloud;
  out.tree.reset(new Tree);
  out.tree->setInputCloud(cloud);
  out.covariances = MapFeatureEstimator::compute(cloud, out.tree);
  return out;
}

// Full-map features are computed once at load time. Online work queries a fixed
// spatial neighbourhood, then reuses its tree until the robot leaves the margin.
// Extra map area increases storage/startup work, not a full-map scan per update.
class LocalMap {
 public:
  LocalMap(const Cloud::ConstPtr& cloud, double radius, double vertical, double margin = 1.)
      : radius_(radius), vertical_(vertical), margin_(margin) {
    if (!std::isfinite(radius + vertical + margin) || radius <= 0 || vertical <= 0 || margin <= 0)
      throw std::invalid_argument("invalid local map bounds");
    map_ = prepare_target(cloud);
  }

  const PreparedTarget& around(const Eigen::Vector3f& centre) {
    if (!centre.allFinite()) throw std::invalid_argument("invalid local map centre");
    if (local_.cloud && (centre - centre_).cwiseAbs().maxCoeff() <= margin_) return local_;
    centre_ = centre;
    const Eigen::Vector3f half(radius_ + margin_, radius_ + margin_, vertical_ + margin_);
    std::vector<int> indices;
    std::vector<float> distances;
    map_.tree->radiusSearch(pcl::PointXYZ(centre.x(), centre.y(), centre.z()),
                            half.norm(), indices, distances);
    std::sort(indices.begin(), indices.end());
    auto points = Cloud::Ptr(new Cloud);
    auto covariances = Gicp::MatricesVectorPtr(new Gicp::MatricesVector);
    points->reserve(indices.size()); covariances->reserve(indices.size());
    for (const auto index : indices) {
      const auto& point = (*map_.cloud)[index];
      if (((point.getVector3fMap() - centre).cwiseAbs().array() > half.array()).any()) continue;
      points->push_back(point);
      covariances->push_back((*map_.covariances)[index]);
    }
    local_.cloud = points;
    local_.covariances = covariances;
    local_.tree.reset(new Tree);
    if (!points->empty()) local_.tree->setInputCloud(points);
    ++rebuilds_;
    return local_;
  }

  std::size_t rebuilds() const { return rebuilds_; }

 private:
  PreparedTarget map_, local_;
  Eigen::Vector3f centre_ = Eigen::Vector3f::Zero();
  double radius_, vertical_, margin_;
  std::size_t rebuilds_ = 0;
};
}  // namespace g1_localization
