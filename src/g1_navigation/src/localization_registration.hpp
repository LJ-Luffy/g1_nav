#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <Eigen/Geometry>
#include <pcl/common/transforms.h>
#include <pcl/registration/gicp.h>

namespace g1_localization {
using Cloud = pcl::PointCloud<pcl::PointXYZ>;
using Matrix = Eigen::Matrix4f;
using Tree = pcl::search::KdTree<pcl::PointXYZ>;
using Gicp = pcl::GeneralizedIterativeClosestPoint<pcl::PointXYZ, pcl::PointXYZ>;

struct PreparedTarget {
  Cloud::ConstPtr cloud;
  Tree::Ptr tree;
  Gicp::MatricesVectorPtr covariances;
};

// Only a successfully applied seed advances the ledger. Retrying delivery
// must not clear a match; delayed startup messages must not undo a manual seed.
struct SeedLedger {
  int64_t accepted_stamp_ns = 0;
  bool duplicate(int64_t stamp) const { return stamp == accepted_stamp_ns; }
  bool superseded(int64_t stamp) const { return stamp < accepted_stamp_ns; }
};

struct Quality {
  double fitness = std::numeric_limits<double>::infinity();
  double all_points_fitness = std::numeric_limits<double>::infinity();
  double inlier_ratio = 0.;
  std::size_t inliers = 0;
};

inline Quality quality(const Cloud& aligned, const Tree::Ptr& tree, double gate) {
  Quality out;
  if (aligned.empty() || !tree) return out;
  double sum = 0., all_sum = 0.;
  std::size_t finite = 0;
  std::vector<int> index(1);
  std::vector<float> distance(1);
  for (const auto& p : aligned) {
    if (!pcl::isFinite(p) || tree->nearestKSearch(p, 1, index, distance) != 1 ||
        !std::isfinite(distance[0])) continue;
    all_sum += distance[0];
    ++finite;
    if (distance[0] <= gate*gate) { sum += distance[0]; ++out.inliers; }
  }
  if (out.inliers) out.fitness = sum/out.inliers;
  if (finite) out.all_points_fitness = all_sum/finite;
  // The denominator is ALWAYS the original scan, never a trimmed subset.
  out.inlier_ratio = double(out.inliers)/aligned.size();
  return out;
}

struct Options {
  double local_gate = .35, wide_gate = 1.5, support_gate = .15;
  double min_ratio = .70, max_fitness = .18, max_correction = 2., max_rotation = .7;
  int iterations = 30;
};

struct Match {
  bool accepted = false, wide = false;
  Matrix transform = Matrix::Identity();
  Quality quality;
  std::size_t supported_points = 0;
};

inline bool correction_allowed(const Matrix& result, const Matrix& guess, const Options& o) {
  if (!result.allFinite() || !guess.allFinite()) return false;
  // Bound motion of the sensor pose, not translation of the map origin
  // under a left-multiplied rotation. The latter grows with map coordinates.
  const Eigen::AngleAxisf angle(result.block<3,3>(0,0)*guess.block<3,3>(0,0).transpose());
  return (result.block<3,1>(0,3)-guess.block<3,1>(0,3)).norm() <= o.max_correction &&
      std::abs(angle.angle()) <= o.max_rotation;
}

inline bool supported(const Quality& q, const Options& o) {
  return std::isfinite(q.fitness) && q.fitness <= o.max_fitness &&
      q.inliers >= 100 && q.inlier_ratio >= o.min_ratio;
}

// Static-map consistency, not person recognition. Newly observed objects and
// people remain in the independent obstacle/safety streams. Never use truth
// poses, named person boxes or filtered-point counts to claim localization health.
inline Match align(Gicp& gicp, const Cloud::Ptr& source, const Cloud::ConstPtr& target,
                   const Matrix& guess, bool initializing, const Options& o,
                   const PreparedTarget* prepared = nullptr) {
  Match last;
  if (!source || !target || source->size() < 100 || target->size() < 200 || !guess.allFinite()) return last;
  gicp.setInputTarget(target);
  if (prepared) {
    if (prepared->cloud != target || !prepared->tree ||
        prepared->tree->getInputCloud() != target || !prepared->covariances ||
        prepared->covariances->size() != target->size()) return last;
    // setInputTarget clears PCL's covariance cache. Restore the immutable map
    // features and search tree together, with exactly the same point ordering.
    gicp.setSearchMethodTarget(prepared->tree, true);
    gicp.setTargetCovariances(prepared->covariances);
  } else {
    gicp.setSearchMethodTarget(Tree::Ptr(new Tree), false);
  }
  gicp.setMaximumIterations(o.iterations);
  gicp.setTransformationEpsilon(1e-4);
  gicp.setEuclideanFitnessEpsilon(1e-4);
  // The close odometry/initial-pose prediction gets first refusal. Broad
  // association is only a startup fallback, never the tracking default.
  for (int attempt = 0; attempt < (initializing && o.wide_gate > o.local_gate ? 2 : 1); ++attempt) {
    Match candidate;
    candidate.wide = attempt != 0;
    const double coarse_gate = candidate.wide ? o.wide_gate : o.local_gate;
    gicp.setInputSource(source);
    gicp.setMaxCorrespondenceDistance(coarse_gate);
    Cloud aligned;
    gicp.align(aligned, guess);
    candidate.transform = gicp.getFinalTransformation();
    if (!gicp.hasConverged() || !correction_allowed(candidate.transform, guess, o)) {
      last = candidate; continue;
    }
    const auto tree = gicp.getSearchMethodTarget();
    candidate.quality = quality(aligned, tree, o.support_gate);
    if (!supported(candidate.quality, o)) { last = candidate; continue; }
    // Once a plausible pose is available, keep only scan points with actual
    // nearby map support; far returns cannot pull the fine optimization.
    auto consistent = Cloud::Ptr(new Cloud);
    consistent->reserve(source->size());
    std::vector<int> index(1);
    std::vector<float> distance(1);
    for (std::size_t i = 0; i < aligned.size(); ++i) {
      if (pcl::isFinite(aligned[i]) && tree->nearestKSearch(aligned[i], 1, index, distance) == 1 &&
          distance[0] <= o.support_gate*o.support_gate) consistent->push_back((*source)[i]);
    }
    candidate.supported_points = consistent->size();
    gicp.setInputSource(consistent);
    gicp.setMaxCorrespondenceDistance(o.support_gate);
    gicp.align(aligned, candidate.transform);
    candidate.transform = gicp.getFinalTransformation();
    // Validate against ALL input points after refinement. A tiny clean subset
    // may fit perfectly while the real scan/map correspondence is invalid.
    pcl::transformPointCloud(*source, aligned, candidate.transform);
    candidate.quality = quality(aligned, tree, o.support_gate);
    candidate.accepted = gicp.hasConverged() && supported(candidate.quality, o) &&
        correction_allowed(candidate.transform, guess, o);
    if (candidate.accepted) return candidate;
    last = candidate;
  }
  return last;
}
}  // namespace g1_localization
