#include <gtest/gtest.h>
#include "../src/localization_registration.hpp"
#include "../src/localization_map.hpp"
#include "../src/localization_state.hpp"
#include <unistd.h>

using namespace g1_localization;

static Cloud::Ptr room() {
  auto points = Cloud::Ptr(new Cloud);
  for (int a = 0; a < 25; ++a) for (int b = 0; b < 22; ++b) {
    const float u = a*.09f, v = b*.08f;
    points->push_back(pcl::PointXYZ(0, u, v));
    points->push_back(pcl::PointXYZ(u, 0, v));
    points->push_back(pcl::PointXYZ(u, v, 0));
  }
  return points;
}

TEST(LocalizationSeed, RetriesDoNotResetAcceptedOrSupersedeNewerManualSeed) {
  SeedLedger ledger;
  EXPECT_FALSE(ledger.duplicate(10));
  // Failed TF does not advance accepted_stamp_ns.
  EXPECT_FALSE(ledger.superseded(9));
  ledger.accepted_stamp_ns = 10;
  EXPECT_TRUE(ledger.duplicate(10));
  EXPECT_TRUE(ledger.superseded(9));
  EXPECT_FALSE(ledger.duplicate(11));
  ledger.accepted_stamp_ns = 11;
  EXPECT_TRUE(ledger.superseded(10));
}

TEST(LocalizationSeed, SavedPoseRestoresAnOffOriginRestartOnlyAfterFreshRegistration) {
  auto source=room(),map=Cloud::Ptr(new Cloud);
  Matrix pose=Matrix::Identity();pose.block<3,3>(0,0)=Eigen::AngleAxisf(1.1f,Eigen::Vector3f::UnitZ()).toRotationMatrix();
  pose(0,3)=6.f;pose(1,3)=4.f;pcl::transformPointCloud(*source,*map,pose);
  const auto directory=std::filesystem::path(__FILE__).parent_path()/"../../../logs/development";
  const auto file=directory/("localization_pose_test_"+std::to_string(getpid())+".json");
  const auto signature=mapSignature(*map);
  writePose(file,signature,pose);
  auto saved=readPose(file,signature);ASSERT_TRUE(saved);
  pcl::GeneralizedIterativeClosestPoint<pcl::PointXYZ,pcl::PointXYZ> gicp;
  EXPECT_FALSE(align(gicp,source,map,Matrix::Identity(),true,Options{}).accepted);
  auto prior=*saved;prior(0,3)+=.05f;
  const auto match=align(gicp,source,map,prior,true,Options{});
  EXPECT_TRUE(match.accepted);EXPECT_TRUE(match.transform.isApprox(pose,.01f));
  // A cache from a different map, a truncated file or an invalid transform
  // cannot become a startup guess, much less declare localization healthy.
  map->points[0].x+=.01f;EXPECT_FALSE(readPose(file,mapSignature(*map)));
  std::ofstream(file)<<"{truncated";EXPECT_FALSE(readPose(file,signature));
  pose(0,0)=4.f;EXPECT_THROW(writePose(file,signature,pose),std::runtime_error);
  std::filesystem::remove(file);
}

TEST(LocalizationRegistration, FineMatchIgnoresUnmappedReturnsButRetainsOriginalDenominator) {
  auto target = room(), source = Cloud::Ptr(new Cloud(*target));
  for (int i = 0; i < 200; ++i) source->push_back(pcl::PointXYZ(1.f+i*.001f, 1.f, 1.f));
  pcl::GeneralizedIterativeClosestPoint<pcl::PointXYZ, pcl::PointXYZ> gicp;
  Matrix guess = Matrix::Identity(); guess(0, 3) = .04f; guess(1, 3) = -.03f;
  const auto result = align(gicp, source, target, guess, true, Options{});
  ASSERT_TRUE(result.accepted);
  EXPECT_FALSE(result.wide);
  EXPECT_LT((result.transform.block<3, 1>(0, 3).norm()), .01);
  EXPECT_NEAR(result.quality.inlier_ratio, double(target->size())/source->size(), .01);
  EXPECT_LT(result.supported_points, source->size());
}

TEST(LocalizationRegistration, SmallPerfectSubsetCannotDeclareTheFullScanHealthy) {
  auto target = room(), source = Cloud::Ptr(new Cloud(*target));
  for (int i = 0; i < 1700; ++i) source->push_back(pcl::PointXYZ(6.f+i*.001f, 6.f, 6.f));
  pcl::GeneralizedIterativeClosestPoint<pcl::PointXYZ, pcl::PointXYZ> gicp;
  EXPECT_FALSE(align(gicp, source, target, Matrix::Identity(), true, Options{}).accepted);
}

TEST(LocalizationRegistration, BroadStartupCandidateMustPassFineStaticValidation) {
  auto target = room(), source = Cloud::Ptr(new Cloud(*target));
  pcl::GeneralizedIterativeClosestPoint<pcl::PointXYZ, pcl::PointXYZ> gicp;
  Options options; options.local_gate = .015; options.support_gate = .01;
  Matrix guess = Matrix::Identity(); guess.block<3, 1>(0, 3) = Eigen::Vector3f(.24, .25, .25);
  const auto result = align(gicp, source, target, guess, true, options);
  ASSERT_TRUE(result.accepted);
  EXPECT_TRUE(result.wide);
  EXPECT_LT((result.transform.block<3, 1>(0, 3).norm()), .01);
  // A running tracker must reject an unrelated pose rather than automatically
  // jumping to the broad initialization association.
  const auto tracking = align(gicp, source, target, guess, false, options);
  EXPECT_FALSE(tracking.accepted);
  EXPECT_FALSE(tracking.wide);
}

TEST(LocalizationRegistration, CorrectionLimitAndMissingDataCannotBeBypassed) {
  auto target = room(), source = Cloud::Ptr(new Cloud(*target));
  pcl::GeneralizedIterativeClosestPoint<pcl::PointXYZ, pcl::PointXYZ> gicp;
  Options options; options.max_correction = .005;
  Matrix guess = Matrix::Identity(); guess(0, 3) = .04;
  EXPECT_FALSE(align(gicp, source, target, guess, true, options).accepted);
  EXPECT_FALSE(align(gicp, Cloud::Ptr(new Cloud), target, guess, true, Options{}).accepted);
  EXPECT_FALSE(align(gicp, source, Cloud::Ptr(new Cloud), guess, true, Options{}).accepted);
}

TEST(LocalizationMap, CachedFeaturesPreserveRegistrationAndFullScanQuality) {
  auto target = room(), source = Cloud::Ptr(new Cloud(*target));
  for (int i = 0; i < 200; ++i) source->push_back(pcl::PointXYZ(1.f+i*.001f, 1.f, 1.f));
  const auto prepared = prepare_target(target);
  Matrix guess = Matrix::Identity(); guess(0, 3) = .04f; guess(1, 3) = -.03f;
  Gicp baseline, cached;
  const auto expected = align(baseline, source, target, guess, false, Options{});
  for (int i = 0; i < 2; ++i) {
    const auto actual = align(cached, source, target, guess, false, Options{}, &prepared);
    ASSERT_TRUE(expected.accepted); ASSERT_TRUE(actual.accepted);
    EXPECT_LT((expected.transform-actual.transform).norm(), 1e-4);
    EXPECT_NEAR(expected.quality.inlier_ratio, actual.quality.inlier_ratio, 1e-6);
    EXPECT_EQ(expected.supported_points, actual.supported_points);
  }
  for (int i = 0; i < 1700; ++i) source->push_back(pcl::PointXYZ(6.f+i*.001f, 6.f, 6.f));
  EXPECT_FALSE(align(cached, source, target, guess, false, Options{}, &prepared).accepted);
}

TEST(LocalizationMap, DistantMapGrowthDoesNotIncreaseLocalTargetAndMovementRefreshesCache) {
  auto original = room(), extended = Cloud::Ptr(new Cloud(*original));
  for (int i = 0; i < 25; ++i) {
    Matrix shift = Matrix::Identity(); shift(0, 3) = 50.f + 10.f*i;
    Cloud extra; pcl::transformPointCloud(*original, extra, shift); *extended += extra;
  }
  LocalMap small(original, 3., 3.), large(extended, 3., 3.);
  const auto& first = large.around(Eigen::Vector3f::Zero());
  EXPECT_EQ(first.cloud->size(), small.around(Eigen::Vector3f::Zero()).cloud->size());
  EXPECT_EQ(first.cloud->size(), original->size());
  const auto tree = first.tree;
  large.around(Eigen::Vector3f(.9f, 0, 0));
  EXPECT_EQ(large.rebuilds(), 1u);
  EXPECT_EQ(large.around(Eigen::Vector3f(.9f, 0, 0)).tree, tree);
  const auto& moved = large.around(Eigen::Vector3f(50, 0, 0));
  EXPECT_EQ(large.rebuilds(), 2u);
  EXPECT_EQ(moved.cloud->size(), original->size());
  Matrix guess = Matrix::Identity(); guess(0, 3) = 50.04f;
  Gicp gicp;
  const auto result = align(gicp, original, moved.cloud, guess, false, Options{}, &moved);
  ASSERT_TRUE(result.accepted);
  EXPECT_NEAR(result.transform(0, 3), 50., .01);
}

TEST(LocalizationMap, InconsistentFeatureOrderingAndInvalidMapCannotBeUsed) {
  auto points = room();
  const auto target = prepare_target(points);
  Gicp gicp;
  auto different = Cloud::Ptr(new Cloud(*points));
  EXPECT_FALSE(align(gicp, points, different, Matrix::Identity(), false, Options{}, &target).accepted);
  EXPECT_THROW(prepare_target(Cloud::Ptr(new Cloud)), std::invalid_argument);
  (*different)[0].x = std::numeric_limits<float>::quiet_NaN();
  EXPECT_THROW(prepare_target(different), std::invalid_argument);
}

TEST(LocalizationRegistration, CorrectionBoundIsIndependentOfMapOrigin) {
  g1_localization::Options options;options.max_correction=.2;options.max_rotation=.3;
  auto guess=g1_localization::Matrix::Identity().eval();
  auto result=guess;
  result.block<3,3>(0,0)=Eigen::AngleAxisf(.1f,Eigen::Vector3f::UnitZ()).toRotationMatrix();
  result(0,3)=.05f;
  EXPECT_TRUE(g1_localization::correction_allowed(result,guess,options));
  guess(0,3)+=100.f;guess(1,3)-=50.f;
  result(0,3)+=100.f;result(1,3)-=50.f;
  EXPECT_TRUE(g1_localization::correction_allowed(result,guess,options));
  result(0,3)+=.3f;
  EXPECT_FALSE(g1_localization::correction_allowed(result,guess,options));
}
