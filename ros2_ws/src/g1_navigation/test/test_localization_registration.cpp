#include <gtest/gtest.h>
#include "../src/localization_registration.hpp"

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
