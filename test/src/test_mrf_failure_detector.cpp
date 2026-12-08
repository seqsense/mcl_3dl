/*
 * Copyright (c) 2026, the mcl_3dl authors
 * All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions are met:
 *
 *     * Redistributions of source code must retain the above copyright
 *       notice, this list of conditions and the following disclaimer.
 *     * Redistributions in binary form must reproduce the above copyright
 *       notice, this list of conditions and the following disclaimer in the
 *       documentation and/or other materials provided with the distribution.
 *     * Neither the name of the copyright holder nor the names of its
 *       contributors may be used to endorse or promote products derived from
 *       this software without specific prior written permission.
 *
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
 * AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
 * IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
 * ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT OWNER OR CONTRIBUTORS BE
 * LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
 * CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
 * SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
 * INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
 * CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
 * ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
 * POSSIBILITY OF SUCH DAMAGE.
 */

#include <gtest/gtest.h>

#include <cmath>
#include <limits>
#include <memory>
#include <random>
#include <vector>

#include "mcl_3dl/mrf_failure_detector.h"

namespace mcl_3dl
{
namespace
{
std::vector<float> alignedResiduals(const size_t num, const unsigned int seed)
{
  std::default_random_engine engine(seed);
  std::normal_distribution<float> noise(0.0, 0.03);
  std::vector<float> residuals;
  for (size_t i = 0; i < num; ++i) residuals.push_back(std::abs(noise(engine)));
  return residuals;
}

std::vector<float> uniformResiduals(
  const size_t num, const float min, const float max, const unsigned int seed)
{
  std::default_random_engine engine(seed);
  std::uniform_real_distribution<float> dist(min, max);
  std::vector<float> residuals;
  for (size_t i = 0; i < num; ++i) residuals.push_back(dist(engine));
  return residuals;
}

std::shared_ptr<MRFFailureDetectorParameters> defaultParameters()
{
  return std::make_shared<MRFFailureDetectorParameters>();
}
}  // namespace

TEST(MRFFailureDetector, Aligned)
{
  MRFFailureDetector detector(defaultParameters(), 1);
  const auto residuals = alignedResiduals(200, 2);
  const float p = detector.predict(residuals);
  EXPECT_GE(p, 0.0);
  EXPECT_LT(p, 0.1);

  const auto & probs = detector.getClassProbabilities();
  ASSERT_EQ(probs.size(), residuals.size());
  for (const auto & prob : probs) {
    EXPECT_EQ(MRFFailureDetector::getMostLikelyClass(prob), MRFFailureDetector::ALIGNED);
  }
}

TEST(MRFFailureDetector, Misaligned)
{
  MRFFailureDetector detector(defaultParameters(), 1);
  const float p = detector.predict(uniformResiduals(200, 0.2, 1.0, 2));
  EXPECT_GT(p, 0.9);
  EXPECT_LE(p, 1.0);
}

TEST(MRFFailureDetector, MostlyAlignedWithUnmappedPoints)
{
  // Points on things that are not in the map, such as people, are far from
  // the map wherever the robot is, which is what the unknown class is for.
  //
  // With the default distributions an aligned residual is hardly more likely
  // aligned than misaligned (at zero it is less), and the fully connected
  // field then lets the few far points carry all the others to misaligned.
  // The aligned distribution has to be about as narrow as the residuals of
  // aligned points are.
  const auto params = defaultParameters();
  params->normal_distribution_var_ = 0.05 * 0.05;
  MRFFailureDetector detector(params, 1);
  auto residuals = alignedResiduals(180, 2);
  const auto unmapped = uniformResiduals(20, 0.6, 1.0, 3);
  residuals.insert(residuals.end(), unmapped.begin(), unmapped.end());
  EXPECT_LT(detector.predict(residuals), 0.1);
}

TEST(MRFFailureDetector, TooFewResiduals)
{
  const auto params = defaultParameters();
  MRFFailureDetector detector(params, 1);
  const auto residuals = alignedResiduals(params->min_valid_residual_errors_num_, 2);
  EXPECT_LT(detector.predict(residuals), 0.0);

  const auto & probs = detector.getClassProbabilities();
  ASSERT_EQ(probs.size(), residuals.size());
  for (const auto & prob : probs) {
    EXPECT_EQ(MRFFailureDetector::getMostLikelyClass(prob), MRFFailureDetector::UNKNOWN);
  }

  EXPECT_LT(detector.predict(std::vector<float>()), 0.0);
}

TEST(MRFFailureDetector, InvalidResidualsAreUnknown)
{
  const auto params = defaultParameters();
  MRFFailureDetector detector(params, 1);
  auto residuals = alignedResiduals(100, 2);
  residuals[10] = -1.0;
  residuals[20] = std::numeric_limits<float>::quiet_NaN();
  residuals[30] = params->max_residual_error_ * 2;
  EXPECT_LT(detector.predict(residuals), 0.1);

  const auto & probs = detector.getClassProbabilities();
  ASSERT_EQ(probs.size(), residuals.size());
  for (size_t i = 0; i < probs.size(); ++i) {
    const auto expected =
      (i == 10 || i == 20 || i == 30) ? MRFFailureDetector::UNKNOWN : MRFFailureDetector::ALIGNED;
    EXPECT_EQ(MRFFailureDetector::getMostLikelyClass(probs[i]), expected) << i;
  }

  // Only the invalid ones left: not enough to tell.
  EXPECT_LT(detector.predict({-1.0, -1.0, std::numeric_limits<float>::quiet_NaN()}), 0.0);
}

TEST(MRFFailureDetector, RatiosOfFullyConnectedField)
{
  MRFFailureDetector detector(defaultParameters(), 1);
  detector.predict(alignedResiduals(200, 2));
  EXPECT_GE(detector.getMisalignmentRatio(), 0.0);
  EXPECT_LT(detector.getMisalignmentRatio(), 0.1);
  EXPECT_GE(detector.getUnknownRatio(), 0.0);
  EXPECT_LT(detector.getUnknownRatio(), 0.1);

  detector.predict(alignedResiduals(5, 2));
  EXPECT_LT(detector.getMisalignmentRatio(), 0.0);
  EXPECT_LT(detector.getUnknownRatio(), 0.0);
}

namespace
{
struct Ratios
{
  float misaligned;
  float unknown;
};

Ratios ratiosWithBadShare(
  const float coupling_strength, const double share, const float bad_min, const float bad_max)
{
  const auto params = defaultParameters();
  params->normal_distribution_var_ = 0.05 * 0.05;
  params->max_residual_error_ = 0.6;
  params->coupling_strength_ = coupling_strength;
  MRFFailureDetector detector(params, 1);
  const size_t num = 200;
  const size_t bad = share * num;
  auto residuals = alignedResiduals(num - bad, 2);
  const auto bad_residuals = uniformResiduals(bad, bad_min, bad_max, 3);
  residuals.insert(residuals.end(), bad_residuals.begin(), bad_residuals.end());
  detector.predict(residuals);
  return {detector.getMisalignmentRatio(), detector.getUnknownRatio()};
}
}  // namespace

TEST(MRFFailureDetector, CoupledRatiosAreGraded)
{
  float prev = -1.0;
  for (const double share : {0.0, 0.1, 0.2, 0.3, 0.4, 0.5}) {
    const Ratios r = ratiosWithBadShare(3.0, share, 0.12, 0.22);
    EXPECT_GT(r.misaligned, prev) << share;
    EXPECT_LT(r.misaligned, share + 0.1) << share;
    prev = r.misaligned;
  }
  EXPECT_GT(prev, 0.4);
}

TEST(MRFFailureDetector, CoupledRatiosTellMisalignmentFromUnmappedPoints)
{
  const Ratios misaligned = ratiosWithBadShare(10.0, 0.5, 0.12, 0.22);
  const Ratios unmapped = ratiosWithBadShare(10.0, 0.5, 0.35, 0.6);
  EXPECT_GT(misaligned.misaligned, 0.5);
  EXPECT_LT(unmapped.misaligned, 0.3);
  EXPECT_GT(unmapped.unknown, misaligned.unknown);
}

TEST(MRFFailureDetector, UncoupledClassifiesPointsOneByOne)
{
  const auto params = defaultParameters();
  params->coupling_strength_ = 0.0;
  MRFFailureDetector detector(params, 1);
  const std::vector<float> residuals = {0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.9};
  detector.predict(residuals);
  const auto & probs = detector.getClassProbabilities();
  ASSERT_EQ(probs.size(), residuals.size());
  for (size_t i = 1; i < probs.size() - 1; ++i) {
    for (size_t k = 0; k < probs[i].size(); ++k) {
      EXPECT_DOUBLE_EQ(probs[i][k], probs[0][k]);
    }
  }
  EXPECT_EQ(MRFFailureDetector::getMostLikelyClass(probs.back()), MRFFailureDetector::UNKNOWN);
}

TEST(MRFFailureDetector, Deterministic)
{
  const auto residuals = uniformResiduals(150, 0.0, 0.5, 4);
  MRFFailureDetector detector1(defaultParameters(), 5);
  MRFFailureDetector detector2(defaultParameters(), 5);
  EXPECT_EQ(detector1.predict(residuals), detector2.predict(residuals));
}
}  // namespace mcl_3dl

int main(int argc, char ** argv)
{
  testing::InitGoogleTest(&argc, argv);

  return RUN_ALL_TESTS();
}
