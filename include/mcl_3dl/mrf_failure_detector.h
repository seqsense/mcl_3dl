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

#ifndef MCL_3DL__MRF_FAILURE_DETECTOR_H_
#define MCL_3DL__MRF_FAILURE_DETECTOR_H_

#include <array>
#include <cstddef>
#include <memory>
#include <random>
#include <vector>

namespace mcl_3dl
{
class MRFFailureDetectorParameters
{
public:
  // Which points of the scan, in the robot frame, are looked at.
  float clip_near_ = 0.5;
  float clip_far_ = 10.0;
  float clip_z_min_ = -2.0;
  float clip_z_max_ = 2.0;

  // Residual distribution of an aligned point: a normal distribution folded at zero.
  float normal_distribution_mean_ = 0.0;
  float normal_distribution_var_ = 0.04;
  // Residual distribution of a misaligned point: an exponential distribution.
  float exponential_distribution_lambda_ = 4.0;
  // Residuals are looked for up to this far; a point with nothing in the map
  // this close is left out. The distribution of an unknown point is uniform
  // up to here.
  float max_residual_error_ = 1.0;

  size_t min_valid_residual_errors_num_ = 10;
  size_t max_residual_errors_num_ = 200;
  size_t max_lpb_computation_num_ = 1000;
  size_t sampling_num_ = 1000;
  float misalignment_ratio_threshold_ = 0.1;
  float unknown_ratio_threshold_ = 0.7;
  // Row-major, rows and columns in the order of MRFFailureDetector::MeasurementClass.
  std::array<double, 9> transition_probability_matrix_ = {0.8, 0.0,       0.2,       0.0,      0.8,
                                                          0.2, 1.0 / 3.0, 1.0 / 3.0, 1.0 / 3.0};
  // Negative: every point takes the message of every other one, followed by
  // the random walk, as als_ros does. Otherwise each point takes the geometric
  // mean of the messages of the others raised to this power: 0 classifies the
  // points one by one, and the number of points less one equals the first pass
  // of als_ros. With all the messages, the field settles on one class for
  // nearly every point, and the failure probability jumps between 0 and 1.
  float coupling_strength_ = -1.0;
};

/// Localization failure detection by misalignment recognition with a Markov
/// random field whose latent variables, one per point, are fully connected:
/// N. Akai, L. Y. Morales, T. Hirayama, H. Murase, "Misalignment Recognition
/// Using Markov Random Fields With Fully Connected Latent Variables for
/// Detecting Localization Failures," IEEE RA-L 4(4), 2019. The inference
/// follows the reference implementation in als_ros (MRFFailureDetector.h).
class MRFFailureDetector
{
public:
  enum MeasurementClass
  {
    ALIGNED = 0,
    MISALIGNED = 1,
    UNKNOWN = 2,
  };
  using ClassProbabilities = std::array<double, 3>;

  MRFFailureDetector(
    const std::shared_ptr<const MRFFailureDetectorParameters> & params, const unsigned int seed);

  /// Probability that the pose the residuals were measured at is wrong, or a
  /// negative value if there are not more than min_valid_residual_errors_num
  /// valid residuals to tell from. A residual is the distance from a point to
  /// the nearest map point; one outside [0, max_residual_error] is invalid and
  /// classified as unknown without taking part in the inference.
  float predict(const std::vector<float> & residuals);

  /// Class probabilities of the residuals given to the last predict(), in the same order.
  const std::vector<ClassProbabilities> & getClassProbabilities() const
  {
    return class_probabilities_;
  }
  static MeasurementClass getMostLikelyClass(const ClassProbabilities & probs);

  /// Expected ratio of misaligned points to aligned and misaligned points, and
  /// of unknown points to all the valid points, from the class probabilities of
  /// the last predict(); negative when it returned negative.
  float getMisalignmentRatio() const { return misalignment_ratio_; }
  float getUnknownRatio() const { return unknown_ratio_; }

protected:
  ClassProbabilities getLikelihoodVector(const float residual) const;
  ClassProbabilities getTransitionMessage(const ClassProbabilities & probs) const;
  std::vector<ClassProbabilities> estimateClassProbabilities(
    const std::vector<ClassProbabilities> & likelihoods);
  std::vector<ClassProbabilities> estimateClassProbabilitiesWithCoupling(
    const std::vector<ClassProbabilities> & likelihoods, const double coupling_strength) const;
  float predictFailureProbabilityBySampling(const std::vector<ClassProbabilities> & probs);

  std::shared_ptr<const MRFFailureDetectorParameters> params_;
  std::default_random_engine engine_;
  std::vector<ClassProbabilities> class_probabilities_;
  float misalignment_ratio_ = -1.0;
  float unknown_ratio_ = -1.0;
};
}  // namespace mcl_3dl

#endif  // MCL_3DL__MRF_FAILURE_DETECTOR_H_
