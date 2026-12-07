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

#include "mcl_3dl/mrf_failure_detector.h"

#include <algorithm>
#include <cmath>
#include <memory>
#include <random>
#include <vector>

namespace mcl_3dl
{
namespace
{
using ClassProbabilities = MRFFailureDetector::ClassProbabilities;

ClassProbabilities normalized(ClassProbabilities v)
{
  const double sum = v[0] + v[1] + v[2];
  for (auto & e : v) e /= sum;
  return v;
}

ClassProbabilities hadamard(ClassProbabilities a, const ClassProbabilities & b)
{
  for (size_t i = 0; i < a.size(); ++i) a[i] *= b[i];
  return a;
}

double distance(const ClassProbabilities & a, const ClassProbabilities & b)
{
  double sum = 0;
  for (size_t i = 0; i < a.size(); ++i) sum += (a[i] - b[i]) * (a[i] - b[i]);
  return std::sqrt(sum);
}
}  // namespace

MRFFailureDetector::MRFFailureDetector(
  const std::shared_ptr<const MRFFailureDetectorParameters> & params, const unsigned int seed)
: params_(params), engine_(seed)
{
}

MRFFailureDetector::MeasurementClass MRFFailureDetector::getMostLikelyClass(
  const ClassProbabilities & probs)
{
  if (probs[ALIGNED] > probs[MISALIGNED] && probs[ALIGNED] > probs[UNKNOWN]) return ALIGNED;
  if (probs[MISALIGNED] > probs[ALIGNED] && probs[MISALIGNED] > probs[UNKNOWN]) return MISALIGNED;
  return UNKNOWN;
}

float MRFFailureDetector::predict(const std::vector<float> & residuals)
{
  const double max_residual = params_->max_residual_error_;
  std::vector<size_t> valid_indices;
  std::vector<ClassProbabilities> likelihoods;
  for (size_t i = 0; i < residuals.size(); ++i) {
    // Also false for NaN.
    if (0.0 <= residuals[i] && residuals[i] <= max_residual) {
      valid_indices.push_back(i);
      likelihoods.push_back(getLikelihoodVector(residuals[i]));
    }
  }

  class_probabilities_.assign(residuals.size(), ClassProbabilities{0.0, 0.0, 1.0});
  misalignment_ratio_ = -1.0;
  unknown_ratio_ = -1.0;
  if (valid_indices.size() <= params_->min_valid_residual_errors_num_) {
    return -1.0;
  }

  const std::vector<ClassProbabilities> probs =
    params_->coupling_strength_ < 0.0
      ? estimateClassProbabilities(likelihoods)
      : estimateClassProbabilitiesWithCoupling(likelihoods, params_->coupling_strength_);
  double aligned = 0.0;
  double misaligned = 0.0;
  double unknown = 0.0;
  for (size_t i = 0; i < valid_indices.size(); ++i) {
    class_probabilities_[valid_indices[i]] = probs[i];
    aligned += probs[i][ALIGNED];
    misaligned += probs[i][MISALIGNED];
    unknown += probs[i][UNKNOWN];
  }
  misalignment_ratio_ = aligned + misaligned > 0.0 ? misaligned / (aligned + misaligned) : 0.0;
  unknown_ratio_ = unknown / probs.size();
  return predictFailureProbabilityBySampling(probs);
}

MRFFailureDetector::ClassProbabilities MRFFailureDetector::getLikelihoodVector(
  const float residual) const
{
  const double max_residual = params_->max_residual_error_;
  const double var = params_->normal_distribution_var_;
  const double mean = params_->normal_distribution_mean_;
  const double lambda = params_->exponential_distribution_lambda_;
  // Each class keeps 5% of uniform mass so that no residual rules a class out.
  const double floor = 0.05 / max_residual;

  const double d = residual - mean;
  const double normal =
    0.95 * 2.0 / std::sqrt(2.0 * M_PI * var) * std::exp(-d * d / (2.0 * var)) + floor;
  const double exponential =
    0.95 * lambda * std::exp(-lambda * residual) / (1.0 - std::exp(-lambda * max_residual)) + floor;
  const double uniform = 1.0 / max_residual;

  ClassProbabilities v;
  v[ALIGNED] = normal;
  v[MISALIGNED] = exponential;
  v[UNKNOWN] = uniform;
  return normalized(v);
}

MRFFailureDetector::ClassProbabilities MRFFailureDetector::getTransitionMessage(
  const ClassProbabilities & probs) const
{
  const auto & t = params_->transition_probability_matrix_;
  ClassProbabilities message;
  for (size_t i = 0; i < message.size(); ++i) {
    message[i] = t[i * 3 + 0] * probs[0] + t[i * 3 + 1] * probs[1] + t[i * 3 + 2] * probs[2];
  }
  return message;
}

std::vector<MRFFailureDetector::ClassProbabilities> MRFFailureDetector::estimateClassProbabilities(
  const std::vector<ClassProbabilities> & likelihoods)
{
  const size_t num = likelihoods.size();

  std::vector<ClassProbabilities> messages(num);
  for (size_t j = 0; j < num; ++j) messages[j] = getTransitionMessage(likelihoods[j]);

  // Every latent variable takes the message of every other one.
  std::vector<ClassProbabilities> probs = likelihoods;
  for (size_t i = 0; i < num; ++i) {
    for (size_t j = 0; j < num; ++j) {
      if (i == j) continue;
      probs[i] = normalized(hadamard(probs[i], messages[j]));
    }
  }

  if (num < 2) return probs;

  // Then messages are passed along a random walk over the variables until the
  // probabilities stop changing.
  std::uniform_int_distribution<size_t> pick(0, num - 1);
  std::uniform_int_distribution<size_t> pick_other(0, num - 2);
  size_t from = pick(engine_);
  ClassProbabilities message = likelihoods[from];
  const size_t check_step = std::max<size_t>(1, params_->max_lpb_computation_num_ / 20);
  double variation = 0.0;
  for (size_t step = 0; step < params_->max_lpb_computation_num_; ++step) {
    size_t to = pick_other(engine_);
    if (to >= from) ++to;

    message = hadamard(likelihoods[to], getTransitionMessage(message));
    const ClassProbabilities prev = probs[to];
    probs[to] = normalized(hadamard(probs[to], message));
    variation += distance(probs[to], prev);
    if (step >= check_step && step % check_step == 0) {
      if (variation < 1e-5) break;
      variation = 0.0;
    }
    message = probs[to];
    from = to;
  }
  return probs;
}

std::vector<MRFFailureDetector::ClassProbabilities>
MRFFailureDetector::estimateClassProbabilitiesWithCoupling(
  const std::vector<ClassProbabilities> & likelihoods, const double coupling_strength) const
{
  const size_t num = likelihoods.size();
  const double weight = num > 1 ? coupling_strength / (num - 1) : 0.0;

  // A row of zeros in the transition matrix would rule a class out for good.
  constexpr double min_message = 1e-300;
  std::vector<ClassProbabilities> log_messages(num);
  ClassProbabilities log_sum{0.0, 0.0, 0.0};
  for (size_t j = 0; j < num; ++j) {
    const ClassProbabilities message = getTransitionMessage(likelihoods[j]);
    for (size_t k = 0; k < message.size(); ++k) {
      log_messages[j][k] = std::log(std::max(message[k], min_message));
      log_sum[k] += log_messages[j][k];
    }
  }

  std::vector<ClassProbabilities> probs(num);
  for (size_t i = 0; i < num; ++i) {
    ClassProbabilities log_prob;
    for (size_t k = 0; k < log_prob.size(); ++k) {
      log_prob[k] = std::log(likelihoods[i][k]) + weight * (log_sum[k] - log_messages[i][k]);
    }
    const double max_log_prob = *std::max_element(log_prob.begin(), log_prob.end());
    for (size_t k = 0; k < log_prob.size(); ++k) {
      probs[i][k] = std::exp(log_prob[k] - max_log_prob);
    }
    probs[i] = normalized(probs[i]);
  }
  return probs;
}

float MRFFailureDetector::predictFailureProbabilityBySampling(
  const std::vector<ClassProbabilities> & probs)
{
  std::uniform_real_distribution<double> dart(0.0, 1.0);
  const size_t sampling_num = std::max<size_t>(1, params_->sampling_num_);
  size_t failures = 0;
  for (size_t s = 0; s < sampling_num; ++s) {
    size_t misaligned = 0;
    size_t valid = 0;
    for (const auto & p : probs) {
      const double d = dart(engine_);
      if (d > p[ALIGNED] + p[MISALIGNED]) continue;
      ++valid;
      if (d > p[ALIGNED]) ++misaligned;
    }
    const double unknown_ratio = static_cast<double>(probs.size() - valid) / probs.size();
    const bool misaligned_much = valid > 0 && static_cast<double>(misaligned) / valid >=
                                                params_->misalignment_ratio_threshold_;
    if (misaligned_much || unknown_ratio >= params_->unknown_ratio_threshold_) ++failures;
  }
  return static_cast<float>(failures) / sampling_num;
}
}  // namespace mcl_3dl
