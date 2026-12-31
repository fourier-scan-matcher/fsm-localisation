// Copyright 2026 Alexandros Filotheou
//
// Permission is hereby granted, free of charge, to any person obtaining a copy
// of this software and associated documentation files (the "Software"), to deal
// in the Software without restriction, including without limitation the rights
// to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
// copies of the Software, and to permit persons to whom the Software is
// furnished to do so, subject to the following conditions:
//
// The above copyright notice and this permission notice shall be included in all
// copies or substantial portions of the Software.
//
// THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
// IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
// FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
// AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
// LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
// OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
// SOFTWARE.

#ifndef FSM_LOCALISATION__MATCH_COVARIANCE_HPP_
#define FSM_LOCALISATION__MATCH_COVARIANCE_HPP_

#include <span>

#include <Eigen/Core>

#include "fsm_localisation/fsm_core.hpp"

namespace fsm_localisation
{
/** @brief A whole turn, in radians. */
inline constexpr double kFullTurn_rad = 2.0 * M_PI;

/**
 * @brief The smallest position step of the curvature of a correction, in
 * cells of the map. A cast range can be off by up to one cell, since ray
 * marching advances at least one cell a step.
 */
inline constexpr double kCurvatureStepCells = 2.0;

/**
 * @brief The covariance of one match over x, y and heading, and the numbers
 * it was made from.
 */
struct CurvatureCovariance
{
  /** @brief Over x, y and heading, in metres and radians squared. */
  Eigen::Matrix3d covariance{Eigen::Matrix3d::Zero()};

  /**
   * @brief The position step over the count of rays whose residual at the
   * answer lies within it, in metres a ray. Infinite where no ray does.
   */
  double scale{0.0};

  /** @brief The position step of the finite differences, in metres. */
  double step_xy{0.0};

  /** @brief The heading step of the finite differences, in radians. */
  double step_heading{0.0};
};

/**
 * @brief The mean of the ranges of `scan`, in metres, summed from the first
 * ray to the last.
 */
double meanRange(std::span<const double> scan);

/**
 * @brief The covariance of a match, from the curvature of the matcher's
 * translation criterion at the match's answer.
 * @param scan the reduced scan that was matched.
 * @param pose the answer of the match.
 * @param reference what `scan` was matched against.
 * @param ray_search how a ring reference is cast into.
 * @param step_floor_xy the smallest position step, in metres, that the
 * reference resolves.
 * @param max_uncertainty_xy the largest uncertainty in position, as the
 * half width of a uniform spread, in metres.
 * @param max_uncertainty_t the largest uncertainty in heading, as the half
 * width of a uniform spread, in radians.
 * @param scale_factor the fitted factor the covariance is multiplied by.
 * @param scan_hit_nothing one entry a ray of `scan`, nonzero where the ray
 * hit nothing. Empty where every ray hit something.
 * @param ring_hit_nothing one entry a point of a ring `reference`, nonzero
 * where the point hit nothing. Empty where every point hit something.
 * @return the covariance, its scale and its steps. Where no ray is left at
 * some pose, the largest uncertainty, an infinite scale and no steps.
 * @remark Casts into `reference` at most 13 times and draws no random
 * number, so it leaves nothing that a later match could see.
 */
CurvatureCovariance estimateCurvatureCovariance(
  std::span<const double> scan,
  const FSM::Pose& pose,
  const FSM::Reference& reference,
  FSM::RaySearch ray_search,
  double step_floor_xy,
  double max_uncertainty_xy,
  double max_uncertainty_t,
  double scale_factor,
  std::span<const char> scan_hit_nothing = {},
  std::span<const char> ring_hit_nothing = {});

/**
 * @brief The covariance of a uniform spread over the largest uncertainty,
 * in every direction and with no correlation.
 * @param max_uncertainty_xy the largest uncertainty in position, as the
 * half width of the spread, in metres.
 * @param max_uncertainty_t the largest uncertainty in heading, as the half
 * width of the spread, in radians.
 * @return `max_uncertainty_xy` squared over 3 twice and `max_uncertainty_t`
 * squared over 3 on the diagonal.
 */
Eigen::Matrix3d largestUncertaintyCovariance(double max_uncertainty_xy,
  double max_uncertainty_t);

/**
 * @brief The Jacobian of the composition of `relative` onto `base`, as
 * `FSM::Utils::computeTransform(relative, base)` composes them, with
 * respect to `base`.
 */
Eigen::Matrix3d compositionJacobianOfBase(
  const FSM::Pose& base, const FSM::Pose& relative);

/**
 * @brief The Jacobian of the composition of a relative pose onto `base`
 * with respect to that relative pose.
 */
Eigen::Matrix3d compositionJacobianOfRelative(const FSM::Pose& base);

/**
 * @brief The Jacobian of the inverse of `pose` with respect to `pose`.
 */
Eigen::Matrix3d inverseJacobian(const FSM::Pose& pose);

/**
 * @brief The covariance of `relative` composed onto `base`, from the
 * covariances of the two, taken as independent.
 */
Eigen::Matrix3d composedCovariance(
  const FSM::Pose& base, const Eigen::Matrix3d& base_covariance,
  const FSM::Pose& relative, const Eigen::Matrix3d& relative_covariance);

/**
 * @brief The covariance of the inverse of `pose`, from the covariance of
 * `pose`.
 */
Eigen::Matrix3d inverseCovariance(
  const FSM::Pose& pose, const Eigen::Matrix3d& covariance);

}

#endif
