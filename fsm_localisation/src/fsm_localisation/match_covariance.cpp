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

/**
 * @brief The covariance of a match from the curvature of its error.
 * @details This file is a translation unit of its own, apart from the one
 * that instantiates `FSM::Match::fmt`, so that its calls into the core cannot
 * change how the matcher itself is compiled.
 */
#include "fsm_localisation/match_covariance.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <limits>
#include <numeric>
#include <utility>
#include <vector>

#include <Eigen/Eigenvalues>

namespace fsm_localisation
{
namespace
{
/** @brief The axes of a planar pose: x, y and heading. */
constexpr int kAxes = 3;

/**
 * @brief A uniform spread over a half width `w` has the variance `w^2`
 * over this.
 */
constexpr double kUniformSpreadVarianceDivisor = 3.0;

/**
 * @brief An inclusion bound, in metres, that no residual exceeds. Only the
 * residuals it does not touch are read.
 */
constexpr double kEveryRayIncluded_m = std::numeric_limits<double>::max();

/**
 * @brief The difference of `scan` less the ranges cast from `reference` at
 * `pose`, one a ray, in metres.
 */
std::vector<double> residualsAt(const std::span<const double> scan,
  const FSM::Pose& pose, const FSM::Reference& reference,
  const FSM::RaySearch ray_search)
{
  const std::vector<std::pair<double, double>> intersections =
    FSM::X::find(pose, reference, static_cast<unsigned int>(scan.size()),
      ray_search);

  const std::vector<double> cast =
    FSM::Utils::points2scan(intersections, pose);

  return FSM::Utils::diffScansPerRay(scan, cast, kEveryRayIncluded_m)
         .diff_true;
}

/**
 * @brief The mean absolute value of `residuals`, summed in the order
 * `FSM::Translation::tff` sums its criterion.
 */
double meanAbsolute(const std::vector<double>& residuals)
{
  std::vector<double> magnitudes(residuals.size());
  std::ranges::transform(residuals, magnitudes.begin(),
    [](const double residual) { return std::fabs(residual); });

  return std::accumulate(magnitudes.begin(), magnitudes.end(), 0.0)
         / static_cast<double>(residuals.size());
}

/**
 * @brief The median absolute value of `residuals`.
 */
double medianAbsolute(const std::vector<double>& residuals)
{
  std::vector<double> magnitudes(residuals.size());
  std::ranges::transform(residuals, magnitudes.begin(),
    [](const double residual) { return std::fabs(residual); });

  const std::size_t middle = magnitudes.size() / 2;
  std::ranges::nth_element(magnitudes, magnitudes.begin() + middle);
  const double upper = magnitudes[middle];

  if (magnitudes.size() % 2 != 0)
    return upper;

  const double lower =
    *std::max_element(magnitudes.begin(), magnitudes.begin() + middle);

  return (lower + upper) / 2.0;
}

}

/**
 * @details One left fold from zero over `scan`, divided by the count of its
 * rays.
 */
double meanRange(const std::span<const double> scan)
{
  return std::accumulate(scan.begin(), scan.end(), 0.0)
    / static_cast<double>(scan.size());
}

/**
 * @details The error is the matcher's own translation criterion, the mean
 * absolute residual over all rays, cast as `FSM::Translation::tff` casts it.
 * It is evaluated at the answer and at 12 poses moved one step from it:
 * forward and back along each axis, and forward and back along each pair of
 * axes together. Central differences of these give its curvature in step
 * units.
 * The position step is the larger of `step_floor_xy` and the median absolute
 * residual at the answer. The heading step moves the scan's mean ray end as
 * far as the position step moves it.
 * Each eigenvector of the curvature takes the variance `scale_factor` times
 * the scale over its eigenvalue, the scale being the position step over the
 * count of rays whose residual lies within it. The variance never exceeds
 * that of a uniform spread over the largest uncertainty along the
 * eigenvector. A direction in which the error does not rise, or a match with
 * no ray within a step, takes that variance.
 */
CurvatureCovariance estimateCurvatureCovariance(
  const std::span<const double> scan,
  const FSM::Pose& pose,
  const FSM::Reference& reference,
  const FSM::RaySearch ray_search,
  const double step_floor_xy,
  const double max_uncertainty_xy,
  const double max_uncertainty_t,
  const double scale_factor)
{
  const std::vector<double> residuals =
    residualsAt(scan, pose, reference, ray_search);

  const double error_at_answer = meanAbsolute(residuals);

  const double step_xy = std::max(step_floor_xy, medianAbsolute(residuals));
  const double step_heading = step_xy / meanRange(scan);
  const Eigen::Vector3d steps(step_xy, step_xy, step_heading);

  const auto within_step = std::ranges::count_if(residuals,
    [step_xy](const double residual)
    {
      return std::fabs(residual) <= step_xy;
    });

  const double scale = within_step > 0
    ? step_xy / static_cast<double>(within_step)
    : std::numeric_limits<double>::infinity();

  const auto errorAt = [&](const Eigen::Vector3d& offset_in_steps)
    {
      const Eigen::Vector3d offset = offset_in_steps.cwiseProduct(steps);
      const FSM::Pose moved{
        pose.x + offset(0), pose.y + offset(1), pose.t + offset(2)};
      return meanAbsolute(residualsAt(scan, moved, reference, ray_search));
    };

  std::array<double, kAxes> forward{};
  std::array<double, kAxes> backward{};
  Eigen::Matrix3d curvature = Eigen::Matrix3d::Zero();

  for (int i = 0; i < kAxes; i++)
  {
    const Eigen::Vector3d unit = Eigen::Vector3d::Unit(i);
    forward[i] = errorAt(unit);
    backward[i] = errorAt(-unit);
    curvature(i, i) = forward[i] - 2.0 * error_at_answer + backward[i];
  }

  for (int i = 0; i < kAxes; i++)
    for (int j = i + 1; j < kAxes; j++)
    {
      const Eigen::Vector3d both =
        Eigen::Vector3d::Unit(i) + Eigen::Vector3d::Unit(j);
      const double mixed = (errorAt(both) + errorAt(-both)
        - forward[i] - backward[i] - forward[j] - backward[j]
        + 2.0 * error_at_answer) / 2.0;
      curvature(i, j) = mixed;
      curvature(j, i) = mixed;
    }

  const Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> solver(curvature);
  const Eigen::Matrix3d& directions = solver.eigenvectors();
  const Eigen::Vector3d half_widths = Eigen::Vector3d(max_uncertainty_xy,
    max_uncertainty_xy, max_uncertainty_t).cwiseQuotient(steps);

  Eigen::Vector3d variances = Eigen::Vector3d::Zero();

  for (int k = 0; k < kAxes; k++)
  {
    const double cap = 1.0 / (kUniformSpreadVarianceDivisor
      * directions.col(k).cwiseQuotient(half_widths).squaredNorm());
    const double eigenvalue = solver.eigenvalues()(k);

    variances(k) = eigenvalue > 0.0 && within_step > 0
      ? std::min(scale_factor * scale / eigenvalue, cap)
      : cap;
  }

  const Eigen::Matrix3d covariance_in_steps =
    directions * variances.asDiagonal() * directions.transpose();

  return CurvatureCovariance{
    steps.asDiagonal() * covariance_in_steps * steps.asDiagonal(),
    scale,
    step_xy,
    step_heading};
}

/**
 * @details The variance of a uniform spread over a half width `w` is `w^2`
 * over 3. Along a single axis the half width is that axis's largest
 * uncertainty.
 */
Eigen::Matrix3d largestUncertaintyCovariance(const double max_uncertainty_xy,
  const double max_uncertainty_t)
{
  const Eigen::Vector3d variances = Eigen::Vector3d(
    max_uncertainty_xy * max_uncertainty_xy,
    max_uncertainty_xy * max_uncertainty_xy,
    max_uncertainty_t * max_uncertainty_t) / kUniformSpreadVarianceDivisor;

  return variances.asDiagonal();
}

/**
 * @details The composed position is that of `base` plus `relative`'s
 * position turned by `base`'s heading, so only the heading of `base` moves
 * it other than one for one.
 */
Eigen::Matrix3d compositionJacobianOfBase(const FSM::Pose& base,
  const FSM::Pose& relative)
{
  const double c = std::cos(base.t);
  const double s = std::sin(base.t);

  Eigen::Matrix3d jacobian = Eigen::Matrix3d::Identity();
  jacobian(0, 2) = -s * relative.x - c * relative.y;
  jacobian(1, 2) = c * relative.x - s * relative.y;
  return jacobian;
}

/**
 * @details The relative position is turned by `base`'s heading, and the
 * relative heading adds to `base`'s one for one.
 */
Eigen::Matrix3d compositionJacobianOfRelative(const FSM::Pose& base)
{
  const double c = std::cos(base.t);
  const double s = std::sin(base.t);

  Eigen::Matrix3d jacobian = Eigen::Matrix3d::Identity();
  jacobian(0, 0) = c;
  jacobian(0, 1) = -s;
  jacobian(1, 0) = s;
  jacobian(1, 1) = c;
  return jacobian;
}

/**
 * @details The inverse of `(x, y, t)` is `(-c x - s y, s x - c y, -t)`, with
 * `c` and `s` the cosine and sine of `t`.
 */
Eigen::Matrix3d inverseJacobian(const FSM::Pose& pose)
{
  const double c = std::cos(pose.t);
  const double s = std::sin(pose.t);

  Eigen::Matrix3d jacobian;
  jacobian << -c, -s, s * pose.x - c * pose.y,
    s, -c, c * pose.x + s * pose.y,
    0.0, 0.0, -1.0;
  return jacobian;
}

/**
 * @details First order propagation through the two Jacobians of the
 * composition.
 */
Eigen::Matrix3d composedCovariance(const FSM::Pose& base,
  const Eigen::Matrix3d& base_covariance, const FSM::Pose& relative,
  const Eigen::Matrix3d& relative_covariance)
{
  const Eigen::Matrix3d of_base = compositionJacobianOfBase(base, relative);
  const Eigen::Matrix3d of_relative = compositionJacobianOfRelative(base);

  return of_base * base_covariance * of_base.transpose()
    + of_relative * relative_covariance * of_relative.transpose();
}

/**
 * @details First order propagation through the Jacobian of the inverse.
 */
Eigen::Matrix3d inverseCovariance(const FSM::Pose& pose,
  const Eigen::Matrix3d& covariance)
{
  const Eigen::Matrix3d jacobian = inverseJacobian(pose);
  return jacobian * covariance * jacobian.transpose();
}

}
