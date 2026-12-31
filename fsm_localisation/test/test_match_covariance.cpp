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
 * @brief The covariance over x, y and heading that each match reports, read
 * from `Corrector` and `Matcher` as a caller reads it.
 * @details
 * Map scenes are drawn as occupancy grids, and each scan is cast from the
 * grid at a chosen truth, as `test_corrector.cpp` does. Odometry cases use
 * the analytic scans of `pure_translation_scans.csv`, as
 * `test_keyframes.cpp` does. Every covariance is in the frame its pose is
 * given in: the map's for a correction, the odometry's for the accumulated
 * pose, and the last matched scan's for the step.
 */

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <expected>
#include <format>
#include <fstream>
#include <functional>
#include <limits>
#include <memory>
#include <numeric>
#include <optional>
#include <sstream>
#include <string>
#include <utility>
#include <vector>

#include <Eigen/Core>
#include <Eigen/Eigenvalues>
#include <Eigen/LU>

#include "fsm_localisation/fsm_localisation.hpp"
#include "fsm_localisation/match_covariance.hpp"
#include "fsm_localisation/occupancy_grid_map.hpp"

namespace
{
using fsm_localisation::CastingMethod;
using fsm_localisation::CorrectionError;
using fsm_localisation::CorrectionResult;
using fsm_localisation::Corrector;
using fsm_localisation::Matcher;
using fsm_localisation::MatchError;
using fsm_localisation::MatchResult;
using fsm_localisation::OccupancyGridMap;
using fsm_localisation::Parameters;
using fsm_localisation::Pose;

const std::int8_t kBlocked = 100;
const std::int8_t kFree = 0;
const int kOccupancyThreshold = 50;
const double kResolution_m = 0.05;

const unsigned int kNumRays = 360U;
const double kFullTurn_rad = 2.0 * M_PI;
const double kFirstRayAtMinusPi_rad = -M_PI;

const unsigned int kSeed = 20261229U;

const double kRelativeRounding = 1e-9;

const double kUnscaled = 1.0;
const double kFittedMapScale = 3500.0;
const double kFittedOdometryScale = 440.0;
const double kDoubledScale = 2.0;

const double kUniformVarianceDivisor = 3.0;

const unsigned int kPillarCells = 3U;

const unsigned int kRoomColumns = 121U;
const unsigned int kRoomRows = 91U;
const double kRoomRangeMax_m = 12.0;
const Pose kRoomTruth{1.53, 1.07, 0.4};

const unsigned int kCorridorRows = 41U;
const unsigned int kClosedCorridorColumns = 161U;
const unsigned int kOpenCorridorColumns = 401U;
const double kClosedCorridorRangeMax_m = 12.0;
const double kOpenCorridorRangeMax_m = 3.0;
const double kCorridorTruthOffset_m = 0.03;
const double kCorridorHeading_rad = 0.1;

const double kKeyframeDistanceInSteps = 2.5;
const double kKeyframeAngleNeverReached_rad = 1.0;

const Pose kInitialPose{0.7, -0.4, 0.3};
const double kInitialDeviationXY_m = 0.1;
const double kInitialDeviationHeading_rad = 0.05;
const double kInitialCorrelationXY = 0.3;

const std::size_t kScansBeforeClear = 3U;

const int kPoseAxes = 3;

/**
 * @brief The step of the central differences, near the cube root of the
 * double epsilon, where truncation and rounding errors are about equal.
 */
const double kFiniteDifferenceStep = 1e-5;

/**
 * @brief The relative tolerance against finite difference Jacobians, whose
 * entries are good to about 1e-10, so a hundredfold margin over that error.
 */
const double kFiniteDifferenceTolerance = 1e-8;

const Pose kBasePose{1.2, -0.7, 2.1};
const Pose kRelativePose{0.4, 0.9, -0.6};
const Eigen::Vector3d kBaseDeviations{0.2, 0.1, 0.05};
const double kBaseCorrelation = 0.4;
const Eigen::Vector3d kRelativeDeviations{0.03, 0.06, 0.02};
const double kRelativeCorrelation = -0.3;

const Pose kPlacedPose{-0.5, 1.3, -2.4};
const Eigen::Vector3d kPlacedDeviations{0.15, 0.08, 0.04};
const double kPlacedCorrelation = 0.2;

/**
 * @brief The smallest position step of a correction's curvature, two cells
 * of the map, as the corrector passes it to the estimator.
 */
const double kStepFloorCells = 2.0;

const std::size_t kOccludedRayEvery = 12U;
const double kOccluderShortening_m = 0.5;

/**
 * @brief A start a few centimetres and a few hundredths of a radian from
 * `kRoomTruth`, from which the correction converges with no recovery.
 */
const Pose kNearbyStart{1.60, 1.01, 0.44};

/**
 * @brief Every third ray is left as cast and the others are moved by
 * between `kLeastMisplacement_m` and `kMostMisplacement_m`, rising with the
 * ray's index, so that two thirds of the rays are off by more than the two
 * cell step floor, the median residual sets the step and no two moved rays
 * tie at it.
 */
const std::size_t kUntouchedRayEvery = 3U;
const double kLeastMisplacement_m = 0.12;
const double kMostMisplacement_m = 0.18;

/**
 * @brief The relative tolerance of the known-value covariances. Measured
 * over six builds against planted faults, the code agrees to 3.2e-13 at
 * worst and the smallest fault misses by 3.8e-3.
 */
const double kKnownValueTolerance = 1e-10;

/**
 * @brief A map covariance factor that lifts the heading variance of the
 * occluded correction past a uniform spread over `max_uncertainty_t`.
 */
const double kHeadingCappingScale = 1e5;

/**
 * @brief The factor the restart bounds are multiplied by, so that they
 * differ from the largest uncertainty, which defaults to their defaults.
 */
const double kRestartBoundFactor = 0.5;

/**
 * @brief The factor the largest uncertainty is multiplied by, so that it
 * differs from the restart bounds, whose defaults it defaults to.
 */
const double kLargestUncertaintyFactor = 2.0;

/**
 * @brief Half a position step: an answer farther than this from the
 * keyframe has its curvature taken at a pose apart from the keyframe's.
 */
const double kHalfStep = 0.5;

const std::size_t kNicheRays = 360U;
const double kNicheRange_m = 0.5;
const double kOpenedNicheGap_m = 0.1;
const double kOpenRange_m = 3.0;
const double kConvergingNicheGap_m = 0.25;
const unsigned int kSpareRecoveries = 5U;

/**
 * @brief The half width of an odometry corridor along x, in metres. Its
 * rays reach the walls within `kOpenCorridorRangeMax_m` and hit nothing
 * beyond it, so both ends of the corridor stay open.
 */
const double kOdometryCorridorHalfWidth_m = 1.0;

/**
 * @brief How many times its cap the uncapped variance along the least
 * curved direction of a step is made to be, so that the cap binds there.
 */
const double kCapOvershoot = 10.0;

/** @brief The one ray of a scan that hits something, and its range. */
const std::size_t kLoneRay = 0U;
const double kLoneRayRange_m = 1.0;

/**
 * @brief The motion of the second scan from the first, and of the third
 * from the second, in the rich room.
 */
const Pose kSecondScanMotion{0.04, -0.03, 0.02};
const Pose kThirdScanMotion{-0.03, 0.05, -0.03};

/**
 * @brief The first ray and the count of the rays that hit nothing in the
 * second scan and in the third, in rays of a turn of `kNumRays`.
 */
const std::size_t kSecondOpeningFirstRay = 36U;
const std::size_t kSecondOpeningRays = 36U;
const std::size_t kThirdMissesFirstRay = 200U;
const std::size_t kThirdMissesRays = 25U;

/**
 * @brief A keyframe distance and angle at which every scan becomes the
 * keyframe of the next.
 */
const double kEveryScanAKeyframe = 0.0;

/** @brief How many raw rays a scan has for each ray it is reduced to. */
const std::size_t kRawRaysPerReducedRay = 2U;

struct Pillar
{
  unsigned int column;
  unsigned int row;
};

struct Scene
{
  std::string name;
  unsigned int columns;
  unsigned int rows;
  bool closed_ends;
  std::vector<Pillar> pillars;
  Pose truth;
  double range_max_m;
};

const std::vector<Pillar> kSparsePillars = {{80U, 60U}};

const std::vector<Pillar> kRichPillars = {
  {80U, 60U}, {20U, 60U}, {50U, 72U}, {95U, 25U}, {60U, 40U}, {40U, 10U}};

Scene sparseRoom()
{
  return {"sparse_room", kRoomColumns, kRoomRows, true, kSparsePillars,
    kRoomTruth, kRoomRangeMax_m};
}

Scene richRoom()
{
  return {"rich_room", kRoomColumns, kRoomRows, true, kRichPillars,
    kRoomTruth, kRoomRangeMax_m};
}

Pose corridorMiddle(const unsigned int columns)
{
  return Pose{0.5 * columns * kResolution_m + kCorridorTruthOffset_m,
    0.5 * kCorridorRows * kResolution_m, kCorridorHeading_rad};
}

Scene closedCorridor()
{
  return {"closed_corridor", kClosedCorridorColumns, kCorridorRows, true, {},
    corridorMiddle(kClosedCorridorColumns), kClosedCorridorRangeMax_m};
}

Scene openCorridor()
{
  return {"open_corridor", kOpenCorridorColumns, kCorridorRows, false, {},
    corridorMiddle(kOpenCorridorColumns), kOpenCorridorRangeMax_m};
}

nav_msgs::msg::OccupancyGrid gridOf(const Scene& scene)
{
  nav_msgs::msg::OccupancyGrid message;

  message.info.width = scene.columns;
  message.info.height = scene.rows;
  message.info.resolution = static_cast<float>(kResolution_m);
  message.info.origin.orientation.w = 1.0;

  message.data.assign(
    static_cast<std::size_t>(scene.columns) * scene.rows, kFree);

  const auto block = [&message, &scene](const unsigned int column,
      const unsigned int row)
    {
      message.data[static_cast<std::size_t>(row) * scene.columns + column] =
        kBlocked;
    };

  for (unsigned int column = 0U; column < scene.columns; column++)
  {
    block(column, 0U);
    block(column, scene.rows - 1U);
  }

  if (scene.closed_ends)
  {
    for (unsigned int row = 0U; row < scene.rows; row++)
    {
      block(0U, row);
      block(scene.columns - 1U, row);
    }
  }

  for (const Pillar& pillar : scene.pillars)
    for (unsigned int column = 0U; column < kPillarCells; column++)
      for (unsigned int row = 0U; row < kPillarCells; row++)
        block(pillar.column + column, pillar.row + row);

  return message;
}

std::shared_ptr<const OccupancyGridMap> mapOf(const Scene& scene)
{
  const std::expected<std::shared_ptr<const OccupancyGridMap>, std::string>
    map = OccupancyGridMap::build(gridOf(scene), kOccupancyThreshold,
      CastingMethod::ray_marching);

  return map.has_value() ? *map : nullptr;
}

Parameters defaultParameters()
{
  Parameters parameters;
  parameters.rng_seed = kSeed;
  parameters.estimate_map_covariance = true;
  parameters.map_covariance_scale = kUnscaled;
  parameters.odometry_covariance_scale = kUnscaled;
  return parameters;
}

/**
 * @brief The correction of the scan cast at the scene's truth, started from
 * that truth, or nothing where the map cannot be built or the correction is
 * refused.
 */
std::optional<CorrectionResult> correctAtTruth(const Scene& scene,
  const Parameters& parameters)
{
  const std::shared_ptr<const OccupancyGridMap> map = mapOf(scene);

  if (map == nullptr)
  {
    ADD_FAILURE() << scene.name << ": the map could not be built";
    return std::nullopt;
  }

  const std::vector<double> scan =
    map->ranges(scene.truth, kNumRays, scene.range_max_m);

  const Corrector corrector(parameters, map);

  const std::expected<CorrectionResult, CorrectionError> corrected =
    corrector.correct(scan, scene.truth, scene.range_max_m, kFullTurn_rad,
      kFirstRayAtMinusPi_rad);

  if (!corrected.has_value())
  {
    ADD_FAILURE() << scene.name << ": the correction was refused with error "
      << static_cast<int>(corrected.error());
    return std::nullopt;
  }

  return *corrected;
}

std::string fixture(const std::string& name)
{
  return std::string(FSM_LOCALISATION_TEST_FIXTURES) + "/" + name;
}

std::vector<std::vector<double>> readScans(const std::string& name)
{
  std::ifstream file(fixture(name));
  EXPECT_TRUE(file.good()) << "cannot open " << fixture(name);

  std::size_t count = 0;
  std::size_t size = 0;
  file >> count >> size;

  std::vector<std::vector<double>> scans(count, std::vector<double>(size));
  for (std::size_t s = 0; s < count; s++)
    for (std::size_t i = 0; i < size; i++)
      file >> scans[s][i];

  return scans;
}

std::vector<Pose> readTruth(const std::string& name)
{
  std::ifstream file(fixture(name));
  EXPECT_TRUE(file.good()) << "cannot open " << fixture(name);

  std::string line;
  std::getline(file, line);

  std::vector<Pose> truth;
  while (std::getline(file, line))
  {
    std::replace(line.begin(), line.end(), ',', ' ');
    std::istringstream fields(line);
    double index = 0.0;
    double stamp = 0.0;
    Pose pose;
    fields >> index >> stamp >> pose.x >> pose.y >> pose.t;
    truth.push_back(pose);
  }
  return truth;
}

Eigen::Matrix3d initialCovariance()
{
  const double variance_xy =
    kInitialDeviationXY_m * kInitialDeviationXY_m;
  const double variance_heading =
    kInitialDeviationHeading_rad * kInitialDeviationHeading_rad;
  const double covariance_xy = kInitialCorrelationXY * variance_xy;

  Eigen::Matrix3d covariance;
  covariance << variance_xy, covariance_xy, 0.0,
    covariance_xy, variance_xy, 0.0,
    0.0, 0.0, variance_heading;
  return covariance;
}

/**
 * @brief The variance of a uniform spread over a span of half width
 * `half_width`.
 */
double uniformVariance(const double half_width)
{
  return half_width * half_width / kUniformVarianceDivisor;
}

/**
 * @brief The keyframe's covariance carried to `pose` by composing a match
 * with the keyframe's pose, through the Jacobian of that composition with
 * respect to the keyframe.
 */
Eigen::Matrix3d carriedForward(const Eigen::Matrix3d& keyframe_covariance,
  const Pose& keyframe, const Pose& pose)
{
  Eigen::Matrix3d jacobian = Eigen::Matrix3d::Identity();
  jacobian(0, 2) = -(pose.y - keyframe.y);
  jacobian(1, 2) = pose.x - keyframe.x;
  return jacobian * keyframe_covariance * jacobian.transpose();
}

double smallestEigenvalue(const Eigen::Matrix3d& matrix)
{
  const Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> solver(matrix);
  return solver.eigenvalues().minCoeff();
}

/**
 * @brief Checks that `covariance` is symmetric, has no negative eigenvalue
 * and is not all zeros, within rounding relative to its own size.
 */
void expectACovariance(const Eigen::Matrix3d& covariance)
{
  const double size = covariance.norm();
  const double rounding = kRelativeRounding * size;

  EXPECT_LE((covariance - covariance.transpose()).norm(), rounding)
    << covariance;
  EXPECT_GE(smallestEigenvalue(covariance), -rounding) << covariance;
  EXPECT_GT(covariance.trace(), 0.0) << covariance;
}

void expectSameMatrix(const Eigen::Matrix3d& actual,
  const Eigen::Matrix3d& expected,
  const double relative_tolerance = kRelativeRounding)
{
  const double rounding = relative_tolerance * expected.norm();

  for (Eigen::Index row = 0; row < actual.rows(); row++)
    for (Eigen::Index column = 0; column < actual.cols(); column++)
      EXPECT_NEAR(actual(row, column), expected(row, column), rounding)
        << "entry (" << row << ", " << column << ")";
}

/**
 * @brief A covariance with the deviations `deviations` and the correlation
 * `correlation` between every pair of axes.
 */
Eigen::Matrix3d correlatedCovariance(const Eigen::Vector3d& deviations,
  const double correlation)
{
  Eigen::Matrix3d correlations =
    Eigen::Matrix3d::Constant(correlation);
  correlations.diagonal().setOnes();
  return deviations.asDiagonal() * correlations * deviations.asDiagonal();
}

Eigen::Matrix3d transformOf(const Pose& pose)
{
  return FSM::Utils::computeTransform(pose, Eigen::Matrix3d::Identity());
}

Pose poseOf(const Eigen::Matrix3d& transform)
{
  return Pose{transform(0, 2), transform(1, 2),
    std::atan2(transform(1, 0), transform(0, 0))};
}

/**
 * @brief `relative` composed onto `base` by `FSM::Utils::computeTransform`.
 */
Pose composed(const Pose& base, const Pose& relative)
{
  return poseOf(FSM::Utils::computeTransform(relative, transformOf(base)));
}

/**
 * @brief The inverse of `pose`, as the matcher inverts its transforms.
 */
Pose inverted(const Pose& pose)
{
  return poseOf(transformOf(pose).inverse());
}

double wrapped(const double angle_rad)
{
  return std::atan2(std::sin(angle_rad), std::cos(angle_rad));
}

/**
 * @brief The Jacobian of `function` at `at` by central differences, with
 * the heading difference wrapped.
 */
template<typename Function>
Eigen::Matrix3d finiteDifferenceJacobian(const Function& function,
  const Pose& at)
{
  Eigen::Matrix3d jacobian;

  for (int axis = 0; axis < kPoseAxes; axis++)
  {
    const Eigen::Vector3d step =
      kFiniteDifferenceStep * Eigen::Vector3d::Unit(axis);
    const Pose forward =
      function(Pose{at.x + step(0), at.y + step(1), at.t + step(2)});
    const Pose backward =
      function(Pose{at.x - step(0), at.y - step(1), at.t - step(2)});

    jacobian.col(axis) = Eigen::Vector3d(forward.x - backward.x,
      forward.y - backward.y, wrapped(forward.t - backward.t))
      / (2.0 * kFiniteDifferenceStep);
  }

  return jacobian;
}

Eigen::Matrix3d propagated(const Eigen::Matrix3d& jacobian,
  const Eigen::Matrix3d& covariance)
{
  return jacobian * covariance * jacobian.transpose();
}

/**
 * @brief The covariance of a match `match` against `keyframe`, turned back
 * from the accumulated covariance it gives over a keyframe of zero
 * covariance, through the inverse of the composition's Jacobian taken by
 * central differences.
 */
Eigen::Matrix3d matchCovarianceOver(const Pose& keyframe, const Pose& match,
  const Eigen::Matrix3d& accumulated_covariance)
{
  const Eigen::Matrix3d turned_back = finiteDifferenceJacobian(
    [&keyframe](const Pose& relative) { return composed(keyframe, relative); },
    match).inverse();
  return propagated(turned_back, accumulated_covariance);
}

/**
 * @brief The absolute differences between `scan` and the ranges `map` casts
 * at `pose`, one a ray, in metres.
 */
std::vector<double> absoluteResiduals(const std::vector<double>& scan,
  const OccupancyGridMap& map, const Pose& pose, const double range_max_m)
{
  const std::vector<double> cast = map.ranges(pose,
    static_cast<unsigned int>(scan.size()), range_max_m);

  std::vector<double> residuals(scan.size());
  for (std::size_t i = 0; i < scan.size(); i++)
    residuals[i] = std::fabs(scan[i] - cast[i]);
  return residuals;
}

double meanOf(const std::vector<double>& values)
{
  return std::accumulate(values.begin(), values.end(), 0.0)
    / static_cast<double>(values.size());
}

/**
 * @brief The middle value of `values`, or the mean of the two middle values
 * for an even count.
 */
double medianOf(std::vector<double> values)
{
  std::sort(values.begin(), values.end());
  const std::size_t middle = values.size() / 2U;
  return values.size() % 2U != 0U
    ? values[middle]
    : (values[middle - 1U] + values[middle]) / 2.0;
}

/**
 * @brief The largest entry of `actual - expected` over the norm of
 * `expected`, the quantity `expectSameMatrix` bounds.
 */
double largestRelativeDifference(const Eigen::Matrix3d& actual,
  const Eigen::Matrix3d& expected)
{
  return (actual - expected).cwiseAbs().maxCoeff() / expected.norm();
}

std::string scientific(const double value)
{
  return std::format("{:.3e}", value);
}

/**
 * @brief The variance of a uniform spread over the largest uncertainty, on
 * the diagonal, with no correlation: `max_uncertainty_xy` squared over 3
 * twice and `max_uncertainty_t` squared over 3.
 */
Eigen::Matrix3d largestUncertainty(const Parameters& parameters)
{
  Eigen::Matrix3d cap = Eigen::Matrix3d::Zero();
  cap(0, 0) = uniformVariance(parameters.max_uncertainty_xy);
  cap(1, 1) = uniformVariance(parameters.max_uncertainty_xy);
  cap(2, 2) = uniformVariance(parameters.max_uncertainty_t);
  return cap;
}

/**
 * @brief The curvature of the mean absolute residual at an answer, in
 * metres and radians, with the steps it was taken with and the scale
 * `h / n_h`, where `h` is the position step and `n_h` the count of rays
 * whose residual lies within `h`.
 */
struct KnownCurvature
{
  Eigen::Matrix3d curvature;
  Eigen::Vector3d steps;
  double scale;
};

/**
 * @brief The curvature at `answer` of the mean of the absolute residuals
 * that `residualsAt` gives at a pose, from 13 errors by central
 * differences, with the position step the larger of `step_floor_xy` and
 * the median residual, and the heading step that over the mean of `scan`.
 */
template<typename Residuals>
KnownCurvature knownCurvature(const Residuals& residualsAt,
  const Pose& answer, const std::vector<double>& scan,
  const double step_floor_xy)
{
  const std::vector<double> residuals = residualsAt(answer);

  const double step_xy = std::max(step_floor_xy, medianOf(residuals));
  const double step_heading = step_xy / meanOf(scan);
  const Eigen::Vector3d steps(step_xy, step_xy, step_heading);

  const double within_step = static_cast<double>(std::count_if(
    residuals.begin(), residuals.end(),
    [step_xy](const double residual) { return residual <= step_xy; }));

  const auto errorAt = [&](const Eigen::Vector3d& offset_in_steps)
    {
      const Eigen::Vector3d offset = offset_in_steps.cwiseProduct(steps);
      return meanOf(residualsAt(Pose{
        answer.x + offset(0), answer.y + offset(1), answer.t + offset(2)}));
    };

  const double error_at_answer = errorAt(Eigen::Vector3d::Zero());
  Eigen::Matrix3d curvature;

  for (int i = 0; i < kPoseAxes; i++)
    for (int j = 0; j < kPoseAxes; j++)
    {
      const Eigen::Vector3d along_i = Eigen::Vector3d::Unit(i);
      const Eigen::Vector3d along_j = Eigen::Vector3d::Unit(j);

      curvature(i, j) = i == j
        ? (errorAt(along_i) - 2.0 * error_at_answer + errorAt(-along_i))
          / (steps(i) * steps(i))
        : (errorAt(along_i + along_j) + errorAt(-along_i - along_j)
          - errorAt(along_i) - errorAt(-along_i)
          - errorAt(along_j) - errorAt(-along_j) + 2.0 * error_at_answer)
          / (2.0 * steps(i) * steps(j));
    }

  return KnownCurvature{curvature, steps, step_xy / within_step};
}

/**
 * @brief `factor` times the scale times the plain inverse of the curvature,
 * `factor * (h / n_h) * H^-1`, the covariance of a match that reaches no
 * cap.
 */
Eigen::Matrix3d scaledInverse(const KnownCurvature& known,
  const double factor)
{
  return factor * known.scale * known.curvature.inverse();
}

/**
 * @brief The largest uncertainty in step units, `max_uncertainty_xy` over
 * the position step twice and `max_uncertainty_t` over the heading step.
 */
Eigen::Vector3d largestUncertaintyInSteps(const KnownCurvature& known,
  const double max_uncertainty_xy, const double max_uncertainty_t)
{
  return Eigen::Vector3d(max_uncertainty_xy, max_uncertainty_xy,
    max_uncertainty_t).cwiseQuotient(known.steps);
}

/**
 * @brief Whether every direction of `covariance` in step units lies below
 * the smallest single axis cap of the largest uncertainty, so that no cap
 * can bind.
 */
bool reachesNoCap(const Eigen::Matrix3d& covariance,
  const KnownCurvature& known, const double max_uncertainty_xy,
  const double max_uncertainty_t)
{
  const Eigen::Matrix3d in_steps = known.steps.cwiseInverse().asDiagonal()
    * covariance * known.steps.cwiseInverse().asDiagonal();
  return in_steps.eigenvalues().real().maxCoeff()
    < uniformVariance(largestUncertaintyInSteps(known, max_uncertainty_xy,
      max_uncertainty_t).minCoeff());
}

/**
 * @brief The capped covariance: each eigenvector of the curvature in step
 * units takes `factor` times the scale over its eigenvalue, but never more
 * than a uniform spread over the largest uncertainty along that
 * eigenvector, and the result is turned back into metres and radians.
 */
Eigen::Matrix3d cappedCovariance(const KnownCurvature& known,
  const double factor, const double max_uncertainty_xy,
  const double max_uncertainty_t)
{
  const Eigen::Matrix3d curvature_in_steps = known.steps.asDiagonal()
    * known.curvature * known.steps.asDiagonal();
  const Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> solver(
    curvature_in_steps);
  const Eigen::Vector3d half_widths =
    largestUncertaintyInSteps(known, max_uncertainty_xy, max_uncertainty_t);

  Eigen::Matrix3d covariance_in_steps = Eigen::Matrix3d::Zero();
  for (int k = 0; k < kPoseAxes; k++)
  {
    const Eigen::Vector3d direction = solver.eigenvectors().col(k);
    const double half_width = 1.0 / direction.cwiseQuotient(half_widths).norm();
    const double variance = std::min(
      factor * known.scale / solver.eigenvalues()(k),
      uniformVariance(half_width));
    covariance_in_steps += variance * direction * direction.transpose();
  }

  return known.steps.asDiagonal() * covariance_in_steps
    * known.steps.asDiagonal();
}

/**
 * @brief The ring that a whole turn of `scan` makes around the origin, the
 * first ray at minus pi and the rest evenly spread, in metres.
 */
std::vector<std::pair<double, double>> ringOf(const std::vector<double>& scan)
{
  std::vector<std::pair<double, double>> ring(scan.size());
  for (std::size_t i = 0; i < scan.size(); i++)
  {
    const double angle = static_cast<double>(i) * kFullTurn_rad
      / static_cast<double>(scan.size()) + kFirstRayAtMinusPi_rad;
    ring[i] = {scan[i] * std::cos(angle), scan[i] * std::sin(angle)};
  }
  return ring;
}

/**
 * @brief The absolute differences between `scan` and the distances from
 * `pose` to where its rays meet `ring`, found by `FSM::X::find` with
 * `ray_search`, one a ray, in metres.
 */
std::vector<double> ringResiduals(const std::vector<double>& scan,
  const std::vector<std::pair<double, double>>& ring, const Pose& pose,
  const FSM::RaySearch ray_search)
{
  const std::vector<std::pair<double, double>> hits = FSM::X::find(pose,
    ring, static_cast<unsigned int>(scan.size()), ray_search);

  std::vector<double> residuals(scan.size());
  for (std::size_t i = 0; i < scan.size(); i++)
    residuals[i] = std::fabs(scan[i]
      - std::hypot(hits[i].first - pose.x, hits[i].second - pose.y));
  return residuals;
}

/**
 * @brief The curvature at `answer` of an odometry step from `keyframe_scan`
 * to `scan`, with the errors cast by `FSM::X::find` into the ring of
 * `keyframe_scan` and the floor that ring's point spacing.
 */
KnownCurvature odometryCurvature(const std::vector<double>& keyframe_scan,
  const std::vector<double>& scan, const Pose& answer)
{
  const std::vector<std::pair<double, double>> ring = ringOf(keyframe_scan);
  const double ring_spacing_m = meanOf(keyframe_scan) * kFullTurn_rad
    / static_cast<double>(keyframe_scan.size());

  return knownCurvature(
    [&](const Pose& pose)
    {
      return ringResiduals(scan, ring, pose, FSM::RaySearch::angular);
    },
    answer, scan, ring_spacing_m);
}

class MapCovariance : public ::testing::TestWithParam<Scene>
{
};

std::string sceneName(const ::testing::TestParamInfo<Scene>& info)
{
  return info.param.name;
}

/**
 * @brief A call that places the trajectory anew: a clear, or an initial
 * pose with a covariance.
 */
struct Placement
{
  std::string name;
  bool clears;
  Pose pose;
  Eigen::Matrix3d covariance;
};

/**
 * @brief A clear, which places the trajectory at the origin with no
 * covariance.
 */
Placement clearing()
{
  return {"clear", true, Pose{}, Eigen::Matrix3d::Zero()};
}

Placement placingAnInitialPose()
{
  return {"initial_pose", false, kPlacedPose,
    correlatedCovariance(kPlacedDeviations, kPlacedCorrelation)};
}

class KeyframePlacement : public ::testing::TestWithParam<Placement>
{
};

std::string placementName(const ::testing::TestParamInfo<Placement>& info)
{
  return info.param.name;
}

/**
 * @brief A scan cast at `kRoomTruth` in the rich room and then disturbed,
 * and whether the median residual or the step floor sets its step.
 */
struct Disturbance
{
  std::string name;
  std::function<void(std::vector<double>&)> disturb;
  bool median_decides;
};

/**
 * @brief Every twelfth ray shortened by half a metre, so that `n_h` is not
 * the ray count and the step floor decides.
 */
Disturbance occluding()
{
  return {"occluded", [](std::vector<double>& scan)
    {
      for (std::size_t i = 0; i < scan.size(); i += kOccludedRayEvery)
        scan[i] -= kOccluderShortening_m;
    }, false};
}

/**
 * @brief Two rays in three moved outward and inward in turn, by more the
 * later the ray, so that the median decides.
 */
Disturbance misplacingMost()
{
  return {"mostly_misplaced", [](std::vector<double>& scan)
    {
      for (std::size_t i = 0; i < scan.size(); i++)
      {
        if (i % kUntouchedRayEvery == 0U)
          continue;
        const double misplacement = kLeastMisplacement_m
          + (kMostMisplacement_m - kLeastMisplacement_m)
          * static_cast<double>(i) / static_cast<double>(scan.size());
        scan[i] += i % 2U == 0U ? misplacement : -misplacement;
      }
    }, true};
}

class UncappedCorrection : public ::testing::TestWithParam<Disturbance>
{
};

std::string disturbanceName(
  const ::testing::TestParamInfo<Disturbance>& info)
{
  return info.param.name;
}

/**
 * @brief The odometry match of the opened niche against the niche, which
 * spends a budget of no recovery, under `parameters`.
 */
std::expected<MatchResult, MatchError> openedNicheMatch(
  const Parameters& parameters)
{
  const std::vector<double> niche(kNicheRays, kNicheRange_m);
  std::vector<double> opened(kNicheRays, kNicheRange_m + kOpenedNicheGap_m);
  std::fill(opened.begin() + kNicheRays / 2, opened.end(), kOpenRange_m);

  Matcher matcher(parameters);
  static_cast<void>(matcher.process(niche));

  return matcher.process(opened);
}

/**
 * @brief Checks that the occluded correction in the rich room under
 * `parameters` lifts its heading past the cap and equals
 * `cappedCovariance` on the curvature worked out at its answer.
 */
void expectTheHeadingCap(const Parameters& parameters)
{
  const Scene scene = richRoom();

  const std::shared_ptr<const OccupancyGridMap> map = mapOf(scene);
  ASSERT_NE(map, nullptr);
  std::vector<double> scan =
    map->ranges(scene.truth, kNumRays, scene.range_max_m);
  occluding().disturb(scan);

  const std::expected<CorrectionResult, CorrectionError> corrected =
    Corrector(parameters, map).correct(scan, kNearbyStart, scene.range_max_m,
      kFullTurn_rad, kFirstRayAtMinusPi_rad);
  ASSERT_TRUE(corrected.has_value());
  const Pose answer = corrected->corrected;

  const KnownCurvature known = knownCurvature(
    [&](const Pose& pose)
    {
      return absoluteResiduals(scan, *map, pose, scene.range_max_m);
    },
    answer, scan, kStepFloorCells * map->resolution());

  const Eigen::Matrix3d uncapped =
    scaledInverse(known, parameters.map_covariance_scale);
  const Eigen::Matrix3d expected = cappedCovariance(known,
    parameters.map_covariance_scale, parameters.max_uncertainty_xy,
    parameters.max_uncertainty_t);

  ASSERT_GT(uncapped(2, 2), uniformVariance(parameters.max_uncertainty_t))
    << "the heading stays inside the largest uncertainty:\n" << uncapped;

  const Eigen::Matrix3d& actual = corrected->covariance->covariance;
  ::testing::Test::RecordProperty("largest_relative_difference",
    scientific(largestRelativeDifference(actual, expected)));

  expectSameMatrix(actual, expected, kKnownValueTolerance);
}

/**
 * @brief The curvature at `answer` of a step from `keyframe_scan` to
 * `scan`, both reduced to their own ray count by
 * `FSM::Utils::subsampleScan` with `ray_search`, cast with `ray_search`
 * into the ring of the reduced keyframe, the floor that ring's point
 * spacing.
 */
KnownCurvature knownOdometryCurvature(const std::vector<double>& keyframe_scan,
  const std::vector<double>& scan, const Pose& answer,
  const FSM::RaySearch ray_search)
{
  const std::vector<double> reduced_keyframe = FSM::Utils::subsampleScan(
    keyframe_scan, keyframe_scan.size(), ray_search);
  const std::vector<double> reduced_scan =
    FSM::Utils::subsampleScan(scan, scan.size(), ray_search);

  const std::vector<std::pair<double, double>> ring =
    ringOf(reduced_keyframe);
  const double ring_spacing_m = meanOf(reduced_keyframe) * kFullTurn_rad
    / static_cast<double>(reduced_keyframe.size());

  return knownCurvature(
    [&](const Pose& pose)
    {
      return ringResiduals(reduced_scan, ring, pose, ray_search);
    },
    answer, reduced_scan, ring_spacing_m);
}

/**
 * @brief A ray that the driver reported as hitting nothing, by the value it
 * reported.
 */
struct OpenRay
{
  std::string name;
  double range_m;
};

class OpenOdometryCorridor : public ::testing::TestWithParam<OpenRay>
{
};

std::string openRayName(const ::testing::TestParamInfo<OpenRay>& info)
{
  return info.param.name;
}

/**
 * @brief A whole turn of `kNumRays` rays from the middle of a corridor along
 * x, `kOdometryCorridorHalfWidth_m` to each wall, with every ray beyond
 * `kOpenCorridorRangeMax_m` reported as `open_range_m`.
 */
std::vector<double> odometryCorridor(const double open_range_m)
{
  std::vector<double> scan(kNumRays);
  for (std::size_t i = 0; i < kNumRays; i++)
  {
    const double angle = static_cast<double>(i) * kFullTurn_rad
      / static_cast<double>(kNumRays) + kFirstRayAtMinusPi_rad;
    const double to_wall_m =
      kOdometryCorridorHalfWidth_m / std::fabs(std::sin(angle));
    scan[i] = to_wall_m < kOpenCorridorRangeMax_m ? to_wall_m : open_range_m;
  }
  return scan;
}

/**
 * @brief Whether `range_m` is a number above zero, the ranges a ray that
 * hit something reports.
 */
bool hitSomething(const double range_m)
{
  return std::isfinite(range_m) && range_m > 0.0;
}

/**
 * @brief `scan` with `rays` rays from `first_ray` on, both counted in rays
 * of a turn of `kNumRays`, reported as hitting nothing.
 */
std::vector<double> withMisses(std::vector<double> scan,
  const std::size_t first_ray, const std::size_t rays)
{
  const std::size_t first = first_ray * scan.size() / kNumRays;
  const std::size_t end = (first_ray + rays) * scan.size() / kNumRays;
  std::fill(scan.begin() + first, scan.begin() + end,
    std::numeric_limits<double>::infinity());
  return scan;
}

/**
 * @brief `raw` reduced to `match_size` rays: the rays that hit nothing set
 * to zero, filled by `FSM::DatasetUtils::interpolateRanges` and resampled
 * by `FSM::Utils::subsampleScan` with `ray_search`.
 */
std::vector<double> reducedScan(const std::vector<double>& raw,
  const std::size_t match_size, const FSM::RaySearch ray_search)
{
  std::vector<double> zeroed = raw;
  std::replace_if(zeroed.begin(), zeroed.end(),
    [](const double range_m) { return !hitSomething(range_m); }, 0.0);
  return FSM::Utils::subsampleScan(
    FSM::DatasetUtils::interpolateRanges(zeroed), match_size, ray_search);
}

/**
 * @brief One entry a ray of `raw` reduced to `match_size` rays, nonzero
 * where the raw ray the reduced ray is cast along, or either raw ray it is
 * cast between, hit nothing.
 */
std::vector<char> reducedMisses(const std::vector<double>& raw,
  const std::size_t match_size)
{
  std::vector<char> misses(match_size);
  for (std::size_t j = 0; j < match_size; j++)
  {
    const std::size_t along = j * raw.size() / match_size;
    const std::size_t next = j * raw.size() % match_size == 0U
      ? along : (along + 1U) % raw.size();
    misses[j] = !hitSomething(raw[along]) || !hitSomething(raw[next]);
  }
  return misses;
}

/**
 * @brief Whether `point` meets a ring made over a whole turn from minus pi
 * between two neighbouring points that `ring_misses` does not mark.
 */
bool meetsTheRingBetweenHits(const std::pair<double, double>& point,
  const std::vector<char>& ring_misses)
{
  const std::size_t points = ring_misses.size();
  const double turned =
    std::atan2(point.second, point.first) - kFirstRayAtMinusPi_rad;
  const std::size_t first = static_cast<std::size_t>(std::floor(
    turned * static_cast<double>(points) / kFullTurn_rad)) % points;
  return !ring_misses[first] && !ring_misses[(first + 1U) % points];
}

/**
 * @brief The entries of `values` that `kept` marks, in their order.
 */
std::vector<double> keptOf(const std::vector<double>& values,
  const std::vector<char>& kept)
{
  std::vector<double> chosen;
  for (std::size_t i = 0; i < values.size(); i++)
    if (kept[i])
      chosen.push_back(values[i]);
  return chosen;
}

/**
 * @brief One entry a ray, nonzero where `scan_misses` does not mark the ray
 * and its cast from `pose` by `FSM::X::find` with `ray_search` meets `ring`
 * between two points that hit something.
 */
std::vector<char> keptRays(const std::vector<char>& scan_misses,
  const std::vector<std::pair<double, double>>& ring,
  const std::vector<char>& ring_misses, const Pose& pose,
  const FSM::RaySearch ray_search)
{
  const std::vector<std::pair<double, double>> hits = FSM::X::find(pose,
    ring, static_cast<unsigned int>(scan_misses.size()), ray_search);

  std::vector<char> kept(scan_misses.size());
  for (std::size_t i = 0; i < kept.size(); i++)
    kept[i] = !scan_misses[i] && meetsTheRingBetweenHits(hits[i], ring_misses);
  return kept;
}

/**
 * @brief The curvature at `answer` of a step from `keyframe_raw` to
 * `scan_raw`, both reduced to `match_size` rays, over the rays kept at each
 * pose, cast with `ray_search` into the ring of the reduced keyframe, the
 * floor that ring's point spacing.
 */
KnownCurvature maskedOdometryCurvature(
  const std::vector<double>& keyframe_raw,
  const std::vector<double>& scan_raw, const Pose& answer,
  const std::size_t match_size, const FSM::RaySearch ray_search)
{
  const std::vector<double> reduced_keyframe =
    reducedScan(keyframe_raw, match_size, ray_search);
  const std::vector<double> reduced_scan =
    reducedScan(scan_raw, match_size, ray_search);
  const std::vector<std::pair<double, double>> ring =
    ringOf(reduced_keyframe);
  const std::vector<char> ring_misses =
    reducedMisses(keyframe_raw, match_size);
  const std::vector<char> scan_misses = reducedMisses(scan_raw, match_size);
  const double ring_spacing_m = meanOf(reduced_keyframe) * kFullTurn_rad
    / static_cast<double>(reduced_keyframe.size());

  const auto keptAt = [&](const Pose& pose)
    {
      return keptRays(scan_misses, ring, ring_misses, pose, ray_search);
    };

  return knownCurvature(
    [&](const Pose& pose)
    {
      return keptOf(ringResiduals(reduced_scan, ring, pose, ray_search),
        keptAt(pose));
    },
    answer, keptOf(reduced_scan, keptAt(answer)), ring_spacing_m);
}

/**
 * @brief The rays of each scan of a test, and the count `size_scan`
 * reduces them to.
 */
struct RayCount
{
  std::string name;
  std::size_t raw_rays;
  std::size_t size_scan;
};

class MaskedOdometry : public ::testing::TestWithParam<RayCount>
{
};

std::string rayCountName(const ::testing::TestParamInfo<RayCount>& info)
{
  return info.param.name;
}

}

/**
 * @brief In a straight corridor along x the variance along it exceeds the
 * variance across it, read from the diagonal because the corridor is
 * aligned with the map's axes (spec R1).
 */
TEST(MatchCovariance, ACorridorIsLessCertainAlongItThanAcrossIt)
{
  const std::optional<CorrectionResult> corrected =
    correctAtTruth(closedCorridor(), defaultParameters());
  ASSERT_TRUE(corrected.has_value());

  const double along_m2 = corrected->covariance->covariance(0, 0);
  const double across_m2 = corrected->covariance->covariance(1, 1);

  EXPECT_GT(along_m2, across_m2) << corrected->covariance->covariance;
}

/**
 * @brief A corridor whose ends lie beyond the sensor's range gives the
 * direction along it the variance of a uniform spread over the largest
 * uncertainty, `max_uncertainty_xy` squared over 3, computed from the
 * parameters (spec R14).
 */
TEST(MatchCovariance,
  ACorridorWithoutVisibleEndsTakesTheLargestUncertaintyAlongIt)
{
  const Scene corridor = openCorridor();
  const Parameters parameters = defaultParameters();

  const double nearest_end_m = std::min(corridor.truth.x,
    corridor.columns * kResolution_m - corridor.truth.x);
  ASSERT_GT(nearest_end_m, corridor.range_max_m + parameters.xy_bound);

  const std::optional<CorrectionResult> corrected =
    correctAtTruth(corridor, parameters);
  ASSERT_TRUE(corrected.has_value());

  const double largest_variance_m2 =
    uniformVariance(parameters.max_uncertainty_xy);

  EXPECT_NEAR(corrected->covariance->covariance(0, 0), largest_variance_m2,
    kRelativeRounding * largest_variance_m2)
    << corrected->covariance->covariance;
  EXPECT_LT(corrected->covariance->covariance(1, 1), largest_variance_m2)
    << corrected->covariance->covariance;
}

/**
 * @brief The direction along a corridor without visible ends takes a
 * uniform spread over `max_uncertainty_xy` and not over `xy_bound`, with
 * `xy_bound` moved off its default, the expected value computed from the
 * parameters (spec R14).
 */
TEST(MatchCovariance, TheCapAlongACorridorFollowsTheLargestUncertainty)
{
  Parameters parameters = defaultParameters();
  parameters.xy_bound = kRestartBoundFactor * parameters.max_uncertainty_xy;

  const std::optional<CorrectionResult> corrected =
    correctAtTruth(openCorridor(), parameters);
  ASSERT_TRUE(corrected.has_value());

  const double largest_variance_m2 =
    uniformVariance(parameters.max_uncertainty_xy);

  EXPECT_NEAR(corrected->covariance->covariance(0, 0), largest_variance_m2,
    kRelativeRounding * largest_variance_m2)
    << corrected->covariance->covariance;
}

/**
 * @brief A room with six pillars reports a smaller determinant of its
 * covariance than the same room with five of them removed, the determinant
 * being the volume that spec R9 also uses (spec R1).
 */
TEST(MatchCovariance, MoreFeaturesGiveASmallerCovariance)
{
  const std::optional<CorrectionResult> rich =
    correctAtTruth(richRoom(), defaultParameters());
  const std::optional<CorrectionResult> sparse =
    correctAtTruth(sparseRoom(), defaultParameters());

  ASSERT_TRUE(rich.has_value());
  ASSERT_TRUE(sparse.has_value());

  EXPECT_LT(rich->covariance->covariance.determinant(),
    sparse->covariance->covariance.determinant())
    << "rich:\n" << rich->covariance->covariance
    << "\nsparse:\n" << sparse->covariance->covariance;
}

/**
 * @brief The covariance of every correction is symmetric, has no negative
 * eigenvalue and is not the all zeros published before this work.
 */
TEST_P(MapCovariance, IsSymmetricAndPositiveSemidefinite)
{
  const std::optional<CorrectionResult> corrected =
    correctAtTruth(GetParam(), defaultParameters());
  ASSERT_TRUE(corrected.has_value());

  expectACovariance(corrected->covariance->covariance);
}

INSTANTIATE_TEST_SUITE_P(Scenes, MapCovariance,
  ::testing::Values(sparseRoom(), richRoom(), closedCorridor(),
    openCorridor()),
  sceneName);

/**
 * @brief Both scale settings default to the values fitted on a real robot.
 */
TEST(MatchCovariance, BothScalesDefaultToTheFittedValues)
{
  const Parameters parameters;

  EXPECT_EQ(parameters.map_covariance_scale, kFittedMapScale);
  EXPECT_EQ(parameters.odometry_covariance_scale, kFittedOdometryScale);
}

/**
 * @brief Doubling the map scale doubles the covariance of a correction and
 * leaves its pose as it was, the expected values being those of the same
 * correction at scale 1 (spec R8, R13).
 */
TEST(MatchCovariance, TheMapScaleScalesTheCovarianceAndNotThePose)
{
  Parameters doubled = defaultParameters();
  doubled.map_covariance_scale = kDoubledScale;

  const std::optional<CorrectionResult> once =
    correctAtTruth(sparseRoom(), defaultParameters());
  const std::optional<CorrectionResult> twice =
    correctAtTruth(sparseRoom(), doubled);

  ASSERT_TRUE(once.has_value());
  ASSERT_TRUE(twice.has_value());

  EXPECT_EQ(twice->corrected.x, once->corrected.x);
  EXPECT_EQ(twice->corrected.y, once->corrected.y);
  EXPECT_EQ(twice->corrected.t, once->corrected.t);

  expectSameMatrix(twice->covariance->covariance,
    kDoubledScale * once->covariance->covariance);
}

/**
 * @brief A correction carries a covariance only when asked for one, and the
 * request leaves its pose the same to the last bit, the expected pose being
 * that of the same correction made without the request.
 */
TEST(MatchCovariance, ACorrectionCarriesACovarianceOnlyWhenAsked)
{
  Parameters unasked = defaultParameters();
  unasked.estimate_map_covariance = false;

  const std::optional<CorrectionResult> without =
    correctAtTruth(sparseRoom(), unasked);
  const std::optional<CorrectionResult> with =
    correctAtTruth(sparseRoom(), defaultParameters());

  ASSERT_TRUE(without.has_value());
  ASSERT_TRUE(with.has_value());

  EXPECT_FALSE(without->covariance.has_value());
  EXPECT_TRUE(with->covariance.has_value());

  EXPECT_EQ(with->corrected.x, without->corrected.x);
  EXPECT_EQ(with->corrected.y, without->corrected.y);
  EXPECT_EQ(with->corrected.t, without->corrected.t);
}

/**
 * @brief Doubling the odometry scale doubles the covariance of a step and
 * leaves the pose as it was, the expected values being those of the same
 * step at scale 1 (spec R8, R13).
 */
TEST(MatchCovariance, TheOdometryScaleScalesTheCovarianceAndNotThePose)
{
  const auto scans = readScans("pure_translation_scans.csv");

  Parameters doubled = defaultParameters();
  doubled.odometry_covariance_scale = kDoubledScale;

  Matcher once(defaultParameters());
  Matcher twice(doubled);

  static_cast<void>(once.process(scans.at(0)));
  static_cast<void>(twice.process(scans.at(0)));

  const std::expected<MatchResult, MatchError> once_result =
    once.process(scans.at(1));
  const std::expected<MatchResult, MatchError> twice_result =
    twice.process(scans.at(1));

  ASSERT_TRUE(once_result.has_value());
  ASSERT_TRUE(twice_result.has_value());

  EXPECT_EQ(twice_result->accumulated.x, once_result->accumulated.x);
  EXPECT_EQ(twice_result->accumulated.y, once_result->accumulated.y);
  EXPECT_EQ(twice_result->accumulated.t, once_result->accumulated.t);

  expectSameMatrix(twice_result->increment_covariance,
    kDoubledScale * once_result->increment_covariance);
}

/**
 * @brief Every odometry step and accumulated pose carries a covariance that
 * is symmetric, has no negative eigenvalue and is not all zeros.
 */
TEST(MatchCovariance, OdometryCovariancesArePositiveSemidefinite)
{
  const auto scans = readScans("pure_translation_scans.csv");

  Matcher matcher(defaultParameters());
  static_cast<void>(matcher.process(scans.front()));

  for (std::size_t s = 1; s < scans.size(); s++)
  {
    SCOPED_TRACE(s);
    const std::expected<MatchResult, MatchError> result =
      matcher.process(scans[s]);
    ASSERT_TRUE(result.has_value());

    expectACovariance(result->increment_covariance);
    expectACovariance(result->accumulated_covariance);
  }
}

/**
 * @brief With keyframes on and a nonzero initial covariance, no keyframe's
 * determinant falls against the keyframe before it and no scan's covariance
 * less its keyframe's carried forward has a negative eigenvalue, with the
 * keyframes worked out from the fixture's spacing (spec R9).
 */
TEST(MatchCovariance, KeyframeCovariancesDoNotShrink)
{
  const auto scans = readScans("pure_translation_scans.csv");
  const auto truth = readTruth("pure_translation_truth.csv");
  ASSERT_EQ(scans.size(), truth.size());

  const double step_m =
    std::hypot(truth.at(1).x - truth.at(0).x, truth.at(1).y - truth.at(0).y);
  const std::size_t scans_per_keyframe =
    static_cast<std::size_t>(std::ceil(kKeyframeDistanceInSteps));

  Parameters parameters = defaultParameters();
  parameters.keyframe_distance = kKeyframeDistanceInSteps * step_m;
  parameters.keyframe_angle = kKeyframeAngleNeverReached_rad;

  Matcher matcher(parameters);
  matcher.setInitialPose(kInitialPose, initialCovariance());
  static_cast<void>(matcher.process(scans.front()));

  Pose keyframe = kInitialPose;
  Eigen::Matrix3d keyframe_covariance = initialCovariance();
  std::size_t keyframes_seen = 0U;

  for (std::size_t s = 1; s < scans.size(); s++)
  {
    SCOPED_TRACE(s);
    const std::expected<MatchResult, MatchError> result =
      matcher.process(scans[s]);
    ASSERT_TRUE(result.has_value());

    const Eigen::Matrix3d& published = result->accumulated_covariance;
    const Eigen::Matrix3d growth = published -
      carriedForward(keyframe_covariance, keyframe, result->accumulated);

    EXPECT_GE(smallestEigenvalue(growth),
      -kRelativeRounding * published.norm()) << growth;

    if (s % scans_per_keyframe == 0U)
    {
      EXPECT_GE(published.determinant(),
        (1.0 - kRelativeRounding) * keyframe_covariance.determinant());

      keyframe = result->accumulated;
      keyframe_covariance = published;
      keyframes_seen++;
    }
  }

  EXPECT_EQ(keyframes_seen, (scans.size() - 1U) / scans_per_keyframe);
}

/**
 * @brief With keyframes off, clearing the trajectory sets the accumulated
 * covariance to zero, and the next accumulated covariance is that match's
 * own step covariance (spec R5).
 */
TEST(MatchCovariance, ClearingTheTrajectoryZeroesTheAccumulatedCovariance)
{
  const auto scans = readScans("pure_translation_scans.csv");

  Matcher matcher(defaultParameters());
  matcher.setInitialPose(kInitialPose, initialCovariance());

  for (std::size_t s = 0; s < kScansBeforeClear; s++)
    static_cast<void>(matcher.process(scans.at(s)));

  ASSERT_GT(matcher.accumulatedCovariance().trace(), 0.0);

  matcher.clearTrajectory();

  EXPECT_TRUE(matcher.accumulatedCovariance().isZero(0.0))
    << matcher.accumulatedCovariance();

  const std::expected<MatchResult, MatchError> next =
    matcher.process(scans.at(kScansBeforeClear));
  ASSERT_TRUE(next.has_value());

  expectSameMatrix(next->accumulated_covariance, next->increment_covariance);
}

/**
 * @brief An odometry match that spends its recovery budget carries the
 * variance of a uniform spread over the largest uncertainty in every
 * direction, `max_uncertainty_xy` squared over 3 twice and
 * `max_uncertainty_t` squared over 3, computed from the parameters (spec
 * R16).
 */
TEST(MatchCovariance,
  AMatchThatSpendsItsRecoveryBudgetTakesTheLargestUncertainty)
{
  Parameters parameters = defaultParameters();
  parameters.max_recoveries = 0U;

  const std::expected<MatchResult, MatchError> result =
    openedNicheMatch(parameters);
  ASSERT_TRUE(result.has_value());
  ASSERT_EQ(result->num_recoveries, parameters.max_recoveries + 1U);
  ASSERT_GT(std::hypot(result->accumulated.x, result->accumulated.y),
    kNicheRange_m);

  const Eigen::Matrix3d cap = largestUncertainty(parameters);

  expectSameMatrix(result->increment_covariance, cap);
  expectSameMatrix(result->accumulated_covariance, cap);
}

/**
 * @brief A match that spends its recovery budget takes the spread over the
 * largest uncertainty and not over the restart bounds, with the largest
 * uncertainty moved off its default, the expected values computed from the
 * parameters (spec R16).
 */
TEST(MatchCovariance, ASpentBudgetFollowsTheLargestUncertainty)
{
  Parameters parameters = defaultParameters();
  parameters.max_recoveries = 0U;
  parameters.max_uncertainty_xy =
    kLargestUncertaintyFactor * parameters.xy_bound;
  parameters.max_uncertainty_t =
    kLargestUncertaintyFactor * parameters.t_bound;

  const std::expected<MatchResult, MatchError> result =
    openedNicheMatch(parameters);
  ASSERT_TRUE(result.has_value());
  ASSERT_EQ(result->num_recoveries, parameters.max_recoveries + 1U);

  const Eigen::Matrix3d cap = largestUncertainty(parameters);

  expectSameMatrix(result->increment_covariance, cap);
  expectSameMatrix(result->accumulated_covariance, cap);
}

/**
 * @brief The composed and the inverse covariances equal first order
 * propagation through Jacobians taken by central differences of
 * `FSM::Utils::computeTransform`.
 */
TEST(MatchCovariance, CompositionAndInverseMatchFiniteDifferences)
{
  const Eigen::Matrix3d base_covariance =
    correlatedCovariance(kBaseDeviations, kBaseCorrelation);
  const Eigen::Matrix3d relative_covariance =
    correlatedCovariance(kRelativeDeviations, kRelativeCorrelation);

  const Eigen::Matrix3d of_base = finiteDifferenceJacobian(
    [](const Pose& base) { return composed(base, kRelativePose); },
    kBasePose);
  const Eigen::Matrix3d of_relative = finiteDifferenceJacobian(
    [](const Pose& relative) { return composed(kBasePose, relative); },
    kRelativePose);
  const Eigen::Matrix3d of_inverse =
    finiteDifferenceJacobian(inverted, kBasePose);

  expectSameMatrix(
    fsm_localisation::composedCovariance(kBasePose, base_covariance,
      kRelativePose, relative_covariance),
    propagated(of_base, base_covariance)
    + propagated(of_relative, relative_covariance),
    kFiniteDifferenceTolerance);

  expectSameMatrix(
    fsm_localisation::inverseCovariance(kBasePose, base_covariance),
    propagated(of_inverse, base_covariance),
    kFiniteDifferenceTolerance);
}

/**
 * @brief A step `m_j^-1 * m_i` matched against an older keyframe carries
 * `G_i C_i G_i^T + G_j C_j G_j^T`, with `G_i` and `G_j` by central
 * differences and each match's covariance turned back from its accumulated
 * covariance over a keyframe of zero covariance.
 */
TEST(MatchCovariance, AStepFromAnOlderKeyframeSumsBothMatches)
{
  const auto scans = readScans("pure_translation_scans.csv");
  const auto truth = readTruth("pure_translation_truth.csv");

  const double step_m =
    std::hypot(truth.at(1).x - truth.at(0).x, truth.at(1).y - truth.at(0).y);

  Parameters parameters = defaultParameters();
  parameters.keyframe_distance = kKeyframeDistanceInSteps * step_m;
  parameters.keyframe_angle = kKeyframeAngleNeverReached_rad;

  Matcher matcher(parameters);
  matcher.setInitialPose(kInitialPose);
  static_cast<void>(matcher.process(scans.at(0)));

  const std::expected<MatchResult, MatchError> last =
    matcher.process(scans.at(1));
  const std::expected<MatchResult, MatchError> current =
    matcher.process(scans.at(2));
  ASSERT_TRUE(last.has_value());
  ASSERT_TRUE(current.has_value());

  const Pose keyframe = kInitialPose;
  const Pose last_match = composed(inverted(keyframe), last->accumulated);
  const Pose current_match = composed(inverted(keyframe), current->accumulated);

  ASSERT_LT(std::hypot(last_match.x, last_match.y),
    parameters.keyframe_distance);

  const Eigen::Matrix3d last_covariance = matchCovarianceOver(keyframe,
    last_match, last->accumulated_covariance);
  const Eigen::Matrix3d current_covariance = matchCovarianceOver(keyframe,
    current_match, current->accumulated_covariance);

  const Eigen::Matrix3d of_current = finiteDifferenceJacobian(
    [&last_match](const Pose& match)
    {
      return composed(inverted(last_match), match);
    },
    current_match);
  const Eigen::Matrix3d of_last = finiteDifferenceJacobian(
    [&current_match](const Pose& match)
    {
      return composed(inverted(match), current_match);
    },
    last_match);

  expectSameMatrix(current->increment_covariance,
    propagated(of_current, current_covariance)
    + propagated(of_last, last_covariance),
    kFiniteDifferenceTolerance);
}

/**
 * @brief All nine entries of an uncapped correction's covariance, started
 * a few centimetres from the truth, equal `(h / n_h) H^-1`, with the 13
 * errors, the steps, the count and the inverse worked out from the map's
 * public casts and resolution at the correction's answer.
 */
TEST_P(UncappedCorrection, IsTheScaledInverseCurvatureAtTheAnswer)
{
  const Disturbance disturbance = GetParam();
  const Scene scene = richRoom();
  const Parameters parameters = defaultParameters();

  const std::shared_ptr<const OccupancyGridMap> map = mapOf(scene);
  ASSERT_NE(map, nullptr);
  std::vector<double> scan =
    map->ranges(scene.truth, kNumRays, scene.range_max_m);
  disturbance.disturb(scan);

  const std::expected<CorrectionResult, CorrectionError> corrected =
    Corrector(parameters, map).correct(scan, kNearbyStart, scene.range_max_m,
      kFullTurn_rad, kFirstRayAtMinusPi_rad);
  ASSERT_TRUE(corrected.has_value());
  ASSERT_EQ(corrected->num_recoveries, 0U);
  const Pose answer = corrected->corrected;

  ASSERT_GT(std::hypot(answer.x - kNearbyStart.x, answer.y - kNearbyStart.y),
    map->resolution()) << "the answer lies within a cell of the start";

  const auto residualsAt = [&](const Pose& pose)
    {
      return absoluteResiduals(scan, *map, pose, scene.range_max_m);
    };
  const double step_floor_xy = kStepFloorCells * map->resolution();
  const KnownCurvature known =
    knownCurvature(residualsAt, answer, scan, step_floor_xy);

  ASSERT_EQ(medianOf(residualsAt(answer)) > step_floor_xy,
    disturbance.median_decides) << "median " << medianOf(residualsAt(answer));

  const Eigen::Matrix3d expected =
    scaledInverse(known, parameters.map_covariance_scale);
  ASSERT_TRUE(reachesNoCap(expected, known, parameters.max_uncertainty_xy,
    parameters.max_uncertainty_t)) << "a direction may reach the cap:\n"
    << expected;

  const Eigen::Matrix3d& actual = corrected->covariance->covariance;
  RecordProperty("largest_relative_difference",
    scientific(largestRelativeDifference(actual, expected)));

  expectSameMatrix(actual, expected, kKnownValueTolerance);
}

INSTANTIATE_TEST_SUITE_P(Disturbances, UncappedCorrection,
  ::testing::Values(occluding(), misplacingMost()), disturbanceName);

/**
 * @brief A correction whose factor lifts every direction past the cap
 * keeps each eigenvector's variance at most a uniform spread over the
 * largest uncertainty along it, with `max_uncertainty_t` for the heading,
 * the expected values from `cappedCovariance` on the curvature worked out
 * as in the uncapped case.
 */
TEST(MatchCovariance, AHeadingBeyondTheLargestUncertaintyTakesTheHeadingCap)
{
  Parameters parameters = defaultParameters();
  parameters.map_covariance_scale = kHeadingCappingScale;

  expectTheHeadingCap(parameters);
}

/**
 * @brief The capped correction follows the largest uncertainty and not the
 * restart bounds, with both restart bounds moved off their defaults, the
 * expected values from `cappedCovariance` as in the case at the defaults
 * (spec R14).
 */
TEST(MatchCovariance, TheHeadingCapFollowsTheLargestUncertainty)
{
  Parameters parameters = defaultParameters();
  parameters.map_covariance_scale = kHeadingCappingScale;
  parameters.xy_bound = kRestartBoundFactor * parameters.max_uncertainty_xy;
  parameters.t_bound = kRestartBoundFactor * parameters.max_uncertainty_t;

  expectTheHeadingCap(parameters);
}

/**
 * @brief All nine entries of the first odometry step's covariance equal
 * `(h / n_h) H^-1`, with the 13 errors cast by `FSM::X::find` into the ring
 * of the first scan, the floor that ring's point spacing, and the steps,
 * the count and the inverse worked out in the test.
 */
TEST(MatchCovariance, AnOdometryStepIsTheScaledInverseCurvatureAtTheAnswer)
{
  const auto scans = readScans("pure_translation_scans.csv");
  const std::vector<double>& keyframe_scan = scans.at(0);
  const std::vector<double>& scan = scans.at(1);
  const Parameters parameters = defaultParameters();

  Matcher matcher(parameters);
  static_cast<void>(matcher.process(keyframe_scan));
  const std::expected<MatchResult, MatchError> result = matcher.process(scan);
  ASSERT_TRUE(result.has_value());
  ASSERT_EQ(result->num_recoveries, 0U);
  const Pose answer = result->increment;

  const KnownCurvature known =
    odometryCurvature(keyframe_scan, scan, answer);

  ASSERT_GT(std::hypot(answer.x, answer.y), kHalfStep * known.steps(0))
    << "the answer lies within half a step of the keyframe";

  const Eigen::Matrix3d expected =
    scaledInverse(known, parameters.odometry_covariance_scale);
  ASSERT_TRUE(reachesNoCap(expected, known, parameters.max_uncertainty_xy,
    parameters.max_uncertainty_t)) << "a direction may reach the cap:\n"
    << expected;

  const Eigen::Matrix3d& actual = result->increment_covariance;
  RecordProperty("largest_relative_difference",
    scientific(largestRelativeDifference(actual, expected)));

  expectSameMatrix(actual, expected, kKnownValueTolerance);
}

/**
 * @brief A capped odometry step follows the largest uncertainty and not the
 * restart bounds, with both restart bounds moved off their defaults, the
 * expected values from `cappedCovariance` on the curvature worked out as in
 * the uncapped step (spec R14).
 */
TEST(MatchCovariance, TheOdometryCapFollowsTheLargestUncertainty)
{
  const auto scans = readScans("pure_translation_scans.csv");
  const std::vector<double>& keyframe_scan = scans.at(0);
  const std::vector<double>& scan = scans.at(1);
  Parameters parameters = defaultParameters();
  parameters.odometry_covariance_scale = kHeadingCappingScale;
  parameters.xy_bound = kRestartBoundFactor * parameters.max_uncertainty_xy;
  parameters.t_bound = kRestartBoundFactor * parameters.max_uncertainty_t;

  Matcher matcher(parameters);
  static_cast<void>(matcher.process(keyframe_scan));
  const std::expected<MatchResult, MatchError> result = matcher.process(scan);
  ASSERT_TRUE(result.has_value());
  ASSERT_EQ(result->num_recoveries, 0U);
  const Pose answer = result->increment;

  const KnownCurvature known =
    odometryCurvature(keyframe_scan, scan, answer);

  ASSERT_GT(std::hypot(answer.x, answer.y), kHalfStep * known.steps(0))
    << "the answer lies within half a step of the keyframe";

  const Eigen::Matrix3d uncapped =
    scaledInverse(known, parameters.odometry_covariance_scale);
  const Eigen::Matrix3d expected = cappedCovariance(known,
    parameters.odometry_covariance_scale, parameters.max_uncertainty_xy,
    parameters.max_uncertainty_t);
  ASSERT_GT(largestRelativeDifference(uncapped, expected), kRelativeRounding)
    << "no direction reaches the cap:\n" << uncapped;

  const Eigen::Matrix3d& actual = result->increment_covariance;
  RecordProperty("largest_relative_difference",
    scientific(largestRelativeDifference(actual, expected)));

  expectSameMatrix(actual, expected, kKnownValueTolerance);
}

/**
 * @brief With keyframes on, a clear or an initial pose after a scan that did
 * not become the keyframe gives the next scan the keyframe's covariance
 * composed with the match covariance, `J_K S_K J_K^T + J_m C J_m^T`, from
 * Jacobians by central differences of `FSM::Utils::computeTransform` and match
 * covariances turned back from a twin matcher that was not placed anew.
 */
TEST_P(KeyframePlacement, TheNextScanCarriesTheKeyframeWhereItLies)
{
  const Placement placement = GetParam();
  const auto scans = readScans("pure_translation_scans.csv");
  const auto truth = readTruth("pure_translation_truth.csv");

  const double step_m =
    std::hypot(truth.at(1).x - truth.at(0).x, truth.at(1).y - truth.at(0).y);

  Parameters parameters = defaultParameters();
  parameters.keyframe_distance = kKeyframeDistanceInSteps * step_m;
  parameters.keyframe_angle = kKeyframeAngleNeverReached_rad;

  Matcher twin(parameters);
  Matcher placed(parameters);
  twin.setInitialPose(kInitialPose);
  placed.setInitialPose(kInitialPose);

  static_cast<void>(twin.process(scans.at(0)));
  static_cast<void>(placed.process(scans.at(0)));

  const std::expected<MatchResult, MatchError> twin_last =
    twin.process(scans.at(1));
  ASSERT_TRUE(twin_last.has_value());
  ASSERT_TRUE(placed.process(scans.at(1)).has_value());

  if (placement.clears)
    placed.clearTrajectory();
  else
    placed.setInitialPose(placement.pose, placement.covariance);

  const std::expected<MatchResult, MatchError> twin_current =
    twin.process(scans.at(2));
  const std::expected<MatchResult, MatchError> placed_current =
    placed.process(scans.at(2));
  ASSERT_TRUE(twin_current.has_value());
  ASSERT_TRUE(placed_current.has_value());

  const Pose keyframe = kInitialPose;
  const Pose last_match = composed(inverted(keyframe), twin_last->accumulated);
  const Pose current_match =
    composed(inverted(keyframe), twin_current->accumulated);

  ASSERT_LT(std::hypot(last_match.x, last_match.y),
    parameters.keyframe_distance);

  const Eigen::Matrix3d last_covariance = matchCovarianceOver(keyframe,
    last_match, twin_last->accumulated_covariance);
  const Eigen::Matrix3d current_covariance = matchCovarianceOver(keyframe,
    current_match, twin_current->accumulated_covariance);

  const Pose keyframe_from_last = inverted(last_match);
  const Pose placed_keyframe = composed(placement.pose, keyframe_from_last);

  const Eigen::Matrix3d keyframe_from_last_covariance = propagated(
    finiteDifferenceJacobian(inverted, last_match), last_covariance);

  const Eigen::Matrix3d placed_keyframe_covariance =
    propagated(finiteDifferenceJacobian(
      [&keyframe_from_last](const Pose& base)
      {
        return composed(base, keyframe_from_last);
      },
      placement.pose), placement.covariance)
    + propagated(finiteDifferenceJacobian(
      [&placement](const Pose& relative)
      {
        return composed(placement.pose, relative);
      },
      keyframe_from_last), keyframe_from_last_covariance);

  const Pose placed_match =
    composed(inverted(placed_keyframe), placed_current->accumulated);
  EXPECT_NEAR(placed_match.x, current_match.x, kRelativeRounding);
  EXPECT_NEAR(placed_match.y, current_match.y, kRelativeRounding);
  EXPECT_NEAR(placed_match.t, current_match.t, kRelativeRounding);

  const Eigen::Matrix3d expected_accumulated =
    propagated(finiteDifferenceJacobian(
      [&current_match](const Pose& base)
      {
        return composed(base, current_match);
      },
      placed_keyframe), placed_keyframe_covariance)
    + propagated(finiteDifferenceJacobian(
      [&placed_keyframe](const Pose& relative)
      {
        return composed(placed_keyframe, relative);
      },
      current_match), current_covariance);

  const Eigen::Matrix3d expected_increment =
    propagated(finiteDifferenceJacobian(
      [&last_match](const Pose& match)
      {
        return composed(inverted(last_match), match);
      },
      current_match), current_covariance)
    + propagated(finiteDifferenceJacobian(
      [&current_match](const Pose& match)
      {
        return composed(inverted(match), current_match);
      },
      last_match), last_covariance);

  RecordProperty("accumulated_largest_relative_difference",
    scientific(largestRelativeDifference(
      placed_current->accumulated_covariance, expected_accumulated)));
  RecordProperty("increment_largest_relative_difference",
    scientific(largestRelativeDifference(
      placed_current->increment_covariance, expected_increment)));

  expectSameMatrix(placed_current->accumulated_covariance,
    expected_accumulated, kFiniteDifferenceTolerance);
  expectSameMatrix(placed_current->increment_covariance,
    expected_increment, kFiniteDifferenceTolerance);
}

INSTANTIATE_TEST_SUITE_P(Placements, KeyframePlacement,
  ::testing::Values(clearing(), placingAnInitialPose()), placementName);

/**
 * @brief A match that converges after its last allowed recovery, so that its
 * count exceeds the budget that it did not spend, carries the covariance of
 * the same match given spare recoveries and not the spread over the largest
 * uncertainty, computed from the parameters (spec R16).
 */
TEST(MatchCovariance, AMatchThatConvergesOnItsLastRecoveryKeepsItsCurvature)
{
  const std::vector<double> niche(kNicheRays, kNicheRange_m);
  std::vector<double> opened(kNicheRays,
    kNicheRange_m + kConvergingNicheGap_m);
  std::fill(opened.begin() + kNicheRays / 2, opened.end(), kOpenRange_m);

  Parameters parameters = defaultParameters();
  parameters.max_recoveries = 0U;
  Parameters spare = parameters;
  spare.max_recoveries = parameters.max_recoveries + kSpareRecoveries;

  Matcher matcher(parameters);
  Matcher twin(spare);
  static_cast<void>(matcher.process(niche));
  static_cast<void>(twin.process(niche));

  const std::expected<MatchResult, MatchError> result =
    matcher.process(opened);
  const std::expected<MatchResult, MatchError> twin_result =
    twin.process(opened);
  ASSERT_TRUE(result.has_value());
  ASSERT_TRUE(twin_result.has_value());

  ASSERT_EQ(result->num_recoveries, parameters.max_recoveries + 1U);
  ASSERT_EQ(twin_result->num_recoveries, result->num_recoveries);
  ASSERT_EQ(twin_result->accumulated.x, result->accumulated.x);
  ASSERT_EQ(twin_result->accumulated.y, result->accumulated.y);
  ASSERT_EQ(twin_result->accumulated.t, result->accumulated.t);

  expectSameMatrix(result->increment_covariance,
    twin_result->increment_covariance);
  expectSameMatrix(result->accumulated_covariance,
    twin_result->accumulated_covariance);

  const double from_largest_uncertainty = largestRelativeDifference(
    result->increment_covariance, largestUncertainty(parameters));
  RecordProperty("largest_uncertainty_largest_relative_difference",
    scientific(from_largest_uncertainty));
  EXPECT_GT(from_largest_uncertainty, kRelativeRounding)
    << result->increment_covariance;
}

/**
 * @brief In an odometry corridor whose ends lie beyond the sensor's reach,
 * the rays that hit nothing leave the curvature, so the variance along the
 * corridor is `max_uncertainty_xy` squared over 3 and the variance across
 * it stays below that, computed from the parameters.
 */
TEST_P(OpenOdometryCorridor, TakesTheLargestUncertaintyAlongIt)
{
  const std::vector<double> corridor = odometryCorridor(GetParam().range_m);
  ASSERT_FALSE(std::all_of(corridor.begin(), corridor.end(), hitSomething))
    << "every ray of the corridor hit something";

  const Parameters parameters = defaultParameters();
  Matcher matcher(parameters);
  static_cast<void>(matcher.process(corridor));
  const std::expected<MatchResult, MatchError> result =
    matcher.process(corridor);
  ASSERT_TRUE(result.has_value());

  const Eigen::Matrix3d& covariance = result->increment_covariance;
  const double largest_variance_m2 =
    uniformVariance(parameters.max_uncertainty_xy);

  EXPECT_NEAR(covariance(0, 0), largest_variance_m2,
    kRelativeRounding * largest_variance_m2) << covariance;
  EXPECT_TRUE(std::isfinite(covariance(1, 1))) << covariance;
  EXPECT_LT(covariance(1, 1), largest_variance_m2) << covariance;
}

/**
 * @brief Leaving the rays that hit nothing out of the curvature moves no
 * pose: the corridor with its open rays gives the poses of the same
 * corridor given the ranges `FSM::DatasetUtils::interpolateRanges` fills
 * them with.
 */
TEST_P(OpenOdometryCorridor, MovesNoPose)
{
  const std::vector<double> corridor = odometryCorridor(GetParam().range_m);
  std::vector<double> zeroed = corridor;
  std::replace_if(zeroed.begin(), zeroed.end(),
    [](const double range_m) { return !hitSomething(range_m); }, 0.0);
  const std::vector<double> filled =
    FSM::DatasetUtils::interpolateRanges(zeroed);
  ASSERT_TRUE(std::all_of(filled.begin(), filled.end(), hitSomething));

  const Parameters parameters = defaultParameters();
  Matcher masked(parameters);
  Matcher unmasked(parameters);
  static_cast<void>(masked.process(corridor));
  static_cast<void>(unmasked.process(filled));

  const std::expected<MatchResult, MatchError> masked_result =
    masked.process(corridor);
  const std::expected<MatchResult, MatchError> unmasked_result =
    unmasked.process(filled);
  ASSERT_TRUE(masked_result.has_value());
  ASSERT_TRUE(unmasked_result.has_value());

  EXPECT_EQ(masked_result->increment.x, unmasked_result->increment.x);
  EXPECT_EQ(masked_result->increment.y, unmasked_result->increment.y);
  EXPECT_EQ(masked_result->increment.t, unmasked_result->increment.t);
  EXPECT_EQ(masked_result->accumulated.x, unmasked_result->accumulated.x);
  EXPECT_EQ(masked_result->accumulated.y, unmasked_result->accumulated.y);
  EXPECT_EQ(masked_result->accumulated.t, unmasked_result->accumulated.t);
}

INSTANTIATE_TEST_SUITE_P(OpenRays, OpenOdometryCorridor,
  ::testing::Values(
    OpenRay{"infinity", std::numeric_limits<double>::infinity()},
    OpenRay{"nan", std::numeric_limits<double>::quiet_NaN()},
    OpenRay{"zero", 0.0}),
  openRayName);

/**
 * @brief A step whose rays all hit something carries, bit for bit, the
 * covariance that `estimateCurvatureCovariance` gives with no ray left out,
 * on the scans reduced by `FSM::Utils::subsampleScan` and the ring that
 * `FSM::Utils::scan2points` makes of the reduced keyframe.
 */
TEST(MatchCovariance, AStepWhoseRaysAllHitSomethingKeepsItsCovariance)
{
  const auto scans = readScans("pure_translation_scans.csv");
  const std::vector<double>& keyframe_scan = scans.at(0);
  const std::vector<double>& scan = scans.at(1);
  ASSERT_TRUE(std::all_of(keyframe_scan.begin(), keyframe_scan.end(),
    hitSomething));
  ASSERT_TRUE(std::all_of(scan.begin(), scan.end(), hitSomething));

  const Parameters parameters = defaultParameters();
  Matcher matcher(parameters);
  static_cast<void>(matcher.process(keyframe_scan));
  const std::expected<MatchResult, MatchError> result = matcher.process(scan);
  ASSERT_TRUE(result.has_value());

  const std::vector<double> reduced_keyframe = FSM::Utils::subsampleScan(
    keyframe_scan, keyframe_scan.size(), FSM::RaySearch::angular);
  const std::vector<double> reduced_scan = FSM::Utils::subsampleScan(scan,
    scan.size(), FSM::RaySearch::angular);
  const std::vector<std::pair<double, double>> ring =
    FSM::Utils::scan2points(reduced_keyframe, Pose{});
  const double ring_spacing_m = meanOf(reduced_keyframe) * kFullTurn_rad
    / static_cast<double>(reduced_keyframe.size());

  const Eigen::Matrix3d unmasked =
    fsm_localisation::estimateCurvatureCovariance(reduced_scan,
      result->increment, ring, FSM::RaySearch::angular, ring_spacing_m,
      parameters.max_uncertainty_xy, parameters.max_uncertainty_t,
      parameters.odometry_covariance_scale).covariance;

  for (Eigen::Index row = 0; row < unmasked.rows(); row++)
    for (Eigen::Index column = 0; column < unmasked.cols(); column++)
      EXPECT_EQ(result->increment_covariance(row, column),
        unmasked(row, column)) << "entry (" << row << ", " << column << ")";
}

/**
 * @brief A step at a factor that lifts its least curved direction past the
 * cap equals `cappedCovariance` on the curvature worked out at its answer,
 * the factor `kCapOvershoot` times that direction's cap over its scaled
 * inverse curvature at a factor of 1.
 */
TEST(MatchCovariance, AnOdometryStepAtALargeScaleTakesTheCappedCovariance)
{
  const auto scans = readScans("pure_translation_scans.csv");
  const std::vector<double>& keyframe_scan = scans.at(0);
  const std::vector<double>& scan = scans.at(1);
  const Parameters parameters = defaultParameters();

  Matcher probe(parameters);
  static_cast<void>(probe.process(keyframe_scan));
  const std::expected<MatchResult, MatchError> probed = probe.process(scan);
  ASSERT_TRUE(probed.has_value());

  const KnownCurvature known = knownOdometryCurvature(keyframe_scan, scan,
    probed->increment, FSM::RaySearch::angular);

  const Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> solver(
    known.steps.asDiagonal() * known.curvature * known.steps.asDiagonal());
  const double least_curvature = solver.eigenvalues()(0);
  ASSERT_GT(least_curvature, 0.0) << known.curvature;
  const double half_width = 1.0 / solver.eigenvectors().col(0)
    .cwiseQuotient(largestUncertaintyInSteps(known,
      parameters.max_uncertainty_xy, parameters.max_uncertainty_t)).norm();

  Parameters large = parameters;
  large.odometry_covariance_scale = kCapOvershoot
    * uniformVariance(half_width) * least_curvature / known.scale;

  Matcher matcher(large);
  static_cast<void>(matcher.process(keyframe_scan));
  const std::expected<MatchResult, MatchError> result = matcher.process(scan);
  ASSERT_TRUE(result.has_value());
  ASSERT_EQ(result->increment.x, probed->increment.x);
  ASSERT_EQ(result->increment.y, probed->increment.y);
  ASSERT_EQ(result->increment.t, probed->increment.t);

  const Eigen::Matrix3d expected = cappedCovariance(known,
    large.odometry_covariance_scale, large.max_uncertainty_xy,
    large.max_uncertainty_t);

  const Eigen::Matrix3d& actual = result->increment_covariance;
  RecordProperty("largest_relative_difference",
    scientific(largestRelativeDifference(actual, expected)));

  expectSameMatrix(actual, expected, kKnownValueTolerance);
}

/**
 * @brief With the windowed ray search, all nine entries of the first
 * odometry step's covariance equal `cappedCovariance` on the curvature
 * worked out in the test from windowed casts by `FSM::X::find` into the
 * ring of the reduced first scan.
 */
TEST(MatchCovariance, AWindowedOdometryStepIsTheCappedCurvatureAtTheAnswer)
{
  const auto scans = readScans("pure_translation_scans.csv");
  const std::vector<double>& keyframe_scan = scans.at(0);
  const std::vector<double>& scan = scans.at(1);
  Parameters parameters = defaultParameters();
  parameters.ray_search = "windowed";

  Matcher matcher(parameters);
  static_cast<void>(matcher.process(keyframe_scan));
  const std::expected<MatchResult, MatchError> result = matcher.process(scan);
  ASSERT_TRUE(result.has_value());
  const Pose answer = result->increment;

  const KnownCurvature known = knownOdometryCurvature(keyframe_scan, scan,
    answer, FSM::RaySearch::windowed);

  ASSERT_GT(std::hypot(answer.x, answer.y), kHalfStep * known.steps(0))
    << "the answer lies within half a step of the keyframe";

  const Eigen::Matrix3d expected = cappedCovariance(known,
    parameters.odometry_covariance_scale, parameters.max_uncertainty_xy,
    parameters.max_uncertainty_t);

  const Eigen::Matrix3d& actual = result->increment_covariance;
  RecordProperty("largest_relative_difference",
    scientific(largestRelativeDifference(actual, expected)));

  expectSameMatrix(actual, expected, kKnownValueTolerance);
}

/**
 * @brief A step in which no ray is left, one ray hitting something in both
 * scans and its neighbours hitting nothing, takes the largest uncertainty
 * in every direction, computed from the parameters.
 */
TEST(MatchCovariance, AStepWithNoRayLeftTakesTheLargestUncertainty)
{
  std::vector<double> lone(kNumRays,
    std::numeric_limits<double>::infinity());
  lone[kLoneRay] = kLoneRayRange_m;

  const Parameters parameters = defaultParameters();
  Matcher matcher(parameters);
  static_cast<void>(matcher.process(lone));
  const std::expected<MatchResult, MatchError> result = matcher.process(lone);
  ASSERT_TRUE(result.has_value());

  expectSameMatrix(result->increment_covariance,
    largestUncertainty(parameters));
}

/**
 * @brief Over three scans, each step equals `cappedCovariance` on the
 * curvature over the rays kept at each of its 13 poses, worked out in the
 * test from the raw ranges and from casts by `FSM::X::find` into the ring
 * of the reduced keyframe.
 */
TEST_P(MaskedOdometry, EachStepIsTheCappedCurvatureOverTheRaysKeptAtEachPose)
{
  const RayCount count = GetParam();
  const Scene scene = richRoom();
  const std::shared_ptr<const OccupancyGridMap> map = mapOf(scene);
  ASSERT_NE(map, nullptr);

  const Pose second_pose = composed(scene.truth, kSecondScanMotion);
  const Pose third_pose = composed(second_pose, kThirdScanMotion);
  const auto rays = static_cast<unsigned int>(count.raw_rays);

  const std::vector<std::vector<double>> scans{
    map->ranges(scene.truth, rays, scene.range_max_m),
    withMisses(map->ranges(second_pose, rays, scene.range_max_m),
      kSecondOpeningFirstRay, kSecondOpeningRays),
    withMisses(map->ranges(third_pose, rays, scene.range_max_m),
      kThirdMissesFirstRay, kThirdMissesRays)};
  ASSERT_TRUE(std::all_of(scans.front().begin(), scans.front().end(),
    hitSomething));

  Parameters parameters = defaultParameters();
  parameters.size_scan = count.size_scan;
  parameters.keyframe_distance = kEveryScanAKeyframe;
  parameters.keyframe_angle = kEveryScanAKeyframe;

  Matcher matcher(parameters);
  static_cast<void>(matcher.process(scans.front()));

  for (std::size_t s = 1; s < scans.size(); s++)
  {
    SCOPED_TRACE(s);
    const std::expected<MatchResult, MatchError> result =
      matcher.process(scans[s]);
    ASSERT_TRUE(result.has_value());

    const KnownCurvature known = maskedOdometryCurvature(scans[s - 1U],
      scans[s], result->increment, count.size_scan, FSM::RaySearch::angular);
    const Eigen::Matrix3d expected = cappedCovariance(known,
      parameters.odometry_covariance_scale, parameters.max_uncertainty_xy,
      parameters.max_uncertainty_t);

    const Eigen::Matrix3d& actual = result->increment_covariance;
    RecordProperty(std::format("step_{}_largest_relative_difference", s),
      scientific(largestRelativeDifference(actual, expected)));

    expectSameMatrix(actual, expected, kKnownValueTolerance);
  }
}

INSTANTIATE_TEST_SUITE_P(RayCounts, MaskedOdometry,
  ::testing::Values(
    RayCount{"full", kNumRays, kNumRays},
    RayCount{"reduced", kRawRaysPerReducedRay * kNumRays, kNumRays}),
  rayCountName);
