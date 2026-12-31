// Copyright 2022 Alexandros Filotheou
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

#include "fsm_localisation/fsm_localisation.hpp"
#include "fsm_localisation/match_covariance.hpp"

#include <algorithm>
#include <bit>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <optional>
#include <ranges>
#include <utility>

namespace fsm_localisation
{
namespace
{
/**
 * @brief The smallest position step of the curvature of a correction, in
 * cells of the map. A cast range can be off by up to one cell, since ray
 * marching advances at least one cell a step.
 */
constexpr double kCurvatureStepCells = 2.0;

FSM::input_params asInputParams(const Parameters& parameters)
{
  FSM::input_params ip;
  ip.num_iterations = parameters.num_iterations;
  ip.xy_bound = parameters.xy_bound;
  ip.t_bound = parameters.t_bound;
  ip.max_counter = parameters.max_counter;
  ip.min_magnification_size = parameters.min_magnification_size;
  ip.max_magnification_size = parameters.max_magnification_size;
  ip.max_recoveries = parameters.max_recoveries;
  ip.rng_seed = parameters.rng_seed;
  ip.ray_search = parameters.ray_search == "windowed"
    ? FSM::RaySearch::windowed
    : FSM::RaySearch::angular;
  ip.enforce_early_gearup = parameters.enforce_early_gearup;
  ip.enforce_translation_bound = parameters.enforce_translation_bound;
  ip.recover_on_failed_sift = parameters.recover_on_failed_sift;
  return ip;
}

bool isFinite(const double value)
{
  const std::uint64_t bits = std::bit_cast<std::uint64_t>(value);

  return ((bits >> 52) & 0x7FFU) != 0x7FFU;
}

/**
 * @brief The planar pose a homogeneous transform carries.
 */
Pose poseOf(const Eigen::Matrix3d& transform)
{
  return Pose{
    transform(0, 2),
    transform(1, 2),
    std::atan2(transform(1, 0), transform(0, 0))};
}

/**
 * @brief A planar motion scaled as a constant twist: the same turning rate
 * and speed along the arc, for `ratio` times as long.
 */
Eigen::Matrix3d scaledMotion(const Eigen::Matrix3d& motion, const double ratio)
{
  const Pose pose = poseOf(motion);
  const double turned = ratio * pose.t;

  const auto arc = [](const double angle) -> std::pair<double, double>
  {
    if (std::fabs(angle) < 1e-9)
      return {1.0, 0.0};
    return {std::sin(angle) / angle, (1.0 - std::cos(angle)) / angle};
  };

  const auto [a, b] = arc(pose.t);
  const double determinant = a * a + b * b;
  const double vx = (a * pose.x + b * pose.y) / determinant;
  const double vy = (-b * pose.x + a * pose.y) / determinant;

  const auto [c, d] = arc(turned);

  return FSM::Utils::computeTransform(
    Pose{ratio * (c * vx - d * vy), ratio * (d * vx + c * vy), turned},
    Eigen::Matrix3d::Identity());
}

/**
 * @brief The mean distance between neighbouring points of the ring that
 * `FSM::Utils::scan2points` makes of `scan` over a whole turn, in metres.
 */
double ringPointSpacing(const std::span<const double> scan)
{
  return meanRange(scan) * kFullTurn_rad / static_cast<double>(scan.size());
}

std::optional<std::vector<double>> reduceScan(
  const std::span<const double> ranges,
  std::size_t& match_size,
  const FSM::RaySearch ray_search)
{
  std::vector<double> scan(ranges.begin(), ranges.end());
  std::ranges::replace_if(scan,
    [](const double range) { return !isValidRange(range); }, 0.0);

  if (std::ranges::none_of(scan, isValidRange))
    return std::nullopt;

  if (match_size == 0)
    match_size = scan.size();

  scan = FSM::DatasetUtils::interpolateRanges(scan);

  return FSM::Utils::subsampleScan(scan, match_size, ray_search);
}

/**
 * @brief Which rays of `ranges` reduced to `match_size` rays hit nothing,
 * read before `reduceScan` fills them, one entry a reduced ray.
 * @details A raw ray hit nothing where `isValidRange` refuses its range. A
 * reduced ray is cast between two neighbouring raw rays, or along one of
 * them, and hit nothing where any of those raw rays did.
 */
std::vector<char> raysThatHitNothing(const std::span<const double> ranges,
  const std::size_t match_size)
{
  const std::size_t raw = ranges.size();

  std::vector<char> hit_nothing(match_size);
  for (std::size_t j = 0; j < match_size; j++)
  {
    const std::size_t before = j * raw / match_size;
    const bool between = j * raw % match_size != 0;

    hit_nothing[j] = !isValidRange(ranges[before % raw])
      || (between && !isValidRange(ranges[(before + 1) % raw]));
  }
  return hit_nothing;
}

}

bool isValidRange(const double range)
{
  const std::uint64_t bits = std::bit_cast<std::uint64_t>(range);
  const std::uint64_t exponent = (bits >> 52) & 0x7FFU;

  if (exponent == 0x7FFU)
    return false;

  return range > 0.0;
}

void setDiagnosticSink(std::function<void(const std::string&)> sink)
{
  FSM::Diagnostics::setSink(std::move(sink));
}

std::string validate(const Parameters& parameters)
{
  if (parameters.num_iterations == 0)
    return "num_iterations must be greater than zero";

  if (!isFinite(parameters.xy_bound))
    return "xy_bound must be a finite number, got "
      + std::to_string(parameters.xy_bound);

  if (parameters.xy_bound < 0.0)
    return "xy_bound must not be negative, got "
      + std::to_string(parameters.xy_bound);

  if (!isFinite(parameters.t_bound))
    return "t_bound must be a finite number, got "
      + std::to_string(parameters.t_bound);

  if (parameters.t_bound < 0.0)
    return "t_bound must not be negative, got "
      + std::to_string(parameters.t_bound);

  if (parameters.max_counter == 0)
    return "max_counter must be greater than zero";

  if (parameters.max_magnification_size < parameters.min_magnification_size)
    return "max_magnification_size must not be smaller than "
      "min_magnification_size";

  if (!isFinite(parameters.keyframe_distance)
    || parameters.keyframe_distance < 0.0)
    return "keyframe_distance must be a finite number and not negative, got "
      + std::to_string(parameters.keyframe_distance);

  if (!isFinite(parameters.keyframe_angle) || parameters.keyframe_angle < 0.0)
    return "keyframe_angle must be a finite number and not negative, got "
      + std::to_string(parameters.keyframe_angle);

  if (!isFinite(parameters.max_speed) || parameters.max_speed < 0.0)
    return "max_speed must be a finite number and not negative, got "
      + std::to_string(parameters.max_speed);

  if (!isFinite(parameters.max_turn_rate) || parameters.max_turn_rate < 0.0)
    return "max_turn_rate must be a finite number and not negative, got "
      + std::to_string(parameters.max_turn_rate);

  if (!isFinite(parameters.map_covariance_scale)
    || !(parameters.map_covariance_scale > 0.0))
    return "map_covariance_scale must be a finite number greater than zero, "
      "got " + std::to_string(parameters.map_covariance_scale);

  if (!isFinite(parameters.odometry_covariance_scale)
    || !(parameters.odometry_covariance_scale > 0.0))
    return "odometry_covariance_scale must be a finite number greater than "
      "zero, got " + std::to_string(parameters.odometry_covariance_scale);

  if (!isFinite(parameters.max_uncertainty_xy)
    || !(parameters.max_uncertainty_xy > 0.0))
    return "max_uncertainty_xy must be a finite number greater than zero, "
      "got " + std::to_string(parameters.max_uncertainty_xy);

  if (!isFinite(parameters.max_uncertainty_t)
    || !(parameters.max_uncertainty_t > 0.0))
    return "max_uncertainty_t must be a finite number greater than zero, "
      "got " + std::to_string(parameters.max_uncertainty_t);

  if (parameters.ray_search != "angular" && parameters.ray_search != "windowed")
    return "ray_search must be \"angular\" or \"windowed\", got \""
      + parameters.ray_search + "\"";

  if (parameters.occupancy_threshold < 0 || parameters.occupancy_threshold > 100)
    return "occupancy_threshold must be between 0 and 100, got "
      + std::to_string(parameters.occupancy_threshold);

  return {};
}

Corrector::Corrector(const Parameters& parameters,
  std::shared_ptr<const FSM::GridReference> map)
: parameters_(parameters),
  map_(std::move(map))
{
}

std::expected<CorrectionResult, CorrectionError>
Corrector::correct(std::span<const double> ranges, const Pose& estimate,
  const double range_max, const double aperture,
  const double first_ray_angle) const
{
  if (!(aperture > 0.0) || aperture > 2.0 * M_PI + 1e-9)
    return std::unexpected(CorrectionError::aperture_not_a_sensor);

  if (ranges.size() < parameters_.size_scan)
    return std::unexpected(CorrectionError::scan_too_short);

  if (!map_->isFree(estimate.x, estimate.y))
    return std::unexpected(CorrectionError::estimate_not_in_free_space);

  const FSM::input_params input_parameters = asInputParams(parameters_);

  std::size_t match_size = parameters_.size_scan;

  const std::optional<std::vector<double>> scan =
    reduceScan(ranges, match_size, input_parameters.ray_search);

  if (!scan)
    return std::unexpected(CorrectionError::scan_entirely_invalid);

  const std::vector<double> first_cast = map_->ranges(estimate,
    static_cast<unsigned int>(FSM::panoramicRaysOf(match_size, aperture)),
    range_max);

  if (std::ranges::all_of(first_cast,
      [range_max](const double range) { return range >= range_max; }))
  {
    return std::unexpected(CorrectionError::first_cast_entirely_at_max_range);
  }

  const FSM::Reference reference(*map_, range_max, aperture, first_ray_angle);

  const FSM::MatchOutput match = FSM::Match::fmt(*scan, estimate, reference,
    FSM::DFTUtils::forwardPlan(match_size),
    FSM::DFTUtils::inversePlan(match_size), input_parameters);

  if (match.op.num_recoveries > parameters_.max_recoveries)
    return std::unexpected(CorrectionError::recovery_budget_exhausted);

  const std::chrono::high_resolution_clock::time_point estimate_start =
    std::chrono::high_resolution_clock::now();

  const std::optional<CurvatureCovariance> covariance =
    parameters_.estimate_map_covariance
    ? std::optional<CurvatureCovariance>(estimateCurvatureCovariance(*scan,
      match.pose, reference, input_parameters.ray_search,
      kCurvatureStepCells * map_->resolution(),
      parameters_.max_uncertainty_xy, parameters_.max_uncertainty_t,
      parameters_.map_covariance_scale))
    : std::nullopt;

  const std::chrono::duration<double> estimate_time = covariance
    ? std::chrono::high_resolution_clock::now() - estimate_start
    : std::chrono::duration<double>::zero();

  return CorrectionResult{
    match.pose,
    match.op.exec_time + estimate_time.count(),
    match.op.num_recoveries,
    covariance};
}

Matcher::Matcher(const Parameters& parameters)
: parameters_(parameters),
  match_size_(parameters.size_scan)
{
  if (match_size_ > 0)
  {
    FSM::DFTUtils::forwardPlan(match_size_);
    FSM::DFTUtils::inversePlan(match_size_);
  }
}

Pose Matcher::accumulatedPose() const
{
  return poseOf(accumulated_);
}

Eigen::Matrix3d Matcher::accumulatedCovariance() const
{
  return accumulated_covariance_;
}

bool Matcher::isPlausible(const Pose& motion, const double elapsed) const
{
  const bool too_fast = parameters_.max_speed > 0.0 &&
    std::hypot(motion.x, motion.y) > parameters_.max_speed * elapsed;
  const bool turns_too_fast = parameters_.max_turn_rate > 0.0 &&
    std::fabs(motion.t) > parameters_.max_turn_rate * elapsed;

  return !too_fast && !turns_too_fast;
}

Eigen::Matrix3d Matcher::predictedMotion(
  const std::optional<double>& elapsed) const
{
  if (!last_increment_)
    return Eigen::Matrix3d::Identity();

  if (!elapsed || !last_increment_duration_)
    return *last_increment_;

  return scaledMotion(*last_increment_, *elapsed / *last_increment_duration_);
}

void Matcher::clearTrajectory()
{
  placeCovariances(Pose{}, Eigen::Matrix3d::Zero());
  trajectory_.clear();
  keyframe_ = accumulated_.inverse() * keyframe_;
  accumulated_ = Eigen::Matrix3d::Identity();
}

void Matcher::forgetMotion()
{
  last_increment_ = std::nullopt;
  last_increment_duration_ = std::nullopt;
}

std::expected<MatchResult, MatchError>
Matcher::process(std::span<const double> ranges,
  const std::optional<Pose>& wheel_motion,
  const std::optional<double>& stamp)
{
  if (ranges.size() < parameters_.size_scan)
    return std::unexpected(MatchError::scan_too_short);

  const FSM::input_params input_parameters = asInputParams(parameters_);

  std::optional<std::vector<double>> reduced =
    reduceScan(ranges, match_size_, input_parameters.ray_search);

  if (!reduced)
    return std::unexpected(MatchError::scan_entirely_invalid);

  std::vector<double> scan = std::move(*reduced);
  std::vector<char> scan_hit_nothing =
    raysThatHitNothing(ranges, match_size_);

  scans_seen_++;

  if (reference_scan_.empty())
  {
    reference_scan_ = std::move(scan);
    reference_hit_nothing_ = std::move(scan_hit_nothing);
    last_stamp_ = stamp;
    return std::unexpected(MatchError::no_reference_yet);
  }

  const Pose origin;

  const std::vector<std::pair<double, double>> reference_points =
    FSM::Utils::scan2points(reference_scan_, origin);

  const bool time_restarts = stamp && last_stamp_ && *stamp <= *last_stamp_;

  if (time_restarts)
    forgetMotion();

  const std::optional<double> elapsed = stamp && last_stamp_ && !time_restarts
    ? std::optional<double>(*stamp - *last_stamp_) : std::nullopt;

  double execution_time = 0.0;

  const auto matchFrom = [&](const Pose& start)
  {
    const FSM::MatchOutput output = FSM::Match::fmt(scan, start,
      reference_points, FSM::DFTUtils::forwardPlan(match_size_),
      FSM::DFTUtils::inversePlan(match_size_), input_parameters);
    execution_time += output.op.exec_time;
    return output;
  };

  const Pose start_without_wheels = parameters_.start_from_previous_motion
    ? poseOf(keyframe_.inverse() * accumulated_ * predictedMotion(elapsed))
    : origin;

  const bool from_wheel = parameters_.start_from_wheel_odometry &&
    wheel_motion.has_value() && !time_restarts;

  const FSM::MatchOutput first_match = matchFrom(from_wheel
    ? poseOf(keyframe_.inverse() * accumulated_ *
      FSM::Utils::computeTransform(*wheel_motion,
        Eigen::Matrix3d::Identity()))
    : start_without_wheels);

  const bool wheels_left_out =
    from_wheel && first_match.op.start_outside_reference;

  const FSM::MatchOutput second_match =
    wheels_left_out ? matchFrom(start_without_wheels) : first_match;

  const bool last_pose_left_out =
    second_match.op.start_outside_reference && !last_increment_;

  const FSM::MatchOutput match =
    last_pose_left_out ? matchFrom(origin) : second_match;

  if (match.op.start_outside_reference)
  {
    forgetMotion();
    return std::unexpected(MatchError::start_outside_reference);
  }

  const bool matched_against_previous = keyframe_is_previous_;

  const Eigen::Matrix3d matched =
    FSM::Utils::computeTransform(match.pose, keyframe_);
  const Eigen::Matrix3d increment = accumulated_.inverse() * matched;

  if (elapsed && !isPlausible(poseOf(increment), *elapsed))
    return std::unexpected(MatchError::implausible_motion);

  const std::chrono::high_resolution_clock::time_point estimate_start =
    std::chrono::high_resolution_clock::now();

  const Eigen::Matrix3d match_covariance = match.op.recovery_budget_spent
    ? largestUncertaintyCovariance(parameters_.max_uncertainty_xy,
      parameters_.max_uncertainty_t)
    : estimateCurvatureCovariance(scan, match.pose, reference_points,
      input_parameters.ray_search, ringPointSpacing(reference_scan_),
      parameters_.max_uncertainty_xy, parameters_.max_uncertainty_t,
      parameters_.odometry_covariance_scale, scan_hit_nothing,
      reference_hit_nothing_).covariance;

  const std::chrono::duration<double> estimate_time =
    std::chrono::high_resolution_clock::now() - estimate_start;
  execution_time += estimate_time.count();

  const Pose last_from_keyframe = poseOf(keyframe_.inverse() * accumulated_);

  const Eigen::Matrix3d increment_covariance = matched_against_previous
    ? match_covariance
    : composedCovariance(poseOf(accumulated_.inverse() * keyframe_),
      inverseCovariance(last_from_keyframe, last_match_covariance_),
      match.pose, match_covariance);

  accumulated_covariance_ = composedCovariance(poseOf(keyframe_),
    keyframe_covariance_, match.pose, match_covariance);
  last_match_covariance_ = match_covariance;

  accumulated_ = matched;
  trajectory_.push_back(accumulatedPose());

  if (!time_restarts && !last_pose_left_out)
  {
    last_increment_ = increment;
    last_increment_duration_ = elapsed;
  }

  last_stamp_ = stamp;

  keyframe_is_previous_ =
    std::hypot(match.pose.x, match.pose.y) >= parameters_.keyframe_distance
    || std::fabs(match.pose.t) >= parameters_.keyframe_angle;

  if (keyframe_is_previous_)
  {
    reference_scan_ = std::move(scan);
    reference_hit_nothing_ = std::move(scan_hit_nothing);
    keyframe_ = accumulated_;
    keyframe_covariance_ = accumulated_covariance_;
    last_match_covariance_ = Eigen::Matrix3d::Zero();
  }

  return MatchResult{
    matched_against_previous ? match.pose : poseOf(increment),
    accumulatedPose(),
    execution_time,
    match.op.num_recoveries,
    match.op.rc,
    match.op.tc,
    wheels_left_out,
    increment_covariance,
    accumulated_covariance_};
}

void Matcher::setInitialPose(const Pose& pose)
{
  setInitialPose(pose, Eigen::Matrix3d::Zero());
}

void Matcher::setInitialPose(const Pose& pose,
  const Eigen::Matrix3d& covariance)
{
  placeCovariances(pose, covariance);

  const Eigen::Matrix3d keyframe_from_last = accumulated_.inverse() * keyframe_;
  accumulated_ =
    FSM::Utils::computeTransform(pose, Eigen::Matrix3d::Identity());
  keyframe_ = accumulated_ * keyframe_from_last;
}

/**
 * @details The keyframe lies at `k`, the inverse of the last matched scan's
 * pose relative to the keyframe, from the last scan. Its covariance is that
 * of `k` composed onto `pose`. While the last matched scan is the keyframe,
 * `k` is the identity with no covariance, and the keyframe takes
 * `covariance` as it is.
 */
void Matcher::placeCovariances(const Pose& pose,
  const Eigen::Matrix3d& covariance)
{
  const Pose last_from_keyframe = poseOf(keyframe_.inverse() * accumulated_);
  const Pose keyframe_from_last = poseOf(accumulated_.inverse() * keyframe_);

  keyframe_covariance_ = composedCovariance(pose, covariance,
    keyframe_from_last,
    inverseCovariance(last_from_keyframe, last_match_covariance_));
  accumulated_covariance_ = covariance;
}

}
