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

#ifndef FSM_LOCALISATION__FSM_LOCALISATION_HPP_
#define FSM_LOCALISATION__FSM_LOCALISATION_HPP_

#include <cstddef>
#include <expected>
#include <functional>
#include <memory>
#include <optional>
#include <span>
#include <string>
#include <vector>

#include <Eigen/Geometry>

#include "fsm_localisation/fsm_core.hpp"
#include "fsm_localisation/match_covariance.hpp"

namespace fsm_localisation
{
/**
 * @brief A planar pose, or a planar displacement between two poses.
 * The core carries the same type, so this is an alias rather than a second
 * declaration: the two layers hand poses to each other unconverted.
 */
using Pose = FSM::Pose;

/**
 * @brief Everything the matcher needs to know, and nothing about ROS.
 */
struct Parameters
{
  std::size_t size_scan{0};
  unsigned int num_iterations{2};
  double xy_bound{0.2};
  double t_bound{M_PI / 4};
  unsigned int max_counter{200};
  unsigned int min_magnification_size{0};
  unsigned int max_magnification_size{3};
  unsigned int max_recoveries{10};

  unsigned int rng_seed{0};

  std::string ray_search{"angular"};

  bool enforce_early_gearup{false};

  bool enforce_translation_bound{false};

  bool recover_on_failed_sift{false};

  /**
   * @brief Odometry only. How far, in metres, a scan may lie from the
   * keyframe before it becomes the keyframe. Zero makes every scan one.
   */
  double keyframe_distance{0.0};

  /**
   * @brief Odometry only. How far, in radians, a scan may turn from the
   * keyframe before it becomes the keyframe. Zero makes every scan one.
   */
  double keyframe_angle{0.0};

  /**
   * @brief Odometry only. Start each match from the motion between the two
   * scans before it, rather than from the keyframe's own pose.
   */
  bool start_from_previous_motion{false};

  /**
   * @brief Odometry only. Start each match from the wheel odometry's motion
   * since the scan before it, where one is given, in place of the previous
   * motion. A match that has no result from there is made once more without
   * the wheel odometry.
   */
  bool start_from_wheel_odometry{false};

  /**
   * @brief Odometry only. The fastest the sensor can move, in metres per
   * second. A match that puts it further from the last scan than that over
   * the time between their stamps is refused. Zero sets no limit.
   */
  double max_speed{0.0};

  /**
   * @brief Odometry only. The fastest the sensor can turn, in radians per
   * second, refused as `max_speed` is. Zero sets no limit.
   */
  double max_turn_rate{0.0};

  /**
   * @brief The factor the covariance of a correction against the map is
   * multiplied by. The default was fitted on the recording of one robot.
   */
  double map_covariance_scale{3500.0};

  /**
   * @brief Corrections only. Estimate the covariance of each correction
   * against the map. Without it a correction carries no covariance.
   */
  bool estimate_map_covariance{false};

  /**
   * @brief Odometry only. The factor the covariance of a match against the
   * keyframe is multiplied by. The default was fitted on the recording of
   * one robot.
   */
  double odometry_covariance_scale{440.0};

  /**
   * @brief The largest uncertainty of a match in position, in metres, as
   * the half width of a uniform spread. It does not move where a recovery
   * restarts, which `xy_bound` sets.
   */
  double max_uncertainty_xy{0.2};

  /**
   * @brief The largest uncertainty of a match in heading, in radians, as
   * the half width of a uniform spread. It does not move where a recovery
   * restarts, which `t_bound` sets.
   */
  double max_uncertainty_t{M_PI / 4};

  int occupancy_threshold{65};

  std::string map_scan_method{"ray_marching"};
};

/**
 * @brief What one successful match yields.
 */
struct MatchResult
{
  Pose increment;

  Pose accumulated;

  double execution_time{0.0};
  unsigned int num_recoveries{0};

  /** @brief The rotation stage's correlation peak on the last iteration. */
  double rotation_criterion{0.0};

  /**
   * @brief The mean absolute range difference left by the translation stage
   * on the last iteration, in metres.
   */
  double translation_criterion{0.0};

  /**
   * @brief Whether the match that started from the wheel odometry's motion had
   * no result, so that this one started without it.
   */
  bool wheels_left_out{false};

  /**
   * @brief The covariance of `increment` over x, y and heading, in metres
   * and radians squared.
   */
  Eigen::Matrix3d increment_covariance{Eigen::Matrix3d::Zero()};

  /**
   * @brief The covariance of `accumulated` over x, y and heading, in metres
   * and radians squared.
   */
  Eigen::Matrix3d accumulated_covariance{Eigen::Matrix3d::Zero()};
};

/**
 * @brief Why a scan produced no match.
 */
enum class MatchError
{
  no_reference_yet,

  scan_too_short,

  scan_entirely_invalid,

  implausible_motion,

  start_outside_reference,
};

/**
 * @brief What one successful correction yields.
 * There is no accumulated pose and no trajectory. A correction is answerable
 * from the estimate it was handed and nothing else, so there is nothing to
 * accumulate into.
 */
struct CorrectionResult
{
  Pose corrected;

  double execution_time{0.0};
  unsigned int num_recoveries{0};

  /**
   * @brief The covariance of `corrected` in the frame the map is given in,
   * and the numbers it was made from. Empty unless
   * `Parameters::estimate_map_covariance` asked for it.
   */
  std::optional<CurvatureCovariance> covariance;
};

/**
 * @brief Why an estimate was not corrected.
 */
enum class CorrectionError
{
  scan_too_short,

  scan_entirely_invalid,

  estimate_not_in_free_space,

  first_cast_entirely_at_max_range,

  recovery_budget_exhausted,

  aperture_not_a_sensor,
};

/**
 * @brief Whether a range reading carries a usable distance.
 * A lidar reports a ray that struck nothing, or a reading it could not trust,
 * in one of three ways: zero, infinity, or not-a-number. Which of the three it
 * picks is a matter of driver convention. All three mean the same thing here,
 * and are filled in from the rays around them before matching.
 * A reading below the scan's own `range_min` is no distance either. The limit
 * is not known here, so a host makes such a reading not-a-number.
 */
bool isValidRange(double range);

/**
 * @brief Validate a parameter set.
 * @return an empty string when the parameters are usable, otherwise a sentence
 * naming the offending parameter and its value.
 */
std::string validate(const Parameters& parameters);

/**
 * @brief Install a destination for the matching core's diagnostics.
 * The core reports in plain strings and does not grade them, having no way to
 * know what a host considers serious. Where no destination is installed the
 * reports are dropped, which is what a library with nobody listening should
 * do.
 * Nearly everything the core has to say is stage timing, and that is compiled
 * out unless the core is built with FSM_LOCALISATION_TRACE. An ordinary build reports
 * only where it cannot write a file or is handed a mode it does not know.
 * Install before matching starts. Nothing guards a host that swaps the
 * destination while a match is running.
 */
void setDiagnosticSink(std::function<void(const std::string&)> sink);

/**
 * @brief Correction of a pose estimate against a map, by the same
 * correspondenceless scan matching.
 * @details
 * Where the odometry matches a scan against the scan before it and reports how
 * far the sensor moved between them, this matches a scan against a map and
 * reports where the sensor actually was. The matcher walks the estimate around
 * the map until the scan it would see there agrees with the scan it did see,
 * casting into the map at every pose it tries rather than at one scan frozen
 * where it started.
 * Nothing survives a correction. There is no previous scan, no accumulated
 * pose and no trajectory, so two corrections in either order give the same two
 * answers, and a correction can be repeated exactly by pinning `rng_seed`.
 * The map is borrowed through `FSM::GridReference`, which is what keeps this
 * file and its implementation free of any ROS header: a host reads an
 * occupancy grid message into an `OccupancyGridMap` and hands that over as the
 * interface. The shared pointer is held for the life of the corrector, so a
 * host replacing the map mid correction constructs a second corrector rather
 * than editing this one's.
 * The accuracy a correction can reach is bounded by the map and not by the
 * matcher. A ray stops at a cell, so a map of five centimetre cells cannot
 * support an answer better than five centimetres however good the match is.
 */
class Corrector
{
public:
  Corrector(const Parameters& parameters,
    std::shared_ptr<const FSM::GridReference> map);

  Corrector(const Corrector&) = delete;
  Corrector& operator=(const Corrector&) = delete;
  Corrector(Corrector&&) = delete;
  Corrector& operator=(Corrector&&) = delete;

  /**
   * @brief Correct one pose estimate against the map.
   * @param ranges the scan as the sensor reported it, unfilled and unreduced.
   * @param estimate where the sensor is thought to have been when that scan
   * was taken, in the frame the map is given in.
   * @param range_max the scan's own maximum range, which is what a ray meeting
   * nothing reports. The map has never seen it, so it is given per
   * correction rather than held.
   * @param aperture what the sensor covers, in radians. A sensor that sees all
   * the way round passes a whole turn.
   * @param first_ray_angle the angle of the first of `ranges` from the
   * sensor's heading, in radians, which is a laser scan's `angle_min`. It
   * stays the angle of the first range where `size_scan` resamples the scan.
   * @remark The aperture carries no default, deliberately. A default of a
   * whole turn would let a caller with a narrower sensor say nothing and be
   * answered confidently and wrongly, the map being read over a whole turn and
   * matched against a measurement covering less of one. That failure has
   * happened once in this family already. A required parameter turns it into a
   * compile error instead.
   */
  std::expected<CorrectionResult, CorrectionError> correct(
    std::span<const double> ranges,
    const Pose& estimate,
    double range_max,
    double aperture,
    double first_ray_angle) const;

  const Parameters& parameters() const { return parameters_; }

private:
  Parameters parameters_;
  std::shared_ptr<const FSM::GridReference> map_;
};

/**
 * @brief Lidar odometry by correspondenceless scan matching.
 * Holds the odometry state that is not a ROS concept: the cached transform
 * plans, the keyframe, the accumulating pose, and the trajectory. Feed it
 * scans and it yields the displacement between each scan and the one before.
 * @details Each scan is matched against the keyframe, a scan kept together
 * with the pose it was taken at. A scan whose match lies at least
 * `keyframe_distance` or `keyframe_angle` from the keyframe becomes the
 * keyframe. With either of them at zero, every scan becomes the keyframe, so
 * each is matched against the scan before it. With
 * `start_from_previous_motion`, a match starts where the scan would lie had it
 * repeated the motion between the two scans before it. With
 * `start_from_wheel_odometry`, a match given the wheel odometry's motion starts
 * where that motion puts the scan. When that start lies outside the keyframe,
 * the scan is matched once more from where it would have started without the
 * wheel odometry.
 * No previous motion is known before the second match, after a match that
 * started outside the keyframe, and after a call of `forgetMotion`. A match
 * that asks for it then starts at the last pose. Without that, no scan after a
 * long gap would ever start inside the keyframe again.
 * The last pose can lie outside the keyframe too, when its own match ran out
 * of recoveries there. A scan that finds no start around it is matched from the
 * keyframe's own pose, which always lies inside. Its motion is not continued,
 * because it counts from a pose that no match could start at.
 * A scan whose stamp is not later than that of the last matched scan, as when
 * a recording begins again, leaves the time between the two unknown. Its match
 * uses neither motion and no limit, its own motion is not continued, and the
 * scans after it are timed from it.
 */
class Matcher
{
public:
  /**
   * @brief Make a matcher. With a nonzero `size_scan`, the transform plans
   * for that size are made here, so that the first match does not wait for
   * them.
   */
  explicit Matcher(const Parameters& parameters);

  Matcher(const Matcher&) = delete;
  Matcher& operator=(const Matcher&) = delete;
  Matcher(Matcher&&) = delete;
  Matcher& operator=(Matcher&&) = delete;

  /**
   * @brief Match a scan against the keyframe.
   * The first scan after construction or after a reset is kept as the
   * keyframe and yields no result. `wheel_motion` is the sensor's motion
   * since the scan before, as the wheel odometry measured it; it is used
   * only with `start_from_wheel_odometry`. `stamp` is the scan's time in
   * seconds; with it, a match started from the previous motion scales that
   * motion by the time since the last scan over the time it took. A stamp
   * that is not later than the last matched scan's restarts the time.
   */
  std::expected<MatchResult, MatchError> process(std::span<const double> ranges,
    const std::optional<Pose>& wheel_motion = std::nullopt,
    const std::optional<double>& stamp = std::nullopt);

  /**
   * @brief Forget the trajectory and return the accumulated pose to the origin.
   * The keyframe is kept where it lies relative to the last scan, so the next
   * scan still produces an increment. The accumulated covariance returns to
   * zero, and the keyframe keeps the covariance of its place relative to the
   * last scan.
   */
  void clearTrajectory();

  /**
   * @brief Forget the previous motion, for when the sensor may have moved
   * otherwise since. The next match that asks for it starts at the last pose.
   */
  void forgetMotion();

  /**
   * @brief Place the accumulated pose at an arbitrary starting point, known
   * exactly. The keyframe moves with it, keeping where it lies relative to
   * the last scan.
   */
  void setInitialPose(const Pose& pose);

  /**
   * @brief Place the accumulated pose at an arbitrary starting point with
   * the covariance it is known to. The keyframe moves with it, keeping where
   * it lies relative to the last scan, and takes that covariance carried to
   * its place.
   */
  void setInitialPose(const Pose& pose, const Eigen::Matrix3d& covariance);

  const Parameters& parameters() const { return parameters_; }
  Pose accumulatedPose() const;

  /**
   * @brief The covariance of the accumulated pose over x, y and heading.
   */
  Eigen::Matrix3d accumulatedCovariance() const;
  const std::vector<Pose>& trajectory() const { return trajectory_; }
  unsigned int scansSeen() const { return scans_seen_; }

  /**
   * @brief How many rays every scan of this session is matched at.
   * Zero until the first scan settles it, where size_scan asked for no
   * particular size.
   */
  std::size_t matchSize() const { return match_size_; }

private:
  /**
   * @brief The last increment, scaled by `elapsed`, the time since the last
   * scan, over the time it took; the last increment as it is without both
   * times, and no motion when the last increment is not known.
   */
  Eigen::Matrix3d predictedMotion(const std::optional<double>& elapsed) const;

  /**
   * @brief Whether a motion over `elapsed` seconds keeps within `max_speed`
   * and `max_turn_rate`.
   */
  bool isPlausible(const Pose& motion, double elapsed) const;

  /**
   * @brief Give the accumulated pose the covariance `covariance` at `pose`,
   * and the keyframe that covariance carried to where the keyframe lies
   * relative to the last scan. Reads the poses before they move.
   */
  void placeCovariances(const Pose& pose, const Eigen::Matrix3d& covariance);

  Parameters parameters_;

  std::size_t match_size_{0};

  std::vector<double> reference_scan_;

  /**
   * @brief One entry a ray of `reference_scan_`, nonzero where the ray hit
   * nothing.
   */
  std::vector<char> reference_hit_nothing_;

  std::vector<Pose> trajectory_;
  Eigen::Matrix3d accumulated_{Eigen::Matrix3d::Identity()};

  /** @brief The pose the keyframe was taken at. */
  Eigen::Matrix3d keyframe_{Eigen::Matrix3d::Identity()};

  /** @brief Whether the keyframe is the scan before the next one. */
  bool keyframe_is_previous_{true};

  /** @brief The covariance of `keyframe_` over x, y and heading. */
  Eigen::Matrix3d keyframe_covariance_{Eigen::Matrix3d::Zero()};

  /** @brief The covariance of `accumulated_` over x, y and heading. */
  Eigen::Matrix3d accumulated_covariance_{Eigen::Matrix3d::Zero()};

  /**
   * @brief The covariance of the last matched scan's pose relative to the
   * keyframe. Zero while that scan is the keyframe.
   */
  Eigen::Matrix3d last_match_covariance_{Eigen::Matrix3d::Zero()};

  /**
   * @brief The motion from the scan before the last one to the last one, when
   * it is known.
   */
  std::optional<Eigen::Matrix3d> last_increment_;

  /** @brief The stamp of the last matched scan, when it carried one. */
  std::optional<double> last_stamp_;

  /** @brief The time `last_increment_` took, when both scans had stamps. */
  std::optional<double> last_increment_duration_;
  unsigned int scans_seen_{0};
};

}

#endif
