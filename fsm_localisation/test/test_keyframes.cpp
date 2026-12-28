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

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <expected>
#include <fstream>
#include <optional>
#include <sstream>
#include <string>
#include <utility>
#include <vector>

#include "fsm_localisation/fsm_localisation.hpp"

namespace
{
const double kExact = 1e-12;

const unsigned int kSeed = 20261213U;

const double kStepDistance = 0.05;

const double kPositionTolerance = 0.01;
const double kScanPeriod = 0.1;

const double kFarOutsideTheFixture = 1000.0;

const double kLongPause = 2000.0;

const double kStampBeforeTheJump = 100.0;

const std::size_t kNicheRays = 360;
const double kNicheRange = 0.5;
const double kOpenRange = 3.0;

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

fsm_localisation::Parameters keyframeParameters(const double distance,
  const double angle)
{
  fsm_localisation::Parameters parameters;
  parameters.rng_seed = kSeed;
  parameters.keyframe_distance = distance;
  parameters.keyframe_angle = angle;
  return parameters;
}

fsm_localisation::Parameters predictedParameters(const double distance,
  const double angle)
{
  fsm_localisation::Parameters parameters =
    keyframeParameters(distance, angle);
  parameters.start_from_previous_motion = true;
  return parameters;
}

std::vector<fsm_localisation::Pose> readTruth(const std::string& name)
{
  std::ifstream file(fixture(name));
  EXPECT_TRUE(file.good()) << "cannot open " << fixture(name);

  std::string line;
  std::getline(file, line);

  std::vector<fsm_localisation::Pose> truth;
  while (std::getline(file, line))
  {
    std::replace(line.begin(), line.end(), ',', ' ');
    std::istringstream fields(line);
    double index = 0.0;
    double stamp = 0.0;
    fsm_localisation::Pose pose;
    fields >> index >> stamp >> pose.x >> pose.y >> pose.t;
    truth.push_back(pose);
  }
  return truth;
}

fsm_localisation::Pose fedThrough(fsm_localisation::Matcher& matcher,
  const std::vector<std::vector<double>>& scans,
  const std::vector<std::size_t>& indices)
{
  for (const std::size_t index : indices)
    static_cast<void>(matcher.process(scans.at(index)));
  return matcher.accumulatedPose();
}

fsm_localisation::Pose relative(const fsm_localisation::Pose& from,
  const fsm_localisation::Pose& to)
{
  const double dx = to.x - from.x;
  const double dy = to.y - from.y;
  return fsm_localisation::Pose{
    std::cos(from.t) * dx + std::sin(from.t) * dy,
    -std::sin(from.t) * dx + std::cos(from.t) * dy,
    std::remainder(to.t - from.t, 2.0 * M_PI)};
}

void expectSamePose(const fsm_localisation::Pose& actual,
  const fsm_localisation::Pose& expected)
{
  EXPECT_NEAR(actual.x, expected.x, kExact);
  EXPECT_NEAR(actual.y, expected.y, kExact);
  EXPECT_NEAR(actual.t, expected.t, kExact);
}

}

/**
 * @brief While the motion since the keyframe stays below both thresholds, a
 * scan is matched against the keyframe, not against the scan before it.
 * The fixture's scans are cast 5 cm apart along a straight line.
 */
TEST(Keyframes, BelowTheThresholdsAScanIsMatchedAgainstTheKeyframe)
{
  const auto scans = readScans("pure_translation_scans.csv");

  fsm_localisation::Matcher keyframed(keyframeParameters(1.0, 1.0));
  fsm_localisation::Matcher direct(keyframeParameters(0.0, 0.0));

  expectSamePose(fedThrough(keyframed, scans, {0, 1, 2}),
    fedThrough(direct, scans, {0, 2}));
}

/**
 * @brief Once the motion since the keyframe reaches a threshold, the scan
 * that reached it becomes the keyframe for the scans after it.
 * The fixture's scans are cast 5 cm apart, so a threshold of 3 cm is reached
 * by every scan.
 */
TEST(Keyframes, AtTheThresholdTheScanBecomesTheKeyframe)
{
  const auto scans = readScans("pure_translation_scans.csv");

  fsm_localisation::Matcher keyframed(
    keyframeParameters(0.6 * kStepDistance, 1.0));
  fsm_localisation::Matcher direct(keyframeParameters(0.0, 0.0));

  expectSamePose(fedThrough(keyframed, scans, {0, 1, 2}),
    fedThrough(direct, scans, {0, 1, 2}));
}

/**
 * @brief The increment a match reports is the motion since the scan before
 * it, whatever scan it was matched against.
 */
TEST(Keyframes, TheIncrementIsTheMotionSinceThePreviousScan)
{
  const auto scans = readScans("pure_translation_scans.csv");

  fsm_localisation::Matcher keyframed(keyframeParameters(1.0, 1.0));
  static_cast<void>(keyframed.process(scans.at(0)));
  static_cast<void>(keyframed.process(scans.at(1)));
  const fsm_localisation::Pose before = keyframed.accumulatedPose();
  const auto result = keyframed.process(scans.at(2));

  ASSERT_TRUE(result.has_value());
  expectSamePose(result->increment, relative(before, result->accumulated));
}

/**
 * @brief Clearing the trajectory keeps where the keyframe lies relative to
 * the last scan, so the next pose is the same motion from the new origin.
 */
TEST(Keyframes, ClearingTheTrajectoryKeepsTheKeyframeRelativeToTheLastScan)
{
  const auto scans = readScans("pure_translation_scans.csv");

  fsm_localisation::Matcher uncleared(keyframeParameters(1.0, 1.0));
  const fsm_localisation::Pose last = fedThrough(uncleared, scans, {0, 1});
  const fsm_localisation::Pose next = fedThrough(uncleared, scans, {2});

  fsm_localisation::Matcher cleared(keyframeParameters(1.0, 1.0));
  static_cast<void>(fedThrough(cleared, scans, {0, 1}));
  cleared.clearTrajectory();

  expectSamePose(fedThrough(cleared, scans, {2}), relative(last, next));
}

/**
 * @brief A keyframe threshold below zero is refused, naming the setting.
 */
TEST(Keyframes, NegativeThresholdsAreRefused)
{
  const std::string distance =
    fsm_localisation::validate(keyframeParameters(-0.1, 0.0));
  EXPECT_NE(distance.find("keyframe_distance"), std::string::npos)
    << distance;

  const std::string angle =
    fsm_localisation::validate(keyframeParameters(0.0, -0.1));
  EXPECT_NE(angle.find("keyframe_angle"), std::string::npos) << angle;
}

/**
 * @brief With no motion before it, the first match starts from the keyframe's
 * pose, so starting from the previous motion changes nothing.
 */
TEST(Keyframes, TheFirstMatchStartsFromRest)
{
  const auto scans = readScans("pure_translation_scans.csv");

  fsm_localisation::Matcher predicted(predictedParameters(1.0, 1.0));
  fsm_localisation::Matcher unpredicted(keyframeParameters(1.0, 1.0));

  expectSamePose(fedThrough(predicted, scans, {0, 1}),
    fedThrough(unpredicted, scans, {0, 1}));
}

/**
 * @brief A match started from the previous motion follows a sensor that has
 * moved further from the keyframe than a match started at rest can reach.
 * The keyframe is never renewed, so the last scan lies 95 cm from it. The
 * tolerance is measured: started at rest, the matcher stalled from 30 cm on
 * and ended 94 cm short, and started from the previous motion it ended
 * under 1 mm from the truth.
 */
TEST(Keyframes, StartingFromThePreviousMotionFollowsAFarKeyframe)
{
  const auto scans = readScans("pure_translation_scans.csv");
  const auto truth = readTruth("pure_translation_truth.csv");
  ASSERT_EQ(scans.size(), truth.size());

  std::vector<std::size_t> every(scans.size());
  for (std::size_t s = 0; s < every.size(); s++)
    every[s] = s;

  fsm_localisation::Matcher predicted(predictedParameters(1.0, 1.0));
  const fsm_localisation::Pose last = fedThrough(predicted, scans, every);
  const fsm_localisation::Pose expected =
    relative(truth.front(), truth.back());

  EXPECT_NEAR(last.x, expected.x, kPositionTolerance);
  EXPECT_NEAR(last.y, expected.y, kPositionTolerance);
}

/**
 * @brief A match started from the previous motion scales that motion by the
 * time since the last matched scan, so it follows a sensor whose scans were
 * not all matched.
 * Three scans are matched, the next eight are left out, as a node drops scans
 * that arrive while it is busy, and three more are matched. The stamps are
 * the fixture's, 0.1 s apart, and the keyframe is never renewed. Measured:
 * with the motion unscaled the last scan ended 0.32 m from the truth, and
 * with it scaled under 0.1 mm. The tolerance is the far keyframe test's.
 */
TEST(Keyframes, StartingFromThePreviousMotionScalesItByTheTimeSinceTheLastScan)
{
  const auto scans = readScans("pure_translation_scans.csv");
  const auto truth = readTruth("pure_translation_truth.csv");
  ASSERT_EQ(scans.size(), truth.size());

  const std::vector<std::size_t> matched{0, 1, 2, 11, 12, 13};

  fsm_localisation::Matcher predicted(predictedParameters(1.0, 1.0));
  for (const std::size_t s : matched)
    static_cast<void>(predicted.process(scans.at(s), std::nullopt,
      kScanPeriod * static_cast<double>(s)));

  const fsm_localisation::Pose found = predicted.accumulatedPose();
  const fsm_localisation::Pose expected =
    relative(truth.front(), truth.at(matched.back()));

  EXPECT_NEAR(found.x, expected.x, kPositionTolerance);
  EXPECT_NEAR(found.y, expected.y, kPositionTolerance);
}

/**
 * @brief A scan whose stamp is not later than the last matched scan's gets a
 * pose, and so do the scans after it, with each setting that uses the stamps.
 * The stamps jump back by 100 s after three scans. The fixture moves and turns
 * well below the limits, and the expected pose is its truth.
 */
TEST(Keyframes, AStampThatJumpsBackDoesNotStopTheOdometry)
{
  const auto scans = readScans("pure_translation_scans.csv");
  const auto truth = readTruth("pure_translation_truth.csv");
  const std::vector<double> stamps{
    kStampBeforeTheJump, kStampBeforeTheJump + kScanPeriod,
    kStampBeforeTheJump + 2.0 * kScanPeriod, 0.0, kScanPeriod,
    2.0 * kScanPeriod};

  fsm_localisation::Parameters speed = keyframeParameters(0.0, 0.0);
  speed.max_speed = 1.0;
  fsm_localisation::Parameters turn_rate = keyframeParameters(0.0, 0.0);
  turn_rate.max_turn_rate = 1.0;

  for (const auto& [setting, parameters] : {
      std::pair<std::string, fsm_localisation::Parameters>{"max_speed", speed},
      {"max_turn_rate", turn_rate},
      {"start_from_previous_motion", predictedParameters(0.0, 0.0)}})
  {
    SCOPED_TRACE(setting);
    fsm_localisation::Matcher matcher(parameters);
    static_cast<void>(
      matcher.process(scans.front(), std::nullopt, stamps.front()));

    for (std::size_t s = 1; s < stamps.size(); s++)
      EXPECT_TRUE(
        matcher.process(scans.at(s), std::nullopt, stamps[s]).has_value())
        << "scan " << s;

    const fsm_localisation::Pose found = matcher.accumulatedPose();
    const fsm_localisation::Pose expected =
      relative(truth.front(), truth.at(stamps.size() - 1));
    EXPECT_NEAR(found.x, expected.x, kPositionTolerance);
    EXPECT_NEAR(found.y, expected.y, kPositionTolerance);
  }
}

/**
 * @brief Two scans with one stamp both get a pose, and so do the scans after
 * them, with a speed limit and with the start from the previous motion.
 * No time lies between the two, so their motion has no speed to be limited or
 * continued. The expected pose is the truth of the fixture, whose other scans
 * move at 0.5 m/s, under the limit of 1 m/s.
 */
TEST(Keyframes, TwoScansWithOneStampDoNotStopTheOdometry)
{
  const auto scans = readScans("pure_translation_scans.csv");
  const auto truth = readTruth("pure_translation_truth.csv");
  const std::vector<double> stamps{0.0, 0.0, kScanPeriod, 2.0 * kScanPeriod};

  fsm_localisation::Parameters speed = keyframeParameters(0.0, 0.0);
  speed.max_speed = 1.0;

  for (const auto& [setting, parameters] : {
      std::pair<std::string, fsm_localisation::Parameters>{"max_speed", speed},
      {"start_from_previous_motion", predictedParameters(0.0, 0.0)}})
  {
    SCOPED_TRACE(setting);
    fsm_localisation::Matcher matcher(parameters);
    static_cast<void>(
      matcher.process(scans.front(), std::nullopt, stamps.front()));

    for (std::size_t s = 1; s < stamps.size(); s++)
      EXPECT_TRUE(
        matcher.process(scans.at(s), std::nullopt, stamps[s]).has_value())
        << "scan " << s;

    const fsm_localisation::Pose found = matcher.accumulatedPose();
    const fsm_localisation::Pose expected =
      relative(truth.front(), truth.at(stamps.size() - 1));
    EXPECT_NEAR(found.x, expected.x, kPositionTolerance);
    EXPECT_NEAR(found.y, expected.y, kPositionTolerance);
  }
}

/**
 * @brief The match at a stamp that jumps back, and the match after it, start
 * from rest.
 * The expected poses are those of a matcher that never starts from the
 * previous motion. The last scan shows that the two do differ once the motion
 * after the jump is known.
 */
TEST(Keyframes, AStampThatJumpsBackLeavesThePreviousMotionOut)
{
  const auto scans = readScans("pure_translation_scans.csv");
  const std::vector<double> stamps{kStampBeforeTheJump,
    kStampBeforeTheJump + kScanPeriod, 0.0, kScanPeriod, 2.0 * kScanPeriod};

  fsm_localisation::Matcher predicted(predictedParameters(0.0, 0.0));
  fsm_localisation::Matcher unpredicted(keyframeParameters(0.0, 0.0));
  for (std::size_t s = 0; s + 1 < stamps.size(); s++)
  {
    static_cast<void>(
      predicted.process(scans.at(s), std::nullopt, stamps[s]));
    static_cast<void>(
      unpredicted.process(scans.at(s), std::nullopt, stamps[s]));
    SCOPED_TRACE(s);
    expectSamePose(predicted.accumulatedPose(), unpredicted.accumulatedPose());
  }

  static_cast<void>(
    predicted.process(scans.at(4), std::nullopt, stamps.back()));
  static_cast<void>(
    unpredicted.process(scans.at(4), std::nullopt, stamps.back()));
  EXPECT_NE(predicted.accumulatedPose().x, unpredicted.accumulatedPose().x);
}

/**
 * @brief The match at a stamp that jumps back does not start from the motion
 * of the wheels, because the wheel odometry may have begun anew with the
 * stamps.
 * The expected pose is that of a matcher that is given no wheel motion.
 */
TEST(Keyframes, AStampThatJumpsBackLeavesTheWheelsOut)
{
  const auto scans = readScans("pure_translation_scans.csv");
  const fsm_localisation::Pose wrong_motion{0.5, 0.3, 0.2};

  fsm_localisation::Parameters parameters = keyframeParameters(0.0, 0.0);
  parameters.start_from_wheel_odometry = true;
  fsm_localisation::Matcher wheeled(parameters);
  fsm_localisation::Matcher unwheeled(parameters);

  static_cast<void>(
    wheeled.process(scans.at(0), std::nullopt, kStampBeforeTheJump));
  static_cast<void>(
    unwheeled.process(scans.at(0), std::nullopt, kStampBeforeTheJump));

  EXPECT_TRUE(wheeled.process(scans.at(1), wrong_motion, 0.0).has_value());
  EXPECT_TRUE(unwheeled.process(scans.at(1), std::nullopt, 0.0).has_value());

  expectSamePose(wheeled.accumulatedPose(), unwheeled.accumulatedPose());
}

/**
 * @brief After a stamp that jumps back, the time and the speed limit count
 * from that stamp.
 * The fixture's scans lie 5 cm apart. Given 10 ms after the jump the last one
 * moves at 5 m/s, over the limit of 1 m/s.
 */
TEST(Keyframes, TheSpeedLimitHoldsAgainAfterAStampThatJumpsBack)
{
  const auto scans = readScans("pure_translation_scans.csv");

  fsm_localisation::Parameters parameters = keyframeParameters(0.0, 0.0);
  parameters.max_speed = 1.0;
  fsm_localisation::Matcher limited(parameters);

  static_cast<void>(
    limited.process(scans.at(0), std::nullopt, kStampBeforeTheJump));
  EXPECT_TRUE(limited.process(scans.at(1), std::nullopt, 0.0).has_value());

  const auto refused = limited.process(scans.at(2), std::nullopt, 0.01);
  ASSERT_FALSE(refused.has_value());
  EXPECT_EQ(refused.error(), fsm_localisation::MatchError::implausible_motion);
}

/**
 * @brief A match whose motion since the last scan is faster than max_speed is
 * refused and leaves the trajectory as it was, and the next scan is matched
 * as if the refused one had never come.
 * The fixture's scans lie 5 cm apart. Given 10 ms apart they move at 5 m/s,
 * over the limit of 1 m/s; given 0.1 s apart, at 0.5 m/s, under it.
 */
TEST(Keyframes, AMatchFasterThanTheSpeedLimitIsRefused)
{
  const auto scans = readScans("pure_translation_scans.csv");
  const auto truth = readTruth("pure_translation_truth.csv");

  fsm_localisation::Parameters parameters = predictedParameters(1.0, 1.0);
  parameters.max_speed = 1.0;
  fsm_localisation::Matcher limited(parameters);

  static_cast<void>(limited.process(scans.at(0), std::nullopt, 0.0));

  const auto refused = limited.process(scans.at(1), std::nullopt, 0.01);
  ASSERT_FALSE(refused.has_value());
  EXPECT_EQ(refused.error(), fsm_localisation::MatchError::implausible_motion);
  expectSamePose(limited.accumulatedPose(), fsm_localisation::Pose{});

  const auto accepted =
    limited.process(scans.at(2), std::nullopt, 2.0 * kScanPeriod);
  ASSERT_TRUE(accepted.has_value());

  const fsm_localisation::Pose found = limited.accumulatedPose();
  const fsm_localisation::Pose expected = relative(truth.at(0), truth.at(2));
  EXPECT_NEAR(found.x, expected.x, kPositionTolerance);
  EXPECT_NEAR(found.y, expected.y, kPositionTolerance);
}

/**
 * @brief A match that turns faster than max_turn_rate is refused.
 * The fixture's scans turn 0.02 rad apart. Given 0.1 s apart they turn at
 * 0.2 rad/s, over the limit of 0.1 rad/s; given 1 s apart, at 0.02 rad/s.
 */
TEST(Keyframes, AMatchTurningFasterThanTheTurnLimitIsRefused)
{
  const auto scans = readScans("pure_rotation_scans.csv");

  fsm_localisation::Parameters parameters = predictedParameters(1.0, 1.0);
  parameters.max_turn_rate = 0.1;

  fsm_localisation::Matcher fast(parameters);
  static_cast<void>(fast.process(scans.at(0), std::nullopt, 0.0));
  const auto refused = fast.process(scans.at(1), std::nullopt, kScanPeriod);
  ASSERT_FALSE(refused.has_value());
  EXPECT_EQ(refused.error(), fsm_localisation::MatchError::implausible_motion);

  fsm_localisation::Matcher slow(parameters);
  static_cast<void>(slow.process(scans.at(0), std::nullopt, 0.0));
  EXPECT_TRUE(slow.process(scans.at(1), std::nullopt, 1.0).has_value());
}

/**
 * @brief A motion limit below zero is refused, naming the setting.
 */
TEST(Keyframes, NegativeMotionLimitsAreRefused)
{
  fsm_localisation::Parameters speed = keyframeParameters(0.0, 0.0);
  speed.max_speed = -1.0;
  const std::string speed_problem = fsm_localisation::validate(speed);
  EXPECT_NE(speed_problem.find("max_speed"), std::string::npos)
    << speed_problem;

  fsm_localisation::Parameters turn = keyframeParameters(0.0, 0.0);
  turn.max_turn_rate = -1.0;
  const std::string turn_problem = fsm_localisation::validate(turn);
  EXPECT_NE(turn_problem.find("max_turn_rate"), std::string::npos)
    << turn_problem;
}

/**
 * @brief A scan matched against an identical keyframe reports a translation
 * criterion of zero, the mean absolute range difference of the two scans.
 * The keyframe is turned into points and cast again, so the zero holds to
 * rounding: 1.4e-15 m was measured.
 */
TEST(Keyframes, AnIdenticalScanReportsATranslationCriterionOfZero)
{
  const auto scans = readScans("pure_translation_scans.csv");

  fsm_localisation::Matcher matcher(keyframeParameters(1.0, 1.0));
  static_cast<void>(matcher.process(scans.at(0)));
  const auto result = matcher.process(scans.at(0));

  ASSERT_TRUE(result.has_value());
  EXPECT_NEAR(result->translation_criterion, 0.0, kExact);
}

/**
 * @brief A match that stalls against a far keyframe reports a larger
 * translation criterion than a match that follows the sensor. The fixture
 * and the stall are those of the far keyframe test above.
 */
TEST(Keyframes, AStalledMatchReportsALargerTranslationCriterion)
{
  const auto scans = readScans("pure_translation_scans.csv");

  fsm_localisation::Matcher predicted(predictedParameters(1.0, 1.0));
  fsm_localisation::Matcher stalled(keyframeParameters(1.0, 1.0));

  std::expected<fsm_localisation::MatchResult, fsm_localisation::MatchError>
    followed_result = std::unexpected(
      fsm_localisation::MatchError::no_reference_yet);
  std::expected<fsm_localisation::MatchResult, fsm_localisation::MatchError>
    stalled_result = followed_result;
  for (const auto& scan : scans)
  {
    followed_result = predicted.process(scan);
    stalled_result = stalled.process(scan);
  }

  ASSERT_TRUE(followed_result.has_value());
  ASSERT_TRUE(stalled_result.has_value());
  EXPECT_GT(stalled_result->translation_criterion,
    followed_result->translation_criterion);
}

/**
 * @brief A match started from the wheel odometry follows a sensor that has
 * moved further from the keyframe than a match started at rest can reach.
 * The wheel motion given is the truth between consecutive scans, and the
 * keyframe is never renewed, as in the previous-motion test above.
 */
TEST(Keyframes, StartingFromTheWheelOdometryFollowsAFarKeyframe)
{
  const auto scans = readScans("pure_translation_scans.csv");
  const auto truth = readTruth("pure_translation_truth.csv");
  ASSERT_EQ(scans.size(), truth.size());

  fsm_localisation::Parameters parameters = keyframeParameters(1.0, 1.0);
  parameters.start_from_wheel_odometry = true;
  fsm_localisation::Matcher wheeled(parameters);

  static_cast<void>(wheeled.process(scans.front()));
  for (std::size_t s = 1; s < scans.size(); s++)
    static_cast<void>(
      wheeled.process(scans[s], relative(truth[s - 1], truth[s])));

  const fsm_localisation::Pose last = wheeled.accumulatedPose();
  const fsm_localisation::Pose expected =
    relative(truth.front(), truth.back());

  EXPECT_NEAR(last.x, expected.x, kPositionTolerance);
  EXPECT_NEAR(last.y, expected.y, kPositionTolerance);
}

/**
 * @brief A match that starts far outside the outline of the keyframe is
 * refused and leaves the trajectory as it was, and the next match starts from
 * the last pose.
 * The refused scan comes 2000 s after a motion of 0.5 m/s, so its start lies
 * a kilometre outside the room of the fixture. The expected last pose is that
 * of a matcher that never starts from the previous motion.
 */
TEST(Keyframes, AMatchStartedOutsideTheKeyframeIsRefused)
{
  const auto scans = readScans("pure_translation_scans.csv");

  fsm_localisation::Matcher predicted(predictedParameters(0.0, 0.0));
  static_cast<void>(predicted.process(scans.at(0), std::nullopt, 0.0));
  static_cast<void>(
    predicted.process(scans.at(1), std::nullopt, kScanPeriod));
  const fsm_localisation::Pose before = predicted.accumulatedPose();

  const auto refused =
    predicted.process(scans.at(2), std::nullopt, kLongPause);
  ASSERT_FALSE(refused.has_value());
  EXPECT_EQ(refused.error(),
    fsm_localisation::MatchError::start_outside_reference);
  expectSamePose(predicted.accumulatedPose(), before);

  const auto accepted =
    predicted.process(scans.at(3), std::nullopt, kLongPause + kScanPeriod);
  ASSERT_TRUE(accepted.has_value());

  fsm_localisation::Matcher unpredicted(keyframeParameters(0.0, 0.0));
  expectSamePose(accepted->accumulated,
    fedThrough(unpredicted, scans, {0, 1, 3}));
}

/**
 * @brief When the last pose lies outside the keyframe, so that no match can
 * start there, one scan is lost and the scans after it get poses.
 * The keyframe sees walls 0.5 m away on all sides. The next scan sees 3 m on
 * one side, and its match ends outside those walls. With both bounds at zero
 * no start is drawn at random. The later scans equal the keyframe, so their
 * expected pose is that of the keyframe. The second of them comes after a gap,
 * over which the motion back to the keyframe would lead out of it again.
 */
TEST(Keyframes, ALastPoseOutsideTheKeyframeDoesNotStopTheOdometry)
{
  const std::vector<double> niche(kNicheRays, kNicheRange);
  std::vector<double> opened(kNicheRays, kNicheRange + 0.1);
  std::fill(opened.begin() + kNicheRays / 2, opened.end(), kOpenRange);

  fsm_localisation::Parameters parameters = predictedParameters(10.0, 10.0);
  parameters.xy_bound = 0.0;
  parameters.t_bound = 0.0;
  fsm_localisation::Matcher matcher(parameters);
  static_cast<void>(matcher.process(niche, std::nullopt, 0.0));

  ASSERT_TRUE(matcher.process(opened, std::nullopt, kScanPeriod).has_value());
  const fsm_localisation::Pose outside = matcher.accumulatedPose();
  ASSERT_GT(std::hypot(outside.x, outside.y), kNicheRange);

  EXPECT_FALSE(
    matcher.process(niche, std::nullopt, 2.0 * kScanPeriod).has_value());

  for (const double periods : {3.0, 5.0, 6.0})
  {
    SCOPED_TRACE(periods);
    ASSERT_TRUE(
      matcher.process(niche, std::nullopt, periods * kScanPeriod).has_value());
    const fsm_localisation::Pose found = matcher.accumulatedPose();
    EXPECT_NEAR(found.x, 0.0, kPositionTolerance);
    EXPECT_NEAR(found.y, 0.0, kPositionTolerance);
  }
}

/**
 * @brief After the previous motion is forgotten, the next match starts from
 * the last pose.
 * The expected pose is that of a matcher that never starts from the previous
 * motion.
 */
TEST(Keyframes, AForgottenMotionIsNotContinued)
{
  const auto scans = readScans("pure_translation_scans.csv");

  fsm_localisation::Matcher predicted(predictedParameters(0.0, 0.0));
  static_cast<void>(predicted.process(scans.at(0), std::nullopt, 0.0));
  static_cast<void>(
    predicted.process(scans.at(1), std::nullopt, kScanPeriod));
  predicted.forgetMotion();
  EXPECT_TRUE(
    predicted.process(scans.at(2), std::nullopt, kLongPause).has_value());

  fsm_localisation::Matcher unpredicted(keyframeParameters(0.0, 0.0));
  expectSamePose(predicted.accumulatedPose(),
    fedThrough(unpredicted, scans, {0, 1, 2}));
}

/**
 * @brief A scan whose match has no result from the wheel odometry's motion is
 * matched once more without it, and the result says so. The next match starts
 * from the wheels again.
 * The wheel motion given for the second scan is far longer than the room of
 * the fixture, and that for the third is the truth. The expected poses are
 * those of a matcher that is given no wheel motion for the second scan.
 */
TEST(Keyframes, AWheelStartOutsideTheKeyframeIsMatchedWithoutTheWheels)
{
  const auto scans = readScans("pure_translation_scans.csv");
  const auto truth = readTruth("pure_translation_truth.csv");
  const fsm_localisation::Pose jump{kFarOutsideTheFixture, 0.0, 0.0};
  const fsm_localisation::Pose step = relative(truth.at(1), truth.at(2));

  fsm_localisation::Parameters parameters = keyframeParameters(0.0, 0.0);
  parameters.start_from_wheel_odometry = true;
  fsm_localisation::Matcher jumping(parameters);
  fsm_localisation::Matcher steady(parameters);
  static_cast<void>(jumping.process(scans.at(0)));
  static_cast<void>(steady.process(scans.at(0)));

  const auto at_the_jump = jumping.process(scans.at(1), jump);
  const auto without_wheels = steady.process(scans.at(1));
  ASSERT_TRUE(at_the_jump.has_value());
  ASSERT_TRUE(without_wheels.has_value());
  expectSamePose(at_the_jump->accumulated, without_wheels->accumulated);
  EXPECT_TRUE(at_the_jump->wheels_left_out);
  EXPECT_FALSE(without_wheels->wheels_left_out);

  const auto after_the_jump = jumping.process(scans.at(2), step);
  const auto with_wheels = steady.process(scans.at(2), step);
  ASSERT_TRUE(after_the_jump.has_value());
  ASSERT_TRUE(with_wheels.has_value());
  expectSamePose(after_the_jump->accumulated, with_wheels->accumulated);
  EXPECT_FALSE(after_the_jump->wheels_left_out);
}

/**
 * @brief When neither the wheels nor the previous motion lead to a start
 * inside the keyframe the scan is refused, and the next scan is matched.
 * The wheels go on jumping, and the pause makes the previous motion as long.
 */
TEST(Keyframes, AScanThatNeitherStartReachesIsRefusedOnce)
{
  const auto scans = readScans("pure_translation_scans.csv");
  const fsm_localisation::Pose jump{kFarOutsideTheFixture, 0.0, 0.0};

  fsm_localisation::Parameters parameters = predictedParameters(0.0, 0.0);
  parameters.start_from_wheel_odometry = true;
  fsm_localisation::Matcher matcher(parameters);
  static_cast<void>(matcher.process(scans.at(0), std::nullopt, 0.0));
  static_cast<void>(
    matcher.process(scans.at(1), std::nullopt, kScanPeriod));

  const auto refused = matcher.process(scans.at(2), jump, kLongPause);
  ASSERT_FALSE(refused.has_value());
  EXPECT_EQ(refused.error(),
    fsm_localisation::MatchError::start_outside_reference);

  EXPECT_TRUE(
    matcher.process(scans.at(3), jump, kLongPause + kScanPeriod).has_value());
}

/**
 * @brief With the wheel start on and no wheel motion given, a match starts
 * as the other settings say, so the poses equal those with it off.
 */
TEST(Keyframes, WithoutAWheelMotionTheWheelStartChangesNothing)
{
  const auto scans = readScans("pure_translation_scans.csv");

  std::vector<std::size_t> every(scans.size());
  for (std::size_t s = 0; s < every.size(); s++)
    every[s] = s;

  fsm_localisation::Parameters parameters = predictedParameters(1.0, 1.0);
  parameters.start_from_wheel_odometry = true;
  fsm_localisation::Matcher wheeled(parameters);
  fsm_localisation::Matcher predicted(predictedParameters(1.0, 1.0));

  expectSamePose(fedThrough(wheeled, scans, every),
    fedThrough(predicted, scans, every));
}
