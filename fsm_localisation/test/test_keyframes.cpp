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

#include <cmath>
#include <fstream>
#include <string>
#include <vector>

#include "fsm_localisation/fsm_localisation.hpp"

namespace
{
const double kExact = 1e-12;

const unsigned int kSeed = 20261213U;

const double kStepDistance = 0.05;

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
