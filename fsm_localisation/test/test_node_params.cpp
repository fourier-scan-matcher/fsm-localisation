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
 * @brief What the node refuses to start with, and what it starts with anyway.
 * @details
 * The refusals that can be decided before any message arrives are decided in
 * the constructor, so the node either comes up usable or does not come up. This
 * file constructs the node directly with parameter overrides rather than
 * launching it, which is what makes each case one line of setup and its
 * outcome a thrown exception rather than a log line somebody has to read.
 * **The load bearing property here is that only the running mode's settings are
 * read.** One configuration file is meant to serve both modes, so it will
 * always carry settings for the mode that is not running, and those must not be
 * able to stop the node. Every refusal below therefore comes with its mirror:
 * the same nonsense value, under the other mode, starting cleanly.
 */

#include <gtest/gtest.h>

#include <chrono>
#include <exception>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

#include <rclcpp/rclcpp.hpp>

#include "fsm_localisation/fsm_localisation_interface.hpp"

namespace
{
using fsm_localisation::Interface;

constexpr std::chrono::milliseconds kNodeLifetime{50};

rclcpp::NodeOptions optionsWith(
  const std::vector<rclcpp::Parameter>& overrides)
{
  rclcpp::NodeOptions options;
  options.parameter_overrides(overrides);
  return options;
}

rclcpp::NodeOptions inOdometryModeWith(
  const std::vector<rclcpp::Parameter>& overrides)
{
  std::vector<rclcpp::Parameter> all{rclcpp::Parameter("mode", "odometry")};
  all.insert(all.end(), overrides.begin(), overrides.end());
  return optionsWith(all);
}

rclcpp::NodeOptions inAmeliorationModeWith(
  const std::vector<rclcpp::Parameter>& overrides)
{
  std::vector<rclcpp::Parameter> all{rclcpp::Parameter("mode", "amelioration")};
  all.insert(all.end(), overrides.begin(), overrides.end());
  return optionsWith(all);
}

/**
 * @brief Make a node and destroy it a moment later.
 * A node that reads the transform tree starts a thread for it. With `tf2_ros`
 * 0.45.10 the node hangs when it is destroyed before that thread runs, which
 * only a test does.
 */
void startAndStop(const rclcpp::NodeOptions& options)
{
  const Interface node{options};
  std::this_thread::sleep_for(kNodeLifetime);
}

}

TEST(NodeParameters, AnAbsentModeIsRefused)
{
  EXPECT_THROW(Interface{optionsWith({})}, std::invalid_argument);
}

TEST(NodeParameters, AnUnrecognisedModeIsRefused)
{
  EXPECT_THROW(
    Interface{optionsWith({rclcpp::Parameter("mode", "localisation")})},
    std::invalid_argument);
}

TEST(NodeParameters, EitherModeStartsFromItsDefaults)
{
  EXPECT_NO_THROW(startAndStop(inOdometryModeWith({})));
  EXPECT_NO_THROW(startAndStop(inAmeliorationModeWith({})));
}

TEST(NodeParameters, TheIdleModesSettingsCannotStopTheNode)
{
  EXPECT_NO_THROW(startAndStop(inOdometryModeWith({
        rclcpp::Parameter("map_scan_method", "nonsense"),
        rclcpp::Parameter("occupancy_threshold", 900),
        rclcpp::Parameter("tf_lookup_timeout", -1.0),
        rclcpp::Parameter("map_topic", ""),
        rclcpp::Parameter("robot_frame_id", "/leading_slash")})));

  EXPECT_NO_THROW(startAndStop(inAmeliorationModeWith({
        rclcpp::Parameter("lo_topic", ""),
        rclcpp::Parameter("path_estimate_topic", ""),
        rclcpp::Parameter("initial_pose_topic", ""),
        rclcpp::Parameter("keyframe_distance", -0.1)})));
}

TEST(NodeParameters, AnOccupancyThresholdOutsideAPercentageIsRefused)
{
  EXPECT_THROW(
    Interface{inAmeliorationModeWith({
        rclcpp::Parameter("occupancy_threshold", 101)})},
    std::invalid_argument);

  EXPECT_THROW(
    Interface{inAmeliorationModeWith({
        rclcpp::Parameter("occupancy_threshold", -1)})},
    std::invalid_argument);
}

TEST(NodeParameters, AnUnrecognisedCastingMethodIsRefused)
{
  EXPECT_THROW(
    Interface{inAmeliorationModeWith({
        rclcpp::Parameter("map_scan_method", "raymarching")})},
    std::invalid_argument);
}

TEST(NodeParameters, ANegativeTransformTimeoutIsRefused)
{
  EXPECT_THROW(
    Interface{inAmeliorationModeWith({
        rclcpp::Parameter("tf_lookup_timeout", -0.1)})},
    std::invalid_argument);

  EXPECT_NO_THROW(
    startAndStop(inAmeliorationModeWith({
        rclcpp::Parameter("tf_lookup_timeout", 0.0)})));
}

TEST(NodeParameters, AnEmptyRequiredTopicIsRefused)
{
  EXPECT_THROW(
    Interface{inOdometryModeWith({rclcpp::Parameter("lo_topic", "")})},
    std::invalid_argument);

  EXPECT_THROW(
    Interface{inAmeliorationModeWith({rclcpp::Parameter("map_topic", "")})},
    std::invalid_argument);

  EXPECT_THROW(
    Interface{inAmeliorationModeWith({
        rclcpp::Parameter("pose_estimate_input_topic", "")})},
    std::invalid_argument);
}

/**
 * @brief A name that no topic can have is refused at start for every topic of
 * the running mode, also for one that the node reads only later, and the
 * refusal names the parameter.
 */
TEST(NodeParameters, AnUnusableTopicNameIsRefused)
{
  const auto expectRefusal = [](const auto& inMode, const std::string& name)
  {
    for (const std::string unusable : {"bad-topic", "{nope}/x"})
    {
      try
      {
        const Interface node{inMode({rclcpp::Parameter(name, unusable)})};
        ADD_FAILURE() << name << " was accepted as " << unusable;
      }
      catch (const std::exception& refusal)
      {
        EXPECT_NE(std::string(refusal.what()).find(name), std::string::npos)
          << refusal.what();
      }
    }
  };

  for (const std::string name :
    {"scan_topic", "initial_pose_topic", "pose_estimate_topic",
      "path_estimate_topic", "lo_topic"})
    expectRefusal(inOdometryModeWith, name);

  for (const std::string name :
    {"scan_topic", "map_topic", "pose_estimate_input_topic",
      "pose_estimate_topic", "map_scan_topic"})
    expectRefusal(inAmeliorationModeWith, name);
}

TEST(NodeParameters, AnEmptyMapScanTopicMeansNoMapScan)
{
  EXPECT_NO_THROW(
    startAndStop(inAmeliorationModeWith({
        rclcpp::Parameter("map_scan_topic", "")})));
}

TEST(NodeParameters, AFrameNameBeginningWithASlashIsRefused)
{
  EXPECT_THROW(
    Interface{inAmeliorationModeWith({
        rclcpp::Parameter("robot_frame_id", "/base_footprint")})},
    std::invalid_argument);

  EXPECT_THROW(
    Interface{inAmeliorationModeWith({
        rclcpp::Parameter("estimate_frame_id", "")})},
    std::invalid_argument);
}

TEST(NodeParameters, TheMatchersOwnRefusalsStillHoldInBothModes)
{
  EXPECT_THROW(
    Interface{inOdometryModeWith({rclcpp::Parameter("num_iterations", 0)})},
    std::invalid_argument);

  EXPECT_THROW(
    Interface{inAmeliorationModeWith({rclcpp::Parameter("num_iterations", 0)})},
    std::invalid_argument);

  EXPECT_THROW(
    Interface{inAmeliorationModeWith({rclcpp::Parameter("ray_search", "near")})},
    std::invalid_argument);
}

/**
 * @brief A keyframe distance that the matcher's own `validate` refuses stops a
 * node in odometry mode.
 */
TEST(NodeParameters, ANegativeKeyframeDistanceIsRefusedInOdometryMode)
{
  EXPECT_THROW(
    Interface{inOdometryModeWith({
        rclcpp::Parameter("keyframe_distance", -0.1)})},
    std::invalid_argument);
}

int main(int argc, char** argv)
{
  testing::InitGoogleTest(&argc, argv);
  rclcpp::init(argc, argv);
  const int result = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return result;
}
