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

#include <bit>
#include <cstdint>
#include <string>
#include <vector>

#include "fsm_localisation/fsm_localisation.hpp"

namespace
{
constexpr std::uint64_t kPositiveInfinityBits = 0x7FF0000000000000ULL;
constexpr std::uint64_t kQuietNotANumberBits = 0x7FF8000000000000ULL;

constexpr double kZeroHalfWidth = 0.0;
constexpr double kNegativeHalfWidth = -0.2;

bool mentions(const std::string& message, const std::string& setting)
{
  return message.find(setting) != std::string::npos;
}

/** @brief One of the two settings of the largest uncertainty. */
struct LargestUncertainty
{
  std::string name;
  double fsm_localisation::Parameters::* field;
};

const std::vector<LargestUncertainty> kLargestUncertainties{
  {"max_uncertainty_xy", &fsm_localisation::Parameters::max_uncertainty_xy},
  {"max_uncertainty_t", &fsm_localisation::Parameters::max_uncertainty_t}};

/**
 * @brief Checks that `value` in each setting of the largest uncertainty is
 * refused with a sentence naming that setting and holding `value_text`.
 */
void expectEachLargestUncertaintyRefuses(const double value,
  const std::string& value_text)
{
  for (const LargestUncertainty& setting : kLargestUncertainties)
  {
    SCOPED_TRACE(setting.name);
    fsm_localisation::Parameters parameters;
    parameters.*setting.field = value;

    const std::string problem = fsm_localisation::validate(parameters);

    EXPECT_TRUE(mentions(problem, setting.name)) << problem;
    EXPECT_TRUE(mentions(problem, value_text)) << problem;
  }
}

}

TEST(ParameterValidation, TheDefaultsAreAccepted)
{
  EXPECT_EQ(fsm_localisation::validate(fsm_localisation::Parameters{}), std::string{});
}

TEST(ParameterValidation, AScanSizeOfZeroIsAcceptedAndMeansMatchWhole)
{
  fsm_localisation::Parameters parameters;
  parameters.size_scan = 0;

  EXPECT_EQ(fsm_localisation::validate(parameters), std::string{});
}

TEST(ParameterValidation, ZeroIterationsAreRefused)
{
  fsm_localisation::Parameters parameters;
  parameters.num_iterations = 0;

  const std::string problem = fsm_localisation::validate(parameters);

  EXPECT_FALSE(problem.empty());
  EXPECT_TRUE(mentions(problem, "num_iterations")) << problem;
}

TEST(ParameterValidation, ANegativePositionBoundIsRefused)
{
  fsm_localisation::Parameters parameters;
  parameters.xy_bound = -0.2;

  const std::string problem = fsm_localisation::validate(parameters);

  EXPECT_FALSE(problem.empty());
  EXPECT_TRUE(mentions(problem, "xy_bound")) << problem;
  EXPECT_TRUE(mentions(problem, "-0.2")) << problem;
}

TEST(ParameterValidation, ANegativeOrientationBoundIsRefused)
{
  fsm_localisation::Parameters parameters;
  parameters.t_bound = -0.5;

  const std::string problem = fsm_localisation::validate(parameters);

  EXPECT_FALSE(problem.empty());
  EXPECT_TRUE(mentions(problem, "t_bound")) << problem;
  EXPECT_TRUE(mentions(problem, "-0.5")) << problem;
}

TEST(ParameterValidation, APositionBoundThatIsNotANumberIsRefused)
{
  fsm_localisation::Parameters parameters;
  parameters.xy_bound = std::bit_cast<double>(kQuietNotANumberBits);

  ASSERT_EQ(std::bit_cast<std::uint64_t>(parameters.xy_bound),
    kQuietNotANumberBits);

  const std::string problem = fsm_localisation::validate(parameters);

  EXPECT_FALSE(problem.empty());
  EXPECT_TRUE(mentions(problem, "xy_bound")) << problem;
  EXPECT_TRUE(mentions(problem, "nan")) << problem;
}

TEST(ParameterValidation, AnOrientationBoundThatIsNotANumberIsRefused)
{
  fsm_localisation::Parameters parameters;
  parameters.t_bound = std::bit_cast<double>(kQuietNotANumberBits);

  ASSERT_EQ(std::bit_cast<std::uint64_t>(parameters.t_bound),
    kQuietNotANumberBits);

  const std::string problem = fsm_localisation::validate(parameters);

  EXPECT_FALSE(problem.empty());
  EXPECT_TRUE(mentions(problem, "t_bound")) << problem;
  EXPECT_TRUE(mentions(problem, "nan")) << problem;
}

TEST(ParameterValidation, AnInfinitePositionBoundIsRefused)
{
  fsm_localisation::Parameters parameters;
  parameters.xy_bound = std::bit_cast<double>(kPositiveInfinityBits);

  ASSERT_EQ(std::bit_cast<std::uint64_t>(parameters.xy_bound),
    kPositiveInfinityBits);

  const std::string problem = fsm_localisation::validate(parameters);

  EXPECT_FALSE(problem.empty());
  EXPECT_TRUE(mentions(problem, "xy_bound")) << problem;
  EXPECT_TRUE(mentions(problem, "inf")) << problem;
}

TEST(ParameterValidation, AnInfiniteOrientationBoundIsRefused)
{
  fsm_localisation::Parameters parameters;
  parameters.t_bound = std::bit_cast<double>(kPositiveInfinityBits);

  ASSERT_EQ(std::bit_cast<std::uint64_t>(parameters.t_bound),
    kPositiveInfinityBits);

  const std::string problem = fsm_localisation::validate(parameters);

  EXPECT_FALSE(problem.empty());
  EXPECT_TRUE(mentions(problem, "t_bound")) << problem;
  EXPECT_TRUE(mentions(problem, "inf")) << problem;
}

TEST(ParameterValidation, BoundsOfExactlyZeroAreAllowed)
{
  fsm_localisation::Parameters parameters;
  parameters.xy_bound = 0.0;
  parameters.t_bound = 0.0;

  EXPECT_EQ(fsm_localisation::validate(parameters), std::string{});
}

/**
 * @brief A largest uncertainty of zero, which would claim certainty, is
 * refused for each setting, the value being the boundary of spec R14.
 */
TEST(ParameterValidation, ALargestUncertaintyOfZeroIsRefused)
{
  expectEachLargestUncertaintyRefuses(kZeroHalfWidth, "0.0");
}

/**
 * @brief A negative largest uncertainty is refused for each setting, the
 * value chosen below the zero of spec R14.
 */
TEST(ParameterValidation, ANegativeLargestUncertaintyIsRefused)
{
  expectEachLargestUncertaintyRefuses(kNegativeHalfWidth, "-0.2");
}

/**
 * @brief A largest uncertainty that is not a number is refused for each
 * setting, the value being the quiet NaN of IEEE 754.
 */
TEST(ParameterValidation, ALargestUncertaintyThatIsNotANumberIsRefused)
{
  expectEachLargestUncertaintyRefuses(
    std::bit_cast<double>(kQuietNotANumberBits), "nan");
}

/**
 * @brief An infinite largest uncertainty is refused for each setting, the
 * value being the positive infinity of IEEE 754.
 */
TEST(ParameterValidation, AnInfiniteLargestUncertaintyIsRefused)
{
  expectEachLargestUncertaintyRefuses(
    std::bit_cast<double>(kPositiveInfinityBits), "inf");
}

TEST(ParameterValidation, ACounterLimitOfZeroIsRefused)
{
  fsm_localisation::Parameters parameters;
  parameters.max_counter = 0;

  const std::string problem = fsm_localisation::validate(parameters);

  EXPECT_FALSE(problem.empty());
  EXPECT_TRUE(mentions(problem, "max_counter")) << problem;
}

TEST(ParameterValidation, AnInvertedMagnificationRangeIsRefused)
{
  fsm_localisation::Parameters parameters;
  parameters.min_magnification_size = 3;
  parameters.max_magnification_size = 1;

  const std::string problem = fsm_localisation::validate(parameters);

  EXPECT_FALSE(problem.empty());
  EXPECT_TRUE(mentions(problem, "max_magnification_size")) << problem;
  EXPECT_TRUE(mentions(problem, "min_magnification_size")) << problem;
}

TEST(ParameterValidation, AMagnificationRangeOfOneLevelIsAllowed)
{
  fsm_localisation::Parameters parameters;
  parameters.min_magnification_size = 2;
  parameters.max_magnification_size = 2;

  EXPECT_EQ(fsm_localisation::validate(parameters), std::string{});
}

TEST(ParameterValidation, ForbiddingRecoveryIsAllowed)
{
  fsm_localisation::Parameters parameters;
  parameters.max_recoveries = 0;

  EXPECT_EQ(fsm_localisation::validate(parameters), std::string{});
}

TEST(ParameterValidation, EitherRaySearchIsAcceptedByName)
{
  fsm_localisation::Parameters parameters;

  parameters.ray_search = "angular";
  EXPECT_EQ(fsm_localisation::validate(parameters), std::string{});

  parameters.ray_search = "windowed";
  EXPECT_EQ(fsm_localisation::validate(parameters), std::string{});
}

TEST(ParameterValidation, AnUnknownRaySearchIsRefused)
{
  fsm_localisation::Parameters parameters;
  parameters.ray_search = "Angular";

  const std::string problem = fsm_localisation::validate(parameters);

  EXPECT_TRUE(mentions(problem, "ray_search")) << problem;
  EXPECT_TRUE(mentions(problem, "Angular")) << problem;
}

TEST(ParameterValidation, AnOccupancyThresholdOutsideAPercentageIsRefused)
{
  fsm_localisation::Parameters parameters;

  parameters.occupancy_threshold = -1;

  std::string problem = fsm_localisation::validate(parameters);

  EXPECT_TRUE(mentions(problem, "occupancy_threshold")) << problem;
  EXPECT_TRUE(mentions(problem, "-1")) << problem;

  parameters.occupancy_threshold = 101;

  problem = fsm_localisation::validate(parameters);

  EXPECT_TRUE(mentions(problem, "occupancy_threshold")) << problem;
  EXPECT_TRUE(mentions(problem, "101")) << problem;
}

TEST(ParameterValidation, AnOccupancyThresholdAtEitherEndOfThePercentageIsAllowed)
{
  fsm_localisation::Parameters parameters;

  parameters.occupancy_threshold = 0;
  EXPECT_EQ(fsm_localisation::validate(parameters), std::string{});

  parameters.occupancy_threshold = 100;
  EXPECT_EQ(fsm_localisation::validate(parameters), std::string{});
}

TEST(ParameterValidation, TheFirstProblemIsTheOneReported)
{
  fsm_localisation::Parameters parameters;
  parameters.num_iterations = 0;
  parameters.max_counter = 0;

  const std::string problem = fsm_localisation::validate(parameters);

  EXPECT_TRUE(mentions(problem, "num_iterations")) << problem;
  EXPECT_FALSE(mentions(problem, "max_counter")) << problem;
}

int main(int argc, char** argv)
{
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
