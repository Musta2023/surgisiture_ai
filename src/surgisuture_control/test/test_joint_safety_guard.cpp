#include <gtest/gtest.h>

#include <cmath>
#include <limits>
#include <vector>

#include "surgisuture_control/joint_safety_guard.hpp"

using surgisuture::control::JointLimitConfig;
using surgisuture::control::JointSafetyGuard;

namespace
{
std::vector<JointLimitConfig> make_test_limits()
{
  return {
    {"joint_1", -1.5, 1.5, 1.0},
    {"joint_2", -1.0, 1.0, 0.5},
  };
}
}  // namespace

TEST(JointSafetyGuardTest, StartsDisarmedAndRequiresOperatorConfirmation)
{
  JointSafetyGuard guard(make_test_limits());
  EXPECT_FALSE(guard.is_armed());
  EXPECT_FALSE(guard.arm(false));
  EXPECT_FALSE(guard.is_armed());

  auto res = guard.filter_command({0.1, 0.1}, {0.0, 0.0}, 0.02);
  EXPECT_FALSE(res.accepted);

  EXPECT_TRUE(guard.arm(true));
  EXPECT_TRUE(guard.is_armed());
}

TEST(JointSafetyGuardTest, EnforcesPositionAndVelocityLimits)
{
  JointSafetyGuard guard(make_test_limits());
  ASSERT_TRUE(guard.arm(true));

  // dt = 0.1 s -> max_delta = [0.10, 0.05]
  auto res = guard.filter_command({5.0, -5.0}, {0.0, 0.0}, 0.1);
  ASSERT_TRUE(res.accepted);
  ASSERT_EQ(res.safe_positions.size(), 2U);
  EXPECT_NEAR(res.safe_positions[0], 0.10, 1e-9);
  EXPECT_NEAR(res.safe_positions[1], -0.05, 1e-9);
}

TEST(JointSafetyGuardTest, RejectsNaNAndLatchesEStop)
{
  JointSafetyGuard guard(make_test_limits());
  ASSERT_TRUE(guard.arm(true));

  const double nan = std::numeric_limits<double>::quiet_NaN();
  auto bad = guard.filter_command({nan, 0.0}, {0.0, 0.0}, 0.02);
  EXPECT_FALSE(bad.accepted);

  guard.engage_estop("test fault");
  EXPECT_TRUE(guard.is_estop_active());
  EXPECT_FALSE(guard.is_armed());
  EXPECT_FALSE(guard.arm(true));

  auto blocked = guard.filter_command({0.0, 0.0}, {0.0, 0.0}, 0.02);
  EXPECT_FALSE(blocked.accepted);

  EXPECT_TRUE(guard.reset_estop());
  EXPECT_FALSE(guard.is_estop_active());
  EXPECT_TRUE(guard.arm(true));
}

TEST(JointSafetyGuardTest, EnforcesFourDofCanonicalOrderingAndRejectsSixDofVectors)
{
  // Canonical SURGISUTURE AI 4-DOF arm ordering: [joint_1, joint_2, joint_3, joint_6]
  // (joint_4 and joint_5 permanently removed; gripper controlled independently).
  const std::vector<JointLimitConfig> four_dof_limits = {
    {"joint_1", -2.96706, 2.96706, 1.0},
    {"joint_2", -1.91986, 1.91986, 0.8},
    {"joint_3", -2.35619, 2.35619, 0.8},
    {"joint_6", -3.14159, 3.14159, 1.0},
  };
  JointSafetyGuard guard(four_dof_limits);
  ASSERT_TRUE(guard.arm(true));

  // Reject legacy 6-DOF command vector explicitly
  auto legacy_six = guard.filter_command(
    {0.1, 0.2, 0.3, 0.0, 0.0, 0.4},
    {0.0, 0.0, 0.0, 0.0, 0.0, 0.0},
    0.02);
  EXPECT_FALSE(legacy_six.accepted);

  // Accept canonical 4-DOF vector and clamp per-step velocity
  auto res = guard.filter_command(
    {1.0, -1.0, 0.5, -2.0},
    {0.0, 0.0, 0.0, 0.0},
    0.1);
  ASSERT_TRUE(res.accepted);
  ASSERT_EQ(res.safe_positions.size(), 4U);
  EXPECT_NEAR(res.safe_positions[0], 0.10, 1e-9);
  EXPECT_NEAR(res.safe_positions[1], -0.08, 1e-9);
  EXPECT_NEAR(res.safe_positions[2], 0.08, 1e-9);
  EXPECT_NEAR(res.safe_positions[3], -0.10, 1e-9);
}
