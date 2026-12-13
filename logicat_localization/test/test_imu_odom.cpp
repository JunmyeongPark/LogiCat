// ImuOdom (core.hpp): gyro heading with the bias learned while the wheels stand still.
#include <gtest/gtest.h>

#include <cmath>

#include "logicat_localization/core.hpp"

namespace ll = logicat_localization;

namespace
{

// Gyro 100 Hz with a constant bias, wheels 20 Hz. The robot stands still, turns `turn` rad in place at `rate`
// (trapezoid ramps of 0.3 s), then stands still again. The wheel samples say "moving" only from `wheel_lag` s after the
// turn starts until `wheel_lag` s before it ends (the last wheel sample was late at the start, early at the end:
// what the Wi-Fi did to the real /odom). Returns the gyro heading change from before to after the turn.
double turn_in_place(ll::ImuOdom & o, double turn, double rate, double bias, double wheel_lag)
{
  const double ramp = 0.3;
  const double t_turn = 3.0;                          // still before
  const double cruise = std::fabs(turn) / rate - ramp;   // area of the trapezoid = turn
  const double t_end = t_turn + 2 * ramp + cruise;
  const double sign = turn >= 0 ? 1.0 : -1.0;
  const auto w_at = [&](double t) {
      if (t <= t_turn || t >= t_end) {return 0.0;}
      const double a = t - t_turn, b = t_end - t;
      return sign * rate * std::min({1.0, a / ramp, b / ramp});
    };
  double yaw_wheel = 0.0;
  double yaw_before = 0.0;
  bool have_before = false;
  for (int k = 0; k <= 1000; ++k) {            // 10 s at 100 Hz
    const double t = k * 0.01;
    o.imu(t, w_at(t) + bias);
    if (k % 5 == 0) {                         // wheels at 20 Hz
      yaw_wheel += w_at(t) * 0.05;
      const bool moving = t > t_turn + wheel_lag && t < t_end - wheel_lag;
      o.wheel_step(t, 0.0, 0.0, yaw_wheel, 0.0, moving ? w_at(t) : 0.0);
      if (!have_before && t >= t_turn - 0.05 && o.ready()) {
        yaw_before = o.yaw();
        have_before = true;
      }
    }
  }
  EXPECT_TRUE(have_before);
  return o.yaw() - yaw_before + (o.yaw() - yaw_before < -M_PI ? 2 * M_PI : 0.0);
}

}  // namespace

TEST(ImuOdom, LateWheelStillnessDoesNotEatTheTurn)
{
  ll::ImuOdom o;   // defaults: bias_hold 0.5 s, bias_max_rate 0.02 rad/s
  const double d = turn_in_place(o, M_PI / 2, 0.56, 0.003, 0.15);
  EXPECT_NEAR(d, M_PI / 2, 0.01) << d * 180 / M_PI << " deg";   // within 0.6 deg
  ASSERT_TRUE(o.bias());
  EXPECT_NEAR(*o.bias(), 0.003, 0.001);
}

TEST(ImuOdom, BothTurnDirections)
{
  ll::ImuOdom a;
  EXPECT_NEAR(turn_in_place(a, 2.0, 0.56, -0.002, 0.15), 2.0, 0.01);
  ll::ImuOdom b;
  EXPECT_NEAR(turn_in_place(b, -2.0, 0.56, -0.002, 0.15), -2.0, 0.01);
}

// The old gating (bias updated whenever the last wheel sample said still, any rate): the same turn lost degrees.
TEST(ImuOdom, OldGatingLostPartOfTheTurn)
{
  ll::ImuOdom old(2.0, 1.0, 0.002, 0.005, 0.01, 0.0, 1e9);   // no hold, no rate limit = the old behaviour
  const double d = turn_in_place(old, M_PI / 2, 0.56, 0.003, 0.15);
  EXPECT_LT(d, M_PI / 2 - 0.02) << d * 180 / M_PI << " deg";   // more than 1 deg short
}

// ---- FlipGuard -------------------------------------------------------------------------------------------------

TEST(FlipGuard, SmallCorrectionsAreTaken)
{
  ll::FlipGuard g;
  EXPECT_FALSE(g.step({1.0, 0.0, 0.0}, {0.0, 0.0, 0.0}));
  // odom moved 0.3 m forward, AMCL says 0.35 m (a 5 cm correction)
  EXPECT_FALSE(g.step({1.35, 0.02, 0.05}, {0.3, 0.0, 0.0}));
  EXPECT_NEAR(g.last_error_xy, 0.054, 0.01);
  EXPECT_EQ(g.jumps, 0);
}

TEST(FlipGuard, MirrorJumpIsPutBackAfterTwoUpdates)
{
  ll::FlipGuard g;
  // robot at (0.75, 1.2) facing +y; odom frame turned 90 deg against the map
  g.step({0.75, 1.20, M_PI / 2}, {0.0, 0.0, 0.0});
  const ll::Pose2 odom{0.10, 0.0, 0.0};                 // 0.1 m forward in odom = +y in the map
  const ll::Pose2 mirror{0.57, 0.18, -M_PI / 2};        // AMCL at the half-turn mirror pose
  EXPECT_FALSE(g.step(mirror, odom));                   // first odd update: wait
  const auto back = g.step(mirror, odom);
  ASSERT_TRUE(back);
  EXPECT_NEAR(back->x, 0.75, 1e-9);
  EXPECT_NEAR(back->y, 1.30, 1e-9);
  EXPECT_NEAR(back->yaw, M_PI / 2, 1e-9);
  EXPECT_EQ(g.jumps, 1);
  // AMCL follows the correction: taken again
  EXPECT_FALSE(g.step({0.76, 1.31, M_PI / 2}, odom));
}

TEST(FlipGuard, OneOddUpdateThenBackIsNoJump)
{
  ll::FlipGuard g;
  g.step({0.0, 0.0, 0.0}, {0.0, 0.0, 0.0});
  EXPECT_FALSE(g.step({1.0, 0.0, 0.0}, {0.0, 0.0, 0.0}));   // 1 m off once
  EXPECT_FALSE(g.step({0.02, 0.0, 0.0}, {0.0, 0.0, 0.0}));  // back: fine, counter cleared
  EXPECT_FALSE(g.step({1.0, 0.0, 0.0}, {0.0, 0.0, 0.0}));   // odd once more: still only 1 in a row
  EXPECT_EQ(g.jumps, 0);
}

TEST(FlipGuard, HeadingJumpAloneCounts)
{
  ll::FlipGuard g;
  g.step({0.5, 0.5, 0.0}, {0.0, 0.0, 0.0});
  g.step({0.5, 0.5, 0.6}, {0.0, 0.0, 0.0});                 // 34 deg
  EXPECT_TRUE(g.step({0.5, 0.5, 0.6}, {0.0, 0.0, 0.0}));
}

TEST(FlipGuard, ResetTakesTheNextPose)
{
  ll::FlipGuard g;
  g.step({0.0, 0.0, 0.0}, {0.0, 0.0, 0.0});
  g.reset();                                                 // pose set on purpose somewhere else
  EXPECT_FALSE(g.step({1.5, 1.5, 1.0}, {0.0, 0.0, 0.0}));
  EXPECT_FALSE(g.step({1.5, 1.5, 1.0}, {0.0, 0.0, 0.0}));
  EXPECT_EQ(g.jumps, 0);
}
