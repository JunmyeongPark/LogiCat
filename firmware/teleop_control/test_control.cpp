#include "src/LogiCatTeleopControl.h"

#include <cassert>
#include <initializer_list>

int main() {
  const float observe[] = {0, -0.446f, -1.072f, 1.985f};
  float torque[4];
  logicat::gravity(observe, torque);
  assert(std::abs(torque[0]) < 1e-6f);
  assert(std::abs(torque[1] - 0.02234942f) < 1e-5f);
  assert(std::abs(torque[2] + 0.14911132f) < 1e-5f);
  assert(std::abs(torque[3] + 0.12740029f) < 1e-5f);

  const logicat::AxisConfig axis = {-2, 2, .1f, 2, .02f, .02f, .01f, 2.3f / 4.1f, 40, 1};
  const logicat::AxisConfig config[] = {axis, axis, axis, axis};
  assert(logicat::validConfig(config));
  auto badAxis = axis;
  badAxis.currentLimitRaw = -1;
  const logicat::AxisConfig invalid[] = {axis, badAxis, axis, axis};
  assert(!logicat::validConfig(invalid));

  logicat::ControlState state;
  float q[4]{};
  const float dq[4]{};
  const float target[] = {1, 0, 0, 0};
  int16_t current[4];

  assert(logicat::step(config, state, q, dq, target, true, true, current));
  assert(current[0] == 40);
  assert(logicat::step(config, state, q, dq, target, true, false, current));
  assert(current[0] == 0 && state.holding);
  q[0] = .01f;
  assert(logicat::step(config, state, q, dq, target, true, false, current));
  assert(current[0] < 0 && state.hold[0] == 0);
  q[0] = 1.95f;
  assert(logicat::step(config, state, q, dq, target, true, true, current));
  assert(current[0] == 0);
  q[0] = 2.01f;
  assert(!logicat::step(config, state, q, dq, target, true, true, current));

  q[0] = 0;
  const float moving[] = {.03f, 0, 0, 0};
  state = {};
  assert(logicat::step(config, state, q, moving, target, false, false, current));
  assert(current[0] > 0);

  // Gravity share: half the URDF term at a pose with gravity load on joint 4.
  logicat::AxisConfig scaled[] = {axis, axis, axis, axis};
  const float bent[] = {0, 0, 0, 1.0f};
  int16_t full[4], half[4];
  state = {};
  assert(logicat::step(scaled, state, bent, dq, bent, false, false, full));
  for (auto &a : scaled) a.gravityScale = .5f;
  state = {};
  assert(logicat::step(scaled, state, bent, dq, bent, false, false, half));
  assert(std::abs(half[3] * 2 - full[3]) <= 1 && full[3] != 0);
  scaled[0].gravityScale = 2;
  assert(!logicat::validConfig(scaled));

  // Saturate both directions at each follower axis's configured cap.
  const int16_t caps[] = {100, 180, 180, 60};
  logicat::AxisConfig follower[] = {axis, axis, axis, axis};
  const int32_t settledTicks[] = {2010, 1391, 2256, 2347};
  float settledPose[4];
  for (unsigned i = 0; i < logicat::kAxes; ++i) {
    follower[i].kp = .2f;
    follower[i].kd = .01f;
    follower[i].currentLimitRaw = caps[i];
    settledPose[i] = logicat::tickToRad(settledTicks[i], 2048, 1);
  }
  // Synthetic velocity drives the damping term past all caps without moving hardware.
  for (int direction : {-1, 1}) {
    const float velocity = -direction * 200.0f;
    const float syntheticSpeed[] = {velocity, velocity, velocity, velocity};
    state = {};
    assert(logicat::step(follower, state, settledPose, syntheticSpeed, settledPose,
                         true, true, current));
    for (unsigned i = 0; i < logicat::kAxes; ++i) {
      assert(current[i] == direction * caps[i]);
    }
  }

  // Encoder wrap around the measured zero and direction.
  assert(logicat::tickToRad(2048, 2048, 1) == 0);
  assert(std::abs(logicat::tickToRad(3072, 2048, 1) - 1.5707963f) < 1e-5f);
  assert(std::abs(logicat::tickToRad(3072, 2048, -1) + 1.5707963f) < 1e-5f);
  assert(std::abs(logicat::tickToRad(100, 4000, 1) - 196 * logicat::kRadPerTick) < 1e-5f);
  assert(std::abs(logicat::tickToRad(4196, 100, 1)) < 1e-5f);

  // Driver gripper range: 0.019 m is the open tick, -0.010 m the closed tick, clamped outside.
  assert(logicat::gripperTick(.019f, 1586, 3223) == 1586);
  assert(logicat::gripperTick(-.010f, 1586, 3223) == 3223);
  assert(logicat::gripperTick(.5f, 1586, 3223) == 1586);
  assert(logicat::gripperTick(-.5f, 1586, 3223) == 3223);
  assert(logicat::gripperTick(.0045f, 1586, 3223) == 2405);

  float values[3];
  assert(logicat::parseFloats("1,-2.5,3e-1", values, 3) && values[1] == -2.5f);
  assert(!logicat::parseFloats("1,2", values, 3));
  assert(!logicat::parseFloats("1,2,3,4", values, 3));
  assert(!logicat::parseFloats("1,nan,3", values, 3));
  assert(!logicat::parseFloats("1,,3", values, 3));
}
