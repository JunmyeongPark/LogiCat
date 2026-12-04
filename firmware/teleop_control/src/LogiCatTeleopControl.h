#pragma once

#include <cmath>
#include <cstdint>
#include <cstdlib>

namespace logicat {

constexpr unsigned kAxes = 4;

struct AxisConfig {
  float lower;
  float upper;
  float limitMargin;
  float kp;
  float kd;
  float coulomb;
  float viscous;
  float amperePerNm;
  int16_t currentLimitRaw;
  // Share of the URDF gravity term to cancel; the leader arm has no wrist camera or bracket.
  float gravityScale;
};

struct ControlState {
  float velocity[kAxes]{};
  float hold[kAxes]{};
  bool holding = false;
  bool initialized = false;
};

inline bool validConfig(const AxisConfig (&config)[kAxes]) {
  for (const AxisConfig &axis : config) {
    if (!std::isfinite(axis.lower) || !std::isfinite(axis.upper) ||
        !std::isfinite(axis.limitMargin) || !std::isfinite(axis.kp) ||
        !std::isfinite(axis.kd) || !std::isfinite(axis.coulomb) ||
        !std::isfinite(axis.viscous) || !std::isfinite(axis.amperePerNm) ||
        axis.lower >= axis.upper || axis.limitMargin < 0 ||
        axis.limitMargin >= (axis.upper - axis.lower) / 2 ||
        axis.kp < 0 || axis.kd < 0 || axis.coulomb < 0 || axis.viscous < 0 ||
        axis.amperePerNm <= 0 || axis.currentLimitRaw <= 0 ||
        !std::isfinite(axis.gravityScale) || axis.gravityScale < 0 || axis.gravityScale > 1.5f) {
      return false;
    }
  }
  return true;
}

inline float clamp(float value, float lower, float upper) {
  return value < lower ? lower : (value > upper ? upper : value);
}

inline void gravity(const float (&q)[kAxes], float (&torque)[kAxes]) {
  // URDF 86871b63: no payload, horizontal base, bracket and D435 included.
  const float q2 = q[1];
  const float q23 = q2 + q[2];
  const float q234 = q23 + q[3];
  torque[0] = 0.0f;
  torque[3] = -0.0742721350f * std::sin(q234) - 0.1052297332f * std::cos(q234);
  torque[2] = torque[3] - 0.0002918735f * std::sin(q23) - 0.4168692440f * std::cos(q23);
  torque[1] = torque[2] - 0.6129882511f * std::sin(q2) - 0.1030314415f * std::cos(q2);
}

// Validate immutable settings with validConfig before starting the control loop.
// A false result requires the caller to handle the fault without sending these currents.
inline bool step(const AxisConfig (&config)[kAxes], ControlState &state,
                 const float (&q)[kAxes], const float (&dq)[kAxes],
                 const float (&goal)[kAxes], bool follower, bool goalFresh,
                 int16_t (&current)[kAxes]) {
  for (unsigned i = 0; i < kAxes; ++i) {
    const AxisConfig &axis = config[i];
    if (!std::isfinite(q[i]) || !std::isfinite(dq[i]) ||
        q[i] < axis.lower || q[i] > axis.upper ||
        (follower && goalFresh && (!std::isfinite(goal[i]) ||
         goal[i] < axis.lower || goal[i] > axis.upper))) {
      return false;
    }
  }

  const bool holding = follower && !goalFresh;
  float torque[kAxes];
  gravity(q, torque);
  for (unsigned i = 0; i < kAxes; ++i) {
    const AxisConfig &axis = config[i];
    torque[i] *= axis.gravityScale;
    if (holding && !state.holding) {
      state.hold[i] = q[i];
    }
    // 30 Hz first-order low-pass at a 1 kHz sample rate.
    const float velocity = state.initialized ?
      state.velocity[i] + 0.1718f * (dq[i] - state.velocity[i]) : dq[i];
    state.velocity[i] = velocity;

    if (follower) {
      if (q[i] > axis.lower + axis.limitMargin && q[i] < axis.upper - axis.limitMargin) {
        const float target = holding ? state.hold[i] : goal[i];
        torque[i] += axis.kp * (target - q[i]) - axis.kd * velocity;
      }
    } else {
      // Smooth Coulomb friction through zero to avoid a discontinuous command.
      torque[i] += axis.coulomb * clamp(velocity / 0.05f, -1.0f, 1.0f) + axis.viscous * velocity;
    }

    const float limit = axis.currentLimitRaw;
    const float raw = torque[i] * axis.amperePerNm / 0.00269f;
    current[i] = static_cast<int16_t>(std::lround(clamp(raw, -limit, limit)));
  }

  state.holding = holding;
  state.initialized = true;
  return true;
}

constexpr int32_t kTicks = 4096;
constexpr float kRadPerTick = 6.28318531f / kTicks;
constexpr float kRadSPerVelocity = 0.229f * 6.28318531f / 60.0f;
constexpr float kGripOpen = 0.019f;
constexpr float kGripClosed = -0.010f;

// Joint angle from an encoder tick, wrapped to half a turn around the measured zero.
inline float tickToRad(int32_t tick, int32_t zero, int8_t sign) {
  int32_t delta = (tick - zero) % kTicks;
  if (delta >= kTicks / 2) delta -= kTicks;
  if (delta < -kTicks / 2) delta += kTicks;
  return sign * delta * kRadPerTick;
}

// Follower gripper command in m (driver units) to a goal tick between the measured ends.
inline int32_t gripperTick(float meters, int32_t openTick, int32_t closedTick) {
  const float fraction = clamp((kGripOpen - meters) / (kGripOpen - kGripClosed), 0.0f, 1.0f);
  return openTick + static_cast<int32_t>(std::lround(fraction * (closedTick - openTick)));
}

// Parse exactly n comma-separated finite floats; the text must end right after the last one.
inline bool parseFloats(const char *text, float *out, unsigned n) {
  const char *cursor = text;
  for (unsigned i = 0; i < n; ++i) {
    char *end;
    out[i] = std::strtof(cursor, &end);
    if (end == cursor || !std::isfinite(out[i])) return false;
    if (*end != (i + 1 == n ? '\0' : ',')) return false;
    cursor = end + 1;
  }
  return true;
}

}  // namespace logicat
