// Leader-follower teleoperation firmware for one OpenCR (OpenMANIPULATOR-X, IDs 11-15, 3 Mbps).
//
// The same binary runs on both boards; the host sets the role, per-axis calibration and gains
// over USB before enabling. Nothing moves until the host sends 'e'. See README.md for the
// protocol and the bring-up order.
//
// Leader:   joints 11-14 in current mode, gravity + friction compensation only (Kp = 0).
//           Gripper 15 stays torque off and is read only.
// Follower: joints 11-14 in current mode, joint impedance to the latest host goal; holds the
//           pose measured when goals stop arriving. Gripper 15 stays in its own mode (5,
//           current-based position) with the configured Goal Current as the grip force cap.
//
// On any fault the firmware zeroes the joint currents, turns torque off for 11-15 and restores
// the joint operating modes it found. A follower arm then falls: keep it supported in tests.
#include <cstdlib>
#include <cstring>
#include <Dynamixel2Arduino.h>
#include <LogiCatTeleopControl.h>

constexpr uint8_t kIds[] = {11, 12, 13, 14, 15};
constexpr uint8_t kMotors = sizeof(kIds);
constexpr uint8_t kJoints = logicat::kAxes;
constexpr uint8_t kGripper = kMotors - 1;
constexpr uint16_t kStateAddress = 126;  // Present Current, Velocity, Position.
constexpr uint16_t kStateBytes = 10;
constexpr uint32_t kPeriodUs = 1000;
constexpr uint8_t kMaxIncomplete = 3;  // consecutive short SyncRead replies before a fault.
constexpr uint32_t kGripWriteMs = 20;

enum Role : uint8_t { kNone, kLeader, kFollower };

Dynamixel2Arduino dxl(Serial3, 84);  // OpenCR DYNAMIXEL direction pin.
HardwareTimer timer(TIMER_CH1);
volatile uint32_t tickCount = 0;
uint32_t lastTick = 0;

DYNAMIXEL::InfoSyncReadInst_t readRequest{};
DYNAMIXEL::XELInfoSyncRead_t readXels[kMotors]{};
uint8_t states[kMotors][kStateBytes]{};
DYNAMIXEL::InfoSyncWriteInst_t currentRequest{};
DYNAMIXEL::XELInfoSyncWrite_t currentXels[kJoints]{};
uint8_t currentBytes[kJoints][2]{};

logicat::AxisConfig axes[kJoints]{};
int32_t zeros[kJoints]{};
int8_t signs[kJoints]{};
bool axisSet[kJoints]{};
Role role = kNone;
uint32_t goalTimeoutMs = 0;
int32_t gripOpen = 0, gripClosed = 0;
int16_t gripCurrent = 0;

bool enabled = false;
uint8_t originalMode[kJoints]{};
bool restoreMode[kJoints]{};
logicat::ControlState control;
float goal[kJoints]{};
int32_t gripGoal = 0, gripWritten = 0;
uint32_t goalMs = 0, gripWriteMs = 0;
bool haveGoal = false;
const char *fault = "none";

uint32_t cycles = 0, incomplete = 0, overruns = 0, missed = 0;
uint32_t maxCycleUs = 0, maxReadUs = 0, maxWriteUs = 0;
uint8_t incompleteRun = 0;
uint32_t goalCycles = 0, goalTimeouts = 0;
uint16_t peakCommandRaw[kJoints]{};

// First successful startup, goal, and timeout cycles of each follower run.
struct TransitionSample {
  uint32_t cycle;
  uint32_t timeUs;
  int32_t position[kJoints];
  int32_t target[kJoints];
  int16_t measured[kJoints];
  int16_t requested[kJoints];
};
TransitionSample transitionSamples[3]{};

void onTick() { ++tickCount; }

int16_t s16(const uint8_t *p) { int16_t v; std::memcpy(&v, p, 2); return v; }
int32_t s32(const uint8_t *p) { int32_t v; std::memcpy(&v, p, 4); return v; }
int16_t presentCurrent(uint8_t i) { return s16(states[i]); }
int32_t presentVelocity(uint8_t i) { return s32(states[i] + 2); }
int32_t presentPosition(uint8_t i) { return s32(states[i] + 6); }

bool readByte(uint8_t id, uint16_t addr, uint8_t &value) {
  return dxl.read(id, addr, 1, &value, 1, 2) == 1;
}
bool writeByte(uint8_t id, uint16_t addr, uint8_t value) {
  return dxl.write(id, addr, &value, 1, 2);
}
bool writeS16(uint8_t id, uint16_t addr, int16_t value) {
  return dxl.write(id, addr, reinterpret_cast<uint8_t *>(&value), 2, 2);
}
bool writeS32(uint8_t id, uint16_t addr, int32_t value) {
  return dxl.write(id, addr, reinterpret_cast<uint8_t *>(&value), 4, 2);
}

bool readAll() {
  readRequest.is_info_changed = true;
  return dxl.syncRead(&readRequest, 2) == kMotors;
}

void jointState(float (&q)[kJoints], float (&dq)[kJoints]) {
  for (uint8_t i = 0; i < kJoints; ++i) {
    q[i] = logicat::tickToRad(presentPosition(i), zeros[i], signs[i]);
    dq[i] = signs[i] * presentVelocity(i) * logicat::kRadSPerVelocity;
  }
}

bool writeCurrents(const int16_t (&jointCurrent)[kJoints]) {
  for (uint8_t i = 0; i < kJoints; ++i) {
    // The controller works in joint direction; the motor register is in motor direction.
    const int16_t raw = signs[i] * jointCurrent[i];
    std::memcpy(currentBytes[i], &raw, 2);
  }
  currentRequest.is_info_changed = true;
  return dxl.syncWrite(&currentRequest);
}

// Zero currents, torque off 11-15, then restore the joint modes found at enable.
void shutdown(const char *reason) {
  timer.stop();
  const int16_t zero[kJoints]{};
  writeCurrents(zero);
  for (uint8_t id : kIds) writeByte(id, 64, 0);
  bool rollbackIncomplete = false;
  for (uint8_t i = 0; i < kJoints; ++i) {
    if (!restoreMode[i]) continue;
    uint8_t torque = 1, mode = 0xff;
    if (readByte(kIds[i], 64, torque) && torque == 0) {
      writeByte(kIds[i], 11, originalMode[i]);
      if (readByte(kIds[i], 11, mode) && mode == originalMode[i]) {
        restoreMode[i] = false;
      }
    }
    rollbackIncomplete |= restoreMode[i];
  }
  if (rollbackIncomplete) reason = "mode_restore_failed";
  enabled = false;
  fault = reason;
  if (std::strcmp(reason, "none") != 0) {
    Serial.print("fault=");
    Serial.println(reason);
  }
}

bool verifyHomeRegister(uint8_t id, uint16_t address, int32_t expected) {
  // A motor configured to reply only to reads can accept a write without acknowledging it.
  const bool acknowledged = writeS32(id, address, expected);
  const uint8_t statusError = dxl.getLastStatusPacketError();
  uint8_t data[4]{};
  bool received = false;
  for (uint8_t attempt = 0; attempt < 3; ++attempt) {
    if (dxl.read(id, address, 4, data, sizeof(data), 5) == 4) {
      received = true;
      if (s32(data) == expected) return true;
    }
  }
  Serial.print("home_register_mismatch,id=");
  Serial.print(id);
  Serial.print(",address=");
  Serial.print(address);
  Serial.print(",expected=");
  Serial.print(expected);
  Serial.print(",actual=");
  if (received) Serial.print(s32(data));
  else Serial.print("no_reply");
  Serial.print(",write_ack=");
  Serial.print(acknowledged);
  Serial.print(",status_error=");
  Serial.println(statusError);
  return false;
}

bool torqueOffJoints() {
  bool off = true;
  for (uint8_t i = 0; i < kJoints; ++i) {
    uint8_t actual = 1;
    writeByte(kIds[i], 64, 0);
    off &= readByte(kIds[i], 64, actual) && actual == 0;
  }
  return off;
}

// Leave the motors' position limits in force during startup recovery.
// The current pose can be deeply folded and resting on the floor. Lift joint 2
// first (nearly vertical) so link 3 clears the surface, then move to home.
// holdMs > 0 keeps torque on at home so the operator can take over; 'd' releases.
const char *recoverHome(bool verifyOnly, uint32_t holdMs = 0) {
  constexpr float home[kJoints] = {0.0f, -1.0f, 0.7f, 0.3f};
  constexpr float liftShoulder = -1.6f;  // intermediate joint-2 lift, inside its limits
  constexpr int32_t profileVelocity = 10;  // half of Waffle's 20; slower recovery
  constexpr int16_t contactCurrent = 300;  // raw, about 0.8 A; abort on a hard contact
  int32_t target[kJoints], liftTarget[kJoints];
  int32_t minRaw[kJoints], maxRaw[kJoints];
  for (uint8_t i = 0; i < kJoints; ++i) {
    const uint8_t id = kIds[i];
    uint8_t torque = 0xff, mode = 0xff, drive = 0xff, minBytes[4]{}, maxBytes[4]{};
    if (home[i] < axes[i].lower || home[i] > axes[i].upper ||
        !readByte(id, 64, torque) || torque != 0 ||
        !readByte(id, 11, mode) || mode != 3 ||
        !readByte(id, 10, drive) || (drive & 0x0c) != 0 ||
        dxl.read(id, 52, 4, minBytes, sizeof(minBytes), 2) != 4 ||
        dxl.read(id, 48, 4, maxBytes, sizeof(maxBytes), 2) != 4) {
      return "home_preflight_failed";
    }
    minRaw[i] = s32(minBytes);
    maxRaw[i] = s32(maxBytes);
    target[i] = zeros[i] + signs[i] * static_cast<int32_t>(
      std::lround(home[i] * 4096.0f / 6.28318530718f));
    liftTarget[i] = target[i];
    if (target[i] < 0 || target[i] > 4095 ||
        target[i] < minRaw[i] || target[i] > maxRaw[i]) {
      return "home_outside_motor_limits";
    }
  }
  if (liftShoulder < axes[1].lower || liftShoulder > axes[1].upper) {
    return "home_lift_outside_limits";
  }
  liftTarget[1] = zeros[1] + signs[1] * static_cast<int32_t>(
    std::lround(liftShoulder * 4096.0f / 6.28318530718f));
  if (liftTarget[1] < 0 || liftTarget[1] > 4095 ||
      liftTarget[1] < minRaw[1] || liftTarget[1] > maxRaw[1]) {
    return "home_lift_outside_limits";
  }
  // Profile Velocity is a normal RAM register and does hold while torque is off.
  for (uint8_t i = 0; i < kJoints; ++i) {
    if (!verifyHomeRegister(kIds[i], 112, profileVelocity)) {
      return "home_profile_not_verified";
    }
  }
  if (verifyOnly) return nullptr;

  if (!readAll()) return "home_read_failed";
  float presentRad[kJoints];
  for (uint8_t i = 0; i < kJoints; ++i) {
    presentRad[i] = logicat::tickToRad(presentPosition(i), zeros[i], signs[i]);
  }

  // Goal Position follows Present Position while torque is off. Preload the
  // present pose, enable torque, then command the lift; this is the Waffle order.
  for (uint8_t i = 0; i < kJoints; ++i) {
    writeS32(kIds[i], 116, presentPosition(i));
  }
  for (uint8_t i = 0; i < kJoints; ++i) {
    uint8_t torque = 0;
    if (!writeByte(kIds[i], 64, 1) || !readByte(kIds[i], 64, torque) || torque != 1) {
      torqueOffJoints();
      return "home_torque_on_failed";
    }
  }

  auto waitReach = [&](const bool (&check)[kJoints], const float (&goal)[kJoints],
                       uint32_t timeoutMs) -> const char * {
    const uint32_t begin = millis();
    uint8_t contactRun = 0;
    while (millis() - begin < timeoutMs) {
      if (Serial.read() == 'd') return "home_aborted";
      if (!readAll()) return "home_read_failed";
      bool reached = true;
      for (uint8_t i = 0; i < kJoints; ++i) {
        if (!check[i]) continue;
        const float q = logicat::tickToRad(presentPosition(i), zeros[i], signs[i]);
        const float dq = signs[i] * presentVelocity(i) * logicat::kRadSPerVelocity;
        reached &= std::fabs(q - goal[i]) < 0.05f && std::fabs(dq) < 0.1f;
      }
      if (reached) return nullptr;
      bool contact = false;
      for (uint8_t i = 0; i < kJoints; ++i) {
        contact |= (std::abs)(static_cast<int>(presentCurrent(i))) > contactCurrent;
      }
      contactRun = contact ? contactRun + 1 : 0;
      if (contactRun >= 3) return "home_contact_abort";
      delay(10);
    }
    return "home_timeout";
  };

  const char *result = nullptr;
  // Stage 1: joint 2 only. The elbow moves almost vertically, so link 3 lifts
  // off the floor instead of being dragged by simultaneous joint 3/4 motion.
  bool checkLift[kJoints] = {false, true, false, false};
  float liftRad[kJoints];
  for (uint8_t i = 0; i < kJoints; ++i) liftRad[i] = presentRad[i];
  liftRad[1] = liftShoulder;
  if (!verifyHomeRegister(kIds[1], 116, liftTarget[1])) {
    result = "home_lift_not_verified";
  } else {
    result = waitReach(checkLift, liftRad, 8000);
  }

  // Stage 2: from the raised elbow, move all four joints to home.
  if (!result) {
    for (uint8_t i = 0; i < kJoints; ++i) {
      if (!verifyHomeRegister(kIds[i], 116, target[i])) {
        result = "home_goal_not_verified";
        break;
      }
    }
  }
  bool checkAll[kJoints] = {true, true, true, true};
  if (!result) result = waitReach(checkAll, home, 20000);

  if (!result) {
    Serial.print("home_reached");
    for (uint8_t i = 0; i < kJoints; ++i) {
      Serial.print(",pos=");
      Serial.print(presentPosition(i));
    }
    Serial.println();
    if (holdMs > 0) {
      Serial.print("home_holding,ms=");
      Serial.println(holdMs);
      const uint32_t holdStart = millis();
      uint8_t contactRun = 0;
      while (millis() - holdStart < holdMs) {
        if (Serial.read() == 'd') break;
        if (!readAll()) { result = "home_read_failed"; break; }
        bool contact = false;
        for (uint8_t i = 0; i < kJoints; ++i) {
          contact |= (std::abs)(static_cast<int>(presentCurrent(i))) > contactCurrent;
        }
        contactRun = contact ? contactRun + 1 : 0;
        if (contactRun >= 3) { result = "home_contact_abort"; break; }
        delay(50);
      }
    }
  }
  return torqueOffJoints() ? result : "home_torque_off_not_verified";
}

const char *enable() {
  if (enabled) return "already_enabled";
  for (bool pending : restoreMode) if (pending) return "mode_restore_pending";
  if (role == kNone) return "role_not_set";
  for (uint8_t i = 0; i < kJoints; ++i) if (!axisSet[i]) return "axis_not_set";
  if (!logicat::validConfig(axes)) return "invalid_axis_config";

  for (uint8_t id : kIds) {
    uint8_t torque = 0xff, driveMode = 0xff;
    if (!readByte(id, 64, torque) || !readByte(id, 10, driveMode)) return "read_failed";
    if (torque != 0) return "torque_already_on";  // something else (bringup) owns the arm.
    if (driveMode & 0x08) return "drive_mode_auto_torque";
  }
  if (!readAll()) return "incomplete_read";

  float q[kJoints], dq[kJoints];
  jointState(q, dq);
  control = {};
  int16_t current[kJoints];
  // Activation holds the starting pose. The explicit H command owns home motion.
  if (!logicat::step(axes, control, q, dq, goal, role == kFollower, false, current)) {
    return "pose_outside_limits";
  }

  for (uint8_t i = 0; i < kJoints; ++i) {
    uint8_t limit[2]{};
    if (!readByte(kIds[i], 11, originalMode[i]) ||
        dxl.read(kIds[i], 38, 2, limit, sizeof(limit), 2) != 2) {
      return "read_failed";
    }
    if (axes[i].currentLimitRaw > s16(limit)) return "axis_current_above_limit";
  }
  for (uint8_t i = 0; i < kJoints; ++i) {
    if (originalMode[i] == 0) continue;
    restoreMode[i] = true;
    uint8_t actualMode = 0xff;
    if (!writeByte(kIds[i], 11, 0) ||
        !readByte(kIds[i], 11, actualMode) || actualMode != 0) {
      shutdown("mode_write_failed");
      return "mode_write_failed";
    }
  }
  // Mode changes reset Goal Current. Use acknowledged writes before enabling torque.
  for (uint8_t i = 0; i < kJoints; ++i) {
    if (!writeS16(kIds[i], 102, signs[i] * current[i]) ||
        dxl.getLastStatusPacketError() != 0) {
      shutdown("initial_current_write_failed");
      return "initial_current_write_failed";
    }
  }

  if (role == kFollower) {
    uint8_t mode = 0xff;
    uint8_t limit[2]{};
    if (!readByte(kIds[kGripper], 11, mode) || mode != 5) { shutdown("gripper_not_mode5"); return "gripper_not_mode5"; }
    if (dxl.read(kIds[kGripper], 38, 2, limit, 2, 2) != 2 || gripCurrent > s16(limit)) {
      shutdown("grip_current_above_limit"); return "grip_current_above_limit";
    }
    gripGoal = gripWritten = presentPosition(kGripper);
    if (!writeS16(kIds[kGripper], 102, gripCurrent) || !writeS32(kIds[kGripper], 116, gripGoal) ||
        !writeByte(kIds[kGripper], 64, 1)) {
      shutdown("gripper_enable_failed"); return "gripper_enable_failed";
    }
  }
  for (uint8_t i = 0; i < kJoints; ++i) {
    if (!writeByte(kIds[i], 64, 1)) { shutdown("torque_on_failed"); return "torque_on_failed"; }
  }

  haveGoal = false;
  fault = "none";
  cycles = incomplete = overruns = missed = maxCycleUs = maxReadUs = maxWriteUs = 0;
  goalCycles = goalTimeouts = 0;
  for (auto &sample : transitionSamples) sample.cycle = 0;
  for (uint16_t &peak : peakCommandRaw) peak = 0;
  incompleteRun = 0;
  tickCount = lastTick = 0;
  enabled = true;
  timer.setPeriod(kPeriodUs);
  timer.attachInterrupt(onTick);
  timer.start();
  return nullptr;
}

void cycle() {
  const uint32_t begin = micros();
  const bool complete = readAll();
  const uint32_t readUs = micros() - begin;
  if (readUs > maxReadUs) maxReadUs = readUs;
  if (!complete) {
    ++incomplete;
    if (++incompleteRun >= kMaxIncomplete) shutdown("incomplete_read");
    return;  // keep the last command for one or two cycles rather than act on a partial state.
  }
  incompleteRun = 0;

  float q[kJoints], dq[kJoints];
  jointState(q, dq);
  const bool fresh = role == kFollower && haveGoal && millis() - goalMs <= goalTimeoutMs;
  const bool enteringTimeoutHold = role == kFollower && haveGoal && !fresh && !control.holding;
  int16_t current[kJoints];
  if (!logicat::step(axes, control, q, dq, goal, role == kFollower, fresh, current)) {
    shutdown("control_step_rejected");
    return;
  }
  const uint32_t beginWrite = micros();
  if (!writeCurrents(current)) { shutdown("current_write_failed"); return; }
  const uint32_t writeUs = micros() - beginWrite;
  if (role == kFollower && (cycles == 0 || (fresh && goalCycles == 0) ||
                            (enteringTimeoutHold && goalTimeouts == 0))) {
    auto &sample = transitionSamples[cycles == 0 ? 0 : (fresh ? 1 : 2)];
    sample.cycle = cycles + 1;
    sample.timeUs = begin;
    for (uint8_t i = 0; i < kJoints; ++i) {
      const float target = control.holding ? control.hold[i] : goal[i];
      sample.target[i] = zeros[i] + std::lround(signs[i] * target * 4096.0f / 6.28318530718f);
      sample.position[i] = presentPosition(i);
      sample.measured[i] = presentCurrent(i);
      sample.requested[i] = s16(currentBytes[i]);
    }
  }
  goalCycles += fresh;
  goalTimeouts += enteringTimeoutHold;
  for (uint8_t i = 0; i < kJoints; ++i) {
    const uint16_t magnitude = static_cast<uint16_t>((std::abs)(static_cast<int>(current[i])));
    if (magnitude > peakCommandRaw[i]) peakCommandRaw[i] = magnitude;
  }
  if (writeUs > maxWriteUs) maxWriteUs = writeUs;

  if (role == kFollower && fresh && (std::abs)(static_cast<int64_t>(gripGoal) - gripWritten) > 3 &&
      millis() - gripWriteMs >= kGripWriteMs) {
    if (!writeS32(kIds[kGripper], 116, gripGoal)) { shutdown("gripper_write_failed"); return; }
    gripWritten = gripGoal;
    gripWriteMs = millis();
  }

  ++cycles;
  const uint32_t cycleUs = micros() - begin;
  if (cycleUs > maxCycleUs) maxCycleUs = cycleUs;
  overruns += cycleUs >= kPeriodUs;
}

void printHoldTargets() {
  if (!enabled || role != kFollower || !control.holding) {
    Serial.println("error=hold_targets_require_holding_follower");
    return;
  }
  Serial.print("hold_targets");
  for (float target : control.hold) {
    Serial.print(',');
    Serial.print(target, 7);
  }
  Serial.println();
}

void printTransitions() {
  if (enabled) { Serial.println("error=trace_requires_disabled"); return; }
  const char *const phases[] = {"startup", "first_goal", "first_timeout"};
  for (uint8_t phase = 0; phase < 3; ++phase) {
    const auto &sample = transitionSamples[phase];
    if (sample.cycle == 0) continue;
    Serial.print("transition,");
    Serial.print(phases[phase]);
    Serial.print(','); Serial.print(sample.cycle);
    Serial.print(','); Serial.print(sample.timeUs - transitionSamples[0].timeUs);
    for (uint8_t i = 0; i < kJoints; ++i) {
      Serial.print(','); Serial.print(sample.position[i]);
      Serial.print(','); Serial.print(sample.target[i]);
      Serial.print(','); Serial.print(sample.measured[i]);
      Serial.print(','); Serial.print(sample.requested[i]);
    }
    Serial.println();
  }
  Serial.println("transition_end");
}

void printState() {
  if (!enabled && !readAll()) {
    Serial.println("error=incomplete_snapshot");
    return;
  }
  Serial.print("state");
  for (uint8_t i = 0; i < kMotors; ++i) {
    Serial.print(',');
    Serial.print(presentPosition(i));
    Serial.print(',');
    Serial.print(presentVelocity(i));
    Serial.print(',');
    Serial.print(presentCurrent(i));
  }
  Serial.println();
}

void printStatus() {
  Serial.print("status,role=");
  Serial.print(role == kLeader ? "leader" : role == kFollower ? "follower" : "none");
  Serial.print(",enabled=");
  Serial.print(enabled);
  Serial.print(",fault=");
  Serial.print(fault);
  Serial.print(",cycles=");
  Serial.print(cycles);
  Serial.print(",incomplete=");
  Serial.print(incomplete);
  Serial.print(",overruns=");
  Serial.print(overruns);
  Serial.print(",missed_ticks=");
  Serial.print(missed);
  Serial.print(",max_cycle_us=");
  Serial.print(maxCycleUs);
  Serial.print(",max_read_us=");
  Serial.print(maxReadUs);
  Serial.print(",max_write_us=");
  Serial.print(maxWriteUs);
  Serial.print(",holding=");
  Serial.print(enabled && control.holding);
  Serial.print(",goal_cycles=");
  Serial.print(goalCycles);
  Serial.print(",goal_timeouts=");
  Serial.print(goalTimeouts);
  Serial.print(",peak_cmd_raw=");
  for (uint8_t i = 0; i < kJoints; ++i) {
    if (i != 0) Serial.print(':');
    Serial.print(peakCommandRaw[i]);
  }
  Serial.println();
}

// a<i>,lower,upper,margin,kp,kd,coulomb,viscous,amperePerNm,currentLimitRaw,gravityScale,zeroTick,sign
void configureAxis(const char *line) {
  char *end;
  const long index = std::strtol(line, &end, 10);
  float v[12];
  if (end == line || *end != ',' || index < 0 || index >= kJoints || !logicat::parseFloats(end + 1, v, 12) ||
      v[8] < 1 || v[8] > 2000 || v[11] * v[11] != 1 || v[10] < 0 || v[10] >= logicat::kTicks) {
    Serial.println("error=axis_line");
    return;
  }
  logicat::AxisConfig axis = {v[0], v[1], v[2], v[3], v[4], v[5], v[6], v[7],
                              static_cast<int16_t>(v[8]), v[9]};
  axes[index] = axis;
  zeros[index] = static_cast<int32_t>(v[10]);
  signs[index] = static_cast<int8_t>(v[11]);
  axisSet[index] = true;
  Serial.print("axis_ack,");
  Serial.println(index);
}

// p<role>,goalTimeoutMs,gripOpenTick,gripClosedTick,gripCurrentRaw   (role 1 leader, 2 follower)
void configureRole(const char *line) {
  float v[5];
  if (!logicat::parseFloats(line, v, 5) || (v[0] != kLeader && v[0] != kFollower) ||
      v[1] < 10 || v[1] > 1000 ||
      (v[0] == kFollower && (v[2] == v[3] || v[4] < 1 || v[4] > 2000))) {
    Serial.println("error=role_line");
    return;
  }
  role = static_cast<Role>(v[0]);
  goalTimeoutMs = static_cast<uint32_t>(v[1]);
  gripOpen = static_cast<int32_t>(v[2]);
  gripClosed = static_cast<int32_t>(v[3]);
  gripCurrent = static_cast<int16_t>(v[4]);
  Serial.println("role_ack");
}

// g<seq>,q1,q2,q3,q4,gripper_m   (follower joint frame, rad and driver metres)
void receiveGoal(const char *line) {
  char *end;
  const unsigned long sequence = std::strtoul(line, &end, 10);
  float v[5];
  if (end == line || *end != ',' || !logicat::parseFloats(end + 1, v, 5)) {
    Serial.println("error=goal_line");
    return;
  }
  if (role != kFollower) {
    Serial.println("error=goal_not_follower");
    return;
  }
  for (uint8_t i = 0; i < kJoints; ++i) {
    if (v[i] < axes[i].lower || v[i] > axes[i].upper) {
      Serial.println("error=goal_outside_limits");
      return;
    }
  }
  noInterrupts();
  for (uint8_t i = 0; i < kJoints; ++i) goal[i] = v[i];
  gripGoal = logicat::gripperTick(v[4], gripOpen, gripClosed);
  goalMs = millis();
  haveGoal = true;
  interrupts();
  Serial.print("goal_ack,");
  Serial.println(sequence);
}

void handleLine(char kind, const char *line) {
  if (kind == 'g') receiveGoal(line);
  else if (enabled) Serial.println("error=busy_enabled");  // calibration is fixed while running.
  else if (kind == 'a') configureAxis(line);
  else if (kind == 'p') configureRole(line);
}

void pollSerial() {
  static char kind = 0;
  static bool discarded = false;
  static char line[160];
  static size_t length = 0;
  int c;
  while ((c = Serial.read()) >= 0) {
    if (kind) {
      if (c == '\n') {
        line[length] = '\0';
        if (discarded) Serial.println("error=line");
        else handleLine(kind, line);
        kind = 0;
      } else if (c == 0 || length == sizeof(line) - 1) {
        discarded = true;
      } else if (!discarded && c != '\r') {
        line[length++] = static_cast<char>(c);
      }
      continue;
    }
    if (c == 'g' || c == 'a' || c == 'p') {
      kind = static_cast<char>(c);
      discarded = false;
      length = 0;
    } else if (c == 's') {
      printState();
    } else if (c == 't') {
      printStatus();
    } else if (c == 'j') {
      printHoldTargets();
    } else if (c == 'x') {
      printTransitions();
    } else if (c == 'h') {
      bool configured = !enabled && role == kFollower;
      for (bool ready : axisSet) configured &= ready;
      const char *error = configured ? recoverHome(true) : "home_probe_requires_disabled_follower";
      if (error) { Serial.print("error="); Serial.println(error); }
      else Serial.println("home_preflight_verified");
    } else if (c == 'H') {
      // Standalone home recovery: torque on, move slowly to home, torque off.
      // No control loop and no 'e'. The arm actually moves, so support it first.
      bool configured = !enabled && role == kFollower;
      for (bool ready : axisSet) configured &= ready;
      const char *error = configured ? recoverHome(false) : "home_requires_disabled_follower";
      if (error) { Serial.print("error="); Serial.println(error); }
      else Serial.println("home_recovered");
    } else if (c == 'e') {
      const char *error = enable();
      if (error) { Serial.print("error="); Serial.println(error); }
      else Serial.println("enabled");
    } else if (c == 'd') {
      shutdown("none");
      Serial.println("disabled");
    }
  }
}

void setup() {
  Serial.begin(115200);
  pinMode(BDPIN_DXL_PWR_EN, OUTPUT);
  digitalWrite(BDPIN_DXL_PWR_EN, HIGH);
  dxl.begin(3000000);
  dxl.setPortProtocolVersion(2.0);

  readRequest.addr = kStateAddress;
  readRequest.addr_length = kStateBytes;
  readRequest.p_xels = readXels;
  readRequest.xel_count = kMotors;
  for (uint8_t i = 0; i < kMotors; ++i) {
    readXels[i].id = kIds[i];
    readXels[i].p_recv_buf = states[i];
  }
  currentRequest.addr = 102;
  currentRequest.addr_length = 2;
  currentRequest.p_xels = currentXels;
  currentRequest.xel_count = kJoints;
  for (uint8_t i = 0; i < kJoints; ++i) {
    currentXels[i].id = kIds[i];
    currentXels[i].p_data = currentBytes[i];
  }
}

void loop() {
  pollSerial();
  if (!enabled) return;
  const uint32_t now = tickCount;
  if (now == lastTick) return;
  missed += now - lastTick - 1;
  lastTick = now;
  cycle();
}
