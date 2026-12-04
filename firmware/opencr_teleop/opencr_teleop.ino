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
logicat::ControlState control;
float goal[kJoints]{};
int32_t gripGoal = 0, gripWritten = 0;
uint32_t goalMs = 0, gripWriteMs = 0;
bool haveGoal = false;
const char *fault = "none";

uint32_t cycles = 0, incomplete = 0, overruns = 0, missed = 0;
uint32_t maxCycleUs = 0, maxReadUs = 0, maxWriteUs = 0;
uint8_t incompleteRun = 0;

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
  if (enabled) {
    for (uint8_t i = 0; i < kJoints; ++i) {
      uint8_t torque = 1;
      if (readByte(kIds[i], 64, torque) && torque == 0 && originalMode[i] != 0) {
        writeByte(kIds[i], 11, originalMode[i]);
      }
    }
  }
  enabled = false;
  fault = reason;
  if (std::strcmp(reason, "none") != 0) {
    Serial.print("fault=");
    Serial.println(reason);
  }
}

const char *enable() {
  if (enabled) return "already_enabled";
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
  // A first step with no fresh goal holds the measured pose and rejects poses outside the limits.
  if (!logicat::step(axes, control, q, dq, goal, role == kFollower, false, current)) {
    return "pose_outside_limits";
  }

  for (uint8_t i = 0; i < kJoints; ++i) {
    if (!readByte(kIds[i], 11, originalMode[i])) return "read_failed";
    if (originalMode[i] != 0 && !writeByte(kIds[i], 11, 0)) return "mode_write_failed";
  }
  enabled = true;  // from here on shutdown() restores the modes.
  // Changing the mode resets Goal Current to Current Limit: write the first command before torque on.
  if (!writeCurrents(current)) { shutdown("current_write_failed"); return "current_write_failed"; }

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
  incompleteRun = 0;
  tickCount = 0;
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
  int16_t current[kJoints];
  if (!logicat::step(axes, control, q, dq, goal, role == kFollower, fresh, current)) {
    shutdown("control_step_rejected");
    return;
  }
  const uint32_t beginWrite = micros();
  if (!writeCurrents(current)) { shutdown("current_write_failed"); return; }
  const uint32_t writeUs = micros() - beginWrite;
  if (writeUs > maxWriteUs) maxWriteUs = writeUs;

  if (role == kFollower && fresh && std::abs(gripGoal - gripWritten) > 3 &&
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
  Serial.println(maxWriteUs);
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
  static uint32_t lastTick = 0;
  pollSerial();
  if (!enabled) return;
  const uint32_t now = tickCount;
  if (now == lastTick) return;
  missed += now - lastTick - 1;
  lastTick = now;
  cycle();
}
