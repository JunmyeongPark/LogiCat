#include <cstdlib>
#include <cstring>
#include <Dynamixel2Arduino.h>
#include <LogiCatTeleopControl.h>

constexpr uint8_t kIds[] = {11, 12, 13, 14, 15};
constexpr uint8_t kMotorCount = sizeof(kIds);
constexpr uint8_t kJointCount = kMotorCount - 1;
constexpr uint16_t kStateAddress = 126;
constexpr uint16_t kStateBytes = 10;
constexpr uint32_t kPeriodUs = 1000;
constexpr uint16_t kSamples = 1000;

Dynamixel2Arduino dxl(Serial3, 84);  // OpenCR DYNAMIXEL direction pin.
DYNAMIXEL::InfoSyncReadInst_t request{};
DYNAMIXEL::XELInfoSyncRead_t joints[kMotorCount]{};
uint8_t states[kMotorCount][kStateBytes]{};
DYNAMIXEL::InfoSyncWriteInst_t zeroCurrentRequest{};
DYNAMIXEL::XELInfoSyncWrite_t zeroCurrentJoints[kJointCount]{};
uint8_t zeroCurrentBytes[kJointCount][2]{};
HardwareTimer timer(TIMER_CH1);
volatile uint32_t tickCount = 0;
volatile uint32_t tickMicros = 0;
volatile int16_t benchmarkSink[kJointCount]{};

void onTick() {
  tickMicros = micros();
  ++tickCount;
}

bool waitForTick(uint32_t previous, uint32_t &next, uint32_t &stamp) {
  const uint32_t waitStarted = micros();
  while (tickCount == previous) {
    if (micros() - waitStarted >= 5 * kPeriodUs) return false;
  }
  noInterrupts();
  next = tickCount;
  stamp = tickMicros;
  interrupts();
  return true;
}

void benchmarkControl(logicat::ControlState &state) {
  // Exercise follower maths with sample poses. Raw encoder ticks need real axis calibration.
  constexpr logicat::AxisConfig axis = {
    -2.0f, 2.1f, .05f, .2f, .01f, 0.0f, 0.0f, 2.3f / 4.1f, 40, 1.0f,
  };
  constexpr logicat::AxisConfig config[] = {axis, axis, axis, axis};
  const float reference[] = {0.0f, -.446f, -1.072f, 1.8f};
  float q[kJointCount], dq[kJointCount];
  for (uint8_t i = 0; i < kJointCount; ++i) {
    q[i] = reference[i] + .001f * (states[i][6] & 0x0f);
    dq[i] = .01f * (states[i][2] & 0x0f);
  }
  const float goal[] = {0.0f, -.4f, -1.0f, 1.7f};
  int16_t current[kJointCount]{};
  if (logicat::step(config, state, q, dq, goal, true, true, current)) {
    for (uint8_t i = 0; i < kJointCount; ++i) {
      benchmarkSink[i] = current[i];
    }
  }
}

void setup() {
  Serial.begin(115200);
  pinMode(BDPIN_DXL_PWR_EN, OUTPUT);
  digitalWrite(BDPIN_DXL_PWR_EN, HIGH);
  dxl.begin(3000000);
  dxl.setPortProtocolVersion(2.0);

  zeroCurrentRequest.addr = 102;
  zeroCurrentRequest.addr_length = 2;
  zeroCurrentRequest.p_xels = zeroCurrentJoints;
  zeroCurrentRequest.xel_count = kJointCount;
  zeroCurrentRequest.is_info_changed = true;
  for (uint8_t i = 0; i < kJointCount; ++i) {
    zeroCurrentJoints[i].id = kIds[i];
    zeroCurrentJoints[i].p_data = zeroCurrentBytes[i];
  }

  request.addr = kStateAddress;
  request.addr_length = kStateBytes;
  request.p_xels = joints;
  request.xel_count = kJointCount;
  request.is_info_changed = true;
  for (uint8_t i = 0; i < kMotorCount; ++i) {
    joints[i].id = kIds[i];
    joints[i].p_recv_buf = states[i];
  }
}

bool writeBenchmarkSafe() {
  for (uint8_t id : kIds) {
    uint8_t enabled = 0xff;
    uint8_t driveMode = 0xff;
    if (dxl.read(id, 64, 1, &enabled, 1, 2) != 1 || enabled != 0 ||
        dxl.read(id, 10, 1, &driveMode, 1, 2) != 1 || (driveMode & 0x08) != 0) {
      Serial.print("error=write_interlock,");
      Serial.println(id);
      return false;
    }
  }
  return true;
}

bool verifyZeroCurrent() {
  for (uint8_t i = 0; i < kJointCount; ++i) {
    uint8_t raw[2] = {0xff, 0xff};
    if (dxl.read(kIds[i], 102, 2, raw, sizeof(raw), 2) != 2 || raw[0] != 0 || raw[1] != 0) {
      Serial.print("error=goal_current_not_zero,");
      Serial.println(kIds[i]);
      return false;
    }
  }
  return true;
}

void printSnapshot() {
  for (uint8_t id : kIds) {
    uint8_t enabled = 0xff;
    if (dxl.read(id, 64, 1, &enabled, 1, 2) != 1 || enabled != 0) {
      Serial.print("error=torque_off_not_verified,");
      Serial.println(id);
      return;
    }
  }
  request.xel_count = kMotorCount;
  request.is_info_changed = true;
  const uint8_t replies = dxl.syncRead(&request, 2);
  request.xel_count = kJointCount;
  request.is_info_changed = true;
  if (replies != kMotorCount) {
    Serial.println("error=incomplete_snapshot");
    return;
  }
  Serial.print("state");
  for (uint8_t i = 0; i < kMotorCount; ++i) {
    int16_t current;
    int32_t velocity, position;
    std::memcpy(&current, states[i], sizeof(current));
    std::memcpy(&velocity, states[i] + 2, sizeof(velocity));
    std::memcpy(&position, states[i] + 6, sizeof(position));
    Serial.print(',');
    Serial.print(position);
    Serial.print(',');
    Serial.print(velocity);
    Serial.print(',');
    Serial.print(current);
  }
  Serial.println();
}

void acknowledgeGoal(const char *line) {
  char *end;
  const unsigned long sequence = std::strtoul(line, &end, 10);
  if (end == line || line[0] < '0' || line[0] > '9' || *end != ',') {
    Serial.println("error=goal_sequence");
    return;
  }
  for (uint8_t i = 0; i < kMotorCount; ++i) {
    const char *field = end + 1;
    const float position = ::strtof(field, &end);
    const char delimiter = i == kMotorCount - 1 ? '\0' : ',';
    if (end == field || *end != delimiter || !std::isfinite(position)) {
      Serial.println("error=goal_position");
      return;
    }
  }
  // The probe acknowledges transport only. It does not apply goals to the bus.
  Serial.print("goal_ack,");
  Serial.println(sequence);
}

void loop() {
  static bool receivingGoal = false;
  static bool discarded = false;
  static char goalLine[112];
  static size_t length = 0;
  const int command = Serial.read();
  if (command < 0) return;
  if (receivingGoal) {
    if (command == '\n') {
      goalLine[length] = '\0';
      if (discarded) Serial.println("error=goal_line");
      else acknowledgeGoal(goalLine);
      receivingGoal = false;
    } else if (command == 0 || length == sizeof(goalLine) - 1) {
      discarded = true;
    } else if (!discarded) {
      goalLine[length++] = static_cast<char>(command);
    }
    return;
  }
  if (command == 'g') {
    receivingGoal = true;
    discarded = false;
    length = 0;
    return;
  }
  if (command == 's') {
    printSnapshot();
    return;
  }
  const bool writeBenchmark = command == 'w';
  if (command != 'r' && command != 'c' && !writeBenchmark) {
    return;
  }

  if (writeBenchmark && !writeBenchmarkSafe()) return;

  uint32_t previous = 0;
  uint32_t skippedTicks = 0;
  uint32_t totalReadUs = 0;
  uint32_t maxReadUs = 0;
  uint32_t maxComputeUs = 0;
  uint32_t maxWriteUs = 0;
  uint16_t writes = 0;
  uint32_t maxFromTickUs = 0;
  uint16_t incomplete = 0;
  uint16_t overruns = 0;
  logicat::ControlState control;

  tickCount = 0;
  timer.setPeriod(kPeriodUs);
  timer.attachInterrupt(onTick);
  const uint32_t started = micros();
  timer.start();
  for (uint16_t i = 0; i < kSamples; ++i) {
    uint32_t next, stamp;
    if (!waitForTick(previous, next, stamp)) {
      timer.stop();
      Serial.println("error=timer_timeout");
      return;
    }
    skippedTicks += next - previous - 1;
    previous = next;

    // Serial RX and the timeout clock need interrupts while the bus call blocks.
    const uint32_t beginRead = micros();
    const uint8_t replies = dxl.syncRead(&request, 2);
    const uint32_t endRead = micros();
    incomplete += replies != kJointCount;
    uint32_t computeUs = 0;
    if (command != 'r' && replies == kJointCount) {
      benchmarkControl(control);
      computeUs = micros() - endRead;
      if (writeBenchmark) {
        const uint32_t beginWrite = micros();
        if (!dxl.syncWrite(&zeroCurrentRequest)) {
          timer.stop();
          Serial.println("error=sync_write_failed");
          return;
        }
        const uint32_t writeUs = micros() - beginWrite;
        if (writeUs > maxWriteUs) maxWriteUs = writeUs;
        ++writes;
      }
    }
    const uint32_t fromTickUs = micros() - stamp;
    const uint32_t readUs = endRead - beginRead;
    totalReadUs += readUs;
    if (readUs > maxReadUs) maxReadUs = readUs;
    if (computeUs > maxComputeUs) maxComputeUs = computeUs;
    if (fromTickUs > maxFromTickUs) maxFromTickUs = fromTickUs;
    overruns += fromTickUs >= kPeriodUs;
  }
  timer.stop();
  const uint32_t duration = micros() - started;
  if (writeBenchmark && (!writeBenchmarkSafe() || !verifyZeroCurrent())) return;

  Serial.print("samples=");
  Serial.print(kSamples);
  Serial.print(" incomplete=");
  Serial.print(incomplete);
  Serial.print(" overruns=");
  Serial.print(overruns);
  Serial.print(" mean_read_us=");
  Serial.print(static_cast<float>(totalReadUs) / kSamples, 1);
  Serial.print(" max_read_us=");
  Serial.print(maxReadUs);
  Serial.print(" missed_ticks=");
  Serial.print(skippedTicks);
  Serial.print(" max_compute_us=");
  Serial.print(maxComputeUs);
  Serial.print(" writes=");
  Serial.print(writes);
  Serial.print(" max_write_us=");
  Serial.print(maxWriteUs);
  Serial.print(" max_from_tick_us=");
  Serial.print(maxFromTickUs);
  Serial.print(" run_us=");
  Serial.println(duration);
}
