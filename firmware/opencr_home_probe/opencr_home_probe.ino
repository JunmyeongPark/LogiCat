// Torque-OFF diagnostic for the home Goal Position(116) write.
//
// This sketch never writes Torque Enable(64). It refuses to run unless all four
// joints already read torque OFF, Operating Mode 3, and Drive Mode bit 3 clear.
// It writes only RAM registers: Profile Velocity(112) as a write-path control,
// then Goal Position(116) with home and with a sentinel. The arm cannot move.
//
// USB 115200: 't' status, 's' snapshot, 'h' run the diagnostic (3 cycles).
// Goal Position and Present Position are read together from one SyncRead of
// 116..135, and every read checks the responding ID through the SDK.
#include <cstring>
#include <Dynamixel2Arduino.h>
#include "bundle.h"

Dynamixel2Arduino dxl(Serial3, 84);  // OpenCR DYNAMIXEL direction pin.

constexpr uint8_t kN = 4;
constexpr uint8_t kIds[kN] = {11, 12, 13, 14};
constexpr int32_t kHome[kN] = {2048, 1396, 2504, 2244};  // home (0,-1,0.7,0.3) rad, zero 2048, sign +1
constexpr uint16_t kGoalAddr = 116;
constexpr uint16_t kPresentAddr = 132;
constexpr uint16_t kBundleLen = 20;  // 116..135: Goal Position .. Present Position
constexpr uint16_t kProfileAddr = 112;
constexpr int32_t kProfileVelocity = 20;
constexpr int32_t kWriteTestValue = 21;

int32_t minTick[kN]{}, maxTick[kN]{};

DYNAMIXEL::InfoSyncReadInst_t readAllReq{};
DYNAMIXEL::XELInfoSyncRead_t readAllXel[kN]{};
uint8_t readAllBuf[kN][24]{};

DYNAMIXEL::InfoSyncReadInst_t readOneReq{};
DYNAMIXEL::XELInfoSyncRead_t readOneXel{};
uint8_t readOneBuf[32]{};

int16_t s16(const uint8_t *p) { int16_t v; std::memcpy(&v, p, 2); return v; }
int32_t s32(const uint8_t *p) { int32_t v; std::memcpy(&v, p, 4); return v; }

uint8_t syncReadAll(uint16_t addr, uint16_t len, uint32_t timeout) {
  readAllReq.is_info_changed = true;
  readAllReq.addr = addr;
  readAllReq.addr_length = len;
  readAllReq.p_xels = readAllXel;
  readAllReq.xel_count = kN;
  for (uint8_t i = 0; i < kN; ++i) {
    readAllXel[i].id = kIds[i];
    readAllXel[i].p_recv_buf = readAllBuf[i];
    readAllXel[i].error = 0xff;
  }
  return dxl.syncRead(&readAllReq, timeout);
}

uint8_t syncReadOne(uint8_t id, uint16_t addr, uint16_t len, uint32_t timeout, uint8_t &error) {
  readOneReq.is_info_changed = true;
  readOneReq.addr = addr;
  readOneReq.addr_length = len;
  readOneReq.p_xels = &readOneXel;
  readOneReq.xel_count = 1;
  readOneXel.id = id;
  readOneXel.p_recv_buf = readOneBuf;
  readOneXel.error = 0xff;
  const uint8_t got = dxl.syncRead(&readOneReq, timeout);
  error = readOneXel.error;
  return got;
}

bool writeS32(uint8_t id, uint16_t addr, int32_t value, bool &ack, uint8_t &status, uint16_t &lib) {
  ack = dxl.write(id, addr, reinterpret_cast<uint8_t *>(&value), 4, 30);
  status = dxl.getLastStatusPacketError();
  lib = static_cast<uint16_t>(dxl.getLastLibErrCode());
  return ack && status == 0;
}

bool torqueAllOff() {
  if (syncReadAll(64, 1, 30) != kN) return false;
  for (uint8_t i = 0; i < kN; ++i) {
    if (readAllXel[i].error != 0 || readAllBuf[i][0] != 0) return false;
  }
  return true;
}

Bundle readBundle(uint8_t id) {
  Bundle b{false, 0xff, 0, 0};
  for (uint8_t attempt = 0; attempt < 3; ++attempt) {
    uint8_t error = 0xff;
    if (syncReadOne(id, kGoalAddr, kBundleLen, 30, error) == 1 && error == 0) {
      b.ok = true;
      b.error = error;
      b.goal = s32(readOneBuf);
      b.present = s32(readOneBuf + 16);
      return b;
    }
    b.error = error;
    delay(2);
  }
  return b;
}

uint8_t readByte(uint8_t id, uint16_t addr, uint8_t &value) {
  uint8_t error = 0xff;
  if (syncReadOne(id, addr, 1, 30, error) == 1 && error == 0) {
    value = readOneBuf[0];
    return 1;
  }
  return 0;
}

bool readReg32(uint8_t id, uint16_t addr, int32_t &value) {
  uint8_t error = 0xff;
  if (syncReadOne(id, addr, 4, 30, error) == 1 && error == 0) {
    value = s32(readOneBuf);
    return true;
  }
  return false;
}

void printBundle(const char *tag, uint8_t id, int32_t want, int32_t dt, const Bundle &b) {
  Serial.print("bundle,");
  Serial.print(tag);
  Serial.print(",id=");
  Serial.print(id);
  Serial.print(",want=");
  Serial.print(want);
  Serial.print(",dt_ms=");
  Serial.print(dt);
  Serial.print(",goal=");
  if (b.ok) Serial.print(b.goal); else Serial.print("no_reply");
  Serial.print(",present=");
  if (b.ok) Serial.print(b.present); else Serial.print("no_reply");
  Serial.print(",status_error=");
  Serial.println(b.error);
}

void printMeta(uint8_t id, int32_t dt) {
  uint8_t torque = 0xff, mode = 0xff, drive = 0xff;
  const uint8_t gotTorque = readByte(id, 64, torque);
  const uint8_t gotMode = readByte(id, 11, mode);
  const uint8_t gotDrive = readByte(id, 10, drive);
  Serial.print("meta,id=");
  Serial.print(id);
  Serial.print(",dt_ms=");
  Serial.print(dt);
  Serial.print(",torque_ok=");
  Serial.print(gotTorque);
  Serial.print(",torque=");
  if (gotTorque) Serial.print(torque); else Serial.print("no_reply");
  Serial.print(",mode_ok=");
  Serial.print(gotMode);
  Serial.print(",mode=");
  if (gotMode) Serial.print(mode); else Serial.print("no_reply");
  Serial.print(",drive_ok=");
  Serial.print(gotDrive);
  Serial.print(",drive=");
  if (gotDrive) Serial.print(drive); else Serial.print("no_reply");
  Serial.println();
}

bool preflight() {
  Serial.println("probe_begin");
  if (syncReadAll(64, 1, 30) != kN) { Serial.println("error=torque_read_incomplete"); return false; }
  for (uint8_t i = 0; i < kN; ++i) {
    Serial.print("preflight,id=");
    Serial.print(kIds[i]);
    Serial.print(",torque=");
    Serial.print(readAllXel[i].error == 0 ? readAllBuf[i][0] : 0xff);
    Serial.println();
    if (readAllXel[i].error != 0 || readAllBuf[i][0] != 0) {
      Serial.println("error=torque_on_or_unreadable");
      return false;
    }
  }
  if (syncReadAll(11, 1, 30) != kN) { Serial.println("error=mode_read_incomplete"); return false; }
  for (uint8_t i = 0; i < kN; ++i) {
    Serial.print("preflight,id=");
    Serial.print(kIds[i]);
    Serial.print(",mode=");
    Serial.print(readAllXel[i].error == 0 ? readAllBuf[i][0] : 0xff);
    Serial.println();
    if (readAllXel[i].error != 0 || readAllBuf[i][0] != 3) {
      Serial.println("error=mode_not_position");
      return false;
    }
  }
  if (syncReadAll(10, 1, 30) != kN) { Serial.println("error=drive_read_incomplete"); return false; }
  for (uint8_t i = 0; i < kN; ++i) {
    Serial.print("preflight,id=");
    Serial.print(kIds[i]);
    Serial.print(",drive=");
    Serial.print(readAllXel[i].error == 0 ? readAllBuf[i][0] : 0xff);
    Serial.println();
    if (readAllXel[i].error != 0 || (readAllBuf[i][0] & 0x0c) != 0) {
      Serial.println("error=drive_mode_blocks_probe");
      return false;
    }
  }
  if (syncReadAll(52, 4, 30) != kN) { Serial.println("error=min_limit_read_incomplete"); return false; }
  for (uint8_t i = 0; i < kN; ++i) {
    if (readAllXel[i].error != 0) { Serial.println("error=min_limit_status"); return false; }
    minTick[i] = s32(readAllBuf[i]);
  }
  if (syncReadAll(48, 4, 30) != kN) { Serial.println("error=max_limit_read_incomplete"); return false; }
  for (uint8_t i = 0; i < kN; ++i) {
    if (readAllXel[i].error != 0) { Serial.println("error=max_limit_status"); return false; }
    maxTick[i] = s32(readAllBuf[i]);
    Serial.print("limits,id=");
    Serial.print(kIds[i]);
    Serial.print(",min=");
    Serial.print(minTick[i]);
    Serial.print(",max=");
    Serial.print(maxTick[i]);
    Serial.print(",home=");
    Serial.println(kHome[i]);
    if (kHome[i] < minTick[i] || kHome[i] > maxTick[i] || kHome[i] < 0 || kHome[i] > 4095) {
      Serial.println("error=home_outside_limits");
      return false;
    }
  }
  return torqueAllOff();
}

void runAxis(uint8_t index, uint8_t cycle) {
  const uint8_t id = kIds[index];
  const int32_t home = kHome[index];
  Serial.print("axis_begin,cycle=");
  Serial.print(cycle);
  Serial.print(",id=");
  Serial.println(id);

  Bundle before = readBundle(id);
  printBundle("pre", id, home, 0, before);
  if (!before.ok) return;

  // Control: prove the write path with a non-goal RAM register, changing it away
  // from the value it should already hold and back again.
  bool ack = false;
  uint8_t status = 0xff;
  uint16_t lib = 0;
  int32_t got = 0;
  writeS32(id, kProfileAddr, kWriteTestValue, ack, status, lib);
  const bool read21 = readReg32(id, kProfileAddr, got);
  const int32_t value21 = read21 ? got : -1;
  writeS32(id, kProfileAddr, kProfileVelocity, ack, status, lib);
  const bool read20 = readReg32(id, kProfileAddr, got);
  const int32_t value20 = read20 ? got : -1;
  Serial.print("write_control,id=");
  Serial.print(id);
  Serial.print(",want21=");
  Serial.print(kWriteTestValue);
  Serial.print(",got21=");
  if (read21) Serial.print(value21); else Serial.print("no_reply");
  Serial.print(",want20=");
  Serial.print(kProfileVelocity);
  Serial.print(",got20=");
  if (read20) Serial.print(value20); else Serial.print("no_reply");
  Serial.println();

  if (!torqueAllOff()) { Serial.println("abort=torque_not_off"); return; }

  writeS32(id, kGoalAddr, home, ack, status, lib);
  Serial.print("write_goal,id=");
  Serial.print(id);
  Serial.print(",want=");
  Serial.print(home);
  Serial.print(",ack=");
  Serial.print(ack);
  Serial.print(",status_error=");
  Serial.print(status);
  Serial.print(",lib_error=");
  Serial.println(lib);

  const Bundle home0 = readBundle(id);
  printBundle("home", id, home, 0, home0);
  printMeta(id, 0);
  delay(10);
  const Bundle home10 = readBundle(id);
  printBundle("home", id, home, 10, home10);
  delay(90);
  const Bundle home100 = readBundle(id);
  printBundle("home", id, home, 100, home100);
  delay(900);
  const Bundle home1000 = readBundle(id);
  printBundle("home", id, home, 1000, home1000);
  printMeta(id, 1000);

  if (!torqueAllOff()) { Serial.println("abort=torque_not_off_before_sentinel"); return; }
  int32_t sentinel = home + 64;
  if (sentinel > maxTick[index] - 1) sentinel = home - 64;
  if (sentinel < minTick[index] + 1) sentinel = (home + minTick[index] + 1) / 2;
  if (sentinel == home) sentinel = home + 1;
  writeS32(id, kGoalAddr, sentinel, ack, status, lib);
  Serial.print("write_sentinel,id=");
  Serial.print(id);
  Serial.print(",want=");
  Serial.print(sentinel);
  Serial.print(",ack=");
  Serial.print(ack);
  Serial.print(",status_error=");
  Serial.print(status);
  Serial.print(",lib_error=");
  Serial.println(lib);
  const Bundle sentinel0 = readBundle(id);
  printBundle("sentinel", id, sentinel, 0, sentinel0);
  delay(50);
  const Bundle sentinel50 = readBundle(id);
  printBundle("sentinel", id, sentinel, 50, sentinel50);

  Bundle finalHome = readBundle(id);
  bool restored = finalHome.ok && finalHome.goal == home;
  if (!restored) {
    if (!torqueAllOff()) { Serial.println("abort=torque_not_off_before_restore"); return; }
    writeS32(id, kGoalAddr, home, ack, status, lib);
    finalHome = readBundle(id);
    restored = finalHome.ok && finalHome.goal == home;
  }
  printBundle("restore", id, home, 0, finalHome);

  const bool controlOk = read21 && value21 == kWriteTestValue && read20 && value20 == kProfileVelocity;
  const bool homeHold0 = home0.ok && home0.goal == home;
  const bool homeHold10 = home10.ok && home10.goal == home;
  const bool homeHold100 = home100.ok && home100.goal == home;
  const bool homeHold1000 = home1000.ok && home1000.goal == home;
  const bool sentinelHold0 = sentinel0.ok && sentinel0.goal == sentinel;
  const bool sentinelHold50 = sentinel50.ok && sentinel50.goal == sentinel;
  const bool presentMoved = home1000.ok && before.ok && home1000.present != before.present;
  Serial.print("axis_summary,cycle=");
  Serial.print(cycle);
  Serial.print(",id=");
  Serial.print(id);
  Serial.print(",write_control_ok=");
  Serial.print(controlOk);
  Serial.print(",home_hold_0=");
  Serial.print(homeHold0);
  Serial.print(",home_hold_10=");
  Serial.print(homeHold10);
  Serial.print(",home_hold_100=");
  Serial.print(homeHold100);
  Serial.print(",home_hold_1000=");
  Serial.print(homeHold1000);
  Serial.print(",sentinel_hold_0=");
  Serial.print(sentinelHold0);
  Serial.print(",sentinel_hold_50=");
  Serial.print(sentinelHold50);
  Serial.print(",present_moved=");
  Serial.print(presentMoved);
  Serial.print(",restored=");
  Serial.println(restored);
}

void runDiagnostic() {
  if (!preflight()) { Serial.println("probe_end,error=preflight"); return; }
  for (uint8_t cycle = 0; cycle < 3; ++cycle) {
    for (uint8_t i = 0; i < kN; ++i) runAxis(i, cycle);
    delay(200);
  }
  Serial.println("probe_end,ok");
}

void printSnapshot() {
  Serial.print("state");
  if (syncReadAll(126, 10, 30) != kN) { Serial.println(",error=incomplete"); return; }
  for (uint8_t i = 0; i < kN; ++i) {
    Serial.print(",pos=");
    Serial.print(readAllXel[i].error == 0 ? s32(readAllBuf[i] + 6) : 0);
  }
  Serial.println();
}

void printStatus() {
  uint8_t torque = 0xff, mode = 0xff, drive = 0xff;
  Serial.print("status,probe=home1,torque_all_off=");
  Serial.print(torqueAllOff() ? 1 : 0);
  Serial.print(",usb=115200");
  Serial.println();
  for (uint8_t i = 0; i < kN; ++i) {
    Serial.print("axis,id=");
    Serial.print(kIds[i]);
    Serial.print(",torque=");
    if (readByte(kIds[i], 64, torque)) Serial.print(torque); else Serial.print("no_reply");
    Serial.print(",mode=");
    if (readByte(kIds[i], 11, mode)) Serial.print(mode); else Serial.print("no_reply");
    Serial.print(",drive=");
    if (readByte(kIds[i], 10, drive)) Serial.print(drive); else Serial.print("no_reply");
    Serial.println();
  }
}

void setup() {
  Serial.begin(115200);
  pinMode(BDPIN_DXL_PWR_EN, OUTPUT);
  digitalWrite(BDPIN_DXL_PWR_EN, HIGH);
  dxl.begin(3000000);
  dxl.setPortProtocolVersion(2.0);
  delay(500);
  Serial.println("ready=home_probe");
}

void loop() {
  const int c = Serial.read();
  if (c == 't') printStatus();
  else if (c == 's') printSnapshot();
  else if (c == 'h') runDiagnostic();
}
