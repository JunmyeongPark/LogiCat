// Row IDs of the hardware state machine that are decided in code (docs/state-machine-design.md 9.3).
#include <gtest/gtest.h>

#include <string>
#include <vector>

#include "logicat_mission/state/hardware_state_machine.hpp"

using logicat_mission::fault_row;

namespace
{
const auto fault = logicat_mission::make_fault;
}  // namespace

TEST(HardwareRows, MonitorViolationIsH4)
{
  EXPECT_EQ(fault_row({fault("H05", "/odom silent 0.80 s")}), "H4");
  EXPECT_EQ(fault_row({fault("H04", "battery 10.90 V")}), "H4");
}

TEST(HardwareRows, EmergencyStopIsH4)
{
  EXPECT_EQ(fault_row({fault("H07", "estop received")}), "H4");
}

TEST(HardwareRows, MissionUnrecoverableIsH5)
{
  EXPECT_EQ(fault_row({fault("F42", "mission unrecoverable: no way to the bin")}), "H5");
}

TEST(HardwareRows, MonitorAndMissionTogetherIsH4)
{
  // A monitor violation at the same tick is the cause the operator has to fix first.
  EXPECT_EQ(fault_row({fault("H05", "/odom silent 0.80 s"), fault("F42", "mission unrecoverable: x")}), "H4");
}

TEST(HardwareRows, NotReadyPrefix)
{
  EXPECT_STREQ(logicat_mission::kNotReadyPrefix, "not ready: ");
}
