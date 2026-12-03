# One state transition of the hardware or mission state machine, on /mission/events.
# The reference log for experiments and debugging.

uint8 MACHINE_HARDWARE=0
uint8 MACHINE_MISSION=1

std_msgs/Header header
uint8 machine
uint8 from_state          # HwState.* or MissionState.* constants
uint8 to_state
string reason
FaultCode fault           # code "" if the transition is not caused by a fault
string state_line         # status line after the transition
