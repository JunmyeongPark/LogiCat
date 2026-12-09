# control -> planning: state of the ArmGoal with the same id. RUNNING at 10 Hz, the end state once.

uint8 RUNNING   = 0
uint8 SUCCEEDED = 1
uint8 FAILED    = 2
uint8 CANCELED  = 3

uint32 id
uint8 state
string phase                        # "open", "approach", "descend", "close", "check", "lift", "release", "move" ...
bool holding                        # the gripper holds an object (gripper position above closed + margin)
float32 gripper_position            # gripper_left_joint [m]
logicat_interfaces/FaultCode fault  # FAILED: F20 / F21 / F22 / F30 / F90
