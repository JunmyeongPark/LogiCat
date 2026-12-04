# Mission (lower) state machine, published by planning_master on /mission/state (transient local).

uint8 WAIT=0
uint8 SEARCH=1
uint8 PATH_PLANNING=2
uint8 PATH_TRACKING=3
uint8 PICK=4
uint8 PLACE=5
uint8 FAULT=6
uint8 DONE=7
# Bin-first mission (docs/mission-bin-first-plan.md, state-machine-changes.html#flow). Appended so the
# numbers above (hardware camera.mission_states, logs) keep their meaning.
uint8 CLEAR_PATH=8        # move an object that blocks the path behind the robot (RelocateObject action)
uint8 BIN_CHECK=9         # read the AprilTag at the bin centre -> bin material
uint8 EXPLORE=10          # explore_lite on the coverage map, only while object classes are still missing

# What PATH_PLANNING / PATH_TRACKING are working toward; decides the state after arrival.
uint8 TASK_NONE=0
uint8 TASK_SEARCH_VIEWPOINT=1
uint8 TASK_OBJECT=2
uint8 TASK_BIN=3
uint8 TASK_RETREAT=4
uint8 TASK_BIN_VIEW=5     # stand in front of a bin whose material is not known yet, then BIN_CHECK
uint8 TASK_HOME=6         # drive back to the start pose, then DONE

# Mission phase (context, not a state): decides the next target after a task ends.
uint8 PHASE_NONE=0
uint8 PHASE_ADVANCE=1     # drive toward the bins, record objects, clear blocking objects
uint8 PHASE_BINS=2        # identify the bins by AprilTag, place what is carried
uint8 PHASE_COLLECT=3     # collect the recorded objects one by one
uint8 PHASE_EXPLORE=4     # frontier exploration for object classes still missing
uint8 PHASE_RETURN=5      # back to the start pose

# path_tracker driving mode (passed to Nav2 FollowPath as controller / goal checker ids)
uint8 MODE_NONE=0
uint8 MODE_NORMAL=1
uint8 MODE_APPROACH=2
uint8 MODE_RETREAT=3

std_msgs/Header header
uint8 state
uint8 phase               # PHASE_*
uint8 task_kind
int32 target_id           # FloorObject.id for TASK_OBJECT, bin index for TASK_BIN and TASK_BIN_VIEW, -1 otherwise
uint8 attempt             # attempts at the current task
uint8 tracking_mode
uint8 objects_found
uint8 objects_placed
uint8 objects_goal
uint8 bins_confirmed      # bins whose material is known from their AprilTag (0-3)
FaultCode fault           # last mission fault (code "" if none)
bool recoverable
# Status line for narration, e.g. "State: PICK | object: can | target: 0.24 m, left 12 deg | attempt: 1"
string state_line
