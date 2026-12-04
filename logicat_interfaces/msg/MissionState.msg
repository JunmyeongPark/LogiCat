# Mission (lower) state machine, published by planning_master on /mission/state (transient local).

uint8 WAIT=0
uint8 SEARCH=1
uint8 PATH_PLANNING=2
uint8 PATH_TRACKING=3
uint8 PICK=4
uint8 PLACE=5
uint8 FAULT=6
uint8 DONE=7

# What PATH_PLANNING / PATH_TRACKING are working toward; decides the state after arrival.
uint8 TASK_NONE=0
uint8 TASK_SEARCH_VIEWPOINT=1
uint8 TASK_OBJECT=2
uint8 TASK_BIN=3
uint8 TASK_RETREAT=4
uint8 TASK_HOME=5           # back to the start pose after the last object

# Mission phase (docs/mission-flow.md)
uint8 PHASE_ROUTE=0         # toward the bins along the route viewpoints, recording objects
uint8 PHASE_DELIVER=1       # bin materials known: carry the recorded objects
uint8 PHASE_EXPLORE=2       # not all objects seen: frontier exploration
uint8 PHASE_RETURN=3        # all placed (or nothing left to find): back to the start

# path_tracker driving mode (passed to Nav2 FollowPath as controller / goal checker ids)
uint8 MODE_NONE=0
uint8 MODE_NORMAL=1
uint8 MODE_APPROACH=2
uint8 MODE_RETREAT=3

std_msgs/Header header
uint8 state
uint8 task_kind
int32 target_id           # FloorObject.id for TASK_OBJECT, bin index for TASK_BIN, -1 otherwise
uint8 attempt             # attempts at the current task
uint8 tracking_mode
uint8 phase
uint8 objects_found
uint8 objects_placed
uint8 objects_goal
FaultCode fault           # last mission fault (code "" if none)
bool recoverable
# Status line for narration, e.g. "State: PICK | object: can | target: 0.24 m, left 12 deg | attempt: 1"
string state_line
