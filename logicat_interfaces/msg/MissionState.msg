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
uint8 objects_found
uint8 objects_placed
uint8 objects_goal
FaultCode fault           # last mission fault (code "" if none)
bool recoverable
# Status line for narration, e.g. "State: PICK | object: can | target: 0.24 m, left 12 deg | attempt: 1"
string state_line
