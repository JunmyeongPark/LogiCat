# control -> planning: state of the TrackGoal with the same id. RUNNING at 10 Hz, the end state once.

uint8 RUNNING   = 0
uint8 SUCCEEDED = 1
uint8 FAILED    = 2
uint8 CANCELED  = 3        # STOP, replaced by a new TrackGoal, or /estop

uint8 MODE_NONE     = 0
uint8 MODE_NORMAL   = 1
uint8 MODE_APPROACH = 2
uint8 MODE_REVERSE  = 3
uint8 MODE_STRAIGHT = 4
uint8 MODE_SPIN     = 5

# error_code when FAILED (numbers kept from nav2_msgs/FollowPath so the mission reads them as before)
uint16 ERROR_NONE         = 0
uint16 ERROR_UNKNOWN      = 100
uint16 ERROR_TF           = 102    # no pose
uint16 ERROR_INVALID_PATH = 103    # empty path / not in the map frame
uint16 ERROR_NO_PROGRESS  = 105    # progress check (off by default)
uint16 ERROR_OFF_PATH     = 106    # lateral error above the limit
uint16 ERROR_TIMEOUT      = 107    # time budget (off by default)

uint32 id
uint8 state
uint8 mode
uint16 error_code
string detail
float32 remaining          # path length left [m] (STRAIGHT: distance left, SPIN: angle left [rad])
float32 lateral_error      # [m]
bool commanding            # the controller commands a non-zero motion (planning's stuck check compares /cmd_vel)
