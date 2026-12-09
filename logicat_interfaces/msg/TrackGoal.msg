# planning -> control: one base motion (docs: notes plan "7. 메시지"). control only executes it.
# A new TrackGoal (new id) replaces the running one; that one ends CANCELED.

uint8 NORMAL   = 0     # follow `path` forward; approach_distance > 0: the last part in APPROACH (slow, precise)
uint8 REVERSE  = 1     # follow `path` backward, facing along each pose
uint8 STRAIGHT = 2     # drive `distance` along the current heading (negative = backward)
uint8 SPIN     = 3     # turn in place by `angle` (+ = counterclockwise)
uint8 STOP     = 4     # stop the running motion

uint32 id                  # increases per motion; TrackStatus.id answers it
uint8 mode
nav_msgs/Path path         # NORMAL, REVERSE (map frame)
float32 approach_distance  # NORMAL [m], 0 = no APPROACH part
bool precise_end           # NORMAL/REVERSE: end within the precise tolerance and turn to the last pose's heading
float32 distance           # STRAIGHT [m]
float32 angle              # SPIN [rad]
