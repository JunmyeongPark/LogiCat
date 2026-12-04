# A floor object tracked by target_planner (map frame).

# Class names are shared with the classifier and the VLA plan.
string CLASS_CAN="can"
string CLASS_BOTTLE="bottle"
string CLASS_CARTON="carton"
string CLASS_UNKNOWN="unknown"

uint8 POSTURE_UNKNOWN=0
uint8 POSTURE_STANDING=1
uint8 POSTURE_LYING=2

uint8 STATUS_DETECTED=0     # seen once
uint8 STATUS_CONFIRMED=1    # seen again and class decided
uint8 STATUS_PICKED=2
uint8 STATUS_PLACED=3
uint8 STATUS_UNREACHABLE=4
uint8 STATUS_CLEARING=5     # blocks the path, being moved away (CLEAR_PATH)
uint8 STATUS_RELOCATED=6    # moved behind the robot; pose = where it was put down, still to be collected

int32 id
string object_class
uint8 posture
geometry_msgs/PoseStamped pose   # centre on the floor; yaw = long axis for lying objects
float32 height                   # top above the floor [m]
float32 confidence               # classifier probability
uint8 status
uint8 attempts
