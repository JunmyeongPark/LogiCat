# planning -> control: one arm / gripper action. control decides how (IK now, a VLA policy later).
# A new ArmGoal (new id) replaces the running one; that one ends CANCELED.

uint8 POSE  = 0        # move to a named pose (pose_name); joint1 overrides joint1 when not NaN
uint8 PICK  = 1        # pick the object at `target`
uint8 PLACE = 2        # place the held object into bin `bin_class` or on the floor ("floor")
uint8 GRIP  = 3        # gripper only: grip_open true = open, false = close
uint8 STOP  = 4        # stop the arm

uint32 id
uint8 mode
string pose_name                    # POSE: drive / observe / carry / bin_look
float32 joint1                      # POSE [rad], NaN = the pose's own value
geometry_msgs/PointStamped target   # PICK: object centre, PLACE: release point (any frame with TF to base_link)
string object_class                 # PICK: FloorObject.CLASS_*
uint8 posture                       # PICK: FloorObject.POSTURE_*
float32 yaw                         # PICK: long axis of a lying object on the floor [rad]
float32 grasp_height_ratio          # PICK: grasp at this fraction of the object height, 0 = control default
float32 object_height               # PICK [m], 0 = unknown
string bin_class                    # PLACE: bin_can / bin_plastic / bin_paper / floor
bool grip_open                      # GRIP
