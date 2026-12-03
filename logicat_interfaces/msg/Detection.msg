# One object or bin seen in a single wrist-camera view (camera optical frame), from the PC perception.

string object_class           # FloorObject.CLASS_* or "bin_can" / "bin_plastic" / "bin_paper"
uint8 posture                 # FloorObject.POSTURE_*
geometry_msgs/Point position  # centre [m], camera optical frame (header of the Detect result)
float32 yaw                   # long axis in the floor plane [rad], 0 if not defined; measured counterclockwise
                              # (seen from above) from the camera's forward direction projected on the floor
float32 height                # top above the floor [m]
float32 confidence
bool partial                  # touches the image border or the jaw mask
