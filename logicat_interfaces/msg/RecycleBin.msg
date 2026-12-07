# A recycle bin. Approximate position comes from the config file; the AprilTag at its centre decides the
# material (tag id -> material is a parameter) and refines the position.

string BIN_CAN="can"          # takes FloorObject.CLASS_CAN
string BIN_PLASTIC="plastic"  # takes FloorObject.CLASS_BOTTLE
string BIN_PAPER="paper"      # takes FloorObject.CLASS_CARTON

uint8 SOURCE_CONFIG=0
uint8 SOURCE_DETECTED=1
uint8 SOURCE_TAG=2            # material read from the AprilTag (or inferred from the other two tags)

string bin_class                 # "" while the material is not known yet
geometry_msgs/PoseStamped pose   # map frame; orientation = direction the robot should face to place
uint8 source
int32 tag_id                     # -1 until a tag is read
