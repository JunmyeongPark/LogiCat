# A recycle bin. Position comes from the config file if given, otherwise from search.

string BIN_CAN="can"          # takes FloorObject.CLASS_CAN
string BIN_PLASTIC="plastic"  # takes FloorObject.CLASS_BOTTLE
string BIN_PAPER="paper"      # takes FloorObject.CLASS_CARTON

uint8 SOURCE_CONFIG=0
uint8 SOURCE_DETECTED=1

string bin_class
geometry_msgs/PoseStamped pose   # map frame; orientation = direction the robot should face to place
uint8 source
