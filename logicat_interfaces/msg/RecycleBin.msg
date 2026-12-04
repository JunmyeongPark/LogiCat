# A recycle bin. Position comes from the config file if given, otherwise from search.
# Bin-first mission: the config gives only rough poses; the material is decided by the AprilTag at the
# bin centre (BIN_CHECK), and bin_class stays "" until then.

string BIN_CAN="can"          # takes FloorObject.CLASS_CAN
string BIN_PLASTIC="plastic"  # takes FloorObject.CLASS_BOTTLE
string BIN_PAPER="paper"      # takes FloorObject.CLASS_CARTON

uint8 SOURCE_CONFIG=0
uint8 SOURCE_DETECTED=1

uint8 STATUS_UNKNOWN=0      # material not known yet
uint8 STATUS_CHECKING=1     # BIN_CHECK is reading the tag
uint8 STATUS_CONFIRMED=2    # material from the tag; pose refined from the tag pose
uint8 STATUS_FAILED=3       # tag not read after the retries -> mission fault F32

string bin_class
geometry_msgs/PoseStamped pose   # map frame; orientation = direction the robot should face to place
uint8 source
uint8 status                     # STATUS_*
int32 tag_id                     # AprilTag id; valid only when status == STATUS_CONFIRMED (id 0 is a real tag,
                                 # so never read it by value alone: 0 is also the field default)
