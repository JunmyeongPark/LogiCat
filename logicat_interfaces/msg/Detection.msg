# One object or bin seen in a single wrist-camera view (camera optical frame), from the PC perception.

string object_class           # FloorObject.CLASS_*, "bin_can" / "bin_plastic" / "bin_paper", or "bin_tag"
                              # (AprilTag at the centre of a recycle bin, id in tag_id)
uint8 posture                 # FloorObject.POSTURE_*
geometry_msgs/Point position  # centre [m], camera optical frame (header of the Detect result)
float32 yaw                   # long axis in the floor plane [rad], 0 if not defined; measured counterclockwise
                              # (seen from above) from the camera's forward direction projected on the floor
float32 height                # top above the floor [m]
float32 confidence
bool partial                  # touches the image border or the jaw mask
bool size_off                 # the class is the VLM's although the fitted size is outside that class's range
                              # (vlm_size_trust): good enough to record, not to rename a recorded object
int32[4] bbox                 # x1 y1 x2 y2 [px] in the color image (which side a partial one is cut on); 0 for tags
int32 tag_id                  # AprilTag id when object_class == "bin_tag"; the tag decides the bin material
