# Every recycle bin the mission knows (planning_master /mission/bins, reliable + transient_local, depth 1).
# Sent when anything in it changes (tag read, material inferred, position refined, bin front checked).
std_msgs/Header header         # frame_id = map
RecycleBin[] bins              # array order = the mission's bin index (MissionState.target_id and the task's bin number)
bool[] checked                 # same order: the bin-front look is done (mark_bin_checked); cleared again on a retry (S17)
