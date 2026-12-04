# One fault report. Codes follow docs/state-machine-design.md section 7 (team draft H01-H04, F10-F41
# plus H05, H06, F12). H codes go to the hardware state machine, F codes to the mission state machine.

string NONE=""

# Hardware (hw_supervisor -> FAULT)
string H01_MOTOR_NO_RESPONSE="H01"     # DYNAMIXEL / OpenCR does not answer (detail: motor ID)
string H02_MOTOR_OVERLOAD="H02"        # overload or overheat error bit
string H03_CAMERA_NO_FRAMES="H03"      # wrist D435 color/depth stopped (only checked in SEARCH/PICK/PLACE)
string H04_BATTERY_LOW="H04"           # /battery_state 10 s median below the limit
string H05_DATA_LOST="H05"             # /scan, /odom or /joint_states stopped, or a controller is not active
string H06_LOCALIZATION_STALE="H06"    # map -> odom too old, or PC-Pi clock offset too large
string H07_ESTOP="H07"                 # emergency stop requested (/estop)

# Mission (planning_master reports, mission state machine retries or escalates)
string F10_NOTHING_FOUND="F10"         # full arm scan found no object
string F11_CLASS_UNCLEAR="F11"         # only unknown or partial objects
string F12_CAMERA_POSE_INVALID="F12"   # floor plane fit failed, camera pose unknown
string F20_CANNOT_GRASP="F20"          # out of reach, lying the wrong way, size out of range
string F21_GRASP_MISSED="F21"          # gripper closed on nothing
string F22_DROPPED="F22"               # object lost while carrying
string F30_CANNOT_PLACE="F30"          # bin not found or full
string F31_PLACE_MISSED="F31"          # object fell outside the bin
string F32_BIN_UNIDENTIFIED="F32"      # bin AprilTag not read after the retries (not recoverable: mission stops)
string F40_NO_PATH="F40"               # planner found no path
string F41_TRACKING_FAILED="F41"       # blocked, stuck or timed out while following
string F42_CLEAR_FAILED="F42"          # RelocateObject failed; the object stays an obstacle and the path is replanned
string F50_OBJECTS_MISSING="F50"       # report only, not a FAULT: exploration ended with classes missing, DONE after return.
                                       # detail = missing FloorObject.CLASS_* names joined by "," (e.g. "bottle,carton").
                                       # Carried in MissionState.fault while DONE and in the MissionEvent into DONE.
string F90_MODULE_ERROR="F90"          # no result, rejected, aborted by someone else, inconsistent result, or pick/place timeout (D4, D6)

string code
string detail
