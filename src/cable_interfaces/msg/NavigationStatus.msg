# Navigation system status
std_msgs/Header header

# Current navigation mode
uint8 MANUAL = 0
uint8 CABLE_FOLLOWING = 1
uint8 WAYPOINT_NAVIGATION = 2
uint8 SEARCH_PATTERN = 3
uint8 EMERGENCY_SURFACE = 4
uint8 mode

# Current target
geometry_msgs/PoseStamped target_pose

# Navigation errors
float32 cross_track_error
float32 heading_error
float32 depth_error

# Safety status
bool safety_limits_active
bool communication_ok
bool localization_ok
bool control_ok

# Emergency status
bool emergency_stop
string emergency_reason