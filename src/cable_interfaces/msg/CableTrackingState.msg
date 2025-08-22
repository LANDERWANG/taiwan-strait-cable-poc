# Cable tracking state
std_msgs/Header header

# Current tracking mode
uint8 FOLLOWING = 0
uint8 SEARCHING = 1
uint8 LOST = 2
uint8 RECOVERING = 3
uint8 MANUAL = 4
uint8 mode

# Last known cable position
geometry_msgs/PoseStamped last_cable_pose

# Time since last detection
builtin_interfaces/Duration time_since_detection

# Tracking quality metrics
float32 tracking_confidence
float32 position_uncertainty
float32 heading_uncertainty

# Recovery status
bool is_recovering
string recovery_strategy