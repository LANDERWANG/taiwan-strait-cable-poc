# Cable detection result
std_msgs/Header header

# Detection confidence (0.0 - 1.0)
float32 confidence

# Segmentation mask (same size as input image)
sensor_msgs/Image mask

# Cable centerline points in image coordinates
geometry_msgs/Point32[] centerline

# Cable direction vector (normalized)
geometry_msgs/Vector3 direction

# Cross-track error (meters, + = right of cable)
float32 cross_track_error

# Along-track distance to next waypoint
float32 along_track_distance

# Detection status
uint8 DETECTED = 0
uint8 LOST = 1
uint8 SEARCHING = 2
uint8 status