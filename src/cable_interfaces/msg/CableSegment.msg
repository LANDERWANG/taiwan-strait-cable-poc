# Cable segment definition
std_msgs/Header header

# Segment ID
uint32 segment_id

# Start and end points in world coordinates
geometry_msgs/Point start_point
geometry_msgs/Point end_point

# Cable properties
float32 diameter      # Cable diameter in meters
float32 burial_depth  # Burial depth in meters (-1 if unknown)
string material_type  # Cable material type

# Confidence in segment existence
float32 confidence