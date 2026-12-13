# Heartbeat published by each GooseBot at /<namespace>/status.
# battery_source is BMS for real battery data, SIMULATED_ESTIMATE otherwise.
std_msgs/Header header
string robot_id
geometry_msgs/Pose2D pose            # in header.frame_id (the shared map frame)
float64 pose_stamp                   # seconds; time the pose transform was valid
bool localized
bool nav_ready
bool manip_ready
string active_tool                   # MECHANICAL_GRIP or PNEUMATIC_SUCTION
float32 battery_pct                  # NaN when unknown
string battery_source
bool charging
bool estopped
string aisle_id
string fault                         # empty when healthy
