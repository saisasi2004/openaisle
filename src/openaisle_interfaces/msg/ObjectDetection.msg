# An object segmented from RGB-D data inside a slot or bin volume.
geometry_msgs/PoseStamped pose       # object centre, front face normal along +x
geometry_msgs/Vector3 size           # estimated extent in metres
float32 confidence
int32 point_count
