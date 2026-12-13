# A detected ArUco marker. map_pose is filled only when the camera-to-map
# transform was available at the image timestamp.
std_msgs/Header header
int32 aruco_id
geometry_msgs/PoseStamped camera_pose
geometry_msgs/PoseStamped map_pose
bool map_pose_valid
float32 reprojection_error_px
float32 distance_m
