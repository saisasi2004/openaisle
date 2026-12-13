# One analytics event. event_id must be stable so replays are deduplicated.
string event_id
string event_type
builtin_interfaces/Time stamp
string robot_id
string task_id
string task_type
int64 order_id
string sku_id
string location_id
string aisle_id
string grasp_type
string pick_id
string attempt_id
int32 attempt_no
string outcome                       # SUCCESS, FAILURE or UNKNOWN
string failure_reason
string state
float64 value
string payload_json
