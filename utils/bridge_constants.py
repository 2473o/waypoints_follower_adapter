GOALS_TOPIC = '/bridge_waypoint_goals_json'
CANCEL_TOPIC = '/bridge_waypoint_cancel'
STATUS_TOPIC = '/bridge_waypoint_status'
INDEX_TOPIC = '/bridge_waypoint_index'

TASK_FOLLOW_WAYPOINTS = 'follow_waypoints'
TASK_NAVIGATE_THROUGH_POSES = 'navigate_through_poses'
TASK_NAVIGATE_TO_POSE = 'navigate_to_pose'

FOLLOW_WAYPOINTS_ACTION = 'bridge_follow_waypoints'
NAVIGATE_THROUGH_POSES_ACTION = 'bridge_navigate_through_poses'
NAVIGATE_TO_POSE_ACTION = 'bridge_navigate_to_pose'

LOCAL_FOLLOW_WAYPOINTS_ACTION = '/follow_waypoints'
LOCAL_NAVIGATE_TO_POSE_ACTION = '/navigate_to_pose'

FOLLOW_WAYPOINTS_ACTION_TYPE = 'nav2_msgs/action/FollowWaypoints'
NAVIGATE_TO_POSE_ACTION_TYPE = 'nav2_msgs/action/NavigateToPose'

WAYPOINT_FOLLOWER_STATE_SERVICE = '/waypoint_follower/get_state'
BT_NAVIGATOR_STATE_SERVICE = '/bt_navigator/get_state'

TERMINAL_STATES = ('succeeded', 'failed', 'canceled', 'rejected')
REMOTE_ACCEPT_TIMEOUT_SEC = 2.0
REQUIRED_FRAME_ID = 'map'
