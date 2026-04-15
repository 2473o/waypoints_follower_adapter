import json
import math
from dataclasses import dataclass
from typing import Dict
from typing import List
from typing import Sequence
from typing import Tuple

from geometry_msgs.msg import PoseStamped

from utils.bridge_constants import REQUIRED_FRAME_ID
from utils.bridge_constants import TASK_FOLLOW_WAYPOINTS
from utils.bridge_constants import TASK_NAVIGATE_THROUGH_POSES
from utils.bridge_constants import TASK_NAVIGATE_TO_POSE


VALID_TASKS = (
    TASK_FOLLOW_WAYPOINTS,
    TASK_NAVIGATE_THROUGH_POSES,
    TASK_NAVIGATE_TO_POSE,
)


@dataclass(frozen=True)
class BridgeGoalPayload:
    task: str
    poses: List[PoseStamped]


def preview_text(payload: str, limit: int = 120) -> str:
    sanitized = payload.replace('\n', ' ')
    if len(sanitized) <= limit:
        return sanitized
    return f'{sanitized[:limit]}...'


def normalize_quaternion(message: PoseStamped) -> None:
    orientation = message.pose.orientation
    norm = math.sqrt(
        orientation.x * orientation.x
        + orientation.y * orientation.y
        + orientation.z * orientation.z
        + orientation.w * orientation.w
    )

    if norm == 0.0:
        orientation.x = 0.0
        orientation.y = 0.0
        orientation.z = 0.0
        orientation.w = 1.0
        return

    orientation.x /= norm
    orientation.y /= norm
    orientation.z /= norm
    orientation.w /= norm


def normalize_and_validate_pose(message: PoseStamped) -> Tuple[PoseStamped, str]:
    normalized_pose = PoseStamped()
    normalized_pose.header = message.header
    normalized_pose.pose = message.pose

    if normalized_pose.header.frame_id != REQUIRED_FRAME_ID:
        return normalized_pose, f'waypoint frame_id must be {REQUIRED_FRAME_ID}'

    values = (
        normalized_pose.pose.position.x,
        normalized_pose.pose.position.y,
        normalized_pose.pose.position.z,
        normalized_pose.pose.orientation.x,
        normalized_pose.pose.orientation.y,
        normalized_pose.pose.orientation.z,
        normalized_pose.pose.orientation.w,
    )
    if not all(math.isfinite(value) for value in values):
        return normalized_pose, 'waypoint contains non-finite values'

    normalize_quaternion(normalized_pose)
    return normalized_pose, ''


def normalize_pose_sequence(poses: Sequence[PoseStamped]) -> Tuple[List[PoseStamped], str]:
    normalized_poses: List[PoseStamped] = []
    for pose in poses:
        normalized_pose, validation_error = normalize_and_validate_pose(pose)
        if validation_error:
            return [], validation_error
        normalized_poses.append(normalized_pose)

    if len(normalized_poses) == 0:
        return [], 'waypoint list must not be empty'

    return normalized_poses, ''


def build_goal_payload(task: str, poses: Sequence[PoseStamped]) -> Tuple[str, str]:
    # 只保留跨发行版最稳定的字段，避免直接传 action message 触发反序列化差异。
    if task not in VALID_TASKS:
        return '', f'unsupported bridge task: {task}'

    normalized_poses, validation_error = normalize_pose_sequence(poses)
    if validation_error:
        return '', validation_error

    payload_poses = []
    for pose_stamped in normalized_poses:
        payload_poses.append(
            {
                'position': {
                    'x': pose_stamped.pose.position.x,
                    'y': pose_stamped.pose.position.y,
                    'z': pose_stamped.pose.position.z,
                },
                'orientation': {
                    'x': pose_stamped.pose.orientation.x,
                    'y': pose_stamped.pose.orientation.y,
                    'z': pose_stamped.pose.orientation.z,
                    'w': pose_stamped.pose.orientation.w,
                },
            }
        )

    return json.dumps(
        {
            'task': task,
            'frame_id': REQUIRED_FRAME_ID,
            'poses': payload_poses,
        },
        separators=(',', ':'),
    ), ''


def decode_goal_payload(payload: str, stamp) -> Tuple[BridgeGoalPayload, str]:
    # 兼容旧载荷: 未显式携带 task 时默认按 follow_waypoints 处理。
    try:
        root = json.loads(payload)
    except json.JSONDecodeError as exc:
        return BridgeGoalPayload(TASK_FOLLOW_WAYPOINTS, []), f'invalid waypoint json: {exc}'

    if not isinstance(root, dict):
        return BridgeGoalPayload(TASK_FOLLOW_WAYPOINTS, []), 'waypoint payload must be a json object'

    task = root.get('task', TASK_FOLLOW_WAYPOINTS)
    if task not in VALID_TASKS:
        return BridgeGoalPayload(TASK_FOLLOW_WAYPOINTS, []), f'unsupported bridge task: {task}'

    frame_id = root.get('frame_id')
    poses = root.get('poses')
    if frame_id != REQUIRED_FRAME_ID:
        return BridgeGoalPayload(task, []), f'waypoint payload frame_id must be {REQUIRED_FRAME_ID}'
    if not isinstance(poses, list) or len(poses) == 0:
        return BridgeGoalPayload(task, []), 'waypoint payload poses must be a non-empty list'

    pose_stamped_list: List[PoseStamped] = []
    for pose_index, pose in enumerate(poses):
        if not isinstance(pose, dict):
            return BridgeGoalPayload(task, []), f'pose[{pose_index}] must be a json object'

        position = pose.get('position')
        orientation = pose.get('orientation')
        if not isinstance(position, dict):
            return BridgeGoalPayload(task, []), f'pose[{pose_index}].position must be a json object'
        if not isinstance(orientation, dict):
            return BridgeGoalPayload(task, []), f'pose[{pose_index}].orientation must be a json object'

        position_dict: Dict[str, object] = position
        orientation_dict: Dict[str, object] = orientation

        x, error = _read_number(position_dict, 'x', f'pose[{pose_index}].position.x')
        if error:
            return BridgeGoalPayload(task, []), error
        y, error = _read_number(position_dict, 'y', f'pose[{pose_index}].position.y')
        if error:
            return BridgeGoalPayload(task, []), error
        z, error = _read_number(position_dict, 'z', f'pose[{pose_index}].position.z')
        if error:
            return BridgeGoalPayload(task, []), error
        qx, error = _read_number(orientation_dict, 'x', f'pose[{pose_index}].orientation.x')
        if error:
            return BridgeGoalPayload(task, []), error
        qy, error = _read_number(orientation_dict, 'y', f'pose[{pose_index}].orientation.y')
        if error:
            return BridgeGoalPayload(task, []), error
        qz, error = _read_number(orientation_dict, 'z', f'pose[{pose_index}].orientation.z')
        if error:
            return BridgeGoalPayload(task, []), error
        qw, error = _read_number(orientation_dict, 'w', f'pose[{pose_index}].orientation.w')
        if error:
            return BridgeGoalPayload(task, []), error

        pose_stamped = PoseStamped()
        pose_stamped.header.frame_id = frame_id
        pose_stamped.header.stamp = stamp
        pose_stamped.pose.position.x = x
        pose_stamped.pose.position.y = y
        pose_stamped.pose.position.z = z
        pose_stamped.pose.orientation.x = qx
        pose_stamped.pose.orientation.y = qy
        pose_stamped.pose.orientation.z = qz
        pose_stamped.pose.orientation.w = qw
        normalize_quaternion(pose_stamped)
        pose_stamped_list.append(pose_stamped)

    return BridgeGoalPayload(task, pose_stamped_list), ''


def _read_number(payload: Dict[str, object], key: str, path: str) -> Tuple[float, str]:
    value = payload.get(key)
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        return 0.0, f'{path} must be a finite number'

    number = float(value)
    if not math.isfinite(number):
        return 0.0, f'{path} must be a finite number'

    return number, ''
