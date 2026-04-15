import threading
import time
from typing import Optional
from typing import Sequence
from typing import Tuple

import rclpy
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import FollowWaypoints
from nav2_msgs.action import NavigateToPose
from nav2_msgs.action import NavigateThroughPoses
from rclpy.action import ActionServer
from rclpy.action import CancelResponse
from rclpy.action import GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from std_msgs.msg import Empty
from std_msgs.msg import Int32
from std_msgs.msg import String

from utils.bridge_constants import CANCEL_TOPIC
from utils.bridge_constants import FOLLOW_WAYPOINTS_ACTION
from utils.bridge_constants import GOALS_TOPIC
from utils.bridge_constants import INDEX_TOPIC
from utils.bridge_constants import NAVIGATE_THROUGH_POSES_ACTION
from utils.bridge_constants import NAVIGATE_TO_POSE_ACTION
from utils.bridge_constants import REMOTE_ACCEPT_TIMEOUT_SEC
from utils.bridge_constants import STATUS_TOPIC
from utils.bridge_constants import TASK_FOLLOW_WAYPOINTS
from utils.bridge_constants import TASK_NAVIGATE_THROUGH_POSES
from utils.bridge_constants import TASK_NAVIGATE_TO_POSE
from utils.bridge_constants import TERMINAL_STATES
from utils.bridge_payload import build_goal_payload
from utils.bridge_payload import normalize_and_validate_pose
from utils.bridge_payload import normalize_pose_sequence
from utils.bridge_payload import preview_text


class WaypointsPublisher(Node):
    """Jazzy 侧桥接节点。

    接收 RViz/Nav2 工具发起的本地 action 请求，校验并序列化为 JSON，
    再通过普通 topic 转发给 Foxy 侧适配节点。
    """

    def __init__(self) -> None:
        super().__init__('waypoints_publisher')
        self._callback_group = ReentrantCallbackGroup()
        self._state_lock = threading.Lock()
        self._task_event = threading.Event()

        # 这组 topic 是 Jazzy <-> Foxy 之间真正承载任务与反馈的桥接接口。
        self._goals_publisher = self.create_publisher(String, GOALS_TOPIC, 10)
        self._cancel_publisher = self.create_publisher(Empty, CANCEL_TOPIC, 10)
        self._remote_status_subscription = self.create_subscription(
            String,
            STATUS_TOPIC,
            self._remote_status_callback,
            10,
        )
        self._remote_index_subscription = self.create_subscription(
            Int32,
            INDEX_TOPIC,
            self._remote_index_callback,
            10,
        )

        # 本地 action server 只服务 RViz/Nav2 工具入口，不直接连接 Foxy 的 action graph。
        self._follow_waypoints_server = ActionServer(
            self,
            FollowWaypoints,
            FOLLOW_WAYPOINTS_ACTION,
            execute_callback=self._execute_follow_waypoints,
            goal_callback=self._follow_waypoints_goal_callback,
            cancel_callback=self._cancel_action_callback,
            callback_group=self._callback_group,
        )
        self._navigate_through_poses_server = ActionServer(
            self,
            NavigateThroughPoses,
            NAVIGATE_THROUGH_POSES_ACTION,
            execute_callback=self._execute_navigate_through_poses,
            goal_callback=self._navigate_through_poses_goal_callback,
            cancel_callback=self._cancel_action_callback,
            callback_group=self._callback_group,
        )
        self._navigate_to_pose_server = ActionServer(
            self,
            NavigateToPose,
            NAVIGATE_TO_POSE_ACTION,
            execute_callback=self._execute_navigate_to_pose,
            goal_callback=self._navigate_to_pose_goal_callback,
            cancel_callback=self._cancel_action_callback,
            callback_group=self._callback_group,
        )

        self._remote_status = 'idle'
        self._remote_index = -1
        self._active_task_name = ''
        self._active_task_goal_count = 0
        self._active_terminal_state: Optional[str] = None
        self._cancel_forwarded = False
        self.get_logger().info(
            'startup bridge: '
            f'actions=({FOLLOW_WAYPOINTS_ACTION}, {NAVIGATE_THROUGH_POSES_ACTION}, {NAVIGATE_TO_POSE_ACTION}), '
            f'bridge_goals={GOALS_TOPIC}, cancel={CANCEL_TOPIC}, status={STATUS_TOPIC}, index={INDEX_TOPIC}'
        )

    def _remote_status_callback(self, message: String) -> None:
        with self._state_lock:
            self._remote_status = message.data
            if self._active_task_name and self._remote_status in TERMINAL_STATES:
                self._active_terminal_state = self._remote_status
            self._task_event.set()

        self.get_logger().info(
            f'remote status={self._remote_status} active_task={self._active_task_name or "none"} index={self._remote_index}'
        )

    def _remote_index_callback(self, message: Int32) -> None:
        with self._state_lock:
            self._remote_index = int(message.data)
            self._task_event.set()

        self.get_logger().info(f'remote index updated: {self._remote_index}')

    def _follow_waypoints_goal_callback(self, goal_request: FollowWaypoints.Goal) -> GoalResponse:
        validation_error = self._validate_waypoint_goal(goal_request)
        if validation_error:
            self.get_logger().warning(f'reject follow_waypoints goal: {validation_error}')
            return GoalResponse.REJECT

        can_dispatch, reason = self._prepare_task_start(FOLLOW_WAYPOINTS_ACTION, len(goal_request.poses))
        if not can_dispatch:
            self.get_logger().warning(f'reject follow_waypoints goal: {reason}')
            return GoalResponse.REJECT

        self.get_logger().info(
            f'accepted follow_waypoints goal from RViz Nav2 tool: count={len(goal_request.poses)}'
        )
        return GoalResponse.ACCEPT

    def _navigate_through_poses_goal_callback(self, goal_request: NavigateThroughPoses.Goal) -> GoalResponse:
        validation_error = self._validate_pose_sequence(goal_request.poses)
        if validation_error:
            self.get_logger().warning(f'reject navigate_through_poses goal: {validation_error}')
            return GoalResponse.REJECT

        can_dispatch, reason = self._prepare_task_start(NAVIGATE_THROUGH_POSES_ACTION, len(goal_request.poses))
        if not can_dispatch:
            self.get_logger().warning(f'reject navigate_through_poses goal: {reason}')
            return GoalResponse.REJECT

        self.get_logger().info(
            f'accepted navigate_through_poses goal from RViz Nav2 tool: count={len(goal_request.poses)}'
        )
        return GoalResponse.ACCEPT

    def _navigate_to_pose_goal_callback(self, goal_request: NavigateToPose.Goal) -> GoalResponse:
        validation_error = self._validate_single_pose(goal_request.pose)
        if validation_error:
            self.get_logger().warning(f'reject navigate_to_pose goal: {validation_error}')
            return GoalResponse.REJECT

        can_dispatch, reason = self._prepare_task_start(NAVIGATE_TO_POSE_ACTION, 1)
        if not can_dispatch:
            self.get_logger().warning(f'reject navigate_to_pose goal: {reason}')
            return GoalResponse.REJECT

        self.get_logger().info('accepted navigate_to_pose goal from RViz Nav2 tool')
        return GoalResponse.ACCEPT

    def _cancel_action_callback(self, _) -> CancelResponse:
        """仅当本地已有桥接任务在执行时才接受取消。"""
        with self._state_lock:
            has_active_task = len(self._active_task_name) > 0

        if not has_active_task:
            self.get_logger().warning('reject cancel request because no active local bridge task exists')
            return CancelResponse.REJECT

        self.get_logger().info('accepted local action cancel request')
        return CancelResponse.ACCEPT

    def _execute_follow_waypoints(self, goal_handle):
        """多点导航直接转成 Foxy 可消费的 waypoint 列表。"""
        normalized_poses, compatibility_warning, validation_error = self._prepare_follow_waypoints_poses(
            goal_handle.request
        )
        if validation_error:
            self._finish_local_task('failed')
            goal_handle.abort()
            result = FollowWaypoints.Result()
            result.error_code = FollowWaypoints.Result.UNKNOWN
            result.error_msg = validation_error
            return result

        if compatibility_warning:
            self.get_logger().warning(compatibility_warning)

        terminal_state = self._execute_bridge_goal(
            goal_handle,
            normalized_poses,
            TASK_FOLLOW_WAYPOINTS,
            FOLLOW_WAYPOINTS_ACTION,
        )
        result = FollowWaypoints.Result()
        result.error_code = 0 if terminal_state == 'succeeded' else FollowWaypoints.Result.UNKNOWN
        result.error_msg = '' if terminal_state == 'succeeded' else terminal_state
        return result

    def _execute_navigate_through_poses(self, goal_handle):
        """NavigateThroughPoses 也统一映射到 waypoint 桥接链路。"""
        normalized_poses, validation_error = normalize_pose_sequence(goal_handle.request.poses)
        if validation_error:
            self._finish_local_task('failed')
            goal_handle.abort()
            result = NavigateThroughPoses.Result()
            result.error_code = 1
            result.error_msg = validation_error
            return result

        terminal_state = self._execute_bridge_goal(
            goal_handle,
            normalized_poses,
            TASK_NAVIGATE_THROUGH_POSES,
            NAVIGATE_THROUGH_POSES_ACTION,
        )
        result = NavigateThroughPoses.Result()
        result.error_code = 0 if terminal_state == 'succeeded' else 1
        result.error_msg = '' if terminal_state == 'succeeded' else terminal_state
        return result

    def _execute_navigate_to_pose(self, goal_handle):
        # 单点目标单独走 task=navigate_to_pose，避免 Foxy 端误判为 waypoint 列表。
        normalized_pose, validation_error = normalize_and_validate_pose(goal_handle.request.pose)
        if validation_error:
            self._finish_local_task('failed')
            goal_handle.abort()
            result = NavigateToPose.Result()
            result.error_code = 1
            result.error_msg = validation_error
            return result

        terminal_state = self._execute_bridge_goal(
            goal_handle,
            [normalized_pose],
            TASK_NAVIGATE_TO_POSE,
            NAVIGATE_TO_POSE_ACTION,
        )
        result = NavigateToPose.Result()
        result.error_code = 0 if terminal_state == 'succeeded' else 1
        result.error_msg = '' if terminal_state == 'succeeded' else terminal_state
        return result

    def _execute_bridge_goal(
        self,
        goal_handle,
        poses: Sequence[PoseStamped],
        task: str,
        source: str,
    ) -> str:
        """发送桥接任务，并把远端状态回灌成本地 action 的反馈与结果。"""
        publish_error = self._publish_bridge_task(task, poses, source)
        if publish_error:
            self._finish_local_task('failed')
            goal_handle.abort()
            self.get_logger().error(f'failed to publish {source} bridge task: {publish_error}')
            return 'failed'

        feedback_marker: Tuple[str, int] = ('', -2)
        dispatch_started_at = time.monotonic()
        saw_remote_progress = False
        self.get_logger().info(f'bridge task dispatched from {source}: count={len(poses)}')

        while rclpy.ok():
            with self._state_lock:
                remote_status = self._remote_status
                remote_index = self._remote_index
                terminal_state = self._active_terminal_state

            if remote_status in ('accepted', 'running'):
                saw_remote_progress = True

            if goal_handle.is_cancel_requested:
                if remote_status == 'idle' and not saw_remote_progress:
                    self._finish_local_task('canceled')
                    goal_handle.canceled()
                    self.get_logger().info(f'bridge task canceled locally before remote acceptance: source={source}')
                    return 'canceled'

                self._forward_cancel_request()

            marker = (remote_status, remote_index)
            if marker != feedback_marker:
                self._publish_action_feedback(goal_handle, poses, task, remote_status, remote_index)
                feedback_marker = marker

            if remote_status == 'idle' and terminal_state is None:
                if saw_remote_progress:
                    self._finish_local_task('failed')
                    goal_handle.abort()
                    self.get_logger().error(
                        f'remote bridge returned to idle without terminal state: source={source}'
                    )
                    return 'failed'

                if time.monotonic() - dispatch_started_at >= REMOTE_ACCEPT_TIMEOUT_SEC:
                    self._finish_local_task('failed')
                    goal_handle.abort()
                    self.get_logger().error(
                        f'remote bridge did not acknowledge task before timeout: '
                        f'source={source}, timeout_sec={REMOTE_ACCEPT_TIMEOUT_SEC}'
                    )
                    return 'failed'

            if terminal_state is not None:
                self._finish_local_task(terminal_state)
                if terminal_state == 'succeeded':
                    goal_handle.succeed()
                elif terminal_state == 'canceled':
                    goal_handle.canceled()
                else:
                    goal_handle.abort()
                self.get_logger().info(f'bridge task completed: source={source}, terminal_state={terminal_state}')
                return terminal_state

            self._task_event.wait(timeout=0.2)
            self._task_event.clear()

        self._finish_local_task('failed')
        goal_handle.abort()
        self.get_logger().error(f'bridge task interrupted because rclpy stopped: source={source}')
        return 'failed'

    def _publish_action_feedback(
        self,
        goal_handle,
        poses: Sequence[PoseStamped],
        task: str,
        remote_status: str,
        remote_index: int,
    ) -> None:
        if task == TASK_FOLLOW_WAYPOINTS:
            # follow_waypoints 原生就使用 waypoint 序号作为反馈。
            feedback = FollowWaypoints.Feedback()
            feedback.current_waypoint = 0 if remote_index < 0 else remote_index
            goal_handle.publish_feedback(feedback)
            return

        if task == TASK_NAVIGATE_TO_POSE:
            # 单点导航没有 waypoint 序列概念，反馈只回灌当前目标位姿。
            feedback = NavigateToPose.Feedback()
            feedback.current_pose = poses[0]
            if hasattr(feedback, 'distance_remaining'):
                feedback.distance_remaining = 0.0 if remote_status in TERMINAL_STATES else 1.0
            if hasattr(feedback, 'number_of_recoveries'):
                feedback.number_of_recoveries = 0
            goal_handle.publish_feedback(feedback)
            return

        target_pose = poses[0] if remote_index < 0 else poses[min(remote_index, len(poses) - 1)]
        feedback = NavigateThroughPoses.Feedback()
        feedback.current_pose = target_pose
        feedback.number_of_recoveries = 0
        feedback.distance_remaining = 0.0 if remote_status in TERMINAL_STATES else 1.0
        if remote_index < 0:
            feedback.number_of_poses_remaining = len(poses)
        else:
            feedback.number_of_poses_remaining = max(0, len(poses) - remote_index - 1)
        goal_handle.publish_feedback(feedback)

    def _prepare_task_start(self, task_name: str, goal_count: int) -> Tuple[bool, str]:
        """本地和远端都空闲时，才允许开始新任务。"""
        with self._state_lock:
            if self._active_task_name:
                return False, f'local bridge is busy with {self._active_task_name}'
            if self._remote_status in ('accepted', 'running'):
                return False, f'remote bridge is busy with status={self._remote_status}'

            self._active_task_name = task_name
            self._active_task_goal_count = goal_count
            self._active_terminal_state = None
            self._cancel_forwarded = False
            self._task_event.clear()

        return True, ''

    def _finish_local_task(self, terminal_state: str) -> None:
        """清理本地执行态，允许下一次任务进入。"""
        with self._state_lock:
            self._active_task_name = ''
            self._active_task_goal_count = 0
            self._active_terminal_state = terminal_state
            self._cancel_forwarded = False
            self._task_event.set()

    def _forward_cancel_request(self) -> None:
        """避免重复发送取消消息，远端只需要收到一次即可。"""
        with self._state_lock:
            if self._cancel_forwarded:
                return
            self._cancel_forwarded = True

        self._cancel_publisher.publish(Empty())
        self.get_logger().info('forwarded cancel request to bridge')

    def _publish_bridge_task(self, task: str, poses: Sequence[PoseStamped], source: str) -> str:
        """把任务编码成最小 JSON 载荷，跨 Jazzy/Foxy 只传普通 topic。"""
        payload, build_error = build_goal_payload(task, poses)
        if build_error:
            return build_error

        payload_message = String()
        payload_message.data = payload
        self._goals_publisher.publish(payload_message)
        self.get_logger().info(
            f'published bridge task: source={source}, count={len(poses)}, '
            f'bytes={len(payload_message.data.encode("utf-8"))}, preview={preview_text(payload_message.data)}'
        )
        return ''

    def _validate_waypoint_goal(self, goal_request: FollowWaypoints.Goal) -> str:
        validation_error = self._validate_pose_sequence(goal_request.poses)
        if validation_error:
            return validation_error

        goal_index = int(goal_request.goal_index)
        if goal_index < 0:
            return 'follow_waypoints.goal_index must be greater than or equal to 0'
        if goal_index >= len(goal_request.poses):
            return 'follow_waypoints.goal_index is out of range'

        if int(goal_request.number_of_loops) < 0:
            return 'follow_waypoints.number_of_loops must be greater than or equal to 0'

        return ''

    def _prepare_follow_waypoints_poses(
        self,
        goal_request: FollowWaypoints.Goal,
    ) -> Tuple[Sequence[PoseStamped], str, str]:
        normalized_poses, validation_error = normalize_pose_sequence(goal_request.poses)
        if validation_error:
            return [], '', validation_error

        goal_index = int(goal_request.goal_index)
        if goal_index < 0:
            return [], '', 'follow_waypoints.goal_index must be greater than or equal to 0'
        if goal_index >= len(normalized_poses):
            return [], '', 'follow_waypoints.goal_index is out of range'

        number_of_loops = int(goal_request.number_of_loops)
        if number_of_loops < 0:
            return [], '', 'follow_waypoints.number_of_loops must be greater than or equal to 0'

        selected_poses = normalized_poses[goal_index:]
        compatibility_notes = []
        if goal_index > 0:
            compatibility_notes.append(
                f'follow_waypoints.goal_index={goal_index} is downgraded by slicing the pose list for Foxy'
            )
        if number_of_loops > 1:
            compatibility_notes.append(
                f'follow_waypoints.number_of_loops={number_of_loops} is downgraded to a single pass for Foxy'
            )

        return selected_poses, '; '.join(compatibility_notes), ''

    def _validate_pose_sequence(self, poses: Sequence[PoseStamped]) -> str:
        _, validation_error = normalize_pose_sequence(poses)
        return validation_error

    def _validate_single_pose(self, pose: PoseStamped) -> str:
        _, validation_error = normalize_and_validate_pose(pose)
        return validation_error


def main() -> None:
    rclpy.init()
    node = WaypointsPublisher()
    executor = MultiThreadedExecutor()
    executor.add_node(node)

    try:
        executor.spin()
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
