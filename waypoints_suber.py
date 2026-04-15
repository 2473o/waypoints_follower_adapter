from dataclasses import dataclass
from typing import Any
from typing import Dict
from typing import Optional
from typing import Tuple

import rclpy
from action_msgs.msg import GoalStatus
from lifecycle_msgs.srv import GetState
from nav2_msgs.action import FollowWaypoints
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient
from rclpy.action import get_action_names_and_types
from rclpy.node import Node
from std_msgs.msg import Empty
from std_msgs.msg import Int32
from std_msgs.msg import String

from utils.bridge_constants import BT_NAVIGATOR_STATE_SERVICE
from utils.bridge_constants import CANCEL_TOPIC
from utils.bridge_constants import FOLLOW_WAYPOINTS_ACTION_TYPE
from utils.bridge_constants import GOALS_TOPIC
from utils.bridge_constants import INDEX_TOPIC
from utils.bridge_constants import LOCAL_FOLLOW_WAYPOINTS_ACTION
from utils.bridge_constants import LOCAL_NAVIGATE_TO_POSE_ACTION
from utils.bridge_constants import NAVIGATE_TO_POSE_ACTION_TYPE
from utils.bridge_constants import STATUS_TOPIC
from utils.bridge_constants import TASK_FOLLOW_WAYPOINTS
from utils.bridge_constants import TASK_NAVIGATE_THROUGH_POSES
from utils.bridge_constants import TASK_NAVIGATE_TO_POSE
from utils.bridge_constants import WAYPOINT_FOLLOWER_STATE_SERVICE
from utils.bridge_payload import BridgeGoalPayload
from utils.bridge_payload import decode_goal_payload
from utils.bridge_payload import preview_text


@dataclass(frozen=True)
class ActionBinding:
    # 远端桥接 task 会被映射到 Foxy 本地可消费的 action。
    task: str
    action_name: str
    action_type: str
    action: Any
    state_client: Any


class WaypointsAdapter(Node):
    def __init__(self) -> None:
        super().__init__('waypoints_subscriber')

        self._action_clients: Dict[str, ActionClient] = {}
        self._waypoint_follower_state_client = self.create_client(GetState, WAYPOINT_FOLLOWER_STATE_SERVICE)
        self._bt_navigator_state_client = self.create_client(GetState, BT_NAVIGATOR_STATE_SERVICE)
        self._status_publisher = self.create_publisher(String, STATUS_TOPIC, 10)
        self._index_publisher = self.create_publisher(Int32, INDEX_TOPIC, 10)
        self._goals_subscription = self.create_subscription(
            String,
            GOALS_TOPIC,
            self._goals_callback,
            10,
        )
        self._cancel_subscription = self.create_subscription(
            Empty,
            CANCEL_TOPIC,
            self._cancel_callback,
            10,
        )

        self._goal_handle = None
        self._result_future = None
        self._cancel_future = None
        self._active_binding: Optional[ActionBinding] = None
        self._state = 'idle'
        self._current_index = -1

        self._publish_status(self._state)
        self._publish_index(self._current_index)
        self.get_logger().info(
            'startup topics: '
            f'goals={GOALS_TOPIC}, cancel={CANCEL_TOPIC}, status={STATUS_TOPIC}, index={INDEX_TOPIC}, '
            f'actions=({LOCAL_FOLLOW_WAYPOINTS_ACTION}, {LOCAL_NAVIGATE_TO_POSE_ACTION}), '
            f'waypoint_state_service={WAYPOINT_FOLLOWER_STATE_SERVICE}, '
            f'bt_state_service={BT_NAVIGATOR_STATE_SERVICE}'
        )

    def _goals_callback(self, message: String) -> None:
        self.get_logger().info(
            f'received goals payload: bytes={len(message.data.encode("utf-8"))}, preview={preview_text(message.data)}'
        )
        if self._state in ('accepted', 'running'):
            self.get_logger().warning('received waypoint task while another task is active')
            return

        payload, decode_error = decode_goal_payload(message.data, self.get_clock().now().to_msg())
        if decode_error:
            self._set_failed_state(decode_error)
            return

        self.get_logger().info(
            f'decoded waypoint payload successfully: task={payload.task}, count={len(payload.poses)}'
        )

        binding, unavailable_reason = self._resolve_available_action_binding(payload.task)
        if binding is None:
            self._request_lifecycle_state(self._waypoint_follower_state_client, 'waypoint_follower')
            self._request_lifecycle_state(self._bt_navigator_state_client, 'bt_navigator')
            self._set_failed_state(unavailable_reason)
            return

        # Foxy 只执行本地 action，不直接暴露跨发行版 action graph。
        goal_message = self._build_goal_message(payload, binding)
        self._active_binding = binding

        self._publish_status('accepted')
        self._publish_index(0)
        self.get_logger().info(
            f'sending Foxy bridge goal: task={binding.task}, action={binding.action_name}, count={len(payload.poses)}'
        )

        send_goal_future = self._get_action_client(binding).send_goal_async(
            goal_message,
            feedback_callback=lambda feedback_message: self._feedback_callback(binding, feedback_message),
        )
        send_goal_future.add_done_callback(lambda future: self._goal_response_callback(binding, future))

    def _cancel_callback(self, _: Empty) -> None:
        if self._goal_handle is None:
            self.get_logger().warning('cancel ignored because no active goal handle exists')
            return

        task = self._active_binding.task if self._active_binding is not None else 'unknown'
        self.get_logger().info(f'forwarding cancel request to local Foxy action server: task={task}')
        self._cancel_future = self._goal_handle.cancel_goal_async()
        self._cancel_future.add_done_callback(self._cancel_response_callback)

    def _feedback_callback(self, binding: ActionBinding, feedback_message) -> None:
        feedback = feedback_message.feedback
        self._publish_status('running')
        if binding.task == TASK_NAVIGATE_TO_POSE:
            # 单点导航没有 current_waypoint，桥接层统一固定为 0。
            self._publish_index(0)
            self.get_logger().info('navigate_to_pose feedback received')
            return

        current_waypoint = int(feedback.current_waypoint)
        self._publish_index(current_waypoint)
        self.get_logger().info(f'action feedback: current_waypoint={current_waypoint}')

    def _goal_response_callback(self, binding: ActionBinding, future) -> None:
        try:
            goal_handle = future.result()
        except Exception as exc:
            self._active_binding = None
            self._set_failed_state(f'failed to send waypoint goal: {exc}')
            return

        if not goal_handle.accepted:
            self._goal_handle = None
            self._active_binding = None
            self._publish_status('rejected')
            self._publish_index(-1)
            self._request_lifecycle_state(binding.state_client, self._state_client_name(binding.state_client))
            self.get_logger().error(
                'bridge goal was rejected by action server; '
                f'task={binding.task}, expected={binding.action_name}, '
                f'visible actions={self._format_visible_actions()}'
            )
            return

        self.get_logger().info(f'bridge goal accepted by action server: task={binding.task}')
        self._goal_handle = goal_handle
        self._result_future = goal_handle.get_result_async()
        self._result_future.add_done_callback(lambda result_future: self._result_callback(binding, result_future))

    def _result_callback(self, binding: ActionBinding, future) -> None:
        try:
            result_wrapper = future.result()
        except Exception as exc:
            self._goal_handle = None
            self._active_binding = None
            self._set_failed_state(f'failed to get waypoint result: {exc}')
            return

        status = result_wrapper.status
        self._goal_handle = None
        self._result_future = None
        self._active_binding = None

        if status == GoalStatus.STATUS_SUCCEEDED:
            self._state = 'succeeded'
        elif status == GoalStatus.STATUS_CANCELED:
            self._state = 'canceled'
        else:
            self._state = 'failed'

        self._publish_status(self._state)
        self._publish_index(-1)
        self.get_logger().info(
            f'action result received: task={binding.task}, status_code={status}, mapped_state={self._state}'
        )

    def _cancel_response_callback(self, future) -> None:
        try:
            cancel_response = future.result()
        except Exception as exc:
            self._set_failed_state(f'failed to cancel waypoint task: {exc}')
            return

        self.get_logger().info(f'cancel response received: goals_canceling={len(cancel_response.goals_canceling)}')
        if len(cancel_response.goals_canceling) == 0:
            self._set_failed_state('cancel request was rejected')

    def _get_action_client(self, binding: ActionBinding) -> ActionClient:
        action_client = self._action_clients.get(binding.action_name)
        if action_client is None:
            self.get_logger().info(f'creating action client lazily: action={binding.action_name}')
            action_client = ActionClient(self, binding.action, binding.action_name)
            self._action_clients[binding.action_name] = action_client

        return action_client

    def _resolve_available_action_binding(self, task: str) -> Tuple[Optional[ActionBinding], str]:
        binding = self._binding_for_task(task)
        candidate_actions = [binding.action_name]
        for discovered_action in self._discover_actions(binding.action_type):
            if discovered_action not in candidate_actions:
                candidate_actions.append(discovered_action)

        for action_name in candidate_actions:
            candidate_binding = ActionBinding(
                task=task,
                action_name=action_name,
                action_type=binding.action_type,
                action=binding.action,
                state_client=binding.state_client,
            )
            self.get_logger().info(f'waiting for action server: action={action_name}')
            action_client = self._get_action_client(candidate_binding)
            if action_client.wait_for_server(timeout_sec=0.8):
                return candidate_binding, ''

        return None, self._build_action_unavailable_reason(binding)

    def _discover_actions(self, action_type: str):
        try:
            action_names_and_types = get_action_names_and_types(self)
        except Exception:
            return []

        typed_actions = [
            action_name
            for action_name, action_types in action_names_and_types
            if action_type in action_types
        ]
        if len(typed_actions) == 0:
            return []

        expected_action_name = (
            LOCAL_NAVIGATE_TO_POSE_ACTION if action_type == NAVIGATE_TO_POSE_ACTION_TYPE else LOCAL_FOLLOW_WAYPOINTS_ACTION
        )

        def sort_key(action_name: str):
            if action_name == expected_action_name:
                return 0, action_name
            if action_name.lower() == expected_action_name.lower():
                return 1, action_name
            return 2, action_name

        return sorted(typed_actions, key=sort_key)

    def _build_action_unavailable_reason(self, binding: ActionBinding) -> str:
        return (
            f'local Foxy action server is not available; task={binding.task}, expected={binding.action_name}, '
            f'visible actions={self._format_visible_actions()}'
        )

    def _format_visible_actions(self) -> str:
        try:
            action_names_and_types = get_action_names_and_types(self)
        except Exception as exc:
            return f'query_failed:{exc}'
        visible_actions = sorted({
            action_name
            for action_name, action_types in action_names_and_types
            if FOLLOW_WAYPOINTS_ACTION_TYPE in action_types
            or NAVIGATE_TO_POSE_ACTION_TYPE in action_types
            or 'waypoint' in action_name.lower()
            or 'navigate' in action_name.lower()
        })
        if len(visible_actions) == 0:
            return 'none'

        return ','.join(visible_actions)

    def _binding_for_task(self, task: str) -> ActionBinding:
        if task == TASK_NAVIGATE_TO_POSE:
            # 单点目标在 Foxy 上走 bt_navigator 的 navigate_to_pose。
            return ActionBinding(
                task=task,
                action_name=LOCAL_NAVIGATE_TO_POSE_ACTION,
                action_type=NAVIGATE_TO_POSE_ACTION_TYPE,
                action=NavigateToPose,
                state_client=self._bt_navigator_state_client,
            )

        # 多点任务统一落到 Foxy follow_waypoints，兼容老接口最稳。
        return ActionBinding(
            task=task,
            action_name=LOCAL_FOLLOW_WAYPOINTS_ACTION,
            action_type=FOLLOW_WAYPOINTS_ACTION_TYPE,
            action=FollowWaypoints,
            state_client=self._waypoint_follower_state_client,
        )

    def _build_goal_message(self, payload: BridgeGoalPayload, binding: ActionBinding):
        if binding.task == TASK_NAVIGATE_TO_POSE:
            goal_message = NavigateToPose.Goal()
            goal_message.pose = payload.poses[0]
            return goal_message

        # follow_waypoints 与 navigate_through_poses 都编码成 waypoint 列表。
        goal_message = FollowWaypoints.Goal()
        goal_message.poses = payload.poses
        return goal_message

    def _state_client_name(self, state_client: Any) -> str:
        if state_client is self._bt_navigator_state_client:
            return 'bt_navigator'
        return 'waypoint_follower'

    def _request_lifecycle_state(self, client, node_name: str) -> None:
        if not client.wait_for_service(timeout_sec=0.2):
            self.get_logger().warning(f'lifecycle state service is unavailable: node={node_name}')
            return

        future = client.call_async(GetState.Request())
        future.add_done_callback(lambda completed_future: self._lifecycle_state_response_callback(completed_future, node_name))

    def _lifecycle_state_response_callback(self, future, node_name: str) -> None:
        try:
            response = future.result()
        except Exception as exc:
            self.get_logger().warning(f'failed to query lifecycle state: node={node_name}, error={exc}')
            return

        label = response.current_state.label
        state_id = int(response.current_state.id)
        self.get_logger().info(f'lifecycle state: node={node_name}, id={state_id}, label={label}')

    def _set_failed_state(self, reason: str) -> None:
        self._goal_handle = None
        self._result_future = None
        self._cancel_future = None
        self._active_binding = None
        self._publish_status('failed')
        self._publish_index(-1)
        self.get_logger().error(reason)

    def _publish_status(self, status: str) -> None:
        self._state = status
        message = String()
        message.data = status
        self._status_publisher.publish(message)

    def _publish_index(self, index: int) -> None:
        self._current_index = index
        message = Int32()
        message.data = index
        self._index_publisher.publish(message)


def main() -> None:
    rclpy.init()
    node = WaypointsAdapter()

    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
