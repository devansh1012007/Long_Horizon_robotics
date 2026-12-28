"""Optional native rclpy bridge for ros2_control.

The module imports ROS 2 packages only when a transport is started, so
RecoverGraph can be installed and tested on hosts without ROS 2. Trajectories
are sent through FollowJointTrajectory actions, not raw joint command topics.
"""
from __future__ import annotations

import threading
from typing import Callable


class Ros2UnavailableError(RuntimeError):
    """Raised when ROS 2 Python packages or the ROS graph are unavailable."""


class RclpyRos2Transport:
    """Small, blocking bridge around rclpy action clients and subscriptions."""

    def __init__(self):
        self._rclpy = None
        self._node = None
        self._executor = None
        self._spin_thread = None
        self._owns_context = False
        self._action_type = None
        self._joint_state_event = threading.Event()
        self._action_clients = {}
        self._active_goals = {}
        # Generation counters close the stop race while send_goal_async is
        # waiting for controller acceptance and no goal handle exists yet.
        self._cancel_generations: dict[str, int] = {}
        self._lock = threading.RLock()
        self._on_joint_state = None
        self._on_estop = None
        self._joint_subscription = None
        self._estop_subscription = None

    def start(
        self,
        *,
        node_name: str,
        joint_state_topic: str,
        trajectory_action: str,
        gripper_action: str | None,
        estop_topic: str | None,
        on_joint_state: Callable[[list, list, list], None],
        on_estop: Callable[[bool], None],
    ) -> None:
        if self._node is not None:
            raise Ros2UnavailableError("ROS 2 transport is already started")
        try:
            import rclpy
            from rclpy.action import ActionClient
            from rclpy.executors import MultiThreadedExecutor
            from sensor_msgs.msg import JointState
            from std_msgs.msg import Bool
            from control_msgs.action import FollowJointTrajectory
            from trajectory_msgs.msg import JointTrajectoryPoint
        except ImportError as exc:
            raise Ros2UnavailableError(
                "rclpy, sensor_msgs, std_msgs and control_msgs are required; "
                "source a supported ROS 2 installation first"
            ) from exc

        self._rclpy = rclpy
        self._action_type = FollowJointTrajectory
        self._joint_trajectory_point_type = JointTrajectoryPoint
        self._on_joint_state = on_joint_state
        self._on_estop = on_estop
        try:
            if not rclpy.ok():
                rclpy.init(args=None)
                self._owns_context = True
            self._node = rclpy.create_node(node_name)
            self._joint_subscription = self._node.create_subscription(
                JointState, joint_state_topic, self._joint_state_callback, 10)
            if estop_topic:
                self._estop_subscription = self._node.create_subscription(
                    Bool, estop_topic, self._estop_callback, 10)
            self._action_clients[trajectory_action] = ActionClient(
                self._node, FollowJointTrajectory, trajectory_action)
            if gripper_action:
                self._action_clients[gripper_action] = ActionClient(
                    self._node, FollowJointTrajectory, gripper_action)
            self._executor = MultiThreadedExecutor(num_threads=2)
            self._executor.add_node(self._node)
            self._spin_thread = threading.Thread(
                target=self._executor.spin,
                name=f"{node_name}-executor",
                daemon=True,
            )
            self._spin_thread.start()
        except Exception:
            self.close()
            raise

    def _joint_state_callback(self, message) -> None:
        names = list(message.name)
        positions = list(message.position)
        velocities = list(message.velocity) if message.velocity else []
        if self._on_joint_state is not None:
            self._on_joint_state(names, positions, velocities)
        self._joint_state_event.set()

    def _estop_callback(self, message) -> None:
        if self._on_estop is not None:
            self._on_estop(bool(message.data))

    @staticmethod
    def _wait_future(future, timeout_s: float):
        event = threading.Event()
        future.add_done_callback(lambda _future: event.set())
        if not event.wait(timeout_s):
            raise TimeoutError("ROS 2 action future timed out")
        return future.result()

    def _cancel_goal(self, goal_handle, timeout_s: float):
        response = self._wait_future(
            goal_handle.cancel_goal_async(), timeout_s
        )
        if not getattr(response, "goals_canceling", None):
            raise Ros2UnavailableError(
                "ROS 2 controller did not confirm trajectory cancellation"
            )
        return response

    def wait_for_joint_state(self, timeout_s: float) -> bool:
        return self._joint_state_event.wait(timeout_s)

    def wait_for_action_server(self, action_name: str, timeout_s: float) -> bool:
        client = self._action_clients.get(action_name)
        return bool(client and client.wait_for_server(timeout_sec=timeout_s))

    def send_trajectory(
        self,
        action_name: str,
        joint_names: list[str],
        points: list[tuple[float, list[float]]],
        timeout_s: float,
    ) -> tuple[bool, str | None]:
        client = self._action_clients.get(action_name)
        if client is None:
            return False, f"no action client configured for {action_name}"
        if not points:
            return False, "trajectory must contain at least one point"
        with self._lock:
            cancel_generation = self._cancel_generations.get(action_name, 0)
        try:
            from action_msgs.msg import GoalStatus
            from builtin_interfaces.msg import Duration
            goal = self._action_type.Goal()
            goal.trajectory.header.stamp = self._node.get_clock().now().to_msg()
            goal.trajectory.joint_names = list(joint_names)
            for time_from_start_s, positions in points:
                seconds = int(time_from_start_s)
                nanoseconds = int(round((time_from_start_s - seconds) * 1_000_000_000))
                if nanoseconds >= 1_000_000_000:
                    seconds += 1
                    nanoseconds -= 1_000_000_000
                point = self._joint_trajectory_point_type()
                point.positions = list(positions)
                point.time_from_start = Duration(sec=seconds, nanosec=nanoseconds)
                goal.trajectory.points.append(point)

            goal_future = client.send_goal_async(goal)
            goal_handle = self._wait_future(goal_future, timeout_s)
            if not goal_handle.accepted:
                return False, "FollowJointTrajectory goal was rejected"
            with self._lock:
                cancelled_before_acceptance = (
                    self._cancel_generations.get(action_name, 0)
                    != cancel_generation
                )
                if not cancelled_before_acceptance:
                    self._active_goals[action_name] = goal_handle
            if cancelled_before_acceptance:
                # stop() may arrive while send_goal_async is still pending.
                # There is no goal handle to cancel then; once the controller
                # accepts the goal, cancel it before waiting for execution.
                self._cancel_goal(goal_handle, min(timeout_s, 2.0))
                return False, "trajectory was stopped while awaiting goal acceptance"
            try:
                result_response = self._wait_future(
                    goal_handle.get_result_async(), timeout_s)
            except TimeoutError:
                try:
                    self.cancel(action_name, min(timeout_s, 2.0))
                finally:
                    raise
            finally:
                with self._lock:
                    if self._active_goals.get(action_name) is goal_handle:
                        self._active_goals.pop(action_name, None)

            result = result_response.result
            if result_response.status != GoalStatus.STATUS_SUCCEEDED:
                return False, f"FollowJointTrajectory ended with status {result_response.status}"
            if getattr(result, "error_code", 0) != 0:
                detail = getattr(result, "error_string", "")
                return False, detail or f"controller error code {result.error_code}"
            return True, None
        except TimeoutError as exc:
            return False, str(exc)
        except Exception as exc:
            return False, f"ROS 2 trajectory action failed: {type(exc).__name__}: {exc}"

    def cancel(self, action_name: str, timeout_s: float = 2.0) -> None:
        with self._lock:
            # Mark cancellation even when the goal handle has not arrived yet.
            # send_trajectory compares this generation after goal acceptance.
            self._cancel_generations[action_name] = (
                self._cancel_generations.get(action_name, 0) + 1
            )
            goal = self._active_goals.get(action_name)
        if goal is None:
            return
        try:
            self._cancel_goal(goal, timeout_s)
        except Exception as exc:
            raise Ros2UnavailableError(
                f"failed to cancel ROS 2 action {action_name}: {exc}") from exc

    def close(self) -> None:
        with self._lock:
            active = list(self._active_goals.items())
        for action_name, _goal in active:
            try:
                self.cancel(action_name, 1.0)
            except Exception:
                pass
        if self._executor is not None:
            try:
                self._executor.shutdown(timeout_sec=2.0)
            except Exception:
                pass
        if self._node is not None and self._executor is not None:
            try:
                self._executor.remove_node(self._node)
            except Exception:
                pass
        if self._node is not None:
            try:
                self._node.destroy_node()
            except Exception:
                pass
        if self._spin_thread is not None and self._spin_thread.is_alive():
            self._spin_thread.join(timeout=2.0)
        self._node = None
        self._executor = None
        self._spin_thread = None
        self._action_clients.clear()
        self._active_goals.clear()
        self._cancel_generations.clear()
        self._joint_state_event.clear()
        if self._owns_context and self._rclpy is not None:
            try:
                if self._rclpy.ok():
                    self._rclpy.shutdown()
            except Exception:
                pass
        self._owns_context = False
