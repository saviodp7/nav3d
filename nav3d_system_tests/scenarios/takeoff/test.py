#!/usr/bin/env python3

"""Check a takeoff driven by a Behavior Tree and the adapter's hover in SITL."""

import json
import math
import time
from pathlib import Path

import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry
from px4_msgs.msg import TrajectorySetpoint
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from std_srvs.srv import Trigger

from nav3d_msgs.action import NavigateToPose
from nav3d_msgs.msg import TrajectoryPoint, VehicleState

HEIGHT_TOLERANCE_M = 0.05
HORIZONTAL_TOLERANCE_M = 0.10
GROUND_OBSERVATION_S = 2.0
HOVER_OBSERVATION_S = 3.0


class TakeoffTest(Node):
    def __init__(self):
        super().__init__("takeoff_test")
        self.height_m = self.declare_parameter("height_m", 0.50).value
        self.behavior_tree = self.declare_parameter("behavior_tree", "").value
        self.report_file = self.declare_parameter("report_file", "").value
        self.metrics = {}
        self.odom = self.state = None
        self.odom_at = self.state_at = self.setpoint_at = None
        self.goal_requested = False
        self.early_motion_command = False

        self.create_subscription(
            Odometry, "/odom", self.on_odom, qos_profile_sensor_data
        )
        self.create_subscription(VehicleState, "/uav/state", self.on_state, 1)
        self.create_subscription(
            TrajectoryPoint, "/uav/waypoint", self.on_waypoint, qos_profile_sensor_data
        )
        self.create_subscription(
            TrajectorySetpoint,
            "/fmu/in/trajectory_setpoint",
            self.on_setpoint,
            qos_profile_sensor_data,
        )
        self.lifecycle = self.create_client(
            Trigger, "/lifecycle_manager_navigation/is_active"
        )
        self.navigate = ActionClient(self, NavigateToPose, "/navigate_to_pose")

    def on_odom(self, odom):
        self.odom, self.odom_at = odom, time.monotonic()

    def on_state(self, state):
        self.state, self.state_at = state, time.monotonic()
        if not self.goal_requested and (
            state.arming_state == VehicleState.ARMED
            or state.ground_state == VehicleState.IN_AIR
        ):
            self.early_motion_command = True

    def on_waypoint(self, _waypoint):
        if not self.goal_requested:
            self.early_motion_command = True

    def on_setpoint(self, _setpoint):
        self.setpoint_at = time.monotonic()
        if not self.goal_requested:
            self.early_motion_command = True

    @staticmethod
    def fresh(received_at, maximum_age_s):
        return (
            received_at is not None and time.monotonic() - received_at < maximum_age_s
        )

    def wait_until(self, predicate, timeout_s, description):
        deadline = None if timeout_s is None else time.monotonic() + timeout_s
        while rclpy.ok():
            if predicate():
                return
            remaining = 0.1 if deadline is None else deadline - time.monotonic()
            if remaining <= 0.0:
                raise RuntimeError(f"Timed out waiting for {description}")
            rclpy.spin_once(self, timeout_sec=min(0.1, remaining))
        raise RuntimeError(f"ROS shut down while waiting for {description}")

    def lifecycle_is_active(self):
        response = self.wait_for_result(
            self.lifecycle.call_async(Trigger.Request()), 2.0, "the lifecycle response"
        )
        return response.success

    def wait_for_result(self, future, timeout_s, description):
        self.wait_until(future.done, timeout_s, description)
        return future.result()

    def is_grounded(self):
        if self.early_motion_command:
            raise RuntimeError(
                "The vehicle armed or a motion command was published before the navigation goal"
            )
        return (
            self.fresh(self.odom_at, 1.0)
            and self.fresh(self.state_at, 1.5)
            and self.state.arming_state == VehicleState.DISARMED
            and self.state.ground_state == VehicleState.ON_GROUND
            and self.state.failsafe_state == VehicleState.FAILSAFE_INACTIVE
        )

    def position(self):
        if not self.fresh(self.odom_at, 1.0) or self.odom.header.frame_id != "odom":
            raise RuntimeError("Fresh position in odom is unavailable")
        position = self.odom.pose.pose.position
        if not all(
            math.isfinite(value) for value in (position.x, position.y, position.z)
        ):
            raise RuntimeError("Odometry position is not finite")
        return position

    def observe_hover(self, initial_pose):
        start = time.monotonic()
        deadline = start + HOVER_OBSERVATION_S
        max_drift_m = 0.0
        max_height_error_m = 0.0
        while True:
            position = self.position()
            climb_m = position.z - initial_pose.z
            height_error_m = abs(climb_m - self.height_m)
            drift_m = math.hypot(
                position.x - initial_pose.x, position.y - initial_pose.y
            )
            max_drift_m = max(max_drift_m, drift_m)
            max_height_error_m = max(max_height_error_m, height_error_m)
            if height_error_m > HEIGHT_TOLERANCE_M or drift_m > HORIZONTAL_TOLERANCE_M:
                raise RuntimeError(
                    f"Hover left tolerance (climb={climb_m:.3f} m, drift={drift_m:.3f} m)"
                )
            if (
                not self.fresh(self.state_at, 1.5)
                or self.state.arming_state != VehicleState.ARMED
                or self.state.ground_state != VehicleState.IN_AIR
                or self.state.control_state != VehicleState.PX4_CONTROL
                or self.state.failsafe_state != VehicleState.FAILSAFE_INACTIVE
            ):
                raise RuntimeError(
                    "Vehicle left healthy airborne Offboard control during hover"
                )
            if not self.fresh(self.setpoint_at, 1.0):
                raise RuntimeError("PX4 setpoints stopped during hover")
            if time.monotonic() >= deadline:
                break
            if not rclpy.ok():
                raise RuntimeError("ROS shut down during hover")
            rclpy.spin_once(self, timeout_sec=0.1)

        self.metrics.update(
            climb_m=climb_m,
            max_height_error_m=max_height_error_m,
            max_horizontal_drift_m=max_drift_m,
        )
        self.get_logger().info(
            f"PASS: hover held for {HOVER_OBSERVATION_S:.0f} s, climb={climb_m:.3f} m, "
            f"max height error={max_height_error_m:.3f} m, max horizontal drift={max_drift_m:.3f} m."
        )

    def run(self):
        self.get_logger().info(
            "Waiting for /navigate_to_pose and a disarmed vehicle on the ground"
        )
        self.wait_until(
            lambda: self.is_grounded()
            and self.navigate.server_is_ready()
            and self.lifecycle.service_is_ready(),
            90.0,
            "the navigation server and fresh ground telemetry",
        )
        self.wait_until(
            self.lifecycle_is_active, 20.0, "the navigation lifecycle to become active"
        )

        self.get_logger().info(
            f"Observing the vehicle on the ground for {GROUND_OBSERVATION_S:.0f} s"
        )
        ground_pose = self.position()
        ground_deadline = time.monotonic() + GROUND_OBSERVATION_S

        def verify_ground_observation():
            if (
                not self.is_grounded()
                or abs(self.position().z - ground_pose.z) > HEIGHT_TOLERANCE_M
            ):
                raise RuntimeError(
                    "The vehicle did not remain on the ground before the goal"
                )
            return time.monotonic() >= ground_deadline

        self.wait_until(
            verify_ground_observation, GROUND_OBSERVATION_S + 1.0, "ground observation"
        )
        initial_pose = self.position()
        self.get_logger().info(
            f"Ground verified. Sending {Path(self.behavior_tree).name} "
            f"(height_m={self.height_m:.2f}) from odom z={initial_pose.z:.3f} m"
        )
        self.goal_requested = True
        goal = NavigateToPose.Goal(behavior_tree=self.behavior_tree)
        goal.pose = PoseStamped()
        goal.pose.header.frame_id = "map"
        goal.pose.pose.orientation.w = 1.0
        goal_sent_at = time.monotonic()
        handle = self.wait_for_result(
            self.navigate.send_goal_async(goal), 5.0, "goal acceptance"
        )
        if not handle.accepted:
            raise RuntimeError("The navigation goal was rejected")
        response = self.wait_for_result(
            handle.get_result_async(), None, "the takeoff to complete"
        )
        self.metrics["goal_duration_s"] = time.monotonic() - goal_sent_at
        if (
            response.status != GoalStatus.STATUS_SUCCEEDED
            or response.result.error_code != NavigateToPose.Result.NONE
        ):
            raise RuntimeError(
                f"Takeoff failed (status={response.status}, code={response.result.error_code}): "
                f"{response.result.error_msg}"
            )
        self.get_logger().info(
            "Takeoff SUCCEEDED. Checking relative altitude and the adapter's hover"
        )
        self.observe_hover(initial_pose)

    def write_report(self, failure):
        if not self.report_file:
            return
        report = {
            "scenario": "takeoff",
            "passed": failure is None,
            "failure": failure,
            "height_m": self.height_m,
            "metrics": self.metrics,
        }
        path = Path(self.report_file)
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text(json.dumps(report, indent=2))


def main():
    rclpy.init()
    test = TakeoffTest()
    failure = None
    try:
        test.run()
    except RuntimeError as error:
        failure = str(error)
        test.get_logger().error(failure)
    finally:
        test.write_report(failure)
        test.destroy_node()
        rclpy.try_shutdown()
    return 0 if failure is None else 1


if __name__ == "__main__":
    raise SystemExit(main())
