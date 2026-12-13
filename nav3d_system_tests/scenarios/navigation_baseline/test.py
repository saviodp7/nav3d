#!/usr/bin/env python3

"""Check A-to-B navigation from the ground with the default navigation BT."""

import json
import math
import time
from pathlib import Path

import rclpy
from action_msgs.msg import GoalStatus
from nav_msgs.msg import Odometry
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformException, TransformListener

from nav3d_msgs.action import NavigateToPose
from nav3d_msgs.msg import BehaviorTreeLog, VehicleState


class NavigationBaseline(Node):
    def __init__(self):
        super().__init__("navigation_baseline")
        parameters = self.declare_parameters(
            "",
            [
                ("goal_x_m", 2.0),
                ("goal_y_m", 0.0),
                ("goal_z_m", 1.5),
                ("goal_yaw_rad", 0.0),
                ("takeoff_height_m", 1.5),
                ("xyz_tolerance_m", 0.25),
                ("yaw_tolerance_rad", 0.25),
                ("report_file", ""),
            ],
        )
        self.parameters = {parameter.name: parameter.value for parameter in parameters}
        self.phase = "readiness"
        self.metrics = {}
        self.odom = self.state = None
        self.odom_at = self.state_at = float("-inf")
        self.sent_at = None
        self.takeoff_succeeded = False
        self.planning_started = False
        self.bt_failure = None
        self.ground_z = None

        self.create_subscription(
            Odometry, "/odom", self.on_odom, qos_profile_sensor_data
        )
        self.create_subscription(VehicleState, "/uav/state", self.on_state, 1)
        self.create_subscription(
            BehaviorTreeLog, "/behavior_tree_log", self.on_bt_log, 10
        )
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.lifecycle = self.create_client(
            Trigger, "/lifecycle_manager_navigation/is_active"
        )
        self.navigate = ActionClient(self, NavigateToPose, "/navigate_to_pose")

    def on_odom(self, message):
        self.odom, self.odom_at = message, time.monotonic()

    def on_state(self, message):
        self.state, self.state_at = message, time.monotonic()

    def on_bt_log(self, message):
        if self.sent_at is None:
            return

        # The logger preserves the order of transitions within the same BT tick.
        for event in message.event_log:
            if event.node_name == "Takeoff" and event.current_status == "SUCCESS":
                self.takeoff_succeeded = True
                self.metrics["takeoff_success_observed_s"] = (
                    time.monotonic() - self.sent_at
                )
            if (
                event.node_name != "ComputePathToPose"
                or event.current_status not in ("RUNNING", "SUCCESS", "FAILURE")
                or self.planning_started
            ):
                continue
            self.planning_started = True
            self.metrics["planning_start_observed_s"] = time.monotonic() - self.sent_at
            if not self.takeoff_succeeded:
                self.bt_failure = "ComputePathToPose started before Takeoff succeeded"
                return
            if (
                time.monotonic() - self.odom_at >= 1.0
                or self.odom.header.frame_id != "odom"
            ):
                self.bt_failure = "No fresh odometry at planning start"
                return
            climb_m = self.odom.pose.pose.position.z - self.ground_z
            vertical_speed_mps = self.odom.twist.twist.linear.z
            self.metrics.update(
                climb_at_planning_m=climb_m,
                vertical_speed_at_planning_mps=vertical_speed_mps,
            )
            if (
                not math.isfinite(climb_m)
                or abs(climb_m - self.parameters["takeoff_height_m"]) > 0.15
                or not math.isfinite(vertical_speed_mps)
                or abs(vertical_speed_mps) > 0.25
            ):
                self.bt_failure = (
                    "Odometry does not show settled takeoff at planning start"
                )
                return
            self.phase = "navigation"
            self.get_logger().info(
                f"Takeoff succeeded before planning. Relative climb: {climb_m:.3f} m"
            )

    def wait(self, predicate, timeout_s, description):
        deadline = time.monotonic() + timeout_s
        while rclpy.ok():
            if self.bt_failure:
                raise RuntimeError(self.bt_failure)
            if (
                self.sent_at is not None
                and self.state is not None
                and self.state.failsafe_state == VehicleState.FAILSAFE_ACTIVE
            ):
                raise RuntimeError("Vehicle failsafe activated during the mission")
            if predicate():
                return
            if time.monotonic() >= deadline:
                raise RuntimeError(f"Timed out waiting for {description}")
            rclpy.spin_once(self, timeout_sec=0.1)
        raise RuntimeError(f"ROS shut down while waiting for {description}")

    def lifecycle_is_active(self):
        future = self.lifecycle.call_async(Trigger.Request())
        self.wait(future.done, 3.0, "lifecycle status")
        return future.result().success

    def check_goal_pose(self, goal):
        try:
            actual = self.tf_buffer.lookup_transform(
                "map", "base_link", Time()
            ).transform
        except TransformException as exc:
            raise RuntimeError(
                f"No map-to-base_link transform at the goal: {exc}"
            ) from exc
        position = actual.translation
        xyz_error = math.dist(
            (position.x, position.y, position.z),
            (
                goal.pose.pose.position.x,
                goal.pose.pose.position.y,
                goal.pose.pose.position.z,
            ),
        )
        q = actual.rotation
        yaw = math.atan2(
            2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        )
        yaw_error = abs(math.remainder(yaw - self.parameters["goal_yaw_rad"], math.tau))
        self.metrics.update(final_xyz_error_m=xyz_error, final_yaw_error_rad=yaw_error)
        if not (
            xyz_error <= self.parameters["xyz_tolerance_m"]
            and yaw_error <= self.parameters["yaw_tolerance_rad"]
        ):
            raise RuntimeError(
                f"Final pose outside tolerance: XYZ {xyz_error:.3f} m, yaw {yaw_error:.3f} rad"
            )

    def run(self):
        self.wait(
            lambda: self.navigate.server_is_ready()
            and self.lifecycle.service_is_ready()
            and self.count_publishers("/behavior_tree_log") > 0,
            90.0,
            "navigation interfaces",
        )
        self.wait(self.lifecycle_is_active, 20.0, "active navigation lifecycle")
        self.wait(
            lambda: time.monotonic() - self.odom_at < 1.0
            and time.monotonic() - self.state_at < 1.5
            and self.odom.header.frame_id == "odom"
            and self.state.ground_state == VehicleState.ON_GROUND
            and self.state.arming_state == VehicleState.DISARMED
            and self.state.failsafe_state == VehicleState.FAILSAFE_INACTIVE,
            60.0,
            "fresh odometry and a disarmed vehicle on the ground",
        )
        self.ground_z = self.odom.pose.pose.position.z

        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = "map"
        goal.pose.pose.position.x = self.parameters["goal_x_m"]
        goal.pose.pose.position.y = self.parameters["goal_y_m"]
        goal.pose.pose.position.z = self.parameters["goal_z_m"]
        yaw = self.parameters["goal_yaw_rad"]
        goal.pose.pose.orientation.z = math.sin(yaw / 2.0)
        goal.pose.pose.orientation.w = math.cos(yaw / 2.0)

        self.phase = "takeoff"
        self.sent_at = time.monotonic()
        self.get_logger().info(
            "Sending one NavigateToPose goal from the ground with the default BT"
        )
        acceptance = self.navigate.send_goal_async(goal)
        self.wait(acceptance.done, 5.0, "goal acceptance")
        if not acceptance.result().accepted:
            raise RuntimeError("NavigateToPose goal rejected")
        result = acceptance.result().get_result_async()
        self.wait(result.done, 90.0, "navigation result")
        response = result.result()
        self.metrics["action_status"] = response.status
        self.metrics["navigation_error_code"] = response.result.error_code
        if response.status != GoalStatus.STATUS_SUCCEEDED or response.result.error_code:
            raise RuntimeError(f"Navigation failed: {response.result.error_msg}")
        self.wait(lambda: self.planning_started, 2.0, "BT planning trace")
        self.phase = "final_pose"
        self.check_goal_pose(goal)
        self.metrics["goal_duration_s"] = time.monotonic() - self.sent_at
        self.phase = "complete"

    def write_report(self, failure):
        if not self.parameters["report_file"]:
            return
        path = Path(self.parameters["report_file"])
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text(
            json.dumps(
                {
                    "scenario": "navigation_baseline",
                    "passed": failure is None,
                    "phase": self.phase,
                    "failure": failure,
                    "metrics": self.metrics,
                },
                indent=2,
            )
            + "\n"
        )


def main():
    rclpy.init()
    test = NavigationBaseline()
    failure = None
    try:
        test.run()
    except Exception as exc:
        failure = str(exc) or type(exc).__name__
        test.get_logger().error(failure)
    finally:
        test.write_report(failure)
        test.destroy_node()
        rclpy.try_shutdown()
    return int(failure is not None)


if __name__ == "__main__":
    raise SystemExit(main())
