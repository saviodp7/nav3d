from pathlib import Path
from tempfile import NamedTemporaryFile
from uuid import uuid4

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    EmitEvent,
    ExecuteProcess,
    IncludeLaunchDescription,
    OpaqueFunction,
    RegisterEventHandler,
)
from launch.event_handlers import OnProcessExit, OnShutdown
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration

BAG_TOPICS = [
    "/odom",
    "/uav/state",
    "/uav/waypoint",
    "/fmu/out/vehicle_status_v1",
    "/fmu/out/vehicle_land_detected",
    "/fmu/in/offboard_control_mode",
    "/fmu/in/vehicle_command",
    "/fmu/out/vehicle_command_ack",
    "/fmu/in/trajectory_setpoint",
]


def merge(base, override):
    for key, value in override.items():
        if isinstance(value, dict) and isinstance(base.get(key), dict):
            merge(base[key], value)
        else:
            base[key] = value
    return base


def _finish_test(event, context):
    if event.returncode != 0:
        raise RuntimeError(f"System test failed (exit code {event.returncode})")
    if context.is_shutdown:
        return []
    return [EmitEvent(event=Shutdown(reason="System test passed"))]


def _start_test(context):
    scenario = LaunchConfiguration("scenario").perform(context)
    workspace_root = Path(LaunchConfiguration("workspace_root").perform(context))
    scenario_dir = (
        Path(get_package_share_directory("nav3d_system_tests")) / "scenarios" / scenario
    )
    if not scenario_dir.is_dir():
        raise RuntimeError(f"Unknown system-test scenario: {scenario}")
    scenario_config = yaml.safe_load((scenario_dir / "scenario.yaml").read_text())

    bringup = Path(get_package_share_directory("nav3d_bringup"))
    params = yaml.safe_load((bringup / "params/nav3d_params.yaml").read_text())
    merge(params, scenario_config.get("nav3d_params", {}))

    with NamedTemporaryFile(
        mode="w", prefix=f"nav3d-{scenario}-", suffix=".yaml", delete=False
    ) as config:
        yaml.safe_dump(params, config)
        params_path = Path(config.name)

    def remove_config(_context):
        params_path.unlink(missing_ok=True)

    log_dir = workspace_root / "log" / "system_tests"
    test_params = dict(scenario_config.get("test", {}))
    if test_params.get("behavior_tree"):
        test_params["behavior_tree"] = str(scenario_dir / test_params["behavior_tree"])
    test_params["report_file"] = str(log_dir / f"{scenario}.json")

    bag_recorder = ExecuteProcess(
        cmd=[
            "ros2",
            "bag",
            "record",
            "--output",
            str(log_dir / f"{scenario}_bag_{uuid4().hex}"),
            *BAG_TOPICS,
            *scenario_config.get("bag_topics", []),
        ],
        name="system_test_bag_recorder",
        output="log",
        sigterm_timeout="10",
        sigkill_timeout="5",
    )

    test_cmd = ["python3", str(scenario_dir / "test.py"), "--ros-args"]
    for name, value in test_params.items():
        test_cmd += ["-p", f"{name}:={value}"]
    test = ExecuteProcess(cmd=test_cmd, name=f"{scenario}_test", output="screen")

    return [
        RegisterEventHandler(
            OnShutdown(on_shutdown=[OpaqueFunction(function=remove_config)])
        ),
        RegisterEventHandler(OnProcessExit(target_action=test, on_exit=_finish_test)),
        bag_recorder,
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(bringup / "launch/bringup.launch.py")),
            launch_arguments={
                "use_simulation": "true",
                "use_px4": "true",
                "use_rviz": "false",
                "world": str(scenario_config.get("world", "default")),
                "gui": LaunchConfiguration("gui"),
                "navigation_params_file": str(params_path),
            }.items(),
        ),
        test,
    ]


def generate_launch_description() -> LaunchDescription:
    return LaunchDescription(
        [
            DeclareLaunchArgument("scenario"),
            DeclareLaunchArgument("gui", default_value="true"),
            DeclareLaunchArgument(
                "workspace_root",
                default_value="/ros2_ws/src/nav3d",
                description="Root of the Nav3D repository inside the dev container",
            ),
            OpaqueFunction(function=_start_test),
        ]
    )
