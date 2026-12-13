# Nav3D system tests

System tests for Nav3D in simulation. Each scenario is a folder in `scenarios/` with:

- `scenario.yaml`: parameter overrides merged over `nav3d_params.yaml` (`nav3d_params`) and parameters of the test node (`test`).
- one or more Behavior Trees, loaded by the test.
- `test.py`: the checks. It writes `log/system_tests/<scenario>.json`.

`system_test.launch.py` starts PX4, Gazebo, Nav3D and a rosbag with the scenario's parameters, then runs its `test.py`.

```bash
ros2 run nav3d_system_tests run_system_test <scenario> gui:=false
```

## Scenarios

- `takeoff`: a Behavior Tree with only the `Takeoff` node. Checks that the vehicle stays on the ground before the goal, climbs 0.50 m and holds the hover for 3 s.
- `navigation_baseline`: sends one navigation goal from the ground using the default BT. Checks that Takeoff succeeds before planning starts and that the vehicle reaches the goal in `map`.
