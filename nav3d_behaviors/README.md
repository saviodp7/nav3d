# Nav3D Behavior Server

`nav3d_behaviors` hosts lifecycle-managed `nav3d_core::Behavior` plugins. Each plugin owns its own action interface. The server loads plugins, forwards lifecycle transitions, and manages a shared TF buffer; it does not execute flight commands.

## Available plugins

- `nav3d_behaviors/Takeoff`: Takes off to the requested height relative to the initial odometry position, maintaining the initial X, Y, and yaw. Succeeds once the vehicle stabilizes at the target height.
