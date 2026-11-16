# Nav3D Behavior Server

`nav3d_behaviors` hosts lifecycle-managed `nav3d_core::Behavior` plugins. Each plugin owns its own action interface. The server loads plugins, forwards lifecycle transitions, and manages a shared TF buffer; it does not execute flight commands.

Configure `behavior_plugins` with unique IDs. An empty list keeps the server active without actions. Every configured ID requires an `<id>.plugin` parameter containing a pluginlib class name:

```yaml
behavior_server:
  ros__parameters:
    behavior_plugins: [example_plugin]
    example_plugin:
      plugin: example_package/ExampleBehavior
```

If any plugin cannot be created or configured, the entire configuration fails and previously created plugins are cleaned up in reverse order.
The bringup always starts and activates the server. There is no implicit plugin; the Takeoff plugin will supply the first action-level tests.
