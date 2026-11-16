#pragma once

#include "nav3d_core/behavior.hpp"
#include "nav3d_util/lifecycle_node.hpp"
#include "pluginlib/class_loader.hpp"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"

#include <memory>
#include <string>
#include <vector>

namespace nav3d_behaviors {

class BehaviorServer : public nav3d_util::LifecycleNode {
  public:
    explicit BehaviorServer(const rclcpp::NodeOptions& options = rclcpp::NodeOptions());
    ~BehaviorServer() override = default;

  protected:
    nav3d_util::CallbackReturn on_configure(const rclcpp_lifecycle::State& state) override;
    nav3d_util::CallbackReturn on_activate(const rclcpp_lifecycle::State& state) override;
    nav3d_util::CallbackReturn on_deactivate(const rclcpp_lifecycle::State& state) override;
    nav3d_util::CallbackReturn on_cleanup(const rclcpp_lifecycle::State& state) override;
    nav3d_util::CallbackReturn on_shutdown(const rclcpp_lifecycle::State& state) override;
    nav3d_util::CallbackReturn on_error(const rclcpp_lifecycle::State& state) override;

  private:
    struct PluginEntry {
        std::string id;
        std::string type;
        pluginlib::UniquePtr<nav3d_core::Behavior> plugin;
        bool active{false};
    };

    bool deactivatePlugins() noexcept;
    bool cleanupPlugins() noexcept;

    pluginlib::ClassLoader<nav3d_core::Behavior> m_plugin_loader;
    std::vector<PluginEntry> m_behaviors;
    std::shared_ptr<tf2_ros::Buffer> m_tf;
    std::shared_ptr<tf2_ros::TransformListener> m_tf_listener;
};

} // namespace nav3d_behaviors
