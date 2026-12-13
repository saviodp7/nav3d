#pragma once

#include "nav3d_core/behavior_tree_navigator.hpp"
#include "nav3d_util/lifecycle_node.hpp"
#include "nav3d_util/odometry_utils.hpp"
#include "pluginlib/class_loader.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "tf2_ros/buffer.h"
#include "tf2_ros/create_timer_ros.h"
#include "tf2_ros/transform_listener.h"

#include <memory>
#include <string>
#include <vector>

namespace nav3d_bt_navigator {

class BtNavigator : public nav3d_util::LifecycleNode {
  public:
    explicit BtNavigator(rclcpp::NodeOptions options = rclcpp::NodeOptions());
    ~BtNavigator();

  protected:
    nav3d_util::CallbackReturn on_configure(const rclcpp_lifecycle::State& state) override;
    nav3d_util::CallbackReturn on_activate(const rclcpp_lifecycle::State& state) override;
    nav3d_util::CallbackReturn on_deactivate(const rclcpp_lifecycle::State& state) override;
    nav3d_util::CallbackReturn on_cleanup(const rclcpp_lifecycle::State& state) override;
    nav3d_util::CallbackReturn on_shutdown(const rclcpp_lifecycle::State& state) override;

    pluginlib::ClassLoader<nav3d_core::NavigatorBase> m_class_loader;
    std::vector<pluginlib::UniquePtr<nav3d_core::NavigatorBase>> m_navigators;
    nav3d_core::NavigatorMuxer m_plugin_muxer;

    std::shared_ptr<nav3d_util::OdomSmoother> m_odom_smoother;

    std::string m_robot_frame;
    std::string m_global_frame;
    double m_transform_tolerance_s;
    double m_filter_duration_s;
    std::string m_odom_topic;

    std::shared_ptr<tf2_ros::Buffer> m_tf;
    std::shared_ptr<tf2_ros::TransformListener> m_tf_listener;
};

} // namespace nav3d_bt_navigator