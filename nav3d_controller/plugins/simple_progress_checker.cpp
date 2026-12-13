#include "nav3d_controller/plugins/simple_progress_checker.hpp"

#include "nav3d_util/node_utils.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "tf2/utils.h"

#include <cmath>
#include <functional>
#include <string>
#include <vector>

using rcl_interfaces::msg::ParameterType;
using std::placeholders::_1;

namespace nav3d_controller {

static geometry_msgs::msg::Pose2D toPose2D(const geometry_msgs::msg::Pose& pose) {
    geometry_msgs::msg::Pose2D out;
    out.x = pose.position.x;
    out.y = pose.position.y;
    out.theta = tf2::getYaw(pose.orientation);
    return out;
}

void SimpleProgressChecker::initialize(const rclcpp_lifecycle::LifecycleNode::WeakPtr& parent,
                                       const std::string& plugin_name) {
    m_plugin_name = plugin_name;
    auto node = parent.lock();

    m_clock = node->get_clock();

    nav3d_util::declare_parameter_if_not_declared(node, plugin_name + ".required_movement_radius_m",
                                                  rclcpp::ParameterValue(0.5));
    nav3d_util::declare_parameter_if_not_declared(node, plugin_name + ".movement_time_allowance_s",
                                                  rclcpp::ParameterValue(10.0));

    node->get_parameter_or(plugin_name + ".required_movement_radius_m", m_radius, 0.5);

    double time_allowance_param = 0.0;
    node->get_parameter_or(plugin_name + ".movement_time_allowance_s", time_allowance_param, 10.0);
    m_time_allowance = rclcpp::Duration::from_seconds(time_allowance_param);

    m_dyn_params_handler =
        node->add_on_set_parameters_callback(std::bind(&SimpleProgressChecker::dynamicParametersCallback, this, _1));
}

bool SimpleProgressChecker::check(geometry_msgs::msg::PoseStamped& current_pose) {
    const auto current_pose2d = toPose2D(current_pose.pose);

    if (!m_baseline_pose_set || isRobotMovedEnough(current_pose2d)) {
        resetBaselinePose(current_pose2d);
        return true;
    }

    return (m_clock->now() - m_baseline_time) <= m_time_allowance;
}

void SimpleProgressChecker::reset() { m_baseline_pose_set = false; }

void SimpleProgressChecker::resetBaselinePose(const geometry_msgs::msg::Pose2D& pose) {
    m_baseline_pose = pose;
    m_baseline_time = m_clock->now();
    m_baseline_pose_set = true;
}

bool SimpleProgressChecker::isRobotMovedEnough(const geometry_msgs::msg::Pose2D& pose) {
    return pose_distance(pose, m_baseline_pose) > m_radius;
}

double SimpleProgressChecker::pose_distance(const geometry_msgs::msg::Pose2D& a, const geometry_msgs::msg::Pose2D& b) {
    return std::hypot(a.x - b.x, a.y - b.y);
}

rcl_interfaces::msg::SetParametersResult
SimpleProgressChecker::dynamicParametersCallback(std::vector<rclcpp::Parameter> parameters) {
    rcl_interfaces::msg::SetParametersResult result;

    for (auto& parameter : parameters) {
        const auto& type = parameter.get_type();
        const auto& name = parameter.get_name();

        if (type == ParameterType::PARAMETER_DOUBLE) {
            if (name == m_plugin_name + ".required_movement_radius_m") {
                m_radius = parameter.as_double();
            } else if (name == m_plugin_name + ".movement_time_allowance_s") {
                m_time_allowance = rclcpp::Duration::from_seconds(parameter.as_double());
            }
        }
    }

    result.successful = true;
    return result;
}

} // namespace nav3d_controller

PLUGINLIB_EXPORT_CLASS(nav3d_controller::SimpleProgressChecker, nav3d_core::ProgressChecker)