#include "nav3d_controller/plugins/stopped_goal_checker.hpp"

#include "nav3d_util/node_utils.hpp"
#include "pluginlib/class_list_macros.hpp"

#include <cmath>
#include <functional>
#include <limits>
#include <memory>
#include <string>
#include <vector>

using std::fabs;
using std::hypot;

using rcl_interfaces::msg::ParameterType;
using std::placeholders::_1;

namespace nav3d_controller {

StoppedGoalChecker::StoppedGoalChecker()
    : SimpleGoalChecker(), m_rot_stopped_velocity_radps(0.25), m_trans_stopped_velocity_mps(0.25) {}

void StoppedGoalChecker::initialize(const rclcpp_lifecycle::LifecycleNode::WeakPtr& parent,
                                    const std::string& plugin_name) {
    m_plugin_name = plugin_name;
    SimpleGoalChecker::initialize(parent, plugin_name);

    auto node = parent.lock();

    nav3d_util::declare_parameter_if_not_declared(node, plugin_name + ".rot_stopped_velocity_radps",
                                                  rclcpp::ParameterValue(0.25));
    nav3d_util::declare_parameter_if_not_declared(node, plugin_name + ".trans_stopped_velocity_mps",
                                                  rclcpp::ParameterValue(0.25));

    node->get_parameter(plugin_name + ".rot_stopped_velocity_radps", m_rot_stopped_velocity_radps);
    node->get_parameter(plugin_name + ".trans_stopped_velocity_mps", m_trans_stopped_velocity_mps);

    m_dyn_params_handler =
        node->add_on_set_parameters_callback(std::bind(&StoppedGoalChecker::dynamicParametersCallback, this, _1));
}

bool StoppedGoalChecker::isGoalReached(const geometry_msgs::msg::Pose& query_pose,
                                       const geometry_msgs::msg::Pose& goal_pose,
                                       const geometry_msgs::msg::Twist& velocity) {
    const bool in_goal_window = SimpleGoalChecker::isGoalReached(query_pose, goal_pose, velocity);
    if (!in_goal_window) {
        return false;
    }

    return fabs(velocity.angular.z) <= m_rot_stopped_velocity_radps &&
           hypot(velocity.linear.x, velocity.linear.y) <= m_trans_stopped_velocity_mps;
}

bool StoppedGoalChecker::getTolerances(geometry_msgs::msg::Pose& pose_tolerance,
                                       geometry_msgs::msg::Twist& vel_tolerance) {
    const double invalid_field = std::numeric_limits<double>::lowest();

    const bool ok = SimpleGoalChecker::getTolerances(pose_tolerance, vel_tolerance);

    vel_tolerance.linear.x = m_trans_stopped_velocity_mps;
    vel_tolerance.linear.y = m_trans_stopped_velocity_mps;
    vel_tolerance.linear.z = invalid_field;

    vel_tolerance.angular.x = invalid_field;
    vel_tolerance.angular.y = invalid_field;
    vel_tolerance.angular.z = m_rot_stopped_velocity_radps;

    return ok;
}

rcl_interfaces::msg::SetParametersResult
StoppedGoalChecker::dynamicParametersCallback(std::vector<rclcpp::Parameter> parameters) {
    rcl_interfaces::msg::SetParametersResult result;

    for (auto& parameter : parameters) {
        const auto& param_type = parameter.get_type();
        const auto& param_name = parameter.get_name();

        if (param_name.find(m_plugin_name + ".") != 0) {
            continue;
        }

        if (param_type == ParameterType::PARAMETER_DOUBLE) {
            if (param_name == m_plugin_name + ".rot_stopped_velocity_radps") {
                m_rot_stopped_velocity_radps = parameter.as_double();
            } else if (param_name == m_plugin_name + ".trans_stopped_velocity_mps") {
                m_trans_stopped_velocity_mps = parameter.as_double();
            }
        }
    }

    result.successful = true;
    return result;
}

} // namespace nav3d_controller

PLUGINLIB_EXPORT_CLASS(nav3d_controller::StoppedGoalChecker, nav3d_core::GoalChecker)