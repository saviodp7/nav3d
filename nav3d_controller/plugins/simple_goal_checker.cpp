#include "nav3d_controller/plugins/simple_goal_checker.hpp"

#include "angles/angles.h"
#include "nav3d_util/geometry_utils.hpp"
#include "nav3d_util/node_utils.hpp"
#include "pluginlib/class_list_macros.hpp"

#include <cmath>
#include <functional>
#include <limits>
#include <memory>
#include <string>
#include <vector>

#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wpedantic"
#include "tf2/utils.hpp"
#pragma GCC diagnostic pop

using rcl_interfaces::msg::ParameterType;
using std::placeholders::_1;

namespace nav3d_controller {

SimpleGoalChecker::SimpleGoalChecker()
    : m_xyz_goal_tolerance_m(0.05), m_yaw_goal_tolerance_rad(0.05), m_stateful(true), m_check_xyz(true),
      m_xyz_goal_tolerance_sq_m2(m_xyz_goal_tolerance_m * m_xyz_goal_tolerance_m) {}

void SimpleGoalChecker::initialize(const rclcpp_lifecycle::LifecycleNode::WeakPtr& parent,
                                   const std::string& plugin_name) {
    m_plugin_name = plugin_name;
    auto node = parent.lock();

    nav3d_util::declare_parameter_if_not_declared(node, plugin_name + ".xyz_goal_tolerance_m",
                                                  rclcpp::ParameterValue(0.25));
    nav3d_util::declare_parameter_if_not_declared(node, plugin_name + ".yaw_goal_tolerance_rad",
                                                  rclcpp::ParameterValue(0.25));
    nav3d_util::declare_parameter_if_not_declared(node, plugin_name + ".stateful", rclcpp::ParameterValue(true));

    node->get_parameter(plugin_name + ".xyz_goal_tolerance_m", m_xyz_goal_tolerance_m);
    node->get_parameter(plugin_name + ".yaw_goal_tolerance_rad", m_yaw_goal_tolerance_rad);
    node->get_parameter(plugin_name + ".stateful", m_stateful);

    m_xyz_goal_tolerance_sq_m2 = m_xyz_goal_tolerance_m * m_xyz_goal_tolerance_m;

    m_dyn_params_handler =
        node->add_on_set_parameters_callback(std::bind(&SimpleGoalChecker::dynamicParametersCallback, this, _1));
}

void SimpleGoalChecker::reset() { m_check_xyz = true; }

bool SimpleGoalChecker::isGoalReached(const geometry_msgs::msg::Pose& query_pose,
                                      const geometry_msgs::msg::Pose& goal_pose, const geometry_msgs::msg::Twist&) {
    if (m_check_xyz) {
        const double dx = query_pose.position.x - goal_pose.position.x;
        const double dy = query_pose.position.y - goal_pose.position.y;
        const double dz = query_pose.position.z - goal_pose.position.z;

        if (dx * dx + dy * dy + dz * dz > m_xyz_goal_tolerance_sq_m2) {
            return false;
        }

        if (m_stateful) {
            m_check_xyz = false;
        }
    }

    const double dyaw =
        angles::shortest_angular_distance(tf2::getYaw(query_pose.orientation), tf2::getYaw(goal_pose.orientation));

    return std::fabs(dyaw) <= m_yaw_goal_tolerance_rad;
}

bool SimpleGoalChecker::getTolerances(geometry_msgs::msg::Pose& pose_tolerance,
                                      geometry_msgs::msg::Twist& vel_tolerance) {
    const double invalid_field = std::numeric_limits<double>::lowest();

    pose_tolerance.position.x = m_xyz_goal_tolerance_m;
    pose_tolerance.position.y = m_xyz_goal_tolerance_m;
    pose_tolerance.position.z = m_xyz_goal_tolerance_m;
    pose_tolerance.orientation = nav3d_util::geometry_utils::orientationAroundZAxis(m_yaw_goal_tolerance_rad);

    vel_tolerance.linear.x = invalid_field;
    vel_tolerance.linear.y = invalid_field;
    vel_tolerance.linear.z = invalid_field;

    vel_tolerance.angular.x = invalid_field;
    vel_tolerance.angular.y = invalid_field;
    vel_tolerance.angular.z = invalid_field;

    return true;
}

rcl_interfaces::msg::SetParametersResult
SimpleGoalChecker::dynamicParametersCallback(std::vector<rclcpp::Parameter> parameters) {
    rcl_interfaces::msg::SetParametersResult result;

    for (auto& parameter : parameters) {
        const auto& param_type = parameter.get_type();
        const auto& param_name = parameter.get_name();

        if (param_name.find(m_plugin_name + ".") != 0) {
            continue;
        }

        if (param_type == ParameterType::PARAMETER_DOUBLE) {
            if (param_name == m_plugin_name + ".xyz_goal_tolerance_m") {
                m_xyz_goal_tolerance_m = parameter.as_double();
                m_xyz_goal_tolerance_sq_m2 = m_xyz_goal_tolerance_m * m_xyz_goal_tolerance_m;
            } else if (param_name == m_plugin_name + ".yaw_goal_tolerance_rad") {
                m_yaw_goal_tolerance_rad = parameter.as_double();
            }
        } else if (param_type == ParameterType::PARAMETER_BOOL) {
            if (param_name == m_plugin_name + ".stateful") {
                m_stateful = parameter.as_bool();
            }
        }
    }

    result.successful = true;
    return result;
}

} // namespace nav3d_controller

PLUGINLIB_EXPORT_CLASS(nav3d_controller::SimpleGoalChecker, nav3d_core::GoalChecker)