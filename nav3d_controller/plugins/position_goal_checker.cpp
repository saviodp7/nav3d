#include "nav3d_controller/plugins/position_goal_checker.hpp"

#include "nav3d_util/node_utils.hpp"
#include "pluginlib/class_list_macros.hpp"

#include <functional>
#include <limits>
#include <memory>
#include <string>
#include <vector>

using rcl_interfaces::msg::ParameterType;
using std::placeholders::_1;

namespace nav3d_controller {

PositionGoalChecker::PositionGoalChecker()
    : m_xy_goal_tolerance_m(0.25), m_xy_goal_tolerance_sq_m2(0.0625), m_stateful(true), m_position_reached(false) {}

void PositionGoalChecker::initialize(const rclcpp_lifecycle::LifecycleNode::WeakPtr& parent,
                                     const std::string& plugin_name) {
    m_plugin_name = plugin_name;
    auto node = parent.lock();

    nav3d_util::declare_parameter_if_not_declared(node, plugin_name + ".xy_goal_tolerance_m",
                                                  rclcpp::ParameterValue(0.25));
    nav3d_util::declare_parameter_if_not_declared(node, plugin_name + ".stateful", rclcpp::ParameterValue(true));

    node->get_parameter(plugin_name + ".xy_goal_tolerance_m", m_xy_goal_tolerance_m);
    node->get_parameter(plugin_name + ".stateful", m_stateful);

    m_xy_goal_tolerance_sq_m2 = m_xy_goal_tolerance_m * m_xy_goal_tolerance_m;

    m_dyn_params_handler =
        node->add_on_set_parameters_callback(std::bind(&PositionGoalChecker::dynamicParametersCallback, this, _1));
}

void PositionGoalChecker::reset() { m_position_reached = false; }

bool PositionGoalChecker::isGoalReached(const geometry_msgs::msg::Pose& query_pose,
                                        const geometry_msgs::msg::Pose& goal_pose, const geometry_msgs::msg::Twist&) {
    if (m_stateful && m_position_reached) {
        return true;
    }

    const double dx = query_pose.position.x - goal_pose.position.x;
    const double dy = query_pose.position.y - goal_pose.position.y;

    const bool reached = (dx * dx + dy * dy <= m_xy_goal_tolerance_sq_m2);

    if (m_stateful && reached) {
        m_position_reached = true;
    }

    return reached;
}

bool PositionGoalChecker::getTolerances(geometry_msgs::msg::Pose& pose_tolerance,
                                        geometry_msgs::msg::Twist& vel_tolerance) {
    const double invalid_field = std::numeric_limits<double>::lowest();

    pose_tolerance.position.x = m_xy_goal_tolerance_m;
    pose_tolerance.position.y = m_xy_goal_tolerance_m;
    pose_tolerance.position.z = invalid_field;

    pose_tolerance.orientation.x = 0.0;
    pose_tolerance.orientation.y = 0.0;
    pose_tolerance.orientation.z = 0.0;
    pose_tolerance.orientation.w = 1.0;

    vel_tolerance.linear.x = invalid_field;
    vel_tolerance.linear.y = invalid_field;
    vel_tolerance.linear.z = invalid_field;

    vel_tolerance.angular.x = invalid_field;
    vel_tolerance.angular.y = invalid_field;
    vel_tolerance.angular.z = invalid_field;

    return true;
}

void PositionGoalChecker::setXYGoalTolerance(double tolerance) {
    m_xy_goal_tolerance_m = tolerance;
    m_xy_goal_tolerance_sq_m2 = tolerance * tolerance;
}

rcl_interfaces::msg::SetParametersResult
PositionGoalChecker::dynamicParametersCallback(std::vector<rclcpp::Parameter> parameters) {
    rcl_interfaces::msg::SetParametersResult result;

    for (auto& parameter : parameters) {
        const auto& param_type = parameter.get_type();
        const auto& param_name = parameter.get_name();

        if (param_name.find(m_plugin_name + ".") != 0) {
            continue;
        }

        if (param_type == ParameterType::PARAMETER_DOUBLE) {
            if (param_name == m_plugin_name + ".xy_goal_tolerance_m") {
                m_xy_goal_tolerance_m = parameter.as_double();
                m_xy_goal_tolerance_sq_m2 = m_xy_goal_tolerance_m * m_xy_goal_tolerance_m;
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

PLUGINLIB_EXPORT_CLASS(nav3d_controller::PositionGoalChecker, nav3d_core::GoalChecker)