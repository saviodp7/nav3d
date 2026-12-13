#pragma once

#include "geometry_msgs/msg/pose.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "nav3d_core/goal_checker.hpp"
#include "rcl_interfaces/msg/set_parameters_result.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/lifecycle_node.hpp"

#include <memory>
#include <string>
#include <vector>

namespace nav3d_controller {

class PositionGoalChecker : public nav3d_core::GoalChecker {
  public:
    PositionGoalChecker();
    ~PositionGoalChecker() override = default;

    void initialize(const rclcpp_lifecycle::LifecycleNode::WeakPtr& parent, const std::string& plugin_name) override;

    void reset() override;

    bool isGoalReached(const geometry_msgs::msg::Pose& query_pose, const geometry_msgs::msg::Pose& goal_pose,
                       const geometry_msgs::msg::Twist& velocity) override;

    bool getTolerances(geometry_msgs::msg::Pose& pose_tolerance, geometry_msgs::msg::Twist& vel_tolerance) override;

    void setXYGoalTolerance(double tolerance);

  protected:
    double m_xy_goal_tolerance_m{0.25};
    double m_xy_goal_tolerance_sq_m2{0.0625};

    bool m_stateful{true};
    bool m_position_reached{false};

    std::string m_plugin_name;
    rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr m_dyn_params_handler;

    rcl_interfaces::msg::SetParametersResult dynamicParametersCallback(std::vector<rclcpp::Parameter> parameters);
};

} // namespace nav3d_controller