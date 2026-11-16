#pragma once

#include "behaviortree_cpp/decorator_node.h"
#include "behaviortree_cpp/json_export.h"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "nav3d_behavior_tree/bt_utils.hpp"
#include "nav3d_behavior_tree/json_utils.hpp"
#include "rclcpp/rclcpp.hpp"

#include <chrono>
#include <string>
#include <vector>

namespace nav3d_behavior_tree {

class GoalUpdatedController : public BT::DecoratorNode {
  public:
    GoalUpdatedController(const std::string& name, const BT::NodeConfiguration& conf);

    static BT::PortsList providedPorts() {
        BT::RegisterJsonDefinition<geometry_msgs::msg::PoseStamped>();
        BT::RegisterJsonDefinition<nav_msgs::msg::Goals>();

        return {
            BT::InputPort<nav_msgs::msg::Goals>("goals", "Vector of navigation goals"),
            BT::InputPort<geometry_msgs::msg::PoseStamped>("goal", "Navigation goal"),
        };
    }

  private:
    BT::NodeStatus tick() override;

    bool m_goal_was_updated;
    geometry_msgs::msg::PoseStamped m_goal;
    nav_msgs::msg::Goals m_goals;
};

} // namespace nav3d_behavior_tree