#pragma once

#include "behaviortree_cpp/condition_node.h"
#include "nav3d_msgs/srv/is_path_valid.hpp"
#include "nav_msgs/msg/path.hpp"
#include "rclcpp/rclcpp.hpp"

#include <chrono>
#include <memory>
#include <string>

namespace nav3d_behavior_tree {

class IsPathValidCondition : public BT::ConditionNode {
  public:
    IsPathValidCondition(const std::string& condition_name, const BT::NodeConfiguration& conf);

    static BT::PortsList providedPorts() {
        return {BT::InputPort<nav_msgs::msg::Path>("path"), BT::InputPort<std::string>("service_name", "is_path_valid"),
                BT::InputPort<std::chrono::milliseconds>("server_timeout")};
    }

    BT::NodeStatus tick() override;

  private:
    rclcpp::Node::SharedPtr m_node;
    rclcpp::Client<nav3d_msgs::srv::IsPathValid>::SharedPtr m_client;
    std::string m_service_name{"is_path_valid"};
    std::chrono::milliseconds m_server_timeout{1000};
};

} // namespace nav3d_behavior_tree