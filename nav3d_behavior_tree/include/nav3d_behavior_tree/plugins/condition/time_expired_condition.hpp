#pragma once

#include "behaviortree_cpp/condition_node.h"
#include "rclcpp/rclcpp.hpp"

#include <string>

namespace nav3d_behavior_tree {

class TimeExpiredCondition : public BT::ConditionNode {
  public:
    TimeExpiredCondition(const std::string& condition_name, const BT::NodeConfiguration& conf);

    TimeExpiredCondition() = delete;

    BT::NodeStatus tick() override;

    void initialize();

    static BT::PortsList providedPorts() { return {BT::InputPort<double>("seconds", 1.0, "Seconds")}; }

  private:
    rclcpp::Node::SharedPtr m_node;
    rclcpp::Time m_start;
    double m_period;
};

} // namespace nav3d_behavior_tree