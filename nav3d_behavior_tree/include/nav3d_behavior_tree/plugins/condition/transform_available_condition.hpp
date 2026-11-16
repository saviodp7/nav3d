#pragma once

#include "behaviortree_cpp/condition_node.h"
#include "rclcpp/rclcpp.hpp"
#include "tf2_ros/buffer.h"

#include <atomic>
#include <memory>
#include <string>

namespace nav3d_behavior_tree {

class TransformAvailableCondition : public BT::ConditionNode {
  public:
    TransformAvailableCondition(const std::string& condition_name, const BT::NodeConfiguration& conf);

    TransformAvailableCondition() = delete;

    ~TransformAvailableCondition() override;

    BT::NodeStatus tick() override;

    void initialize();

    static BT::PortsList providedPorts() {
        return {BT::InputPort<std::string>("child", std::string(), "Child frame for transform"),
                BT::InputPort<std::string>("parent", std::string(), "parent frame for transform")};
    }

  private:
    rclcpp::Node::SharedPtr m_node;
    std::shared_ptr<tf2_ros::Buffer> m_tf;

    std::atomic<bool> m_was_found;

    std::string m_child_frame;
    std::string m_parent_frame;
};

} // namespace nav3d_behavior_tree