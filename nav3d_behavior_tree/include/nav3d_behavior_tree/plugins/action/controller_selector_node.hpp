#pragma once

#include "behaviortree_cpp/action_node.h"
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/string.hpp"

#include <memory>
#include <string>

namespace nav3d_behavior_tree {

class ControllerSelector : public BT::SyncActionNode {
  public:
    ControllerSelector(const std::string& xml_tag_name, const BT::NodeConfiguration& conf);

    static BT::PortsList providedPorts() {
        return {BT::InputPort<std::string>(
                    "default_controller",
                    "the default controller to use if there is not any external topic message received."),
                BT::InputPort<std::string>("topic_name", "controller_selector",
                                           "the input topic name to select the controller"),
                BT::OutputPort<std::string>("selected_controller", "Selected controller by subscription")};
    }

  private:
    void initialize();
    void createROSInterfaces();

    BT::NodeStatus tick() override;

    void callbackControllerSelect(const std_msgs::msg::String::SharedPtr msg);

    rclcpp::Subscription<std_msgs::msg::String>::SharedPtr m_controller_selector_sub;

    std::string m_last_selected_controller;

    rclcpp::Node::SharedPtr m_node;
    rclcpp::CallbackGroup::SharedPtr m_callback_group;
    rclcpp::executors::SingleThreadedExecutor m_callback_group_executor;

    std::string m_topic_name;
};

} // namespace nav3d_behavior_tree