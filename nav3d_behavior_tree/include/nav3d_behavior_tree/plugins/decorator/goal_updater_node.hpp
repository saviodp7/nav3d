#pragma once

#include "behaviortree_cpp/decorator_node.h"
#include "behaviortree_cpp/json_export.h"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "nav3d_behavior_tree/bt_utils.hpp"
#include "nav3d_behavior_tree/json_utils.hpp"
#include "nav_msgs/msg/goals.hpp"
#include "rclcpp/rclcpp.hpp"

#include <memory>
#include <string>

namespace nav3d_behavior_tree {

class GoalUpdater : public BT::DecoratorNode {
  public:
    GoalUpdater(const std::string& xml_tag_name, const BT::NodeConfiguration& conf);

    static BT::PortsList providedPorts() {
        BT::RegisterJsonDefinition<geometry_msgs::msg::PoseStamped>();
        BT::RegisterJsonDefinition<nav_msgs::msg::Goals>();

        return {BT::InputPort<geometry_msgs::msg::PoseStamped>("input_goal", "Original Goal"),
                BT::InputPort<nav_msgs::msg::Goals>("input_goals", "Original Goals"),
                BT::OutputPort<geometry_msgs::msg::PoseStamped>("output_goal", "Received Goal by subscription"),
                BT::OutputPort<nav_msgs::msg::Goals>("output_goals", "Received Goals by subscription")};
    }

  private:
    void initialize();
    void createROSInterfaces();

    BT::NodeStatus tick() override;

    void callback_updated_goal(const geometry_msgs::msg::PoseStamped::SharedPtr msg);
    void callback_updated_goals(const nav_msgs::msg::Goals::SharedPtr msg);

    rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr m_goal_sub;
    rclcpp::Subscription<nav_msgs::msg::Goals>::SharedPtr m_goals_sub;

    geometry_msgs::msg::PoseStamped m_last_goal_received;
    bool m_last_goal_received_set{false};
    nav_msgs::msg::Goals m_last_goals_received;
    bool m_last_goals_received_set{false};

    rclcpp::Node::SharedPtr m_node;
    rclcpp::CallbackGroup::SharedPtr m_callback_group;
    rclcpp::executors::SingleThreadedExecutor m_callback_group_executor;
    std::string m_goal_updater_topic;
    std::string m_goals_updater_topic;
};

} // namespace nav3d_behavior_tree