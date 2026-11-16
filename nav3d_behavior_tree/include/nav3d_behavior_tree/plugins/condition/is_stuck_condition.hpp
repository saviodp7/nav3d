#pragma once

#include "behaviortree_cpp/condition_node.h"
#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"

#include <atomic>
#include <deque>
#include <string>
#include <thread>

namespace nav3d_behavior_tree {

class IsStuckCondition : public BT::ConditionNode {
  public:
    IsStuckCondition(const std::string& condition_name, const BT::NodeConfiguration& conf);

    IsStuckCondition() = delete;

    ~IsStuckCondition() override;

    void onOdomReceived(const nav_msgs::msg::Odometry::SharedPtr msg);

    BT::NodeStatus tick() override;

    void logStuck(const std::string& msg) const;

    void updateStates();

    bool isStuck();

    static BT::PortsList providedPorts() { return {}; }

  private:
    rclcpp::Node::SharedPtr m_node;
    rclcpp::CallbackGroup::SharedPtr m_callback_group;
    rclcpp::executors::SingleThreadedExecutor m_callback_group_executor;
    std::thread callback_group_executor_thread;

    std::atomic<bool> m_is_stuck;

    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr m_odom_sub;
    std::deque<nav_msgs::msg::Odometry> m_odom_history;
    std::deque<nav_msgs::msg::Odometry>::size_type m_odom_history_size;

    double m_current_accel;

    double m_brake_accel_limit;
};

} // namespace nav3d_behavior_tree