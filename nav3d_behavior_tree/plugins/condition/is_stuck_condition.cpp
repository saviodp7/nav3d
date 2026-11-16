#include "nav3d_behavior_tree/plugins/condition/is_stuck_condition.hpp"

#include <chrono>
#include <functional>
#include <string>

using namespace std::chrono_literals; // NOLINT

namespace nav3d_behavior_tree {

IsStuckCondition::IsStuckCondition(const std::string& condition_name, const BT::NodeConfiguration& conf)
    : BT::ConditionNode(condition_name, conf), m_is_stuck(false), m_odom_history_size(10), m_current_accel(0.0),
      m_brake_accel_limit(-10.0) {
    m_node = config().blackboard->get<rclcpp::Node::SharedPtr>("node");
    m_callback_group = m_node->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive, false);
    m_callback_group_executor.add_callback_group(m_callback_group, m_node->get_node_base_interface());
    callback_group_executor_thread = std::thread([this]() { m_callback_group_executor.spin(); });

    rclcpp::SubscriptionOptions sub_option;
    sub_option.callback_group = m_callback_group;
    m_odom_sub = m_node->create_subscription<nav_msgs::msg::Odometry>(
        "odom", rclcpp::SystemDefaultsQoS(), std::bind(&IsStuckCondition::onOdomReceived, this, std::placeholders::_1),
        sub_option);

    RCLCPP_DEBUG(m_node->get_logger(), "Initialized an IsStuckCondition BT node");

    RCLCPP_INFO_ONCE(m_node->get_logger(), "Waiting on odometry");
}

IsStuckCondition::~IsStuckCondition() {
    RCLCPP_DEBUG(m_node->get_logger(), "Shutting down IsStuckCondition BT node");
    m_callback_group_executor.cancel();
    callback_group_executor_thread.join();
}

void IsStuckCondition::onOdomReceived(const typename nav_msgs::msg::Odometry::SharedPtr msg) {
    RCLCPP_INFO_ONCE(m_node->get_logger(), "Got odometry");

    while (m_odom_history.size() >= m_odom_history_size) {
        m_odom_history.pop_front();
    }

    m_odom_history.push_back(*msg);

    updateStates();
}

BT::NodeStatus IsStuckCondition::tick() {
    if (m_is_stuck) {
        logStuck("Robot got stuck!");
        return BT::NodeStatus::SUCCESS;
    }

    logStuck("Robot is free");
    return BT::NodeStatus::FAILURE;
}

void IsStuckCondition::logStuck(const std::string& msg) const {
    static std::string prev_msg;

    if (msg == prev_msg) {
        return;
    }

    RCLCPP_INFO(m_node->get_logger(), "%s", msg.c_str());
    prev_msg = msg;
}

void IsStuckCondition::updateStates() {
    if (m_odom_history.size() > 2) {
        auto curr_odom = m_odom_history.end()[-1];
        double curr_time = static_cast<double>(curr_odom.header.stamp.sec);
        curr_time += (static_cast<double>(curr_odom.header.stamp.nanosec)) * 1e-9;

        auto prev_odom = m_odom_history.end()[-2];
        double prev_time = static_cast<double>(prev_odom.header.stamp.sec);
        prev_time += (static_cast<double>(prev_odom.header.stamp.nanosec)) * 1e-9;

        double dt = curr_time - prev_time;
        double vel_diff = static_cast<double>(curr_odom.twist.twist.linear.x - prev_odom.twist.twist.linear.x);
        m_current_accel = vel_diff / dt;
    }

    m_is_stuck = isStuck();
}

bool IsStuckCondition::isStuck() {
    if (m_current_accel < m_brake_accel_limit) {
        RCLCPP_DEBUG(m_node->get_logger(),
                     "Current deceleration is beyond brake limit."
                     " brake limit: %.2f, current accel: %.2f",
                     m_brake_accel_limit, m_current_accel);

        return true;
    }

    return false;
}

} // namespace nav3d_behavior_tree

#include "behaviortree_cpp/bt_factory.h"
BT_REGISTER_NODES(factory) { factory.registerNodeType<nav3d_behavior_tree::IsStuckCondition>("IsStuck"); }