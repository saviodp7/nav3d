#pragma once

#include "behaviortree_cpp/loggers/abstract_logger.h"
#include "nav3d_msgs/msg/behavior_tree_log.hpp"
#include "nav3d_msgs/msg/behavior_tree_status_change.hpp"
#include "rclcpp/rclcpp.hpp"
#include "tf2/time.hpp"
#include "tf2_ros/buffer_interface.h"

#include <memory>
#include <utility>
#include <vector>

namespace nav3d_behavior_tree {

class RosTopicLogger : public BT::StatusChangeLogger {
  public:
    RosTopicLogger(const rclcpp::Node::WeakPtr& ros_node, const BT::Tree& tree) : StatusChangeLogger(tree.rootNode()) {
        auto node = ros_node.lock();
        m_clock = node->get_clock();
        m_logger = node->get_logger();
        m_log_pub = node->create_publisher<nav3d_msgs::msg::BehaviorTreeLog>("behavior_tree_log", rclcpp::QoS(10));
    }

    void callback(BT::Duration timestamp, const BT::TreeNode& node, BT::NodeStatus prev_status,
                  BT::NodeStatus status) override {
        nav3d_msgs::msg::BehaviorTreeStatusChange event;

        event.timestamp = tf2_ros::toMsg(tf2::TimePoint(timestamp));
        event.node_name = node.name();
        event.uid = node.UID();
        event.previous_status = toStr(prev_status, false);
        event.current_status = toStr(status, false);
        m_event_log.push_back(std::move(event));

        RCLCPP_DEBUG(m_logger, "[%.3f]: %25s %s -> %s", std::chrono::duration<double>(timestamp).count(),
                     node.name().c_str(), toStr(prev_status, true).c_str(), toStr(status, true).c_str());
    }

    void flush() override {
        if (!m_event_log.empty()) {
            auto log_msg = std::make_unique<nav3d_msgs::msg::BehaviorTreeLog>();
            log_msg->timestamp = m_clock->now();
            log_msg->event_log = m_event_log;
            m_log_pub->publish(std::move(log_msg));
            m_event_log.clear();
        }
    }

  protected:
    rclcpp::Clock::SharedPtr m_clock;
    rclcpp::Logger m_logger{rclcpp::get_logger("bt_navigator")};
    rclcpp::Publisher<nav3d_msgs::msg::BehaviorTreeLog>::SharedPtr m_log_pub;
    std::vector<nav3d_msgs::msg::BehaviorTreeStatusChange> m_event_log;
};

} // namespace nav3d_behavior_tree