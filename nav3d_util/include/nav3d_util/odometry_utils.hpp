#pragma once

#include "geometry_msgs/msg/twist.hpp"
#include "geometry_msgs/msg/twist_stamped.hpp"
#include "nav3d_util/lifecycle_node.hpp"
#include "nav3d_util/node_utils.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"

#include <chrono>
#include <deque>
#include <memory>
#include <mutex>
#include <string>

namespace nav3d_util {

class OdomSmoother {
  public:
    explicit OdomSmoother(const rclcpp::Node::WeakPtr& parent, double filter_duration = 0.3,
                          const std::string& odom_topic = "odom");

    explicit OdomSmoother(const nav3d_util::LifecycleNode::WeakPtr& parent, double filter_duration = 0.3,
                          const std::string& odom_topic = "odom");

    geometry_msgs::msg::Twist getTwist() {
        std::lock_guard<std::mutex> lock(m_odom_mutex);
        if (!m_received_odom) {
            RCLCPP_ERROR(rclcpp::get_logger("OdomSmoother"),
                         "OdomSmoother has not received any data yet, returning empty Twist");
            return geometry_msgs::msg::Twist{};
        }
        return m_vel_smooth.twist;
    }

    geometry_msgs::msg::TwistStamped getTwistStamped() {
        std::lock_guard<std::mutex> lock(m_odom_mutex);
        if (!m_received_odom) {
            RCLCPP_ERROR(rclcpp::get_logger("OdomSmoother"),
                         "OdomSmoother has not received any data yet, returning empty Twist");
            return geometry_msgs::msg::TwistStamped{};
        }
        return m_vel_smooth;
    }

    geometry_msgs::msg::Twist getRawTwist() {
        std::lock_guard<std::mutex> lock(m_odom_mutex);
        if (!m_received_odom) {
            RCLCPP_ERROR(rclcpp::get_logger("OdomSmoother"),
                         "OdomSmoother has not received any data yet, returning empty Twist");
            return geometry_msgs::msg::Twist{};
        }
        return m_odom_history.back().twist.twist;
    }

    geometry_msgs::msg::TwistStamped getRawTwistStamped() {
        std::lock_guard<std::mutex> lock(m_odom_mutex);
        if (!m_received_odom) {
            RCLCPP_ERROR(rclcpp::get_logger("OdomSmoother"),
                         "OdomSmoother has not received any data yet, returning empty Twist");
            return geometry_msgs::msg::TwistStamped{};
        }

        geometry_msgs::msg::TwistStamped twist_stamped;
        twist_stamped.header = m_odom_history.back().header;
        twist_stamped.twist = m_odom_history.back().twist.twist;
        return twist_stamped;
    }

  protected:
    void odomCallback(nav_msgs::msg::Odometry::SharedPtr msg);
    void updateState();

    bool m_received_odom{false};
    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr m_odom_sub;
    nav_msgs::msg::Odometry m_odom_cumulate;
    geometry_msgs::msg::TwistStamped m_vel_smooth;
    std::mutex m_odom_mutex;

    rclcpp::Duration m_odom_history_duration{0, 0};
    std::deque<nav_msgs::msg::Odometry> m_odom_history;
};

} // namespace nav3d_util
