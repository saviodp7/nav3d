#include "nav3d_util/odometry_utils.hpp"

#include <functional>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <string>

namespace nav3d_util {

OdomSmoother::OdomSmoother(const rclcpp::Node::WeakPtr& parent, double filter_duration, const std::string& odom_topic)
    : m_odom_history_duration(rclcpp::Duration::from_seconds(filter_duration)) {
    auto node = parent.lock();
    if (!node) {
        throw std::runtime_error("OdomSmoother: parent node expired");
    }

    m_odom_sub = node->create_subscription<nav_msgs::msg::Odometry>(
        odom_topic, rclcpp::SystemDefaultsQoS(), std::bind(&OdomSmoother::odomCallback, this, std::placeholders::_1));

    m_odom_cumulate = nav_msgs::msg::Odometry{};
}

OdomSmoother::OdomSmoother(const nav3d_util::LifecycleNode::WeakPtr& parent, double filter_duration,
                           const std::string& odom_topic)
    : m_odom_history_duration(rclcpp::Duration::from_seconds(filter_duration)) {
    auto node = parent.lock();
    if (!node) {
        throw std::runtime_error("OdomSmoother: parent lifecycle node expired");
    }

    m_odom_sub = node->create_subscription<nav_msgs::msg::Odometry>(
        odom_topic, rclcpp::SystemDefaultsQoS(), std::bind(&OdomSmoother::odomCallback, this, std::placeholders::_1));

    m_odom_cumulate = nav_msgs::msg::Odometry{};
}

void OdomSmoother::odomCallback(const nav_msgs::msg::Odometry::SharedPtr msg) {
    std::lock_guard<std::mutex> lock(m_odom_mutex);
    m_received_odom = true;

    if (!m_odom_history.empty()) {
        auto current_time = rclcpp::Time(msg->header.stamp);
        auto front_time = rclcpp::Time(m_odom_history.front().header.stamp);

        while ((current_time - front_time) > m_odom_history_duration) {
            const auto& odom = m_odom_history.front();
            m_odom_cumulate.twist.twist.linear.x -= odom.twist.twist.linear.x;
            m_odom_cumulate.twist.twist.linear.y -= odom.twist.twist.linear.y;
            m_odom_cumulate.twist.twist.linear.z -= odom.twist.twist.linear.z;
            m_odom_cumulate.twist.twist.angular.x -= odom.twist.twist.angular.x;
            m_odom_cumulate.twist.twist.angular.y -= odom.twist.twist.angular.y;
            m_odom_cumulate.twist.twist.angular.z -= odom.twist.twist.angular.z;
            m_odom_history.pop_front();

            if (m_odom_history.empty()) {
                break;
            }

            front_time = rclcpp::Time(m_odom_history.front().header.stamp);
        }
    }

    m_odom_history.push_back(*msg);
    updateState();
}

void OdomSmoother::updateState() {
    const auto& odom = m_odom_history.back();

    m_odom_cumulate.twist.twist.linear.x += odom.twist.twist.linear.x;
    m_odom_cumulate.twist.twist.linear.y += odom.twist.twist.linear.y;
    m_odom_cumulate.twist.twist.linear.z += odom.twist.twist.linear.z;
    m_odom_cumulate.twist.twist.angular.x += odom.twist.twist.angular.x;
    m_odom_cumulate.twist.twist.angular.y += odom.twist.twist.angular.y;
    m_odom_cumulate.twist.twist.angular.z += odom.twist.twist.angular.z;

    m_vel_smooth.header = odom.header;

    const auto n = static_cast<double>(m_odom_history.size());
    m_vel_smooth.twist.linear.x = m_odom_cumulate.twist.twist.linear.x / n;
    m_vel_smooth.twist.linear.y = m_odom_cumulate.twist.twist.linear.y / n;
    m_vel_smooth.twist.linear.z = m_odom_cumulate.twist.twist.linear.z / n;
    m_vel_smooth.twist.angular.x = m_odom_cumulate.twist.twist.angular.x / n;
    m_vel_smooth.twist.angular.y = m_odom_cumulate.twist.twist.angular.y / n;
    m_vel_smooth.twist.angular.z = m_odom_cumulate.twist.twist.angular.z / n;
}

} // namespace nav3d_util
