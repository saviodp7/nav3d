#pragma once

#include "geometry_msgs/msg/twist.hpp"
#include "geometry_msgs/msg/twist_stamped.hpp"
#include "nav3d_util/lifecycle_node.hpp"
#include "nav3d_util/node_utils.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/lifecycle_publisher.hpp"

#include <memory>
#include <string>
#include <utility>

namespace nav3d_util {

class TwistPublisher {
  public:
    explicit TwistPublisher(nav3d_util::LifecycleNode::SharedPtr node, const std::string& topic, const rclcpp::QoS& qos)
        : m_topic(topic) {
        using nav3d_util::declare_parameter_if_not_declared;
        declare_parameter_if_not_declared(node, "enable_stamped_cmd_vel", rclcpp::ParameterValue{true});
        node->get_parameter("enable_stamped_cmd_vel", m_is_stamped);

        if (m_is_stamped) {
            m_twist_stamped_pub = node->create_publisher<geometry_msgs::msg::TwistStamped>(m_topic, qos);
        } else {
            m_twist_pub = node->create_publisher<geometry_msgs::msg::Twist>(m_topic, qos);
        }
    }

    void on_activate() {
        if (m_is_stamped) {
            m_twist_stamped_pub->on_activate();
        } else {
            m_twist_pub->on_activate();
        }
    }

    void on_deactivate() {
        if (m_is_stamped) {
            m_twist_stamped_pub->on_deactivate();
        } else {
            m_twist_pub->on_deactivate();
        }
    }

    [[nodiscard]] bool is_activated() const {
        if (m_is_stamped) {
            return m_twist_stamped_pub->is_activated();
        }
        return m_twist_pub->is_activated();
    }

    void publish(std::unique_ptr<geometry_msgs::msg::TwistStamped> velocity) {
        if (m_is_stamped) {
            m_twist_stamped_pub->publish(std::move(velocity));
            return;
        }

        auto twist_msg = std::make_unique<geometry_msgs::msg::Twist>(velocity->twist);
        m_twist_pub->publish(std::move(twist_msg));
    }

    [[nodiscard]] size_t get_subscription_count() const {
        if (m_is_stamped) {
            return m_twist_stamped_pub->get_subscription_count();
        }
        return m_twist_pub->get_subscription_count();
    }

  protected:
    std::string m_topic;
    bool m_is_stamped{true};
    rclcpp_lifecycle::LifecyclePublisher<geometry_msgs::msg::Twist>::SharedPtr m_twist_pub;
    rclcpp_lifecycle::LifecyclePublisher<geometry_msgs::msg::TwistStamped>::SharedPtr m_twist_stamped_pub;
};

} // namespace nav3d_util
