#include "nav3d_behavior_tree/plugins/condition/is_battery_low_condition.hpp"

#include <functional>
#include <string>

namespace nav3d_behavior_tree {

IsBatteryLowCondition::IsBatteryLowCondition(const std::string& condition_name, const BT::NodeConfiguration& conf)
    : BT::ConditionNode(condition_name, conf), m_battery_topic("/battery_status"), m_min_battery(0.0),
      m_is_voltage(false), m_is_battery_low(false) {
    initialize();

    m_callback_group_executor.spin_some(std::chrono::nanoseconds(1));
}

void IsBatteryLowCondition::initialize() {
    getInput("min_battery", m_min_battery);
    getInput("is_voltage", m_is_voltage);

    createROSInterfaces();
}

void IsBatteryLowCondition::createROSInterfaces() {
    std::string battery_topic_new;
    getInput("battery_topic", battery_topic_new);

    if (battery_topic_new != m_battery_topic || !m_battery_sub) {
        m_battery_topic = battery_topic_new;
        m_node = config().blackboard->get<rclcpp::Node::SharedPtr>("node");
        m_callback_group = m_node->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive, false);
        m_callback_group_executor.add_callback_group(m_callback_group, m_node->get_node_base_interface());

        rclcpp::SubscriptionOptions sub_option;
        sub_option.callback_group = m_callback_group;
        m_battery_sub = m_node->create_subscription<sensor_msgs::msg::BatteryState>(
            m_battery_topic, rclcpp::SystemDefaultsQoS(),
            std::bind(&IsBatteryLowCondition::batteryCallback, this, std::placeholders::_1), sub_option);
    }
}

BT::NodeStatus IsBatteryLowCondition::tick() {
    if (!BT::isStatusActive(status())) {
        initialize();
    }

    m_callback_group_executor.spin_some();
    return m_is_battery_low ? BT::NodeStatus::SUCCESS : BT::NodeStatus::FAILURE;
}

void IsBatteryLowCondition::batteryCallback(sensor_msgs::msg::BatteryState::SharedPtr msg) {
    if (m_is_voltage) {
        m_is_battery_low = msg->voltage <= m_min_battery;
    } else {
        m_is_battery_low = msg->percentage <= m_min_battery;
    }
}

} // namespace nav3d_behavior_tree

#include "behaviortree_cpp/bt_factory.h"
BT_REGISTER_NODES(factory) { factory.registerNodeType<nav3d_behavior_tree::IsBatteryLowCondition>("IsBatteryLow"); }