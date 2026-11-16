#include "nav3d_behavior_tree/plugins/condition/is_battery_charging_condition.hpp"

#include <functional>
#include <string>

namespace nav3d_behavior_tree {

IsBatteryChargingCondition::IsBatteryChargingCondition(const std::string& condition_name,
                                                       const BT::NodeConfiguration& conf)
    : BT::ConditionNode(condition_name, conf), m_battery_topic("/battery_status"), m_is_battery_charging(false) {
    initialize();

    m_callback_group_executor.spin_some(std::chrono::nanoseconds(1));
}

void IsBatteryChargingCondition::initialize() { createROSInterfaces(); }

void IsBatteryChargingCondition::createROSInterfaces() {
    std::string battery_topic_new;
    getInput("battery_topic", battery_topic_new);

    if (battery_topic_new != m_battery_topic || !m_battery_sub) {
        m_battery_topic = battery_topic_new;
        auto node = config().blackboard->get<rclcpp::Node::SharedPtr>("node");
        m_callback_group = node->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive, false);
        m_callback_group_executor.add_callback_group(m_callback_group, node->get_node_base_interface());

        rclcpp::SubscriptionOptions sub_option;
        sub_option.callback_group = m_callback_group;
        m_battery_sub = node->create_subscription<sensor_msgs::msg::BatteryState>(
            m_battery_topic, rclcpp::SystemDefaultsQoS(),
            std::bind(&IsBatteryChargingCondition::batteryCallback, this, std::placeholders::_1), sub_option);
    }
}

BT::NodeStatus IsBatteryChargingCondition::tick() {
    if (!BT::isStatusActive(status())) {
        initialize();
    }

    m_callback_group_executor.spin_some();
    return m_is_battery_charging ? BT::NodeStatus::SUCCESS : BT::NodeStatus::FAILURE;
}

void IsBatteryChargingCondition::batteryCallback(sensor_msgs::msg::BatteryState::SharedPtr msg) {
    m_is_battery_charging = (msg->power_supply_status == sensor_msgs::msg::BatteryState::POWER_SUPPLY_STATUS_CHARGING);
}

} // namespace nav3d_behavior_tree

#include "behaviortree_cpp/bt_factory.h"
BT_REGISTER_NODES(factory) {
    factory.registerNodeType<nav3d_behavior_tree::IsBatteryChargingCondition>("IsBatteryCharging");
}