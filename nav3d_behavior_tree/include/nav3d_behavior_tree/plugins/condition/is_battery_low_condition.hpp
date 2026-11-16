#pragma once

#include "behaviortree_cpp/condition_node.h"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/battery_state.hpp"

#include <memory>
#include <mutex>
#include <string>

namespace nav3d_behavior_tree {

class IsBatteryLowCondition : public BT::ConditionNode {
  public:
    IsBatteryLowCondition(const std::string& condition_name, const BT::NodeConfiguration& conf);

    IsBatteryLowCondition() = delete;

    BT::NodeStatus tick() override;

    void initialize();
    void createROSInterfaces();

    static BT::PortsList providedPorts() {
        return {
            BT::InputPort<double>("min_battery", "Minimum battery percentage/voltage"),
            BT::InputPort<std::string>("battery_topic", std::string("/battery_status"), "Battery topic"),
            BT::InputPort<bool>("is_voltage", false, "If true voltage will be used to check for low battery"),
        };
    }

  private:
    void batteryCallback(sensor_msgs::msg::BatteryState::SharedPtr msg);

    rclcpp::Node::SharedPtr m_node;
    rclcpp::CallbackGroup::SharedPtr m_callback_group;
    rclcpp::executors::SingleThreadedExecutor m_callback_group_executor;
    rclcpp::Subscription<sensor_msgs::msg::BatteryState>::SharedPtr m_battery_sub;
    std::string m_battery_topic;
    double m_min_battery;
    bool m_is_voltage;
    bool m_is_battery_low;
};

} // namespace nav3d_behavior_tree