#pragma once

#include "behaviortree_cpp/condition_node.h"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/battery_state.hpp"

#include <memory>
#include <mutex>
#include <string>

namespace nav3d_behavior_tree {

class IsBatteryChargingCondition : public BT::ConditionNode {
  public:
    IsBatteryChargingCondition(const std::string& condition_name, const BT::NodeConfiguration& conf);

    IsBatteryChargingCondition() = delete;

    BT::NodeStatus tick() override;

    static BT::PortsList providedPorts() {
        return {BT::InputPort<std::string>("battery_topic", std::string("/battery_status"), "Battery topic")};
    }

  private:
    void initialize();
    void createROSInterfaces();

    void batteryCallback(sensor_msgs::msg::BatteryState::SharedPtr msg);

    rclcpp::CallbackGroup::SharedPtr m_callback_group;
    rclcpp::executors::SingleThreadedExecutor m_callback_group_executor;
    rclcpp::Subscription<sensor_msgs::msg::BatteryState>::SharedPtr m_battery_sub;
    std::string m_battery_topic;
    bool m_is_battery_charging;
};

} // namespace nav3d_behavior_tree