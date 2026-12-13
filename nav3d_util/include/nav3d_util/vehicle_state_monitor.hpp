#pragma once

#include "nav3d_msgs/msg/vehicle_state.hpp"
#include "rclcpp/subscription.hpp"

#include <chrono>
#include <memory>
#include <optional>
#include <string>

namespace rclcpp_lifecycle {
class LifecycleNode;
}

namespace nav3d_util {

class VehicleStateMonitor {
  public:
    using SteadyClock = std::chrono::steady_clock;

    struct ReceivedVehicleState {
        nav3d_msgs::msg::VehicleState state;
        SteadyClock::time_point received_at;
    };

    VehicleStateMonitor(rclcpp_lifecycle::LifecycleNode& node, const std::string& topic);

    [[nodiscard]] std::optional<ReceivedVehicleState> latest() const;

  private:
    struct State;

    std::shared_ptr<State> m_state;
    rclcpp::Subscription<nav3d_msgs::msg::VehicleState>::SharedPtr m_subscription;
};

} // namespace nav3d_util
