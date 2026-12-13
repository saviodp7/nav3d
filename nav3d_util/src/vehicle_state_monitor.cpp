#include "nav3d_util/vehicle_state_monitor.hpp"

#include "rclcpp_lifecycle/lifecycle_node.hpp"

#include <functional>
#include <mutex>
#include <stdexcept>

namespace nav3d_util {

struct VehicleStateMonitor::State {
    void onVehicleState(const nav3d_msgs::msg::VehicleState& message);

    std::mutex mutex;
    std::optional<ReceivedVehicleState> latest_state;
};

void VehicleStateMonitor::State::onVehicleState(const nav3d_msgs::msg::VehicleState& message) {
    const auto received_at = SteadyClock::now();
    std::lock_guard lock(mutex);
    latest_state = ReceivedVehicleState{message, received_at};
}

VehicleStateMonitor::VehicleStateMonitor(rclcpp_lifecycle::LifecycleNode& node, const std::string& topic)
    : m_state(std::make_shared<State>()) {
    if (topic.empty()) {
        throw std::invalid_argument("vehicle_state_topic must be nonempty");
    }

    m_subscription = node.create_subscription<nav3d_msgs::msg::VehicleState>(
        topic, rclcpp::QoS(1).reliable().durability_volatile(),
        std::bind(&State::onVehicleState, m_state, std::placeholders::_1));
}

std::optional<VehicleStateMonitor::ReceivedVehicleState> VehicleStateMonitor::latest() const {
    std::lock_guard lock(m_state->mutex);
    return m_state->latest_state;
}

} // namespace nav3d_util
