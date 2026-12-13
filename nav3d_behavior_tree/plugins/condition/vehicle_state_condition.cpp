#include "nav3d_behavior_tree/plugins/condition/vehicle_state_condition.hpp"

#include "behaviortree_cpp/bt_factory.h"
#include "nav3d_msgs/action/navigate_to_pose.hpp"
#include "nav3d_msgs/action/takeoff.hpp"
#include "nav3d_msgs/msg/vehicle_state.hpp"
#include "nav3d_util/time_utils.hpp"
#include "nav3d_util/vehicle_state_monitor.hpp"

#include <cmath>

namespace nav3d_behavior_tree {

using NavigationResult = nav3d_msgs::action::NavigateToPose::Result;
using TakeoffResult = nav3d_msgs::action::Takeoff::Result;
using VehicleState = nav3d_msgs::msg::VehicleState;
using SteadyClock = nav3d_util::VehicleStateMonitor::SteadyClock;

VehicleStateCondition::VehicleStateCondition(const std::string& name, const BT::NodeConfiguration& config,
                                             Operation operation)
    : BT::ConditionNode(name, config), m_operation(operation) {
    const auto state_timeout = getInput<double>("state_timeout_s");
    if (!state_timeout || !std::isfinite(state_timeout.value()) || state_timeout.value() <= 0.0) {
        throw BT::RuntimeError(name, ": state_timeout_s must be finite and positive");
    }
    m_state_timeout_s = state_timeout.value();

    auto* blackboard = config.blackboard->rootBlackboard();
    if (!blackboard->get("vehicle_state_monitor", m_state_monitor) || !m_state_monitor) {
        throw BT::RuntimeError(name, " requires a vehicle state monitor");
    }
}

BT::PortsList VehicleStateCondition::providedPorts() {
    return {
        BT::InputPort<double>("state_timeout_s", 1.5, "Maximum time since receiving vehicle state in seconds"),
        BT::OutputPort<uint16_t>("error_code_id", "Vehicle state error code"),
        BT::OutputPort<std::string>("error_msg", "Vehicle state error message"),
    };
}

BT::NodeStatus VehicleStateCondition::tick() {
    const auto latest_state = m_state_monitor->latest();
    if (!latest_state ||
        nav3d_util::seconds_between(latest_state->received_at, SteadyClock::now()) >= m_state_timeout_s) {
        return fail(NavigationResult::STATE_UNAVAILABLE, "Fresh uav/state is unavailable");
    }
    const auto& state = latest_state->state;
    if (state.failsafe_state == VehicleState::FAILSAFE_ACTIVE) {
        return fail(NavigationResult::FAILSAFE_ACTIVE, "Vehicle failsafe is active");
    }
    if (state.control_state == VehicleState::CONTROL_OVERRIDE) {
        return fail(NavigationResult::CONTROL_UNAVAILABLE, "Vehicle control is overridden");
    }

    const bool in_air = state.ground_state == VehicleState::IN_AIR;
    const bool on_ground = state.ground_state == VehicleState::ON_GROUND;
    const bool known_arming = state.arming_state == VehicleState::DISARMED || state.arming_state == VehicleState::ARMED;
    if ((!in_air && !on_ground) || !known_arming || state.failsafe_state != VehicleState::FAILSAFE_INACTIVE) {
        return fail(NavigationResult::STATE_UNAVAILABLE, "Vehicle ground, arming or failsafe state is unknown");
    }
    if (in_air && (state.arming_state != VehicleState::ARMED || state.control_state != VehicleState::PX4_CONTROL)) {
        return fail(NavigationResult::CONTROL_UNAVAILABLE, "Vehicle is in air without navigation control");
    }
    if (m_operation == Operation::TAKEOFF && in_air) {
        return fail(TakeoffResult::VEHICLE_NOT_LANDED, "Vehicle is already in air");
    }
    if (m_operation == Operation::NAVIGATE && on_ground) {
        return fail(NavigationResult::CONTROL_UNAVAILABLE, "Vehicle is still on the ground");
    }

    setOutput("error_code_id", NavigationResult::NONE);
    setOutput("error_msg", std::string{});
    return BT::NodeStatus::SUCCESS;
}

BT::NodeStatus VehicleStateCondition::fail(uint16_t error_code, const char* message) {
    setOutput("error_code_id", error_code);
    setOutput("error_msg", std::string(message));
    return BT::NodeStatus::FAILURE;
}

} // namespace nav3d_behavior_tree

BT_REGISTER_NODES(factory) {
    using Condition = nav3d_behavior_tree::VehicleStateCondition;
    factory.registerNodeType<Condition>("IsReadyToNavigate", Condition::Operation::NAVIGATE);
    factory.registerNodeType<Condition>("CanTakeOff", Condition::Operation::TAKEOFF);
}
