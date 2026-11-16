#pragma once

#include "behaviortree_cpp/condition_node.h"
#include "rclcpp/rclcpp.hpp"

#include <memory>
#include <set>
#include <string>
#include <vector>

namespace nav3d_behavior_tree {

class AreErrorCodesPresent : public BT::ConditionNode {
  public:
    AreErrorCodesPresent(const std::string& condition_name, const BT::NodeConfiguration& conf)
        : BT::ConditionNode(condition_name, conf) {
        std::vector<int> error_codes_to_check_vector;
        getInput("error_codes_to_check", error_codes_to_check_vector);

        m_error_codes_to_check =
            std::set<uint16_t>(error_codes_to_check_vector.begin(), error_codes_to_check_vector.end());
    }

    AreErrorCodesPresent() = delete;

    BT::NodeStatus tick() override {
        getInput<uint16_t>("error_code", m_error_code);

        if (m_error_codes_to_check.find(m_error_code) != m_error_codes_to_check.end()) {
            return BT::NodeStatus::SUCCESS;
        }

        return BT::NodeStatus::FAILURE;
    }

    static BT::PortsList providedPorts() {
        return {BT::InputPort<uint16_t>("error_code", "The active error codes"),
                BT::InputPort<std::vector<int>>("error_codes_to_check", "Error codes to check")};
    }

  protected:
    uint16_t m_error_code;
    std::set<uint16_t> m_error_codes_to_check;
};

} // namespace nav3d_behavior_tree