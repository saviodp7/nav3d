#pragma once

#include "behaviortree_cpp/action_node.h"
#include "nav3d_behavior_tree/bt_utils.hpp"
#include "nav3d_util/node_utils.hpp"
#include "rclcpp_action/rclcpp_action.hpp"

#include <chrono>
#include <memory>
#include <string>

namespace nav3d_behavior_tree {

using namespace std::chrono_literals; // NOLINT

template <class ActionT> class BtCancelActionNode : public BT::ActionNodeBase {
  public:
    BtCancelActionNode(const std::string& xml_tag_name, const std::string& action_name,
                       const BT::NodeConfiguration& conf)
        : BT::ActionNodeBase(xml_tag_name, conf), m_action_name(action_name) {
        m_node = config().blackboard->template get<rclcpp::Node::SharedPtr>("node");
        m_callback_group = m_node->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive, false);
        m_callback_group_executor.add_callback_group(m_callback_group, m_node->get_node_base_interface());

        getInputOrBlackboard("server_timeout", m_server_timeout);
        m_wait_for_service_timeout =
            config().blackboard->template get<std::chrono::milliseconds>("wait_for_service_timeout");

        std::string remapped_action_name;
        if (getInput("server_name", remapped_action_name)) {
            m_action_name = remapped_action_name;
        }
        createActionClient(m_action_name);

        RCLCPP_DEBUG(m_node->get_logger(), "\"%s\" BtCancelActionNode initialized", xml_tag_name.c_str());
    }

    BtCancelActionNode() = delete;

    virtual ~BtCancelActionNode() = default;

    void createActionClient(const std::string& action_name) {
        m_action_client = rclcpp_action::create_client<ActionT>(m_node, action_name, m_callback_group);

        RCLCPP_DEBUG(m_node->get_logger(), "Waiting for \"%s\" action server", action_name.c_str());
        if (!m_action_client->wait_for_action_server(m_wait_for_service_timeout)) {
            RCLCPP_ERROR(m_node->get_logger(), "\"%s\" action server not available after waiting for %.2fs",
                         action_name.c_str(), m_wait_for_service_timeout.count() / 1000.0);
            throw std::runtime_error(std::string("Action server ") + action_name + std::string(" not available"));
        }
    }

    static BT::PortsList providedBasicPorts(BT::PortsList addition) {
        BT::PortsList basic = {BT::InputPort<std::string>("server_name", "Action server name"),
                               BT::InputPort<std::chrono::milliseconds>("server_timeout")};
        basic.insert(addition.begin(), addition.end());
        return basic;
    }

    void halt() override {}

    static BT::PortsList providedPorts() { return providedBasicPorts({}); }

    BT::NodeStatus tick() override {
        setStatus(BT::NodeStatus::RUNNING);

        rclcpp::Time goal_expiry_time = m_node->now() - std::chrono::milliseconds(10);
        auto future_cancel = m_action_client->async_cancel_goals_before(goal_expiry_time);

        if (m_callback_group_executor.spin_until_future_complete(future_cancel, m_server_timeout) !=
            rclcpp::FutureReturnCode::SUCCESS) {
            RCLCPP_ERROR(m_node->get_logger(), "Failed to cancel the action server for %s", m_action_name.c_str());
            return BT::NodeStatus::FAILURE;
        }

        return BT::NodeStatus::SUCCESS;
    }

  protected:
    std::string m_action_name;
    std::shared_ptr<rclcpp_action::Client<ActionT>> m_action_client;

    rclcpp::Node::SharedPtr m_node;
    rclcpp::CallbackGroup::SharedPtr m_callback_group;
    rclcpp::executors::SingleThreadedExecutor m_callback_group_executor;

    std::chrono::milliseconds m_server_timeout;
    std::chrono::milliseconds m_wait_for_service_timeout;
};

} // namespace nav3d_behavior_tree