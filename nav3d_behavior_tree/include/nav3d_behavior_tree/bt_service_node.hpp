#pragma once

#include "behaviortree_cpp/action_node.h"
#include "behaviortree_cpp/json_export.h"
#include "nav3d_behavior_tree/bt_utils.hpp"
#include "nav3d_behavior_tree/json_utils.hpp"
#include "nav3d_util/node_utils.hpp"
#include "nav3d_util/service_client.hpp"
#include "rclcpp/rclcpp.hpp"

#include <chrono>
#include <memory>
#include <string>

namespace nav3d_behavior_tree {

using namespace std::chrono_literals; // NOLINT

template <class ServiceT> class BtServiceNode : public BT::ActionNodeBase {
  public:
    BtServiceNode(const std::string& service_node_name, const BT::NodeConfiguration& conf,
                  const std::string& service_name = "")
        : BT::ActionNodeBase(service_node_name, conf), m_service_name(service_name),
          m_service_node_name(service_node_name) {
        initialize();

        m_request = std::make_shared<typename ServiceT::Request>();

        RCLCPP_DEBUG(m_node->get_logger(), "Waiting for \"%s\" service", m_service_name.c_str());

        if (!m_service_client->wait_for_service(m_wait_for_service_timeout)) {
            RCLCPP_ERROR(m_node->get_logger(), "\"%s\" service server not available after waiting for %.2fs",
                         m_service_name.c_str(), m_wait_for_service_timeout.count() / 1000.0);
            throw std::runtime_error(std::string("Service server ") + m_service_name + std::string(" not available"));
        }

        RCLCPP_DEBUG(m_node->get_logger(), "\"%s\" BtServiceNode initialized", m_service_node_name.c_str());
    }

    BtServiceNode() = delete;

    virtual ~BtServiceNode() = default;

    void initialize() {
        auto bt_loop_duration = config().blackboard->template get<std::chrono::milliseconds>("bt_loop_duration");
        getInputOrBlackboard("server_timeout", m_server_timeout);
        m_wait_for_service_timeout =
            config().blackboard->template get<std::chrono::milliseconds>("wait_for_service_timeout");

        m_max_timeout = std::chrono::duration_cast<std::chrono::milliseconds>(bt_loop_duration * 0.5);

        createROSInterfaces();
    }

    void createROSInterfaces() {
        std::string service_new;
        getInput("service_name", service_new);
        if (service_new != m_service_name || !m_service_client) {
            m_service_name = service_new;
            m_node = config().blackboard->template get<rclcpp::Node::SharedPtr>("node");
            m_service_client = std::make_shared<nav3d_util::ServiceClient<ServiceT>>(m_service_name, m_node, true);
        }
    }

    static BT::PortsList providedBasicPorts(BT::PortsList addition) {
        BT::PortsList basic = {BT::InputPort<std::string>("service_name", "please_set_service_name_in_BT_Node"),
                               BT::InputPort<std::chrono::milliseconds>("server_timeout")};
        basic.insert(addition.begin(), addition.end());
        return basic;
    }

    static BT::PortsList providedPorts() { return providedBasicPorts({}); }

    BT::NodeStatus tick() override {
        if (!BT::isStatusActive(status())) {
            initialize();
        }

        if (!m_request_sent) {
            m_should_send_request = true;

            m_request = std::make_shared<typename ServiceT::Request>();

            on_tick();

            if (!m_should_send_request) {
                return BT::NodeStatus::FAILURE;
            }

            m_future_result = m_service_client->async_call(m_request);
            m_sent_time = m_node->now();
            m_request_sent = true;
        }

        return check_future();
    }

    void halt() override {
        m_request_sent = false;
        resetStatus();
    }

    virtual void on_tick() {}

    virtual BT::NodeStatus on_completion(std::shared_ptr<typename ServiceT::Response> /*response*/) {
        return BT::NodeStatus::SUCCESS;
    }

    virtual BT::NodeStatus check_future() {
        auto elapsed = (m_node->now() - m_sent_time).template to_chrono<std::chrono::milliseconds>();
        auto remaining = m_server_timeout - elapsed;

        if (remaining > std::chrono::milliseconds(0)) {
            auto timeout = remaining > m_max_timeout ? m_max_timeout : remaining;

            auto rc = m_service_client->spin_until_complete(m_future_result, timeout);
            if (rc == rclcpp::FutureReturnCode::SUCCESS) {
                m_request_sent = false;
                return on_completion(m_future_result.get());
            }

            if (rc == rclcpp::FutureReturnCode::TIMEOUT) {
                on_wait_for_result();
                elapsed = (m_node->now() - m_sent_time).template to_chrono<std::chrono::milliseconds>();
                if (elapsed < m_server_timeout) {
                    return BT::NodeStatus::RUNNING;
                }
            }
        }

        RCLCPP_WARN(m_node->get_logger(), "Node timed out while executing service call to %s.", m_service_name.c_str());
        m_request_sent = false;
        return BT::NodeStatus::FAILURE;
    }

    virtual void on_wait_for_result() {}

  protected:
    void increment_recovery_count() {
        int recovery_count = 0;
        [[maybe_unused]] auto res = config().blackboard->get("number_recoveries", recovery_count);
        recovery_count += 1;
        config().blackboard->set("number_recoveries", recovery_count);
    }

    std::string m_service_name;
    std::string m_service_node_name;

    typename nav3d_util::ServiceClient<ServiceT>::SharedPtr m_service_client;
    std::shared_ptr<typename ServiceT::Request> m_request;

    rclcpp::Node::SharedPtr m_node;

    std::chrono::milliseconds m_server_timeout;
    std::chrono::milliseconds m_max_timeout;
    std::chrono::milliseconds m_wait_for_service_timeout;

    std::shared_future<typename ServiceT::Response::SharedPtr> m_future_result;
    bool m_request_sent{false};
    rclcpp::Time m_sent_time;

    bool m_should_send_request;
};

} // namespace nav3d_behavior_tree