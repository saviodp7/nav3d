#pragma once

#include "behaviortree_cpp/action_node.h"
#include "behaviortree_cpp/json_export.h"
#include "nav3d_behavior_tree/bt_utils.hpp"
#include "nav3d_behavior_tree/json_utils.hpp"
#include "nav3d_util/node_utils.hpp"
#include "rclcpp_action/rclcpp_action.hpp"

#include <chrono>
#include <memory>
#include <string>

namespace nav3d_behavior_tree {

using namespace std::chrono_literals; // NOLINT

template <class ActionT> class BtActionNode : public BT::ActionNodeBase {
  public:
    BtActionNode(const std::string& xml_tag_name, const std::string& action_name, const BT::NodeConfiguration& conf)
        : BT::ActionNodeBase(xml_tag_name, conf), m_action_name(action_name), m_should_send_goal(true) {
        m_node = config().blackboard->template get<rclcpp::Node::SharedPtr>("node");
        m_callback_group = m_node->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive, false);
        m_callback_group_executor.add_callback_group(m_callback_group, m_node->get_node_base_interface());

        auto bt_loop_duration = config().blackboard->template get<std::chrono::milliseconds>("bt_loop_duration");
        getInputOrBlackboard("server_timeout", m_server_timeout);
        m_wait_for_service_timeout =
            config().blackboard->template get<std::chrono::milliseconds>("wait_for_service_timeout");

        m_max_timeout = std::chrono::duration_cast<std::chrono::milliseconds>(bt_loop_duration * 0.5);

        m_goal = typename ActionT::Goal();
        m_result = typename rclcpp_action::ClientGoalHandle<ActionT>::WrappedResult();

        std::string remapped_action_name;
        if (getInput("server_name", remapped_action_name)) {
            m_action_name = remapped_action_name;
        }
        createActionClient(m_action_name);

        RCLCPP_DEBUG(m_node->get_logger(), "\"%s\" BtActionNode initialized", xml_tag_name.c_str());
    }

    BtActionNode() = delete;

    virtual ~BtActionNode() = default;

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

    static BT::PortsList providedPorts() { return providedBasicPorts({}); }

    virtual void on_tick() {}
    virtual void on_wait_for_result(std::shared_ptr<const typename ActionT::Feedback> /*feedback*/) {}
    virtual BT::NodeStatus on_success() { return BT::NodeStatus::SUCCESS; }
    virtual BT::NodeStatus on_aborted() { return BT::NodeStatus::FAILURE; }
    virtual BT::NodeStatus on_cancelled() { return BT::NodeStatus::SUCCESS; }
    virtual void on_timeout() { return; }

    BT::NodeStatus tick() override {
        if (!BT::isStatusActive(status())) {
            m_should_send_goal = true;

            m_goal = typename ActionT::Goal();
            m_result = typename rclcpp_action::ClientGoalHandle<ActionT>::WrappedResult();

            on_tick();

            setStatus(BT::NodeStatus::RUNNING);

            if (!m_should_send_goal) {
                return BT::NodeStatus::FAILURE;
            }
            send_new_goal();
        }

        try {
            if (m_future_goal_handle) {
                auto elapsed = (m_node->now() - m_time_goal_sent).template to_chrono<std::chrono::milliseconds>();
                if (!is_future_goal_handle_complete(elapsed)) {
                    if (elapsed < m_server_timeout) {
                        return BT::NodeStatus::RUNNING;
                    }
                    RCLCPP_WARN(m_node->get_logger(),
                                "Timed out while waiting for action server to acknowledge goal request for %s",
                                m_action_name.c_str());
                    m_future_goal_handle.reset();
                    on_timeout();
                    return BT::NodeStatus::FAILURE;
                }
            }

            if (rclcpp::ok() && !m_goal_result_available) {
                on_wait_for_result(m_feedback);

                m_feedback.reset();

                auto goal_status = m_goal_handle->get_status();
                if (m_goal_updated && (goal_status == action_msgs::msg::GoalStatus::STATUS_EXECUTING ||
                                       goal_status == action_msgs::msg::GoalStatus::STATUS_ACCEPTED)) {
                    m_goal_updated = false;
                    send_new_goal();
                    auto elapsed = (m_node->now() - m_time_goal_sent).template to_chrono<std::chrono::milliseconds>();
                    if (!is_future_goal_handle_complete(elapsed)) {
                        if (elapsed < m_server_timeout) {
                            return BT::NodeStatus::RUNNING;
                        }
                        RCLCPP_WARN(m_node->get_logger(),
                                    "Timed out while waiting for action server to acknowledge goal request for %s",
                                    m_action_name.c_str());
                        m_future_goal_handle.reset();
                        on_timeout();
                        return BT::NodeStatus::FAILURE;
                    }
                }

                m_callback_group_executor.spin_some();

                if (!m_goal_result_available) {
                    return BT::NodeStatus::RUNNING;
                }
            }
        } catch (const std::runtime_error& e) {
            if (e.what() == std::string("send_goal failed") ||
                e.what() == std::string("Goal was rejected by the action server")) {
                return BT::NodeStatus::FAILURE;
            } else {
                throw e;
            }
        }

        BT::NodeStatus status_out;
        switch (m_result.code) {
        case rclcpp_action::ResultCode::SUCCEEDED:
            status_out = on_success();
            break;
        case rclcpp_action::ResultCode::ABORTED:
            status_out = on_aborted();
            break;
        case rclcpp_action::ResultCode::CANCELED:
            status_out = on_cancelled();
            break;
        default:
            throw std::logic_error("BtActionNode::Tick: invalid status value");
        }

        m_goal_handle.reset();
        return status_out;
    }

    void halt() override {
        if (should_cancel_goal()) {
            auto future_result = m_action_client->async_get_result(m_goal_handle);
            auto future_cancel = m_action_client->async_cancel_goal(m_goal_handle);

            if (m_callback_group_executor.spin_until_future_complete(future_cancel, m_server_timeout) !=
                rclcpp::FutureReturnCode::SUCCESS) {
                RCLCPP_ERROR(m_node->get_logger(), "Failed to cancel action server for %s", m_action_name.c_str());
            }

            if (m_callback_group_executor.spin_until_future_complete(future_result, m_server_timeout) !=
                rclcpp::FutureReturnCode::SUCCESS) {
                RCLCPP_ERROR(m_node->get_logger(), "Failed to get result for %s in node halt!", m_action_name.c_str());
            }

            on_cancelled();
        }

        resetStatus();
    }

  protected:
    bool should_cancel_goal() {
        if (status() != BT::NodeStatus::RUNNING) {
            return false;
        }

        if (!m_goal_handle) {
            return false;
        }

        m_callback_group_executor.spin_some();
        auto status = m_goal_handle->get_status();

        return status == action_msgs::msg::GoalStatus::STATUS_ACCEPTED ||
               status == action_msgs::msg::GoalStatus::STATUS_EXECUTING;
    }

    void send_new_goal() {
        m_goal_result_available = false;

        auto send_goal_options = typename rclcpp_action::Client<ActionT>::SendGoalOptions();

        send_goal_options.result_callback =
            [this](const typename rclcpp_action::ClientGoalHandle<ActionT>::WrappedResult& result) {
                if (m_future_goal_handle) {
                    RCLCPP_DEBUG(m_node->get_logger(),
                                 "Goal result for %s available, but it hasn't received the goal response yet. "
                                 "It's probably a goal result for the last goal request",
                                 m_action_name.c_str());
                    return;
                }

                if (this->m_goal_handle->get_goal_id() == result.goal_id) {
                    m_goal_result_available = true;
                    m_result = result;
                    emitWakeUpSignal();
                }
            };

        send_goal_options.feedback_callback = [this](typename rclcpp_action::ClientGoalHandle<ActionT>::SharedPtr,
                                                     const std::shared_ptr<const typename ActionT::Feedback> feedback) {
            m_feedback = feedback;
            emitWakeUpSignal();
        };

        m_future_goal_handle =
            std::make_shared<std::shared_future<typename rclcpp_action::ClientGoalHandle<ActionT>::SharedPtr>>(
                m_action_client->async_send_goal(m_goal, send_goal_options));

        m_time_goal_sent = m_node->now();
    }

    bool is_future_goal_handle_complete(std::chrono::milliseconds& elapsed) {
        auto remaining = m_server_timeout - elapsed;

        if (remaining <= std::chrono::milliseconds(0)) {
            m_future_goal_handle.reset();
            return false;
        }

        auto timeout = remaining > m_max_timeout ? m_max_timeout : remaining;
        auto result = m_callback_group_executor.spin_until_future_complete(*m_future_goal_handle, timeout);
        elapsed += timeout;

        if (result == rclcpp::FutureReturnCode::INTERRUPTED) {
            m_future_goal_handle.reset();
            throw std::runtime_error("send_goal failed");
        }

        if (result == rclcpp::FutureReturnCode::SUCCESS) {
            m_goal_handle = m_future_goal_handle->get();
            m_future_goal_handle.reset();
            if (!m_goal_handle) {
                throw std::runtime_error("Goal was rejected by the action server");
            }
            return true;
        }

        return false;
    }

    void increment_recovery_count() {
        int recovery_count = 0;
        [[maybe_unused]] auto res = config().blackboard->get("number_recoveries", recovery_count);
        recovery_count += 1;
        config().blackboard->set("number_recoveries", recovery_count);
    }

    std::string m_action_name;
    std::shared_ptr<rclcpp_action::Client<ActionT>> m_action_client;

    typename ActionT::Goal m_goal;
    bool m_goal_updated{false};
    bool m_goal_result_available{false};
    typename rclcpp_action::ClientGoalHandle<ActionT>::SharedPtr m_goal_handle;
    typename rclcpp_action::ClientGoalHandle<ActionT>::WrappedResult m_result;

    std::shared_ptr<const typename ActionT::Feedback> m_feedback;

    rclcpp::Node::SharedPtr m_node;
    rclcpp::CallbackGroup::SharedPtr m_callback_group;
    rclcpp::executors::SingleThreadedExecutor m_callback_group_executor;

    std::chrono::milliseconds m_server_timeout;
    std::chrono::milliseconds m_max_timeout;
    std::chrono::milliseconds m_wait_for_service_timeout;

    std::shared_ptr<std::shared_future<typename rclcpp_action::ClientGoalHandle<ActionT>::SharedPtr>>
        m_future_goal_handle;

    rclcpp::Time m_time_goal_sent;

    bool m_should_send_goal;
};

} // namespace nav3d_behavior_tree