#pragma once

#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"

#include <memory>
#include <string>
#include <thread>

template <class ActionT> class TestActionServer : public rclcpp::Node {
  public:
    explicit TestActionServer(std::string action_name, const rclcpp::NodeOptions& options = rclcpp::NodeOptions())
        : Node("test_action_server", options) {
        using namespace std::placeholders;

        this->m_action_server = rclcpp_action::create_server<ActionT>(
            this->get_node_base_interface(), this->get_node_clock_interface(), this->get_node_logging_interface(),
            this->get_node_waitables_interface(), action_name, std::bind(&TestActionServer::handle_goal, this, _1, _2),
            std::bind(&TestActionServer::handle_cancel, this, _1),
            std::bind(&TestActionServer::handle_accepted, this, _1));
    }

    std::shared_ptr<const typename ActionT::Goal> getCurrentGoal() const { return m_current_goal; }

    void setReturnSuccess(bool return_success) { m_return_success = return_success; }

    bool getReturnSuccess(void) { return m_return_success; }

    bool isGoalCancelled() { return m_goal_cancelled; }

  protected:
    virtual rclcpp_action::GoalResponse handle_goal(const rclcpp_action::GoalUUID&,
                                                    std::shared_ptr<const typename ActionT::Goal> goal) {
        m_current_goal = goal;
        return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
    }

    virtual rclcpp_action::CancelResponse
    handle_cancel(const typename std::shared_ptr<rclcpp_action::ServerGoalHandle<ActionT>>) {
        m_goal_cancelled = true;
        return rclcpp_action::CancelResponse::ACCEPT;
    }

    virtual void execute(const typename std::shared_ptr<rclcpp_action::ServerGoalHandle<ActionT>> goal_handle) = 0;

    void handle_accepted(const std::shared_ptr<rclcpp_action::ServerGoalHandle<ActionT>> goal_handle) {
        using namespace std::placeholders;
        std::thread{std::bind(&TestActionServer::execute, this, _1), goal_handle}.detach();
    }

  private:
    typename rclcpp_action::Server<ActionT>::SharedPtr m_action_server;
    std::shared_ptr<const typename ActionT::Goal> m_current_goal;
    bool m_return_success = true;
    bool m_goal_cancelled = false;
};