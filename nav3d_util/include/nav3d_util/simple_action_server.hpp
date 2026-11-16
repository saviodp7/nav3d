#pragma once

#include "nav3d_util/node_thread.hpp"
#include "nav3d_util/node_utils.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"

#include <chrono>
#include <future>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <type_traits>
#include <utility>

namespace nav3d_util {

template <typename ActionT> class SimpleActionServer {
  public:
    using ExecuteCallback = std::function<void()>;
    using CompletionCallback = std::function<void()>;

    template <typename NodeT>
    explicit SimpleActionServer(NodeT node, const std::string& action_name, ExecuteCallback execute_callback,
                                CompletionCallback completion_callback = nullptr,
                                std::chrono::milliseconds server_timeout = std::chrono::milliseconds(500),
                                bool spin_thread = false,
                                const rcl_action_server_options_t& options = rcl_action_server_get_default_options(),
                                const bool realtime = false)
        : SimpleActionServer(node->get_node_base_interface(), node->get_node_clock_interface(),
                             node->get_node_logging_interface(), node->get_node_waitables_interface(), action_name,
                             std::move(execute_callback), std::move(completion_callback), server_timeout, spin_thread,
                             options, realtime) {}

    explicit SimpleActionServer(rclcpp::node_interfaces::NodeBaseInterface::SharedPtr node_base_interface,
                                rclcpp::node_interfaces::NodeClockInterface::SharedPtr node_clock_interface,
                                rclcpp::node_interfaces::NodeLoggingInterface::SharedPtr node_logging_interface,
                                rclcpp::node_interfaces::NodeWaitablesInterface::SharedPtr node_waitables_interface,
                                const std::string& action_name, ExecuteCallback execute_callback,
                                CompletionCallback completion_callback = nullptr,
                                std::chrono::milliseconds server_timeout = std::chrono::milliseconds(500),
                                bool spin_thread = false,
                                const rcl_action_server_options_t& options = rcl_action_server_get_default_options(),
                                const bool realtime = false)
        : m_node_base_interface(std::move(node_base_interface)),
          m_node_clock_interface(std::move(node_clock_interface)),
          m_node_logging_interface(std::move(node_logging_interface)),
          m_node_waitables_interface(std::move(node_waitables_interface)), m_action_name(action_name),
          m_execute_callback(std::move(execute_callback)), m_completion_callback(std::move(completion_callback)),
          m_server_timeout(server_timeout), m_spin_thread(spin_thread), m_use_realtime_prioritization(realtime) {
        using namespace std::placeholders;

        if (m_spin_thread) {
            m_callback_group =
                m_node_base_interface->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive, false);
        }

        m_action_server = rclcpp_action::create_server<ActionT>(
            m_node_base_interface, m_node_clock_interface, m_node_logging_interface, m_node_waitables_interface,
            m_action_name, std::bind(&SimpleActionServer::handle_goal, this, _1, _2),
            std::bind(&SimpleActionServer::handle_cancel, this, _1),
            std::bind(&SimpleActionServer::handle_accepted, this, _1), options, m_callback_group);

        if (m_spin_thread) {
            m_executor = std::make_shared<rclcpp::executors::SingleThreadedExecutor>();
            m_executor->add_callback_group(m_callback_group, m_node_base_interface);
            m_executor_thread = std::make_unique<nav3d_util::NodeThread>(m_executor);
        }
    }

    rclcpp_action::GoalResponse handle_goal(const rclcpp_action::GoalUUID&,
                                            std::shared_ptr<const typename ActionT::Goal>) {
        std::lock_guard<std::recursive_mutex> lock(m_update_mutex);

        if (!m_server_active) {
            RCLCPP_INFO(m_node_logging_interface->get_logger(), "Action server is inactive. Rejecting the goal.");
            return rclcpp_action::GoalResponse::REJECT;
        }

        debug_msg("Received request for goal acceptance");
        return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
    }

    rclcpp_action::CancelResponse
    handle_cancel(const std::shared_ptr<rclcpp_action::ServerGoalHandle<ActionT>> handle) {
        std::lock_guard<std::recursive_mutex> lock(m_update_mutex);

        if (!handle->is_active()) {
            warn_msg("Received request for goal cancellation, but the handle is inactive, rejecting.");
            return rclcpp_action::CancelResponse::REJECT;
        }

        debug_msg("Received request for goal cancellation");
        return rclcpp_action::CancelResponse::ACCEPT;
    }

    void activate() {
        std::lock_guard<std::recursive_mutex> lock(m_update_mutex);
        m_server_active = true;
        m_stop_execution = false;
    }

    void deactivate() {
        debug_msg("Deactivating...");

        {
            std::lock_guard<std::recursive_mutex> lock(m_update_mutex);
            m_server_active = false;
            m_stop_execution = true;
        }

        if (!m_execution_future.valid()) {
            return;
        }

        if (is_running()) {
            warn_msg("Deactivating while a goal is still executing.");
        }

        using namespace std::chrono;
        auto start_time = steady_clock::now();
        while (m_execution_future.wait_for(milliseconds(100)) != std::future_status::ready) {
            info_msg("Waiting for async process to finish.");
            if (steady_clock::now() - start_time >= m_server_timeout) {
                terminate_all();
                if (m_completion_callback) {
                    m_completion_callback();
                }
                error_msg("Action callback is still running and missed deadline to stop");
            }
        }

        debug_msg("Deactivation completed.");
    }

    bool is_running() {
        return m_execution_future.valid() &&
               m_execution_future.wait_for(std::chrono::milliseconds(0)) == std::future_status::timeout;
    }

    bool is_server_active() {
        std::lock_guard<std::recursive_mutex> lock(m_update_mutex);
        return m_server_active;
    }

    bool is_preempt_requested() const {
        std::lock_guard<std::recursive_mutex> lock(m_update_mutex);
        return m_preempt_requested;
    }

    bool is_cancel_requested() const {
        std::lock_guard<std::recursive_mutex> lock(m_update_mutex);

        if (!m_current_handle) {
            error_msg("Checking for cancel but current goal is not available");
            return false;
        }

        if (m_pending_handle) {
            return m_pending_handle->is_canceling();
        }

        return m_current_handle->is_canceling();
    }

    const std::shared_ptr<const typename ActionT::Goal> get_current_goal() const {
        std::lock_guard<std::recursive_mutex> lock(m_update_mutex);

        if (!is_active(m_current_handle)) {
            error_msg("A goal is not available or has reached a final state");
            return {};
        }

        return m_current_handle->get_goal();
    }

    rclcpp_action::GoalUUID get_current_goal_id() const {
        std::lock_guard<std::recursive_mutex> lock(m_update_mutex);

        if (!is_active(m_current_handle)) {
            error_msg("A goal is not available or has reached a final state");
            return {};
        }

        return m_current_handle->get_goal_id();
    }

    const std::shared_ptr<const typename ActionT::Goal> get_pending_goal() const {
        std::lock_guard<std::recursive_mutex> lock(m_update_mutex);

        if (!m_pending_handle || !m_pending_handle->is_active()) {
            error_msg("Attempting to get pending goal when not available");
            return {};
        }

        return m_pending_handle->get_goal();
    }

    const std::shared_ptr<const typename ActionT::Goal> accept_pending_goal() {
        std::lock_guard<std::recursive_mutex> lock(m_update_mutex);

        if (!m_pending_handle || !m_pending_handle->is_active()) {
            error_msg("Attempting to get pending goal when not available");
            return {};
        }

        if (is_active(m_current_handle) && m_current_handle != m_pending_handle) {
            debug_msg("Aborting the previous goal");
            m_current_handle->abort(empty_result());
        }

        m_current_handle = m_pending_handle;
        m_pending_handle.reset();
        m_preempt_requested = false;

        debug_msg("Preempted goal");
        return m_current_handle->get_goal();
    }

    void terminate_pending_goal() {
        std::lock_guard<std::recursive_mutex> lock(m_update_mutex);

        if (!m_pending_handle || !m_pending_handle->is_active()) {
            error_msg("Attempting to terminate pending goal when not available");
            return;
        }

        terminate(m_pending_handle);
        m_preempt_requested = false;
        debug_msg("Pending goal terminated");
    }

    void
    terminate_all(std::shared_ptr<typename ActionT::Result> result = std::make_shared<typename ActionT::Result>()) {
        std::lock_guard<std::recursive_mutex> lock(m_update_mutex);
        terminate(m_current_handle, result);
        terminate(m_pending_handle, result);
        m_preempt_requested = false;
    }

    void
    terminate_current(std::shared_ptr<typename ActionT::Result> result = std::make_shared<typename ActionT::Result>()) {
        std::lock_guard<std::recursive_mutex> lock(m_update_mutex);
        terminate(m_current_handle, result);
    }

    void
    succeeded_current(std::shared_ptr<typename ActionT::Result> result = std::make_shared<typename ActionT::Result>()) {
        std::lock_guard<std::recursive_mutex> lock(m_update_mutex);

        if (is_active(m_current_handle)) {
            debug_msg("Setting succeed on current goal.");
            m_current_handle->succeed(std::move(result));
            m_current_handle.reset();
        }
    }

    void publish_feedback(std::shared_ptr<typename ActionT::Feedback> feedback) {
        if (!is_active(m_current_handle)) {
            error_msg("Trying to publish feedback when the current goal handle is not active");
            return;
        }

        m_current_handle->publish_feedback(std::move(feedback));
    }

  protected:
    rclcpp::node_interfaces::NodeBaseInterface::SharedPtr m_node_base_interface;
    rclcpp::node_interfaces::NodeClockInterface::SharedPtr m_node_clock_interface;
    rclcpp::node_interfaces::NodeLoggingInterface::SharedPtr m_node_logging_interface;
    rclcpp::node_interfaces::NodeWaitablesInterface::SharedPtr m_node_waitables_interface;
    std::string m_action_name;

    ExecuteCallback m_execute_callback;
    CompletionCallback m_completion_callback;

    std::future<void> m_execution_future;
    bool m_stop_execution{false};
    bool m_use_realtime_prioritization{false};

    mutable std::recursive_mutex m_update_mutex;
    bool m_server_active{false};
    bool m_preempt_requested{false};
    std::chrono::milliseconds m_server_timeout;

    std::shared_ptr<rclcpp_action::ServerGoalHandle<ActionT>> m_current_handle;
    std::shared_ptr<rclcpp_action::ServerGoalHandle<ActionT>> m_pending_handle;

    typename rclcpp_action::Server<ActionT>::SharedPtr m_action_server;
    bool m_spin_thread{false};

    rclcpp::CallbackGroup::SharedPtr m_callback_group{nullptr};
    rclcpp::executors::SingleThreadedExecutor::SharedPtr m_executor;
    std::unique_ptr<nav3d_util::NodeThread> m_executor_thread;

    std::shared_ptr<typename ActionT::Result> empty_result() const {
        return std::make_shared<typename ActionT::Result>();
    }

    bool is_active(const std::shared_ptr<rclcpp_action::ServerGoalHandle<ActionT>>& handle) const {
        return handle && handle->is_active();
    }

    template <typename T, typename = void> struct has_error_msg : std::false_type {};
    template <typename T> struct has_error_msg<T, std::void_t<decltype(T::error_msg)>> : std::true_type {};

    template <typename T, typename = void> struct has_error_code : std::false_type {};
    template <typename T> struct has_error_code<T, std::void_t<decltype(T::error_code)>> : std::true_type {};

    void log_error_details_if_available(const std::shared_ptr<typename ActionT::Result>& result) {
        if constexpr (has_error_code<typename ActionT::Result>::value &&
                      has_error_msg<typename ActionT::Result>::value) {
            warn_msg("Aborting handle. error_code:" + std::to_string(result->error_code) + ", error_msg:'" +
                     result->error_msg + "'.");
        } else if constexpr (has_error_code<typename ActionT::Result>::value) {
            warn_msg("Aborting handle. error_code:" + std::to_string(result->error_code) + ".");
        } else {
            warn_msg("Aborting handle.");
        }
    }

    void terminate(std::shared_ptr<rclcpp_action::ServerGoalHandle<ActionT>>& handle,
                   std::shared_ptr<typename ActionT::Result> result = std::make_shared<typename ActionT::Result>()) {
        if (!is_active(handle)) {
            return;
        }

        if (handle->is_canceling()) {
            info_msg("Client requested to cancel the goal. Cancelling.");
            handle->canceled(std::move(result));
        } else {
            log_error_details_if_available(result);
            handle->abort(std::move(result));
        }
        handle.reset();
    }

    void setSoftRealTimePriority() {
        if (m_use_realtime_prioritization) {
            nav3d_util::setSoftRealTimePriority();
            debug_msg("Soft realtime prioritization successfully set!");
        }
    }

    void handle_accepted(const std::shared_ptr<rclcpp_action::ServerGoalHandle<ActionT>> handle) {
        std::lock_guard<std::recursive_mutex> lock(m_update_mutex);
        debug_msg("Receiving a new goal");

        if (is_active(m_current_handle) || is_running()) {
            debug_msg("An older goal is active, moving the new goal to a pending slot.");

            if (is_active(m_pending_handle)) {
                debug_msg("The pending slot is occupied. The previous pending goal will be aborted and replaced.");
                terminate(m_pending_handle);
            }
            m_pending_handle = handle;
            m_preempt_requested = true;
            return;
        }

        if (is_active(m_pending_handle)) {
            error_msg("Forgot to handle a preemption. Terminating the pending goal.");
            terminate(m_pending_handle);
            m_preempt_requested = false;
        }

        m_current_handle = handle;

        debug_msg("Executing goal asynchronously.");
        m_execution_future = std::async(std::launch::async, [this]() {
            setSoftRealTimePriority();
            work();
        });
    }

    void work() {
        while (rclcpp::ok() && !m_stop_execution && is_active(m_current_handle)) {
            debug_msg("Executing the goal...");
            try {
                m_execute_callback();
            } catch (const std::exception& ex) {
                RCLCPP_ERROR(m_node_logging_interface->get_logger(),
                             "Action server failed while executing action callback: \"%s\"", ex.what());
                terminate_all();
                if (m_completion_callback) {
                    m_completion_callback();
                }
                return;
            }

            debug_msg("Blocking processing of new goal handles.");
            std::lock_guard<std::recursive_mutex> lock(m_update_mutex);

            if (m_stop_execution) {
                warn_msg("Stopping the thread per request.");
                terminate_all();
                if (m_completion_callback) {
                    m_completion_callback();
                }
                break;
            }

            if (is_active(m_current_handle)) {
                warn_msg("Current goal was not completed successfully.");
                terminate(m_current_handle);
                if (m_completion_callback) {
                    m_completion_callback();
                }
            }

            if (is_active(m_pending_handle)) {
                debug_msg("Executing a pending handle on the existing thread.");
                accept_pending_goal();
            } else {
                debug_msg("Done processing available goals.");
                break;
            }
        }

        debug_msg("Worker thread done.");
    }

    void info_msg(const std::string& msg) const {
        RCLCPP_INFO(m_node_logging_interface->get_logger(), "[%s] [ActionServer] %s", m_action_name.c_str(),
                    msg.c_str());
    }

    void debug_msg(const std::string& msg) const {
        RCLCPP_DEBUG(m_node_logging_interface->get_logger(), "[%s] [ActionServer] %s", m_action_name.c_str(),
                     msg.c_str());
    }

    void error_msg(const std::string& msg) const {
        RCLCPP_ERROR(m_node_logging_interface->get_logger(), "[%s] [ActionServer] %s", m_action_name.c_str(),
                     msg.c_str());
    }

    void warn_msg(const std::string& msg) const {
        RCLCPP_WARN(m_node_logging_interface->get_logger(), "[%s] [ActionServer] %s", m_action_name.c_str(),
                    msg.c_str());
    }
};

} // namespace nav3d_util
