#pragma once

#include "nav3d_behavior_tree/behavior_tree_engine.hpp"
#include "nav3d_behavior_tree/ros_topic_logger.hpp"
#include "nav3d_util/lifecycle_node.hpp"
#include "nav3d_util/simple_action_server.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/lifecycle_node.hpp"

#include <chrono>
#include <functional>
#include <memory>
#include <string>
#include <vector>

namespace nav3d_behavior_tree {

template <class ActionT> class BtActionServer {
  public:
    using ActionServer = nav3d_util::SimpleActionServer<ActionT>;

    using OnGoalReceivedCallback = std::function<bool(typename ActionT::Goal::ConstSharedPtr)>;
    using OnLoopCallback = std::function<void()>;
    using OnPreemptCallback = std::function<void(typename ActionT::Goal::ConstSharedPtr)>;
    using OnCompletionCallback =
        std::function<void(typename ActionT::Result::SharedPtr, nav3d_behavior_tree::BtStatus)>;

    explicit BtActionServer(const rclcpp_lifecycle::LifecycleNode::WeakPtr& parent, const std::string& action_name,
                            const std::vector<std::string>& plugin_lib_names,
                            const std::string& default_bt_xml_filename,
                            OnGoalReceivedCallback on_goal_received_callback, OnLoopCallback on_loop_callback,
                            OnPreemptCallback on_preempt_callback, OnCompletionCallback on_completion_callback);

    ~BtActionServer();

    bool on_configure();
    bool on_activate();
    bool on_deactivate();
    bool on_cleanup();

    void setGrootMonitoring(const bool enable, const unsigned server_port);

    bool loadBehaviorTree(const std::string& bt_xml_filename = "");

    BT::Blackboard::Ptr getBlackboard() const { return m_blackboard; }

    std::string getCurrentBTFilename() const { return m_current_bt_xml_filename; }

    std::string getDefaultBTFilename() const { return m_default_bt_xml_filename; }

    const std::shared_ptr<const typename ActionT::Goal> acceptPendingGoal() {
        return m_action_server->accept_pending_goal();
    }

    void terminatePendingGoal() { m_action_server->terminate_pending_goal(); }

    const std::shared_ptr<const typename ActionT::Goal> getCurrentGoal() const {
        return m_action_server->get_current_goal();
    }

    const std::shared_ptr<const typename ActionT::Goal> getPendingGoal() const {
        return m_action_server->get_pending_goal();
    }

    void publishFeedback(typename std::shared_ptr<typename ActionT::Feedback> feedback) {
        m_action_server->publish_feedback(feedback);
    }

    const BT::Tree& getTree() const { return m_tree; }

    void haltTree() { m_tree.haltTree(); }

    void setInternalError(uint16_t error_code, const std::string& error_msg);
    void resetInternalError(void);
    bool populateInternalError(typename std::shared_ptr<typename ActionT::Result> result);

  protected:
    void executeCallback();
    void populateErrorCode(typename std::shared_ptr<typename ActionT::Result> result);
    void cleanErrorCodes();

    std::string m_action_name;
    std::shared_ptr<ActionServer> m_action_server;
    BT::Tree m_tree;
    BT::Blackboard::Ptr m_blackboard;

    std::string m_current_bt_xml_filename;
    std::string m_default_bt_xml_filename;

    std::unique_ptr<nav3d_behavior_tree::BehaviorTreeEngine> m_bt;
    std::vector<std::string> m_plugin_lib_names;
    std::vector<std::string> m_error_code_name_prefixes;

    rclcpp::Node::SharedPtr m_client_node;
    rclcpp_lifecycle::LifecycleNode::WeakPtr m_node;

    rclcpp::Clock::SharedPtr m_clock;
    rclcpp::Logger m_logger{rclcpp::get_logger("BtActionServer")};

    std::unique_ptr<RosTopicLogger> m_topic_logger;

    std::chrono::milliseconds m_bt_loop_duration;
    std::chrono::milliseconds m_default_server_timeout;
    std::chrono::milliseconds m_wait_for_service_timeout;

    bool m_always_reload_bt_xml = false;

    bool m_enable_groot_monitoring = true;
    int m_groot_server_port = 1667;

    OnGoalReceivedCallback m_on_goal_received_callback;
    OnLoopCallback m_on_loop_callback;
    OnPreemptCallback m_on_preempt_callback;
    OnCompletionCallback m_on_completion_callback;

    uint16_t m_internal_error_code;
    std::string m_internal_error_msg;
};

} // namespace nav3d_behavior_tree

#include "nav3d_behavior_tree/bt_action_server_impl.hpp"