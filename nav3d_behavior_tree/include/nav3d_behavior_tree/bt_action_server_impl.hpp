#pragma once

#include "nav3d_behavior_tree/bt_action_server.hpp"
#include "nav3d_msgs/action/navigate_to_pose.hpp"
#include "nav3d_util/copy_all_parameter_values.hpp"
#include "nav3d_util/node_utils.hpp"
#include "rcl_action/action_server.h"
#include "rclcpp_lifecycle/lifecycle_node.hpp"

#include <algorithm>
#include <chrono>
#include <exception>
#include <fstream>
#include <limits>
#include <memory>
#include <set>
#include <string>
#include <vector>

namespace nav3d_behavior_tree {

template <class ActionT>
BtActionServer<ActionT>::BtActionServer(const rclcpp_lifecycle::LifecycleNode::WeakPtr& parent,
                                        const std::string& action_name,
                                        const std::vector<std::string>& plugin_lib_names,
                                        const std::string& default_bt_xml_filename,
                                        OnGoalReceivedCallback on_goal_received_callback,
                                        OnLoopCallback on_loop_callback, OnPreemptCallback on_preempt_callback,
                                        OnCompletionCallback on_completion_callback)
    : m_action_name(action_name), m_default_bt_xml_filename(default_bt_xml_filename),
      m_plugin_lib_names(plugin_lib_names), m_node(parent), m_on_goal_received_callback(on_goal_received_callback),
      m_on_loop_callback(on_loop_callback), m_on_preempt_callback(on_preempt_callback),
      m_on_completion_callback(on_completion_callback), m_internal_error_code(0), m_internal_error_msg() {
    auto node = m_node.lock();
    m_logger = node->get_logger();
    m_clock = node->get_clock();

    if (!node->has_parameter("bt_loop_duration_ms")) {
        node->declare_parameter("bt_loop_duration_ms", 10);
    }
    if (!node->has_parameter("default_server_timeout_ms")) {
        node->declare_parameter("default_server_timeout_ms", 20);
    }
    if (!node->has_parameter("action_server_result_timeout_s")) {
        node->declare_parameter("action_server_result_timeout_s", 900.0);
    }
    if (!node->has_parameter("always_reload_bt_xml")) {
        node->declare_parameter("always_reload_bt_xml", false);
    }
    if (!node->has_parameter("wait_for_service_timeout_ms")) {
        node->declare_parameter("wait_for_service_timeout_ms", 1000);
    }

    std::vector<std::string> error_code_name_prefixes = {
        "assisted_teleop", "backup",         "compute_path", "dock_robot", "drive_on_heading",
        "follow_path",     "nav_thru_poses", "nav_to_pose",  "spin",       "takeoff",
        "undock_robot",    "vehicle_state",  "wait",
    };

    if (node->has_parameter("error_code_names")) {
        throw std::runtime_error("parameter 'error_code_names' has been replaced by "
                                 " 'error_code_name_prefixes' and MUST be removed.\n"
                                 " Please review migration guide and update your configuration.");
    }

    if (!node->has_parameter("error_code_name_prefixes")) {
        const rclcpp::ParameterValue value =
            node->declare_parameter("error_code_name_prefixes", rclcpp::PARAMETER_STRING_ARRAY);
        if (value.get_type() == rclcpp::PARAMETER_NOT_SET) {
            std::string error_code_name_prefixes_str;
            for (const auto& error_code_name_prefix : error_code_name_prefixes) {
                error_code_name_prefixes_str += " " + error_code_name_prefix;
            }
            RCLCPP_WARN_STREAM(m_logger,
                               "error_code_name_prefixes parameters were not set. Using default values of:"
                                   << error_code_name_prefixes_str + "\n"
                                   << "Make sure these match your BT and there are not other sources of error codes you"
                                      "reported to your application");
            rclcpp::Parameter error_code_name_prefixes_param("error_code_name_prefixes", error_code_name_prefixes);
            node->set_parameter(error_code_name_prefixes_param);
        } else {
            error_code_name_prefixes = value.get<std::vector<std::string>>();
            std::string error_code_name_prefixes_str;
            for (const auto& error_code_name_prefix : error_code_name_prefixes) {
                error_code_name_prefixes_str += " " + error_code_name_prefix;
            }
            RCLCPP_INFO_STREAM(m_logger, "Error_code parameters were set to:" << error_code_name_prefixes_str);
        }
    }
}

template <class ActionT> BtActionServer<ActionT>::~BtActionServer() {}

template <class ActionT> bool BtActionServer<ActionT>::on_configure() {
    auto node = m_node.lock();
    if (!node) {
        throw std::runtime_error{"Failed to lock node"};
    }

    std::string client_node_name = m_action_name;
    std::replace(client_node_name.begin(), client_node_name.end(), '/', '_');

    auto options = rclcpp::NodeOptions().arguments(
        {"--ros-args", "-r",
         std::string("__node:=") + std::string(node->get_name()) + "_" + client_node_name + "_rclcpp_node", "-p",
         "use_sim_time:=" + std::string(node->get_parameter("use_sim_time").as_bool() ? "true" : "false"), "--"});

    m_client_node = std::make_shared<rclcpp::Node>("_", options);

    nav3d_util::declare_parameter_if_not_declared(node, "global_frame", rclcpp::ParameterValue(std::string("map")));
    nav3d_util::declare_parameter_if_not_declared(node, "robot_base_frame",
                                                  rclcpp::ParameterValue(std::string("base_link")));
    nav3d_util::declare_parameter_if_not_declared(node, "transform_tolerance_s", rclcpp::ParameterValue(0.1));
    nav3d_util::copy_all_parameter_values(node, m_client_node);

    double action_server_result_timeout = node->get_parameter("action_server_result_timeout_s").as_double();
    rcl_action_server_options_t server_options = rcl_action_server_get_default_options();
    server_options.result_timeout.nanoseconds = RCL_S_TO_NS(action_server_result_timeout);

    m_action_server = std::make_shared<ActionServer>(
        node->get_node_base_interface(), node->get_node_clock_interface(), node->get_node_logging_interface(),
        node->get_node_waitables_interface(), m_action_name, std::bind(&BtActionServer<ActionT>::executeCallback, this),
        nullptr, std::chrono::milliseconds(500), false, server_options);

    int bt_loop_duration;
    node->get_parameter("bt_loop_duration_ms", bt_loop_duration);
    m_bt_loop_duration = std::chrono::milliseconds(bt_loop_duration);

    int default_server_timeout;
    node->get_parameter("default_server_timeout_ms", default_server_timeout);
    m_default_server_timeout = std::chrono::milliseconds(default_server_timeout);

    int wait_for_service_timeout;
    node->get_parameter("wait_for_service_timeout_ms", wait_for_service_timeout);
    m_wait_for_service_timeout = std::chrono::milliseconds(wait_for_service_timeout);

    node->get_parameter("always_reload_bt_xml", m_always_reload_bt_xml);

    m_error_code_name_prefixes = node->get_parameter("error_code_name_prefixes").as_string_array();

    m_bt = std::make_unique<nav3d_behavior_tree::BehaviorTreeEngine>(m_plugin_lib_names, m_client_node);

    m_blackboard = BT::Blackboard::create();

    m_blackboard->set<rclcpp::Node::SharedPtr>("node", m_client_node);
    m_blackboard->set<std::chrono::milliseconds>("server_timeout", m_default_server_timeout);
    m_blackboard->set<std::chrono::milliseconds>("bt_loop_duration", m_bt_loop_duration);
    m_blackboard->set<std::chrono::milliseconds>("wait_for_service_timeout", m_wait_for_service_timeout);

    return true;
}

template <class ActionT> bool BtActionServer<ActionT>::on_activate() {
    resetInternalError();
    if (!loadBehaviorTree(m_default_bt_xml_filename)) {
        RCLCPP_ERROR(m_logger, "Error loading XML file: %s", m_default_bt_xml_filename.c_str());
        return false;
    }
    m_action_server->activate();
    return true;
}

template <class ActionT> bool BtActionServer<ActionT>::on_deactivate() {
    m_action_server->deactivate();
    return true;
}

template <class ActionT> bool BtActionServer<ActionT>::on_cleanup() {
    m_client_node.reset();
    m_action_server.reset();
    m_topic_logger.reset();
    m_plugin_lib_names.clear();
    m_current_bt_xml_filename.clear();
    m_blackboard.reset();
    m_bt->haltAllActions(m_tree);
    m_bt->resetGrootMonitor();
    m_bt.reset();
    return true;
}

template <class ActionT>
void BtActionServer<ActionT>::setGrootMonitoring(const bool enable, const unsigned server_port) {
    m_enable_groot_monitoring = enable;
    m_groot_server_port = server_port;
}

template <class ActionT> bool BtActionServer<ActionT>::loadBehaviorTree(const std::string& bt_xml_filename) {
    auto filename = bt_xml_filename.empty() ? m_default_bt_xml_filename : bt_xml_filename;

    if (!m_always_reload_bt_xml && m_current_bt_xml_filename == filename) {
        RCLCPP_DEBUG(m_logger, "BT will not be reloaded as the given xml is already loaded");
        return true;
    }

    m_bt->resetGrootMonitor();

    std::ifstream xml_file(filename);

    if (!xml_file.good()) {
        setInternalError(ActionT::Result::FAILED_TO_LOAD_BEHAVIOR_TREE, "Couldn't open input XML file: " + filename);
        return false;
    }

    try {
        m_tree = m_bt->createTreeFromFile(filename, m_blackboard);
        for (auto& subtree : m_tree.subtrees) {
            auto& blackboard = subtree->blackboard;
            blackboard->set("node", m_client_node);
            blackboard->set<std::chrono::milliseconds>("server_timeout", m_default_server_timeout);
            blackboard->set<std::chrono::milliseconds>("bt_loop_duration", m_bt_loop_duration);
            blackboard->set<std::chrono::milliseconds>("wait_for_service_timeout", m_wait_for_service_timeout);
        }
    } catch (const std::exception& e) {
        setInternalError(ActionT::Result::FAILED_TO_LOAD_BEHAVIOR_TREE,
                         std::string("Exception when loading BT: ") + e.what());
        return false;
    }

    m_topic_logger = std::make_unique<RosTopicLogger>(m_client_node, m_tree);

    m_current_bt_xml_filename = filename;

    if (m_enable_groot_monitoring) {
        m_bt->addGrootMonitoring(&m_tree, m_groot_server_port);
        RCLCPP_DEBUG(m_logger, "Enabling Groot2 monitoring for %s: %d", m_action_name.c_str(), m_groot_server_port);
    }

    return true;
}

template <class ActionT> void BtActionServer<ActionT>::executeCallback() {
    if (!m_on_goal_received_callback(m_action_server->get_current_goal())) {
        auto result = std::make_shared<typename ActionT::Result>();
        populateErrorCode(result);
        m_action_server->terminate_current(result);
        cleanErrorCodes();
        return;
    }

    auto is_canceling = [&]() {
        if (m_action_server == nullptr) {
            RCLCPP_DEBUG(m_logger, "Action server unavailable. Canceling.");
            return true;
        }
        if (!m_action_server->is_server_active()) {
            RCLCPP_DEBUG(m_logger, "Action server is inactive. Canceling.");
            return true;
        }
        return m_action_server->is_cancel_requested();
    };

    auto on_loop = [&]() {
        if (m_action_server->is_preempt_requested() && m_on_preempt_callback) {
            m_on_preempt_callback(m_action_server->get_pending_goal());
        }
        m_topic_logger->flush();
        m_on_loop_callback();
    };

    nav3d_behavior_tree::BtStatus rc = m_bt->run(&m_tree, on_loop, is_canceling, m_bt_loop_duration);

    m_bt->haltAllActions(m_tree);

    auto result = std::make_shared<typename ActionT::Result>();

    populateErrorCode(result);

    m_on_completion_callback(result, rc);

    switch (rc) {
    case nav3d_behavior_tree::BtStatus::SUCCEEDED:
        m_action_server->succeeded_current(result);
        RCLCPP_INFO(m_logger, "Goal succeeded");
        break;

    case nav3d_behavior_tree::BtStatus::FAILED:
        m_action_server->terminate_current(result);
        RCLCPP_ERROR(m_logger, "Goal failed error_code:%d error_msg:'%s'", result->error_code,
                     result->error_msg.c_str());
        break;

    case nav3d_behavior_tree::BtStatus::CANCELED:
        m_action_server->terminate_all(result);
        RCLCPP_INFO(m_logger, "Goal canceled");
        break;
    }

    cleanErrorCodes();
}

template <class ActionT>
void BtActionServer<ActionT>::setInternalError(uint16_t error_code, const std::string& error_msg) {
    m_internal_error_code = error_code;
    m_internal_error_msg = error_msg;
    RCLCPP_ERROR(m_logger, "Setting internal error error_code:%d, error_msg:%s", m_internal_error_code,
                 m_internal_error_msg.c_str());
}

template <class ActionT> void BtActionServer<ActionT>::resetInternalError(void) {
    m_internal_error_code = ActionT::Result::NONE;
    m_internal_error_msg = "";
}

template <class ActionT>
bool BtActionServer<ActionT>::populateInternalError(typename std::shared_ptr<typename ActionT::Result> result) {
    if (m_internal_error_code != ActionT::Result::NONE) {
        result->error_code = m_internal_error_code;
        result->error_msg = m_internal_error_msg;
        return true;
    }
    return false;
}

template <class ActionT>
void BtActionServer<ActionT>::populateErrorCode(typename std::shared_ptr<typename ActionT::Result> result) {
    int highest_priority_error_code = std::numeric_limits<int>::max();
    std::string highest_priority_error_msg = "";
    std::string name;

    if (m_internal_error_code != 0) {
        highest_priority_error_code = m_internal_error_code;
        highest_priority_error_msg = m_internal_error_msg;
    }

    for (const auto& error_code_name_prefix : m_error_code_name_prefixes) {
        try {
            name = error_code_name_prefix + "_error_code";
            int current_error_code = m_blackboard->get<int>(name);
            if (current_error_code != 0 && current_error_code < highest_priority_error_code) {
                highest_priority_error_code = current_error_code;
                name = error_code_name_prefix + "_error_msg";
                highest_priority_error_msg = m_blackboard->get<std::string>(name);
            }
        } catch (...) {
            RCLCPP_DEBUG(m_logger, "Failed to get error code name: %s from blackboard", name.c_str());
        }
    }

    if (highest_priority_error_code != std::numeric_limits<int>::max()) {
        result->error_code = highest_priority_error_code;
        result->error_msg = highest_priority_error_msg;
    }
}

template <class ActionT> void BtActionServer<ActionT>::cleanErrorCodes() {
    std::string name;
    for (const auto& error_code_name_prefix : m_error_code_name_prefixes) {
        name = error_code_name_prefix + "_error_code";
        m_blackboard->set<unsigned short>(name, 0);
        name = error_code_name_prefix + "_error_msg";
        m_blackboard->set<std::string>(name, "");
    }
    resetInternalError();
}

} // namespace nav3d_behavior_tree