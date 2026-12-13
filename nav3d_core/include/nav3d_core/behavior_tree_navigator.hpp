#pragma once

#include "nav3d_behavior_tree/bt_action_server.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/lifecycle_node.hpp"
#include "tf2_ros/buffer.h"

#include <functional>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

namespace nav3d_util {
class OdomSmoother;
class VehicleStateMonitor;
} // namespace nav3d_util

namespace nav3d_core {

struct FeedbackUtils {
    std::string robot_frame;
    std::string global_frame;
    double transform_tolerance;
    std::shared_ptr<tf2_ros::Buffer> tf;
    std::shared_ptr<const nav3d_util::VehicleStateMonitor> vehicle_state_monitor;
};

class NavigatorMuxer {
  public:
    NavigatorMuxer() : m_current_navigator(std::string("")) {}

    bool isNavigating() {
        std::scoped_lock l(m_mutex);
        return !m_current_navigator.empty();
    }

    void startNavigating(const std::string& navigator_name) {
        std::scoped_lock l(m_mutex);
        if (!m_current_navigator.empty()) {
            RCLCPP_ERROR(rclcpp::get_logger("NavigatorMutex"),
                         "Major error! Navigation requested while another navigation"
                         " task is in progress! This likely occurred from an incorrect"
                         "implementation of a navigator plugin.");
        }
        m_current_navigator = navigator_name;
    }

    void stopNavigating(const std::string& navigator_name) {
        std::scoped_lock l(m_mutex);
        if (m_current_navigator != navigator_name) {
            RCLCPP_ERROR(rclcpp::get_logger("NavigatorMutex"),
                         "Major error! Navigation stopped while another navigation"
                         " task is in progress! This likely occurred from an incorrect"
                         "implementation of a navigator plugin.");
        } else {
            m_current_navigator = std::string("");
        }
    }

  protected:
    std::string m_current_navigator;
    std::mutex m_mutex;
};

class NavigatorBase {
  public:
    NavigatorBase() = default;
    virtual ~NavigatorBase() = default;

    virtual bool on_configure(rclcpp_lifecycle::LifecycleNode::WeakPtr parent_node,
                              const std::vector<std::string>& plugin_lib_names, const FeedbackUtils& feedback_utils,
                              nav3d_core::NavigatorMuxer* plugin_muxer,
                              std::shared_ptr<nav3d_util::OdomSmoother> odom_smoother) = 0;

    virtual bool on_activate() = 0;
    virtual bool on_deactivate() = 0;
    virtual bool on_cleanup() = 0;
};

template <class ActionT> class BehaviorTreeNavigator : public NavigatorBase {
  public:
    using Ptr = std::shared_ptr<nav3d_core::BehaviorTreeNavigator<ActionT>>;

    BehaviorTreeNavigator() : NavigatorBase() { m_plugin_muxer = nullptr; }

    virtual ~BehaviorTreeNavigator() = default;

    bool on_configure(rclcpp_lifecycle::LifecycleNode::WeakPtr parent_node,
                      const std::vector<std::string>& plugin_lib_names, const FeedbackUtils& feedback_utils,
                      nav3d_core::NavigatorMuxer* plugin_muxer,
                      std::shared_ptr<nav3d_util::OdomSmoother> odom_smoother) final {
        auto node = parent_node.lock();
        m_logger = node->get_logger();
        m_clock = node->get_clock();
        m_feedback_utils = feedback_utils;
        m_plugin_muxer = plugin_muxer;

        std::string default_bt_xml_filename = getDefaultBTFilepath(parent_node);

        m_bt_action_server = std::make_unique<nav3d_behavior_tree::BtActionServer<ActionT>>(
            node, getName(), plugin_lib_names, default_bt_xml_filename,
            std::bind(&BehaviorTreeNavigator::onGoalReceived, this, std::placeholders::_1),
            std::bind(&BehaviorTreeNavigator::onLoop, this),
            std::bind(&BehaviorTreeNavigator::onPreempt, this, std::placeholders::_1),
            std::bind(&BehaviorTreeNavigator::onCompletion, this, std::placeholders::_1, std::placeholders::_2));

        bool ok = true;
        if (!m_bt_action_server->on_configure()) {
            ok = false;
        }

        BT::Blackboard::Ptr blackboard = m_bt_action_server->getBlackboard();
        blackboard->set("tf_buffer", feedback_utils.tf);
        blackboard->set("initial_pose_received", false);
        blackboard->set("number_recoveries", 0);
        blackboard->set("odom_smoother", odom_smoother);
        blackboard->set("vehicle_state_monitor", feedback_utils.vehicle_state_monitor);

        return configure(parent_node, odom_smoother) && ok;
    }

    bool on_activate() final {
        bool ok = true;
        if (!m_bt_action_server->on_activate()) {
            ok = false;
        }
        return activate() && ok;
    }

    bool on_deactivate() final {
        bool ok = true;
        if (!m_bt_action_server->on_deactivate()) {
            ok = false;
        }
        return deactivate() && ok;
    }

    bool on_cleanup() final {
        bool ok = true;
        if (!m_bt_action_server->on_cleanup()) {
            ok = false;
        }

        m_bt_action_server.reset();

        return cleanup() && ok;
    }

    virtual std::string getDefaultBTFilepath(rclcpp_lifecycle::LifecycleNode::WeakPtr node) = 0;
    virtual std::string getName() = 0;

  protected:
    bool onGoalReceived(typename ActionT::Goal::ConstSharedPtr goal) {
        if (m_plugin_muxer->isNavigating()) {
            RCLCPP_ERROR(m_logger,
                         "Requested navigation from %s while another navigator is processing,"
                         " rejecting request.",
                         getName().c_str());
            return false;
        }

        bool goal_accepted = goalReceived(goal);

        if (goal_accepted) {
            m_plugin_muxer->startNavigating(getName());
        }

        return goal_accepted;
    }

    void onCompletion(typename ActionT::Result::SharedPtr result, const nav3d_behavior_tree::BtStatus final_bt_status) {
        m_plugin_muxer->stopNavigating(getName());
        goalCompleted(result, final_bt_status);
    }

    virtual bool goalReceived(typename ActionT::Goal::ConstSharedPtr goal) = 0;
    virtual void onLoop() = 0;
    virtual void onPreempt(typename ActionT::Goal::ConstSharedPtr goal) = 0;

    virtual void goalCompleted(typename ActionT::Result::SharedPtr result,
                               const nav3d_behavior_tree::BtStatus final_bt_status) = 0;

    virtual bool configure(rclcpp_lifecycle::LifecycleNode::WeakPtr, std::shared_ptr<nav3d_util::OdomSmoother>) {
        return true;
    }

    virtual bool cleanup() { return true; }
    virtual bool activate() { return true; }
    virtual bool deactivate() { return true; }

    std::unique_ptr<nav3d_behavior_tree::BtActionServer<ActionT>> m_bt_action_server;
    rclcpp::Logger m_logger{rclcpp::get_logger("Navigator")};
    rclcpp::Clock::SharedPtr m_clock;
    FeedbackUtils m_feedback_utils;
    NavigatorMuxer* m_plugin_muxer;
};

} // namespace nav3d_core
