#include "nav3d_bt_navigator/navigators/navigate_to_pose.hpp"

#include "ament_index_cpp/get_package_share_directory.hpp"

#include <functional>
#include <limits>
#include <memory>
#include <string>
#include <vector>

namespace nav3d_bt_navigator {

bool NavigateToPoseNavigator::configure(rclcpp_lifecycle::LifecycleNode::WeakPtr parent_node,
                                        std::shared_ptr<nav3d_util::OdomSmoother> odom_smoother) {
    m_start_time = rclcpp::Time(0);
    auto node = parent_node.lock();

    if (!node->has_parameter("goal_blackboard_id")) {
        node->declare_parameter("goal_blackboard_id", std::string("goal"));
    }
    m_goal_blackboard_id = node->get_parameter("goal_blackboard_id").as_string();

    if (!node->has_parameter("path_blackboard_id")) {
        node->declare_parameter("path_blackboard_id", std::string("path"));
    }
    m_path_blackboard_id = node->get_parameter("path_blackboard_id").as_string();

    m_odom_smoother = odom_smoother;

    m_self_client = rclcpp_action::create_client<ActionT>(node, getName());

    m_goal_sub = node->create_subscription<geometry_msgs::msg::PoseStamped>(
        "goal_pose", rclcpp::SystemDefaultsQoS(),
        std::bind(&NavigateToPoseNavigator::onGoalPoseReceived, this, std::placeholders::_1));

    if (!node->has_parameter(getName() + ".enable_groot_monitoring")) {
        node->declare_parameter(getName() + ".enable_groot_monitoring", false);
    }

    if (!node->has_parameter(getName() + ".groot_server_port")) {
        node->declare_parameter(getName() + ".groot_server_port", 1667);
    }

    m_bt_action_server->setGrootMonitoring(node->get_parameter(getName() + ".enable_groot_monitoring").as_bool(),
                                           node->get_parameter(getName() + ".groot_server_port").as_int());

    return true;
}

std::string NavigateToPoseNavigator::getDefaultBTFilepath(rclcpp_lifecycle::LifecycleNode::WeakPtr parent_node) {
    std::string default_bt_xml_filename;
    auto node = parent_node.lock();

    if (!node->has_parameter("default_nav_to_pose_bt_xml")) {
        std::string pkg_share_dir = ament_index_cpp::get_package_share_directory("nav3d_bt_navigator");
        node->declare_parameter<std::string>(
            "default_nav_to_pose_bt_xml",
            pkg_share_dir + "/behavior_trees/navigate_w_replanning_if_path_becomes_invalid_or_goal_is_updated.xml");
    }

    node->get_parameter("default_nav_to_pose_bt_xml", default_bt_xml_filename);
    return default_bt_xml_filename;
}

bool NavigateToPoseNavigator::cleanup() {
    m_goal_sub.reset();
    m_self_client.reset();
    return true;
}

bool NavigateToPoseNavigator::goalReceived(ActionT::Goal::ConstSharedPtr goal) {
    auto bt_xml_filename = goal->behavior_tree;

    if (!m_bt_action_server->loadBehaviorTree(bt_xml_filename)) {
        m_bt_action_server->setInternalError(ActionT::Result::FAILED_TO_LOAD_BEHAVIOR_TREE,
                                             std::string("Error loading XML file: ") + bt_xml_filename +
                                                 ". Navigation canceled.");
        return false;
    }

    return initializeGoalPose(goal);
}

void NavigateToPoseNavigator::goalCompleted(typename ActionT::Result::SharedPtr result,
                                            const nav3d_behavior_tree::BtStatus /*final_bt_status*/) {
    if (result->error_code == 0) {
        if (m_bt_action_server->populateInternalError(result)) {
            RCLCPP_WARN(m_logger, "NavigateToPoseNavigator::goalCompleted, internal error %d:%s.", result->error_code,
                        result->error_msg.c_str());
        }
    } else {
        RCLCPP_WARN(m_logger, "NavigateToPoseNavigator::goalCompleted error %d:%s.", result->error_code,
                    result->error_msg.c_str());
    }
}

void NavigateToPoseNavigator::onLoop() {
    auto feedback_msg = std::make_shared<ActionT::Feedback>();

    geometry_msgs::msg::PoseStamped current_pose;
    if (!nav3d_util::getCurrentPose(current_pose, *m_feedback_utils.tf, m_feedback_utils.global_frame,
                                    m_feedback_utils.robot_frame, m_feedback_utils.transform_tolerance)) {
        RCLCPP_ERROR(m_logger, "Robot pose is not available.");
        return;
    }

    auto blackboard = m_bt_action_server->getBlackboard();

    nav_msgs::msg::Path current_path;
    auto res = blackboard->get(m_path_blackboard_id, current_path);
    if (res && current_path.poses.size() > 0u) {
        auto find_closest_pose_idx = [&current_pose, &current_path]() {
            size_t closest_pose_idx = 0;
            double curr_min_dist = std::numeric_limits<double>::max();
            for (size_t curr_idx = 0; curr_idx < current_path.poses.size(); ++curr_idx) {
                double curr_dist =
                    nav3d_util::geometry_utils::euclidean_distance(current_pose, current_path.poses[curr_idx]);
                if (curr_dist < curr_min_dist) {
                    curr_min_dist = curr_dist;
                    closest_pose_idx = curr_idx;
                }
            }
            return closest_pose_idx;
        };

        double distance_remaining =
            nav3d_util::geometry_utils::calculate_path_length(current_path, find_closest_pose_idx());

        rclcpp::Duration estimated_time_remaining = rclcpp::Duration::from_seconds(0.0);

        geometry_msgs::msg::Twist current_odom = m_odom_smoother->getTwist();
        double current_linear_speed = std::hypot(current_odom.linear.x, current_odom.linear.y, current_odom.linear.z);

        if ((std::abs(current_linear_speed) > 0.01) && (distance_remaining > 0.1)) {
            estimated_time_remaining =
                rclcpp::Duration::from_seconds(distance_remaining / std::abs(current_linear_speed));
        }

        feedback_msg->distance_remaining = distance_remaining;
        feedback_msg->estimated_time_remaining = estimated_time_remaining;
    }

    int recovery_count = 0;
    res = blackboard->get("number_recoveries", recovery_count);
    feedback_msg->number_of_recoveries = recovery_count;
    feedback_msg->current_pose = current_pose;
    feedback_msg->navigation_time = m_clock->now() - m_start_time;

    m_bt_action_server->publishFeedback(feedback_msg);
}

void NavigateToPoseNavigator::onPreempt(ActionT::Goal::ConstSharedPtr goal) {
    RCLCPP_INFO(m_logger, "Received goal preemption request");

    if (goal->behavior_tree == m_bt_action_server->getCurrentBTFilename() ||
        (goal->behavior_tree.empty() &&
         m_bt_action_server->getCurrentBTFilename() == m_bt_action_server->getDefaultBTFilename())) {
        if (!initializeGoalPose(m_bt_action_server->acceptPendingGoal())) {
            RCLCPP_WARN(m_logger, "Preemption request was rejected since the goal pose could not be "
                                  "transformed. For now, continuing to track the last goal until completion.");
            m_bt_action_server->terminatePendingGoal();
        }
    } else {
        RCLCPP_WARN(m_logger, "Preemption request was rejected since the requested BT XML file is not the same "
                              "as the one that the current goal is executing. Preemption with a new BT is invalid "
                              "since it would require cancellation of the previous goal instead of true preemption."
                              "\nCancel the current goal and send a new action request if you want to use a "
                              "different BT XML file. For now, continuing to track the last goal until completion.");
        m_bt_action_server->terminatePendingGoal();
    }
}

bool NavigateToPoseNavigator::initializeGoalPose(ActionT::Goal::ConstSharedPtr goal) {
    geometry_msgs::msg::PoseStamped current_pose;
    if (!nav3d_util::getCurrentPose(current_pose, *m_feedback_utils.tf, m_feedback_utils.global_frame,
                                    m_feedback_utils.robot_frame, m_feedback_utils.transform_tolerance)) {
        m_bt_action_server->setInternalError(ActionT::Result::TF_ERROR, "Initial robot pose is not available.");
        return false;
    }

    geometry_msgs::msg::PoseStamped goal_pose;
    if (!nav3d_util::transformPoseInTargetFrame(goal->pose, goal_pose, *m_feedback_utils.tf,
                                                m_feedback_utils.global_frame, m_feedback_utils.transform_tolerance)) {
        m_bt_action_server->setInternalError(ActionT::Result::TF_ERROR,
                                             "Failed to transform a goal pose provided with frame_id '" +
                                                 goal->pose.header.frame_id + "' to the global frame '" +
                                                 m_feedback_utils.global_frame + "'.");
        return false;
    }

    RCLCPP_INFO(m_logger, "Begin navigating from current location (%.2f, %.2f, %.2f) to (%.2f, %.2f, %.2f)",
                current_pose.pose.position.x, current_pose.pose.position.y, current_pose.pose.position.z,
                goal_pose.pose.position.x, goal_pose.pose.position.y, goal_pose.pose.position.z);

    m_start_time = m_clock->now();
    auto blackboard = m_bt_action_server->getBlackboard();
    blackboard->set("number_recoveries", 0);

    blackboard->set(m_goal_blackboard_id, goal_pose);

    return true;
}

void NavigateToPoseNavigator::onGoalPoseReceived(const geometry_msgs::msg::PoseStamped::SharedPtr pose) {
    ActionT::Goal goal;
    goal.pose = *pose;
    m_self_client->async_send_goal(goal);
}

} // namespace nav3d_bt_navigator

#include "pluginlib/class_list_macros.hpp"

PLUGINLIB_EXPORT_CLASS(nav3d_bt_navigator::NavigateToPoseNavigator, nav3d_core::NavigatorBase)