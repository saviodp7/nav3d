#include "nav3d_planner_plugin_moveit/moveit_global_planner.hpp"

#include "pluginlib/class_list_macros.hpp"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <utility>

namespace nav3d_planner_plugin_moveit {

static bool isFinitePose(const geometry_msgs::msg::PoseStamped& p) {
    const auto& pos = p.pose.position;
    const auto& ori = p.pose.orientation;

    const auto finite = [](double v) { return std::isfinite(v); };

    return finite(pos.x) && finite(pos.y) && finite(pos.z) && finite(ori.x) && finite(ori.y) && finite(ori.z) &&
           finite(ori.w);
}

static bool isQuaternionReasonablyNormalized(const geometry_msgs::msg::Quaternion& q) {
    const double n = std::sqrt(q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w);
    return std::abs(n - 1.0) < 0.1;
}

void MoveItGlobalPlanner::configure(const rclcpp_lifecycle::LifecycleNode::WeakPtr& parent, std::string name,
                                    std::shared_ptr<tf2_ros::Buffer> tf) {
    m_node = parent.lock();
    if (!m_node) {
        throw std::runtime_error("MoveItGlobalPlanner: parent node expired");
    }

    m_name = std::move(name);
    m_tf = std::move(tf);
    m_logger = m_node->get_logger();

    if (!m_node->has_parameter(m_name + ".planning_group")) {
        m_node->declare_parameter(m_name + ".planning_group", m_planning_group);
    }
    if (!m_node->has_parameter(m_name + ".planning_time_s")) {
        m_node->declare_parameter(m_name + ".planning_time_s", m_planning_time_s);
    }
    if (!m_node->has_parameter(m_name + ".planning_attempts")) {
        m_node->declare_parameter(m_name + ".planning_attempts", m_planning_attempts);
    }

    if (!m_node->has_parameter(m_name + ".global_frame")) {
        m_node->declare_parameter(m_name + ".global_frame", m_global_frame);
    }
    if (!m_node->has_parameter(m_name + ".transform_tolerance_s")) {
        m_node->declare_parameter(m_name + ".transform_tolerance_s", m_transform_tolerance_s);
    }
    if (!m_node->has_parameter(m_name + ".pipeline_id")) {
        m_node->declare_parameter(m_name + ".pipeline_id", std::string(""));
    }
    if (!m_node->has_parameter(m_name + ".planner_id")) {
        m_node->declare_parameter(m_name + ".planner_id", std::string(""));
    }
    if (!m_node->has_parameter(m_name + ".yaw_mode")) {
        m_node->declare_parameter(m_name + ".yaw_mode", std::string("directional"));
    }
    if (!m_node->has_parameter(m_name + ".fixed_yaw_rad")) {
        m_node->declare_parameter(m_name + ".fixed_yaw_rad", 0.0);
    }

    if (!m_node->has_parameter(m_name + ".validity.step")) {
        m_node->declare_parameter(m_name + ".validity.step", m_validity_step);
    }
    if (!m_node->has_parameter(m_name + ".validity.max_checks")) {
        m_node->declare_parameter(m_name + ".validity.max_checks", m_validity_max_checks);
    }
    if (!m_node->has_parameter(m_name + ".validity.timeout_ms")) {
        m_node->declare_parameter(m_name + ".validity.timeout_ms", m_validity_timeout_ms);
    }
    if (!m_node->has_parameter(m_name + ".validity.state_validity_service")) {
        m_node->declare_parameter(m_name + ".validity.state_validity_service", m_state_validity_service_name);
    }

    if (!m_node->has_parameter(m_name + ".workspace.min_x_m")) {
        m_node->declare_parameter(m_name + ".workspace.min_x_m", -0.5);
    }
    if (!m_node->has_parameter(m_name + ".workspace.min_y_m")) {
        m_node->declare_parameter(m_name + ".workspace.min_y_m", -0.5);
    }
    if (!m_node->has_parameter(m_name + ".workspace.min_z_m")) {
        m_node->declare_parameter(m_name + ".workspace.min_z_m", -0.1);
    }
    if (!m_node->has_parameter(m_name + ".workspace.max_x_m")) {
        m_node->declare_parameter(m_name + ".workspace.max_x_m", 20.0);
    }
    if (!m_node->has_parameter(m_name + ".workspace.max_y_m")) {
        m_node->declare_parameter(m_name + ".workspace.max_y_m", 10.0);
    }
    if (!m_node->has_parameter(m_name + ".workspace.max_z_m")) {
        m_node->declare_parameter(m_name + ".workspace.max_z_m", 3.0);
    }

    m_planning_group = m_node->get_parameter(m_name + ".planning_group").as_string();
    m_planning_time_s = m_node->get_parameter(m_name + ".planning_time_s").as_double();
    m_planning_attempts = static_cast<int>(m_node->get_parameter(m_name + ".planning_attempts").as_int());

    m_global_frame = m_node->get_parameter(m_name + ".global_frame").as_string();
    m_transform_tolerance_s = m_node->get_parameter(m_name + ".transform_tolerance_s").as_double();

    const auto pipeline_id = m_node->get_parameter(m_name + ".pipeline_id").as_string();
    const auto planner_id = m_node->get_parameter(m_name + ".planner_id").as_string();

    const auto yaw_mode_s = m_node->get_parameter(m_name + ".yaw_mode").as_string();
    const auto fixed_yaw_rad = m_node->get_parameter(m_name + ".fixed_yaw_rad").as_double();

    const auto min_x = m_node->get_parameter(m_name + ".workspace.min_x_m").as_double();
    const auto min_y = m_node->get_parameter(m_name + ".workspace.min_y_m").as_double();
    const auto min_z = m_node->get_parameter(m_name + ".workspace.min_z_m").as_double();
    const auto max_x = m_node->get_parameter(m_name + ".workspace.max_x_m").as_double();
    const auto max_y = m_node->get_parameter(m_name + ".workspace.max_y_m").as_double();
    const auto max_z = m_node->get_parameter(m_name + ".workspace.max_z_m").as_double();

    m_validity_step = static_cast<int>(m_node->get_parameter(m_name + ".validity.step").as_int());
    m_validity_max_checks = static_cast<int>(m_node->get_parameter(m_name + ".validity.max_checks").as_int());
    m_validity_timeout_ms = static_cast<int>(m_node->get_parameter(m_name + ".validity.timeout_ms").as_int());
    m_state_validity_service_name = m_node->get_parameter(m_name + ".validity.state_validity_service").as_string();

    m_move_group_interface = std::make_unique<MoveGroupInterface>(m_node, m_planning_group);
    m_move_group_interface->setStateValidityServiceName(m_state_validity_service_name);
    m_move_group_interface->setPlanningParameters(m_planning_time_s, m_planning_attempts);
    m_move_group_interface->setPlannerIds(pipeline_id, planner_id);
    m_move_group_interface->setWorkspaceConstraints(min_x, min_y, min_z, max_x, max_y, max_z);

    if (yaw_mode_s == "fixed") {
        m_move_group_interface->setYawMode(YawMode::Fixed, fixed_yaw_rad);
    } else if (yaw_mode_s == "directional") {
        m_move_group_interface->setYawMode(YawMode::Directional, 0.0);
    } else {
        m_move_group_interface->setYawMode(YawMode::Keep, 0.0);
    }

    m_active = false;
}

void MoveItGlobalPlanner::cleanup() {
    m_move_group_interface.reset();
    m_active = false;
}

void MoveItGlobalPlanner::activate() { m_active = true; }

void MoveItGlobalPlanner::deactivate() { m_active = false; }

bool MoveItGlobalPlanner::isPathValid(const nav_msgs::msg::Path& path, std::vector<int32_t>& invalid_pose_indices) {
    invalid_pose_indices.clear();

    if (!m_active || !m_node || !m_move_group_interface) {
        return true;
    }

    if (path.poses.empty()) {
        return true;
    }

    const auto timeout = std::chrono::milliseconds(std::max(0, m_validity_timeout_ms));

    const int step = std::max(1, m_validity_step);
    const int max_checks = std::max(1, m_validity_max_checks);

    int checks = 0;
    for (size_t i = 0; i < path.poses.size(); i += static_cast<size_t>(step)) {
        if (++checks > max_checks) {
            break;
        }

        if (!m_move_group_interface->isPoseValid(path.poses[i], timeout)) {
            invalid_pose_indices.push_back(static_cast<int32_t>(i));
            return false;
        }
    }

    return true;
}

bool MoveItGlobalPlanner::validatePose(const geometry_msgs::msg::PoseStamped& pose) const {
    if (!isFinitePose(pose)) {
        return false;
    }
    if (!isQuaternionReasonablyNormalized(pose.pose.orientation)) {
        return false;
    }
    return true;
}

nav_msgs::msg::Path MoveItGlobalPlanner::toPath(const std::vector<geometry_msgs::msg::PoseStamped>& poses,
                                                const std::string& frame_id) const {
    nav_msgs::msg::Path out;
    out.header.stamp = m_node->now();
    out.header.frame_id = frame_id;
    out.poses = poses;

    for (auto& p : out.poses) {
        p.header.frame_id = frame_id;
        p.header.stamp = out.header.stamp;
    }

    return out;
}

nav_msgs::msg::Path MoveItGlobalPlanner::createPlan(const geometry_msgs::msg::PoseStamped&,
                                                    const geometry_msgs::msg::PoseStamped& goal_in,
                                                    std::function<bool()> cancel_checker) {
    nav_msgs::msg::Path empty;
    empty.header.stamp = m_node ? m_node->now() : rclcpp::Time(0);
    empty.header.frame_id = m_global_frame;

    if (!m_active || !m_node || !m_move_group_interface) {
        return empty;
    }

    if (cancel_checker && cancel_checker()) {
        return empty;
    }

    if (!validatePose(goal_in)) {
        return empty;
    }

    geometry_msgs::msg::PoseStamped goal = goal_in;

    try {
        if (m_tf) {
            const auto timeout = tf2::durationFromSec(m_transform_tolerance_s);
            if (!goal.header.frame_id.empty() && goal.header.frame_id != m_global_frame) {
                goal = m_tf->transform(goal, m_global_frame, timeout);
            }
        }
    } catch (const tf2::TransformException&) {
        return empty;
    }

    if (cancel_checker && cancel_checker()) {
        return empty;
    }

    const auto poses = m_move_group_interface->plan(goal, cancel_checker);
    if (poses.empty()) {
        return empty;
    }

    return toPath(poses, m_global_frame);
}

} // namespace nav3d_planner_plugin_moveit

PLUGINLIB_EXPORT_CLASS(nav3d_planner_plugin_moveit::MoveItGlobalPlanner, nav3d_core::GlobalPlanner)