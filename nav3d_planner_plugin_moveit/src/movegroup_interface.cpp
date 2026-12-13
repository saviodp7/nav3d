#include "nav3d_planner_plugin_moveit/movegroup_interface.hpp"

#include "tf2/LinearMath/Quaternion.h"
#include "tf2/utils.hpp"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"
#include "tf2_ros/create_timer_ros.h"
#include "trajectory_msgs/msg/multi_dof_joint_trajectory.hpp"

#include <cmath>
#include <future>
#include <stdexcept>
#include <utility>

namespace nav3d_planner_plugin_moveit {

MoveGroupInterface::MoveGroupInterface(rclcpp_lifecycle::LifecycleNode::SharedPtr parent, std::string planning_group)
    : m_parent(std::move(parent)), m_planning_group(std::move(planning_group)) {
    if (!m_parent) {
        throw std::runtime_error("MoveGroupInterface: parent node is null");
    }

    rclcpp::NodeOptions opts;
    opts.context(m_parent->get_node_base_interface()->get_context());

    m_node =
        std::make_shared<rclcpp::Node>(m_parent->get_name() + std::string("_moveit"), m_parent->get_namespace(), opts);

    m_logger = m_node->get_logger();

    if (m_parent->has_parameter("use_sim_time")) {
        const bool use_sim = m_parent->get_parameter("use_sim_time").as_bool();
        if (!m_node->has_parameter("use_sim_time")) {
            m_node->declare_parameter("use_sim_time", use_sim);
        } else {
            m_node->set_parameter(rclcpp::Parameter("use_sim_time", use_sim));
        }
    }

    startExecutor();

    m_move_group = std::make_unique<moveit::planning_interface::MoveGroupInterface>(m_node, m_planning_group);
    m_move_group->startStateMonitor();
    m_move_group->setPlanningTime(m_planning_time_s);
    m_move_group->setNumPlanningAttempts(m_planning_attempts);
}

MoveGroupInterface::~MoveGroupInterface() {
    m_move_group.reset();
    stopExecutor();
    m_node.reset();
    m_parent.reset();
}

void MoveGroupInterface::startExecutor() {
    m_executor = std::make_unique<rclcpp::executors::SingleThreadedExecutor>();
    m_executor->add_node(m_node);
    m_spin_thread = std::thread([this]() { m_executor->spin(); });
}

void MoveGroupInterface::stopExecutor() {
    if (m_executor) {
        m_executor->cancel();
    }
    if (m_spin_thread.joinable()) {
        m_spin_thread.join();
    }
    if (m_executor && m_node) {
        m_executor->remove_node(m_node);
    }
    m_executor.reset();
}

void MoveGroupInterface::setWorkspaceConstraints(double min_x, double min_y, double min_z, double max_x, double max_y,
                                                 double max_z) {
    m_move_group->setWorkspace(min_x, min_y, min_z, max_x, max_y, max_z);
}

void MoveGroupInterface::setPlanningParameters(double planning_time_s, int attempts) {
    m_planning_time_s = planning_time_s;
    m_planning_attempts = attempts;
    m_move_group->setPlanningTime(m_planning_time_s);
    m_move_group->setNumPlanningAttempts(m_planning_attempts);
}

void MoveGroupInterface::setPlannerIds(std::string pipeline_id, std::string planner_id) {
    m_pipeline_id = std::move(pipeline_id);
    m_planner_id = std::move(planner_id);

    if (!m_planner_id.empty()) {
        m_move_group->setPlannerId(m_planner_id);
    }
}

void MoveGroupInterface::setYawMode(YawMode mode, double fixed_yaw_rad) {
    m_yaw_mode = mode;
    m_fixed_yaw_rad = fixed_yaw_rad;
}

void MoveGroupInterface::setStateValidityServiceName(std::string service_name) {
    m_state_validity_service_name = std::move(service_name);
    m_state_validity_client.reset();

    if (!m_state_validity_service_name.empty()) {
        m_state_validity_client =
            m_node->create_client<moveit_msgs::srv::GetStateValidity>(m_state_validity_service_name);
    }
}

bool MoveGroupInterface::isPoseValid(const geometry_msgs::msg::PoseStamped& pose, std::chrono::milliseconds timeout) {
    if (!m_state_validity_client) {
        setStateValidityServiceName(m_state_validity_service_name);
    }

    if (!m_state_validity_client) {
        return true;
    }

    if (!m_state_validity_client->wait_for_service(timeout)) {
        return true;
    }

    auto request = std::make_shared<moveit_msgs::srv::GetStateValidity::Request>();
    request->group_name = m_planning_group;
    request->robot_state.is_diff = true;

    sensor_msgs::msg::JointState js;
    js.header.stamp = m_node->now();
    js.name = {
        "virtual_joint/trans_x", "virtual_joint/trans_y", "virtual_joint/trans_z", "virtual_joint/rot_x",
        "virtual_joint/rot_y",   "virtual_joint/rot_z",   "virtual_joint/rot_w",
    };
    js.position = {
        pose.pose.position.x,    pose.pose.position.y,    pose.pose.position.z,    pose.pose.orientation.x,
        pose.pose.orientation.y, pose.pose.orientation.z, pose.pose.orientation.w,
    };

    request->robot_state.joint_state = std::move(js);

    auto future = m_state_validity_client->async_send_request(request);

    if (future.wait_for(timeout) != std::future_status::ready) {
        return true;
    }

    try {
        const auto response = future.get();
        return response ? response->valid : true;
    } catch (...) {
        return true;
    }
}

std::vector<geometry_msgs::msg::PoseStamped> MoveGroupInterface::plan(const geometry_msgs::msg::PoseStamped& goal,
                                                                      const std::function<bool()>& cancel_checker) {
    if (cancel_checker && cancel_checker()) {
        return {};
    }

    std::map<std::string, double> goal_joints;
    const std::string p = "virtual_joint/";
    goal_joints[p + "trans_x"] = goal.pose.position.x;
    goal_joints[p + "trans_y"] = goal.pose.position.y;
    goal_joints[p + "trans_z"] = goal.pose.position.z;
    goal_joints[p + "rot_x"] = goal.pose.orientation.x;
    goal_joints[p + "rot_y"] = goal.pose.orientation.y;
    goal_joints[p + "rot_z"] = goal.pose.orientation.z;
    goal_joints[p + "rot_w"] = goal.pose.orientation.w;

    m_move_group->setGoalJointTolerance(0.0);
    m_move_group->setJointValueTarget(goal_joints);

    moveit::planning_interface::MoveGroupInterface::Plan plan;
    const auto result = m_move_group->plan(plan);

    if (cancel_checker && cancel_checker()) {
        return {};
    }

    if (result != moveit::core::MoveItErrorCode::SUCCESS) {
        return {};
    }

    const auto& traj = plan.trajectory.multi_dof_joint_trajectory;
    const auto& points = traj.points;
    if (points.empty()) {
        return {};
    }

    std::vector<geometry_msgs::msg::PoseStamped> poses;
    poses.reserve(points.size());

    const auto frame_id = goal.header.frame_id.empty() ? m_move_group->getPlanningFrame() : goal.header.frame_id;

    const auto stamp = m_node->now();

    for (const auto& pt : points) {
        if (cancel_checker && cancel_checker()) {
            return {};
        }

        if (pt.transforms.empty()) {
            continue;
        }

        const auto& t = pt.transforms[0];

        geometry_msgs::msg::PoseStamped ps;
        ps.header.stamp = stamp;
        ps.header.frame_id = frame_id;

        ps.pose.position.x = t.translation.x;
        ps.pose.position.y = t.translation.y;
        ps.pose.position.z = t.translation.z;

        ps.pose.orientation.x = t.rotation.x;
        ps.pose.orientation.y = t.rotation.y;
        ps.pose.orientation.z = t.rotation.z;
        ps.pose.orientation.w = t.rotation.w;

        poses.push_back(ps);
    }

    applyYaw(poses, tf2::getYaw(goal.pose.orientation));
    return poses;
}

void MoveGroupInterface::applyYaw(std::vector<geometry_msgs::msg::PoseStamped>& poses, double goal_yaw_rad) const {
    if (poses.empty() || m_yaw_mode == YawMode::Keep) {
        return;
    }

    if (m_yaw_mode == YawMode::Fixed) {
        const auto q = quaternionFromYaw(m_fixed_yaw_rad);
        for (auto& p : poses) {
            p.pose.orientation = q;
        }
        return;
    }

    for (size_t i = 0; i + 1 < poses.size(); ++i) {
        const double yaw = computeDirectionalYaw(poses[i], poses[i + 1]);
        poses[i].pose.orientation = quaternionFromYaw(yaw);
    }

    poses.back().pose.orientation = quaternionFromYaw(goal_yaw_rad);
}

double MoveGroupInterface::computeDirectionalYaw(const geometry_msgs::msg::PoseStamped& a,
                                                 const geometry_msgs::msg::PoseStamped& b) {
    const double dx = b.pose.position.x - a.pose.position.x;
    const double dy = b.pose.position.y - a.pose.position.y;

    if (std::hypot(dx, dy) < 1e-3) {
        return 0.0;
    }

    return std::atan2(dy, dx);
}

geometry_msgs::msg::Quaternion MoveGroupInterface::quaternionFromYaw(double yaw) {
    tf2::Quaternion q;
    q.setRPY(0.0, 0.0, yaw);
    q.normalize();
    return tf2::toMsg(q);
}

} // namespace nav3d_planner_plugin_moveit
