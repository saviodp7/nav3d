#include "nav3d_controller/controller_server.hpp"

#include "nav3d_core/controller_exceptions.hpp"
#include "nav3d_util/node_utils.hpp"
#include "rcl/time.h"
#include "tf2_ros/create_timer_ros.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <functional>
#include <memory>
#include <optional>
#include <string>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <utility>
#include <vector>

using namespace std::chrono_literals;
using nav3d_util::declare_parameter_if_not_declared;

namespace {

rclcpp::NodeOptions withAutoDeclaredParams(const rclcpp::NodeOptions& in) {
    auto out = in;
    out.automatically_declare_parameters_from_overrides(true);
    return out;
}

} // namespace

namespace nav3d_controller {

ControllerServer::ControllerServer(const rclcpp::NodeOptions& options)
    : nav3d_util::LifecycleNode("controller_server", "", withAutoDeclaredParams(options)) {
    declare_parameter_if_not_declared(this, "controller_frequency_hz", rclcpp::ParameterValue(50.0));
    declare_parameter_if_not_declared(this, "waypoint_topic", rclcpp::ParameterValue(std::string("uav/waypoint")));

    declare_parameter_if_not_declared(this, "global_frame", rclcpp::ParameterValue(std::string("map")));
    declare_parameter_if_not_declared(this, "control_frame", rclcpp::ParameterValue(std::string("odom")));
    declare_parameter_if_not_declared(this, "robot_base_frame", rclcpp::ParameterValue(std::string("base_link")));
    declare_parameter_if_not_declared(this, "transform_tolerance_s", rclcpp::ParameterValue(0.1));

    declare_parameter_if_not_declared(this, "xyz_goal_tolerance_m", rclcpp::ParameterValue(0.1));
    declare_parameter_if_not_declared(this, "yaw_goal_tolerance_deg", rclcpp::ParameterValue(5.0));

    declare_parameter_if_not_declared(this, "speed_limit_topic", rclcpp::ParameterValue(std::string("speed_limit")));
    declare_parameter_if_not_declared(this, "default_speed_limit_mps", rclcpp::ParameterValue(0.3));

    declare_parameter_if_not_declared(this, "slowdown_distance_m", rclcpp::ParameterValue(0.3));
    declare_parameter_if_not_declared(this, "min_speed_mps", rclcpp::ParameterValue(0.0));
}

ControllerServer::~ControllerServer() = default;

nav3d_util::CallbackReturn ControllerServer::on_configure(const rclcpp_lifecycle::State& state) {
    (void)state;

    m_controller_frequency_hz = get_parameter("controller_frequency_hz").as_double();
    m_waypoint_topic = get_parameter("waypoint_topic").as_string();

    m_global_frame = get_parameter("global_frame").as_string();
    m_control_frame = get_parameter("control_frame").as_string();
    m_robot_base_frame = get_parameter("robot_base_frame").as_string();
    m_transform_tolerance_s = get_parameter("transform_tolerance_s").as_double();
    if (m_control_frame.empty()) {
        RCLCPP_ERROR(get_logger(), "control_frame must be nonempty");
        return nav3d_util::CallbackReturn::FAILURE;
    }

    m_xyz_goal_tolerance_m = get_parameter("xyz_goal_tolerance_m").as_double();
    m_yaw_goal_tolerance_rad = angles::from_degrees(get_parameter("yaw_goal_tolerance_deg").as_double());

    m_default_speed_limit_mps = get_parameter("default_speed_limit_mps").as_double();
    m_speed_limit = m_default_speed_limit_mps;

    m_slowdown_distance_m = get_parameter("slowdown_distance_m").as_double();
    m_min_speed_mps = get_parameter("min_speed_mps").as_double();

    std::string speed_limit_topic = get_parameter("speed_limit_topic").as_string();

    auto qos = rclcpp::QoS(rclcpp::KeepLast(1)).best_effort().durability_volatile();
    m_waypoint_pub = create_publisher<nav3d_msgs::msg::TrajectoryPoint>(m_waypoint_topic, qos);

    m_tf_buffer = std::make_shared<tf2_ros::Buffer>(get_clock());
    auto timer_interface =
        std::make_shared<tf2_ros::CreateTimerROS>(get_node_base_interface(), get_node_timers_interface());
    m_tf_buffer->setCreateTimerInterface(timer_interface);
    m_tf_buffer->setUsingDedicatedThread(true);
    m_tf_listener = std::make_shared<tf2_ros::TransformListener>(*m_tf_buffer, this, false);

    try {
        rcl_action_server_options_t server_options = rcl_action_server_get_default_options();

        m_action_server = std::make_unique<ActionServer>(shared_from_this(), "follow_path",
                                                         std::bind(&ControllerServer::computeControl, this), nullptr,
                                                         std::chrono::milliseconds(500), true, server_options);
    } catch (const std::exception& e) {
        RCLCPP_ERROR(get_logger(), "Error creating follow_path action server: %s", e.what());
        on_cleanup(state);
        return nav3d_util::CallbackReturn::FAILURE;
    }

    m_speed_limit_sub = create_subscription<nav3d_msgs::msg::SpeedLimit>(
        speed_limit_topic, rclcpp::QoS(10),
        std::bind(&ControllerServer::speedLimitCallback, this, std::placeholders::_1));

    m_current_path.clear();
    m_current_waypoint_index = 0;

    return nav3d_util::CallbackReturn::SUCCESS;
}

nav3d_util::CallbackReturn ControllerServer::on_activate(const rclcpp_lifecycle::State&) {
    m_action_server->activate();
    createBond();
    return nav3d_util::CallbackReturn::SUCCESS;
}

nav3d_util::CallbackReturn ControllerServer::on_deactivate(const rclcpp_lifecycle::State&) {
    m_action_server->deactivate();
    destroyBond();
    return nav3d_util::CallbackReturn::SUCCESS;
}

nav3d_util::CallbackReturn ControllerServer::on_cleanup(const rclcpp_lifecycle::State&) {
    m_action_server.reset();
    m_waypoint_pub.reset();
    m_speed_limit_sub.reset();
    m_tf_listener.reset();
    m_tf_buffer.reset();

    m_current_path.clear();
    m_current_waypoint_index = 0;

    return nav3d_util::CallbackReturn::SUCCESS;
}

nav3d_util::CallbackReturn ControllerServer::on_shutdown(const rclcpp_lifecycle::State&) {
    return nav3d_util::CallbackReturn::SUCCESS;
}

void ControllerServer::computeControl() {
    try {
        auto goal = m_action_server->get_current_goal();
        if (!goal) {
            m_action_server->terminate_all();
            return;
        }

        generateTimedTrajectory(goal->path);

        m_last_valid_cmd_time = now();
        rclcpp::WallRate loop_rate(m_controller_frequency_hz);

        while (rclcpp::ok()) {
            const auto start_time = now();

            if (!m_action_server || !m_action_server->is_server_active()) {
                return;
            }

            if (m_action_server->is_cancel_requested()) {
                m_action_server->terminate_all();
                return;
            }

            if (m_action_server->is_preempt_requested()) {
                m_action_server->accept_pending_goal();
                goal = m_action_server->get_current_goal();
                if (!goal) {
                    m_action_server->terminate_all();
                    return;
                }

                m_current_path.clear();
                m_current_waypoint_index = 0;
                generateTimedTrajectory(goal->path);
                m_last_valid_cmd_time = now();
            }

            auto cmd = getCurrentCommand();
            if (cmd.has_value()) {
                cmd->velocity_valid = true;
                cmd->acceleration_valid = false;
                transformCommandToControlFrame(*cmd);
                cmd->header.stamp = now();
                cmd->header.frame_id = m_control_frame;
                m_waypoint_pub->publish(*cmd);
            }

            if (isGoalReached()) {
                m_current_path.clear();
                m_current_waypoint_index = 0;
                m_action_server->succeeded_current();
                return;
            }

            const auto cycle = now() - start_time;
            if (!loop_rate.sleep()) {
                const double hz = cycle.seconds() > 0.0 ? 1.0 / cycle.seconds() : 0.0;
                RCLCPP_WARN(get_logger(), "Control loop missed rate %.4f Hz (current ~ %.4f Hz).",
                            m_controller_frequency_hz, hz);
            }
        }

        m_action_server->terminate_all();
        return;

    } catch (nav3d_core::ControllerTFError& e) {
        auto result = std::make_shared<Action::Result>();
        result->error_code = Action::Result::TF_ERROR;
        result->error_msg = e.what();
        m_action_server->terminate_current(result);
        return;
    } catch (nav3d_core::PatienceExceeded& e) {
        auto result = std::make_shared<Action::Result>();
        result->error_code = Action::Result::PATIENCE_EXCEEDED;
        result->error_msg = e.what();
        m_action_server->terminate_current(result);
        return;
    } catch (nav3d_core::InvalidPath& e) {
        auto result = std::make_shared<Action::Result>();
        result->error_code = Action::Result::INVALID_PATH;
        result->error_msg = e.what();
        m_action_server->terminate_current(result);
        return;
    } catch (nav3d_core::ControllerTimedOut& e) {
        auto result = std::make_shared<Action::Result>();
        result->error_code = Action::Result::CONTROLLER_TIMED_OUT;
        result->error_msg = e.what();
        m_action_server->terminate_current(result);
        return;
    } catch (nav3d_core::ControllerException& e) {
        auto result = std::make_shared<Action::Result>();
        result->error_code = Action::Result::UNKNOWN;
        result->error_msg = e.what();
        m_action_server->terminate_current(result);
        return;
    } catch (std::exception& e) {
        auto result = std::make_shared<Action::Result>();
        result->error_code = Action::Result::UNKNOWN;
        result->error_msg = e.what();
        m_action_server->terminate_current(result);
        return;
    }
}

void ControllerServer::generateTimedTrajectory(const nav_msgs::msg::Path& path) {
    if (path.poses.empty()) {
        throw nav3d_core::InvalidPath("Path is empty.");
    }
    if (path.header.frame_id != m_global_frame) {
        throw nav3d_core::InvalidPath("Path frame must be " + m_global_frame + ", got " + path.header.frame_id);
    }

    m_current_path.clear();
    m_current_waypoint_index = 0;
    m_current_path.reserve(path.poses.size());

    auto poses = path.poses;

    const rclcpp::Time start_time = now() + rclcpp::Duration::from_seconds(0.1);

    double accumulated_time = 0.0;
    const double v = std::max(1e-3, getSpeedLimit());

    poses[0].header.stamp = start_time;
    m_current_path.emplace_back(start_time, poses[0]);

    for (size_t i = 1; i < poses.size(); ++i) {
        const auto& p0 = poses[i - 1].pose.position;
        const auto& p1 = poses[i].pose.position;

        const double dx = p1.x - p0.x;
        const double dy = p1.y - p0.y;
        const double dz = p1.z - p0.z;
        const double dist = std::sqrt(dx * dx + dy * dy + dz * dz);

        double dt = dist / v;
        dt = std::max(dt, 0.01);
        accumulated_time += dt;

        const rclcpp::Time t = start_time + rclcpp::Duration::from_seconds(accumulated_time);
        poses[i].header.stamp = t;
        m_current_path.emplace_back(t, poses[i]);
    }
}

std::optional<nav3d_msgs::msg::TrajectoryPoint> ControllerServer::getCurrentCommand() {
    if (m_current_path.size() < 1) {
        return std::nullopt;
    }

    const rclcpp::Time tnow = now();

    if (tnow <= m_current_path.front().first) {
        nav3d_msgs::msg::TrajectoryPoint out;
        out.pose = m_current_path.front().second.pose;
        out.velocity = geometry_msgs::msg::Twist{};
        return out;
    }

    if (tnow >= m_current_path.back().first || m_current_path.size() == 1) {
        nav3d_msgs::msg::TrajectoryPoint out;
        out.pose = m_current_path.back().second.pose;
        out.velocity = geometry_msgs::msg::Twist{};
        return out;
    }

    while (m_current_waypoint_index + 1 < m_current_path.size() &&
           tnow > m_current_path[m_current_waypoint_index + 1].first) {
        ++m_current_waypoint_index;
    }

    const auto& a = m_current_path[m_current_waypoint_index];
    const auto& b = m_current_path[m_current_waypoint_index + 1];

    const double dt = (b.first - a.first).seconds();
    const double alpha = std::clamp((tnow - a.first).seconds() / std::max(1e-6, dt), 0.0, 1.0);

    const auto& p0 = a.second.pose.position;
    const auto& p1 = b.second.pose.position;

    geometry_msgs::msg::Pose pose;
    pose.position.x = p0.x + alpha * (p1.x - p0.x);
    pose.position.y = p0.y + alpha * (p1.y - p0.y);
    pose.position.z = p0.z + alpha * (p1.z - p0.z);

    tf2::Quaternion q0, q1;
    tf2::fromMsg(a.second.pose.orientation, q0);
    tf2::fromMsg(b.second.pose.orientation, q1);
    tf2::Quaternion q = q0.slerp(q1, alpha);
    q.normalize();
    pose.orientation = tf2::toMsg(q);

    geometry_msgs::msg::Twist tw;
    tw.linear.x = (p1.x - p0.x) / std::max(1e-6, dt);
    tw.linear.y = (p1.y - p0.y) / std::max(1e-6, dt);
    tw.linear.z = (p1.z - p0.z) / std::max(1e-6, dt);

    const double yaw0 = tf2::getYaw(a.second.pose.orientation);
    const double yaw1 = tf2::getYaw(b.second.pose.orientation);
    const double dyaw = angles::shortest_angular_distance(yaw0, yaw1);
    tw.angular.z = dyaw / std::max(1e-6, dt);

    const auto& goal = m_current_path.back().second.pose.position;
    const double dxg = goal.x - pose.position.x;
    const double dyg = goal.y - pose.position.y;
    const double dzg = goal.z - pose.position.z;
    const double dist_to_goal = std::sqrt(dxg * dxg + dyg * dyg + dzg * dzg);

    const double dslow = std::max(1e-3, m_slowdown_distance_m);
    const double scale = std::clamp(dist_to_goal / dslow, 0.0, 1.0);

    tw.linear.x *= scale;
    tw.linear.y *= scale;
    tw.linear.z *= scale;
    tw.angular.z *= scale;

    if (dist_to_goal <= m_xyz_goal_tolerance_m) {
        tw.linear.x = 0.0;
        tw.linear.y = 0.0;
        tw.linear.z = 0.0;
        tw.angular.z = 0.0;
    } else if (m_min_speed_mps > 0.0) {
        const double vmag =
            std::sqrt(tw.linear.x * tw.linear.x + tw.linear.y * tw.linear.y + tw.linear.z * tw.linear.z);
        if (vmag > 1e-6 && vmag < m_min_speed_mps) {
            const double k = m_min_speed_mps / vmag;
            tw.linear.x *= k;
            tw.linear.y *= k;
            tw.linear.z *= k;
        }
    }

    nav3d_msgs::msg::TrajectoryPoint out;
    out.pose = pose;
    out.velocity = tw;
    return out;
}

void ControllerServer::transformCommandToControlFrame(nav3d_msgs::msg::TrajectoryPoint& command) {
    tf2::Transform transform;
    if (!nav3d_util::getTransform(m_global_frame, m_control_frame, tf2::durationFromSec(m_transform_tolerance_s),
                                  m_tf_buffer, transform)) {
        throw nav3d_core::ControllerTFError("Unable to transform command from " + m_global_frame + " to " +
                                            m_control_frame);
    }

    const tf2::Vector3 position(command.pose.position.x, command.pose.position.y, command.pose.position.z);
    const tf2::Vector3 transformed_position = transform * position;
    command.pose.position.x = transformed_position.x();
    command.pose.position.y = transformed_position.y();
    command.pose.position.z = transformed_position.z();

    tf2::Quaternion orientation;
    tf2::fromMsg(command.pose.orientation, orientation);
    command.pose.orientation = tf2::toMsg(transform.getRotation() * orientation);

    const auto rotate_vector = [&transform](geometry_msgs::msg::Vector3& vector) {
        const tf2::Vector3 original(vector.x, vector.y, vector.z);
        const tf2::Vector3 rotated = transform.getBasis() * original;
        vector.x = rotated.x();
        vector.y = rotated.y();
        vector.z = rotated.z();
    };
    if (command.velocity_valid) {
        rotate_vector(command.velocity.linear);
        rotate_vector(command.velocity.angular);
    }
    if (command.acceleration_valid) {
        rotate_vector(command.acceleration.linear);
        rotate_vector(command.acceleration.angular);
    }
}

bool ControllerServer::isGoalReached() {
    if (!m_tf_buffer) {
        return false;
    }
    if (m_current_path.empty()) {
        return false;
    }

    geometry_msgs::msg::PoseStamped current_pose;
    if (!nav3d_util::getCurrentPose(current_pose, *m_tf_buffer, m_global_frame, m_robot_base_frame,
                                    m_transform_tolerance_s)) {
        return false;
    }

    const auto& goal_pose = m_current_path.back().second.pose;
    const auto& cur_pose = current_pose.pose;

    const double dx = cur_pose.position.x - goal_pose.position.x;
    const double dy = cur_pose.position.y - goal_pose.position.y;
    const double dz = cur_pose.position.z - goal_pose.position.z;
    const double dist = std::sqrt(dx * dx + dy * dy + dz * dz);

    if (dist > m_xyz_goal_tolerance_m) {
        return false;
    }

    const double cur_yaw = tf2::getYaw(cur_pose.orientation);
    const double goal_yaw = tf2::getYaw(goal_pose.orientation);
    const double dyaw = angles::shortest_angular_distance(cur_yaw, goal_yaw);

    return std::fabs(dyaw) <= m_yaw_goal_tolerance_rad;
}

void ControllerServer::speedLimitCallback(const nav3d_msgs::msg::SpeedLimit::SharedPtr msg) {
    if (msg->speed_limit > 0.0) {
        m_speed_limit = msg->speed_limit;
    } else {
        m_speed_limit = m_default_speed_limit_mps;
    }
}

} // namespace nav3d_controller

#include "rclcpp_components/register_node_macro.hpp"

RCLCPP_COMPONENTS_REGISTER_NODE(nav3d_controller::ControllerServer)
