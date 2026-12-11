#include "nav3d_behaviors/plugins/takeoff.hpp"

#include "nav3d_util/node_utils.hpp"
#include "nav3d_util/time_utils.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "tf2/LinearMath/Quaternion.h"
#include "tf2/utils.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <functional>
#include <memory>
#include <stdexcept>
#include <string>

namespace nav3d_behaviors {

bool Takeoff::canStabilizeInFlight(const VehicleState& state) {
    return state.ground_state == VehicleState::IN_AIR && state.arming_state == VehicleState::ARMED &&
           state.control_state == VehicleState::PX4_CONTROL && state.failsafe_state == VehicleState::FAILSAFE_INACTIVE;
}

bool Takeoff::hasOffboardControl(const VehicleState& state) {
    return state.arming_state == VehicleState::ARMED && state.control_state == VehicleState::PX4_CONTROL;
}

bool Takeoff::validOdomPose(const nav_msgs::msg::Odometry& odom, const std::string& frame) {
    const auto& p = odom.pose.pose.position;
    const auto& q = odom.pose.pose.orientation;
    const double norm_squared = q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w;
    return odom.header.frame_id == frame && std::isfinite(p.x) && std::isfinite(p.y) && std::isfinite(p.z) &&
           std::isfinite(q.x) && std::isfinite(q.y) && std::isfinite(q.z) && std::isfinite(q.w) &&
           std::isfinite(norm_squared) && norm_squared > 1e-12;
}

double Takeoff::poseYaw(const geometry_msgs::msg::Pose& pose) {
    const auto& q = pose.orientation;
    tf2::Quaternion orientation(q.x, q.y, q.z, q.w);
    orientation.normalize();
    return tf2::getYaw(orientation);
}

geometry_msgs::msg::Pose Takeoff::yawOnlyPose(geometry_msgs::msg::Pose pose) {
    tf2::Quaternion heading;
    heading.setRPY(0.0, 0.0, poseYaw(pose));
    pose.orientation.x = heading.x();
    pose.orientation.y = heading.y();
    pose.orientation.z = heading.z();
    pose.orientation.w = heading.w();
    return pose;
}

void Takeoff::configure(const rclcpp_lifecycle::LifecycleNode::WeakPtr& parent, const std::string& name,
                        std::shared_ptr<tf2_ros::Buffer> /*tf*/) {
    auto node = parent.lock();
    if (!node) {
        throw std::runtime_error("Takeoff requires a live Behavior Server");
    }
    m_node = parent;

    nav3d_util::declare_parameter_if_not_declared(node.get(), name + ".control_frame",
                                                  rclcpp::ParameterValue(std::string("odom")));
    nav3d_util::declare_parameter_if_not_declared(node.get(), name + ".command_rate_hz", rclcpp::ParameterValue(50.0));
    nav3d_util::declare_parameter_if_not_declared(node.get(), name + ".max_vertical_speed_mps",
                                                  rclcpp::ParameterValue(0.5));
    nav3d_util::declare_parameter_if_not_declared(node.get(), name + ".max_vertical_acceleration_mps2",
                                                  rclcpp::ParameterValue(0.5));
    nav3d_util::declare_parameter_if_not_declared(node.get(), name + ".odom_timeout_s", rclcpp::ParameterValue(1.0));
    nav3d_util::declare_parameter_if_not_declared(node.get(), name + ".state_timeout_s", rclcpp::ParameterValue(1.5));
    nav3d_util::declare_parameter_if_not_declared(node.get(), name + ".preparation_timeout_s",
                                                  rclcpp::ParameterValue(8.0));

    const auto read_positive_parameter = [&](const std::string& key, double default_value) {
        const auto parameter_name = name + "." + key;
        nav3d_util::declare_parameter_if_not_declared(node.get(), parameter_name,
                                                      rclcpp::ParameterValue(default_value));
        const auto value = node->get_parameter(parameter_name).as_double();
        if (!std::isfinite(value) || value <= 0.0) {
            throw std::invalid_argument(parameter_name + " must be finite and positive");
        }
        return value;
    };
    m_height_tolerance_m = read_positive_parameter("height_tolerance_m", 0.05);
    m_max_horizontal_drift_m = read_positive_parameter("max_horizontal_drift_m", 0.10);
    m_max_yaw_error_rad = read_positive_parameter("max_yaw_error_rad", 0.15);
    m_vertical_speed_tolerance_mps = read_positive_parameter("vertical_speed_tolerance_mps", 0.10);
    m_stable_duration_s = read_positive_parameter("stable_duration_s", 1.0);
    m_stabilization_timeout_s = read_positive_parameter("stabilization_timeout_s", 5.0);
    m_liftoff_height_m = read_positive_parameter("liftoff_height_m", 0.05);
    m_liftoff_timeout_s = read_positive_parameter("liftoff_timeout_s", 10.0);
    m_tracking_margin_s = read_positive_parameter("tracking_margin_s", 10.0);
    if (m_liftoff_height_m >= MIN_HEIGHT_M) {
        throw std::invalid_argument(name + ".liftoff_height_m must be below the minimum takeoff height");
    }
    if (m_stabilization_timeout_s <= m_stable_duration_s) {
        throw std::invalid_argument(name + ".stabilization_timeout_s must be greater than stable_duration_s");
    }

    nav3d_util::declare_parameter_if_not_declared(node.get(), name + ".odom_topic",
                                                  rclcpp::ParameterValue(std::string("/odom")));
    nav3d_util::declare_parameter_if_not_declared(node.get(), name + ".state_topic",
                                                  rclcpp::ParameterValue(std::string("uav/state")));
    nav3d_util::declare_parameter_if_not_declared(node.get(), name + ".waypoint_topic",
                                                  rclcpp::ParameterValue(std::string("uav/waypoint")));

    m_control_frame = node->get_parameter(name + ".control_frame").as_string();
    m_command_rate_hz = node->get_parameter(name + ".command_rate_hz").as_double();
    m_max_vertical_speed_mps = node->get_parameter(name + ".max_vertical_speed_mps").as_double();
    m_max_vertical_acceleration_mps2 = node->get_parameter(name + ".max_vertical_acceleration_mps2").as_double();
    m_odom_timeout_s = node->get_parameter(name + ".odom_timeout_s").as_double();
    m_state_timeout_s = node->get_parameter(name + ".state_timeout_s").as_double();
    m_preparation_timeout_s = node->get_parameter(name + ".preparation_timeout_s").as_double();
    if (m_control_frame.empty() || !std::isfinite(m_command_rate_hz) || m_command_rate_hz <= 0.0 ||
        !std::isfinite(m_max_vertical_speed_mps) || m_max_vertical_speed_mps <= 0.0 ||
        !std::isfinite(m_max_vertical_acceleration_mps2) || m_max_vertical_acceleration_mps2 <= 0.0 ||
        !std::isfinite(m_odom_timeout_s) || m_odom_timeout_s <= 0.0 || !std::isfinite(m_state_timeout_s) ||
        m_state_timeout_s <= 0.0 || !std::isfinite(m_preparation_timeout_s) || m_preparation_timeout_s <= 0.0) {
        throw std::invalid_argument("Takeoff frame, motion limits and timing parameters must be valid and positive");
    }

    const auto odom_topic = node->get_parameter(name + ".odom_topic").as_string();
    const auto state_topic = node->get_parameter(name + ".state_topic").as_string();
    const auto waypoint_topic = node->get_parameter(name + ".waypoint_topic").as_string();
    if (odom_topic.empty() || state_topic.empty() || waypoint_topic.empty()) {
        throw std::invalid_argument("Takeoff topic names must be nonempty");
    }

    const auto sensor_qos = rclcpp::QoS(rclcpp::KeepLast(1)).best_effort().durability_volatile();
    m_odom_sub = node->create_subscription<nav_msgs::msg::Odometry>(
        odom_topic, sensor_qos, std::bind(&Takeoff::odomCallback, this, std::placeholders::_1));
    m_state_sub = node->create_subscription<nav3d_msgs::msg::VehicleState>(
        state_topic, rclcpp::QoS(rclcpp::KeepLast(1)).reliable().durability_volatile(),
        std::bind(&Takeoff::stateCallback, this, std::placeholders::_1));
    m_waypoint_pub = node->create_publisher<nav3d_msgs::msg::TrajectoryPoint>(waypoint_topic, sensor_qos);

    const auto period =
        std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::duration<double>(1.0 / m_command_rate_hz));
    if (period.count() == 0) {
        throw std::invalid_argument("Takeoff command rate is too high for the timer");
    }
    m_command_timer = node->create_wall_timer(period, std::bind(&Takeoff::commandTimerCallback, this));
    m_command_timer->cancel();

    m_action_server = rclcpp_action::create_server<Action>(
        node->get_node_base_interface(), node->get_node_clock_interface(), node->get_node_logging_interface(),
        node->get_node_waitables_interface(), name,
        std::bind(&Takeoff::handleGoal, this, std::placeholders::_1, std::placeholders::_2),
        std::bind(&Takeoff::handleCancel, this, std::placeholders::_1),
        std::bind(&Takeoff::handleAccepted, this, std::placeholders::_1));
}

void Takeoff::activate() {
    m_active = true;
    m_command_timer->reset();
}

void Takeoff::deactivate() {
    m_active = false;
    if (m_command_timer) {
        m_command_timer->cancel();
    }
    finishCurrentGoal(Action::Result::STATE_UNAVAILABLE, "Behavior Server deactivated during takeoff");
}

void Takeoff::cleanup() {
    deactivate();
    m_action_server.reset();
    m_command_timer.reset();
    m_waypoint_pub.reset();
    m_state_sub.reset();
    m_odom_sub.reset();
    m_odom.reset();
    m_state.reset();
    m_odom_received_at.reset();
    m_state_received_at.reset();
    m_node.reset();
}

rclcpp_action::GoalResponse Takeoff::handleGoal(const rclcpp_action::GoalUUID& /*uuid*/,
                                                std::shared_ptr<const Action::Goal> /*goal*/) {
    return m_active ? rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE : rclcpp_action::GoalResponse::REJECT;
}

rclcpp_action::CancelResponse Takeoff::handleCancel(const std::shared_ptr<GoalHandle> handle) {
    return m_goal_handle == handle && handle->is_active() ? rclcpp_action::CancelResponse::ACCEPT
                                                          : rclcpp_action::CancelResponse::REJECT;
}

void Takeoff::handleAccepted(const std::shared_ptr<GoalHandle> handle) {
    auto node = m_node.lock();
    if (!node || !m_active) {
        abortGoal(handle, Action::Result::STATE_UNAVAILABLE, "Behavior Server is inactive");
        return;
    }
    if (m_goal_handle && m_goal_handle->is_active()) {
        abortGoal(handle, Action::Result::VEHICLE_NOT_LANDED, "Another takeoff is already active");
        return;
    }

    float height = handle->get_goal()->height_m;
    if (!std::isfinite(height) || height < 0.0f) {
        abortGoal(handle, Action::Result::INVALID_HEIGHT, "height_m must be finite and nonnegative");
        return;
    }
    if (height < MIN_HEIGHT_M) {
        RCLCPP_WARN(node->get_logger(), "Takeoff height %.3f m is below the minimum; using %.2f m", height,
                    MIN_HEIGHT_M);
        height = MIN_HEIGHT_M;
    }

    const auto now = SteadyClock::now();
    if (auto failure = readinessFailure(now, true)) {
        abortGoal(handle, failure->code, failure->message);
        return;
    }

    m_initial_pose = yawOnlyPose(m_odom->pose.pose);
    m_height_m = height;
    m_goal_started_at = now;
    m_phase = Phase::PREPARING;
    m_goal_handle = handle;
    RCLCPP_INFO(node->get_logger(), "Preparing takeoff of %.2f m from odom z=%.2f m", m_height_m,
                m_initial_pose.position.z);
}

void Takeoff::odomCallback(const nav_msgs::msg::Odometry::SharedPtr odom) {
    if (!validOdomPose(*odom, m_control_frame)) {
        m_stable_since.reset();
        return;
    }
    const auto now = SteadyClock::now();
    if (m_phase == Phase::HOLDING_TARGET) {
        const bool previous_odom_is_recent =
            m_odom && m_odom_received_at && nav3d_util::seconds_between(*m_odom_received_at, now) < m_odom_timeout_s;
        bool stable = false;
        if (previous_odom_is_recent && m_state && m_state_received_at && canStabilizeInFlight(*m_state) &&
            nav3d_util::seconds_between(*m_state_received_at, now) < m_state_timeout_s) {
            const auto& stamp = odom->header.stamp;
            const auto& previous_stamp = m_odom->header.stamp;
            const double dt = static_cast<double>(stamp.sec) - previous_stamp.sec +
                              (static_cast<double>(stamp.nanosec) - previous_stamp.nanosec) * 1e-9;
            if (dt > 0.0 && dt < m_odom_timeout_s) {
                const double vertical_speed_mps = (odom->pose.pose.position.z - m_odom->pose.pose.position.z) / dt;
                stable = isWithinStabilizationTolerance(odom->pose.pose, vertical_speed_mps);
            }
        }
        if (!stable) {
            m_stable_since.reset();
        } else if (!m_stable_since) {
            m_stable_since = now;
        }
    }
    m_odom = odom;
    m_odom_received_at = now;
}

void Takeoff::stateCallback(const nav3d_msgs::msg::VehicleState::SharedPtr state) {
    const auto now = SteadyClock::now();
    if (!canStabilizeInFlight(*state) || !m_state_received_at ||
        nav3d_util::seconds_between(*m_state_received_at, now) >= m_state_timeout_s) {
        m_stable_since.reset();
    }
    m_state = state;
    m_state_received_at = now;
}

std::optional<Takeoff::Failure> Takeoff::readinessFailure(SteadyClock::time_point now, bool require_landed) const {
    if (!m_odom || !m_odom_received_at || nav3d_util::seconds_between(*m_odom_received_at, now) >= m_odom_timeout_s) {
        return Failure{Action::Result::STATE_UNAVAILABLE, "Fresh odometry in the control frame is unavailable"};
    }
    if (!m_state || !m_state_received_at ||
        nav3d_util::seconds_between(*m_state_received_at, now) >= m_state_timeout_s) {
        return Failure{Action::Result::STATE_UNAVAILABLE, "Fresh uav/state is unavailable"};
    }
    if (require_landed && m_state->ground_state == nav3d_msgs::msg::VehicleState::IN_AIR) {
        return Failure{Action::Result::VEHICLE_NOT_LANDED, "Vehicle is already in air"};
    }
    if (m_state->failsafe_state == nav3d_msgs::msg::VehicleState::FAILSAFE_ACTIVE) {
        return Failure{Action::Result::FAILSAFE_ACTIVE, "Vehicle failsafe is active"};
    }
    const bool known_arming = m_state->arming_state == nav3d_msgs::msg::VehicleState::DISARMED ||
                              m_state->arming_state == nav3d_msgs::msg::VehicleState::ARMED;
    const bool known_failsafe = m_state->failsafe_state == nav3d_msgs::msg::VehicleState::FAILSAFE_INACTIVE ||
                                m_state->failsafe_state == nav3d_msgs::msg::VehicleState::FAILSAFE_ACTIVE;
    const bool known_ground = m_state->ground_state == nav3d_msgs::msg::VehicleState::ON_GROUND ||
                              m_state->ground_state == nav3d_msgs::msg::VehicleState::IN_AIR;
    if (!known_ground || (require_landed && m_state->ground_state != nav3d_msgs::msg::VehicleState::ON_GROUND) ||
        !known_arming || !known_failsafe) {
        return Failure{Action::Result::STATE_UNAVAILABLE, "Vehicle ground, arming or failsafe state is unknown"};
    }
    return std::nullopt;
}

void Takeoff::abortGoal(const std::shared_ptr<GoalHandle>& handle, uint16_t code, const std::string& message) {
    if (!handle || !handle->is_active()) {
        return;
    }
    auto result = std::make_shared<Action::Result>();
    result->error_code = code;
    result->error_msg = message;
    handle->abort(result);
    if (auto node = m_node.lock()) {
        RCLCPP_WARN(node->get_logger(), "Takeoff aborted: %s", message.c_str());
    }
}

void Takeoff::finishCurrentGoal(uint16_t code, const std::string& message) {
    if (!m_goal_handle) {
        return;
    }
    auto result = std::make_shared<Action::Result>();
    result->error_code = code;
    result->error_msg = message;
    result->total_elapsed_time = rclcpp::Duration(SteadyClock::now() - m_goal_started_at);
    if (m_goal_handle->is_canceling()) {
        m_goal_handle->canceled(result);
    } else if (m_goal_handle->is_active()) {
        if (code == Action::Result::NONE) {
            m_goal_handle->succeed(result);
        } else {
            m_goal_handle->abort(result);
        }
    }
    if (code != Action::Result::NONE) {
        if (auto node = m_node.lock()) {
            RCLCPP_WARN(node->get_logger(), "Takeoff aborted: %s", message.c_str());
        }
    }
    m_goal_handle.reset();
    m_stable_since.reset();
    m_phase = Phase::PREPARING;
}

void Takeoff::beginAscent(SteadyClock::time_point now) {
    const double height = static_cast<double>(m_height_m);
    const double time_to_max_speed = m_max_vertical_speed_mps / m_max_vertical_acceleration_mps2;
    const double distance_to_max_speed = 0.5 * m_max_vertical_acceleration_mps2 * time_to_max_speed * time_to_max_speed;
    if (2.0 * distance_to_max_speed >= height) {
        m_acceleration_time_s = std::sqrt(height / m_max_vertical_acceleration_mps2);
        m_cruise_time_s = 0.0;
    } else {
        m_acceleration_time_s = time_to_max_speed;
        m_cruise_time_s = (height - 2.0 * distance_to_max_speed) / m_max_vertical_speed_mps;
    }
    m_peak_vertical_speed_mps = m_max_vertical_acceleration_mps2 * m_acceleration_time_s;
    m_acceleration_distance_m = 0.5 * m_max_vertical_acceleration_mps2 * m_acceleration_time_s * m_acceleration_time_s;
    m_ascent_duration_s = 2.0 * m_acceleration_time_s + m_cruise_time_s;
    m_ascent_started_at = now;
    m_liftoff_at.reset();
    m_phase = Phase::ASCENDING;
    if (auto node = m_node.lock()) {
        RCLCPP_INFO(node->get_logger(),
                    "Takeoff ascent started: target odom z=%.2f m, profile duration=%.2f s, liftoff timeout=%.1f s, "
                    "tracking timeout=%.1f s after liftoff",
                    m_initial_pose.position.z + height, m_ascent_duration_s, m_liftoff_timeout_s,
                    m_ascent_duration_s + m_tracking_margin_s);
    }
}

double Takeoff::ascentDistance(double elapsed_s) const {
    if (elapsed_s <= 0.0) {
        return 0.0;
    }
    if (elapsed_s >= m_ascent_duration_s) {
        return static_cast<double>(m_height_m);
    }
    if (elapsed_s < m_acceleration_time_s) {
        return 0.5 * m_max_vertical_acceleration_mps2 * elapsed_s * elapsed_s;
    }
    if (elapsed_s < m_acceleration_time_s + m_cruise_time_s) {
        return m_acceleration_distance_m + m_peak_vertical_speed_mps * (elapsed_s - m_acceleration_time_s);
    }
    const double deceleration_time = elapsed_s - m_acceleration_time_s - m_cruise_time_s;
    const double distance = m_acceleration_distance_m + m_peak_vertical_speed_mps * m_cruise_time_s +
                            m_peak_vertical_speed_mps * deceleration_time -
                            0.5 * m_max_vertical_acceleration_mps2 * deceleration_time * deceleration_time;
    return std::clamp(distance, 0.0, static_cast<double>(m_height_m));
}

bool Takeoff::isWithinStabilizationTolerance(const geometry_msgs::msg::Pose& pose, double vertical_speed_mps) const {
    const auto& initial = m_initial_pose.position;
    const double height_error = std::abs((pose.position.z - initial.z) - m_height_m);
    const double horizontal_drift = std::hypot(pose.position.x - initial.x, pose.position.y - initial.y);
    const double yaw_delta = poseYaw(pose) - poseYaw(m_initial_pose);
    const double yaw_error = std::abs(std::atan2(std::sin(yaw_delta), std::cos(yaw_delta)));
    return height_error <= m_height_tolerance_m && horizontal_drift <= m_max_horizontal_drift_m &&
           yaw_error <= m_max_yaw_error_rad && std::abs(vertical_speed_mps) <= m_vertical_speed_tolerance_mps;
}

void Takeoff::publishWaypoint(const geometry_msgs::msg::Pose& pose) {
    auto node = m_node.lock();
    if (!node) {
        return;
    }
    nav3d_msgs::msg::TrajectoryPoint waypoint;
    waypoint.header.stamp = node->now();
    waypoint.header.frame_id = m_control_frame;
    waypoint.pose = pose;
    waypoint.velocity_valid = false;
    waypoint.acceleration_valid = false;
    m_waypoint_pub->publish(waypoint);
}

void Takeoff::publishFeedback() {
    auto feedback = std::make_shared<Action::Feedback>();
    feedback->height_reached_m = static_cast<float>(m_odom->pose.pose.position.z - m_initial_pose.position.z);
    m_goal_handle->publish_feedback(feedback);
}

bool Takeoff::updateAscent(SteadyClock::time_point now) {
    const double elapsed_s = nav3d_util::seconds_between(m_ascent_started_at, now);
    const double climbed_m = m_odom->pose.pose.position.z - m_initial_pose.position.z;
    if (!m_liftoff_at && climbed_m >= m_liftoff_height_m) {
        m_liftoff_at = now;
        if (auto node = m_node.lock()) {
            RCLCPP_INFO(node->get_logger(), "Takeoff liftoff detected %.2f s after the first ascent waypoint",
                        elapsed_s);
        }
    }

    if (!m_liftoff_at) {
        if (elapsed_s >= m_liftoff_timeout_s) {
            finishCurrentGoal(Action::Result::LIFTOFF_TIMEOUT, "Vehicle did not lift off in time");
            return false;
        }
        return true;
    }

    const bool profile_finished = elapsed_s >= m_ascent_duration_s;
    const bool in_height_band = std::abs(climbed_m - static_cast<double>(m_height_m)) <= m_height_tolerance_m;
    if (profile_finished && in_height_band) {
        m_phase = Phase::HOLDING_TARGET;
        m_stabilization_started_at = now;
    } else if (nav3d_util::seconds_between(*m_liftoff_at, now) >= m_ascent_duration_s + m_tracking_margin_s) {
        finishCurrentGoal(Action::Result::ASCENT_TIMEOUT, "Vehicle did not reach the target height in time");
        return false;
    }
    return true;
}

void Takeoff::commandTimerCallback() {
    if (!m_active || !m_goal_handle) {
        return;
    }
    const auto now = SteadyClock::now();

    if (m_goal_handle->is_canceling()) {
        if (auto failure = readinessFailure(now, false)) {
            finishCurrentGoal(failure->code, failure->message);
            return;
        }
        if (!hasOffboardControl(*m_state)) {
            finishCurrentGoal(Action::Result::NONE, "Takeoff cancelled before Offboard control");
            return;
        }
        publishWaypoint(yawOnlyPose(m_odom->pose.pose));
        finishCurrentGoal(Action::Result::NONE, "Takeoff cancelled after sending the current pose");
        return;
    }

    if (auto failure = readinessFailure(now, m_phase == Phase::PREPARING)) {
        finishCurrentGoal(failure->code, failure->message);
        return;
    }

    if (m_phase == Phase::PREPARING) {
        if (nav3d_util::seconds_between(m_goal_started_at, now) >= m_preparation_timeout_s) {
            finishCurrentGoal(Action::Result::PREPARATION_TIMEOUT, "Timed out waiting for arming and Offboard control");
            return;
        }
        publishWaypoint(m_initial_pose);
        publishFeedback();
        if (hasOffboardControl(*m_state)) {
            beginAscent(now);
        }
        return;
    }

    if (!hasOffboardControl(*m_state)) {
        finishCurrentGoal(Action::Result::CONTROL_LOST, "Arming or Offboard control was lost during takeoff");
        return;
    }

    auto pose = m_initial_pose;
    if (m_phase == Phase::ASCENDING) {
        pose.position.z += ascentDistance(nav3d_util::seconds_between(m_ascent_started_at, now));
        if (!updateAscent(now)) {
            return;
        }
    } else {
        pose.position.z += static_cast<double>(m_height_m);
    }
    if (m_phase == Phase::HOLDING_TARGET &&
        nav3d_util::seconds_between(m_stabilization_started_at, now) >= m_stabilization_timeout_s) {
        finishCurrentGoal(Action::Result::STABILIZATION_TIMEOUT,
                          "Vehicle did not stabilize at the takeoff target in time");
        return;
    }
    publishWaypoint(pose);
    publishFeedback();
    if (m_phase == Phase::HOLDING_TARGET && m_stable_since &&
        nav3d_util::seconds_between(*m_stable_since, *m_odom_received_at) >= m_stable_duration_s) {
        finishCurrentGoal(Action::Result::NONE, "");
    }
}

} // namespace nav3d_behaviors

PLUGINLIB_EXPORT_CLASS(nav3d_behaviors::Takeoff, nav3d_core::Behavior)
