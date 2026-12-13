#include "nav3d_px4_adapter/nav3d_px4_adapter.hpp"

#include "nav3d_util/time_utils.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <stdexcept>
#include <tf2/utils.h>

using namespace std::chrono_literals;
using std::placeholders::_1;

namespace nav3d_px4_adapter {

static rclcpp::QoS px4Qos() {
    return rclcpp::QoS(1)
        .reliability(RMW_QOS_POLICY_RELIABILITY_BEST_EFFORT)
        .durability(RMW_QOS_POLICY_DURABILITY_VOLATILE)
        .history(RMW_QOS_POLICY_HISTORY_KEEP_LAST);
}

static bool fitsPx4Float(double value) {
    return std::isfinite(value) && std::fabs(value) <= std::numeric_limits<float>::max();
}

static bool isFiniteVector(const geometry_msgs::msg::Vector3& vector) {
    return fitsPx4Float(vector.x) && fitsPx4Float(vector.y) && fitsPx4Float(vector.z);
}

static bool isValidPose(const geometry_msgs::msg::Pose& pose) {
    const auto& position = pose.position;
    const auto& orientation = pose.orientation;
    const double quaternion_norm_squared = orientation.x * orientation.x + orientation.y * orientation.y +
                                           orientation.z * orientation.z + orientation.w * orientation.w;
    if (!fitsPx4Float(position.x) || !fitsPx4Float(position.y) || !fitsPx4Float(position.z) ||
        !std::isfinite(orientation.x) || !std::isfinite(orientation.y) || !std::isfinite(orientation.z) ||
        !std::isfinite(orientation.w) || !std::isfinite(quaternion_norm_squared) || quaternion_norm_squared <= 1e-12) {
        return false;
    }
    return true;
}

static bool isValidWaypoint(const nav3d_msgs::msg::TrajectoryPoint& waypoint) {
    if (!isValidPose(waypoint.pose)) {
        return false;
    }
    if (waypoint.velocity_valid &&
        (!isFiniteVector(waypoint.velocity.linear) || !isFiniteVector(waypoint.velocity.angular))) {
        return false;
    }
    if (waypoint.acceleration_valid &&
        (!isFiniteVector(waypoint.acceleration.linear) || !isFiniteVector(waypoint.acceleration.angular))) {
        return false;
    }
    return true;
}

Nav3dPx4Adapter::Nav3dPx4Adapter(const rclcpp::NodeOptions& options)
    : rclcpp::Node("nav3d_px4_adapter", options), m_logger(get_logger()) {
    m_control_rate_hz = declare_parameter<double>("control_rate_hz", 50.0);
    m_vehicle_state_rate_hz = declare_parameter<double>("vehicle_state_rate_hz", 2.0);
    m_vehicle_status_timeout_s = declare_parameter<double>("vehicle_status_timeout_s", 2.0);
    m_vehicle_land_detected_timeout_s = declare_parameter<double>("vehicle_land_detected_timeout_s", 2.0);
    m_waypoint_timeout_s = declare_parameter<double>("waypoint_timeout_s", 1.0);
    m_odom_timeout_s = declare_parameter<double>("odom_timeout_s", 1.0);
    m_offboard_warmup_s = declare_parameter<double>("offboard_warmup_s", 1.0);
    m_offboard_command_retry_s = declare_parameter<double>("offboard_command_retry_s", 1.0);
    m_offset_alpha = declare_parameter<double>("offset_alpha", 0.01);

    m_odom_topic = declare_parameter<std::string>("odom_topic", m_odom_topic);
    m_control_frame = declare_parameter<std::string>("control_frame", m_control_frame);
    m_waypoint_topic = declare_parameter<std::string>("waypoint_topic", m_waypoint_topic);
    m_vehicle_state_topic = declare_parameter<std::string>("vehicle_state_topic", m_vehicle_state_topic);

    if (m_control_frame.empty()) {
        throw std::invalid_argument("Control frame must be nonempty");
    }
    if (!std::isfinite(m_vehicle_state_rate_hz) || m_vehicle_state_rate_hz <= 0.0 ||
        !std::isfinite(m_vehicle_status_timeout_s) || m_vehicle_status_timeout_s <= 0.0 ||
        !std::isfinite(m_vehicle_land_detected_timeout_s) || m_vehicle_land_detected_timeout_s <= 0.0) {
        throw std::invalid_argument("Vehicle state rate and timeouts must be finite and positive");
    }
    if (!std::isfinite(m_control_rate_hz) || m_control_rate_hz <= 0.0 || !std::isfinite(m_waypoint_timeout_s) ||
        m_waypoint_timeout_s <= 0.0 || !std::isfinite(m_odom_timeout_s) || m_odom_timeout_s <= 0.0 ||
        !std::isfinite(m_offboard_warmup_s) || m_offboard_warmup_s < 0.0 ||
        !std::isfinite(m_offboard_command_retry_s) || m_offboard_command_retry_s <= 0.0) {
        throw std::invalid_argument(
            "Control rate and timeouts must be finite and positive; warmup must be nonnegative");
    }

    m_fmu_in_offboard_control_mode =
        declare_parameter<std::string>("fmu_in_offboard_control_mode", m_fmu_in_offboard_control_mode);
    m_fmu_in_traj_setpoint = declare_parameter<std::string>("fmu_in_traj_setpoint", m_fmu_in_traj_setpoint);
    m_fmu_in_vehicle_command = declare_parameter<std::string>("fmu_in_vehicle_command", m_fmu_in_vehicle_command);

    m_fmu_out_vehicle_status = declare_parameter<std::string>("fmu_out_vehicle_status", m_fmu_out_vehicle_status);
    m_fmu_out_vehicle_land_detected =
        declare_parameter<std::string>("fmu_out_vehicle_land_detected", m_fmu_out_vehicle_land_detected);
    m_fmu_out_vehicle_local_position =
        declare_parameter<std::string>("fmu_out_vehicle_local_position", m_fmu_out_vehicle_local_position);

    m_offboard_control_mode_pub =
        create_publisher<px4_msgs::msg::OffboardControlMode>(m_fmu_in_offboard_control_mode, px4Qos());
    m_traj_setpoint_pub = create_publisher<px4_msgs::msg::TrajectorySetpoint>(m_fmu_in_traj_setpoint, px4Qos());
    m_vehicle_cmd_pub = create_publisher<px4_msgs::msg::VehicleCommand>(m_fmu_in_vehicle_command, px4Qos());
    // Expire queued state before a delayed subscriber callback can treat it as newly received.
    const auto vehicle_state_qos =
        rclcpp::QoS(rclcpp::KeepLast(1)).reliable().durability_volatile().lifespan(rclcpp::Duration::from_seconds(1.5));
    m_vehicle_state_pub = create_publisher<nav3d_msgs::msg::VehicleState>(m_vehicle_state_topic, vehicle_state_qos);

    m_odometry_bridge = std::make_unique<VioOdometryBridge>(*this, m_control_frame);

    rmw_qos_profile_t odom_qos_profile = rmw_qos_profile_sensor_data;
    auto odom_qos = rclcpp::QoS(rclcpp::QoSInitialization(odom_qos_profile.history, 5), odom_qos_profile);
    m_odom_sub = create_subscription<nav_msgs::msg::Odometry>(m_odom_topic, odom_qos,
                                                              std::bind(&Nav3dPx4Adapter::odomCallback, this, _1));

    m_vehicle_local_pos_sub = create_subscription<px4_msgs::msg::VehicleLocalPosition>(
        m_fmu_out_vehicle_local_position, px4Qos(),
        std::bind(&Nav3dPx4Adapter::vehicleLocalPositionCallback, this, _1));

    m_vehicle_status_sub = create_subscription<px4_msgs::msg::VehicleStatus>(
        m_fmu_out_vehicle_status, px4Qos(), std::bind(&Nav3dPx4Adapter::vehicleStatusCallback, this, _1));

    m_vehicle_land_detected_sub = create_subscription<px4_msgs::msg::VehicleLandDetected>(
        m_fmu_out_vehicle_land_detected, px4Qos(), std::bind(&Nav3dPx4Adapter::vehicleLandDetectedCallback, this, _1));

    auto qos = rclcpp::QoS(rclcpp::KeepLast(1)).best_effort().durability_volatile();
    m_waypoint_sub = create_subscription<nav3d_msgs::msg::TrajectoryPoint>(
        m_waypoint_topic, qos, std::bind(&Nav3dPx4Adapter::waypointCallback, this, _1));

    const auto period = std::chrono::duration_cast<std::chrono::nanoseconds>(
        std::chrono::duration<double>(1.0 / std::max(1e-3, m_control_rate_hz)));
    m_timer = create_wall_timer(period, std::bind(&Nav3dPx4Adapter::timerCallback, this));
    const auto state_period = std::chrono::duration_cast<std::chrono::nanoseconds>(
        std::chrono::duration<double>(1.0 / m_vehicle_state_rate_hz));
    m_vehicle_state_timer = create_wall_timer(state_period, std::bind(&Nav3dPx4Adapter::publishVehicleState, this));
}

void Nav3dPx4Adapter::vehicleLocalPositionCallback(const px4_msgs::msg::VehicleLocalPosition::SharedPtr msg) {
    m_current_local_pos = msg;
}

void Nav3dPx4Adapter::vehicleStatusCallback(const px4_msgs::msg::VehicleStatus::SharedPtr msg) {
    m_vehicle_status = *msg;
    m_vehicle_status_received_at = std::chrono::steady_clock::now();
    switch (msg->arming_state) {
    case px4_msgs::msg::VehicleStatus::ARMING_STATE_DISARMED:
        m_vehicle_state.arming_state = nav3d_msgs::msg::VehicleState::DISARMED;
        break;
    case px4_msgs::msg::VehicleStatus::ARMING_STATE_ARMED:
        m_vehicle_state.arming_state = nav3d_msgs::msg::VehicleState::ARMED;
        break;
    default:
        m_vehicle_state.arming_state = nav3d_msgs::msg::VehicleState::ARMING_UNKNOWN;
        break;
    }
    m_vehicle_state.failsafe_state = msg->failsafe ? nav3d_msgs::msg::VehicleState::FAILSAFE_ACTIVE
                                                   : nav3d_msgs::msg::VehicleState::FAILSAFE_INACTIVE;
}

void Nav3dPx4Adapter::vehicleLandDetectedCallback(const px4_msgs::msg::VehicleLandDetected::SharedPtr msg) {
    const bool just_landed = m_vehicle_land_detected && !m_vehicle_land_detected->landed && msg->landed;
    m_vehicle_land_detected = *msg;
    m_vehicle_land_detected_received_at = std::chrono::steady_clock::now();
    m_vehicle_state.ground_state =
        msg->landed ? nav3d_msgs::msg::VehicleState::ON_GROUND : nav3d_msgs::msg::VehicleState::IN_AIR;
    if (just_landed) {
        resetControlSession();
    }
}

void Nav3dPx4Adapter::publishVehicleState() {
    const auto now = std::chrono::steady_clock::now();
    auto state = m_vehicle_state;
    state.header.stamp = get_clock()->now();
    state.control_state = nav3d_msgs::msg::VehicleState::CONTROL_UNKNOWN;

    if (!m_vehicle_status_received_at ||
        nav3d_util::seconds_between(*m_vehicle_status_received_at, now) >= m_vehicle_status_timeout_s) {
        state.arming_state = nav3d_msgs::msg::VehicleState::ARMING_UNKNOWN;
        state.failsafe_state = nav3d_msgs::msg::VehicleState::FAILSAFE_UNKNOWN;
    } else if (m_vehicle_status.nav_state == px4_msgs::msg::VehicleStatus::NAVIGATION_STATE_OFFBOARD) {
        state.control_state = nav3d_msgs::msg::VehicleState::PX4_CONTROL;
    }

    if (!m_vehicle_land_detected_received_at ||
        nav3d_util::seconds_between(*m_vehicle_land_detected_received_at, now) >= m_vehicle_land_detected_timeout_s) {
        state.ground_state = nav3d_msgs::msg::VehicleState::GROUND_UNKNOWN;
    }

    m_vehicle_state_pub->publish(state);
}

void Nav3dPx4Adapter::odomCallback(const nav_msgs::msg::Odometry::SharedPtr msg) {
    if (!isValidPose(msg->pose.pose)) {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "Ignoring odometry with invalid pose");
        return;
    }
    m_current_odom = msg;
    m_odom_received_at = std::chrono::steady_clock::now();
    m_odometry_bridge->publishOdometry(msg);
    updateOffset();
}

void Nav3dPx4Adapter::updateOffset() {
    if (!m_current_odom || !m_current_local_pos) {
        return;
    }
    if (!std::isfinite(m_current_local_pos->x) || !std::isfinite(m_current_local_pos->y) ||
        !std::isfinite(m_current_local_pos->z)) {
        return;
    }

    const double ned_from_odom_x = m_current_odom->pose.pose.position.y;
    const double ned_from_odom_y = m_current_odom->pose.pose.position.x;
    const double ned_from_odom_z = -m_current_odom->pose.pose.position.z;

    const double ned_px4_x = m_current_local_pos->x;
    const double ned_px4_y = m_current_local_pos->y;
    const double ned_px4_z = m_current_local_pos->z;

    const double ex = ned_px4_x - ned_from_odom_x;
    const double ey = ned_px4_y - ned_from_odom_y;
    const double ez = ned_px4_z - ned_from_odom_z;

    const double a = std::clamp(m_offset_alpha, 0.0, 1.0);
    m_odom_to_px4_offset.x = a * ex + (1.0 - a) * m_odom_to_px4_offset.x;
    m_odom_to_px4_offset.y = a * ey + (1.0 - a) * m_odom_to_px4_offset.y;
    m_odom_to_px4_offset.z = a * ez + (1.0 - a) * m_odom_to_px4_offset.z;
}

geometry_msgs::msg::Pose Nav3dPx4Adapter::enuToNedPose(const geometry_msgs::msg::Pose& enu_pose) const {
    geometry_msgs::msg::Pose ned_pose;
    ned_pose.position.x = enu_pose.position.y;
    ned_pose.position.y = enu_pose.position.x;
    ned_pose.position.z = -enu_pose.position.z;

    tf2::Quaternion enu_q;
    tf2::fromMsg(enu_pose.orientation, enu_q);
    enu_q.normalize();

    double r, p, y;
    tf2::Matrix3x3(enu_q).getRPY(r, p, y);

    double yaw_ned = -y + M_PI / 2.0;
    while (yaw_ned > M_PI)
        yaw_ned -= 2.0 * M_PI;
    while (yaw_ned < -M_PI)
        yaw_ned += 2.0 * M_PI;

    tf2::Quaternion ned_q;
    ned_q.setRPY(r, p, yaw_ned);
    ned_pose.orientation = tf2::toMsg(ned_q);

    return ned_pose;
}

void Nav3dPx4Adapter::fillPositionVelocityFields(px4_msgs::msg::TrajectorySetpoint& msg) {
    const float nan = std::numeric_limits<float>::quiet_NaN();
    msg.acceleration[0] = nan;
    msg.acceleration[1] = nan;
    msg.acceleration[2] = nan;
    msg.jerk[0] = nan;
    msg.jerk[1] = nan;
    msg.jerk[2] = nan;
    msg.yawspeed = nan;
}

void Nav3dPx4Adapter::waypointCallback(const nav3d_msgs::msg::TrajectoryPoint::SharedPtr msg) {
    if (msg->header.frame_id != m_control_frame) {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "Ignoring waypoint in frame '%s'; expected '%s'",
                             msg->header.frame_id.c_str(), m_control_frame.c_str());
        return;
    }
    if (!isValidWaypoint(*msg)) {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "Ignoring waypoint with nonfinite or invalid fields");
        return;
    }

    m_last_waypoint_received_at = std::chrono::steady_clock::now();
    m_hover_setpoint_ned.reset();

    auto ned_pose = enuToNedPose(msg->pose);
    ned_pose.position.x += m_odom_to_px4_offset.x;
    ned_pose.position.y += m_odom_to_px4_offset.y;
    ned_pose.position.z += m_odom_to_px4_offset.z;

    m_current_waypoint_ned = std::make_shared<px4_msgs::msg::TrajectorySetpoint>();
    m_current_waypoint_ned->position[0] = static_cast<float>(ned_pose.position.x);
    m_current_waypoint_ned->position[1] = static_cast<float>(ned_pose.position.y);
    m_current_waypoint_ned->position[2] = static_cast<float>(ned_pose.position.z);

    const float nan = std::numeric_limits<float>::quiet_NaN();
    m_current_waypoint_ned->velocity[0] = msg->velocity_valid ? static_cast<float>(msg->velocity.linear.y) : nan;
    m_current_waypoint_ned->velocity[1] = msg->velocity_valid ? static_cast<float>(msg->velocity.linear.x) : nan;
    m_current_waypoint_ned->velocity[2] = msg->velocity_valid ? static_cast<float>(-msg->velocity.linear.z) : nan;

    const double yaw_ned = tf2::getYaw(ned_pose.orientation);
    m_current_waypoint_ned->yaw = static_cast<float>(yaw_ned);

    fillPositionVelocityFields(*m_current_waypoint_ned);
    if (msg->acceleration_valid) {
        m_current_waypoint_ned->acceleration[0] = static_cast<float>(msg->acceleration.linear.y);
        m_current_waypoint_ned->acceleration[1] = static_cast<float>(msg->acceleration.linear.x);
        m_current_waypoint_ned->acceleration[2] = static_cast<float>(-msg->acceleration.linear.z);
    }
}

void Nav3dPx4Adapter::publishOffboardControlHeartbeat() {
    px4_msgs::msg::OffboardControlMode msg{};
    msg.position = true;
    msg.velocity = true;
    msg.acceleration = false;
    msg.attitude = false;
    msg.body_rate = false;
    msg.timestamp = get_clock()->now().nanoseconds() / 1000;
    m_offboard_control_mode_pub->publish(msg);
}

void Nav3dPx4Adapter::publishVehicleCommand(uint16_t command, float param1, float param2, float param3, float param4,
                                            float param5, float param6, float param7) {
    px4_msgs::msg::VehicleCommand msg{};
    msg.command = command;
    msg.param1 = param1;
    msg.param2 = param2;
    msg.param3 = param3;
    msg.param4 = param4;
    msg.param5 = param5;
    msg.param6 = param6;
    msg.param7 = param7;

    msg.target_system = 1;
    msg.target_component = 1;
    msg.source_system = 1;
    msg.source_component = 1;
    msg.from_external = true;
    msg.timestamp = get_clock()->now().nanoseconds() / 1000;

    m_vehicle_cmd_pub->publish(msg);
}

void Nav3dPx4Adapter::arm() {
    publishVehicleCommand(px4_msgs::msg::VehicleCommand::VEHICLE_CMD_COMPONENT_ARM_DISARM, 1.0f);
}

void Nav3dPx4Adapter::disarm() {
    publishVehicleCommand(px4_msgs::msg::VehicleCommand::VEHICLE_CMD_COMPONENT_ARM_DISARM, 0.0f);
}

void Nav3dPx4Adapter::engageOffboardMode() {
    publishVehicleCommand(px4_msgs::msg::VehicleCommand::VEHICLE_CMD_DO_SET_MODE, 1.0f, 6.0f);
}

void Nav3dPx4Adapter::resetControlSession() {
    m_current_waypoint_ned.reset();
    m_last_waypoint_received_at.reset();
    m_hover_setpoint_ned.reset();
    m_offboard_setpoint_counter = 0;
    m_last_offboard_command_at.reset();
}

void Nav3dPx4Adapter::publishHoverSetpoint() {
    if (!m_hover_setpoint_ned) {
        if (!m_current_odom || !isValidPose(m_current_odom->pose.pose)) {
            RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 2000, "Cannot enter hover without a valid odometry pose");
            return;
        }

        auto ned_pose = enuToNedPose(m_current_odom->pose.pose);
        ned_pose.position.x += m_odom_to_px4_offset.x;
        ned_pose.position.y += m_odom_to_px4_offset.y;
        ned_pose.position.z += m_odom_to_px4_offset.z;

        m_hover_setpoint_ned.emplace();
        m_hover_setpoint_ned->position[0] = static_cast<float>(ned_pose.position.x);
        m_hover_setpoint_ned->position[1] = static_cast<float>(ned_pose.position.y);
        m_hover_setpoint_ned->position[2] = static_cast<float>(ned_pose.position.z);
        m_hover_setpoint_ned->velocity[0] = 0.0f;
        m_hover_setpoint_ned->velocity[1] = 0.0f;
        m_hover_setpoint_ned->velocity[2] = 0.0f;
        m_hover_setpoint_ned->yaw = static_cast<float>(tf2::getYaw(ned_pose.orientation));
        fillPositionVelocityFields(*m_hover_setpoint_ned);
    }

    auto setpoint = *m_hover_setpoint_ned;
    setpoint.timestamp = get_clock()->now().nanoseconds() / 1000;
    m_traj_setpoint_pub->publish(setpoint);
}

void Nav3dPx4Adapter::timerCallback() {
    const auto now = std::chrono::steady_clock::now();
    const bool has_fresh_waypoint =
        m_current_waypoint_ned && m_last_waypoint_received_at &&
        nav3d_util::seconds_between(*m_last_waypoint_received_at, now) < m_waypoint_timeout_s;
    const bool land_state_fresh =
        m_vehicle_land_detected && m_vehicle_land_detected_received_at &&
        nav3d_util::seconds_between(*m_vehicle_land_detected_received_at, now) < m_vehicle_land_detected_timeout_s;
    const bool landed = land_state_fresh && m_vehicle_land_detected->landed;
    const bool in_air = land_state_fresh && !m_vehicle_land_detected->landed;

    if (landed && !has_fresh_waypoint) {
        resetControlSession();
        return;
    }
    if (!has_fresh_waypoint && (!in_air || m_offboard_setpoint_counter == 0)) {
        return;
    }

    const bool odom_fresh = m_current_odom && m_odom_received_at &&
                            nav3d_util::seconds_between(*m_odom_received_at, now) < m_odom_timeout_s;
    if (!odom_fresh) {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "No fresh odometry for vehicle setpoints");
        return;
    }

    if (has_fresh_waypoint) {
        m_hover_setpoint_ned.reset();
        m_current_waypoint_ned->timestamp = get_clock()->now().nanoseconds() / 1000;
        publishOffboardControlHeartbeat();
        m_traj_setpoint_pub->publish(*m_current_waypoint_ned);
    } else {
        if (!m_hover_setpoint_ned && !isValidPose(m_current_odom->pose.pose)) {
            RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 2000, "Cannot enter hover without a valid odometry pose");
            return;
        }
        publishOffboardControlHeartbeat();
        publishHoverSetpoint();
    }

    ++m_offboard_setpoint_counter;

    const auto warmup_count = static_cast<uint64_t>(std::ceil(m_offboard_warmup_s * m_control_rate_hz));
    const uint64_t required_setpoints = std::max<uint64_t>(1, warmup_count);
    if (m_offboard_setpoint_counter < required_setpoints) {
        return;
    }

    if (!landed || !m_vehicle_status_received_at ||
        nav3d_util::seconds_between(*m_vehicle_status_received_at, now) >= m_vehicle_status_timeout_s ||
        m_vehicle_status.failsafe) {
        return;
    }

    const bool is_offboard = m_vehicle_status.nav_state == px4_msgs::msg::VehicleStatus::NAVIGATION_STATE_OFFBOARD;
    const bool is_armed = m_vehicle_status.arming_state == px4_msgs::msg::VehicleStatus::ARMING_STATE_ARMED;
    const bool retry_due = !m_last_offboard_command_at ||
                           nav3d_util::seconds_between(*m_last_offboard_command_at, now) >= m_offboard_command_retry_s;
    if (retry_due && (!is_offboard || !is_armed)) {
        if (!is_offboard) {
            engageOffboardMode();
        }
        if (!is_armed) {
            arm();
        }
        m_last_offboard_command_at = now;
    }
}

} // namespace nav3d_px4_adapter
