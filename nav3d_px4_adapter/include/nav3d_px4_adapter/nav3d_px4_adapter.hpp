#pragma once

#include "nav3d_px4_adapter/vio_odometry_bridge.hpp"

#include <atomic>
#include <chrono>
#include <cmath>
#include <geometry_msgs/msg/pose.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <limits>
#include <memory>
#include <nav3d_msgs/msg/trajectory_point.hpp>
#include <nav3d_msgs/msg/vehicle_state.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <optional>
#include <px4_msgs/msg/offboard_control_mode.hpp>
#include <px4_msgs/msg/trajectory_setpoint.hpp>
#include <px4_msgs/msg/vehicle_command.hpp>
#include <px4_msgs/msg/vehicle_land_detected.hpp>
#include <px4_msgs/msg/vehicle_local_position.hpp>
#include <px4_msgs/msg/vehicle_status.hpp>
#include <rclcpp/rclcpp.hpp>
#include <string>
#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

namespace nav3d_px4_adapter {

class Nav3dPx4Adapter final : public rclcpp::Node {
  public:
    explicit Nav3dPx4Adapter(const rclcpp::NodeOptions& options = rclcpp::NodeOptions());

  private:
    struct Offset {
        double x{0.0};
        double y{0.0};
        double z{0.0};
    };

    struct EnuSetpoint {
        geometry_msgs::msg::Pose pose;
        geometry_msgs::msg::Twist twist;
    };

    void odomCallback(const nav_msgs::msg::Odometry::SharedPtr msg);
    void vehicleStatusCallback(const px4_msgs::msg::VehicleStatus::SharedPtr msg);
    void vehicleLandDetectedCallback(const px4_msgs::msg::VehicleLandDetected::SharedPtr msg);
    void vehicleLocalPositionCallback(const px4_msgs::msg::VehicleLocalPosition::SharedPtr msg);
    void waypointCallback(const nav3d_msgs::msg::TrajectoryPoint::SharedPtr msg);

    void timerCallback();
    void publishVehicleState();

    void updateOffset();
    geometry_msgs::msg::Pose enuToNedPose(const geometry_msgs::msg::Pose& enu_pose) const;

    void publishOffboardControlHeartbeat();
    void publishVehicleCommand(uint16_t command, float param1 = 0.0f, float param2 = 0.0f, float param3 = 0.0f,
                               float param4 = 0.0f, float param5 = 0.0f, float param6 = 0.0f, float param7 = 0.0f);

    void arm();
    void disarm();
    void engageOffboardMode();

    void publishTakeoffSetpoint();
    void publishHoverSetpoint();

    bool isTakeoffComplete();

    void fillPositionVelocityFields(px4_msgs::msg::TrajectorySetpoint& msg);

    rclcpp::Logger m_logger{rclcpp::get_logger("nav3d_px4_adapter")};

    rclcpp::Publisher<px4_msgs::msg::OffboardControlMode>::SharedPtr m_offboard_control_mode_pub;
    rclcpp::Publisher<px4_msgs::msg::TrajectorySetpoint>::SharedPtr m_traj_setpoint_pub;
    rclcpp::Publisher<px4_msgs::msg::VehicleCommand>::SharedPtr m_vehicle_cmd_pub;
    rclcpp::Publisher<nav3d_msgs::msg::VehicleState>::SharedPtr m_vehicle_state_pub;

    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr m_odom_sub;
    rclcpp::Subscription<px4_msgs::msg::VehicleLocalPosition>::SharedPtr m_vehicle_local_pos_sub;
    rclcpp::Subscription<px4_msgs::msg::VehicleStatus>::SharedPtr m_vehicle_status_sub;
    rclcpp::Subscription<px4_msgs::msg::VehicleLandDetected>::SharedPtr m_vehicle_land_detected_sub;
    rclcpp::Subscription<nav3d_msgs::msg::TrajectoryPoint>::SharedPtr m_waypoint_sub;
    std::unique_ptr<VioOdometryBridge> m_odometry_bridge;

    rclcpp::TimerBase::SharedPtr m_timer;
    rclcpp::TimerBase::SharedPtr m_vehicle_state_timer;

    nav_msgs::msg::Odometry::SharedPtr m_current_odom;
    px4_msgs::msg::VehicleLocalPosition::SharedPtr m_current_local_pos;
    px4_msgs::msg::VehicleStatus m_vehicle_status{};
    std::optional<px4_msgs::msg::VehicleLandDetected> m_vehicle_land_detected;
    nav3d_msgs::msg::VehicleState m_vehicle_state{};
    std::optional<std::chrono::steady_clock::time_point> m_vehicle_status_received_at;
    std::optional<std::chrono::steady_clock::time_point> m_vehicle_land_detected_received_at;
    double m_vehicle_status_timeout_s{2.0};
    double m_vehicle_land_detected_timeout_s{2.0};
    double m_vehicle_state_rate_hz{2.0};

    Offset m_odom_to_px4_offset{};
    double m_offset_alpha{0.01};

    std::shared_ptr<px4_msgs::msg::TrajectorySetpoint> m_current_waypoint_ned;
    std::optional<EnuSetpoint> m_last_valid_setpoint_enu;
    rclcpp::Time m_last_waypoint_time{rclcpp::Time(0, 0, RCL_ROS_TIME)};
    double m_waypoint_timeout_s{1.0};

    std::optional<EnuSetpoint> m_takeoff_start_enu;
    std::optional<double> m_takeoff_target_altitude;
    bool m_takeoff_completed{false};
    double m_takeoff_altitude{1.0};
    double m_altitude_tolerance{0.1};

    std::atomic<uint64_t> m_offboard_setpoint_counter{0};
    double m_control_rate_hz{50.0};
    double m_offboard_warmup_s{1.0};
    double m_offboard_command_retry_s{1.0};
    bool m_offboard_command_sent{false};
    rclcpp::Time m_last_offboard_command_time{rclcpp::Time(0, 0, RCL_ROS_TIME)};

    std::string m_odom_topic{"/odom"};
    std::string m_control_frame{"odom"};
    std::string m_waypoint_topic{"uav/waypoint"};
    std::string m_vehicle_state_topic{"uav/state"};

    std::string m_fmu_in_offboard_control_mode{"/fmu/in/offboard_control_mode"};
    std::string m_fmu_in_traj_setpoint{"/fmu/in/trajectory_setpoint"};
    std::string m_fmu_in_vehicle_command{"/fmu/in/vehicle_command"};

    std::string m_fmu_out_vehicle_status{"/fmu/out/vehicle_status_v1"};
    std::string m_fmu_out_vehicle_land_detected{"/fmu/out/vehicle_land_detected"};
    std::string m_fmu_out_vehicle_local_position{"/fmu/out/vehicle_local_position"};
};

} // namespace nav3d_px4_adapter
