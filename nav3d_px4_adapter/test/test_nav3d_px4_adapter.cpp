#include "nav3d_px4_adapter/nav3d_px4_adapter.hpp"
#include "nav3d_util/time_utils.hpp"

#include <algorithm>
#include <chrono>
#include <cstdint>
#include <gtest/gtest.h>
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
#include <px4_msgs/msg/vehicle_status.hpp>
#include <rclcpp/rclcpp.hpp>
#include <thread>
#include <vector>

using namespace std::chrono_literals;

TEST(ControlState, ReflectsFreshOffboardStatus) {
    rclcpp::init(0, nullptr);

    rclcpp::NodeOptions options;
    options.parameter_overrides({
        rclcpp::Parameter("vehicle_state_rate_hz", 40.0),
        rclcpp::Parameter("vehicle_status_timeout_s", 0.2),
        rclcpp::Parameter("fmu_out_vehicle_status", "/test_control_state/vehicle_status"),
        rclcpp::Parameter("vehicle_state_topic", "/test_control_state/state"),
    });

    auto adapter = std::make_shared<nav3d_px4_adapter::Nav3dPx4Adapter>(options);
    auto observer = std::make_shared<rclcpp::Node>("control_state_observer");
    auto status_pub = observer->create_publisher<px4_msgs::msg::VehicleStatus>("/test_control_state/vehicle_status",
                                                                               rclcpp::QoS(1).best_effort());

    std::optional<nav3d_msgs::msg::VehicleState> latest_state;
    auto state_sub = observer->create_subscription<nav3d_msgs::msg::VehicleState>(
        "/test_control_state/state", rclcpp::QoS(10),
        [&latest_state](const nav3d_msgs::msg::VehicleState::SharedPtr msg) { latest_state = *msg; });

    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(adapter);
    executor.add_node(observer);

    const auto wait_for_state = [&](uint8_t expected, std::optional<uint8_t> nav_state = std::nullopt) {
        const auto deadline = std::chrono::steady_clock::now() + 2s;
        while (std::chrono::steady_clock::now() < deadline) {
            if (nav_state) {
                px4_msgs::msg::VehicleStatus status{};
                status.arming_state = px4_msgs::msg::VehicleStatus::ARMING_STATE_DISARMED;
                status.nav_state = *nav_state;
                status_pub->publish(status);
            }
            executor.spin_some();
            if (latest_state && latest_state->control_state == expected) {
                return true;
            }
            std::this_thread::sleep_for(5ms);
        }
        return false;
    };

    EXPECT_TRUE(wait_for_state(nav3d_msgs::msg::VehicleState::CONTROL_UNKNOWN));
    EXPECT_TRUE(wait_for_state(nav3d_msgs::msg::VehicleState::PX4_CONTROL,
                               px4_msgs::msg::VehicleStatus::NAVIGATION_STATE_OFFBOARD));
    EXPECT_TRUE(wait_for_state(nav3d_msgs::msg::VehicleState::CONTROL_UNKNOWN,
                               px4_msgs::msg::VehicleStatus::NAVIGATION_STATE_POSCTL));
    EXPECT_TRUE(wait_for_state(nav3d_msgs::msg::VehicleState::PX4_CONTROL,
                               px4_msgs::msg::VehicleStatus::NAVIGATION_STATE_OFFBOARD));
    EXPECT_TRUE(wait_for_state(nav3d_msgs::msg::VehicleState::CONTROL_UNKNOWN));
    EXPECT_TRUE(wait_for_state(nav3d_msgs::msg::VehicleState::PX4_CONTROL,
                               px4_msgs::msg::VehicleStatus::NAVIGATION_STATE_OFFBOARD));

    executor.remove_node(observer);
    executor.remove_node(adapter);
    state_sub.reset();
    status_pub.reset();
    observer.reset();
    adapter.reset();
    rclcpp::shutdown();
}

TEST(CommandStream, IdleWaypointHoverAndLanding) {
    rclcpp::init(0, nullptr);
    struct ShutdownRos {
        ~ShutdownRos() { rclcpp::shutdown(); }
    } shutdown_ros;

    rclcpp::NodeOptions options;
    options.parameter_overrides({
        rclcpp::Parameter("control_rate_hz", 25.0),
        rclcpp::Parameter("waypoint_timeout_s", 0.12),
        rclcpp::Parameter("odom_timeout_s", 0.3),
        rclcpp::Parameter("offboard_warmup_s", 0.05),
        rclcpp::Parameter("offboard_command_retry_s", 0.1),
        rclcpp::Parameter("odom_topic", "/test_command_stream/odom"),
        rclcpp::Parameter("waypoint_topic", "/test_command_stream/waypoint"),
        rclcpp::Parameter("fmu_out_vehicle_status", "/test_command_stream/status"),
        rclcpp::Parameter("fmu_out_vehicle_land_detected", "/test_command_stream/land"),
        rclcpp::Parameter("fmu_in_offboard_control_mode", "/test_command_stream/heartbeat"),
        rclcpp::Parameter("fmu_in_traj_setpoint", "/test_command_stream/setpoint"),
        rclcpp::Parameter("fmu_in_vehicle_command", "/test_command_stream/command"),
    });

    auto adapter = std::make_shared<nav3d_px4_adapter::Nav3dPx4Adapter>(options);
    auto observer = std::make_shared<rclcpp::Node>("command_stream_observer");
    const auto qos = rclcpp::QoS(10).best_effort();
    auto odom_pub = observer->create_publisher<nav_msgs::msg::Odometry>("/test_command_stream/odom", qos);
    auto waypoint_pub =
        observer->create_publisher<nav3d_msgs::msg::TrajectoryPoint>("/test_command_stream/waypoint", qos);
    auto status_pub = observer->create_publisher<px4_msgs::msg::VehicleStatus>("/test_command_stream/status", qos);
    auto land_pub = observer->create_publisher<px4_msgs::msg::VehicleLandDetected>("/test_command_stream/land", qos);

    std::vector<px4_msgs::msg::TrajectorySetpoint> setpoints;
    std::vector<std::chrono::steady_clock::time_point> setpoint_times;
    std::vector<px4_msgs::msg::VehicleCommand> commands;
    size_t heartbeat_count = 0;
    auto setpoint_sub = observer->create_subscription<px4_msgs::msg::TrajectorySetpoint>(
        "/test_command_stream/setpoint", qos, [&](const px4_msgs::msg::TrajectorySetpoint::SharedPtr msg) {
            setpoints.push_back(*msg);
            setpoint_times.push_back(std::chrono::steady_clock::now());
        });
    auto command_sub = observer->create_subscription<px4_msgs::msg::VehicleCommand>(
        "/test_command_stream/command", qos,
        [&](const px4_msgs::msg::VehicleCommand::SharedPtr msg) { commands.push_back(*msg); });
    auto heartbeat_sub = observer->create_subscription<px4_msgs::msg::OffboardControlMode>(
        "/test_command_stream/heartbeat", qos,
        [&](const px4_msgs::msg::OffboardControlMode::SharedPtr) { ++heartbeat_count; });

    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(adapter);
    executor.add_node(observer);

    nav_msgs::msg::Odometry odom;
    odom.header.frame_id = "odom";
    odom.pose.pose.orientation.w = 1.0;
    odom.pose.pose.position.x = 1.0;
    px4_msgs::msg::VehicleStatus status{};
    status.arming_state = px4_msgs::msg::VehicleStatus::ARMING_STATE_DISARMED;
    status.nav_state = px4_msgs::msg::VehicleStatus::NAVIGATION_STATE_POSCTL;
    px4_msgs::msg::VehicleLandDetected land{};
    land.landed = true;

    const auto spin_for = [&](std::chrono::milliseconds duration, const nav3d_msgs::msg::TrajectoryPoint* waypoint) {
        const auto deadline = std::chrono::steady_clock::now() + duration;
        while (std::chrono::steady_clock::now() < deadline) {
            odom_pub->publish(odom);
            status_pub->publish(status);
            land_pub->publish(land);
            if (waypoint) {
                waypoint_pub->publish(*waypoint);
            }
            executor.spin_some();
            std::this_thread::sleep_for(5ms);
        }
        executor.spin_some();
    };

    spin_for(200ms, nullptr);
    EXPECT_TRUE(setpoints.empty());
    EXPECT_TRUE(commands.empty());
    EXPECT_EQ(heartbeat_count, 0u);

    nav3d_msgs::msg::TrajectoryPoint waypoint;
    waypoint.header.frame_id = "map";
    waypoint.pose.position.x = 8.0;
    waypoint.pose.position.z = 1.5;
    waypoint.pose.orientation.w = 1.0;
    spin_for(120ms, &waypoint);
    waypoint.header.frame_id = "odom";
    waypoint.pose.position.x = std::numeric_limits<double>::quiet_NaN();
    spin_for(120ms, &waypoint);
    EXPECT_TRUE(setpoints.empty());
    EXPECT_TRUE(commands.empty());

    waypoint.pose.position.x = 8.0;
    spin_for(400ms, &waypoint);
    ASSERT_GE(setpoints.size(), 6u);
    const double mean_period =
        nav3d_util::seconds_between(setpoint_times.front(), setpoint_times.back()) / (setpoints.size() - 1);
    EXPECT_GE(mean_period, 0.025);
    EXPECT_LE(mean_period, 0.07);
    EXPECT_NEAR(setpoints.back().position[1], 8.0, 0.01);
    EXPECT_NEAR(setpoints.back().position[2], -1.5, 0.01);
    EXPECT_GT(heartbeat_count, 0u);
    EXPECT_TRUE(std::any_of(commands.begin(), commands.end(), [](const auto& command) {
        return command.command == px4_msgs::msg::VehicleCommand::VEHICLE_CMD_COMPONENT_ARM_DISARM;
    }));
    EXPECT_TRUE(std::any_of(commands.begin(), commands.end(), [](const auto& command) {
        return command.command == px4_msgs::msg::VehicleCommand::VEHICLE_CMD_DO_SET_MODE;
    }));

    status.arming_state = px4_msgs::msg::VehicleStatus::ARMING_STATE_ARMED;
    status.nav_state = px4_msgs::msg::VehicleStatus::NAVIGATION_STATE_OFFBOARD;
    land.landed = false;
    odom.pose.pose.position.x = 1.5;
    odom.pose.pose.position.z = 0.7;
    spin_for(280ms, nullptr);
    ASSERT_FALSE(setpoints.empty());
    EXPECT_NEAR(setpoints.back().position[1], 1.5, 0.01);
    EXPECT_NEAR(setpoints.back().position[2], -0.7, 0.01);

    odom.pose.pose.position.x = 3.0;
    odom.pose.pose.position.z = 0.8;
    spin_for(180ms, nullptr);
    EXPECT_NEAR(setpoints.back().position[1], 1.5, 0.01);
    EXPECT_NEAR(setpoints.back().position[2], -0.7, 0.01);

    land.landed = true;
    status.arming_state = px4_msgs::msg::VehicleStatus::ARMING_STATE_DISARMED;
    spin_for(80ms, nullptr);
    const auto setpoints_on_landing = setpoints.size();
    const auto commands_on_landing = commands.size();
    spin_for(180ms, nullptr);
    EXPECT_EQ(setpoints.size(), setpoints_on_landing);
    EXPECT_EQ(commands.size(), commands_on_landing);

    executor.remove_node(observer);
    executor.remove_node(adapter);
}
