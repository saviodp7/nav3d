#pragma once

#include "nav3d_core/behavior.hpp"
#include "nav3d_msgs/action/takeoff.hpp"
#include "nav3d_msgs/msg/trajectory_point.hpp"
#include "nav3d_msgs/msg/vehicle_state.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp_action/rclcpp_action.hpp"

#include <chrono>
#include <cstdint>
#include <memory>
#include <optional>
#include <string>

namespace nav3d_behaviors {

class Takeoff : public nav3d_core::Behavior {
  public:
    void configure(const rclcpp_lifecycle::LifecycleNode::WeakPtr& parent, const std::string& name,
                   std::shared_ptr<tf2_ros::Buffer> tf) override;
    void activate() override;
    void deactivate() override;
    void cleanup() override;

  private:
    using Action = nav3d_msgs::action::Takeoff;
    using GoalHandle = rclcpp_action::ServerGoalHandle<Action>;
    using SteadyClock = std::chrono::steady_clock;

    struct Failure {
        uint16_t code;
        std::string message;
    };

    using VehicleState = nav3d_msgs::msg::VehicleState;

    enum class Phase { PREPARING, ASCENDING, HOLDING_TARGET };

    static constexpr float MIN_HEIGHT_M = 0.30f;

    static bool canStabilizeInFlight(const VehicleState& state);
    static bool hasOffboardControl(const VehicleState& state);
    static bool validOdomPose(const nav_msgs::msg::Odometry& odom, const std::string& frame);
    static double poseYaw(const geometry_msgs::msg::Pose& pose);
    static geometry_msgs::msg::Pose yawOnlyPose(geometry_msgs::msg::Pose pose);

    rclcpp_action::GoalResponse handleGoal(const rclcpp_action::GoalUUID& uuid,
                                           std::shared_ptr<const Action::Goal> goal);
    rclcpp_action::CancelResponse handleCancel(const std::shared_ptr<GoalHandle> handle);
    void handleAccepted(const std::shared_ptr<GoalHandle> handle);
    void odomCallback(const nav_msgs::msg::Odometry::SharedPtr odom);
    void stateCallback(const nav3d_msgs::msg::VehicleState::SharedPtr state);
    void commandTimerCallback();

    std::optional<Failure> readinessFailure(SteadyClock::time_point now, bool require_landed) const;
    void abortGoal(const std::shared_ptr<GoalHandle>& handle, uint16_t code, const std::string& message);
    void finishCurrentGoal(uint16_t code, const std::string& message);
    void beginAscent(SteadyClock::time_point now);
    bool updateAscent(SteadyClock::time_point now);
    double ascentDistance(double elapsed_s) const;
    bool isWithinStabilizationTolerance(const geometry_msgs::msg::Pose& pose, double vertical_speed_mps) const;
    void publishWaypoint(const geometry_msgs::msg::Pose& pose);
    void publishFeedback();

    rclcpp_lifecycle::LifecycleNode::WeakPtr m_node;
    std::string m_control_frame{"odom"};
    bool m_active{false};
    Phase m_phase{Phase::PREPARING};

    rclcpp_action::Server<Action>::SharedPtr m_action_server;
    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr m_odom_sub;
    rclcpp::Subscription<nav3d_msgs::msg::VehicleState>::SharedPtr m_state_sub;
    rclcpp::Publisher<nav3d_msgs::msg::TrajectoryPoint>::SharedPtr m_waypoint_pub;
    rclcpp::TimerBase::SharedPtr m_command_timer;
    std::shared_ptr<GoalHandle> m_goal_handle;

    nav_msgs::msg::Odometry::SharedPtr m_odom;
    nav3d_msgs::msg::VehicleState::SharedPtr m_state;
    std::optional<SteadyClock::time_point> m_odom_received_at;
    std::optional<SteadyClock::time_point> m_state_received_at;
    std::optional<SteadyClock::time_point> m_stable_since;
    std::optional<SteadyClock::time_point> m_liftoff_at;
    SteadyClock::time_point m_goal_started_at{};
    SteadyClock::time_point m_ascent_started_at{};
    SteadyClock::time_point m_stabilization_started_at{};
    geometry_msgs::msg::Pose m_initial_pose;
    float m_height_m{0.0f};
    double m_acceleration_time_s{0.0};
    double m_acceleration_distance_m{0.0};
    double m_cruise_time_s{0.0};
    double m_peak_vertical_speed_mps{0.0};
    double m_ascent_duration_s{0.0};

    double m_command_rate_hz{50.0};
    double m_max_vertical_speed_mps{0.5};
    double m_max_vertical_acceleration_mps2{0.5};
    double m_odom_timeout_s{1.0};
    double m_state_timeout_s{1.5};
    double m_preparation_timeout_s{8.0};
    double m_height_tolerance_m{0.05};
    double m_max_horizontal_drift_m{0.10};
    double m_max_yaw_error_rad{0.15};
    double m_vertical_speed_tolerance_mps{0.10};
    double m_stable_duration_s{1.0};
    double m_stabilization_timeout_s{5.0};
    double m_liftoff_height_m{0.05};
    double m_liftoff_timeout_s{10.0};
    double m_tracking_margin_s{10.0};
};

} // namespace nav3d_behaviors
