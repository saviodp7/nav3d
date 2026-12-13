#pragma once

#include "angles/angles.h"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "nav3d_core/controller.hpp"
#include "nav3d_msgs/action/follow_path.hpp"
#include "nav3d_msgs/msg/speed_limit.hpp"
#include "nav3d_msgs/msg/trajectory_point.hpp"
#include "nav3d_util/lifecycle_node.hpp"
#include "nav3d_util/robot_utils.hpp"
#include "nav3d_util/simple_action_server.hpp"
#include "nav_msgs/msg/path.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "pluginlib/class_loader.hpp"
#include "tf2/utils.h"
#include "tf2_ros/transform_listener.h"

#include <memory>
#include <optional>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

namespace nav3d_controller {

class ControllerServer : public nav3d_util::LifecycleNode {
  public:
    using ControllerMap = std::unordered_map<std::string, nav3d_core::Controller::Ptr>;
    using Action = nav3d_msgs::action::FollowPath;
    using ActionServer = nav3d_util::SimpleActionServer<Action>;

    explicit ControllerServer(const rclcpp::NodeOptions& options = rclcpp::NodeOptions());
    ~ControllerServer();

  protected:
    nav3d_util::CallbackReturn on_configure(const rclcpp_lifecycle::State& state) override;
    nav3d_util::CallbackReturn on_activate(const rclcpp_lifecycle::State& state) override;
    nav3d_util::CallbackReturn on_deactivate(const rclcpp_lifecycle::State& state) override;
    nav3d_util::CallbackReturn on_cleanup(const rclcpp_lifecycle::State& state) override;
    nav3d_util::CallbackReturn on_shutdown(const rclcpp_lifecycle::State& state) override;

    std::unique_ptr<ActionServer> m_action_server;

    rclcpp::Publisher<nav3d_msgs::msg::TrajectoryPoint>::SharedPtr m_waypoint_pub;

    void computeControl();

    void generateTimedTrajectory(const nav_msgs::msg::Path& path);
    std::optional<nav3d_msgs::msg::TrajectoryPoint> getCurrentCommand();
    void transformCommandToControlFrame(nav3d_msgs::msg::TrajectoryPoint& command);
    bool isGoalReached();

    rclcpp::Subscription<nav3d_msgs::msg::SpeedLimit>::SharedPtr m_speed_limit_sub;
    void speedLimitCallback(const nav3d_msgs::msg::SpeedLimit::SharedPtr msg);

    std::shared_ptr<tf2_ros::Buffer> m_tf_buffer;
    std::shared_ptr<tf2_ros::TransformListener> m_tf_listener;

    std::string m_global_frame{"map"};
    std::string m_control_frame{"odom"};
    std::string m_robot_base_frame{"base_link"};
    double m_transform_tolerance_s{0.1};

    std::string m_waypoint_topic{"uav/waypoint"};
    double m_controller_frequency_hz{50.0};

    double m_xyz_goal_tolerance_m{0.1};
    double m_yaw_goal_tolerance_rad{0.1};

    double m_speed_limit{1.0};
    double m_default_speed_limit_mps{0.3};

    double m_slowdown_distance_m{0.3};
    double m_min_speed_mps{0.0};

    rclcpp::Time m_last_valid_cmd_time;

    std::vector<std::pair<rclcpp::Time, geometry_msgs::msg::PoseStamped>> m_current_path;
    size_t m_current_waypoint_index{0};

    double getSpeedLimit() const { return m_speed_limit; }
};

} // namespace nav3d_controller
