#pragma once

#include "geometry_msgs/msg/pose_stamped.hpp"
#include "moveit/move_group_interface/move_group_interface.hpp"
#include "moveit_msgs/srv/get_state_validity.hpp"
#include "rclcpp/executors/single_threaded_executor.hpp"
#include "rclcpp/logger.hpp"
#include "rclcpp_lifecycle/lifecycle_node.hpp"
#include "sensor_msgs/msg/joint_state.hpp"

#include <chrono>
#include <functional>
#include <memory>
#include <string>
#include <thread>
#include <vector>

namespace nav3d_planner_plugin_moveit {

enum class YawMode { Keep, Directional, Fixed };

class MoveGroupInterface {
  public:
    explicit MoveGroupInterface(rclcpp_lifecycle::LifecycleNode::SharedPtr parent, std::string planning_group);

    ~MoveGroupInterface();

    void setWorkspaceConstraints(double min_x, double min_y, double min_z, double max_x, double max_y, double max_z);

    void setPlanningParameters(double planning_time_s, int attempts);

    void setPlannerIds(std::string pipeline_id, std::string planner_id);

    void setYawMode(YawMode mode, double fixed_yaw_rad);

    void setStateValidityServiceName(std::string service_name);

    bool isPoseValid(const geometry_msgs::msg::PoseStamped& pose, std::chrono::milliseconds timeout);

    std::vector<geometry_msgs::msg::PoseStamped> plan(const geometry_msgs::msg::PoseStamped& goal,
                                                      const std::function<bool()>& cancel_checker);

  private:
    rclcpp_lifecycle::LifecycleNode::SharedPtr m_parent;
    rclcpp::Node::SharedPtr m_node;
    rclcpp::Logger m_logger{rclcpp::get_logger("nav3d_planner_plugin_moveit.movegroup_interface")};

    std::unique_ptr<rclcpp::executors::SingleThreadedExecutor> m_executor;
    std::thread m_spin_thread;

    std::unique_ptr<moveit::planning_interface::MoveGroupInterface> m_move_group;
    std::string m_planning_group;

    double m_planning_time_s{10.0};
    int m_planning_attempts{3};

    std::string m_pipeline_id{};
    std::string m_planner_id{};

    YawMode m_yaw_mode{YawMode::Directional};
    std::string m_state_validity_service_name{"check_state_validity"};
    rclcpp::Client<moveit_msgs::srv::GetStateValidity>::SharedPtr m_state_validity_client;
    double m_fixed_yaw_rad{0.0};

    void startExecutor();
    void stopExecutor();

    void applyYaw(std::vector<geometry_msgs::msg::PoseStamped>& poses, double goal_yaw_rad) const;

    static double computeDirectionalYaw(const geometry_msgs::msg::PoseStamped& a,
                                        const geometry_msgs::msg::PoseStamped& b);

    static geometry_msgs::msg::Quaternion quaternionFromYaw(double yaw);
};

} // namespace nav3d_planner_plugin_moveit
