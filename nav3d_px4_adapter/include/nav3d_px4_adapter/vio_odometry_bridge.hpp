#pragma once

#include <Eigen/Dense>
#include <cstdint>
#include <memory>
#include <nav_msgs/msg/odometry.hpp>
#include <px4_msgs/msg/vehicle_odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <string>
#include <tf2_ros/transform_broadcaster.h>

namespace nav3d_px4_adapter {

// PX4 odometry conversion and the temporary control-frame -> base_link TF owner.
class VioOdometryBridge final {
  public:
    VioOdometryBridge(rclcpp::Node& node, const std::string& control_frame);
    void publishOdometry(const nav_msgs::msg::Odometry::SharedPtr msg);

  private:
    static uint64_t now_us_steady();

    rclcpp::Node& m_node;
    std::string m_px4_topic;

    std::string m_control_frame;
    std::string m_base_frame;

    int m_pose_frame{1};
    int m_velocity_frame{1};

    Eigen::Matrix3d m_R_enu2ned;
    Eigen::Matrix3d m_R_flu2frd;

    rclcpp::Publisher<px4_msgs::msg::VehicleOdometry>::SharedPtr m_px4_pub;
    std::unique_ptr<tf2_ros::TransformBroadcaster> m_tf_broadcaster;
};

} // namespace nav3d_px4_adapter
