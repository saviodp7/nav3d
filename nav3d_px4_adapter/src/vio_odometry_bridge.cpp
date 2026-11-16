#include "nav3d_px4_adapter/vio_odometry_bridge.hpp"

#include <chrono>
#include <cmath>
#include <functional>
#include <geometry_msgs/msg/transform_stamped.hpp>

namespace nav3d_px4_adapter {

VioOdometryBridge::VioOdometryBridge(rclcpp::Node& node, const std::string& control_frame)
    : m_node(node), m_control_frame(control_frame) {
    m_px4_topic = m_node.declare_parameter<std::string>("px4_topic", "/fmu/in/vehicle_visual_odometry");

    m_base_frame = m_node.declare_parameter<std::string>("base_frame", "base_link");

    m_pose_frame = m_node.declare_parameter<int>("pose_frame", 1);
    m_velocity_frame = m_node.declare_parameter<int>("velocity_frame", 1);

    auto px4_qos = rclcpp::QoS(10).best_effort().durability_volatile();
    m_px4_pub = m_node.create_publisher<px4_msgs::msg::VehicleOdometry>(m_px4_topic, px4_qos);

    m_tf_broadcaster = std::make_unique<tf2_ros::TransformBroadcaster>(m_node);

    m_R_enu2ned << 0.0, 1.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, -1.0;

    m_R_flu2frd = Eigen::AngleAxisd(M_PI, Eigen::Vector3d::UnitX()).toRotationMatrix();
}

void VioOdometryBridge::publishOdometry(const nav_msgs::msg::Odometry::SharedPtr msg) {
    const Eigen::Vector3d p_enu(msg->pose.pose.position.x, msg->pose.pose.position.y, msg->pose.pose.position.z);

    const Eigen::Quaterniond q_enu_flu(msg->pose.pose.orientation.w, msg->pose.pose.orientation.x,
                                       msg->pose.pose.orientation.y, msg->pose.pose.orientation.z);

    const Eigen::Vector3d p_ned = m_R_enu2ned * p_enu;
    const Eigen::Matrix3d R_enu_flu = q_enu_flu.toRotationMatrix();
    const Eigen::Matrix3d R_ned_frd = m_R_enu2ned * R_enu_flu * m_R_flu2frd.transpose();
    const Eigen::Quaterniond q_ned_frd(R_ned_frd);

    px4_msgs::msg::VehicleOdometry odom_px4;
    odom_px4.timestamp = now_us_steady();
    odom_px4.timestamp_sample = odom_px4.timestamp;

    odom_px4.pose_frame = static_cast<uint8_t>(m_pose_frame);
    odom_px4.velocity_frame = static_cast<uint8_t>(m_velocity_frame);

    odom_px4.position[0] = static_cast<float>(p_ned.x());
    odom_px4.position[1] = static_cast<float>(p_ned.y());
    odom_px4.position[2] = static_cast<float>(p_ned.z());

    odom_px4.q[0] = static_cast<float>(q_ned_frd.w());
    odom_px4.q[1] = static_cast<float>(q_ned_frd.x());
    odom_px4.q[2] = static_cast<float>(q_ned_frd.y());
    odom_px4.q[3] = static_cast<float>(q_ned_frd.z());

    odom_px4.velocity[0] = NAN;
    odom_px4.velocity[1] = NAN;
    odom_px4.velocity[2] = NAN;

    odom_px4.angular_velocity[0] = NAN;
    odom_px4.angular_velocity[1] = NAN;
    odom_px4.angular_velocity[2] = NAN;

    m_px4_pub->publish(odom_px4);

    geometry_msgs::msg::TransformStamped t;
    t.header.stamp = msg->header.stamp;
    t.header.frame_id = m_control_frame;
    t.child_frame_id = m_base_frame;
    t.transform.translation.x = msg->pose.pose.position.x;
    t.transform.translation.y = msg->pose.pose.position.y;
    t.transform.translation.z = msg->pose.pose.position.z;
    t.transform.rotation = msg->pose.pose.orientation;
    m_tf_broadcaster->sendTransform(t);
}

uint64_t VioOdometryBridge::now_us_steady() {
    using clock = std::chrono::steady_clock;
    return std::chrono::time_point_cast<std::chrono::microseconds>(clock::now()).time_since_epoch().count();
}

} // namespace nav3d_px4_adapter
