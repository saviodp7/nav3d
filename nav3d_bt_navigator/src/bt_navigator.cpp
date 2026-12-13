#include "nav3d_bt_navigator/bt_navigator.hpp"

#include "nav3d_behavior_tree/bt_utils.hpp"
#include "nav3d_behavior_tree/plugins_list.hpp"
#include "nav3d_util/geometry_utils.hpp"
#include "nav3d_util/node_utils.hpp"
#include "nav3d_util/robot_utils.hpp"
#include "nav3d_util/string_utils.hpp"
#include "nav3d_util/vehicle_state_monitor.hpp"

#include <memory>
#include <string>
#include <utility>
#include <vector>

using nav3d_util::declare_parameter_if_not_declared;

namespace nav3d_bt_navigator {

BtNavigator::BtNavigator(rclcpp::NodeOptions options)
    : nav3d_util::LifecycleNode("bt_navigator", "", options.automatically_declare_parameters_from_overrides(true)),
      m_class_loader("nav3d_core", "nav3d_core::NavigatorBase") {
    RCLCPP_INFO(get_logger(), "Creating bt_navigator");

    declare_parameter_if_not_declared(this, "plugin_lib_names", rclcpp::ParameterValue(std::vector<std::string>{}));
    declare_parameter_if_not_declared(this, "transform_tolerance_s", rclcpp::ParameterValue(0.1));
    declare_parameter_if_not_declared(this, "global_frame", rclcpp::ParameterValue(std::string("map")));
    declare_parameter_if_not_declared(this, "robot_base_frame", rclcpp::ParameterValue(std::string("base_link")));
    declare_parameter_if_not_declared(this, "odom_topic", rclcpp::ParameterValue(std::string("odom")));
    declare_parameter_if_not_declared(this, "filter_duration_s", rclcpp::ParameterValue(0.3));
    declare_parameter_if_not_declared(this, "vehicle_state_topic", rclcpp::ParameterValue(std::string("uav/state")));
}

BtNavigator::~BtNavigator() {}

nav3d_util::CallbackReturn BtNavigator::on_configure(const rclcpp_lifecycle::State& state) {
    RCLCPP_INFO(get_logger(), "Configuring");

    nav3d_core::FeedbackUtils feedback_utils;
    try {
        feedback_utils.vehicle_state_monitor =
            std::make_shared<nav3d_util::VehicleStateMonitor>(*this, get_parameter("vehicle_state_topic").as_string());
    } catch (const std::exception& ex) {
        RCLCPP_ERROR(get_logger(), "Failed to configure the vehicle state monitor: %s", ex.what());
        return nav3d_util::CallbackReturn::FAILURE;
    }

    m_tf = std::make_shared<tf2_ros::Buffer>(get_clock());
    auto timer_interface =
        std::make_shared<tf2_ros::CreateTimerROS>(get_node_base_interface(), get_node_timers_interface());
    m_tf->setCreateTimerInterface(timer_interface);
    m_tf->setUsingDedicatedThread(true);
    m_tf_listener = std::make_shared<tf2_ros::TransformListener>(*m_tf, this, false);

    m_global_frame = get_parameter("global_frame").as_string();
    m_robot_frame = get_parameter("robot_base_frame").as_string();
    m_transform_tolerance_s = get_parameter("transform_tolerance_s").as_double();
    m_odom_topic = get_parameter("odom_topic").as_string();
    m_filter_duration_s = get_parameter("filter_duration_s").as_double();

    std::vector<std::string> plugin_lib_names;
    plugin_lib_names = nav3d_util::split(nav3d::details::BT_BUILTIN_PLUGINS, ';');

    auto user_defined_plugins = get_parameter("plugin_lib_names").as_string_array();
    plugin_lib_names.insert(plugin_lib_names.end(), user_defined_plugins.begin(), user_defined_plugins.end());

    feedback_utils.tf = m_tf;
    feedback_utils.global_frame = m_global_frame;
    feedback_utils.robot_frame = m_robot_frame;
    feedback_utils.transform_tolerance = m_transform_tolerance_s;

    auto node = shared_from_this();
    m_odom_smoother = std::make_shared<nav3d_util::OdomSmoother>(node, m_filter_duration_s, m_odom_topic);

    const std::vector<std::string> default_navigator_ids = {"navigate_to_pose"};
    const std::vector<std::string> default_navigator_types = {
        "nav3d_bt_navigator::NavigateToPoseNavigator",
    };

    std::vector<std::string> navigator_ids;
    declare_parameter_if_not_declared(node, "navigators", rclcpp::ParameterValue(default_navigator_ids));
    get_parameter("navigators", navigator_ids);
    if (navigator_ids == default_navigator_ids) {
        for (size_t i = 0; i < default_navigator_ids.size(); ++i) {
            declare_parameter_if_not_declared(node, default_navigator_ids[i] + ".plugin",
                                              rclcpp::ParameterValue(default_navigator_types[i]));
        }
    }

    for (size_t i = 0; i != navigator_ids.size(); i++) {
        try {
            std::string navigator_type = nav3d_util::get_plugin_type_param(node, navigator_ids[i]);
            RCLCPP_INFO(get_logger(), "Creating navigator id %s of type %s", navigator_ids[i].c_str(),
                        navigator_type.c_str());
            m_navigators.push_back(m_class_loader.createUniqueInstance(navigator_type));
            if (!m_navigators.back()->on_configure(node, plugin_lib_names, feedback_utils, &m_plugin_muxer,
                                                   m_odom_smoother)) {
                on_cleanup(state);
                return nav3d_util::CallbackReturn::FAILURE;
            }
        } catch (const std::exception& ex) {
            RCLCPP_FATAL(get_logger(),
                         "Failed to create navigator id %s."
                         " Exception: %s",
                         navigator_ids[i].c_str(), ex.what());
            on_cleanup(state);
            return nav3d_util::CallbackReturn::FAILURE;
        }
    }

    return nav3d_util::CallbackReturn::SUCCESS;
}

nav3d_util::CallbackReturn BtNavigator::on_activate(const rclcpp_lifecycle::State& state) {
    RCLCPP_INFO(get_logger(), "Activating");
    for (size_t i = 0; i != m_navigators.size(); i++) {
        if (!m_navigators[i]->on_activate()) {
            on_deactivate(state);
            return nav3d_util::CallbackReturn::FAILURE;
        }
    }

    createBond();

    return nav3d_util::CallbackReturn::SUCCESS;
}

nav3d_util::CallbackReturn BtNavigator::on_deactivate(const rclcpp_lifecycle::State& /*state*/) {
    RCLCPP_INFO(get_logger(), "Deactivating");
    for (size_t i = 0; i != m_navigators.size(); i++) {
        if (!m_navigators[i]->on_deactivate()) {
            return nav3d_util::CallbackReturn::FAILURE;
        }
    }

    destroyBond();

    return nav3d_util::CallbackReturn::SUCCESS;
}

nav3d_util::CallbackReturn BtNavigator::on_cleanup(const rclcpp_lifecycle::State& /*state*/) {
    RCLCPP_INFO(get_logger(), "Cleaning up");

    m_tf_listener.reset();
    m_tf.reset();

    for (size_t i = 0; i != m_navigators.size(); i++) {
        if (!m_navigators[i]->on_cleanup()) {
            return nav3d_util::CallbackReturn::FAILURE;
        }
    }

    m_navigators.clear();
    RCLCPP_INFO(get_logger(), "Completed Cleaning up");
    return nav3d_util::CallbackReturn::SUCCESS;
}

nav3d_util::CallbackReturn BtNavigator::on_shutdown(const rclcpp_lifecycle::State& /*state*/) {
    RCLCPP_INFO(get_logger(), "Shutting down");
    return nav3d_util::CallbackReturn::SUCCESS;
}

} // namespace nav3d_bt_navigator

#include "rclcpp_components/register_node_macro.hpp"

RCLCPP_COMPONENTS_REGISTER_NODE(nav3d_bt_navigator::BtNavigator)