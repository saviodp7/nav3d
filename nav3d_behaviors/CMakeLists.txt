cmake_minimum_required(VERSION 3.5)
project(nav3d_behaviors)

find_package(ament_cmake REQUIRED)
find_package(nav3d_common REQUIRED)
find_package(nav3d_core REQUIRED)
find_package(nav3d_msgs REQUIRED)
find_package(nav3d_util REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)

nav3d_package()

add_library(behavior_server_core SHARED src/behavior_server.cpp)
target_include_directories(
    behavior_server_core PUBLIC "$<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>"
                                "$<INSTALL_INTERFACE:include/${PROJECT_NAME}>"
)
target_link_libraries(
    behavior_server_core
    PUBLIC nav3d_core::nav3d_core
           nav3d_util::nav3d_util_core
           pluginlib::pluginlib
           rclcpp::rclcpp
           rclcpp_lifecycle::rclcpp_lifecycle
           tf2_ros::tf2_ros
    PRIVATE rclcpp_components::component
)

add_executable(behavior_server src/main.cpp)
target_link_libraries(behavior_server PRIVATE rclcpp::rclcpp behavior_server_core)
rclcpp_components_register_nodes(behavior_server_core "nav3d_behaviors::BehaviorServer")

add_library(nav3d_takeoff_behavior SHARED plugins/takeoff.cpp)
target_include_directories(
    nav3d_takeoff_behavior
    PRIVATE "$<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>" "$<INSTALL_INTERFACE:include/${PROJECT_NAME}>"
)
target_link_libraries(
    nav3d_takeoff_behavior
    PRIVATE nav3d_core::nav3d_core
            ${nav3d_msgs_TARGETS}
            ${nav_msgs_TARGETS}
            nav3d_util::nav3d_util_core
            pluginlib::pluginlib
            rclcpp::rclcpp
            rclcpp_action::rclcpp_action
            rclcpp_lifecycle::rclcpp_lifecycle
            tf2::tf2
)
pluginlib_export_plugin_description_file(nav3d_core behavior_plugin.xml)

install(
    TARGETS behavior_server_core nav3d_takeoff_behavior
    EXPORT behavior_server_core
    ARCHIVE DESTINATION lib
    LIBRARY DESTINATION lib
    RUNTIME DESTINATION bin
)
install(TARGETS behavior_server RUNTIME DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY include/ DESTINATION include/${PROJECT_NAME})

ament_export_include_directories(include/${PROJECT_NAME})
ament_export_targets(behavior_server_core)
ament_export_dependencies(
    nav3d_core
    nav3d_msgs
    nav3d_util
    nav_msgs
    pluginlib
    rclcpp
    rclcpp_action
    rclcpp_lifecycle
    tf2
    tf2_ros
)
ament_package()
