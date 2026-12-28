cmake_minimum_required(VERSION 3.22)
project(rmcs_elevation_mapping)

set(CMAKE_EXPORT_COMPILE_COMMANDS ON)
set(CMAKE_CXX_STANDARD 23)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
    add_compile_options(-O3 -Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(OpenCV REQUIRED)
find_package(rclcpp REQUIRED)
find_package(pluginlib REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(rmcs_executor REQUIRED)
find_package(rmcs_description REQUIRED)
find_package(fast_tf REQUIRED)
find_package(rmcs_utility REQUIRED)
find_package(realsense_camera REQUIRED)

add_library(${PROJECT_NAME}_component SHARED
    src/component.cpp
)
target_include_directories(${PROJECT_NAME}_component
    PRIVATE
        ${CMAKE_CURRENT_SOURCE_DIR}/src
        ${OpenCV_INCLUDE_DIRS}
        ${rmcs_executor_INCLUDE_DIRS}
        ${rmcs_description_INCLUDE_DIRS}
        ${fast_tf_INCLUDE_DIRS}
        ${rmcs_utility_INCLUDE_DIRS}
)
target_link_libraries(${PROJECT_NAME}_component
    PUBLIC
        realsense_camera::realsense_camera_driver
        Eigen3::Eigen
        ${OpenCV_LIBS}
        rclcpp::rclcpp
        pluginlib::pluginlib
        ${rmcs_executor_LIBRARIES}
        ${sensor_msgs_TARGETS}
        ${nav_msgs_TARGETS}
        ${rmcs_description_LIBRARIES}
        ${fast_tf_LIBRARIES}
        ${rmcs_utility_LIBRARIES}
)

install(
    TARGETS ${PROJECT_NAME}_component
    LIBRARY DESTINATION lib
    ARCHIVE DESTINATION lib
    RUNTIME DESTINATION bin
)
install(
    DIRECTORY config/ tool/ doc/
    DESTINATION share/${PROJECT_NAME}
    USE_SOURCE_PERMISSIONS
)

pluginlib_export_plugin_description_file(rmcs_executor plugins.xml)

ament_package()
