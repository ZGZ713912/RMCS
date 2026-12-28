cmake_minimum_required(VERSION 3.22)
project(realsense_camera)

set(CMAKE_EXPORT_COMPILE_COMMANDS ON)
set(CMAKE_CXX_STANDARD 23)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
    add_compile_options(-O3 -Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(rclcpp REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rmcs_executor REQUIRED)

# Header-only driver target usable by downstream packages (like hikcamera).
add_library(${PROJECT_NAME}_driver INTERFACE)
target_include_directories(${PROJECT_NAME}_driver INTERFACE
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>
)
target_link_libraries(${PROJECT_NAME}_driver INTERFACE Eigen3::Eigen)

# RMCS executor component plugin.
add_library(${PROJECT_NAME}_component SHARED
    src/realsense_d435i_component.cpp
)
target_include_directories(${PROJECT_NAME}_component
    PRIVATE
        ${rmcs_executor_INCLUDE_DIRS}
)
target_link_libraries(${PROJECT_NAME}_component
    PUBLIC
        ${PROJECT_NAME}_driver
        rclcpp::rclcpp
        pluginlib::pluginlib
        ${rmcs_executor_LIBRARIES}
)

# Standalone CLI probe utility for bench verification.
add_executable(realsense_d435i_probe
    tool/d435i_probe.cpp
)
target_link_libraries(realsense_d435i_probe PRIVATE ${PROJECT_NAME}_driver)

install(
    DIRECTORY include/
    DESTINATION include
)
install(
    TARGETS ${PROJECT_NAME}_driver ${PROJECT_NAME}_component
    EXPORT export_${PROJECT_NAME}
    LIBRARY DESTINATION lib
    ARCHIVE DESTINATION lib
    RUNTIME DESTINATION bin
)
install(
    TARGETS realsense_d435i_probe
    DESTINATION lib/${PROJECT_NAME}
)

pluginlib_export_plugin_description_file(rmcs_executor plugins.xml)

ament_export_include_directories(include)
ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_dependencies(Eigen3 rclcpp pluginlib rmcs_executor)

ament_package()
