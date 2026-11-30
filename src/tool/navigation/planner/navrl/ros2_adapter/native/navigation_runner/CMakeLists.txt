cmake_minimum_required(VERSION 3.16)
project(navigation_runner)

# Native implementation; upstream is only a reference baseline.
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(onboard_detector REQUIRED)
find_package(map_manager REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(rosidl_default_generators REQUIRED)

# Preserve the upstream service identity consumed by safeAction.h.
rosidl_generate_interfaces(${PROJECT_NAME}
  "srv/GetSafeAction.srv"
  "srv/GetSafeActionChecked.srv"
  DEPENDENCIES geometry_msgs)
add_library(navrl_safe_action SHARED
  "src/safe_action.cpp")
target_include_directories(navrl_safe_action PRIVATE "${CMAKE_CURRENT_SOURCE_DIR}/include")
ament_target_dependencies(navrl_safe_action
  rclcpp onboard_detector map_manager visualization_msgs geometry_msgs)
rosidl_get_typesupport_target(typesupport ${PROJECT_NAME} "rosidl_typesupport_cpp")
target_link_libraries(navrl_safe_action "${typesupport}")
add_executable(safe_action_node "src/safe_action_node.cpp")
target_include_directories(safe_action_node PRIVATE "${CMAKE_CURRENT_SOURCE_DIR}/include")
ament_target_dependencies(safe_action_node rclcpp onboard_detector map_manager
  visualization_msgs geometry_msgs)
target_link_libraries(safe_action_node navrl_safe_action "${typesupport}")
install(TARGETS navrl_safe_action
  ARCHIVE DESTINATION lib LIBRARY DESTINATION lib RUNTIME DESTINATION bin)
install(TARGETS safe_action_node DESTINATION lib/${PROJECT_NAME})
ament_export_dependencies(rosidl_default_runtime)
install(FILES python/navrl_observation.py python/navrl_cycle.py python/navrl_services.py DESTINATION share/${PROJECT_NAME}/python)
install(FILES LICENSE.upstream provenance.json DESTINATION share/${PROJECT_NAME})
ament_package()
