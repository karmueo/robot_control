cmake_minimum_required(VERSION 3.16)
project(usb_camera)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
add_compile_options(-Wall -Wextra -Wpedantic)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rcl_interfaces REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(Threads REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(rosidl_default_generators REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/TimestampStatus.msg" DEPENDENCIES builtin_interfaces)
rosidl_get_typesupport_target(cpp_typesupport ${PROJECT_NAME} rosidl_typesupport_cpp)
ament_export_dependencies(rosidl_default_runtime)

add_library(usb_camera_v4l2 STATIC src/v4l2_camera.cpp)
target_include_directories(usb_camera_v4l2 PUBLIC include)
target_link_libraries(usb_camera_v4l2 PUBLIC Threads::Threads)

add_executable(usb_camera_node src/usb_camera_node.cpp)
target_link_libraries(usb_camera_node usb_camera_v4l2 "${cpp_typesupport}")
ament_target_dependencies(usb_camera_node rclcpp rcl_interfaces sensor_msgs)

install(TARGETS usb_camera_node DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY config launch DESTINATION share/${PROJECT_NAME})
install(FILES README.md DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_v4l2_camera test/test_v4l2_camera.cpp)
  if(TARGET test_v4l2_camera)
    target_link_libraries(test_v4l2_camera usb_camera_v4l2 "${cpp_typesupport}")
  endif()
  ament_add_gtest(test_latest_frame_buffer test/test_latest_frame_buffer.cpp)
  if(TARGET test_latest_frame_buffer)
    target_include_directories(test_latest_frame_buffer PRIVATE include)
    target_link_libraries(test_latest_frame_buffer Threads::Threads)
  endif()
endif()

ament_package()
