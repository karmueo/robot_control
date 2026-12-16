cmake_minimum_required(VERSION 3.5)
project(rm_driver)

# Default to C99
if(NOT CMAKE_C_STANDARD)
  set(CMAKE_C_STANDARD 99)
endif()

# Default to C++14
if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 14)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(PkgConfig REQUIRED)
pkg_check_modules(JSONCPP REQUIRED IMPORTED_TARGET jsoncpp)
find_package(Boost REQUIRED)
find_package(std_srvs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(rm_ros_interfaces REQUIRED)

string(TOLOWER "${CMAKE_SYSTEM_PROCESSOR}" RM_SYSTEM_PROCESSOR)
if(RM_SYSTEM_PROCESSOR MATCHES "^(x86_64|amd64)$")
  set(RM_API_ARCH_DIRECTORY "linux_x86_c++_v1.1.7")
elseif(RM_SYSTEM_PROCESSOR MATCHES "^(aarch64|arm64)$")
  set(RM_API_ARCH_DIRECTORY "linux_arm64_c++_v1.1.7")
else()
  message(FATAL_ERROR
    "Unsupported target architecture '${CMAKE_SYSTEM_PROCESSOR}'. "
    "The RM SDK is available only for x86-64 and AArch64.")
endif()

set(RM_API_LIBRARY
  "${CMAKE_CURRENT_SOURCE_DIR}/lib/${RM_API_ARCH_DIRECTORY}/libapi_cpp.so")

include_directories(
  ${PROJECT_SOURCE_DIR}
  ${PROJECT_SOURCE_DIR}/include
  ${PROJECT_SOURCE_DIR}/include/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(Threads REQUIRED)
  ament_add_gtest(test_joint_command test/test_joint_command.cpp)
  ament_add_gtest(test_keepout test/test_keepout.cpp)
  ament_add_gtest(test_guarded_dispatch test/test_guarded_dispatch.cpp)
  if(TARGET test_guarded_dispatch)
    target_link_libraries(test_guarded_dispatch Threads::Threads)
  endif()
  ament_add_gtest(test_connection test/test_connection.cpp)
  ament_add_gtest(test_udp_feedback test/test_udp_feedback.cpp)
  if(TARGET test_udp_feedback)
    ament_target_dependencies(test_udp_feedback rm_ros_interfaces)
    target_link_libraries(test_udp_feedback Threads::Threads)
  endif()
  find_package(ament_lint_auto REQUIRED)
  # Preserve the original notices and formatting of the bundled RealMan SDK.
  # Keep cppcheck enabled for these headers and lint all driver-owned files.
  set(rm_sdk_headers
    include/rm_driver/rm_define.h
    include/rm_driver/rm_interface.h
    include/rm_driver/rm_interface_global.h
    include/rm_driver/rm_service.h
    include/rm_driver/rm_version.h)
  set(ament_cmake_cpplint_ADDITIONAL_EXCLUDE ${rm_sdk_headers})
  set(ament_cmake_uncrustify_ADDITIONAL_EXCLUDE ${rm_sdk_headers})
  list(APPEND AMENT_LINT_AUTO_EXCLUDE ament_cmake_copyright)
  ament_lint_auto_find_test_dependencies()
  ament_copyright(EXCLUDE ${rm_sdk_headers})
endif()
add_executable(rm_driver src/rm_driver.cpp src/active_envelope.cpp)
target_link_libraries(rm_driver ${RM_API_LIBRARY} PkgConfig::JSONCPP Boost::boost)

set_target_properties(rm_driver PROPERTIES
  BUILD_RPATH "${CMAKE_CURRENT_SOURCE_DIR}/lib/${RM_API_ARCH_DIRECTORY}"
  INSTALL_RPATH "$ORIGIN/.."
)

ament_target_dependencies(rm_driver rclcpp std_srvs std_msgs sensor_msgs rm_ros_interfaces)

install(TARGETS  rm_driver  DESTINATION lib/${PROJECT_NAME})
install(FILES ${RM_API_LIBRARY} DESTINATION lib)

install(DIRECTORY launch config
  DESTINATION share/${PROJECT_NAME})
ament_package()
