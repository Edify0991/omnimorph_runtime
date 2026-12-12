cmake_minimum_required(VERSION 3.16)
project(joint_motor_test)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(rl_master REQUIRED)
find_package(yaml-cpp REQUIRED)

add_executable(joint_motor_test_runner
  src/main.cpp
  src/joint_motor_test_runner.cpp
)

target_include_directories(joint_motor_test_runner PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

ament_target_dependencies(joint_motor_test_runner
  ament_index_cpp
  rclcpp
  std_msgs
  rl_master
)

target_link_libraries(joint_motor_test_runner
  rl_master::rl_master_runtime
  yaml-cpp
)

if(BUILD_TESTING)
  add_executable(test_septic_trajectory test/test_septic_trajectory.cpp)
  target_include_directories(test_septic_trajectory PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/include
  )
  add_test(NAME septic_trajectory_math COMMAND test_septic_trajectory)

  add_executable(test_optional_cst_selection_dds_protocol
    test/test_optional_cst_selection_dds_protocol.cpp
  )
  ament_target_dependencies(test_optional_cst_selection_dds_protocol std_msgs rl_master)
  target_link_libraries(test_optional_cst_selection_dds_protocol rl_master::rl_master_runtime)
  add_test(NAME optional_cst_selection_dds_protocol COMMAND test_optional_cst_selection_dds_protocol)
endif()

install(TARGETS
  joint_motor_test_runner
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY include/
  DESTINATION include
)

install(DIRECTORY config docs launch
  DESTINATION share/${PROJECT_NAME}
)

install(PROGRAMS
  scripts/export_beyondmimic_reference.py
  scripts/analyze_jingchu01_acceptance.py
  DESTINATION lib/${PROJECT_NAME}
)

install(FILES README.md
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
