cmake_minimum_required(VERSION 3.8)
project(auto_aim_bringup)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rviz_common REQUIRED)
find_package(Qt5 REQUIRED COMPONENTS Widgets)

add_executable(experiment_rviz src/experiment_rviz.cpp)
target_compile_features(experiment_rviz PRIVATE cxx_std_14)
ament_target_dependencies(experiment_rviz rclcpp rviz_common)
target_link_libraries(experiment_rviz Qt5::Widgets)
install(TARGETS experiment_rviz DESTINATION lib/${PROJECT_NAME})

install(
  DIRECTORY launch params rviz plotjuggler
  DESTINATION share/${PROJECT_NAME}
)

install(PROGRAMS
  scripts/experiment_console.py scripts/experiment_telemetry.py scripts/experiment_motion.py
  scripts/experiment_plotjuggler.py scripts/experiment_single_armor_aimer.py
  DESTINATION lib/${PROJECT_NAME}
)

install(FILES scripts/experiment_parameters.py DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_experiment test/test_experiment.py TIMEOUT 60
    APPEND_ENV PYTHONPATH=${CMAKE_CURRENT_SOURCE_DIR}/scripts
    ENV ROS_DOMAIN_ID=196 ROS_LOCALHOST_ONLY=1 RMW_IMPLEMENTATION=rmw_fastrtps_cpp)
endif()

ament_package()
