cmake_minimum_required(VERSION 3.8)
project(omnibot_arm)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
find_package(rclpy REQUIRED)

# Install Python scripts
install(
  PROGRAMS
    scripts/arm_driver_node.py
    scripts/arm_joint_state_mirror.py
    scripts/arm_math.py
    scripts/arm_safety.py
    scripts/feetech_bus.py
    scripts/leader_follow.py
    scripts/leader_teleop_node.py
    scripts/servo_offsets.py
    scripts/lerobot_calibration_to_yaml.py
    scripts/arm_sim_logic.py
    scripts/arm_sim_driver_node.py
    scripts/arm_sim_scripted_move.py
  DESTINATION lib/${PROJECT_NAME}
)

# Install launch files
install(
  DIRECTORY launch/
  DESTINATION share/${PROJECT_NAME}/launch
)

# Install config files
install(
  DIRECTORY config/
  DESTINATION share/${PROJECT_NAME}/config
)

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_arm_driver
    test/test_arm_driver.py
    TIMEOUT 60
  )
  ament_add_pytest_test(test_arm_safety
    test/test_arm_safety.py
    TIMEOUT 60
  )
  ament_add_pytest_test(test_arm_bus
    test/test_arm_bus.py
    TIMEOUT 60
  )
  ament_add_pytest_test(test_leader_follow
    test/test_leader_follow.py
    TIMEOUT 60
  )
  ament_add_pytest_test(test_servo_offsets
    test/test_servo_offsets.py
    TIMEOUT 60
  )
  ament_add_pytest_test(test_arm_sim
    test/test_arm_sim.py
    TIMEOUT 60
  )
endif()

ament_package()
