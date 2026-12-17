cmake_minimum_required(VERSION 3.8)
project(dual_crx_control)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
find_package(pybind11_vendor REQUIRED)
find_package(Python3 REQUIRED COMPONENTS Interpreter Development.Module)
find_package(pybind11 REQUIRED)
find_package(ruckig REQUIRED)

ament_python_install_package(${PROJECT_NAME} PACKAGE_DIR src/${PROJECT_NAME})

pybind11_add_module(_ruckig src/ruckig_binding.cpp)
target_link_libraries(_ruckig PRIVATE ruckig::ruckig)
install(TARGETS _ruckig LIBRARY DESTINATION "${PYTHON_INSTALL_DIR}/${PROJECT_NAME}")

install(PROGRAMS
  scripts/teleop/admittance_hand_guiding.py
  scripts/nodes/collision_force_limiter.py
  scripts/nodes/stream_recovery.py
  scripts/setup/move_to_default_pose.py
  scripts/setup/check_payload.py
  scripts/setup/check_hardware.py
  scripts/setup/check_motion.py
  scripts/setup/check_contact_stop.py
  scripts/teleop/keyboard_control.py
  scripts/preplanned_trajectory/joint_sine.py
  scripts/preplanned_trajectory/joint_step.py
  scripts/preplanned_trajectory/cartesian_probe.py
  scripts/preplanned_trajectory/cartesian_sine.py
  scripts/preplanned_trajectory/cartesian_circle.py
  scripts/preplanned_trajectory/facing_circle.py
  scripts/nodes/interpolation_node
  scripts/analysis/record_joint_streams.py
  scripts/analysis/analyze_latency.py
  scripts/analysis/make_report.py
  scripts/analysis/live_wrench.py
  DESTINATION lib/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(single_arm test/test_single_arm.py TIMEOUT 90
    ENV ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST OPENBLAS_NUM_THREADS=1 MPLCONFIGDIR=/tmp/dual_crx_matplotlib)
  ament_add_pytest_test(single_arm_launch test/test_single_arm_launch.py TIMEOUT 180
    ENV ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST OPENBLAS_NUM_THREADS=1)
  ament_add_pytest_test(admittance test/test_admittance_hand_guiding.py TIMEOUT 180
    ENV ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST OPENBLAS_NUM_THREADS=1)
  ament_add_pytest_test(collision_force_limiter test/test_collision_force_limiter.py TIMEOUT 90
    ENV ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST ROS_DOMAIN_ID=183)
  ament_add_pytest_test(collision_force_launch test/test_collision_force_launch.py TIMEOUT 180
    ENV ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST)
  ament_add_pytest_test(initial_pose test/test_initial_pose.py TIMEOUT 60)
  ament_add_pytest_test(initial_pose_motion test/test_initial_pose_motion.py TIMEOUT 60)
  ament_add_pytest_test(default_pose test/test_move_to_default_pose.py TIMEOUT 30)
  ament_add_pytest_test(ruckig_timing test/test_ruckig_timing.py TIMEOUT 60)
  ament_add_pytest_test(ruckig_binding test/test_ruckig_binding.py TIMEOUT 30)
  ament_add_pytest_test(quintic test/test_quintic.py TIMEOUT 60)
  ament_add_pytest_test(controller_limits test/test_controller_limits.py TIMEOUT 30)
  ament_add_pytest_test(payload_check test/test_payload_check.py TIMEOUT 60)
  ament_add_pytest_test(hardware_check test/test_hardware_check.py TIMEOUT 60)
  ament_add_pytest_test(contact_stop_check test/test_contact_stop_check.py TIMEOUT 30)
  ament_add_pytest_test(cartesian_probe test/test_cartesian_probe.py TIMEOUT 30)
  ament_add_pytest_test(runs test/test_runs.py TIMEOUT 30)
  ament_add_pytest_test(stream_recovery test/test_stream_recovery.py TIMEOUT 120
    ENV ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST)
  ament_add_pytest_test(interpolation_gate test/test_interpolation_gate.py TIMEOUT 60
    ENV ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST OPENBLAS_NUM_THREADS=1)
  ament_add_pytest_test(ruckig_mock_launch test/test_ruckig_mock_launch.py TIMEOUT 90
    ENV ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST)
  ament_add_pytest_test(motion_gate_launch test/test_motion_gate_launch.py TIMEOUT 180
    ENV ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST)
  ament_add_pytest_test(keyboard test/test_keyboard.py TIMEOUT 60
    ENV PYTHONDONTWRITEBYTECODE=1 OPENBLAS_NUM_THREADS=1)
  ament_add_pytest_test(motion_refactor test/test_motion_refactor.py TIMEOUT 60
    ENV PYTHONDONTWRITEBYTECODE=1 OPENBLAS_NUM_THREADS=1 MPLCONFIGDIR=/tmp/dual_crx_matplotlib)
  ament_add_pytest_test(profiles test/test_profiles.py TIMEOUT 30)
  ament_add_pytest_test(joint_tests test/test_joint_tests.py TIMEOUT 60
    ENV PYTHONDONTWRITEBYTECODE=1 OPENBLAS_NUM_THREADS=1 MPLCONFIGDIR=/tmp/dual_crx_matplotlib)
  ament_add_pytest_test(report test/test_report.py TIMEOUT 60)
  ament_add_pytest_test(motion_check test/test_motion_check.py TIMEOUT 120
    ENV OPENBLAS_NUM_THREADS=1)
  ament_add_pytest_test(check_motion_launch test/test_check_motion_launch.py TIMEOUT 300
    ENV ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST OPENBLAS_NUM_THREADS=1 MPLCONFIGDIR=/tmp/dual_crx_matplotlib)
endif()

install(
  DIRECTORY
    launch
    urdf
    rviz
    config
    templates
  DESTINATION share/${PROJECT_NAME}
  PATTERN "__pycache__" EXCLUDE
)

ament_package()
