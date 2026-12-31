cmake_minimum_required(VERSION 3.22)
project(strataslam_ros)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
find_package(strataslam_core REQUIRED)
# The simulator is optional: without it (colcon build --packages-ignore strataslam_sim) the node, the launch
# files and the vocabulary trainer build, but not the bag exporter nor the tests that run on its bags.
find_package(strataslam_sim QUIET)
find_package(strataslam_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_msgs REQUIRED)
find_package(message_filters REQUIRED)
find_package(std_srvs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(diagnostic_msgs REQUIRED)
find_package(rosbag2_cpp REQUIRED)
find_package(rosbag2_compression REQUIRED)
find_package(rosbag2_storage REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(Python3 REQUIRED COMPONENTS Interpreter Development)
set(PYBIND11_FINDPYTHON ON)
find_package(pybind11 REQUIRED)

# Same warning policy as the core (spec 12.9); ROS headers are system headers, so this covers our code.
set(STRATASLAM_WARNINGS -Wall -Wextra -Werror)

# ---- node (composable) ----
add_library(strataslam_node SHARED src/strataslam_node.cpp)
target_link_libraries(strataslam_node PUBLIC strataslam::core)
# The packages' exported targets, not ament_target_dependencies (gone in ROS 2 Lyrical).
target_link_libraries(strataslam_node PUBLIC rclcpp::rclcpp rclcpp_components::component ${sensor_msgs_TARGETS}
  ${nav_msgs_TARGETS} ${geometry_msgs_TARGETS} ${visualization_msgs_TARGETS} tf2_ros::tf2_ros ${tf2_msgs_TARGETS} ${diagnostic_msgs_TARGETS} message_filters::message_filters
  ${std_srvs_TARGETS} ${std_msgs_TARGETS} ${strataslam_msgs_TARGETS} rosbag2_cpp::rosbag2_cpp rosbag2_compression::rosbag2_compression
  rosbag2_storage::rosbag2_storage ament_index_cpp::ament_index_cpp)
target_compile_options(strataslam_node PRIVATE ${STRATASLAM_WARNINGS})
rclcpp_components_register_node(strataslam_node PLUGIN "strataslam_ros::StrataslamNode" EXECUTABLE strataslam_node_exe)
install(TARGETS strataslam_node LIBRARY DESTINATION lib ARCHIVE DESTINATION lib RUNTIME DESTINATION bin)

# ---- simulator bag exporter ----
if(strataslam_sim_FOUND)
  add_executable(strataslam_sim_export_bag src/sim_bag_exporter.cpp)
  target_link_libraries(strataslam_sim_export_bag PRIVATE strataslam::sim strataslam::core)
  target_link_libraries(strataslam_sim_export_bag PRIVATE rclcpp::rclcpp rosbag2_cpp::rosbag2_cpp ${sensor_msgs_TARGETS}
    ${geometry_msgs_TARGETS} ${nav_msgs_TARGETS} ${tf2_msgs_TARGETS} ${strataslam_msgs_TARGETS})
  target_compile_options(strataslam_sim_export_bag PRIVATE ${STRATASLAM_WARNINGS})
  install(TARGETS strataslam_sim_export_bag RUNTIME DESTINATION lib/${PROJECT_NAME})
else()
  message(STATUS "strataslam_sim not found: strataslam_sim_export_bag and the tests on simulated bags are not built")
  # In CI a test that is left out is a failure, not a line in the log (re-audit TEST-10).
  if(BUILD_TESTING AND "$ENV{STRATASLAM_TEST_STRICT}" STREQUAL "1")
    message(FATAL_ERROR "STRATASLAM_TEST_STRICT=1: the tests on simulated bags need strataslam_sim")
  endif()
endif()

# ---- vocabulary trainer ----
add_executable(strataslam_vocab_train src/vocab_train.cpp)
# Images through strataslam::image_io (libpng, libjpeg), not OpenCV's imgcodecs, which loads GPL code (ADR-0047).
target_link_libraries(strataslam_vocab_train PRIVATE strataslam::core strataslam::image_io)
target_compile_options(strataslam_vocab_train PRIVATE ${STRATASLAM_WARNINGS})

install(TARGETS strataslam_vocab_train RUNTIME DESTINATION lib/${PROJECT_NAME})

# ---- python package + pybind11 module ----
ament_python_install_package(${PROJECT_NAME})
# NO_EXTRAS: no link-time optimization (its lto-wrapper notes went to stderr on every build).
pybind11_add_module(_strataslam_py MODULE NO_EXTRAS src/py_module.cpp)
target_link_libraries(_strataslam_py PRIVATE strataslam::core)
target_compile_options(_strataslam_py PRIVATE ${STRATASLAM_WARNINGS})
install(TARGETS _strataslam_py DESTINATION ${PYTHON_INSTALL_DIR}/${PROJECT_NAME})

install(DIRECTORY launch profiles vocabularies config DESTINATION share/${PROJECT_NAME})
# Live view in Rerun (viewer:=true); Rerun itself is a pip package (see docs/user/mapping.md).
install(PROGRAMS scripts/strataslam_viewer DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  find_package(launch_testing_ament_cmake REQUIRED)
  find_package(ament_cmake_gtest REQUIRED)
  # The message builders for standard viewers (header only): no node, no ROS graph.
  ament_add_gtest(test_standard_views test/test_standard_views.cpp)
  target_link_libraries(test_standard_views strataslam::core rclcpp::rclcpp ${sensor_msgs_TARGETS}
    ${geometry_msgs_TARGETS} ${visualization_msgs_TARGETS} ${strataslam_msgs_TARGETS})
  target_compile_options(test_standard_views PRIVATE ${STRATASLAM_WARNINGS})
  # A LiDAR scan held until the IMU covers its sweep (header only).
  ament_add_gtest(test_sweep_hold test/test_sweep_hold.cpp)
  target_compile_options(test_sweep_hold PRIVATE ${STRATASLAM_WARNINGS})
  # What is dropped when the frames come faster than they are processed (header only).
  ament_add_gtest(test_load_policy test/test_load_policy.cpp)
  target_compile_options(test_load_policy PRIVATE ${STRATASLAM_WARNINGS})
  # The queue of the saves (header only).
  ament_add_gtest(test_save_queue test/test_save_queue.cpp)
  target_compile_options(test_save_queue PRIVATE ${STRATASLAM_WARNINGS})
  # A command run beside the node (header only).
  ament_add_gtest(test_run_command test/test_run_command.cpp)
  target_compile_options(test_run_command PRIVATE ${STRATASLAM_WARNINGS})
  ament_add_pytest_test(test_profiles test/test_profiles.py TIMEOUT 120)
  ament_add_pytest_test(test_launch_validation test/test_launch_validation.py TIMEOUT 120)
  ament_add_pytest_test(test_viewer test/test_viewer.py TIMEOUT 120)
  ament_add_pytest_test(test_viewer_configs test/test_viewer_configs.py TIMEOUT 60)
  ament_add_pytest_test(test_malformed_clouds test/test_malformed_clouds.py TIMEOUT 180)
  ament_add_pytest_test(test_extra_lidars test/test_extra_lidars.py TIMEOUT 180)
  ament_add_pytest_test(test_extra_cameras test/test_extra_cameras.py TIMEOUT 180)
  ament_add_pytest_test(test_imu_backup test/test_imu_backup.py TIMEOUT 180)
  ament_add_pytest_test(test_second_sensors test/test_second_sensors.py TIMEOUT 180)
  ament_add_pytest_test(test_diagnostics test/test_diagnostics.py TIMEOUT 180)
  ament_add_pytest_test(test_imu_start test/test_imu_start.py TIMEOUT 180)
  ament_add_pytest_test(test_color_encodings test/test_color_encodings.py TIMEOUT 180)
  ament_add_pytest_test(test_launch_instances test/test_launch_instances.py TIMEOUT 400)
  ament_add_pytest_test(test_planar_inputs test/test_planar_inputs.py TIMEOUT 300)
  ament_add_pytest_test(test_tf_tree test/test_tf_tree.py TIMEOUT 240)
  ament_add_pytest_test(test_odometry_chain test/test_odometry_chain.py TIMEOUT 900)
  if(strataslam_sim_FOUND)
    ament_add_pytest_test(test_node_with_profiles test/test_node_with_profiles.py TIMEOUT 900)
    ament_add_pytest_test(test_doctor_bags test/test_doctor_bags.py TIMEOUT 900)
    ament_add_pytest_test(test_sim_export test/test_sim_export.py TIMEOUT 600)
    ament_add_pytest_test(test_standard_topics test/test_standard_topics.py TIMEOUT 900)
    ament_add_pytest_test(test_published_vs_truth test/test_published_vs_truth.py TIMEOUT 900)
    ament_add_pytest_test(test_autosave test/test_autosave.py TIMEOUT 300)
    ament_add_pytest_test(test_live_input test/test_live_input.py TIMEOUT 300)
    ament_add_pytest_test(test_continue_map test/test_continue_map.py TIMEOUT 600)
    ament_add_pytest_test(test_compressed_bags test/test_compressed_bags.py TIMEOUT 300)
    ament_add_pytest_test(test_bag_services test/test_bag_services.py TIMEOUT 400)
    ament_add_pytest_test(test_offline_tf test/test_offline_tf.py TIMEOUT 300)
    ament_add_pytest_test(test_gnss test/test_gnss.py TIMEOUT 300)
  endif()
endif()

ament_package()
