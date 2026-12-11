cmake_minimum_required(VERSION 3.20)
project(tf_visual_tools)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(ament_cmake_ros REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rviz_common REQUIRED)
find_package(std_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rviz2 REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(interactive_markers REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(tf2_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(ament_cmake_python REQUIRED)
ament_get_python_install_dir(PYTHON_INSTALL_DIR)

rosidl_generate_interfaces(${PROJECT_NAME}
  srv/Snapshot.srv
  DEPENDENCIES geometry_msgs
)

set(CMAKE_AUTOMOC ON)
qt5_wrap_cpp(MOC_FILES
  include/tf_visual_tools/tf_visual_tools_gui.hpp
)

add_library(tf_visual_tools_gui 
  src/tf_visual_tools_gui.cpp 
  src/gui_remote_receiver.cpp
  src/tf_manager.cpp
  src/tf_snapshot.cpp
  ${MOC_FILES})

target_include_directories(tf_visual_tools_gui PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
ament_target_dependencies(tf_visual_tools_gui
  pluginlib
  rviz_common
  visualization_msgs
  interactive_markers
  tf2
  tf2_ros
  tf2_msgs
  rclcpp
  geometry_msgs
  std_msgs
  std_srvs
)
rosidl_get_typesupport_target(tf_visual_tools_typesupport ${PROJECT_NAME} rosidl_typesupport_cpp)
install(TARGETS tf_visual_tools_gui
        EXPORT export_tf_visual_tools
        ARCHIVE DESTINATION lib
        LIBRARY DESTINATION lib
        RUNTIME DESTINATION bin
)
add_executable(tf_publisher_node src/tf_publisher.cpp src/tf_manager.cpp)
ament_target_dependencies(tf_publisher_node
  rclcpp
  tf2
  tf2_ros
  visualization_msgs
  std_msgs
  tf2_msgs
)
target_link_libraries(tf_publisher_node tf_visual_tools_gui)

add_executable(tf_import_probe src/tf_import_probe.cpp)
ament_target_dependencies(tf_import_probe rclcpp tf2 tf2_geometry_msgs)
target_link_libraries(tf_import_probe tf_visual_tools_gui)
target_link_libraries(tf_visual_tools_gui ${tf_visual_tools_typesupport})
install(TARGETS tf_publisher_node tf_import_probe
  DESTINATION lib/${PROJECT_NAME}
)
install(DIRECTORY include/
        DESTINATION include
)
install(FILES plugin_description.xml
        DESTINATION share/${PROJECT_NAME}
)
install(DIRECTORY 
            launch
            config
        DESTINATION share/${PROJECT_NAME}
)
install(PROGRAMS scripts/isolate_static_tf_publisher.sh
                 scripts/resolve_original_parameters.py
                 scripts/publisher_command.py
                 scripts/restart_publisher.py
                 scripts/inspect_tf_publishers.py
                 scripts/set_ros_parameter.py
                 scripts/verify_tf_restoration.py
                 scripts/save_lidar_calibration.py
        DESTINATION lib/${PROJECT_NAME})
ament_export_include_directories(include)
ament_export_targets(export_tf_visual_tools)
pluginlib_export_plugin_description_file(rviz_common plugin_description.xml)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  find_package(ament_cmake_pytest REQUIRED)
  # Avoid unrelated globally installed pytest plugins with incompatible APIs.
  set(test_environment
    PYTEST_DISABLE_PLUGIN_AUTOLOAD=1
    ROS_LOG_DIR=${CMAKE_CURRENT_BINARY_DIR}/ros_test_logs
  )
  foreach(proxy_case IN ITEMS dynamic_override_latest_restore_and_timestamp
                              legacy_topics_and_snapshot_mismatch_are_rejected
                              static_is_not_periodically_republished
                              static_update_restore_and_complete_snapshot)
    ament_add_pytest_test(test_proxy_${proxy_case} test/test_calibration_proxy.py
      TIMEOUT 40
      ENV ${test_environment} ROS_DOMAIN_ID=172 PYTEST_ADDOPTS=-k${proxy_case}
    )
    set_tests_properties(test_proxy_${proxy_case} PROPERTIES RESOURCE_LOCK calibration_proxy_domain)
  endforeach()
  ament_add_pytest_test(test_generic_tf test/test_generic_tf.py
    TIMEOUT 40
    ENV ${test_environment} ROS_DOMAIN_ID=173
  )
  ament_add_pytest_test(test_save_lidar_calibration test/test_save_lidar_calibration.py
    ENV ${test_environment}
  )
  ament_add_pytest_test(test_verify_tf_restoration test/test_verify_tf_restoration.py
    ENV ${test_environment}
  )
  ament_add_pytest_test(test_takeover_restoration test/test_takeover_restoration.py
    TIMEOUT 90
    ENV ${test_environment} ROS_DOMAIN_ID=171 ROS_LOCALHOST_ONLY=1
  )
  ament_add_pytest_test(test_takeover_helpers test/test_takeover_helpers.py
    TIMEOUT 30
    ENV ${test_environment} ROS_DOMAIN_ID=173 ROS_LOCALHOST_ONLY=1
  )
  # the following line skips the linter which checks for copyrights
  # comment the line when a copyright and license is added to all source files
  set(ament_cmake_copyright_FOUND TRUE)
  # the following line skips cpplint (only works in a git repo)
  # comment the line when this package is in a git repo and when
  # a copyright and license is added to all source files
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package(CONFIG_EXTRAS cmake/python_path.cmake)
