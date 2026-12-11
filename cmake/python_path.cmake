if(DEFINED ENV{AMENT_PREFIX_PATH})
  ament_environment_hooks("${CMAKE_CURRENT_SOURCE_DIR}/cmake/python_path.sh")
endif()
