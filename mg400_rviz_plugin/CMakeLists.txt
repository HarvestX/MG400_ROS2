cmake_minimum_required(VERSION 3.8)
project(mg400_rviz_plugin)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake_auto REQUIRED)
ament_auto_find_build_dependencies()
find_package(yaml-cpp REQUIRED)

set(CMAKE_AUTOMOC ON)

set(include_files
  include/mg400_rviz_plugin/panel_mg400_controller.hpp
  include/mg400_rviz_plugin/panel_servo_j.hpp
  include/mg400_rviz_plugin/param_identify.hpp)

qt5_wrap_cpp(include_wrapped ${include_files})

file(GLOB src_files RELATIVE ${CMAKE_CURRENT_SOURCE_DIR} src/*.cpp)
set(MY_LIB_NAME ${PROJECT_NAME})
ament_auto_add_library(${MY_LIB_NAME} SHARED ${src_files} ${include_wrapped})
target_link_libraries(${MY_LIB_NAME} yaml-cpp)

pluginlib_export_plugin_description_file(rviz_common plugins_description.xml)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)

  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(
    test_servo_j_panel_model
    test/test_servo_j_panel_model.cpp
    src/servo_j_panel_model.cpp)
  target_include_directories(test_servo_j_panel_model PRIVATE include)
  ament_target_dependencies(test_servo_j_panel_model sensor_msgs)
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()

  ament_add_gtest(test_controller_panel test/test_controller_panel.cpp
    SKIP_LINKING_MAIN_LIBRARIES
    ENV QT_QPA_PLATFORM=offscreen ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=187)
  if(TARGET test_controller_panel)
    target_link_libraries(test_controller_panel ${MY_LIB_NAME})
  endif()
  ament_add_gtest(test_param_identify test/test_param_identify.cpp
    SKIP_LINKING_MAIN_LIBRARIES
    ENV QT_QPA_PLATFORM=offscreen ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=188)
  if(TARGET test_param_identify)
    target_link_libraries(test_param_identify ${MY_LIB_NAME})
  endif()
endif()

install(FILES README.md DESTINATION share/${PROJECT_NAME})
ament_auto_package()
