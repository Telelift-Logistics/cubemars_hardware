cmake_minimum_required(VERSION 3.16)
project(cubemars_hardware LANGUAGES CXX)

if(CMAKE_CXX_COMPILER_ID MATCHES "(GNU|Clang)")
  add_compile_options(-Wall -Wextra)
endif()

# find dependencies
set(THIS_PACKAGE_INCLUDE_DEPENDS
  hardware_interface
  pluginlib
  rclcpp
  rclcpp_lifecycle
  rclcpp_action
  univan_control_msgs
  realtime_tools
  control_msgs
  univan_db_msgs
  std_msgs
)
find_package(ament_cmake REQUIRED)
foreach(Dependency IN ITEMS ${THIS_PACKAGE_INCLUDE_DEPENDS})
  find_package(${Dependency} REQUIRED)
endforeach()

## COMPILE
add_library(
  cubemars_hardware
  SHARED
  src/system.cpp
  src/can.cpp
)
target_compile_features(cubemars_hardware PUBLIC cxx_std_17)
target_include_directories(cubemars_hardware PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/cubemars_hardware>)
ament_target_dependencies(
  cubemars_hardware PUBLIC
  ${THIS_PACKAGE_INCLUDE_DEPENDS}
)

# Causes the visibility macros to use dllexport rather than dllimport,
# which is appropriate when building the dll but not consuming it.
target_compile_definitions(${PROJECT_NAME} PRIVATE "CUBEMARS_HARDWARE_BUILDING_DLL")

# Export hardware plugins
pluginlib_export_plugin_description_file(hardware_interface cubemars_hardware.xml)

## INSTALL
install(
  DIRECTORY include/
  DESTINATION include/${PROJECT_NAME}
)
install(TARGETS cubemars_hardware
  EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)
install(FILES LICENSE NOTICE
  DESTINATION share/${PROJECT_NAME}
)

## TESTS
if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_limit_sensor test/test_limit_sensor.cpp)
  target_include_directories(test_limit_sensor PRIVATE
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>)
  target_compile_features(test_limit_sensor PUBLIC cxx_std_17)
  ament_target_dependencies(test_limit_sensor univan_control_msgs)
  ament_add_gtest(test_calibration_target test/test_calibration_target.cpp)
  target_include_directories(test_calibration_target PRIVATE
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>)
  target_compile_features(test_calibration_target PUBLIC cxx_std_17)
  ament_target_dependencies(test_calibration_target univan_control_msgs)
  ament_add_gtest(test_top_limit test/test_top_limit.cpp)
  target_include_directories(test_top_limit PRIVATE
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>)
  target_compile_features(test_top_limit PUBLIC cxx_std_17)
  ament_target_dependencies(test_top_limit univan_control_msgs)
  ament_add_gtest(test_lift_action test/test_lift_action.cpp)
  target_include_directories(test_lift_action PRIVATE
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>)
  target_compile_features(test_lift_action PUBLIC cxx_std_17)
  ament_target_dependencies(test_lift_action univan_control_msgs)
  ament_add_gtest(test_motion_direction test/test_motion_direction.cpp)
  target_include_directories(test_motion_direction PRIVATE
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>)
  target_compile_features(test_motion_direction PUBLIC cxx_std_17)
  ament_target_dependencies(test_motion_direction univan_control_msgs)
endif()

## EXPORTS
ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_dependencies(${THIS_PACKAGE_INCLUDE_DEPENDS})
ament_package()
