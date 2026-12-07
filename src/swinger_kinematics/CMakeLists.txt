cmake_minimum_required(VERSION 3.18)
project(swinger_kinematics)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(urdfdom REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(moveit_core REQUIRED)
find_package(moveit_msgs REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp REQUIRED)

add_library(swinger_kinematics SHARED src/kinematics.cpp)
target_compile_features(swinger_kinematics PUBLIC cxx_std_17)
target_include_directories(swinger_kinematics PUBLIC
  "$<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>"
  "$<INSTALL_INTERFACE:include>")
target_link_libraries(swinger_kinematics PUBLIC Eigen3::Eigen PRIVATE urdfdom::urdfdom_model)

add_library(swinger_moveit_kinematics SHARED src/moveit_plugin.cpp)
target_link_libraries(swinger_moveit_kinematics swinger_kinematics)
ament_target_dependencies(swinger_moveit_kinematics
  geometry_msgs moveit_core moveit_msgs pluginlib rclcpp)
pluginlib_export_plugin_description_file(moveit_core swinger_kinematics_plugin.xml)

install(DIRECTORY include/ DESTINATION include)
install(TARGETS swinger_kinematics EXPORT export_${PROJECT_NAME} LIBRARY DESTINATION lib)
install(TARGETS swinger_moveit_kinematics LIBRARY DESTINATION lib)

ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_dependencies(Eigen3)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(ament_lint_auto REQUIRED)
  find_package(kdl_parser REQUIRED)
  find_package(swinger_description REQUIRED)
  find_program(XACRO_EXECUTABLE xacro REQUIRED)
  set(description_dir "${swinger_description_DIR}/../urdf")
  set(expanded_urdf "${CMAKE_CURRENT_BINARY_DIR}/swinger.expanded.urdf")
  add_custom_command(
    OUTPUT "${expanded_urdf}"
    COMMAND "${XACRO_EXECUTABLE}" "${description_dir}/swinger.urdf.xacro" -o "${expanded_urdf}"
    DEPENDS "${description_dir}/swinger.urdf.xacro"
    VERBATIM)
  add_custom_target(expand_test_urdf DEPENDS "${expanded_urdf}")

  ament_add_gtest(test_kinematics test/test_kinematics.cpp)
  if(TARGET test_kinematics)
    add_dependencies(test_kinematics expand_test_urdf)
    target_compile_definitions(test_kinematics PRIVATE
      SWINGER_URDF="${description_dir}/swinger.urdf"
      SWINGER_EXPANDED_URDF="${expanded_urdf}")
    target_link_libraries(test_kinematics swinger_kinematics)
    ament_target_dependencies(test_kinematics kdl_parser)
  endif()

  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
