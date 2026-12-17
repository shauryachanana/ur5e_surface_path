cmake_minimum_required(VERSION 3.8)
project(ur5e_surface_path)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(trajectory_msgs REQUIRED)
find_package(moveit_ros_planning_interface REQUIRED)
find_package(moveit_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_eigen REQUIRED)
find_package(geometric_shapes REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(PCL REQUIRED COMPONENTS common kdtree)

find_package(tf2_ros REQUIRED)

add_executable(hello_moveit src/hello_moveit.cpp)
add_executable(
  trace_cube 
  src/trace_cube.cpp
  src/stateMachineIKU/tracingStateMachine.cpp
  src/trianglesOperations.cpp
  src/pathPlanning.cpp
  src/pointCloudOperations.cpp
  src/rasterPlanning.cpp
)
add_executable(reachability src/reachability.cpp)

set(dependencies
  rclcpp
  std_msgs
  trajectory_msgs
  moveit_ros_planning_interface
  moveit_msgs
  geometric_shapes
  geometry_msgs
  tf2_geometry_msgs
  tf2_eigen
  tf2
  tf2_ros
  visualization_msgs
)

ament_target_dependencies(hello_moveit ${dependencies})
ament_target_dependencies(trace_cube ${dependencies})
ament_target_dependencies(reachability ${dependencies})

target_link_libraries(trace_cube
  ${PCL_LIBRARIES}
)

target_include_directories(trace_cube PUBLIC
  ${PCL_INCLUDE_DIRS}
  ${CMAKE_CURRENT_SOURCE_DIR}/src
)

add_definitions(${PCL_DEFINITIONS})



install(
  TARGETS
    hello_moveit
    trace_cube
    reachability
  DESTINATION lib/${PROJECT_NAME}
)


install(PROGRAMS
  src/reconstruct_mesh.py
  DESTINATION lib/${PROJECT_NAME}
)
install(PROGRAMS src/show_tcp_trace.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME show_tcp_trace
)

install(DIRECTORY launch urdf meshes rviz
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
