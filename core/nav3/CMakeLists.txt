cmake_minimum_required(VERSION 3.8)
project(nav3)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(px4_msgs REQUIRED)
find_package(octomap REQUIRED)
find_package(octomap_msgs REQUIRED)
find_package(PCL REQUIRED COMPONENTS common kdtree filters segmentation)
find_package(pcl_conversions REQUIRED)
find_package(message_filters REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(OpenCV REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(gz-transport13 REQUIRED)
find_package(gz-msgs10 REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(yaml-cpp REQUIRED)
find_package(Boost REQUIRED COMPONENTS graph)

include_directories(include)

add_executable(offboard_control src/control/offboard_control.cpp)
ament_target_dependencies(
  offboard_control
  rclcpp
  std_msgs
  geometry_msgs
  nav_msgs
  px4_msgs
)

add_executable(fastlio2_input_bridge src/bridge/fastlio2_input_bridge.cpp)
ament_target_dependencies(
  fastlio2_input_bridge
  rclcpp
  geometry_msgs
  sensor_msgs
  tf2_ros
  px4_msgs
)
target_link_libraries(
  fastlio2_input_bridge
  gz-transport13::gz-transport13
  gz-msgs10::gz-msgs10
)

add_executable(fastlio_odom_bridge src/bridge/fastlio_odom_bridge.cpp)
ament_target_dependencies(
  fastlio_odom_bridge
  rclcpp
  nav_msgs
  px4_msgs
)

add_executable(odom_lp_compare src/bridge/odom_lp_compare.cpp)
ament_target_dependencies(
  odom_lp_compare
  rclcpp
  nav_msgs
  px4_msgs
)

add_executable(waypoint_to_target_bridge src/bridge/waypoint_to_target_bridge.cpp)
ament_target_dependencies(
  waypoint_to_target_bridge
  rclcpp
  geometry_msgs
)

add_executable(nbvplanner_explorer
  src/explorer/nbvplanner_explorer.cpp
  src/explorer/rrt.cpp
  src/explorer/official/kdtree/kdtree.c
)
ament_target_dependencies(
  nbvplanner_explorer
  rclcpp
  geometry_msgs
  nav_msgs
  sensor_msgs
  octomap_msgs
  px4_msgs
  visualization_msgs
)
target_include_directories(nbvplanner_explorer PUBLIC
  ${CMAKE_CURRENT_SOURCE_DIR}/src/explorer
  ${CMAKE_CURRENT_SOURCE_DIR}/src/explorer/official
  ${OCTOMAP_INCLUDE_DIRS}
  ${EIGEN3_INCLUDE_DIRS}
)
target_link_libraries(nbvplanner_explorer ${OCTOMAP_LIBRARIES})

# ===== GBPlanner 1.0（官方原生算法移植）=====
set(GBP_DIR ${CMAKE_CURRENT_SOURCE_DIR}/src/explorer2/gbplanner)
add_executable(gbplanner_explorer
  src/explorer2/gbplanner_explorer.cpp
  src/explorer2/gbplanner_ros.cpp
  src/explorer2/pci_manager_mav.cpp
  ${GBP_DIR}/compat.cpp
  ${GBP_DIR}/params.cpp
  ${GBP_DIR}/random_sampler.cpp
  ${GBP_DIR}/graph.cpp
  ${GBP_DIR}/graph_manager.cpp
  ${GBP_DIR}/trajectory.cpp
  ${GBP_DIR}/geofence_manager.cpp
  ${GBP_DIR}/map_manager_octomap.cpp
  ${GBP_DIR}/rrg.cpp
  ${GBP_DIR}/kdtree.c
)
ament_target_dependencies(
  gbplanner_explorer
  rclcpp
  geometry_msgs
  nav_msgs
  sensor_msgs
  octomap_msgs
  visualization_msgs
  pcl_conversions
  ament_index_cpp
)
target_include_directories(gbplanner_explorer PUBLIC
  ${CMAKE_CURRENT_SOURCE_DIR}/src/explorer2
  ${GBP_DIR}
  ${OCTOMAP_INCLUDE_DIRS}
  ${PCL_INCLUDE_DIRS}
  ${EIGEN3_INCLUDE_DIRS}
)
target_link_libraries(gbplanner_explorer
  ${OCTOMAP_LIBRARIES}
  ${PCL_LIBRARIES}
  yaml-cpp
  Boost::graph
)

# ===== TARE（官方 humble-jazzy 源码原样移植）=====
set(TARE_DIR ${CMAKE_CURRENT_SOURCE_DIR}/src/explorer3/tare_planner)
add_executable(explorer3
  ${TARE_DIR}/src/tare_planner_node/tare_planner_node.cpp
  ${TARE_DIR}/src/exploration_path/exploration_path.cpp
  ${TARE_DIR}/src/graph/graph.cpp
  ${TARE_DIR}/src/grid_world/grid_world.cpp
  ${TARE_DIR}/src/keypose_graph/keypose_graph.cpp
  ${TARE_DIR}/src/lidar_model/lidar_model.cpp
  ${TARE_DIR}/src/local_coverage_planner/local_coverage_planner.cpp
  ${TARE_DIR}/src/planning_env/planning_env.cpp
  ${TARE_DIR}/src/pointcloud_manager/pointcloud_manager.cpp
  ${TARE_DIR}/src/rolling_grid/rolling_grid.cpp
  ${TARE_DIR}/src/rolling_occupancy_grid/rolling_occupancy_grid.cpp
  ${TARE_DIR}/src/sensor_coverage_planner/sensor_coverage_planner_ground.cpp
  ${TARE_DIR}/src/tare_visualizer/tare_visualizer.cpp
  ${TARE_DIR}/src/tsp_solver/tsp_solver.cpp
  ${TARE_DIR}/src/utils/misc_utils.cpp
  ${TARE_DIR}/src/utils/pointcloud_utils.cpp
  ${TARE_DIR}/src/viewpoint/viewpoint.cpp
  ${TARE_DIR}/src/viewpoint_manager/viewpoint_manager.cpp
)
ament_target_dependencies(
  explorer3
  rclcpp
  std_msgs
  nav_msgs
  geometry_msgs
  sensor_msgs
  visualization_msgs
  tf2
  tf2_ros
  tf2_geometry_msgs
  pcl_conversions
)
target_include_directories(explorer3 PUBLIC
  ${TARE_DIR}/include
  ${TARE_DIR}/or-tools/include
  ${PCL_INCLUDE_DIRS}
  ${EIGEN3_INCLUDE_DIRS}
)
target_link_libraries(explorer3
  ${PCL_LIBRARIES}
  ${TARE_DIR}/or-tools/lib/libortools.so
)
set_target_properties(explorer3 PROPERTIES
  INSTALL_RPATH "${TARE_DIR}/or-tools/lib"
)

add_executable(terrain_analysis src/explorer3/terrain_analysis/terrainAnalysis.cpp)
ament_target_dependencies(
  terrain_analysis
  rclcpp
  std_msgs
  nav_msgs
  geometry_msgs
  sensor_msgs
  tf2
  tf2_ros
  tf2_geometry_msgs
  message_filters
  pcl_conversions
)
target_include_directories(terrain_analysis PUBLIC ${PCL_INCLUDE_DIRS})
target_link_libraries(terrain_analysis ${PCL_LIBRARIES})

add_executable(terrain_analysis_ext src/explorer3/terrain_analysis_ext/terrainAnalysisExt.cpp)
ament_target_dependencies(
  terrain_analysis_ext
  rclcpp
  std_msgs
  nav_msgs
  geometry_msgs
  sensor_msgs
  tf2
  tf2_ros
  tf2_geometry_msgs
  message_filters
  pcl_conversions
)
target_include_directories(terrain_analysis_ext PUBLIC ${PCL_INCLUDE_DIRS})
target_link_libraries(terrain_analysis_ext ${PCL_LIBRARIES})

add_executable(esdf_server src/esdf_server/esdf_server.cpp)
ament_target_dependencies(
  esdf_server
  rclcpp
  sensor_msgs
  octomap_msgs
  pcl_conversions
)
target_include_directories(esdf_server PUBLIC ${OCTOMAP_INCLUDE_DIRS} ${PCL_INCLUDE_DIRS})
target_link_libraries(esdf_server ${OCTOMAP_LIBRARIES} ${PCL_LIBRARIES})

set(FIESTA_DIR ${CMAKE_CURRENT_SOURCE_DIR}/src/esdf_server/FIESTA)
add_executable(fiesta_esdf
  ${FIESTA_DIR}/src/fiesta_node.cpp
  ${FIESTA_DIR}/src/parameters.cpp
  ${FIESTA_DIR}/src/ESDFMap.cpp
  ${FIESTA_DIR}/src/raycast.cpp
  ${FIESTA_DIR}/src/timing.cc
)
ament_target_dependencies(
  fiesta_esdf
  rclcpp
  std_msgs
  geometry_msgs
  nav_msgs
  sensor_msgs
  visualization_msgs
  tf2_ros
  pcl_conversions
  cv_bridge
)
target_include_directories(fiesta_esdf PUBLIC
  ${FIESTA_DIR}/include
  ${EIGEN3_INCLUDE_DIRS}
  ${PCL_INCLUDE_DIRS}
  ${OpenCV_INCLUDE_DIRS}
)
target_link_libraries(fiesta_esdf
  ${PCL_LIBRARIES}
  ${OpenCV_LIBS}
)

install(TARGETS
  offboard_control
  fastlio2_input_bridge
  fastlio_odom_bridge
  odom_lp_compare
  waypoint_to_target_bridge
  nbvplanner_explorer
  gbplanner_explorer
  explorer3
  terrain_analysis
  terrain_analysis_ext
  esdf_server
  fiesta_esdf
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY config/
  DESTINATION share/${PROJECT_NAME}/config
)

install(DIRECTORY include/
  DESTINATION include
)

install(DIRECTORY launch/ src/esdf_server/FIESTA/launch/
  DESTINATION share/${PROJECT_NAME}/launch
)

ament_export_include_directories(include)
ament_export_dependencies(
  rclcpp
  std_msgs
  geometry_msgs
  nav_msgs
  sensor_msgs
  visualization_msgs
  tf2_ros
  px4_msgs
  octomap
  octomap_msgs
  pcl_conversions
  cv_bridge
)

ament_package()
