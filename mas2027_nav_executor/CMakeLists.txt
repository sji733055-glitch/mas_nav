cmake_minimum_required(VERSION 3.10)
project(mas2027_nav_executor)

if(POLICY CMP0144)
  cmake_policy(SET CMP0144 NEW)
  # PCLConfig resets its policy version to 3.10 before finding FLANN.
  set(CMAKE_POLICY_DEFAULT_CMP0144 NEW)
endif()

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

find_package(ament_cmake REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(interfaces REQUIRED)
find_package(map_server REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(OpenCV REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(rcl_interfaces REQUIRED)
find_package(yaml-cpp REQUIRED)
find_package(OpenMP REQUIRED)
find_package(Threads REQUIRED)
find_package(rclcpp REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(visualization_msgs REQUIRED)

add_library(${PROJECT_NAME}_tracking_monitor STATIC
  src/path_executor/monitoring/tracking_monitor.cpp)
target_include_directories(${PROJECT_NAME}_tracking_monitor PUBLIC
  "${CMAKE_CURRENT_SOURCE_DIR}/include")
ament_target_dependencies(${PROJECT_NAME}_tracking_monitor
  geometry_msgs interfaces map_server nav_msgs rclcpp sensor_msgs tf2)
target_link_libraries(${PROJECT_NAME}_tracking_monitor Eigen3::Eigen)

set(mpc_source_dir "${CMAKE_CURRENT_SOURCE_DIR}/vendor/mpc")
file(GLOB qpoases_sources "${mpc_source_dir}/qpOASES/src/*.cpp")
add_library(${PROJECT_NAME}_qpoases STATIC ${qpoases_sources})
set_target_properties(${PROJECT_NAME}_qpoases PROPERTIES POSITION_INDEPENDENT_CODE ON)
target_include_directories(${PROJECT_NAME}_qpoases PUBLIC
  "${mpc_source_dir}/qpOASES/include")
target_compile_definitions(${PROJECT_NAME}_qpoases PRIVATE __NO_COPYRIGHT__ LINUX)
target_compile_options(${PROJECT_NAME}_qpoases PRIVATE -Wno-format-truncation)

add_library(${PROJECT_NAME}_mpc STATIC
  src/path_executor/mpc/mpc_solver.cpp)
target_include_directories(${PROJECT_NAME}_mpc PUBLIC
  "${CMAKE_CURRENT_SOURCE_DIR}/include")
target_link_libraries(${PROJECT_NAME}_mpc PUBLIC Eigen3::Eigen ${PROJECT_NAME}_qpoases)

set(minco_source_dir "${CMAKE_CURRENT_SOURCE_DIR}/vendor/minco")
file(GLOB minco_utils_sources "${minco_source_dir}/src/utils/*.cpp")
file(GLOB minco_traj_sources "${minco_source_dir}/src/traj_opt/*.cpp")
add_library(${PROJECT_NAME}_planner STATIC
  ${minco_utils_sources}
  ${minco_traj_sources}
  src/path_planner/search/astar.cpp
  src/path_planner/search/global_path_searcher.cpp
  src/path_planner/search/smac/smac_planner_2d_simple.cpp
  src/path_planner/trajectory/corridor_generator.cpp
  src/path_planner/trajectory/arc_length_speed_profile.cpp
  src/path_planner/trajectory/local_path_processor.cpp
  src/path_planner/trajectory/minco_optimizer.cpp
  src/path_planner/trajectory/minco_planner.cpp
  src/path_planner/trajectory/trajectory_safety_checker.cpp
  src/task_manager/recovery/recovery_behaivor.cpp
  "${minco_source_dir}/src/minco_utils.cpp"
  "${minco_source_dir}/src/visualizer.cpp"
  "${minco_source_dir}/src/performance/planner_performance_monitor.cpp")
target_include_directories(${PROJECT_NAME}_planner PUBLIC
  "${minco_source_dir}/include" "${CMAKE_CURRENT_SOURCE_DIR}/include"
  "${CMAKE_CURRENT_SOURCE_DIR}/vendor")
target_compile_definitions(${PROJECT_NAME}_planner PUBLIC
  ROOT_DIR="${minco_source_dir}/" ORIGIN_AT_CORNER USE_ROS2)
ament_target_dependencies(${PROJECT_NAME}_planner
  builtin_interfaces geometry_msgs interfaces map_server nav_msgs rcl_interfaces rclcpp
  sensor_msgs tf2_geometry_msgs tf2_ros visualization_msgs)
target_link_libraries(${PROJECT_NAME}_planner
  ${PROJECT_NAME}_tracking_monitor OpenMP::OpenMP_CXX yaml-cpp::yaml-cpp ${OpenCV_LIBS} dw)

add_library(${PROJECT_NAME}_core STATIC
  src/environment/map_manager.cpp
  src/environment/grid_map_query.cpp
  src/environment/navigation_map_views.cpp
  src/path_planner/path_planner.cpp
  src/path_executor/path_executor.cpp
  src/path_executor/reference_generator.cpp
  src/path_executor/monitoring/command_safety.cpp
  src/task_manager/task_manager.cpp)
target_include_directories(${PROJECT_NAME}_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  "${minco_source_dir}/include")
ament_target_dependencies(${PROJECT_NAME}_core
  map_server geometry_msgs interfaces nav_msgs rcl_interfaces rclcpp
  tf2 tf2_geometry_msgs tf2_ros visualization_msgs)
target_link_libraries(${PROJECT_NAME}_core
  ${PROJECT_NAME}_mpc ${PROJECT_NAME}_planner Threads::Threads ${OpenCV_LIBS})

add_executable(${PROJECT_NAME}_node src/main.cpp src/nav_executor_node.cpp)
ament_target_dependencies(${PROJECT_NAME}_node std_srvs)
target_link_libraries(${PROJECT_NAME}_node ${PROJECT_NAME}_core)

install(TARGETS ${PROJECT_NAME}_node DESTINATION lib/${PROJECT_NAME})
# 导航入口统一由 mas2027_nav_bringup 提供。
install(DIRECTORY config DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_grid_map test/test_grid_map.cpp)
  target_link_libraries(test_grid_map ${PROJECT_NAME}_core)
  ament_add_gtest(test_global_search test/test_global_search.cpp)
  target_link_libraries(test_global_search ${PROJECT_NAME}_core)
  ament_add_gtest(test_navigation_task test/test_navigation_task.cpp)
  target_link_libraries(test_navigation_task ${PROJECT_NAME}_core)
  ament_add_gtest(test_executor_config test/test_executor_config.cpp)
  target_compile_definitions(test_executor_config PRIVATE EXECUTOR_CONFIG_DIR="${CMAKE_CURRENT_SOURCE_DIR}/config")
  target_link_libraries(test_executor_config ${PROJECT_NAME}_core)
  ament_add_gtest(test_mpc_obstacle_cost test/test_mpc_obstacle_cost.cpp)
  target_link_libraries(test_mpc_obstacle_cost ${PROJECT_NAME}_mpc Eigen3::Eigen)
  ament_add_gtest(test_minco_flat_ground test/test_minco_flat_ground.cpp)
  target_link_libraries(test_minco_flat_ground ${PROJECT_NAME}_planner)
endif()

ament_package()
