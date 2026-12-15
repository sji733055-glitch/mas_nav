cmake_minimum_required(VERSION 3.8)
project(map_server)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(pcl_conversions REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(OpenMP REQUIRED COMPONENTS CXX)
find_package(PCL REQUIRED COMPONENTS common)
find_path(MSGPACK_INCLUDE_DIR msgpack.hpp REQUIRED)

find_package(std_msgs REQUIRED)
find_package(rosidl_default_generators REQUIRED)
rosidl_generate_interfaces(${PROJECT_NAME}
  "interfaces/msg/GridMap.msg"
  DEPENDENCIES std_msgs
)

add_library(${PROJECT_NAME}_core SHARED
  src/map_server_node.cpp
  src/map_data/global_map.cpp
  src/map_data/grid_geometry_2d.cpp
  src/map_data/esdf.cpp
  src/map_data/local_map/slidmap.cpp
  src/map_data/local_map/probmap.cpp
  src/map_data/local_map/local_map.cpp
  src/map_data/local_map/raycast.cpp
)
target_include_directories(${PROJECT_NAME}_core PUBLIC
  include
  ${MSGPACK_INCLUDE_DIR}
  ${PCL_INCLUDE_DIRS}
)
target_link_libraries(${PROJECT_NAME}_core
  Eigen3::Eigen
  OpenMP::OpenMP_CXX
  ${PCL_LIBRARIES}
)
ament_target_dependencies(${PROJECT_NAME}_core
  ament_index_cpp
  rclcpp
  rclcpp_components
  nav_msgs
  sensor_msgs
  pcl_conversions
)
rclcpp_components_register_nodes(${PROJECT_NAME}_core "map_server::MapServerNode")

add_executable(map_server_node src/main.cpp)
target_link_libraries(map_server_node ${PROJECT_NAME}_core)
ament_target_dependencies(map_server_node rclcpp)


add_executable(grid_map_view src/grid_map_view.cpp)
ament_target_dependencies(grid_map_view rclcpp nav_msgs)

install(TARGETS ${PROJECT_NAME}_core map_server_node grid_map_view
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY include/ DESTINATION include)
install(DIRECTORY config maps launch rviz DESTINATION share/${PROJECT_NAME})
ament_export_include_directories(include)

rosidl_get_typesupport_target(map_typesupport
  ${PROJECT_NAME}
  rosidl_typesupport_cpp
)

target_link_libraries(${PROJECT_NAME}_core
  "${map_typesupport}"
)

target_link_libraries(grid_map_view "${map_typesupport}")

ament_export_dependencies(rosidl_default_runtime Eigen3)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_local_map_config test/test_local_map_config.cpp)
  target_link_libraries(test_local_map_config ${PROJECT_NAME}_core)
  ament_add_gtest(test_grid_geometry_2d
    test/test_grid_geometry_2d.cpp src/map_data/grid_geometry_2d.cpp)
  target_include_directories(test_grid_geometry_2d PRIVATE include)
  ament_add_gtest(test_esdf
    test/test_esdf.cpp src/map_data/esdf.cpp src/map_data/grid_geometry_2d.cpp)
  target_include_directories(test_esdf PRIVATE include)
  ament_add_gtest(test_sliding_map
    test/test_sliding_map.cpp src/map_data/local_map/slidmap.cpp)
  target_include_directories(test_sliding_map PRIVATE include)
  target_link_libraries(test_sliding_map Eigen3::Eigen)
  ament_add_gtest(test_probmap
    test/test_probmap.cpp
    src/map_data/local_map/probmap.cpp
    src/map_data/local_map/slidmap.cpp
    src/map_data/local_map/raycast.cpp)
  target_include_directories(test_probmap PRIVATE include ${PCL_INCLUDE_DIRS})
  target_link_libraries(test_probmap Eigen3::Eigen OpenMP::OpenMP_CXX ${PCL_LIBRARIES})
  ament_target_dependencies(test_probmap rclcpp)
  ament_add_gtest(test_msgpack_maps test/test_msgpack_maps.cpp)
  target_link_libraries(test_msgpack_maps ${PROJECT_NAME}_core)
endif()

ament_package()
