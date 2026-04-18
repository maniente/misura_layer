cmake_minimum_required(VERSION 3.8)
project(misura_layer)

if(POLICY CMP0074)
  cmake_policy(SET CMP0074 NEW)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_sensor_msgs REQUIRED)
find_package(pcl_conversions REQUIRED)
find_package(std_msgs REQUIRED)

find_package(PCL REQUIRED COMPONENTS common filters segmentation search kdtree)

add_executable(misura_pc_node src/misura_pc_node.cpp)

target_include_directories(misura_pc_node PUBLIC
  ${PCL_INCLUDE_DIRS}
)

target_link_libraries(misura_pc_node
  ${PCL_LIBRARIES}
)

ament_target_dependencies(misura_pc_node
  rclcpp
  sensor_msgs
  geometry_msgs
  tf2_ros
  tf2_sensor_msgs
  pcl_conversions
  std_msgs
)

# --- NUOVO NODO MEDIA MOBILE ---
add_executable(moving_average_node src/moving_average_node.cpp)

ament_target_dependencies(moving_average_node
  rclcpp
  std_msgs
)

# Aggiorna l'installazione per includere entrambi gli eseguibili!
install(TARGETS
  misura_pc_node
  moving_average_node
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY launch
  DESTINATION share/${PROJECT_NAME}
)

ament_package()