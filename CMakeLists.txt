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
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_sensor_msgs REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(tf2_eigen REQUIRED)
find_package(pcl_conversions REQUIRED)
find_package(std_msgs REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(OpenCV REQUIRED)

find_package(PCL REQUIRED COMPONENTS common filters segmentation search kdtree)

# --- 1. NODO ORIGINALE (MISURA COMPLETA) ---
# Commentato per non farlo partire/compilare
# add_executable(misura_pc_node src/misura_pc_node.cpp)
# target_include_directories(misura_pc_node PUBLIC ${PCL_INCLUDE_DIRS})
# target_link_libraries(misura_pc_node ${PCL_LIBRARIES})
# ament_target_dependencies(misura_pc_node
#   rclcpp sensor_msgs geometry_msgs tf2_ros tf2_sensor_msgs pcl_conversions std_msgs
# )

# --- 2. NODO TRACKING E ACQUISIZIONE ---
add_executable(layer_tangent_tracker_node src/layer_tangent_tracker_node.cpp)
target_include_directories(layer_tangent_tracker_node PUBLIC ${OpenCV_INCLUDE_DIRS})
target_link_libraries(layer_tangent_tracker_node ${OpenCV_LIBRARIES})
ament_target_dependencies(layer_tangent_tracker_node
  rclcpp
  sensor_msgs
  geometry_msgs
  nav_msgs
  cv_bridge
  tf2
  tf2_geometry_msgs
  tf2_ros
)

# --- 3. NODO ELABORAZIONE / FITTING PROFILO ---
add_executable(profile_measurement_node src/profile_measurement_node.cpp)
target_include_directories(profile_measurement_node PUBLIC ${PCL_INCLUDE_DIRS})
target_link_libraries(profile_measurement_node ${PCL_LIBRARIES})
ament_target_dependencies(profile_measurement_node 
  rclcpp sensor_msgs std_msgs pcl_conversions
)

# --- 4. NODO MEDIA MOBILE ---
add_executable(moving_average_node src/moving_average_node.cpp)
ament_target_dependencies(moving_average_node
  rclcpp std_msgs
)

# --- 5. NODO STATIC SLICE EXTRACTOR ---
add_executable(static_slice_extractor_node src/static_slice_extractor_node.cpp)
target_include_directories(static_slice_extractor_node PUBLIC ${OpenCV_INCLUDE_DIRS})
target_link_libraries(static_slice_extractor_node ${OpenCV_LIBRARIES})
ament_target_dependencies(static_slice_extractor_node
  rclcpp
  sensor_msgs
  geometry_msgs
  cv_bridge
  tf2
  tf2_geometry_msgs
  tf2_ros
)

# Raggruppiamo tutte le installazioni in un solo comando
install(TARGETS
  # misura_pc_node
  layer_tangent_tracker_node
  profile_measurement_node
  moving_average_node
  static_slice_extractor_node
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY launch
  DESTINATION share/${PROJECT_NAME}
)

ament_package()