cmake_minimum_required(VERSION 3.8)
project(yakizbot_cpp_examples)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()



# Find required ROS2 packages
find_package(ament_cmake REQUIRED)                    # Required for ament build system
find_package(rclcpp REQUIRED)                          # ROS2 C++ client library
find_package(rclcpp_action REQUIRED)                   # ROS2 action server/client support
find_package(rclcpp_components REQUIRED)               # ROS2 component support
find_package(std_msgs REQUIRED)                        # Standard message types
find_package(rcl_interfaces REQUIRED)                  # ROS2 interfaces
find_package(turtlesim REQUIRED)                       # Turtlesim simulator package
find_package(yakizbot_msgs REQUIRED)                   # Custom messages for yakizbot
find_package(geometry_msgs REQUIRED)                   # Geometry message types
find_package(tf2 REQUIRED)                              # TF2 transformation library
find_package(tf2_ros REQUIRED)                          # TF2 ROS bindings
find_package(rclcpp_lifecycle REQUIRED)                 # Lifecycle node support

# Include directories for header files
include_directories(include)

# === Executable Nodes ===
# These are standalone nodes that can be run directly

# Simple publisher node - publishes string messages
add_executable(simple_publisher src/simple_publisher.cpp)
ament_target_dependencies(simple_publisher rclcpp std_msgs)

# Simple subscriber node - subscribes to string messages
add_executable(simple_subscriber src/simple_subscriber.cpp)
ament_target_dependencies(simple_subscriber rclcpp std_msgs)

# Simple parameter node - demonstrates parameter handling
add_executable(simple_parameter src/simple_parameter.cpp)
ament_target_dependencies(simple_parameter rclcpp rcl_interfaces)

# Simple turtlesim kinematics node - demonstrates coordinate transformations
add_executable(simple_turtlesim_kinematics src/simple_turtlesim_kinematics.cpp)
ament_target_dependencies(simple_turtlesim_kinematics rclcpp turtlesim)

# Simple service server node - provides a service
add_executable(simple_service_server src/simple_service_server.cpp)
ament_target_dependencies(simple_service_server rclcpp yakizbot_msgs)

# Simple service client node - calls a service
add_executable(simple_service_client src/simple_service_client.cpp)
ament_target_dependencies(simple_service_client rclcpp yakizbot_msgs)

# Simple TF kinematics node - demonstrates TF2 transformations
add_executable(simple_tf_kinematics src/simple_tf_kinematics.cpp)
ament_target_dependencies(simple_tf_kinematics rclcpp yakizbot_msgs geometry_msgs tf2 tf2_ros)

# Simple lifecycle node - demonstrates lifecycle node behavior
add_executable(simple_lifecycle_node src/simple_lifecycle_node.cpp)
ament_target_dependencies(simple_lifecycle_node rclcpp rclcpp_lifecycle std_msgs)

# === Component Libraries ===
# These are built as shared libraries and can be loaded at runtime

# Simple action server component
add_library(simple_action_server SHARED src/simple_action_server.cpp)
target_include_directories(simple_action_server PRIVATE
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_compile_definitions(simple_action_server
  PRIVATE "SIMPLE_ACTION_SERVER_CPP_BUILDING_DLL")  # Required for Windows DLL export
ament_target_dependencies(simple_action_server
  "yakizbot_msgs"      # Custom action definition
  "rclcpp"             # ROS2 client library
  "rclcpp_action"      # Action support
  "rclcpp_components") # Component support
# Register as a component node with a plugin name and executable name
rclcpp_components_register_node(simple_action_server 
  PLUGIN "yakizbot_cpp_examples::SimpleActionServer" 
  EXECUTABLE simple_action_server_node
)

add_library(simple_action_client SHARED src/simple_action_client.cpp)
target_include_directories(simple_action_client PRIVATE
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_compile_definitions(simple_action_client
  PRIVATE "SIMPLE_ACTION_CLIENT_CPP_BUILDING_DLL")
ament_target_dependencies(simple_action_client
  "yakizbot_msgs"
  "rclcpp"
  "rclcpp_action"
  "rclcpp_components")
rclcpp_components_register_node(simple_action_client 
  PLUGIN "yakizbot_cpp_examples::SimpleActionClient" 
  EXECUTABLE simple_action_client_node
)

# === Installation Rules ===

# Install header files
install(
  DIRECTORY include
  DESTINATION include
)

# Install executable nodes to the package lib directory
install(TARGETS
  simple_publisher
  simple_subscriber
  simple_parameter
  simple_turtlesim_kinematics
  simple_service_server
  simple_service_client
  simple_tf_kinematics
  simple_lifecycle_node
  DESTINATION lib/${PROJECT_NAME}
)

# Install component libraries
install(TARGETS
  simple_action_server
  simple_action_client
  ARCHIVE DESTINATION lib    # Static libraries (Windows)
  LIBRARY DESTINATION lib    # Shared libraries (Linux/Mac)
  RUNTIME DESTINATION bin    # Executables (Windows)
)

# Call ament_package to generate package information
ament_package()