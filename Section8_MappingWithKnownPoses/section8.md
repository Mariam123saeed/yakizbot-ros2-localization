# Section 8 – Occupancy Grid Mapping

> **Course Source**: This content is based on Section 8 of the Udemy course  
> **"Self-Driving and ROS 2: Learn by Doing - Map & Localization"**  
> [Link to Course](https://www.udemy.com/course/self-driving-and-ros-2-learn-by-doing-map-localization/)

## Table of Contents

### Part 1: Theoretical Foundations
1. [Mapping with Known Poses](#1-mapping-with-known-poses)
2. [Occupancy Grid Mapping](#2-occupancy-grid-mapping)
3. [Understanding the LaserScan Message](#3-understanding-the-laserscan-message)
4. [Laser Model](#4-laser-model)
5. [Probabilistic Occupancy Grid](#5-probabilistic-occupancy-grid)

### Part 2: Laboratory Work
6. [Lab 1: Occupancy Grid Publisher – C++ Implementation](#6-lab-1-occupancy-grid-publisher--c-implementation)
7. [Lab 2: Testing the Occupancy Grid Publisher](#7-lab-2-testing-the-occupancy-grid-publisher)
8. [Lab 3: Drawing Obstacles on Occupancy Grid – C++ Implementation](#8-lab-3-drawing-obstacles-on-occupancy-grid--c-implementation)
9. [Lab 4: Testing Obstacle Drawing](#9-lab-4-testing-obstacle-drawing)
10. [Lab 5: Laser Model Implementation – C++](#10-lab-5-laser-model-implementation--c)
11. [Lab 6: Testing the Laser Model](#11-lab-6-testing-the-laser-model)
12. [Lab 7: Probabilistic Occupancy Grid – C++ Implementation](#12-lab-7-probabilistic-occupancy-grid--c-implementation)
13. [Lab 8: Testing Probabilistic Mapping](#13-lab-8-testing-probabilistic-mapping)

---

# Part 1: Theoretical Foundations

## 1. Mapping with Known Poses

### 1.1 The Problem Formulation

Maps are one of the pillars of autonomous navigation, as they allow robot localization, path planning, and obstacle avoidance. They also serve as a simple and immediate communication interface between humans and robots.

In this section, we will focus on creating **occupancy grid maps** of the environment.

Let's start with a formal description of the **mapping with known poses** problem:

- **xₜ**: robot's position at time t
- **uₜ**: odometry measurement at time t (used to calculate robot position)
- **zₜ**: laser scan reading at time t (depends on robot position)
- **m**: the map of the environment (what we want to calculate)

![Mapping Graph](sec8/graphForBuildMap.png)

Using this graph, we can understand the mapping problem:
- We know the robot's position **xₜ** from odometry
- We record the corresponding laser scan **zₜ** at each position
- The only unknown variable is the map **m**

Therefore, by knowing **xₜ**, **uₜ**, and **zₜ**, we can calculate the map **m** of the environment.

---

## 2. Occupancy Grid Mapping

### 2.1 Intuitive Approach

When the robot is at a certain position and the laser scans the environment:

- **Occupied cells**: The grid cells where the laser beam hits an obstacle should be marked as occupied (probability = 1, black on the map)
- **Free cells**: All cells within the laser's field of view where no obstacle is detected should be marked as free (probability = 0, white on the map)
- **Unknown cells**: All other cells remain unchanged (not yet observed)

![Laser Model](sec8/lasermodel.png)

### 2.2 Sensor Models

Different sensors have different models:

#### LiDAR Model
- Emits a narrow light beam
- Occupied cells: where the beam hits an obstacle
- Free cells: cells traversed by the beam without hitting anything

#### Sonar Model
- Emits a sound wave that expands conically
- Less precise than LiDAR
- Occupied cells: all cells at the distance where the wave is reflected
- Free cells: cells traversed by the wave

![Sonar Model](sec8/sonarModel.png)

### 2.3 The Problem with Deterministic Approach

What happens when the laser provides **conflicting information** about a cell?

For example:
- First scan: cell is free
- Second scan (due to noise): same cell is occupied

In a deterministic approach, the map data is **overwritten** – the last reading wins. This isn't smart because we don't know which reading is correct.

---

## 3. Understanding the LaserScan Message

### 3.1 Message Structure

The `sensor_msgs/msg/LaserScan` message contains:

| Field | Description |
|-------|-------------|
| `angle_min` | Start angle of the scan [rad] |
| `angle_max` | End angle of the scan [rad] |
| `angle_increment` | Angular distance between measurements [rad] |
| `time_increment` | Time between measurements [s] |
| `scan_time` | Time between scans [s] |
| `range_min` | Minimum range value [m] |
| `range_max` | Maximum range value [m] |
| `ranges` | Range data array [m] (values outside min/max should be discarded) |
| `intensities` | Intensity data (device-specific) |

![LaserScan Message](sec8/understandLaserScan.png)

### 3.2 Calculating Beam Angles

For a beam at index `i`:
```
θ = angle_min + (angle_increment × i)
d = ranges[i]
```

### 3.3 Converting to Cartesian Coordinates

To use laser data for mapping, we need to convert from polar coordinates (distance, angle) to Cartesian coordinates (x, y) relative to the laser frame:

![Laser Scan to Cartesian](sec8/laserScanConverCartisian.png)

```
p_x = d × cos(θ)
p_y = d × sin(θ)
```

### 3.4 Transforming to Map Frame

The coordinates above are relative to the **laser frame**. To create a static map, we need to transform them to the **map frame**:

![Laser Scan to Map Frame](sec8/laserscanMapframe.png)

Simple translation:
```
p_x_map = d × cos(θ) + T_x
p_y_map = d × sin(θ) + T_y
```

With rotation (φ = orientation of laser frame):
```
p_x_map = d × cos(θ + φ) + T_x
p_y_map = d × sin(θ + φ) + T_y
```

![Laser Scan to Map Frame Detailed](sec8/laserscanMapframe.png.png)

---

## 4. Laser Model

### 4.1 What is a Sensor Model?

A **sensor model** is a function that describes the probability of a cell being occupied as a function of the distance measured by the sensor.

For a single laser beam:
- **Occupied**: the cell where the beam hits an obstacle
- **Free**: all cells traversed by the beam without hitting anything

### 4.2 The Bresenham Algorithm

To find all cells traversed by a laser beam, we need an algorithm to draw lines in discrete space. The **Bresenham algorithm** is perfect for this:

Given a line between two points, it extracts every cell (pixel) that the line passes through.

![Bresenham Algorithm](sec8/bersenhamAlgorithm.png)

This algorithm is widely used in robotics and computer graphics for line drawing in discrete grids.

---

## 5. Probabilistic Occupancy Grid

### 5.1 The Problem with Certainty

In robotics, we rarely deal with certainties. Instead of creating a **certain** map, we want the **most likely** map based on available data.

The probability of a map given the robot poses and sensor readings:
```
P(m | x₁...ₜ, z₁...ₜ)
```

Since the map is composed of cells, this is the product of probabilities for each cell:
```
P(m | x₁...ₜ, z₁...ₜ) = ∏ P(mᵢ | x₁...ₜ, z₁...ₜ)
```

### 5.2 The Mathematical Formulation

Using Bayes' theorem, we can decompose this into:

![Probabilistic Occupancy Grid Formula](sec8/probabilisticOccupancyGridExplain2.png)

Three terms:
1. **Sensor Model**: P(mᵢ | xₜ, zₜ) – based on current position and reading
2. **Recursive Term**: P(mᵢ | x₁...ₜ₋₁, z₁...ₜ₋₁) – previous probability
3. **Prior**: P(mᵢ) – initial probability (before any observations)

### 5.3 Log Odds Notation

To simplify calculations, we use **log odds notation**:

```
l(x) = log( p(x) / (1 - p(x)) )
p(x) = 1 - 1 / (1 + exp(l(x)))
```

**Advantages:**
- The equation becomes simpler and more intuitive
- We can just add values instead of multiplying probabilities

### 5.4 Update Equation

In log odds form, the update equation becomes:
```
l_new(mᵢ) = l_previous(mᵢ) + l_sensor(mᵢ) - l_prior(mᵢ)
```

Where:
- **l_prior** = log(0.5 / 0.5) = 0 (for unknown cells)

---

# Part 2: Laboratory Work

## 6. Lab 1: Occupancy Grid Publisher – C++ Implementation

### 6.1 Objective

Create a C++ node that publishes an empty occupancy grid and marks the robot's trajectory on it.

### 6.2 Header File – mapping_with_known_poses.hpp

Create `include/yakizbot_mapping/mapping_with_known_poses.hpp`:

```cpp
#ifndef MAPPING_WITH_KNOWN_POSES_HPP
#define MAPPING_WITH_KNOWN_POSES_HPP

#include <rclcpp/rclcpp.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

namespace yakizbot_mapping
{

struct Pose
{
    int x;
    int y;
    
    Pose() : x(0), y(0) {}
    Pose(int px, int py) : x(px), y(py) {}
};

class MappingWithKnownPoses : public rclcpp::Node
{
public:
    explicit MappingWithKnownPoses(const std::string & name);

private:
    // Callback functions
    void scanCallback(const sensor_msgs::msg::LaserScan::SharedPtr scan);
    void timerCallback();
    
    // ROS2 interfaces
    rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_subscriber_;
    rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr map_publisher_;
    rclcpp::TimerBase::SharedPtr timer_;
    
    // TF2 objects
    std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
    std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
    
    // Map data
    nav_msgs::msg::OccupancyGrid map_;
};

// Utility functions
unsigned int poseToCell(const Pose & pose, const nav_msgs::msg::MapMetaData & map_info);
Pose coordinatesToPose(double px, double py, const nav_msgs::msg::MapMetaData & map_info);
bool poseOnMap(const Pose & pose, const nav_msgs::msg::MapMetaData & map_info);

} // namespace yakizbot_mapping

#endif // MAPPING_WITH_KNOWN_POSES_HPP
```

### 6.3 Source File – mapping_with_known_poses.cpp

Create `src/mapping_with_known_poses.cpp`:

```cpp
#include "yakizbot_mapping/mapping_with_known_poses.hpp"
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <cmath>

namespace yakizbot_mapping
{

// Constructor
MappingWithKnownPoses::MappingWithKnownPoses(const std::string & name)
: Node(name)
{
    // Declare parameters
    this->declare_parameter<double>("width", 50.0);
    this->declare_parameter<double>("height", 50.0);
    this->declare_parameter<double>("resolution", 0.1);
    
    // Get parameters
    double width = this->get_parameter("width").as_double();
    double height = this->get_parameter("height").as_double();
    double resolution = this->get_parameter("resolution").as_double();
    
    // Initialize map message
    map_.info.resolution = resolution;
    map_.info.width = std::round(width / resolution);
    map_.info.height = std::round(height / resolution);
    
    // Set origin (center of map)
    map_.info.origin.position.x = -std::round(width / 2.0);
    map_.info.origin.position.y = -std::round(height / 2.0);
    map_.info.origin.position.z = 0.0;
    map_.info.origin.orientation.w = 1.0;
    
    // Set frame_id
    map_.header.frame_id = "odom";
    
    // Initialize data vector (all cells unknown = -1)
    map_.data.resize(map_.info.width * map_.info.height, -1);
    
    // Create publisher
    map_publisher_ = this->create_publisher<nav_msgs::msg::OccupancyGrid>("map", 1);
    
    // Create subscriber
    scan_subscriber_ = this->create_subscription<sensor_msgs::msg::LaserScan>(
        "scan", 10,
        std::bind(&MappingWithKnownPoses::scanCallback, this, std::placeholders::_1)
    );
    
    // Create timer (1 Hz)
    timer_ = this->create_wall_timer(
        std::chrono::seconds(1),
        std::bind(&MappingWithKnownPoses::timerCallback, this)
    );
    
    // Initialize TF buffer and listener
    tf_buffer_ = std::make_unique<tf2_ros::Buffer>(this->get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);
}

// Scan callback - marks robot position on map
void MappingWithKnownPoses::scanCallback(const sensor_msgs::msg::LaserScan::SharedPtr scan)
{
    try {
        // Get transform from odom to laser frame
        auto t = tf_buffer_->lookupTransform(
            map_.header.frame_id,
            scan->header.frame_id,
            tf2::TimePointZero
        );
        
        // Convert to pose on map
        Pose robot_pose = coordinatesToPose(
            t.transform.translation.x,
            t.transform.translation.y,
            map_.info
        );
        
        // Check if robot is on map
        if (!poseOnMap(robot_pose, map_.info)) {
            RCLCPP_ERROR(this->get_logger(), "Robot is out of the map!");
            return;
        }
        
        // Convert pose to cell index and mark as occupied
        unsigned int cell = poseToCell(robot_pose, map_.info);
        map_.data[cell] = 100;
        
    } catch (tf2::TransformException & ex) {
        RCLCPP_ERROR(this->get_logger(), "Unable to transform: %s", ex.what());
        return;
    }
}

// Timer callback - publishes the map
void MappingWithKnownPoses::timerCallback()
{
    map_.header.stamp = this->get_clock()->now();
    map_publisher_->publish(map_);
}

// Utility function implementations
unsigned int poseToCell(const Pose & pose, const nav_msgs::msg::MapMetaData & map_info)
{
    return map_info.width * pose.y + pose.x;
}

Pose coordinatesToPose(double px, double py, const nav_msgs::msg::MapMetaData & map_info)
{
    int x = std::round((px - map_info.origin.position.x) / map_info.resolution);
    int y = std::round((py - map_info.origin.position.y) / map_info.resolution);
    return Pose(x, y);
}

bool poseOnMap(const Pose & pose, const nav_msgs::msg::MapMetaData & map_info)
{
    return (pose.x >= 0 && pose.x < (int)map_info.width &&
            pose.y >= 0 && pose.y < (int)map_info.height);
}

} // namespace yakizbot_mapping

// Main function
int main(int argc, char * argv[])
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<yakizbot_mapping::MappingWithKnownPoses>("mapping_with_known_poses");
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}
```

### 6.4 Update CMakeLists.txt

```cmake
find_package(rclcpp REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)

add_executable(mapping_with_known_poses src/mapping_with_known_poses.cpp)
ament_target_dependencies(mapping_with_known_poses
  rclcpp
  nav_msgs
  sensor_msgs
  tf2_ros
  tf2_geometry_msgs
  geometry_msgs
)

install(TARGETS
  mapping_with_known_poses
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY include/
  DESTINATION include
)
```

### 6.5 Update package.xml

```xml
<depend>rclcpp</depend>
<depend>nav_msgs</depend>
<depend>sensor_msgs</depend>
<depend>tf2_ros</depend>
<depend>tf2_geometry_msgs</depend>
<depend>geometry_msgs</depend>
```

---

## 7. Lab 2: Testing the Occupancy Grid Publisher

### 7.1 Launch the Simulation

```bash
# Terminal 1
ros2 launch yakizbot_bringup simulated_robot.launch.py world_name:=small_house
```

![Lab 1.1 - Gazebo Simulation](sec8/lab1_1.png)

### 7.2 Start the Mapping Node

```bash
# Terminal 2
ros2 run yakizbot_mapping mapping_with_known_poses
```

### 7.3 Visualize in RViz

```bash
# Terminal 3
rviz2
```

In RViz:
- Set Fixed Frame to `odom`
- Add TF display
- Add Map display (topic: `/map`)

![Lab 1.2 - RViz Setup](sec8/lab1_2.png)

### 7.4 Observe Robot Trajectory

As you move the robot with the joystick, the map will show the robot's path as black cells.

![Lab 1.3 - Robot Trajectory](sec8/lab1_3.png)

### 7.5 Test Different Parameters

```bash
# Try a smaller map
ros2 run yakizbot_mapping mapping_with_known_poses --ros-args -p width:=5.0 -p height:=5.0
```

---

## 8. Lab 3: Drawing Obstacles on Occupancy Grid – C++ Implementation

### 8.1 Update Header File

Add to `mapping_with_known_poses.hpp`:

```cpp
// Add new utility functions
std::vector<Pose> bresenham(Pose start, Pose end);

struct CellValue
{
    Pose pose;
    double value;
};

std::vector<CellValue> inverseSensorModel(const Pose & robot_pose, const Pose & beam_pose);
```

### 8.2 Implement Bresenham Algorithm

Add to `mapping_with_known_poses.cpp`:

```cpp
std::vector<Pose> bresenham(Pose start, Pose end)
{
    std::vector<Pose> line;
    
    int dx = abs(end.x - start.x);
    int dy = abs(end.y - start.y);
    int sx = start.x < end.x ? 1 : -1;
    int sy = start.y < end.y ? 1 : -1;
    int err = dx - dy;
    
    int x = start.x;
    int y = start.y;
    
    while (true) {
        line.push_back(Pose(x, y));
        
        if (x == end.x && y == end.y) break;
        
        int e2 = 2 * err;
        if (e2 > -dy) {
            err -= dy;
            x += sx;
        }
        if (e2 < dx) {
            err += dx;
            y += sy;
        }
    }
    
    return line;
}
```

### 8.3 Implement Inverse Sensor Model

```cpp
std::vector<CellValue> inverseSensorModel(const Pose & robot_pose, const Pose & beam_pose)
{
    std::vector<CellValue> cells;
    
    // Get line from robot to beam
    std::vector<Pose> line = bresenham(robot_pose, beam_pose);
    
    // Last cell is occupied
    cells.push_back({line.back(), 100});
    
    // All other cells are free
    for (size_t i = 0; i < line.size() - 1; i++) {
        cells.push_back({line[i], 0});
    }
    
    return cells;
}
```

### 8.4 Update Scan Callback

Replace the robot marking code with obstacle marking:

```cpp
void MappingWithKnownPoses::scanCallback(const sensor_msgs::msg::LaserScan::SharedPtr scan)
{
    try {
        // Get transform
        auto t = tf_buffer_->lookupTransform(
            map_.header.frame_id,
            scan->header.frame_id,
            tf2::TimePointZero
        );
        
        // Get robot pose
        Pose robot_pose = coordinatesToPose(
            t.transform.translation.x,
            t.transform.translation.y,
            map_.info
        );
        
        if (!poseOnMap(robot_pose, map_.info)) {
            RCLCPP_ERROR(this->get_logger(), "Robot is out of the map!");
            return;
        }
        
        // Convert quaternion to Euler angles
        tf2::Quaternion q(
            t.transform.rotation.x,
            t.transform.rotation.y,
            t.transform.rotation.z,
            t.transform.rotation.w
        );
        tf2::Matrix3x3 m(q);
        double roll, pitch, yaw;
        m.getRPY(roll, pitch, yaw);
        
        // Process each laser beam
        for (size_t i = 0; i < scan->ranges.size(); i++) {
            float range = scan->ranges[i];
            
            // Skip invalid readings
            if (std::isinf(range) || std::isnan(range)) continue;
            if (range < scan->range_min || range > scan->range_max) continue;
            
            // Calculate angle in laser frame
            double angle = scan->angle_min + i * scan->angle_increment;
            
            // Calculate in map frame
            double beam_x = range * cos(angle + yaw) + t.transform.translation.x;
            double beam_y = range * sin(angle + yaw) + t.transform.translation.y;
            
            // Convert to pose on map
            Pose beam_pose = coordinatesToPose(beam_x, beam_y, map_.info);
            
            if (!poseOnMap(beam_pose, map_.info)) continue;
            
            // Get cells from inverse sensor model
            auto cells = inverseSensorModel(robot_pose, beam_pose);
            
            // Mark cells on map
            for (const auto & cell : cells) {
                unsigned int idx = poseToCell(cell.pose, map_.info);
                map_.data[idx] = cell.value;
            }
        }
        
    } catch (tf2::TransformException & ex) {
        RCLCPP_ERROR(this->get_logger(), "Unable to transform: %s", ex.what());
        return;
    }
}
```

---

## 9. Lab 4: Testing Obstacle Drawing

### 9.1 Run the System

```bash
# Terminal 1: Launch simulation
ros2 launch yakizbot_bringup simulated_robot.launch.py world_name:=small_house

# Terminal 2: Start mapping node
ros2 run yakizbot_mapping mapping_with_known_poses

# Terminal 3: RViz
rviz2
```

![Lab 2.1 - Gazebo Small House](sec8/lab2_1.png)

### 9.2 RViz Configuration

In RViz:
- Fixed Frame: `odom`
- Add TF display
- Add LaserScan display (topic: `/scan`)
- Add Map display (topic: `/map`)

![Lab 2.2 - RViz Setup with LaserScan](sec8/lab2_2.png)

### 9.3 Observe Obstacle Detection

As the robot moves, the map will show:
- **Black cells**: where laser beams hit obstacles
- **Gray cells**: unknown areas

![Lab 2.3 - Map with Obstacles](sec8/lab2_3.png)

---

## 10. Lab 5: Laser Model Implementation – C++

### 10.1 Add Constants and Functions to Header

Add to `mapping_with_known_poses.hpp`:

```cpp
// Global constants
inline const double PRIOR_PROBABILITY = 0.5;
inline const double OCCUPANCY_PROBABILITY = 0.9;
inline const double FREE_PROBABILITY = 0.35;

// Log odds conversion functions
double probToLogOdds(double p);
double logOddsToProb(double l);

// Update inverse sensor model to return probabilities
std::vector<std::pair<Pose, double>> inverseSensorModelProb(
    const Pose & robot_pose, 
    const Pose & beam_pose
);
```

### 10.2 Implement Log Odds Functions

```cpp
double probToLogOdds(double p)
{
    return log(p / (1.0 - p));
}

double logOddsToProb(double l)
{
    return 1.0 - 1.0 / (1.0 + exp(l));
}
```

### 10.3 Update Inverse Sensor Model

```cpp
std::vector<std::pair<Pose, double>> inverseSensorModelProb(
    const Pose & robot_pose, 
    const Pose & beam_pose
)
{
    std::vector<std::pair<Pose, double>> cells;
    
    // Get line from robot to beam
    std::vector<Pose> line = bresenham(robot_pose, beam_pose);
    
    // Last cell is occupied (with probability)
    cells.push_back({line.back(), OCCUPANCY_PROBABILITY});
    
    // All other cells are free (with probability)
    for (size_t i = 0; i < line.size() - 1; i++) {
        cells.push_back({line[i], FREE_PROBABILITY});
    }
    
    return cells;
}
```

---

## 11. Lab 6: Testing the Laser Model

### 11.1 Run with Laser Model

```bash
# Terminal 1: Launch simulation
ros2 launch yakizbot_bringup simulated_robot.launch.py world_name:=small_house

# Terminal 2: Start mapping node
ros2 run yakizbot_mapping mapping_with_known_poses

# Terminal 3: RViz
rviz2
```

![Lab 3.1 - RViz with Laser Model](sec8/lab3_1.png)

### 11.2 Observe Results

The map now shows:
- Free cells marked in white
- Occupied cells marked in black
- Smoother transitions

![Lab 3.2 - Map with Free and Occupied](sec8/lab3_2.png)

---

## 12. Lab 7: Probabilistic Occupancy Grid – C++ Implementation

### 12.1 Add Probability Map to Header

Add to `mapping_with_known_poses.hpp`:

```cpp
class MappingWithKnownPoses : public rclcpp::Node
{
    // ... existing code ...
    
private:
    // ... existing members ...
    
    // Probability map (in log odds form)
    std::vector<double> probability_map_;
};
```

### 12.2 Initialize Probability Map

Add to constructor:

```cpp
// Initialize probability map (log odds form)
probability_map_.resize(map_.info.width * map_.info.height, 
                        probToLogOdds(PRIOR_PROBABILITY));
```

### 12.3 Update Scan Callback with Probabilistic Approach

```cpp
void MappingWithKnownPoses::scanCallback(const sensor_msgs::msg::LaserScan::SharedPtr scan)
{
    try {
        // Get transform
        auto t = tf_buffer_->lookupTransform(
            map_.header.frame_id,
            scan->header.frame_id,
            tf2::TimePointZero
        );
        
        // Get robot pose
        Pose robot_pose = coordinatesToPose(
            t.transform.translation.x,
            t.transform.translation.y,
            map_.info
        );
        
        if (!poseOnMap(robot_pose, map_.info)) {
            RCLCPP_ERROR(this->get_logger(), "Robot is out of the map!");
            return;
        }
        
        // Convert quaternion to Euler angles
        tf2::Quaternion q(
            t.transform.rotation.x,
            t.transform.rotation.y,
            t.transform.rotation.z,
            t.transform.rotation.w
        );
        tf2::Matrix3x3 m(q);
        double roll, pitch, yaw;
        m.getRPY(roll, pitch, yaw);
        
        // Process each laser beam
        for (size_t i = 0; i < scan->ranges.size(); i++) {
            float range = scan->ranges[i];
            
            // Skip invalid readings
            if (std::isinf(range) || std::isnan(range)) continue;
            if (range < scan->range_min || range > scan->range_max) continue;
            
            // Calculate angle in laser frame
            double angle = scan->angle_min + i * scan->angle_increment;
            
            // Calculate in map frame
            double beam_x = range * cos(angle + yaw) + t.transform.translation.x;
            double beam_y = range * sin(angle + yaw) + t.transform.translation.y;
            
            // Convert to pose on map
            Pose beam_pose = coordinatesToPose(beam_x, beam_y, map_.info);
            
            if (!poseOnMap(beam_pose, map_.info)) continue;
            
            // Get probabilistic cells from inverse sensor model
            auto cells = inverseSensorModelProb(robot_pose, beam_pose);
            
            // Update probability map using log odds
            for (const auto & cell : cells) {
                unsigned int idx = poseToCell(cell.first, map_.info);
                
                // Update rule: l_new = l_old + l_measurement - l_prior
                probability_map_[idx] += probToLogOdds(cell.second) - probToLogOdds(PRIOR_PROBABILITY);
            }
        }
        
    } catch (tf2::TransformException & ex) {
        RCLCPP_ERROR(this->get_logger(), "Unable to transform: %s", ex.what());
        return;
    }
}
```

### 12.4 Update Timer Callback for Probabilistic Map

```cpp
void MappingWithKnownPoses::timerCallback()
{
    // Convert probability map to occupancy grid
    for (size_t i = 0; i < probability_map_.size(); i++) {
        double prob = logOddsToProb(probability_map_[i]);
        map_.data[i] = static_cast<int8_t>(prob * 100);
    }
    
    map_.header.stamp = this->get_clock()->now();
    map_publisher_->publish(map_);
}
```

---

## 13. Lab 8: Testing Probabilistic Mapping

### 13.1 Run the Probabilistic Mapper

```bash
# Terminal 1: Launch simulation
ros2 launch yakizbot_bringup simulated_robot.launch.py world_name:=small_house

# Terminal 2: Start mapping node
ros2 run yakizbot_mapping mapping_with_known_poses

# Terminal 3: RViz
rviz2
```

![Lab 4.1 - Probabilistic Mapping Setup](sec8/lab4_1.png)

### 13.2 Observe the Results

The probabilistic map shows:
- **Gradient values** instead of just black/white
- Cells with probability between 0 and 100
- More stable mapping (no flickering)
- Smooth transitions between areas

![Lab 4.2 - Probabilistic Map with Gradient](sec8/lab4_2.png)

### 13.3 Key Observations

| Feature | Deterministic Approach | Probabilistic Approach |
|---------|------------------------|------------------------|
| Cell values | 0 or 100 only | Any value 0-100 |
| Conflicting readings | Last one wins | Both contribute |
| Map stability | Flickering | Stable |
| Uncertainty representation | No | Yes (gradients) |

---

## Summary

| Concept | Key Point |
|---------|-----------|
| **Mapping with Known Poses** | Given robot poses and sensor readings, calculate the map |
| **Occupancy Grid** | Discrete cells representing free, occupied, unknown areas |
| **LaserScan Message** | Contains ranges, angles, and metadata for interpretation |
| **Coordinate Transformation** | Convert laser readings from laser frame to map frame |
| **Bresenham Algorithm** | Draw lines in discrete grid to find traversed cells |
| **Inverse Sensor Model** | Maps laser readings to cell probabilities |
| **Probabilistic Approach** | Use probabilities instead of binary values |
| **Log Odds Notation** | Simplify probability updates with addition |
| **Update Rule** | l_new = l_old + l_measurement - l_prior |

---

## References

- **Main Course**: "Self-Driving and ROS 2: Learn by Doing - Map & Localization" (Udemy, Section 8)
- [Link to Course](https://www.udemy.com/course/self-driving-and-ros-2-learn-by-doing-map-localization/)
- Bresenham's Line Algorithm
- Probabilistic Robotics (Thrun, Burgard, Fox)
- ROS 2 Documentation