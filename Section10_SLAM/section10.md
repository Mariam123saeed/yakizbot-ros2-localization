# Section 10 – Simultaneous Localization and Mapping (SLAM)

> **Course Source**: This content is based on Section 10 of the Udemy course  
> **"Self-Driving and ROS 2: Learn by Doing - Map & Localization"**  
> [Link to Course](https://www.udemy.com/course/self-driving-and-ros-2-learn-by-doing-map-localization/)

## Table of Contents

### Part 1: Theoretical Foundations
1. [Introduction to SLAM](#1-introduction-to-slam)
2. [Why Another Mapping Approach?](#2-why-another-mapping-approach)
3. [The Chicken and Egg Problem](#3-the-chicken-and-egg-problem)
4. [Particle Filter SLAM](#4-particle-filter-slam)
5. [Extended Kalman Filter SLAM (EKF SLAM)](#5-extended-kalman-filter-slam-ekf-slam)
6. [Graph SLAM](#6-graph-slam)
   - [6.1 Graph Structure](#61-graph-structure)
   - [6.2 Front-End and Back-End](#62-front-end-and-back-end)
7. [slam_toolbox](#7-slam_toolbox)

### Part 2: Laboratory Work
8. [Lab 1: Simulating Odometry Errors](#8-lab-1-simulating-odometry-errors)
9. [Lab 2: Visualizing the Effects of Odometry Errors on Mapping](#9-lab-2-visualizing-the-effects-of-odometry-errors-on-mapping)
10. [Lab 3: Setting Up slam_toolbox](#10-lab-3-setting-up-slam_toolbox)
11. [Lab 4: Testing slam_toolbox](#11-lab-4-testing-slam_toolbox)
12. [Lab 5: Starting All Functionalities](#12-lab-5-starting-all-functionalities)

---

# Part 1: Theoretical Foundations

## 1. Introduction to SLAM

Up to this moment, we have already solved two of the most important problems in autonomous navigation for robotics:

1. **Mapping with Known Poses** – Creating a map of the environment (occupancy grid) using odometry measurements and lidar readings
2. **Global Localization (Localization with Known Map)** – Determining the robot's current position within a map by comparing sensor readings with the map and correcting odometry errors

In this section, we set ourselves a far more ambitious goal: to solve **both problems simultaneously**. This problem is called **SLAM**, which stands for **Simultaneous Localization and Mapping**.

![SLAM](sec10/SLAM.png)

### 1.1 Problem Definition

To define this problem, we use the same graph representation that helped us understand and solve both previous problems:

- **uₜ**: Odometry measurement at time t (robot movement information)
- **zₜ**: Sensor reading at time t (lidar scans of the environment)
- **xₜ**: Robot's position at time t (what we want to estimate)
- **m**: Map of the environment (what we want to create)

Using just these two pieces of information (odometry and sensor readings), the ambitious goal is to create a map of the environment and simultaneously use this map to locate the robot and understand its position.

---

## 2. Why Another Mapping Approach?

### 2.1 The Problem with Sequential Approach

You might wonder: why complicate things by trying to solve two such complex problems simultaneously? Can't we simply:

1. Use mapping with known poses to generate an occupancy grid
2. Then use that map in the localization with known map algorithm to solve global localization?

This approach is **possible**, but it's not the best. Let's examine why.

### 2.2 The Role of Odometry in Mapping

In the mapping with known poses problem, the robot's odometry is the **only localization source**. We use it to calculate the robot's pose (x) and know where each lidar reading was taken.

When we implemented this algorithm in simulation (Gazebo), we didn't encounter problems. The odometry was perfect, so assuming u (odometry) = x (actual position) was valid.

### 2.3 What Happens in the Real World?

In the real world, odometry is **never perfect**. Small errors occur due to:
- Wheel wear
- Incorrect wheel radius measurement
- Wheel slippage
- Uneven terrain

A tiny error (e.g., 1 cm in wheel radius) produces a localization error that **accumulates** as the robot moves. The odometry system thinks the robot moved 1 meter, but in reality it only traveled 98 cm.

![Errors](sec10/Errors.png)

### 2.4 Consequences for Mapping

As the robot moves through the environment, this error accumulates. When the robot returns to a previously visited area:

- Walls appear in different positions
- The map becomes distorted
- There's no match between what the laser sees and the map

**All because of a small, inevitable odometry error that accumulates over time.**

For this reason, SLAM is one of the most active areas in autonomous driving research. Its purpose is to create a map using odometry and lidar scans, while simultaneously using the map being created to correct odometry errors and locate the robot.

---

## 3. The Chicken and Egg Problem

How can we solve both problems at once? We need an algorithm that:

- During map creation, uses the partial map to improve robot localization and correct odometry errors
- Uses the partial output of localization to improve map quality

### 3.1 The Interdependence

There's a deep relationship between localization and mapping:

| Problem | What it Needs |
|---------|---------------|
| **Localization** | A map to function and correct odometry errors |
| **Mapping** | Knowledge of robot's current pose (localization) to extract an accurate map |

This is a **chicken and egg situation**:
- Localization cannot function without a map
- Mapping cannot function without knowing the robot's position

![Chicken and Egg](sec10/ChikenAndEggProblem1.png)

### 3.2 The Solution

Given this tight interdependence, the only approach that makes sense is to solve them **simultaneously** in an iterative fashion, using the partial output of one algorithm as input for the other, and vice versa.

---

## 4. Particle Filter SLAM

### 4.1 The Core Idea

The first and most intuitive approach is to reuse particle filter technology from Monte Carlo localization. In particle filter SLAM, each particle contains:

- Robot pose (x, y, θ)
- Weight (probability that this hypothesis is correct)
- **A map** (occupancy grid) of the environment

![Particle Filter SLAM](sec10/ParticleFilterSLAM.png)

### 4.2 How It Works

Each particle creates and maintains its **own map** – its own hypothesis of what the surrounding world looks like, based on sensor readings and the particle's pose. There is no single common map; each particle has its own.

#### Step 1: Initial Guess
Random particles are generated in an initial region of the map.

![Particle Filter SLAM Step 1](sec10/ParticleFilterSLAMStep1.png)

#### Step 2: Map Update
When sensor data arrives, each particle (based on its position) starts generating/updating its own map.

![Particle Filter SLAM Step 2](sec10/ParticleFilterSLAMStep2.png)

#### Step 3: Measurement Update
A weight is assigned to each particle based on:
- How well sensor readings match the map
- How consistent the map is with previous readings

![Particle Filter SLAM Step 3](sec10/ParticleFilterSLAMStep3.png)

#### Step 4: State Prediction
As the robot moves, all particles are moved using the odometry motion model (accounting for measurement errors).

![Particle Filter SLAM Step 4](sec10/ParticleFilterSLAMStep4.png)

#### Step 5: Resampling
Particles with higher weight survive; those with lower weight are eliminated. New particles are added in new areas of the map.

![Particle Filter SLAM Step 5](sec10/ParticleFilterSLAMStep5.png)

### 4.3 Algorithm Flow

Particle filter SLAM is the iteration of these four steps, alternating map creation steps with localization steps that correct odometry errors.

### 4.4 Limitations

The main limitation is **computational and memory cost**. For each particle, we must create, update, and maintain an entire different map. In very large environments or for 3D mapping, this approach is often impossible to adopt.

---

## 5. Extended Kalman Filter SLAM (EKF SLAM)

### 5.1 Kalman Filter Reminder

The Kalman filter algorithm consists of three steps:
1. **Initial Guess** – initial probability distribution
2. **State Prediction** – uses encoder information to estimate new position
3. **Measurement Update** – updates based on IMU readings

![Kalman Filter Steps](sec10/KalmanFilterSteps.png)

### 5.2 Why Extended Kalman Filter?

The Kalman filter only works with Gaussian distributions. However, not all random variables can be expressed with Gaussian distributions; some are non-linear. The **Extended Kalman Filter (EKF)** introduces a **linearization** step that allows it to work with non-linear distributions.

![EKF SLAM](sec10/EKFSLAM.png)

### 5.3 How EKF SLAM Works

#### Step 1: Initial Guess
Start with an initial guess of the robot's position, associated with a certain covariance (uncertainty).

![EKF SLAM Step 1](sec10/EKFSLAMStep1.png)

#### Step 2: State Prediction
As the robot moves, use odometry to estimate the new position. The uncertainty increases (wider Gaussian).

![EKF SLAM Step 2](sec10/EKFSLAMStep2.png)

#### Step 3: Measurement Prediction
The robot scans the environment and detects features (landmarks). We can estimate where we expect to see the same feature in the new position.

![EKF SLAM Step 3](sec10/EKFSLAMStep3.png)

#### Step 4: Compare with Obtained Measurement
The prediction is compared with actual sensor data.

![EKF SLAM Step 4](sec10/EKFSLAMStep4.png)

#### Step 5: Data Association
We ask: Is the feature seen by the sensor the same as the feature seen in the previous position, or is it a new one?

Due to odometry errors, the same feature may appear in different positions on the map. We need to determine whether they're actually the same feature.

![EKF SLAM Step 5](sec10/EKFSLAMStep5.png)

#### Step 6: Update
When we realize that two features detected in different positions are actually the same, we can use this information to correct odometry errors and improve robot localization.

![EKF SLAM Step 6](sec10/EKFSLAMStep6.png)

---

## 6. Graph SLAM

### 6.1 Graph Structure

A graph is a set of **nodes** (vertices) connected by **edges**. In graph SLAM:
- **Nodes** represent robot poses and environmental landmarks
- **Edges** represent constraints between nodes

![Graph SLAM](sec10/GraphSLAM1.png)

### 6.2 How Graph SLAM Works

#### Step 1: Initial Pose
Start with an initial robot pose (node 0).

#### Step 2: Adding Robot Poses
As the robot moves, add new nodes for each new pose, connected by edges representing odometry measurements.

#### Step 3: Adding Landmarks
When the robot detects landmarks (features in the environment), add them as nodes, connected by edges representing sensor measurements (distance, direction).

![Graph SLAM Structure](sec10/GraphSLAM2.png)

### 6.3 Constraints as Springs

Odometry and sensor measurements are **noisy**. Graph edges are not rigid – they're like **springs** that can stretch or compress to accommodate measurement errors.

### 6.4 Front-End and Back-End

The graph SLAM algorithm is decomposed into two components:

![Graph SLAM Front-End and Back-End](sec10/GraphSLAMFrontBack.png)

#### Front-End
- Offers interface to sensors (odometry, lidar)
- Receives raw data
- Adds new nodes (robot poses and landmarks) to the graph
- Constantly building the graph

#### Back-End
- Optimizes the graph periodically
- Performs **data association** – determines whether two features seen in different positions are the same
- Performs **loop closure** – determines if the robot has already passed through a certain position
- Compresses or expands the springs to make the graph consistent
- Removes duplicated nodes
- Passes the optimized graph back to the front-end

### 6.5 Loop Closure

When the robot returns to a previously visited area, it **closes a loop**. This significantly improves map quality by correcting accumulated odometry errors.

---

## 7. slam_toolbox

### 7.1 What is slam_toolbox?

**slam_toolbox** is an open-source ROS2 package that implements graph SLAM for 2D mapping. It offers several features:

| Feature | Description |
|---------|-------------|
| **Mapping** | Create maps from odometry and lidar data |
| **Localization** | Localize robot once the map is created |
| **Lifelong Mapping** | Continuously update existing maps when environment changes |
| **Map Merging** | Merge maps from multiple robots |

![SLAM Toolbox](sec10/SLAMToolbox.png)

### 7.2 Why Use slam_toolbox?

- Graph SLAM has proven to be one of the most accurate approaches
- It's flexible – landmarks can be any feature (2D lidar, camera)
- Completely integrated with ROS2
- Offers extensive configuration options

---

# Part 2: Laboratory Work

## 8. Lab 1: Simulating Odometry Errors

### 8.1 Objective

Demonstrate how a tiny odometry error can compromise map quality by introducing an error in wheel radius calculation.

### 8.2 Modify Controller Configuration

Open `yakizbot_controller/config/yakizbot_controllers.yaml` and introduce a small error in wheel radius:

```yaml
controller_server:
  ros__parameters:
    wheel_radius: 0.036   # Real value: 0.033 m (3mm error)
    wheel_separation: 0.25
```

### 8.3 Build and Launch

```bash
cd ~/yakizbot_ws
colcon build

# Launch simulation with small house
ros2 launch yakizbot_bringup simulated_robot.launch.py world_name:=small_house
```

### 8.4 Start Mapping Node

```bash
# Terminal 2
ros2 run yakizbot_mapping mapping_with_known_poses
```

### 8.5 Visualize in RViz

```bash
# Terminal 3
rviz2
```

Configure RViz:
- Fixed Frame: `odom`
- Add TF, LaserScan, and Map displays

![Lab 1.1 - RViz Setup](sec10/lab1_1.png)
![Lab 1.2 - LaserScan](sec10/lab1_2.png)

### 8.6 Observe the Results

As the robot moves, observe:
- The map becomes increasingly distorted
- Walls are not straight
- The same wall appears in different positions
- The map quality degrades with robot movement

This demonstrates how a tiny odometry error (3mm) can completely compromise map quality when only odometry is used for localization.

---

## 9. Lab 2: Visualizing the Effects of Odometry Errors on Mapping

### 9.1 Launch in Warehouse Environment

```bash
# Terminal 1
ros2 launch yakizbot_bringup simulated_robot.launch.py world_name:=small_warehouse
```

![Lab 2.1 - Gazebo Small Warehouse](sec10/lab2_1.png)

### 9.2 Start Mapping

```bash
# Terminal 2
ros2 run yakizbot_mapping mapping_with_known_poses
```

### 9.3 RViz Configuration

```bash
# Terminal 3
rviz2
```

Add displays:
- Fixed Frame: `odom`
- TF
- LaserScan
- Map

![Lab 2.2 - RViz Setup](sec10/lab2_2.png)

### 9.4 Observe Map Quality Degradation

Move the robot through the warehouse. Notice:
- The map becomes increasingly distorted
- Walls and obstacles are misaligned
- The same obstacle appears in multiple positions

![Lab 2.3 - Distorted Map](sec10/lab2_3.png)
![Lab 2.4 - Misaligned Walls](sec10/lab2_4.png)
![Lab 2.5 - Poor Map Quality](sec10/lab2_5.png)

---

## 10. Lab 3: Setting Up slam_toolbox

### 10.1 Create Launch File

Create `yakizbot_mapping/launch/slam.launch.py`:

```python
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch.conditions import IfCondition, UnlessCondition
from ament_index_python.packages import get_package_share_directory
import os

def generate_launch_description():
    # Declare arguments
    declare_use_sim_time = DeclareLaunchArgument(
        'use_sim_time',
        default_value='true',
        description='Use simulation time'
    )
    
    declare_slam_config = DeclareLaunchArgument(
        'slam_config',
        default_value=os.path.join(
            get_package_share_directory('yakizbot_mapping'),
            'config',
            'slam_toolbox.yaml'
        ),
        description='SLAM Toolbox configuration file'
    )
    
    # Get runtime values
    use_sim_time = LaunchConfiguration('use_sim_time')
    slam_config = LaunchConfiguration('slam_config')
    
    # SLAM Toolbox node
    slam_toolbox = Node(
        package='slam_toolbox',
        executable='sync_slam_toolbox_node',
        name='slam_toolbox',
        output='screen',
        parameters=[
            slam_config,
            {'use_sim_time': use_sim_time}
        ]
    )
    
    # Map saver node
    map_saver = Node(
        package='nav2_map_server',
        executable='map_saver_server',
        name='map_saver_server',
        output='screen',
        parameters=[{
            'save_map_timeout': 5.0,
            'use_sim_time': use_sim_time,
            'free_thresh_default': 0.196,
            'occupied_thresh_default': 0.65
        }]
    )
    
    # List of lifecycle nodes
    lifecycle_nodes = ['map_saver_server']
    
    # Check ROS distro for slam_toolbox lifecycle status
    import os
    ros_distro = os.environ.get('ROS_DISTRO', '')
    if ros_distro != 'humble':
        lifecycle_nodes.append('slam_toolbox')
    
    # Lifecycle manager
    lifecycle_manager = Node(
        package='nav2_lifecycle_manager',
        executable='lifecycle_manager',
        name='lifecycle_manager',
        output='screen',
        parameters=[{
            'node_names': lifecycle_nodes,
            'use_sim_time': use_sim_time
        }]
    )
    
    return LaunchDescription([
        declare_use_sim_time,
        declare_slam_config,
        slam_toolbox,
        map_saver,
        lifecycle_manager
    ])
```

### 10.2 Create slam_toolbox Configuration File

Create `yakizbot_mapping/config/slam_toolbox.yaml`:

```yaml
slam_toolbox:
  ros__parameters:
    # General parameters
    use_sim_time: true
    odom_frame: odom
    map_frame: map
    base_frame: base_footprint
    scan_topic: scan
    
    # Graph parameters
    solver_plugin: solver_plugins::CeresSolver
    ceres_linear_solver: SPARSE_NORMAL_CHOLESKY
    ceres_loss_function: None
    
    # Mapping parameters
    mode: mapping
    resolution: 0.05
    max_laser_range: 12.0
    minimum_time_interval: 0.5
    transform_timeout: 0.2
    tf_buffer_duration: 30.0
    stack_size_to_use: 40000000
    
    # Loop closure parameters
    enable_interactive_mode: true
    use_scan_matching: true
    use_scan_barycenter: true
    minimum_travel_distance: 0.5
    minimum_travel_heading: 0.5
    scan_buffer_size: 10
    scan_buffer_maximum_size: 20
    link_match_minimum_response_fine: 0.1
    link_scan_maximum_distance: 1.5
    
    # Loop closure matching
    do_loop_closing: true
    loop_match_minimum_chain_size: 10
    loop_match_maximum_variance: 0.5
    loop_match_minimum_response_coarse: 0.35
    loop_match_minimum_response_fine: 0.45
```

### 10.3 Update CMakeLists.txt

Add to `yakizbot_mapping/CMakeLists.txt`:

```cmake
install(DIRECTORY config launch
  DESTINATION share/${PROJECT_NAME}
)
```

### 10.4 Update package.xml

```xml
<exec_depend>slam_toolbox</exec_depend>
<exec_depend>nav2_map_server</exec_depend>
<exec_depend>nav2_lifecycle_manager</exec_depend>
```

### 10.5 Install slam_toolbox

```bash
sudo apt install ros-humble-slam-toolbox
```

### 10.6 Build

```bash
cd ~/yakizbot_ws
colcon build
```

---

## 11. Lab 4: Testing slam_toolbox

### 11.1 Launch the Simulation

```bash
# Terminal 1
ros2 launch yakizbot_bringup simulated_robot.launch.py world_name:=small_warehouse
```

### 11.2 Start slam_toolbox

```bash
# Terminal 2
ros2 launch yakizbot_mapping slam.launch.py
```

### 11.3 Visualize in RViz

```bash
# Terminal 3
rviz2
```

**RViz Configuration:**
- Fixed Frame: `map`
- Add TF display
- Add LaserScan display (topic: `/scan`)
- Add Map display (topic: `/map`)
- Add MarkerArray display (topic: `/slam_toolbox/graph`)

### 11.4 Explore the Environment

Move the robot through the warehouse:

1. **Observe map creation** – The map is updated in real-time
2. **Observe graph building** – Green markers show the graph nodes (robot poses)
3. **Close loops** – When the robot returns to previously visited areas, loop closure corrects accumulated errors
4. **Map quality** – Walls and obstacles remain straight despite odometry errors

![slam_toolbox in action](sec10/slam_toolbox_sync.png)

### 11.5 Save the Map

In RViz, add the SLAM Toolbox panel:
- **Panels → Add New Panel → slam_toolbox_plugin**

Set the save directory (e.g., `~/maps/`) and map name (e.g., `small_warehouse`), then click **Save Map**.

---

## 12. Lab 5: Starting All Functionalities

### 12.1 Update Simulated Robot Launch File

Modify `yakizbot_bringup/launch/simulated_robot.launch.py`:

```python
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import os

def generate_launch_description():
    # Declare arguments
    declare_use_slam = DeclareLaunchArgument(
        'use_slam',
        default_value='false',
        description='Use SLAM instead of localization'
    )
    
    declare_world_name = DeclareLaunchArgument(
        'world_name',
        default_value='empty',
        description='Gazebo world name'
    )
    
    # Get runtime values
    use_slam = LaunchConfiguration('use_slam')
    world_name = LaunchConfiguration('world_name')
    
    # Include gazebo launch
    gazebo_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory('yakizbot_description'),
                'launch',
                'gazebo.launch.py'
            )
        ),
        launch_arguments={'world_name': world_name}.items()
    )
    
    # Controller node
    controller = Node(
        package='yakizbot_controller',
        executable='controller',
        output='screen'
    )
    
    # Joystick node
    joystick = Node(
        package='yakizbot_controller',
        executable='joystick_teleop',
        output='screen'
    )
    
    # Safety stop node
    safety_stop = Node(
        package='yakizbot_utils',
        executable='safety_stop',
        output='screen'
    )
    
    # Localization launch file (AMCL)
    localization_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory('yakizbot_localization'),
                'launch',
                'global_localization.launch.py'
            )
        ),
        condition=UnlessCondition(use_slam)
    )
    
    # SLAM launch file
    slam_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory('yakizbot_mapping'),
                'launch',
                'slam.launch.py'
            )
        ),
        condition=IfCondition(use_slam)
    )
    
    # RViz for localization
    rviz_localization = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        arguments=['-d', os.path.join(
            get_package_share_directory('yakizbot_localization'),
            'rviz',
            'global_localization.rviz'
        )],
        parameters=[{'use_sim_time': True}],
        output='screen',
        condition=UnlessCondition(use_slam)
    )
    
    # RViz for SLAM
    rviz_slam = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        arguments=['-d', os.path.join(
            get_package_share_directory('yakizbot_mapping'),
            'rviz',
            'slam.rviz'
        )],
        parameters=[{'use_sim_time': True}],
        output='screen',
        condition=IfCondition(use_slam)
    )
    
    return LaunchDescription([
        declare_use_slam,
        declare_world_name,
        gazebo_launch,
        controller,
        joystick,
        safety_stop,
        localization_launch,
        slam_launch,
        rviz_localization,
        rviz_slam
    ])
```

### 12.2 Test in SLAM Mode

```bash
ros2 launch yakizbot_bringup simulated_robot.launch.py use_slam:=true world_name:=small_warehouse
```

### 12.3 Test in Localization Mode

```bash
ros2 launch yakizbot_bringup simulated_robot.launch.py use_slam:=false world_name:=small_warehouse
```

---

## Summary

| Concept | Key Point |
|---------|-----------|
| **SLAM** | Simultaneous Localization and Mapping – solve both problems together |
| **Odometry Error Impact** | Tiny errors accumulate, causing distorted maps |
| **Chicken and Egg** | Localization needs map; mapping needs localization |
| **Particle Filter SLAM** | Each particle has its own map; high computational cost |
| **EKF SLAM** | Extended Kalman filter with linearization; handles non-linear distributions |
| **Graph SLAM** | Nodes = poses + landmarks; Edges = constraints (springs) |
| **Front-End** | Builds graph from sensor data |
| **Back-End** | Optimizes graph; loop closure; data association |
| **Loop Closure** | Corrects accumulated errors when robot revisits areas |
| **slam_toolbox** | ROS2 package implementing graph SLAM |
| **Lifelong Mapping** | Update existing maps when environment changes |

---

## References

- **Main Course**: "Self-Driving and ROS 2: Learn by Doing - Map & Localization" (Udemy, Section 10)
- [Link to Course](https://www.udemy.com/course/self-driving-and-ros-2-learn-by-doing-map-localization/)
- Probabilistic Robotics (Thrun, Burgard, Fox)
- slam_toolbox Documentation: https://github.com/SteveMacenski/slam_toolbox
- ROS 2 Documentation