# Section 6 – Sensors for Localization & Mapping

> **Course Source**: This content is based on Section 6 of the Udemy course  
> **"Self-Driving and ROS 2: Learn by Doing - Map & Localization"**

## Table of Contents

### Part 1: Theoretical Foundations
1. [Localization and Mapping: The Relationship](#1-localization-and-mapping-the-relationship)
2. [What is a Map?](#2-what-is-a-map)
3. [Types of Maps in Robotics](#3-types-of-maps-in-robotics)
4. [How Do We Build a Map?](#4-how-do-we-build-a-map)
5. [Sensors in Robotics](#5-sensors-in-robotics)
6. [Classification of Sensors by Output Dimension](#6-classification-of-sensors-by-output-dimension)
7. [Ultrasonic Sensors (Sonar)](#7-ultrasonic-sensors-sonar)
8. [LiDAR Sensors (Laser Scanner)](#8-lidar-sensors-laser-scanner)
9. [3D Sensors: LiDAR and Depth Cameras](#9-3d-sensors-lidar-and-depth-cameras)
10. [Speed and Separation Monitoring Concept](#10-speed-and-separation-monitoring-concept)
11. [Twist Mux: Managing Multiple Velocity Sources](#11-twist-mux-managing-multiple-velocity-sources)
12. [ROS2 Actions: Theory and Communication Protocol](#12-ros2-actions-theory-and-communication-protocol)

### Part 2: Laboratory Work
13. [Lab 1: Complete LiDAR Integration and Simulation](#13-lab-1-complete-lidar-integration-and-simulation)
14. [Lab 2: Twist Relay Node – Converting Twist Messages](#14-lab-2-twist-relay-node--converting-twist-messages)
15. [Lab 3: Configuring and Launching Twist Mux](#15-lab-3-configuring-and-launching-twist-mux)
16. [Lab 4: Testing Twist Mux – Lock, Priority, and Turbo](#16-lab-4-testing-twist-mux--lock-priority-and-turbo)
17. [Lab 5: Safety Stop Node – Basic Obstacle Detection](#17-lab-5-safety-stop-node--basic-obstacle-detection)
18. [Lab 6: Testing Safety Stop – First Collision Attempt](#18-lab-6-testing-safety-stop--first-collision-attempt)
19. [Lab 7: Fibonacci Action Server – C++ Implementation](#19-lab-7-fibonacci-action-server--c-implementation)
20. [Lab 8: Testing the Action Server](#20-lab-8-testing-the-action-server)
21. [Lab 9: Fibonacci Action Client – C++ Implementation](#21-lab-9-fibonacci-action-client--c-implementation)
22. [Lab 10: Testing Client-Server Communication](#22-lab-10-testing-client-server-communication)
23. [Lab 11: Complete Speed and Separation Monitoring](#23-lab-11-complete-speed-and-separation-monitoring)
24. [Lab 12: Testing Full Safety System](#24-lab-12-testing-full-safety-system)
25. [Lab 13: Visualizing Safety Zones in RViz](#25-lab-13-visualizing-safety-zones-in-rviz)

---

# Part 1: Theoretical Foundations

## 1. Localization and Mapping: The Relationship

The key takeaway from the previous section is that **odometry is imprecise**. It generates errors that grow over time and negatively affect robot localization.

**Global localization** aims to correct these errors using a **map** of the environment in which the robot moves.

This reveals the fundamental relationship between localization and mapping:

- The robot needs a **map** to localize itself and correct odometry errors
- Localization precision depends on the **accuracy of the map**

A less precise map produces equally inaccurate localization. A more accurate and detailed map ensures more precise localization, but it comes with trade-offs:

| Map Type | Precision | Computational Cost | Memory Usage |
|----------|-----------|-------------------|--------------|
| Low-detail | Low | Low | Low |
| High-detail | High | High | High |

The most appropriate map must offer a **trade-off** between localization precision and computational cost.

---

## 2. What is a Map?

A **map** is a **model of the environment** – a symbolic representation of the real world.

As with any model, there can be different representations depending on the intended use.

**Example from everyday life:**

- **Construction engineering**: Uses millimetric-resolution plans because every element must be exactly placed. A few millimeter error could cause a door not to close properly or a support structure to fail.
- **City navigation**: Such resolution is overkill. We only need to know "turn left in 500m, then go straight for 100m."

> The map accuracy depends on the **use** we make of it.

The same principle applies in robotics.

---

## 3. Types of Maps in Robotics

### 3.1 3D Maps

A complete three-dimensional reconstruction of the environment including all elements:
- Buildings and streets
- Cars, people, obstacles
- Every object in the environment

**Use case**: Drones and aerial vehicles that need to know exact position in 3D space and plan trajectories that avoid obstacles in all dimensions.

**Advantages**: Complete environmental awareness
**Disadvantages**: Computationally expensive, memory-intensive

### 3.2 2D Maps (Occupancy Grid)

A two-dimensional representation where:
- **Black cells** → Occupied space (obstacles)
- **White cells** → Free space (navigable area)
- **Gray cells** → Unexplored/unknown area

**Use case**: Wheeled mobile robots moving on a 2D plane. Sufficient for localization and obstacle avoidance.

**Advantages**: Lightweight, computationally efficient
**Disadvantages**: Loses vertical information

### 3.3 Topological Maps

An abstract representation based on a **graph** structure:
- **Nodes** → Significant places (rooms, intersections)
- **Edges** → Connections between places (corridors, paths)

**Use case**: High-level navigation where exact coordinates aren't needed. For example, a robot that only needs to know "to reach the kitchen, go through living room → gym → dining room → kitchen."

**Advantages**: Extremely lightweight, memory-efficient
**Disadvantages**: Low positional precision

---

## 4. How Do We Build a Map?

The answer depends on the **type of map** we want to create. Different representations require different tools.

In robotics, these tools are called **sensors** – electromechanical devices that allow the robot to perceive its surrounding environment.

Each sensor perceives different characteristics:

| Sensor | What it Perceives |
|--------|-------------------|
| Camera | Colors, shapes, textures |
| LiDAR | Distances to objects, walls, people |
| Sonar | Distances (lower resolution) |
| IMU | Acceleration, orientation |

> Sensors are the only way the robot has to know its environment, and therefore the only way to create a map.

---

## 5. Sensors in Robotics
![Sensors](images6/sensors.png)
### 5.1 The Sensor-Map-Localization Chain

There is a **bidirectional dependency**:

- To localize accurately → need an accurate map
- To build an accurate map → need accurate sensors
- Localization type depends on map type
- Map type depends on sensor type

### 5.2 Why Understand Sensor Physics?

Although we won't dive too deep into details, having a general knowledge of how sensors work helps us understand:

- **Advantages** of each sensor type
- **Limitations** and failure modes
- In which **environments** they work best
- What **type of data** they provide

---

## 6. Classification of Sensors by Output Dimension

Sensors can be categorized based on the **dimensionality of their output**.

### 6.1 1D Sensors (Mono-dimensional)

**Output**: Single value (distance)

**Example**: Sonars, ultrasonic sensors

**Characteristics**:
- Simplest and cheapest
- Measure distance to obstacle directly in front
- Cannot determine direction

**Use case**: Low-cost robots, collision avoidance

### 6.2 2D Sensors (Bidimensional)

**Output**: Two variables
- Distance to object
- Angle in horizontal plane

**Example**: 2D LiDAR scanners

**Characteristics**:
- Provide 360° scan of environment (rotating mechanism)
- Create complete 2D picture of surroundings

**Use case**: Indoor mobile robots, mapping, localization

### 6.3 3D Sensors (Three-dimensional)

**Output**: Three variables
- Distance to object
- Horizontal angle
- Vertical angle

**Example**: 3D LiDAR, depth cameras

**Characteristics**:
- Most advanced and expensive
- Capture complete 3D environment

**Use case**: Outdoor robots, self-driving cars, drones

---

## 7. Ultrasonic Sensors (Sonar)

![Ultrasonic](images6/ultrasonic.png)

### 7.1 Overview

One of the most widely used sensors since the early days of robotics. Popular due to:
- Low cost
- Simple operating principle
- Easy software development

### 7.2 Operating Principle

The physical principle is the same as sonars used in boats and submarines.

**Working mechanism:**

1. **Transmitter** emits an **ultrasonic wave** that travels through air
2. Wave properties are known (frequency, propagation speed = speed of sound)
3. Wave hits obstacle and is **reflected**
4. **Receiver** detects the reflected wave
5. Time difference between emission and reception is recorded

**Distance calculation:**

```
distance = (speed_of_sound × Δt) / 2
```

*Dividing by 2 because the wave travels to obstacle AND back to receiver*

### 7.3 Sources of Error

| Error Source | Description |
|--------------|-------------|
| **Speed variation** | Speed of sound depends on humidity, temperature |
| **Surface properties** | Some materials reflect waves poorly or in wrong directions |
| **Absorption** | Some materials absorb wave energy, making obstacle invisible |
| **Angle of incidence** | If surface is angled, reflection may miss receiver |

---

## 8. LiDAR Sensors (Laser Scanner)

![2D Lidar](images6/2dlidar2.png)

### 8.1 Overview

LiDAR (Light Detection and Ranging) revolutionized mobile robotics, especially in indoor environments.

### 8.2 Operating Principle

Similar to sonar but uses **light beams** instead of sound waves.

**Working mechanism:**

![2D Lidar](images6/2dLidar.png)

1. **Transmitter** emits laser beam (light) at speed of light
2. Beam travels through environment
3. Beam hits obstacle and is reflected
4. **Receiver** detects reflected beam
5. Time difference recorded

**Distance calculation:**

```
distance = (speed_of_light × Δt) / 2
```

### 8.3 Key Advantages Over Sonar

| Feature | Sonar | LiDAR |
|---------|-------|-------|
| Propagation speed | Speed of sound (~343 m/s) | Speed of light (~3×10⁸ m/s) |
| Scan speed | Slow | Very fast |
| Resolution | Low | High |

Because light is much faster than sound, LiDAR can scan the environment much more quickly. By rotating the emitter, it can create a **360° scan** of the environment, providing both distance and angle information.

### 8.4 Sources of Error

| Error Source | Description |
|--------------|-------------|
| **Reflective materials** | Mirrors may reflect beam unpredictably |
| **Transparent materials** | Glass may let beam pass through undetected |
| **Multiple reflections** | Beam can bounce multiple times, causing inaccurate readings |

---

## 9. 3D Sensors: LiDAR and Depth Cameras
![3D lidar](images6/3dlidar.png)  

### 9.1 Why 3D Sensors?

If 2D LiDAR technology works and has revolutionized self-driving robots in indoor environments, why change it? This is exactly what engineers thought when designing and developing the first 3D sensors, such as **3D LiDARs** and **3D cameras** (also known as **depth cameras**).

### 9.2 Working Principle

The working principle of these sensors is the same as 2D LiDARs – they use the propagation of light beams to calculate distances from objects. However, unlike 2D LiDARs that scan a single plane by emitting laser beams in a circle, 3D sensors perform a **complete scan of the environment using multiple planes**, essentially performing a three-dimensional scan.

### 9.3 3D Sensor Output

These sensors belong to the **3D sensors family** because their output consists of three components:

| Component | Description |
|-----------|-------------|
| **Distance** | Distance from obstacle calculated using `distance = (speed_of_light × Δt) / 2` |
| **Horizontal Angle** | Direction of the light beam on the horizontal plane (same as 2D LiDAR) |
| **Vertical Angle** | Indicates which vertical plane the measurement was taken from |

### 9.4 Point Cloud

The propagation of light beams across multiple planes that hit obstacles and get reflected allows for the reconstruction of a **three-dimensional representation** of the environment composed of points. The collection of these points, each with specific coordinates, is commonly known as a **point cloud**.

### 9.5 Depth Cameras vs 3D LiDAR

While we treated both cameras and 3D LiDARs similarly for simplicity, there are important differences:

| Feature | Depth Cameras | 3D LiDAR |
|---------|---------------|----------|
| **Output** | Point cloud + RGB image | Point cloud only |
| **Range** | Shorter | Wider measurement range |
| **Field of View** | Limited | Larger field of view |
| **Weather Robustness** | Affected by lighting | Robust against adverse weather |
| **Common Use** | Indoor robotics | Self-driving cars, outdoor robotics |

---

## 10. Speed and Separation Monitoring Concept

### 10.1 Overview

Now that we have equipped our robot with a 2D LiDAR sensor to perceive the environment, we can use this information to adapt the robot's behavior based on its surroundings.

The **speed and separation monitoring node** dynamically adjusts the robot's speed based on the distance from obstacles detected by the LiDAR. The closer the robot gets to an obstacle, the more it reduces its speed to avoid collision. If it becomes too close, the robot comes to a complete stop.

### 10.2 Why It's Important

This approach is very common in situations where **robots and humans share the working space**, allowing for safer interaction by mitigating the risk of accidental collision.

### 10.3 How It Works

Static thresholds are defined to create **virtual circles** around the robot:

| Zone | Color | Threshold | Action |
|------|-------|-----------|--------|
| **Safe Zone** | - | Outside thresholds | Robot moves at nominal speed |
| **Warning Zone** | Yellow | Reduced speed area | Robot speed reduced by half |
| **Danger Zone** | Red | Collision risk area | Robot immediately stopped |

### 10.4 Required Tools

To implement this logic, we need two tools:
1. **LiDAR sensor** – measures distance from obstacles
2. **System to dynamically change robot speed** – already available in ROS2 as **Twist Mux**

---

## 11. Twist Mux: Managing Multiple Velocity Sources

 ![Twist_mux](images6/twist_mux.png)

### 11.1 What is Twist Mux?

The **Twist Mux** (Twist Multiplexer) is a software package available in ROS2 for managing velocity commands coming from different sources and sending these messages to move the robot.

### 11.2 Why Do We Need It?

Until now, our software architecture only allowed sending a single velocity command to the robot (from the joystick). As the software becomes more complex, multiple sources may need to send velocity commands:

- Autonomous navigation system
- Web interface for remote control
- Mobile application
- Safety nodes (like our speed monitoring)

### 11.3 How Twist Mux Works

The Twist Mux acts as a **multiplexer** – it takes multiple Twist messages as input and outputs a single one that is chosen from the available sources to actually control the robot.

### 11.4 Priority and Timeout

To decide which source to use, Twist Mux associates two parameters with each incoming velocity topic:

| Parameter | Description |
|-----------|-------------|
| **Priority** | Number indicating importance (0-255, higher = more important). If two sources publish simultaneously, the one with higher priority is chosen. |
| **Timeout** | Maximum allowed inactivity period. If a source stops publishing, after timeout expires, the multiplexer switches to another source (even with lower priority). |

### 11.5 Additional Features

#### Lock Interface
Allows creating lock topics where boolean messages are published. As long as Twist Mux receives `false` messages, it continues normal operation. As soon as it receives a `true` message, it **immediately stops output** (stops the robot) and remains locked until a `false` message is received.

#### Turbo Interface
An interface for **increasing or decreasing the maximum velocity** of the robot. This allows dynamically changing the maximum allowed velocity based on obstacles detected in the environment.

---

## 12. ROS2 Actions: Theory and Communication Protocol

### 12.1 What are ROS2 Actions?

Actions are an alternative communication protocol in ROS2, in addition to:
- **Topics** (Publisher-Subscriber)
- **Services** (Request-Response)

Actions offer a **Goal-Feedback-Result** communication pattern, designed for **long-running tasks**.

### 12.2 Practical Example

Consider a robot with a camera and computer vision to detect and reach a human:

- **Human Detector Node** (Action Client): Detects human position
- **Go To Human Node** (Action Server): Moves robot to detected position

### 12.3 Action Communication Flow
![Action_flow](images6/Action1.png)
![action_flow2](images6/Action2.png)  
Action Client                     Action Server
     |                                 |
     | -------- Goal (position) -----> |
     |                                 | (starts moving)
     | <----- Feedback (progress) -----| (periodic updates)
     |                                 |
     | <----- Result (completed) ------| (when done)
     |                                 |
     | ---- Cancel (optional) -------> | (if needed)
     | <----- Result (cancelled) ------| (confirmation)
```

### 12.4 Action Components

| Message Type | Description | Direction |
|--------------|-------------|-----------|
| **Goal** | Request to start a task | Client → Server |
| **Feedback** | Periodic progress updates | Server → Client |
| **Result** | Final outcome (success/failure) | Server → Client |
| **Cancel** | Request to abort current goal | Client → Server |

### 12.5 When to Use Actions

| Communication Type | Use Case | Example |
|-------------------|----------|---------|
| **Topic** | Continuous data stream | Sensor data, velocity commands |
| **Service** | Short, immediate operations | Reset, spawn, configuration |
| **Action** | Long-running tasks with feedback | Navigation, motion planning |

---

# Part 2: Laboratory Workalt text

## 13. Lab 1: Complete LiDAR Integration and Simulation

### 13.1 Objective

In this comprehensive lab, we will:
1. Add a 2D LiDAR sensor to the robot URDF model
2. Configure Gazebo to simulate the LiDAR operation
3. Enable communication between Gazebo and ROS2
4. Test and visualize the laser scan data

### 13.2 Part A: Adding LiDAR to URDF

#### 13.2.1 Download the Mesh File

Download the laser mesh file (`laser_link.stl`) from the lesson attachments.

#### 13.2.2 Add to Meshes Folder

```bash
# Copy the mesh file to the meshes folder
cp laser_link.stl ~/yakizbot_ws/src/yakizbot_description/meshes/
```

#### 13.2.3 Modify URDF File

Edit `yakizbot.urdf.xacro` to add the new laser link:

```xml
<!-- Add laser link -->
<link name="laser_link">
    <visual>
        <origin xyz="0 0 0" rpy="0 0 0"/>
        <geometry>
            <mesh filename="package://yakizbot_description/meshes/laser_link.stl"/>
        </geometry>
    </visual>
    
    <collision>
        <origin xyz="0 0 0" rpy="0 0 0"/>
        <geometry>
            <mesh filename="package://yakizbot_description/meshes/laser_link.stl"/>
        </geometry>
    </collision>
    
    <inertial>
        <!-- Inertia values from lesson -->
        <mass value="0.1"/>
        <inertia ixx="0.0001" ixy="0" ixz="0" iyy="0.0001" iyz="0" izz="0.0001"/>
    </inertial>
</link>

<!-- Connect laser link to base link -->
<joint name="laser_joint" type="fixed">
    <parent link="base_link"/>
    <child link="laser_link"/>
    <origin xyz="0 0 0.12" rpy="0 0 3.14159"/>
</joint>
```

The laser is positioned:
- **12 cm above** base link (z = 0.12)
- **Rotated 180°** (yaw = 3.14159 rad)

#### 13.2.4 Understanding the New Frame

The new `laser_link` frame is crucial because:
- Laser measurements are relative to this frame
- To use measurements for robot navigation, we need to transform them to `base_link`
- The transformation is automatically handled by TF

#### 13.2.5 Verify Visualization

```bash
# Build workspace
cd ~/yakizbot_ws
colcon build

# Launch display
ros2 launch yakizbot_description display.launch.py
```

![Robot in RViz](images6/rviz_laser.png)

### 13.3 Part B: Simulating LiDAR in Gazebo

#### 13.3.1 Gazebo Plugins Overview

Gazebo provides plugins for simulating most common sensors. To add a LiDAR, modify `yakizbot_gazebo.xacro`.

#### 13.3.2 Add LiDAR Sensor Plugin

```xml
<!-- Add LiDAR sensor plugin -->
<gazebo reference="laser_link">
    <sensor name="lidar" type="gpu_ray">
        <!-- Always on -->
        <always_on>true</always_on>
        
        <!-- Visualize in Gazebo -->
        <visualize>true</visualize>
        
        <!-- Topic name -->
        <topic>scan</topic>
        
        <!-- Update rate (frequency) -->
        <update_rate>5</update_rate>
        
        <!-- Frame ID -->
        <frame>laser_link</frame>
        
        <!-- Ray configuration -->
        <ray>
            <scan>
                <horizontal>
                    <samples>360</samples>
                    <resolution>1.0</resolution>
                    <min_angle>0.0</min_angle>
                    <max_angle>6.28</max_angle>
                </horizontal>
            </scan>
            
            <range>
                <min>0.12</min>
                <max>12.0</max>
                <resolution>0.02</resolution>
            </range>
            
            <!-- Add noise for realism -->
            <noise>
                <type>gaussian</type>
                <mean>0.0</mean>
                <stddev>0.01</stddev>
            </noise>
        </ray>
        
        <!-- Plugin implementation -->
        <plugin name="gazebo_ros_lidar" filename="libgazebo_ros_ray_sensor.so">
            <ros>
                <namespace>/</namespace>
                <remapping>~/out:=scan</remapping>
            </ros>
            <output_type>sensor_msgs/LaserScan</output_type>
            <frame_name>laser_link</frame_name>
        </plugin>
    </sensor>
</gazebo>
```

#### 13.3.3 Sensor Parameters Explained

| Parameter | Value | Description | Source |
|-----------|-------|-------------|--------|
| `samples` | 360 | Number of laser beams | RP LiDAR A1 spec (1° resolution) |
| `min_angle` | 0.0 | First beam angle (radians) | Full 360° scan |
| `max_angle` | 6.28 | Last beam angle (2π = 360°) | Full 360° scan |
| `min` | 0.12 | Minimum detectable distance | 12 cm (datasheet) |
| `max` | 12.0 | Maximum range | 12 m (datasheet) |
| `resolution` | 0.02 | Range resolution | 2 cm (datasheet) |
| `stddev` | 0.01 | Noise standard deviation | Simulated real-world noise |

#### 13.3.4 Build and Verify

```bash
# Build workspace
cd ~/yakizbot_ws
colcon build
```

### 13.4 Part C: Enabling ROS2-Gazebo Communication

#### 13.4.1 Modify Launch File

Edit `gazebo.launch.py` to add bridge for laser scan messages:

```python
# Add bridge for laser scan
ros_gz_bridge = Node(
    package='ros_gz_bridge',
    executable='parameter_bridge',
    arguments=[
        # IMU bridge (existing)
        '/imu@sensor_msgs/msg/Imu[gz.msgs.IMU',
        # Laser scan bridge (new)
        '/scan@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan'
    ],
    output='screen'
)
```

#### 13.4.2 Test the Bridge

```bash
# Launch simulation
ros2 launch yakizbot_description gazebo.launch.py
```

![Terminal with Gazebo starting and loading plugins](images6/plugins.png)

#### 13.4.3 Verify Topics

```bash
# List available topics
ros2 topic list
```

Expected output should include:
```
/clock
/imu
/parameter_events
/rosout
/scan
/tf
/tf_static
```

![showing /scan topic in the list](images6/scan_topic.png)

#### 13.4.4 View Raw Laser Data

```bash
# Echo raw data
ros2 topic echo /scan
```

This will show:
- Header information (timestamp, frame_id)
- Angle parameters (min, max, increment)
- Range array (distances for each beam)

![terminal showing laser scan message fields](images6/scan_output.png)

### 13.5 Part D: Testing and Visualization

#### 13.5.1 Add Objects to Gazebo

To test the laser, add some objects in the simulated environment:

1. In Gazebo, click on the **"Insert"** tab
2. Browse through available models
3. Add simple shapes (cubes, spheres) or furniture
4. Position them around the robot

![Gazebo showing robot with multiple objects around it](images6/gazebo_obstacles.png)

#### 13.5.2 Visualize in RViz

Open a new terminal and launch RViz:

```bash
# Launch RViz
rviz2
```

**RViz Configuration:**

1. Set **Fixed Frame** to `base_footprint` or `odom`
2. Add **TF** display to see all frames
3. Add **RobotModel** display to see the robot
4. Add **LaserScan** display:
   - Topic: `/scan`
   - Size: Adjust as needed (e.g., 0.05)
   - Style: Points or Lines
   - Color: Choose a visible color (e.g., red)

![RViz with Displays panel](images6/Rviz_panel.png)

#### 13.5.3 Expected Results

- **Without obstacles**: No laser points visible (or very few)
- **With obstacles**: Laser points should exactly match object positions

![RViz showing red laser points matching the objects in Gazebo](images6/Rviz_detection.png)

#### 13.5.4 Understanding the Visualization
alt text
The laser scan visualization confirms:
- The URDF model is correct (laser positioned correctly)
- The Gazebo plugin is working (generating scan data)
- The ROS2-Gazebo bridge is working (data is published)
- The sensor parameters are correct (range matches obstacles)

#### 13.5.5 Troubleshooting

| Problem | Possible Solution |
|---------|-------------------|
| No laser points in RViz | Check that `/scan` topic exists (`ros2 topic list`) |
| Laser points but wrong position | Verify TF frames and Fixed Frame setting |
| Laser not detecting close objects | Check `min` range parameter (0.12 m) |
| Laser not detecting far objects | Check `max` range parameter (12.0 m) |
| No objects visible in Gazebo | Use "Insert" tab to add models |

---

## 14. Lab 2: Twist Relay Node – Converting Twist Messages

### 14.1 Objective

Create a simple C++ node that converts TwistStamped messages to Twist messages and vice versa. This node is needed because the Twist Mux package currently only supports inputs of type `Twist` (not `TwistStamped`), while our controllers and joystick interface use `TwistStamped`.

### 14.2 Create the Node

Create a new file `twist_relay.cpp` in the `yakizbot_controller/src` folder:

```cpp
#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <geometry_msgs/msg/twist_stamped.hpp>

class TwistRelay : public rclcpp::Node
{
public:
    TwistRelay() : Node("twist_relay")
    {
        // Subscriber for controller Twist messages
        controller_subscriber_ = this->create_subscription<geometry_msgs::msg::Twist>(
            "yakizbot_controller/cmd_vel_unstamped",
            10,
            std::bind(&TwistRelay::controller_twist_callback, this, std::placeholders::_1)
        );
        
        // Publisher for controller TwistStamped messages
        controller_publisher_ = this->create_publisher<geometry_msgs::msg::TwistStamped>(
            "yakizbot_controller/cmd_vel",
            10
        );
        
        // Subscriber for joystick TwistStamped messages
        joy_subscriber_ = this->create_subscription<geometry_msgs::msg::TwistStamped>(
            "input_joy_cmd_vel_stamped",
            10,
            std::bind(&TwistRelay::joy_twist_callback, this, std::placeholders::_1)
        );
        
        // Publisher for joystick Twist messages
        joy_publisher_ = this->create_publisher<geometry_msgs::msg::Twist>(
            "input_joy_cmd_vel",
            10
        );
    }

private:
    // Convert Twist → TwistStamped (for controller)
    void controller_twist_callback(const geometry_msgs::msg::Twist::SharedPtr msg)
    {
        auto twist_stamped = geometry_msgs::msg::TwistStamped();
        twist_stamped.header.stamp = this->get_clock()->now();
        twist_stamped.twist = *msg;
        controller_publisher_->publish(twist_stamped);
    }
    
    // Convert TwistStamped → Twist (for Twist Mux)
    void joy_twist_callback(const geometry_msgs::msg::TwistStamped::SharedPtr msg)
    {
        auto twist = geometry_msgs::msg::Twist();
        twist = msg->twist;
        joy_publisher_->publish(twist);
    }
    
    rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr controller_subscriber_;
    rclcpp::Publisher<geometry_msgs::msg::TwistStamped>::SharedPtr controller_publisher_;
    rclcpp::Subscription<geometry_msgs::msg::TwistStamped>::SharedPtr joy_subscriber_;
    rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr joy_publisher_;
};

int main(int argc, char * argv[])
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<TwistRelay>());
    rclcpp::shutdown();
    return 0;
}
```

### 14.3 Update CMakeLists.txt

```cmake
# Add twist relay node
add_executable(twist_relay src/twist_relay.cpp)
ament_target_dependencies(twist_relay rclcpp geometry_msgs)

install(TARGETS
    twist_relay
    DESTINATION lib/${PROJECT_NAME}
)
```

---

## 15. Lab 3: Configuring and Launching Twist Mux

### 15.1 Modify Joystick Launch File

Update `joystick_teleop.launch.py` to include Twist Mux and the Twist Relay node:

```python
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import os

def generate_launch_description():
    # Get package directories
    yakizbot_controller = get_package_share_directory('yakizbot_controller')
    
    # Include Twist Mux launch file
    twist_mux_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory('twist_mux'),
                'launch',
                'twist_mux_launch.py'
            )
        ),
        launch_arguments={
            'cmd_vel_out': 'yakizbot_controller/cmd_vel_unstamped',
            'config_topics': os.path.join(yakizbot_controller, 'config', 'twist_mux_topics.yaml'),
            'config_locks': os.path.join(yakizbot_controller, 'config', 'twist_mux_locks.yaml'),
            'config_joy': os.path.join(yakizbot_controller, 'config', 'twist_mux_joy.yaml'),
            'use_sim_time': LaunchConfiguration('use_sim_time')
        }.items()
    )
    
    # Twist Relay node
    twist_relay_node = Node(
        package='yakizbot_controller',
        executable='twist_relay',
        name='twist_relay',
        parameters=[{'use_sim_time': LaunchConfiguration('use_sim_time')}]
    )
    
    return LaunchDescription([
        twist_mux_launch,
        twist_relay_node
    ])
```

### 15.2 Create Configuration Files

#### `config/twist_mux_topics.yaml`
```yaml
twist_mux:
  ros__parameters:
    use_stamped: false
    
    topics:
      joystick:
        topic: joy_cmd_vel
        timeout: 0.5
        priority: 99
      keyboard:
        topic: key_cmd_vel
        timeout: 0.5
        priority: 90
```

#### `config/twist_mux_locks.yaml`
```yaml
twist_mux:
  ros__parameters:
    locks:
      safety_stop:
        topic: safety_stop
        timeout: 0.0
        priority: 255
```

#### `config/twist_mux_joy.yaml`
```yaml
joystick_relay:
  ros__parameters:
    turbo:
      linear_forward_min: 0.2
      linear_forward_max: 0.7
      linear_backward_min: 0.2
      linear_backward_max: 0.7
      angular_min: 0.7
      angular_max: 5.0
      steps: 3
```

### 15.3 Update package.xml

```xml
<exec_depend>twist_mux</exec_depend>
```

---

## 16. Lab 4: Testing Twist Mux – Lock, Priority, and Turbo

### 16.1 Launch the Complete System

```bash
# Build workspace
cd ~/yakizbot_ws
colcon build

# Launch simulation with joystick interface
ros2 launch yakizbot_bringup simulated_robot.launch.py
```

### 16.2 Testing the Lock Interface

The lock interface allows us to completely stop the robot regardless of joystick commands.

```bash
# List available topics
ros2 topic list

# Publish true to lock the robot
ros2 topic pub /safety_stop std_msgs/msg/Bool "data: true" --once

# Try moving the robot with joystick (should not move)

# Publish false to unlock the robot
ros2 topic pub /safety_stop std_msgs/msg/Bool "data: false" --once
```
  ![true](images6/pub_saftey_true.png)
  ![false](images6/pub_safty_stop.png)  
    
### 16.3 Testing Priority Interface

Install the keyboard teleop package:

```bash
sudo apt install ros-humble-teleop-twist-keyboard
```

Run keyboard teleop:
```bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -r /cmd_vel:=key_cmd_vel
```

Now test priority:
1. Move robot with joystick (priority 99)
2. While joystick is moving, press keyboard arrow keys (priority 90)
3. Robot should continue following joystick (higher priority)
4. Stop joystick, robot will follow keyboard after timeout

### 16.4 Testing Turbo Interface (Actions)

The turbo interface uses ROS2 actions to increase/decrease robot speed:

```bash
# List available actions
ros2 action list

# Decrease speed
ros2 action send_goal /joy_turbo_decrease twist_mux_msgs/action/JoyTurbo "{}"

# Increase speed
ros2 action send_goal /joy_turbo_increase twist_mux_msgs/action/JoyTurbo "{}"
```
![action_list](images6/action_list.png)  

## 17. Lab 5: Safety Stop Node – Basic Obstacle Detection

### 17.1 Create the Package  

```bash
cd ~/yakizbot_ws/src
ros2 pkg create yakizbot_utils --build-type ament_cmake --dependencies rclcpp std_msgs sensor_msgs
```

### 17.2 Safety Stop Node – Initial Implementation

Create `src/safety_stop.cpp`:

```cpp
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <std_msgs/msg/bool.hpp>
#include <cmath>

enum State { FREE = 0, WARNING = 1, DANGER = 2 };

class SafetyStop : public rclcpp::Node
{
public:
    SafetyStop() : Node("safety_stop_node")
    {
        // Declare parameters
        this->declare_parameter<double>("danger_distance", 0.2);
        this->declare_parameter<std::string>("scan_topic", "scan");
        this->declare_parameter<std::string>("safety_stop_topic", "safety_stop");
        
        // Get parameters
        danger_distance_ = this->get_parameter("danger_distance").as_double();
        std::string scan_topic = this->get_parameter("scan_topic").as_string();
        std::string safety_stop_topic = this->get_parameter("safety_stop_topic").as_string();
        
        // Create subscriber and publisher
        laser_subscriber_ = this->create_subscription<sensor_msgs::msg::LaserScan>(
            scan_topic, 10,
            std::bind(&SafetyStop::laser_callback, this, std::placeholders::_1)
        );
        
        safety_stop_publisher_ = this->create_publisher<std_msgs::msg::Bool>(
            safety_stop_topic, 10
        );
        
        state_ = FREE;
    }

private:
    void laser_callback(const sensor_msgs::msg::LaserScan::SharedPtr msg)
    {
        state_ = FREE;
        
        // Check all laser readings
        for (float range : msg->ranges) {
            if (std::isinf(range)) continue;  // Skip invalid readings
            
            if (range < danger_distance_) {
                state_ = DANGER;
                break;
            }
        }
        
        // Publish safety stop message
        auto safety_stop_msg = std_msgs::msg::Bool();
        safety_stop_msg.data = (state_ == DANGER);
        safety_stop_publisher_->publish(safety_stop_msg);
    }
    
    double danger_distance_;
    State state_;
    
    rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr laser_subscriber_;
    rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr safety_stop_publisher_;
};

int main(int argc, char * argv[])
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<SafetyStop>());
    rclcpp::shutdown();
    return 0;
}
```

### 17.3 Update CMakeLists.txt

```cmake
add_executable(safety_stop src/safety_stop.cpp)
ament_target_dependencies(safety_stop rclcpp std_msgs sensor_msgs)

install(TARGETS
    safety_stop
    DESTINATION lib/${PROJECT_NAME}
)
```

### 17.4 Update package.xml

```xml
<depend>rclcpp</depend>
<depend>std_msgs</depend>
<depend>sensor_msgs</depend>
```

---

## 18. Lab 6: Testing Safety Stop – First Collision Attempt

### 18.1 Launch the Simulation

```bash
# Terminal 1: Launch simulation
ros2 launch yakizbot_bringup simulated_robot.launch.py world_name:=small_house

# Terminal 2: Start safety stop node
ros2 run yakizbot_utils safety_stop

# Terminal 3: Start RViz
rviz2
```

### 18.2 Configure RViz

1. Set Fixed Frame to `odom`
2. Add RobotModel display
3. Add LaserScan display (topic: `/scan`)

### 18.3 Monitor Safety Stop Topic

```bash
# Monitor safety stop messages
ros2 topic echo /safety_stop
```

### 18.4 Test with Obstacle

1. Add a box obstacle very close to the robot in Gazebo
2. Observe safety stop messages change to `true`
3. Robot should stop moving

### 18.5 Full Speed Collision Test

Try moving the robot at full speed toward an obstacle:

- Robot collides despite safety stop!
- This happens because of **inertia** and **braking distance**
- The faster the robot moves, the more space it needs to stop

This demonstrates the need for a more sophisticated approach – **speed and separation monitoring** with multiple zones.

---

## 19. Lab 7: Fibonacci Action Server – C++ Implementation

![fibonacci](images6/fibonacci.png)  
### 19.1 Create Action Interface

Create `action/Fibonacci.action` in `yakizbot_messages`:

```
# Goal
int32 order
---
# Result
int32[] sequence
---
# Feedback
int32[] partial_sequence
```

### 19.2 Update CMakeLists.txt (yakizbot_messages)

```cmake
rosidl_generate_interfaces(${PROJECT_NAME}
  "action/Fibonacci.action"
  DEPENDENCIES action_msgs
)
```

### 19.3 Fibonacci Action Server Node

Create `src/simple_action_server.cpp` in `yakizbot_cpp_examples`:

```cpp
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <yakizbot_msgs/action/fibonacci.hpp>
#include <thread>

namespace yakizbot_cpp_examples
{

class SimpleActionServer : public rclcpp::Node
{
public:
    explicit SimpleActionServer(const rclcpp::NodeOptions & options = rclcpp::NodeOptions())
    : Node("simple_action_server", options)
    {
        using namespace std::placeholders;
        
        action_server_ = rclcpp_action::create_server<yakizbot_msgs::action::Fibonacci>(
            this,
            "fibonacci",
            std::bind(&SimpleActionServer::goal_callback, this, _1, _2),
            std::bind(&SimpleActionServer::cancel_callback, this, _1),
            std::bind(&SimpleActionServer::accepted_callback, this, _1)
        );
        
        RCLCPP_INFO(this->get_logger(), "Action server started");
    }

private:
    // Goal callback - decides whether to accept goal
    rclcpp_action::GoalResponse goal_callback(
        const rclcpp_action::GoalUUID & uuid,
        std::shared_ptr<const yakizbot_msgs::action::Fibonacci::Goal> goal)
    {
        RCLCPP_INFO(this->get_logger(), "Received goal request with order %d", goal->order);
        return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
    }
    
    // Cancel callback - handles cancellation requests
    rclcpp_action::CancelResponse cancel_callback(
        std::shared_ptr<rclcpp_action::ServerGoalHandle<yakizbot_msgs::action::Fibonacci>> goal_handle)
    {
        RCLCPP_INFO(this->get_logger(), "Received request to cancel goal");
        return rclcpp_action::CancelResponse::ACCEPT;
    }
    
    // Accepted callback - executes goal in separate thread
    void accepted_callback(
        std::shared_ptr<rclcpp_action::ServerGoalHandle<yakizbot_msgs::action::Fibonacci>> goal_handle)
    {
        std::thread{std::bind(&SimpleActionServer::execute, this, _1), goal_handle}.detach();
    }
    
    // Execute function (long-running task)
    void execute(
        std::shared_ptr<rclcpp_action::ServerGoalHandle<yakizbot_msgs::action::Fibonacci>> goal_handle)
    {
        RCLCPP_INFO(this->get_logger(), "Executing goal");
        
        rclcpp::Rate loop_rate(1);  // 1 Hz
        auto goal = goal_handle->get_goal();
        auto feedback = std::make_shared<yakizbot_msgs::action::Fibonacci::Feedback>();
        auto & sequence = feedback->partial_sequence;
        
        // Initialize Fibonacci sequence
        sequence.push_back(0);
        sequence.push_back(1);
        
        auto result = std::make_shared<yakizbot_msgs::action::Fibonacci::Result>();
        
        // Calculate Fibonacci sequence
        for (int i = 0; i <= goal->order; i++) {
            // Check for cancellation
            if (goal_handle->is_canceling()) {
                result->sequence = sequence;
                goal_handle->canceled(result);
                RCLCPP_INFO(this->get_logger(), "Goal canceled");
                return;
            }
            
            // Calculate next number
            if (i >= 2) {
                int next = sequence[i-1] + sequence[i-2];
                sequence.push_back(next);
            }
            
            // Publish feedback
            goal_handle->publish_feedback(feedback);
            RCLCPP_INFO(this->get_logger(), "Publishing feedback");
            
            loop_rate.sleep();
        }
        
        // Set result and mark as succeeded
        result->sequence = sequence;
        goal_handle->succeed(result);
        RCLCPP_INFO(this->get_logger(), "Goal succeeded");
    }
    
    rclcpp_action::Server<yakizbot_msgs::action::Fibonacci>::SharedPtr action_server_;
};

}  // namespace yakizbot_cpp_examples

#include <rclcpp_components/register_node_macro.hpp>
RCLCPP_COMPONENTS_REGISTAction1-4.pngER_NODE(yakizbot_cpp_examples::SimpleActionServer)

int main(int argc, char * argv[])
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<yakizbot_cpp_examples::SimpleActionServer>());
    rclcpp::shutdown();
    return 0;
}
```

---

## 20. Lab 8: Testing the Action Server

### 20.1 Build and Run

```bash
# Build workspace
cd ~/yakizbot_ws
colcon build

# Run action server
ros2 run yakizbot_cpp_examples simple_action_server
```

### 20.2 Interact with Action Server

```bash
# List available actions
ros2 action list

# Get action info
ros2 action info /fibonacci -t

# Send goal with feedback
ros2 action send_goal /fibonacci yakizbot_msgs/action/Fibonacci "{order: 10}" --feedback
```

### 20.3 Expected Output

The server will:
1. Accept the goal
2. Generate Fibonacci numbers one by one
3. Send feedback after each number
4. Return complete sequence as result

![output](images6/fibonacci_run.png) ! 
---

## 21. Lab 9: Fibonacci Action Client – C++ Implementation

### 21.1 Action Client Node

Create `src/simple_action_client.cpp` in `yakizbot_cpp_examples`:

```cpp
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <yakizbot_msgs/action/fibonacci.hpp>
#include <chrono>
#include <sstream>

namespace yakizbot_cpp_examples
{

class SimpleActionClient : public rclcpp::Node
{
public:
    explicit SimpleActionClient(const rclcpp::NodeOptions & options = rclcpp::NodeOptions())
    : Node("simple_action_client", options)
    {
        using namespace std::placeholders;
        
        // Create action client
        client_ = rclcpp_action::create_client<yakizbot_msgs::action::Fibonacci>(
            this,
            "fibonacci"
        );
        
        // Create timer to send goal once
        timer_ = this->create_wall_timer(
            std::chrono::seconds(1),
            std::bind(&SimpleActionClient::timer_callback, this)
        );
    }

private:
    void timer_callback()
    {
        timer_->cancel();  // Execute only once
        
        if (!client_->wait_for_action_server(std::chrono::seconds(1))) {
            RCLCPP_ERROR(this->get_logger(), "Action server not available after waiting");
            rclcpp::shutdown();
            return;
        }
        
        // Create goal
        auto goal_msg = yakizbot_msgs::action::Fibonacci::Goal();
        goal_msg.order = 10;
        
        RCLCPP_INFO(this->get_logger(), "Sending goal");
        
        // Configure callbacks
        auto send_goal_options = rclcpp_action::Client<yakizbot_msgs::action::Fibonacci>::SendGoalOptions();
        send_goal_options.goal_response_callback = std::bind(&SimpleActionClient::goal_callback, this, _1);
        send_goal_options.feedback_callback = std::bind(&SimpleActionClient::feedback_callback, this, _1, _2);
        send_goal_options.result_callback = std::bind(&SimpleActionClient::result_callback, this, _1);
        
        client_->async_send_goal(goal_msg, send_goal_options);
    }
    
    void goal_callback(const rclcpp_action::ClientGoalHandle<yakizbot_msgs::action::Fibonacci>::SharedPtr & goal_handle)
    {
        if (!goal_handle) {
            RCLCPP_ERROR(this->get_logger(), "Goal was rejected by server");
        } else {
            RCLCPP_INFO(this->get_logger(), "Goal accepted by server");
        }
    }
    
    void feedback_callback(
        rclcpp_action::ClientGoalHandle<yakizbot_msgs::action::Fibonacci>::SharedPtr,
        const std::shared_ptr<const yakizbot_msgs::action::Fibonacci::Feedback> feedback)
    {
        std::stringstream ss;
        ss << "Next number in sequence received: ";
        for (int num : feedback->partial_sequence) {
            ss << num << " ";
        }
        RCLCPP_INFO(this->get_logger(), ss.str().c_str());
    }
    
    void result_callback(const rclcpp_action::ClientGoalHandle<yakizbot_msgs::action::Fibonacci>::WrappedResult & result)
    {
        switch (result.code) {
            case rclcpp_action::ResultCode::SUCCEEDED:
                break;
            case rclcpp_action::ResultCode::ABORTED:
                RCLCPP_ERROR(this->get_logger(), "Goal was aborted");
                return;
            case rclcpp_action::ResultCode::CANCELED:
                RCLCPP_ERROR(this->get_logger(), "Goal was canceled");
                return;
            default:
                RCLCPP_ERROR(this->get_logger(), "Unknown result code");
                return;
        }
        
        // Print result
        std::stringstream ss;
        ss << "Result received: ";
        for (int num : result.result->sequence) {
            ss << num << " ";
        }
        RCLCPP_INFO(this->get_logger(), ss.str().c_str());
        
        rclcpp::shutdown();
    }
    
    rclcpp_action::Client<yakizbot_msgs::action::Fibonacci>::SharedPtr client_;
    rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace yakizbot_cpp_examples

#include <rclcpp_components/register_node_macro.hpp>
RCLCPP_COMPONENTS_REGISTER_NODE(yakizbot_cpp_examples::SimpleActionClient)

int main(int argc, char * argv[])
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<yakizbot_cpp_examples::SimpleActionClient>());
    rclcpp::shutdown();
    return 0;
}
```

---

## 22. Lab 10: Testing Client-Server Communication

### 22.1 Run Server and Client

```bash
# Terminal 1: Start action server
ros2 run yakizbot_cpp_examples simple_action_server

# Terminal 2: Start action client
ros2 run yakizbot_cpp_examples simple_action_client
```

### 22.2 Expected Output

**Server Terminal:**
```
[INFO] [simple_action_server]: Action server started
[INFO] [simple_action_server]: Received goal request with order 10
[INFO] [simple_action_server]: Executing goal
[INFO] [simple_action_server]: Publishing feedback
[INFO] [simple_action_server]: Publishing feedback
...
[INFO] [simple_action_server]: Goal succeeded
```


**Client Terminal:**
```
[INFO] [simple_action_client]: Sending goal
[INFO] [simple_action_client]: Goal accepted by server
[INFO] [simple_action_client]: Next number in sequence received: 0 1 
[INFO] [simple_action_client]: Next number in sequence received: 0 1 1 
[INFO] [simple_action_client]: Next number in sequence received: 0 1 1 2 
...
[INFO] [simple_action_client]: Result received: 0 1 1 2 3 5 8 13 21 34 55 
```
![actions](images6/server_client1.png)  
### 22.3 Test Server Availability

```bash
# Stop the server, then run client again
ros2 run yakizbot_cpp_examples simple_action_client
# Client will wait for server

# In another terminal, start the server
ros2 run yakizbot_cpp_examples simple_action_server
# Client will automatically connect and send goal
```

---

## 23. Lab 11: Complete Speed and Separation Monitoring

### 23.1 Enhanced Safety Stop Node

Update `safety_stop.cpp` with:
- Warning zone parameter
- Action clients for turbo interface
- State management (FREE, WARNING, DANGER)

```cpp
// Add to includes
#include <rclcpp_action/rclcpp_action.hpp>
#include <twist_mux_msgs/action/joy_turbo.hpp>

// Add parameters in constructor
this->declare_parameter<double>("warning_distance", 0.6);
warning_distance_ = this->get_parameter("warning_distance").as_double();

// Create action clients
decrease_speed_client_ = rclcpp_action::create_client<twist_mux_msgs::action::JoyTurbo>(
    this, "joy_turbo_decrease");
increase_speed_client_ = rclcpp_action::create_client<twist_mux_msgs::action::JoyTurbo>(
    this, "joy_turbo_increase");

// Wait for action servers
while (!decrease_speed_client_->wait_for_action_server(std::chrono::seconds(1)) && rclcpp::ok()) {
    RCLCPP_WARN(this->get_logger(), "Action joy_turbo_decrease not available, waiting...");
}
```

### 23.2 Enhanced Laser Callback

```cpp
void laser_callback(const sensor_msgs::msg::LaserScan::SharedPtr msg)
{
    state_ = FREE;
    
    for (float range : msg->ranges) {
        if (std::isinf(range)) continue;
        
        if (range < warning_distance_) {
            state_ = WARNING;
        }
        
        if (range < danger_distance_) {
            state_ = DANGER;
            break;
        }
    }
    
    // Handle state changes
    if (state_ != previous_state_) {
        auto safety_stop_msg = std_msgs::msg::Bool();
        
        if (state_ == WARNING) {
            safety_stop_msg.data = false;
            auto goal = twist_mux_msgs::action::JoyTurbo::Goal();
            decrease_speed_client_->async_send_goal(goal);
        }
        else if (state_ == DANGER) {
            safety_stop_msg.data = true;
        }
        else {  // FREE
            safety_stop_msg.data = false;
            auto goal = twist_mux_msgs::action::JoyTurbo::Goal();
            increase_speed_client_->async_send_goal(goal);
        }
        
        safety_stop_publisher_->publish(safety_stop_msg);
        previous_state_ = state_;
    }
}
```

---

## 24. Lab 12: Testing Full Safety System

### 24.1 Launch Complete System

```bash
# Terminal 1: Launch simulation
ros2 launch yakizbot_bringup simulated_robot.launch.py

# Terminal 2: Run safety stop node
ros2 run yakizbot_utils safety_stop

# Terminal 3: Monitor safety stop topic
ros2 topic echo /safety_stop
```

### 24.2 Test Speed Reduction

1. Add obstacle in front of robot
2. Move robot toward obstacle at full speed
3. Observe robot slowing down when entering warning zone (60cm)
4. Robot stops completely before danger zone (20cm)

### 24.3 Test Recovery

1. Move robot away from obstacle
2. Observe speed returning to normal after leaving warning zone
3. Robot can move freely again

---

## 25. Lab 13: Visualizing Safety Zones in RViz

### 25.1 Add Visualization Markers

Update `safety_stop.cpp` to publish visualization markers:

```cpp
// Add include
#include <visualization_msgs/msg/marker_array.hpp>

// Add publisher
rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr zones_publisher_;

// Initialize in constructor
zones_publisher_ = this->create_publisher<visualization_msgs::msg::MarkerArray>("zones", 10);

// Initialize markers
visualization_msgs::msg::MarkerArray zones_;

// Create warning zone marker
visualization_msgs::msg::Marker warning_zone;
warning_zone.id = 0;
warning_zone.action = visualization_msgs::msg::Marker::ADD;
warning_zone.type = visualization_msgs::msg::Marker::CYLINDER;
warning_zone.scale.z = 0.001;  // Flatten to circle
warning_zone.scale.x = warning_distance_ * 2;
warning_zone.scale.y = warning_distance_ * 2;
warning_zone.color.r = 1.0;
warning_zone.color.g = 0.984;
warning_zone.color.b = 0.0;
warning_zone.color.a = 0.5;
zones_.markers.push_back(warning_zone);

// Create danger zone marker
visualization_msgs::msg::Marker danger_zone;
danger_zone.id = 1;
danger_zone.action = visualization_msgs::msg::Marker::ADD;
danger_zone.type = visualization_msgs::msg::Marker::CYLINDER;
danger_zone.scale.z = 0.001;
danger_zone.scale.x = danger_distance_ * 2;
danger_zone.scale.y = danger_distance_ * 2;
danger_zone.color.r = 1.0;
danger_zone.color.g = 0.0;
danger_zone.color.b = 0.0;
danger_zone.color.a = 0.5;
zones_.markers.push_back(danger_zone);
```

### 25.2 Update Marker Transparency Based on State

```cpp
// In laser_callback, after state change
if (state_ != previous_state_) {
    // Update marker transparency
    if (state_ == WARNING) {
        zones_.markers[0].color.a = 1.0;  // Solid yellow
        zones_.markers[1].color.a = 0.5;  // Transparent red
    }
    else if (state_ == DANGER) {
        zones_.markers[0].color.a = 1.0;  // Solid yellow
        zones_.markers[1].color.a = 1.0;  // Solid red
    }
    else {  // FREE
        zones_.markers[0].color.a = 0.5;  // Transparent yellow
        zones_.markers[1].color.a = 0.5;  // Transparent red
    }
    
    // Publish markers
    zones_publisher_->publish(zones_);
}
```

### 25.3 Update CMakeLists.txt

```cmake
find_package(visualization_msgs REQUIRED)
ament_target_dependencies(safety_stop rclcpp std_msgs sensor_msgs visualization_msgs)
```

### 25.4 Visualize in RViz

```bash
# Launch simulation and safety stop
ros2 launch yakizbot_bringup simulated_robot.launch.py
ros2 run yakizbot_utils safety_stop

# Launch RViz
rviz2
```

**RViz Configuration:**
1. Set Fixed Frame to `odom`
2. Add RobotModel display
3. Add LaserScan display (topic: `/scan`)
4. Add MarkerArray display (topic: `/zones`)

### 25.5 Test Visualization

1. Move robot toward obstacle
2. Observe:
   - Warning zone turns solid yellow when obstacle enters
   - Danger zone turns solid red when obstacle enters further
   - Zones return to semi-transparent when clear

### 25.6 Final Test – Full Speed Collision Prevention

```bash
# Run complete system
ros2 launch yakizbot_bringup simulated_robot.launch.py
ros2 run yakizbot_utils safety_stop
rviz2
```

1. Add obstacle in Gazebo
2. Move robot at full speed toward obstacle
3. Observe:
   - Robot slows down in warning zone (yellow solid)
   - Robot stops in danger zone (red solid)
   - No collision!

 ![output_rviz](images6/rviz1.png)
 ![output_rviz2](images6/rviz2.png) 
 ![gazebo](images6/safety_stop_small_house.png)
 ![gazebo_term](images6/safety_stop_small_house_run.png) 
## Summary

| Concept | Key Point |
|---------|-----------|
| **Map-Localization relationship** | Localization needs maps; maps need sensors |
| **Map types** | 3D, 2D occupancy grid, topological |
| **Sensor dimensions** | 1D (sonar), 2D (LiDAR), 3D (3D LiDAR) |
| **Sonar** | Sound waves, cheap, error-prone |
| **LiDAR** | Light beams, fast, accurate |
| **3D Sensors** | Add vertical angle information, create point clouds |
| **Speed & Separation Monitoring** | Two-zone safety system (warning + danger) |
| **Twist Mux** | Manages multiple velocity sources with priority/timeout |
| **Lock Interface** | Emergency stop capability |
| **Turbo Interface** | Dynamic speed adjustment using actions |
| **ROS2 Actions** | Goal-Feedback-Result protocol for long tasks |
| **Action Server** | Provides long-running services |
| **Action Client** | Requests and monitors action execution |
| **Visualization Markers** | Visual feedback of safety zones in RViz |
| **Lab 1** | Complete LiDAR integration and simulation |
| **Lab 2-4** | Twist Mux configuration and testing |
| **Lab 5-6** | Basic safety stop implementation |
| **Lab 7-10** | ROS2 Actions (Fibonacci example) |
| **Lab 11-13** | Complete safety system with visualization |

---

## References

- **Main Course**: "Self-Driving and ROS 2: Learn by Doing - Map & Localization" (Udemy, Section 6)
- ROS 2 Documentation
 
```