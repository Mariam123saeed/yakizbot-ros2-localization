# Section 7 – Map Representations (Complete with Lab Images)

> **Course Source**: This content is based on Section 7 of the Udemy course  
> **"Self-Driving and ROS 2: Learn by Doing - Map & Localization"**

## Table of Contents

### Part 1: Theoretical Foundations
1. [Map Representation](#1-map-representation)
2. [Topological Maps](#2-topological-maps)
3. [Occupancy Grid](#3-occupancy-grid)
4. [Octomap and Voxel Grids](#4-octomap-and-voxel-grids)
5. [Introduction to Nav2](#5-introduction-to-nav2)
6. [ROS 2 Lifecycle Nodes](#6-ros-2-lifecycle-nodes)
7. [Quality of Service (QoS)](#7-quality-of-service-qos)
8. [Nav2 lifecycle_manager](#8-nav2-lifecycle_manager)

### Part 2: Laboratory Work
9. [Lab 1: Lifecycle Node – Implementation and CLI](#9-lab-1-lifecycle-node--implementation-and-cli)
10. [Lab 2: Nav2 map_server – Setup and CLI](#10-lab-2-nav2-map_server--setup-and-cli)
11. [Lab 3: Multi QoS Publisher and Subscriber](#11-lab-3-multi-qos-publisher-and-subscriber)
12. [Lab 4: Testing QoS Compatibility](#12-lab-4-testing-qos-compatibility)
13. [Lab 5: Solving the Map Server QoS Issue](#13-lab-5-solving-the-map-server-qos-issue)
14. [Lab 6: Automatic Node Management with lifecycle_manager](#14-lab-6-automatic-node-management-with-lifecycle_manager)

---

# Part 1: Theoretical Foundations

## 1. Map Representation

### 1.1 The Dual Problem: Localization and Mapping

In the previous section, we studied and applied fundamental concepts for localization and mapping of self-driving robots. We saw how the problem of determining the robot's position in a certain environment is **dual** to the problem of determining how the environment looks like.

In other words:

> The localization problem is dual to the mapping problem.

This means that if you know the map, you can localize the robot; if you know the robot's position, you can build the map. The two problems are intrinsically linked.

![Map Representation](sec7/Map_Rebresentation.png)

### 1.2 Accuracy vs Computational Cost Trade-off

We also considered the **trade-off** that exists between accuracy and computational cost:

| Map Accuracy | Localization Precision | Computational Cost | Memory Usage |
|--------------|------------------------|-------------------|--------------|
| Low | Low | Low | Low |
| High | High | High | High |

A more accurate map allows for more accurate localization (the robot can know its position with higher detail), but at the same time, this has a higher computational and memory cost.

Similarly, decisions made on the **type and accuracy of the sensor** will affect the accuracy and the type of the map that we can realize.

### 1.3 Types of Environmental Representations

In this section, we will look at some of the most commonly used environmental representations in robotics. These are the same three categories we used to classify sensors:

| Dimension | Map Type | Sensor Type |
|-----------|----------|-------------|
| 1D | Topological Maps | Sonar, Beacons |
| 2D | Occupancy Grids | 2D LiDAR |
| 3D | Voxel Maps / Octo Maps | 3D LiDAR, Depth Cameras |

Different maps are created by different sensors, and therefore the **characteristics of the map depend on the sensor that created it**.

---

## 2. Topological Maps

### 2.1 What Are Topological Maps?

Topological maps are an attempt to represent **continuous space in discrete areas**. Like all maps, they are an abstraction of reality where:

- Each area is represented as a **discrete node**
- Adjacent areas are connected to each other through **edges** that link these nodes

**Real-world example:** Subway maps of large cities. These maps do not aim to provide an accurate representation of the city or detailed streets. They represent only the different metro stations (nodes) and how they are connected by subway lines (edges).

![Topological Maps](sec7/TopologicalMaps.png)

### 2.2 Key Characteristics

| Feature | Description |
|---------|-------------|
| **Nodes** | Represent discrete locations (rooms, stations, landmarks) |
| **Edges** | Represent connections between nodes |
| **Localization** | Determining which node the robot is in |
| **Navigation** | Finding a path through the graph from start to goal |

### 2.3 Advantages and Limitations

**Advantages:**
- Quick and intuitive framework for localization
- Easy path planning (graph traversal)
- Extremely lightweight (memory efficient)

**Limitations:**
- No information about distances between nodes
- No metric information (actual coordinates)
- Low positional precision

### 2.4 Localization with Topological Maps

The only challenge becomes identifying **which node** (which room) the robot is located in. Two common approaches:

#### Beacons
- Devices capable of emitting electromagnetic waves
- Installed in specific areas to uniquely identify them
- When robot receives a message from a beacon, it knows its ID and thus its location

![Beacons](sec7/Beacons.png)

#### Visual Markers (Aruco, AprilTag)
- Each tag installed in a well-known area
- Each tag corresponds to a unique ID
- When robot detects a tag, it knows exactly where it is

---

## 3. Occupancy Grid

### 3.1 What Are Occupancy Grids?

Bidimensional maps, also called **occupancy grids** in ROS, are perhaps the most intuitive maps to understand and use. They are similar to the maps we interact with every day.

Despite being extremely simple, they represent exactly what most robots need to know:
- Where are the **obstacles**? (occupied space)
- Where are the **free** (navigable) areas?
- Where are the **unknown** (yet to be explored) areas?

![Occupancy Grid](sec7/OccupancyGrid.png)

### 3.2 How They Work

The continuous environment surrounding the robot is **discretized** into fixed-size cells:

- Each cell (pixel) represents a square area in the real world
- Resolution determines cell size (e.g., 5cm × 5cm)
- Each cell contains a value representing occupancy probability

![Occupancy Grid Representation](sec7/OccupancyGridRepresent.png)

### 3.3 Cell Values

| Value | Meaning |
|-------|---------|
| **100** | Definitely occupied (obstacle) |
| **0** | Certainly free (navigable) |
| **-1** | Unknown (no information) |

### 3.4 Resolution and Its Effects

The **resolution** of the map (cell size) directly affects detail and memory usage:

#### 5cm Resolution
- High detail
- Captures small obstacles
- More cells → more memory

#### 10cm Resolution
- Medium detail
- Loses some fine features
- Fewer cells → less memory

#### 25cm Resolution
- Low detail
- Loses obstacles smaller than resolution
- Much fewer cells

#### 50cm Resolution
- Very low detail
- Only large obstacles visible
- Minimal memory usage

#### 1m Resolution
- Extremely coarse
- The term "occupancy grid" becomes visually clear
- Each cell is a 1m × 1m square

### 3.5 Occupancy Grid Message Structure

In ROS2, occupancy grids are represented by the `nav_msgs/msg/OccupancyGrid` message.

For efficiency, these grids are **not stored as 2D matrices** but as **1D vectors**:

1. Take the first row (already a vector)
2. Append the second row to it
3. Continue row by row until all rows are stored

This results in a single 1D vector where elements represent the probability of each cell being occupied.

---

## 4. Octomap and Voxel Grids

### 4.1 From Pixels to Voxels

If occupancy grids work perfectly in the 2D world, why not use them in 3D as well?

| Dimension | Basic Unit | Description |
|-----------|------------|-------------|
| 2D | **Pixel** | Picture element (2D) |
| 3D | **Voxel** | Volumetric pixel (3D cube) |

Just as a 2D map is represented as a set of pixels, a 3D map is represented as a set of **voxels**. Each voxel can be:
- **Occupied** (obstacle)
- **Free** (empty space)
- **Unknown** (unexplored)

### 4.2 Minecraft Analogy

To understand voxels, think about the game **Minecraft**:
- The basic unit is a **block** (3D cube)
- Any structure, no matter how complex, is made from these same blocks
- Each block has a specific material and properties

### 4.3 The Curse of Dimensionality

If this was already a problem in 2D, in 3D it grows **exponentially**:

**2D Example (10m × 10m map, 5cm resolution):**
- Cells needed = (10/0.05) × (10/0.05) = 200 × 200 = **40,000 cells**

**3D Example (10m × 10m × 10m map, 5cm resolution):**
- Voxels needed = 200 × 200 × 200 = **8,000,000 voxels**

That's 8 million voxels for such a small map! This is the **curse of dimensionality** – we clearly cannot follow the naive approach of dividing the environment into equal-sized voxels.

### 4.4 Octo Trees – A Smarter Solution

#### The Intuition

In 1980, an innovative data structure called **Octo Tree** was proposed, initially for 3D graphics engines. In 2013, it was adapted for robotics to represent 3D maps – this was called **OctoMap**.

The intuition: In some areas of the map, we don't need such high detail. For example, large empty areas can be represented by one big cell rather than many small ones.

#### How It Works (2D Example)

Consider an environment with obstacles (black) and free areas (white):

**Step 1:** Divide the map into 4 equal areas (quadrants)
- Create a tree with 4 children (one per quadrant)

**Step 2:** Analyze each quadrant
- If completely free → mark branch as free
- If completely occupied → mark branch as occupied
- If mixed → split further

**Step 3:** Continue splitting mixed quadrants into smaller quadrants
- Add new branches to the tree
- Repeat until each cell is either completely free or occupied

![Octo Tree](sec7/OctoTree.png)

#### The Octo Tree Structure

```
Root
├── Quadrant 1 (mixed)
│   ├── Subquadrant 1.1 (free)
│   ├── Subquadrant 1.2 (free)
│   ├── Subquadrant 1.3 (occupied)
│   └── Subquadrant 1.4 (mixed)
│       ├── ...
├── Quadrant 2 (free)
├── Quadrant 3 (occupied)
└── Quadrant 4 (mixed)
    └── ...
```

#### In 3D: Octo Tree

In 3D, the same algorithm works by dividing space into **8 voxels** at each step:
- Hence the name **Octo** Tree (octo = eight)
- Each node has up to 8 children
- Branching continues until each voxel is homogeneous

#### Advantages

| Approach | Memory Usage | Detail Level |
|----------|--------------|--------------|
| Uniform voxel grid | High everywhere | Uniform |
| Octo Tree | High only where needed | Adaptive |

This provides an **efficient and complete representation** of the environment without wasting memory on large homogeneous areas.

---

## 5. Introduction to Nav2

### 5.1 What is Navigation2?

**Navigation2** (Nav2) is a framework, a set of open-source packages whose goal is to provide **autonomous navigation capabilities** to any robot.

The goal: autonomously navigate the robot from point A to point B while avoiding obstacles.

### 5.2 Components Needed

| Component | Function |
|-----------|----------|
| **Localization** | Know robot's position |
| **Map** | Know the environment |
| **Path Planning** | Plan trajectories to reach goal |
| **Obstacle Avoidance** | Avoid dynamic obstacles |
| **Trajectory Following** | Execute planned paths |
| **Recovery Behaviors** | Handle getting stuck |

### 5.3 The Power of Open Source

This is an immense task if developed by a single individual or company. The real strength of ROS2 is allowing a global community to collaborate and make such ambitious projects available in open-source form.

---

## 6. ROS 2 Lifecycle Nodes

### 6.1 Why Lifecycle Nodes?

Traditional ROS2 nodes have limitations when developing drivers or advanced applications. For example:

1. A motor driver needs to configure hardware (may take time)
2. During configuration, applications waiting for the driver have no idea of its status
3. No way to provide feedback or estimate completion time

**Lifecycle nodes** overcome these limitations by providing a **state machine** interface.

### 6.2 States and Transitions

A lifecycle node has 4 primary states:

![Lifecycle Node](sec7/LifecycleNode.png)

```
                    ┌─────────────┐
                    │ Unconfigured│
                    └──────┬──────┘
                           │ configure
                    ┌──────▼──────┐
                    │  Inactive   │
                    └──────┬──────┘
                           │ activate
                    ┌──────▼──────┐
                    │   Active    │
                    └──────┬──────┘
                           │ deactivate
                    ┌──────▼──────┐
                    │  Finalized  │
                    └─────────────┘
```

### 6.3 State Descriptions

| State | Description | Available Transitions |
|-------|-------------|----------------------|
| **Unconfigured** | Node created, no data instantiated | configure, shutdown |
| **Inactive** | Configured but not executing logic; parameters can be changed; no callbacks processed | activate, cleanup, shutdown |
| **Active** | Main state; logic executed; callbacks processed | deactivate, shutdown |
| **Finalized** | Before destruction; supports debugging | destroy |

### 6.4 Transitions

| Transition | From → To | Purpose |
|------------|-----------|---------|
| **configure** | Unconfigured → Inactive | Setup, parameter configuration |
| **cleanup** | Inactive → Unconfigured | Reset, remove configuration |
| **activate** | Inactive → Active | Start execution |
| **deactivate** | Active → Inactive | Pause execution |
| **shutdown** | Any → Finalized | Terminate node |
| **destroy** | Finalized → (destroyed) | Node destruction |

---

## 7. Quality of Service (QoS)

### 7.1 What is QoS?

**Quality of Service (QoS)** refers to the definition of the required quality of communication between nodes. DDS (Data Distribution Service) – the backbone of ROS2 communication – provides extensive QoS policies.

![QoS](sec7/QoS.png)

### 7.2 DDS and ROS2 Architecture

To understand QoS, we need to understand the ROS2 communication stack:

![DDS Architecture](sec7/DDS.png)

DDS is an industrial-grade communication protocol that provides:
- Node discovery
- Message serialization
- Data transport
- **Quality of Service** policies

### 7.3 Key QoS Policies

For this course, we focus on two important QoS policies:

#### Reliability Policy

| Policy | Description |
|--------|-------------|
| **Best Effort** | The publisher does its best to send messages, but cannot guarantee no losses. Suitable for sensor data where freshness is more important than completeness. |
| **Reliable** | Guarantees that messages are delivered without loss. Suitable for services and critical data. |

#### Durability Policy

| Policy | Description |
|--------|-------------|
| **Volatile** | Only new messages are received; previous messages are not stored. |
| **Transient Local** | The last message is kept and sent to new subscribers when they connect. |

![QoS Policies](sec7/QoS_policy.png)

### 7.4 QoS Compatibility

Problems arise when there is a **discrepancy** between the QoS used by the publisher and the QoS required by the subscriber.

**Rule of thumb:** If the subscriber requires a **higher quality level** than what the publisher offers, an **incompatibility** occurs and communication cannot be established.

#### Compatibility Example

| Publisher QoS | Subscriber QoS | Compatible? |
|--------------|----------------|-------------|
| Best Effort | Best Effort | ✅ Yes |
| Best Effort | Reliable | ❌ No (subscriber wants guarantee) |
| Reliable | Reliable | ✅ Yes |
| Reliable | Best Effort | ✅ Yes |

---

## 8. Nav2 lifecycle_manager

### 8.1 The Problem with Manual Management

Manually triggering lifecycle transitions for each node is:
- **Tedious**: Requires separate commands for each node
- **Not scalable**: With many nodes, this becomes unmanageable
- **Error-prone**: Dependencies between nodes are hard to handle

### 8.2 What is lifecycle_manager?

The **lifecycle_manager** is a tool that takes care of managing the execution of several lifecycle nodes automatically.

### 8.3 How It Works

The lifecycle manager receives as input a **list of nodes** it needs to manage. The order of nodes indicates the startup order.

#### Startup Sequence:

1. **Initial state**: All lifecycle nodes are in `unconfigured` state
2. **Configure phase**: Starting from the first node, the manager triggers `configure` transition for each node (bringing them to `inactive` state)
3. **Activate phase**: Once all nodes are `inactive`, the manager triggers `activate` transition for each node (bringing them to `active` state)

#### Maintenance:

The lifecycle manager also **keeps nodes active** throughout execution. If any node is deactivated for any reason, the manager brings it back to the active state.

### 8.4 Failure Handling

If at any point the manager fails to activate a node, **none** of the nodes are activated, and all nodes (even those already active) are terminated with a `shutdown` transition.

---

# Part 2: Laboratory Work

## 9. Lab 1: Lifecycle Node – Implementation and CLI

### 9.1 Objective

Create a simple ROS2 lifecycle node in C++ that:
- Subscribes to a topic
- Displays received messages **only** when in the active state
- Serves as a template for future lifecycle nodes
- Practice interacting with lifecycle nodes using the ROS2 CLI

### 9.2 Lab Setup

**Lab 1.1: Initial Setup**

![Lab 1.1 Initial Setup](sec7/Lab1_1.png)

**Lab 1.2: Configuration and Activation**

![Lab 1.2 Configuration and Activation](sec7/lab1_2.png)

**Lab 1.3: Active State Receiving Messages**

![Lab 1.3 Active State](sec7/lab1_3.png)

### 9.3 Complete Code – Lifecycle Node

```cpp
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_lifecycle/lifecycle_node.hpp>
#include <std_msgs/msg/string.hpp>
#include <chrono>
#include <memory>
#include <string>
#include <thread>

using namespace std::chrono_literals;
using std::placeholders::_1;

class SimpleLifecycleNode : public rclcpp_lifecycle::LifecycleNode
{
public:
  explicit SimpleLifecycleNode(const std::string & node_name, bool intra_process_comms = false)
  : rclcpp_lifecycle::LifecycleNode(node_name,
      rclcpp::NodeOptions().use_intra_process_comms(intra_process_comms))
  {}

  rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn
  on_configure(const rclcpp_lifecycle::State &)
  {
    sub_ = create_subscription<std_msgs::msg::String>(
        "chatter", 10, std::bind(&SimpleLifecycleNode::msgCallback, this, _1));
    RCLCPP_INFO(get_logger(), "YakizBot lifecycle node on_configure() called.");
    return rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn::SUCCESS;
  }

  rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn
  on_activate(const rclcpp_lifecycle::State & state)
  {
    LifecycleNode::on_activate(state);
    RCLCPP_INFO(get_logger(), "YakizBot lifecycle node on_activate() called.");
    std::this_thread::sleep_for(2s);
    return rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn::SUCCESS;
  }

  rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn
  on_deactivate(const rclcpp_lifecycle::State & state)
  {
    LifecycleNode::on_deactivate(state);
    RCLCPP_INFO(get_logger(), "YakizBot lifecycle node on_deactivate() called.");
    return rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn::SUCCESS;
  }

  rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn
  on_cleanup(const rclcpp_lifecycle::State &)
  {
    sub_.reset();
    RCLCPP_INFO(get_logger(), "YakizBot lifecycle node on_cleanup() called.");
    return rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn::SUCCESS;
  }

  rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn
  on_shutdown(const rclcpp_lifecycle::State &)
  {
    sub_.reset();
    RCLCPP_INFO(get_logger(), "YakizBot lifecycle node on_shutdown() called");
    return rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn::SUCCESS;
  }

  void msgCallback(const std_msgs::msg::String &msg)
  {
    auto state = get_current_state();
    if(state.label() == "active")
    {
      RCLCPP_INFO_STREAM(get_logger(), "YakizBot lifecycle node heard: " << msg.data.c_str());
    }    
  }

private:
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr sub_;
};

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  rclcpp::executors::SingleThreadedExecutor ste;
  std::shared_ptr<SimpleLifecycleNode> simple_lifecycle_node =
    std::make_shared<SimpleLifecycleNode>("simple_lifecycle_node");
  ste.add_node(simple_lifecycle_node->get_node_base_interface());
  ste.spin();
  rclcpp::shutdown();
  return 0;
}
```

### 9.4 Lifecycle CLI Commands

```bash
# Terminal 1: Start the lifecycle node
ros2 run yakizbot_cpp_examples simple_lifecycle_node

# Terminal 2: Interact with the node
ros2 lifecycle nodes
ros2 lifecycle get /simple_lifecycle_node
ros2 lifecycle list /simple_lifecycle_node
ros2 lifecycle set /simple_lifecycle_node configure
ros2 lifecycle set /simple_lifecycle_node activate
ros2 lifecycle set /simple_lifecycle_node deactivate
ros2 lifecycle set /simple_lifecycle_node shutdown
```

### 9.5 Key Points

- The node starts in **unconfigured** state
- Subscription is created in `on_configure`, but messages are **ignored** until `active` state
- `on_activate` includes a 2‑second delay to simulate setup
- Messages are only printed when the state label is `"active"`

---

## 10. Lab 2: Nav2 map_server – Setup and CLI

### 10.1 Objective

Set up the Nav2 map_server to load and host occupancy grid maps, and practice interacting with it as a lifecycle node using the ROS2 CLI.

### 10.2 What is Map Server?

The **Map Server** is a tool from the Navigation2 stack that:
1. **Reads a map** from the file system
2. **Converts** it to a ROS2 occupancy grid message
3. **Hosts the map** for all applications that may need it

![Nav2 map_server](sec7/Nav2map_server.png)

### 10.3 Interfaces Provided

| Interface Type | Name | Purpose |
|----------------|------|---------|
| **Topic** | `/map` | Publishes occupancy grid continuously |
| **Service** | `/map` | Other nodes can request a copy of the map |
| **Service** | `/load_map` | Change the current map being hosted |

### 10.4 Create Map Package and Add Map Files

```bash
# Create a new package for maps
cd ~/yakizbot_ws/src
ros2 pkg create yakizbot_mapping --build-type ament_cmake

# Create maps directory structure
mkdir -p ~/yakizbot_ws/src/yakizbot_mapping/maps/small_house

# Copy map files (map.pgm and map.yaml) to the small_house folder
```

Update `CMakeLists.txt` in `yakizbot_mapping`:
```cmake
install(DIRECTORY maps
  DESTINATION share/${PROJECT_NAME}
)
```

### 10.5 Create Launch File for Map Server

Create `global_localization.launch.py` in `yakizbot_localization/launch`:

```python
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory

def generate_launch_description():
    declare_use_sim_time = DeclareLaunchArgument(
        'use_sim_time',
        default_value='true',
        description='Use simulation time'
    )
    
    declare_map_name = DeclareLaunchArgument(
        'map_name',
        default_value='small_house',
        description='Name of the map to load'
    )
    
    map_name = LaunchConfiguration('map_name')
    use_sim_time = LaunchConfiguration('use_sim_time')
    
    map_path = PathJoinSubstitution([
        get_package_share_directory('yakizbot_mapping'),
        'maps',
        map_name,
        'map.yaml'
    ])
    
    map_server = Node(
        package='nav2_map_server',
        executable='map_server',
        name='map_server',
        output='screen',
        parameters=[{
            'yaml_filename': map_path,
            'use_sim_time': use_sim_time
        }]
    )
    
    return LaunchDescription([
        declare_use_sim_time,
        declare_map_name,
        map_server
    ])
```

### 10.6 Update package.xml

```xml
<exec_depend>nav2_map_server</exec_depend>
```

### 10.7 Build and Run

```bash
# Install Nav2 packages (first time only)
sudo apt install ros-humble-nav2-*

# Build workspace
cd ~/yakizbot_ws
colcon build
```

### 10.8 Map Server CLI Commands

**Lab 2.1: Map Server Build and Initial Launch**

![Lab 2.1 Map Server Build](sec7/lab2_1.png)

**Lab 2.2: Map Server Startup and Loading**

![Lab 2.2 Map Server Startup](sec7/lab2_2.png)

```bash
# Launch map server
ros2 launch yakizbot_localization global_localization.launch.py

# Check lifecycle nodes
ros2 lifecycle nodes

# Get current state
ros2 lifecycle get /map_server

# List available transitions
ros2 lifecycle list /map_server

# Configure the map server
ros2 lifecycle set /map_server configure

# Activate the map server
ros2 lifecycle set /map_server activate
```

**Lab 2.3: Map Server Activation**

![Lab 2.3 Map Server Activation](sec7/lab2_3.png)

```bash
# Verify topics
ros2 topic list | grep map

# Check services
ros2 service list | grep map
```

**Lab 2.4: Map Server Services List**

![Lab 2.4 Map Server Services](sec7/lab2_4.png)

**Lab 2.5: Map Server Shutdown**

![Lab 2.5 Map Server Shutdown](sec7/lab2_5.png)

```bash
# Shutdown the map server
ros2 lifecycle set /map_server 7
```

**Lab 2.6: Echo Map Data**

![Lab 2.6 Echo Map Data](sec7/lab2_6.png)

```bash
# Echo map data
ros2 topic echo /map --once
```

**Lab 2.7: RViz Warning – Map Not Received**

![Lab 2.7 RViz Warning](sec7/lab2_7RvizWarning.png)

```bash
# Visualize in RViz
rviz2
```

In RViz:
- Set Fixed Frame to `map`
- Add Map display, set topic to `/map`
- Note the warning: "No map received" – this indicates a QoS issue

---

## 11. Lab 3: Multi QoS Publisher and Subscriber

### 11.1 Objective

Create configurable publisher and subscriber nodes that can use different QoS policies via parameters, allowing us to test various QoS combinations.

### 11.2 Multi QoS Publisher Code

Create `simple_qos_publisher.cpp` in `yakizbot_cpp_examples/src`:

```cpp
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/string.hpp>
#include <chrono>

using namespace std::chrono_literals;

class SimpleQoSPublisher : public rclcpp::Node
{
public:
    SimpleQoSPublisher() : Node("simple_qos_publisher")
    {
        this->declare_parameter<std::string>("reliability", "system_default");
        this->declare_parameter<std::string>("durability", "system_default");
        
        std::string reliability = this->get_parameter("reliability").as_string();
        std::string durability = this->get_parameter("durability").as_string();
        
        rclcpp::QoS qos_profile(10);
        
        // Configure reliability
        if (reliability == "best_effort") {
            qos_profile.reliability(RMW_QOS_POLICY_RELIABILITY_BEST_EFFORT);
            RCLCPP_INFO(this->get_logger(), "Reliability: BEST_EFFORT");
        }
        else if (reliability == "reliable") {
            qos_profile.reliability(RMW_QOS_POLICY_RELIABILITY_RELIABLE);
            RCLCPP_INFO(this->get_logger(), "Reliability: RELIABLE");
        }
        else if (reliability == "system_default") {
            qos_profile.reliability(RMW_QOS_POLICY_RELIABILITY_SYSTEM_DEFAULT);
            RCLCPP_INFO(this->get_logger(), "Reliability: SYSTEM_DEFAULT");
        }
        else {
            RCLCPP_ERROR(this->get_logger(), "Invalid reliability QoS");
            rclcpp::shutdown();
            return;
        }
        
        // Configure durability
        if (durability == "volatile") {
            qos_profile.durability(RMW_QOS_POLICY_DURABILITY_VOLATILE);
            RCLCPP_INFO(this->get_logger(), "Durability: VOLATILE");
        }
        else if (durability == "transient_local") {
            qos_profile.durability(RMW_QOS_POLICY_DURABILITY_TRANSIENT_LOCAL);
            RCLCPP_INFO(this->get_logger(), "Durability: TRANSIENT_LOCAL");
        }
        else if (durability == "system_default") {
            qos_profile.durability(RMW_QOS_POLICY_DURABILITY_SYSTEM_DEFAULT);
            RCLCPP_INFO(this->get_logger(), "Durability: SYSTEM_DEFAULT");
        }
        else {
            RCLCPP_ERROR(this->get_logger(), "Invalid durability QoS");
            rclcpp::shutdown();
            return;
        }
        
        publisher_ = this->create_publisher<std_msgs::msg::String>("chatter", qos_profile);
        timer_ = this->create_wall_timer(1s, std::bind(&SimpleQoSPublisher::timer_callback, this));
        
        RCLCPP_INFO(this->get_logger(), "Simple QoS Publisher started");
    }

private:
    void timer_callback()
    {
        auto message = std_msgs::msg::String();
        message.data = "Hello from QoS Publisher!";
        publisher_->publish(message);
        RCLCPP_INFO(this->get_logger(), "Publishing: '%s'", message.data.c_str());
    }
    
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr publisher_;
    rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char * argv[])
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<SimpleQoSPublisher>());
    rclcpp::shutdown();
    return 0;
}
```

### 11.3 Multi QoS Subscriber Code

Create `simple_qos_subscriber.cpp` in `yakizbot_cpp_examples/src`:

```cpp
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/string.hpp>

class SimpleQoSSubscriber : public rclcpp::Node
{
public:
    SimpleQoSSubscriber() : Node("simple_qos_subscriber")
    {
        this->declare_parameter<std::string>("reliability", "system_default");
        this->declare_parameter<std::string>("durability", "system_default");
        
        std::string reliability = this->get_parameter("reliability").as_string();
        std::string durability = this->get_parameter("durability").as_string();
        
        rclcpp::QoS qos_profile(10);
        
        // Configure reliability
        if (reliability == "best_effort") {
            qos_profile.reliability(RMW_QOS_POLICY_RELIABILITY_BEST_EFFORT);
            RCLCPP_INFO(this->get_logger(), "Reliability: BEST_EFFORT");
        }
        else if (reliability == "reliable") {
            qos_profile.reliability(RMW_QOS_POLICY_RELIABILITY_RELIABLE);
            RCLCPP_INFO(this->get_logger(), "Reliability: RELIABLE");
        }
        else if (reliability == "system_default") {
            qos_profile.reliability(RMW_QOS_POLICY_RELIABILITY_SYSTEM_DEFAULT);
            RCLCPP_INFO(this->get_logger(), "Reliability: SYSTEM_DEFAULT");
        }
        else {
            RCLCPP_ERROR(this->get_logger(), "Invalid reliability QoS");
            rclcpp::shutdown();
            return;
        }
        
        // Configure durability
        if (durability == "volatile") {
            qos_profile.durability(RMW_QOS_POLICY_DURABILITY_VOLATILE);
            RCLCPP_INFO(this->get_logger(), "Durability: VOLATILE");
        }
        else if (durability == "transient_local") {
            qos_profile.durability(RMW_QOS_POLICY_DURABILITY_TRANSIENT_LOCAL);
            RCLCPP_INFO(this->get_logger(), "Durability: TRANSIENT_LOCAL");
        }
        else if (durability == "system_default") {
            qos_profile.durability(RMW_QOS_POLICY_DURABILITY_SYSTEM_DEFAULT);
            RCLCPP_INFO(this->get_logger(), "Durability: SYSTEM_DEFAULT");
        }
        else {
            RCLCPP_ERROR(this->get_logger(), "Invalid durability QoS");
            rclcpp::shutdown();
            return;
        }
        
        subscriber_ = this->create_subscription<std_msgs::msg::String>(
            "chatter", qos_profile,
            std::bind(&SimpleQoSSubscriber::callback, this, std::placeholders::_1)
        );
        
        RCLCPP_INFO(this->get_logger(), "Simple QoS Subscriber started");
    }

private:
    void callback(const std_msgs::msg::String::SharedPtr msg)
    {
        RCLCPP_INFO(this->get_logger(), "Received: '%s'", msg->data.c_str());
    }
    
    rclcpp::Subscription<std_msgs::msg::String>::SharedPtr subscriber_;
};

int main(int argc, char * argv[])
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<SimpleQoSSubscriber>());
    rclcpp::shutdown();
    return 0;
}
```

### 11.4 Update CMakeLists.txt

```cmake
add_executable(simple_qos_publisher src/simple_qos_publisher.cpp)
ament_target_dependencies(simple_qos_publisher rclcpp std_msgs)

add_executable(simple_qos_subscriber src/simple_qos_subscriber.cpp)
ament_target_dependencies(simple_qos_subscriber rclcpp std_msgs)

install(TARGETS
  simple_qos_publisher
  simple_qos_subscriber
  simple_lifecycle_node
  DESTINATION lib/${PROJECT_NAME}
)
```

### 11.5 Build

```bash
cd ~/yakizbot_ws
colcon build
```

---

## 12. Lab 4: Testing QoS Compatibility

### 12.1 Default Configuration (Compatible)

**Lab 3.1: Publisher Default Settings**

![Lab 3.1 Publisher Default](sec7/lab3_1.png)

**Terminal 1 – Publisher (default):**
```bash
ros2 run yakizbot_cpp_examples simple_qos_publisher
```

**Terminal 2 – Subscriber (default):**
```bash
ros2 run yakizbot_cpp_examples simple_qos_subscriber
```

**Terminal 3 – Check topic info:**
```bash
ros2 topic info /chatter --verbose
```

**Expected Result:** Communication works smoothly. Both publisher and subscriber use default QoS.

**Lab 3.2: Publisher and Subscriber Running**

![Lab 3.2 Publisher and Subscriber](sec7/lab3_2.png)

### 12.2 Publisher with Best Effort – Incompatibility

**Terminal 1 – Publisher with best effort:**
```bash
ros2 run yakizbot_cpp_examples simple_qos_publisher --ros-args -p reliability:=best_effort
```

**Terminal 2 – Subscriber with reliable (default):**
```bash
ros2 run yakizbot_cpp_examples simple_qos_subscriber
```

**Lab 3.3: QoS Incompatibility Detected**

![Lab 3.3 QoS Incompatibility](sec7/lab3_3.png)

**Result:** Communication is blocked! The subscriber receives no messages despite the publisher still publishing.

Check topic info:
```bash
ros2 topic info /chatter --verbose
```

**Lab 3.4: Incompatibility Warning**

![Lab 3.4 Incompatibility Warning](sec7/lab3_4.png)

**Lab 3.5: Publisher Still Publishing**

![Lab 3.5 Publisher Publishing](sec7/lab3_5.png)

The publisher uses BEST_EFFORT, subscriber uses RELIABLE → incompatibility!

**Lab 3.6: Topic Info Showing Incompatibility**

![Lab 3.6 Topic Info Incompatibility](sec7/lab3_6.png)

### 12.3 Both with Best Effort – Compatible

**Terminal 2 – Subscriber with best effort:**
```bash
ros2 run yakizbot_cpp_examples simple_qos_subscriber --ros-args -p reliability:=best_effort
```

**Lab 3.7: Both Using Best Effort – Compatible**

![Lab 3.7 Both Best Effort](sec7/lab3_7.png)

**Result:** Communication is restored!

### 12.4 Key Lesson

> **If the subscriber requires a higher quality level than what the publisher offers, an incompatibility occurs and communication is blocked.**

---

## 13. Lab 5: Solving the Map Server QoS Issue

### 13.1 The Problem

When we tried to visualize the map from the map server in RViz, nothing appeared. Using `ros2 topic info /map --verbose`, we discovered:

| Node | Reliability | Durability |
|------|-------------|------------|
| **Publisher (map_server)** | RELIABLE | TRANSIENT_LOCAL |
| **Subscriber (RViz)** | RELIABLE | VOLATILE |

According to compatibility tables, with VOLATILE durability, the subscriber only receives **new** messages, not the previously published map.

### 13.2 The Solution

In RViz, we need to change the durability policy for the map topic:

1. Open RViz
2. Find the Map display in the Displays panel
3. Open the "Topic" section
4. Change **Durability Policy** from `Volatile` to `Transient Local`

### 13.3 Result

After changing the durability policy, RViz immediately receives the map and displays it correctly.

**Lab 4.1: Map Displayed Correctly in RViz**

![Lab 4.1 Map Displayed](sec7/lab4_1.png)

---

## 14. Lab 6: Automatic Node Management with lifecycle_manager

### 14.1 Update Global Localization Launch File

Modify `global_localization.launch.py` to include the lifecycle manager:

```python
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory

def generate_launch_description():
    declare_use_sim_time = DeclareLaunchArgument(
        'use_sim_time',
        default_value='true',
        description='Use simulation time'
    )
    
    declare_map_name = DeclareLaunchArgument(
        'map_name',
        default_value='small_house',
        description='Name of the map to load'
    )
    
    map_name = LaunchConfiguration('map_name')
    use_sim_time = LaunchConfiguration('use_sim_time')
    
    map_path = PathJoinSubstitution([
        get_package_share_directory('yakizbot_mapping'),
        'maps',
        map_name,
        'map.yaml'
    ])
    
    map_server = Node(
        package='nav2_map_server',
        executable='map_server',
        name='map_server',
        output='screen',
        parameters=[{
            'yaml_filename': map_path,
            'use_sim_time': use_sim_time
        }]
    )
    
    # List of lifecycle nodes to manage
    lifecycle_nodes = ['map_server']
    
    lifecycle_manager = Node(
        package='nav2_lifecycle_manager',
        executable='lifecycle_manager',
        name='lifecycle_manager_localization',
        output='screen',
        parameters=[{
            'node_names': lifecycle_nodes,
            'use_sim_time': use_sim_time,
            'autostart': True
        }]
    )
    
    return LaunchDescription([
        declare_use_sim_time,
        declare_map_name,
        map_server,
        lifecycle_manager
    ])
```

### 14.2 Update package.xml

```xml
<exec_depend>nav2_lifecycle_manager</exec_depend>
```

### 14.3 Run the System

```bash
# Build workspace
cd ~/yakizbot_ws
colcon build

# Launch with lifecycle manager
ros2 launch yakizbot_localization global_localization.launch.py
```

**Expected Output:**
- The lifecycle manager starts automatically
- It configures and activates the map server without manual intervention
- RViz can display the map immediately (with correct QoS settings)

### 14.4 Verify Automatic Management

Check the map server state:
```bash
ros2 lifecycle get /map_server
```

Expected output:
```
active [3]
```

### 14.5 Test Resilience

Try deactivating the map server manually:
```bash
ros2 lifecycle set /map_server deactivate
```

Watch the lifecycle manager terminal – it will detect the change and automatically reactivate the map server.

Check the state again:
```bash
ros2 lifecycle get /map_server
```

It should still be `active`!

### 14.6 Benefits Demonstrated

| Without Lifecycle Manager | With Lifecycle Manager |
|---------------------------|----------------------|
| Manual configuration needed | Automatic configuration |
| Manual activation needed | Automatic activation |
| No recovery if node fails | Automatic recovery |
| Not scalable | Easily scalable |

---

## Summary

| Concept | Key Point |
|---------|-----------|
| **Map Representation** | Different maps for different needs (1D, 2D, 3D) |
| **Topological Maps** | Graph-based, nodes and edges, lightweight |
| **Occupancy Grids** | Cell-based, each cell: 0 (free), 100 (occupied), -1 (unknown) |
| **Resolution** | Higher resolution = more detail + more memory |
| **Curse of Dimensionality** | 3D grids require exponentially more memory |
| **Octo Trees** | Adaptive resolution, efficient memory usage |
| **Nav2** | Open-source framework for autonomous navigation |
| **Lifecycle Nodes** | State machine interface (unconfigured, inactive, active, finalized) |
| **Map Server** | Hosts occupancy grid maps for other nodes |
| **QoS** | Defines communication quality (reliability, durability) |
| **QoS Compatibility** | Subscriber cannot require higher quality than publisher offers |
| **Map Server QoS** | Uses TRANSIENT_LOCAL durability (keeps last message) |
| **Lifecycle Manager** | Automatically manages lifecycle nodes |

---

## References

- **Main Course**: "Self-Driving and ROS 2: Learn by Doing - Map & Localization" (Udemy, Section 7)
- Navigation2 Documentation: https://navigation.ros.org/
- OctoMap Website: https://octomap.github.io/
- ROS 2 Lifecycle Nodes Documentation
- ROS 2 QoS Documentation