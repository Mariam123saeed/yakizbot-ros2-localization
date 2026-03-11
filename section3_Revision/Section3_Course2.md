# Robotics and ROS2 – Complete Reference

## Course Sources

This document combines content from two Udemy courses:

1. **Main Course:** "Self-Driving and ROS 2: Learn by Doing - Map & Localization" (Sections 3)
2. **Additional Source:** "Self-Driving and ROS 2: Learn by Doing - Odometry & Control"  
   [Link to Course](https://www.udemy.com/course/self-driving-and-ros-2-learn-by-doing-odometry-control/)

---

## Table of Contents

### Part 1: Robotics Foundations
- [Section 1: Robotics System-Level Perspective](#section-1-robotics-system-level-perspective)
- [Section 2: Core Capabilities of a Robot](#section-2-core-capabilities-of-a-robot)
- [Section 3: Why a Framework is Necessary](#section-3-why-a-framework-is-necessary)

### Part 2: ROS2 Architecture
- [Section 4: ROS Philosophy](#section-4-ros-philosophy)
- [Section 5: From ROS1 to ROS2 – Design Evolution](#section-5-from-ros1-to-ros2--design-evolution)
- [Section 6: ROS2 Architecture (Layered Model)](#section-6-ros2-architecture-layered-model)
- [Section 7: ROS2 Nodes](#section-7-ros2-nodes)
- [Section 8: Communication Mechanisms in ROS2](#section-8-communication-mechanisms-in-ros2)
- [Section 9: Hardware Abstraction in ROS2](#section-9-hardware-abstraction-in-ros2)

### Part 3: ROS2 Development
- [Section 10: Packages and Workspaces](#section-10-packages-and-workspaces)
- [Section 11: Build System – colcon](#section-11-build-system--colcon)
- [Section 12: Language-Agnostic Communication](#section-12-language-agnostic-communication)
- [Section 13: ROS 2 Workspace Fundamentals](#section-13-ros-2-workspace-fundamentals)
- [Section 14: Creating Your First ROS 2 Package](#section-14-creating-your-first-ros-2-package)
- [Section 15: Common Mistakes and Debugging](#section-15-common-mistakes-and-debugging)
- [Section 16: ROS 2 Development Workflow](#section-16-ros-2-development-workflow)

### Part 4: ROS2 Tools and Concepts
- [Section 17: Parameters in ROS 2](#section-17-parameters-in-ros-2)
- [Section 18: RViz in ROS2 – Visualization Tool](#section-18-rviz-in-ros2--visualization-tool)
- [Section 19: Launch Files in ROS 2](#section-19-launch-files-in-ros-2)

### Part 5: Robot Motion Foundations
- [Section 20: Probability Theory for Localization](#section-20-probability-theory-for-localization)
- [Section 21: Differential Kinematics](#section-21-differential-kinematics)
- [Section 22: Odometry Motion Model](#section-22-odometry-motion-model)

### Part 6: Reference
- [Section 23: High-Level Concept Comparison](#section-23-high-level-concept-comparison)
- [Section 24: Final Summary](#section-24-final-summary)
- [References](#references)

---

## Part 1: Robotics Foundations

### Section 1: Robotics System-Level Perspective

Robotics is not a single discipline but a **system integration problem**. A robot is a system composed of multiple subsystems that must work together in real time.

A complete robotic system can be conceptually divided into:

- **Mechanical System** - The physical structure, joints, and actuators
- **Electrical System** - Power distribution, wiring, and motor controllers
- **Sensing System** - Cameras, LiDAR, IMU, encoders
- **Computation and Software System** - The "brain" that processes data and makes decisions

The software system acts as the **brain**, coordinating all other subsystems.

---

### Section 2: Core Capabilities of a Robot

#### 2.1 Physical Activity

Physical activity refers to the robot's ability to affect the physical world.

This includes:

- **Locomotion** (wheels, legs, tracks)
- **Manipulation** (robot arms, grippers)
- **Interaction forces** (pushing, lifting, grasping)

This capability depends on:

- Actuators (motors, servos)
- Mechanical structure
- Low-level control algorithms

Software does not directly move motors. Instead, it sends **commands** that are translated into electrical signals by controllers.

#### 2.2 Decision Making

Decision making is the robot's ability to choose actions based on sensor data.

Examples:

- Avoiding obstacles
- Following a target
- Navigating to a goal position

Decision making relies on:

- Sensor data (lidar, camera, IMU)
- Algorithms
- State estimation

In modern robotics, decision making is primarily implemented in **software**, which makes software architecture critical.

---

### Section 3: Why a Framework is Necessary

Without a framework, robotic software development faces several problems:

- **Tight coupling** between components
- **Hardware-dependent code** that's not reusable
- **Poor reusability** across projects
- **Difficult debugging and maintenance**

A framework provides:

- Standard communication interfaces
- Separation of concerns
- Modular design

ROS was created to solve exactly these problems.

---

## Part 2: ROS2 Architecture

### Section 4: ROS Philosophy

ROS is designed around the idea that:

> A robotic system should be built from independent, reusable software components.

Each component performs a **single well-defined task** and communicates with others using standardized mechanisms.

This philosophy leads to:

- **Scalability** - Add new capabilities without breaking existing ones
- **Maintainability** - Fix or upgrade one component independently
- **Team collaboration** - Different teams work on different components

---

### Section 5: From ROS1 to ROS2 – Design Evolution

ROS1 was mainly designed for:

- Research environments
- Single-robot systems
- Reliable wired networks

ROS2 was redesigned to support:

- Industrial deployment
- Multi-robot systems
- Real-time requirements
- Unreliable networks
- Security

---

### Section 6: ROS2 Architecture (Layered Model)

ROS2 follows a **layered architecture**, where each layer has a clear responsibility.

#### ROS2 Stack Layers

- At the **bottom**: DDS (Data Distribution Service)
- Above DDS: **RMW** (ROS Middleware Interface)
- Above RMW: **RCL** (ROS Client Library)
- At the **top**: **User Nodes** (C++ / Python)

Each layer abstracts the complexity of the layer below it.

![ROS2 Architecture](sec3/ROS2_Architecture.png)
![ROS2 Architecture Detailed](sec3/ROS2_Architecture2.png)

#### 6.1 DDS (Data Distribution Service)

DDS is responsible for:

- Discovering communication endpoints
- Transporting data
- Ensuring Quality of Service (QoS)

ROS2 does not reinvent communication. Instead, it builds on DDS, which is already used in mission-critical systems (aerospace, defense, automotive).

**Key concept:** ROS2 nodes never communicate directly. DDS handles discovery and data exchange transparently.

#### 6.2 RMW (ROS Middleware Interface)

RMW acts as an **abstraction layer** between ROS2 and DDS.

Its purpose:

- Allow multiple DDS implementations
- Keep ROS2 independent from vendor-specific details

#### 6.3 RCL (ROS Client Library)

RCL contains the core ROS2 concepts:

- Nodes
- Topics
- Services
- Actions
- Parameters

It defines how these concepts behave regardless of the programming language.

#### 6.4 Client Libraries

Client libraries expose RCL functionality to developers:

- **rclcpp** for C++
- **rclpy** for Python

This allows developers to choose the most suitable language without changing system behavior.

---

### Section 7: ROS2 Nodes

A **Node** is the basic executable unit in ROS2.

**Conceptually:**

- One node = one responsibility
- Nodes run as separate processes

> One executable can contain **one or more nodes**.

#### The ROS 2 Graph

The **ROS 2 graph** is a runtime network that includes:

- Nodes
- Topics
- Services
- Actions
- Parameters

It represents how data flows between different parts of the robot.

#### Running Nodes

```bash
ros2 run <package_name> <executable_name>
```

Example:

```bash
ros2 run turtlesim turtlesim_node
```

#### Listing Active Nodes

```bash
ros2 node list
```

#### Node Introspection

```bash
ros2 node info <node_name>
```

This command shows:

- Publishers
- Subscribers
- Services
- Action servers / clients

#### Node Remapping

Remapping allows changing default names at runtime.

```bash
ros2 run turtlesim turtlesim_node --ros-args --remap __node:=my_turtle
```

Use cases:

- Running multiple instances
- Avoiding name conflicts

#### Visualization with rqt_graph

```bash
rqt_graph
```

This tool provides a real-time visualization of the ROS 2 graph.

---

### Section 8: Communication Mechanisms in ROS2

#### 8.1 Topics

Topics implement **asynchronous** communication using a **publisher–subscriber model**.

**Characteristics:**

- One-to-one, one-to-many, or many-to-many
- Decoupled publishers and subscribers
- Continuous data flow

![Topic - Single Publisher and Single Subscriber](sec3/Topic-SinglePublisherandSingleSubscriber.gif)
![Topic - Multiple Publishers and Multiple Subscribers](sec3/Topic-MultiplePublisherandMultiplereSubscriber.gif)

**Topic CLI Tools:**

```bash
ros2 topic list
ros2 topic list -t  # with types
ros2 topic echo /topic_name
ros2 topic info /topic_name
ros2 topic hz /topic_name
```

**Message Types:**

Topics use **message types** defined in `.msg` files.

```bash
ros2 interface show geometry_msgs/msg/Twist
```

**Publishing from CLI:**

```bash
ros2 topic pub --once /turtle1/cmd_vel geometry_msgs/msg/Twist "{linear: {x: 2.0, y: 0.0, z: 0.0}, angular: {x: 0.0, y: 0.0, z: 1.8}}"
```

Continuous publishing:

```bash
ros2 topic pub --rate 1 /turtle1/cmd_vel geometry_msgs/msg/Twist "{linear: {x: 2.0, y: 0.0, z: 0.0}, angular: {x: 0.0, y: 0.0, z: 1.8}}"
```

#### 8.2 Services

Services implement **synchronous** request–response communication.

**Comparison:**

- Topics → continuous data stream
- Services → on-demand request

![Service - Single Service Client](sec3/Service-SingleServiceClient.gif)
![Service - Multiple Service Clients](sec3/Service-MultipleServiceClient.gif)

**Service CLI Tools:**

```bash
ros2 service list
ros2 service list -t  # with types
ros2 service find std_srvs/srv/Empty
ros2 service type /clear
ros2 interface show turtlesim/srv/Spawn
```

**Calling Services:**

```bash
ros2 service call /clear std_srvs/srv/Empty
ros2 service call /spawn turtlesim/srv/Spawn "{x: 2, y: 2, theta: 0.2, name: ''}"
```

#### 8.3 Actions

Actions are designed for **long-running tasks** and consist of:

- **Goal** - What we want to achieve
- **Feedback** - Progress updates during execution
- **Result** - Final outcome

Actions are:

- Preemptable (can be canceled)
- Built on topics and services internally

**Action CLI Tools:**

```bash
ros2 action list
ros2 action list -t  # with types
ros2 action info /turtle1/rotate_absolute
ros2 interface show turtlesim/action/RotateAbsolute
```

**Sending Action Goals:**

```bash
ros2 action send_goal /turtle1/rotate_absolute turtlesim/action/RotateAbsolute "{theta: 1.57}"
ros2 action send_goal /turtle1/rotate_absolute turtlesim/action/RotateAbsolute "{theta: -1.57}" --feedback
```

---

### Section 9: Hardware Abstraction in ROS2

ROS2 separates **what the robot should do** from **how hardware executes it**.

**Layers of Abstraction:**

- **Application Layer**: navigation, perception, decision making
- **Driver Layer**: hardware-specific code for sensors and actuators
- **Hardware Layer**: physical sensors and motors

Applications never access hardware directly. They communicate with drivers through standard ROS2 interfaces.

---

## Part 3: ROS2 Development

### Section 10: Packages and Workspaces

#### Packages

A **package** is the smallest deployable unit in ROS2.

**Design principles:**

- One functionality per package
- Clear dependencies declared
- Reusable code

**Package structure:**

```
my_package/
├── CMakeLists.txt or setup.py
├── package.xml
├── include/
├── src/
├── launch/
├── config/
└── ...
```

#### Workspaces

A **workspace** groups multiple packages for development.

**Workspace structure:**

```
ros2_ws/
├── src/          # Source code (packages)
├── build/        # Intermediate build files
├── install/      # Compiled binaries and setup scripts
└── log/          # Build and runtime logs
```

---

### Section 11: Build System – colcon

**colcon** is the official build tool for ROS 2.

**Responsibilities:**

- Detect packages inside `src/`
- Resolve dependencies
- Build C++ and Python packages in correct order
- Generate install environment scripts

Even an empty workspace should be built once to initialize its structure.

```bash
cd ~/ros2_ws
colcon build
```

---

### Section 12: Language-Agnostic Communication

One of the strongest features of ROS2 is that communication is **language-independent**.

**How it works:**

- Python node publishes data
- C++ node subscribes to same topic
- DDS handles serialization/deserialization automatically
- Nodes don't need to know each other's language

---

### Section 13: ROS 2 Workspace Fundamentals

A **ROS 2 workspace** is a directory structure used to organize packages, build them, and manage dependencies.

#### Workspace Structure

```
ros2_ws/                  # Workspace root
├── src/                  # Source code (packages)
├── build/                # Intermediate build files
├── install/              # Compiled binaries and environment scripts
└── log/                  # Build and runtime logs
```

#### Creating a ROS 2 Workspace

```bash
# Create the workspace directory structure
mkdir -p ~/ros2_ws/src
cd ~/ros2_ws

# Source ROS 2 global environment (Jazzy example)
echo "source /opt/ros/jazzy/setup.bash" >> ~/.bashrc
source ~/.bashrc

# Build the (initially empty) workspace
colcon build

# Source the workspace local environment
echo "source ~/ros2_ws/install/setup.bash" >> ~/.bashrc
source ~/ros2_ws/install/setup.bash

# Verify the workspace (should show no packages)
colcon list
```

#### Explanation of Each Step

| Command | Purpose |
|---------|---------|
| `mkdir -p ~/ros2_ws/src` | Creates the workspace directory and the `src` folder |
| `source /opt/ros/jazzy/setup.bash` | Loads the ROS 2 underlay environment |
| `colcon build` | Initializes workspace structure (creates build/, install/, log/) |
| `source ~/ros2_ws/install/setup.bash` | Activates the workspace overlay |
| `colcon list` | Lists all detected packages (empty initially) |

---

### Section 14: Creating Your First ROS 2 Package

Creating a package is the first real step toward developing ROS 2 applications.

#### Package Creation Concepts

Each package:

- Has a single, well-defined responsibility
- Can contain nodes, libraries, configuration files, and launch files
- Declares its dependencies explicitly

ROS 2 supports multiple build types:

- `ament_cmake` for C++ packages
- `ament_python` for Python packages

#### Creating a C++ Package (Example)

```bash
cd ~/ros2_ws/src
ros2 pkg create my_first_cpp_pkg --build-type ament_cmake --dependencies rclcpp std_msgs
```

#### Package Structure After Creation

```
my_first_cpp_pkg/
├── CMakeLists.txt      # Build configuration
├── package.xml         # Package manifest with dependencies
├── include/            # Header files
│   └── my_first_cpp_pkg/
├── src/                # Source files
└── ...
```

#### Building the Workspace After Adding a Package

```bash
cd ~/ros2_ws
colcon build
source install/setup.bash
```

---

### Section 15: Common Mistakes and Debugging

#### 15.1 Forgetting to Source the Environment

**Problem:** ROS 2 commands or packages are not found

**Cause:** `setup.bash` was not sourced

**Solution:** Always source both:

```bash
source /opt/ros/<distro>/setup.bash
source <workspace>/install/setup.bash
```

#### 15.2 Building Without Dependencies Installed

**Problem:** colcon build fails

**Cause:** Missing system or ROS dependencies

**Solution:** Use `rosdep` to install dependencies

```bash
rosdep install -i --from-path src --rosdistro jazzy -y
```

#### 15.3 Node Not Communicating

**Problem:** Publisher and Subscriber do not exchange data

**Common causes:**

- Topic name mismatch
- Message type mismatch
- Different QoS settings

#### 15.4 Forgetting to Rebuild After Changes

**Problem:** Code changes have no effect

**Cause:** Workspace was not rebuilt

**Solution:** Run `colcon build` after modifying C++ code or package configuration

#### 15.5 Using Absolute Paths in Code

**Problem:** Code works only on one machine

**Solution:** Use ROS 2 package paths and parameters instead of hardcoded paths

---

### Section 16: ROS 2 Development Workflow

**Typical ROS 2 Workflow:**

1. Create or modify a package inside `src/`
2. Declare dependencies in package configuration files
3. Build the workspace using `colcon`
4. Source the workspace environment
5. Run nodes using `ros2 run` or launch files
6. Debug using logs, topics, and command-line tools
7. Loop back to step 1

This iterative workflow is central to productive ROS 2 development.

---

## Part 4: ROS2 Tools and Concepts

### Section 17: Parameters in ROS 2

#### Key Concepts

- **What are Parameters in ROS 2:**
  Parameters are configuration variables that allow you to customize the behavior of a node **without changing the source code**. They can be set when launching the node or modified during runtime.

- **Why Parameters are Important:**
  Parameters make nodes flexible and reusable — for example, allowing different robots to use the same navigation logic but with different settings (like wheel radius or sensor frequency).

- **Declaring Parameters:**
  Parameters are declared inside a node using the `declare_parameter()` function, which also allows you to specify a **default value**.

- **Accessing Parameters:**
  You can read or change parameter values using ROS 2 CLI commands.

- **Parameter Callbacks:**
  Nodes can include a **callback function** that runs automatically whenever one or more parameters are modified during execution. This allows the node to react immediately to configuration changes.

#### Parameter CLI Tools

List parameters:

```bash
ros2 param list
```

Get parameter:

```bash
ros2 param get /node_name parameter_name
```

Set parameter:

```bash
ros2 param set /node_name parameter_name value
```

#### Saving and Loading Parameters

Dump to file:

```bash
ros2 param dump /node_name
```

Load from file:

```bash
ros2 param load /node_name file.yaml
```

Load at startup:

```bash
ros2 run <pkg> <exec> --ros-args --params-file file.yaml
```

#### Practical Lab: simple_parameter.cpp

A ROS 2 node written in C++ that demonstrates how to declare, read, and update parameters dynamically.

**Node Description:**

- Declares two parameters:
  - `simple_int_param` → integer, default value = 21
  - `simple_string_param` → string, default value = "Mariam"
- Implements a callback function that:
  - Detects when a parameter changes
  - Prints a message in the terminal with the new value
  - Confirms the update was successful

**Run the Node:**

```bash
ros2 run yakizbot_cpp_examples simple_parameter
```

**View and Modify Parameters:**

```bash
ros2 param list
ros2 param get /simple_parameter simple_int_param
ros2 param set /simple_parameter simple_string_param "Marioma"
ros2 run yakizbot_cpp_examples simple_parameter --ros-args -p simple_int_param:=30
```

**Example Output:**

```
Param simple_int_param changed to 30
Param simple_string_param changed to Marioma
```

---

### Section 18: RViz in ROS2 – Visualization Tool

#### What is RViz?

**RViz (ROS Visualization)** is a 3D visualization tool in **ROS2** that allows you to visualize your robot's model, sensors, and environment in real time. It's mainly used for **debugging**, **testing**, and **demonstration** purposes.

#### Main Uses of RViz

- Display robot models (URDF / meshes)
- Visualize coordinate frames (TF tree)
- Show sensor data (LIDAR, camera, IMU, etc.)
- Display maps, trajectories, and markers
- Monitor real-time ROS2 topics

#### How RViz Works in ROS2

When you run a launch file like:

```bash
ros2 launch urdf_tutorial display.launch.py model:=~/yakizbot_ws/src/yakizbot_description/urdf/yakizbot.urdf.xacro
```

The following happens:

1. **`robot_state_publisher`** reads your URDF/Xacro file and publishes TF transforms
2. **`joint_state_publisher_gui`** opens sliders to control joint angles manually
3. **`rviz2`** opens and displays your robot in a 3D view

#### RViz Interface Overview

- **Displays Panel (Left Side):** Shows all visualized elements (RobotModel, TF, Grid, etc.). You can add or remove elements using the "Add" button.
- **3D View (Center):** The main visualization window where your robot and environment appear.
  - Controls: Rotate (Left-click + drag), Pan (Middle-click + drag), Zoom (Mouse scroll)
- **Views Panel (Bottom-Left):** Allows switching between camera views (Orbit, TopDown, FPS, etc.)
- **Status / Time Bar (Bottom):** Displays time, FPS, and any errors or warnings

#### Common Displays You'll Use

| Display | Description |
|---------|-------------|
| **RobotModel** | Visualizes your URDF robot |
| **TF** | Shows coordinate frames and transformations |
| **LaserScan** | Displays 2D LIDAR data |
| **PointCloud2** | Shows 3D point clouds (from depth sensors) |
| **Map** | Displays occupancy grid maps for navigation |
| **Odometry** | Shows robot motion and path |
| **Marker** | Visual debugging shapes and paths |

#### Fixed Frame

- Always check the **Fixed Frame** in RViz (top-left corner)
- It must match one of your robot's frames (usually `base_link`, `odom`, or `map`)
- If wrong, you'll see an error: `No transform from [base_link] to [map]`

#### RViz vs Gazebo

| Feature | RViz | Gazebo |
|---------|------|--------|
| Type | Visualization tool | Physics simulator |
| Purpose | Displays data | Simulates physics and sensors |
| Physics | None | Yes |
| Robot Motion | Only visual | Realistic movement |
| Sensor Data | Subscribed (visualized) | Simulated (generated) |

---

### Section 19: Launch Files in ROS 2

#### What is a Launch File in ROS 2?

A **launch file** in ROS 2 is a script that tells ROS what to start, how to start it, and with what configurations.

Instead of typing many long terminal commands, you can put them **all inside one launch file** and run everything with one line:

```bash
ros2 launch my_package my_launch_file.launch.py
```

#### Why Launch Files Are Important

Launch files allow you to:

- Start **multiple nodes** automatically (e.g., robot model, sensors, controllers)
- Pass **parameters** to nodes (like `robot_description`)
- Set **namespaces** and **remappings**
- Control **execution order**
- Make your setup **reusable and organized**

#### ROS 2 Launch File Format

In ROS 2, launch files are written in **Python** (not XML like ROS 1).

Each file:

- Imports launch helper libraries
- Defines which nodes to run
- Sets parameters and configurations
- Returns a `LaunchDescription`

#### Example — Visualizing a Robot

Run this with:

```bash
ros2 launch yakizbot_description display.launch.py
```

This will automatically:

- Parse your URDF with xacro
- Publish the robot model
- Open RViz and show your robot
- Start the GUI for controlling joints

#### Summary

| Feature | Description |
|---------|-------------|
| **Purpose** | Automate running multiple ROS 2 nodes and configurations |
| **Written in** | Python (`.launch.py`) |
| **Main Function** | `generate_launch_description()` |
| **Common Nodes** | `robot_state_publisher`, `joint_state_publisher_gui`, `rviz2` |
| **Run Command** | `ros2 launch <package_name> <file_name>.launch.py` |

---

## Part 5: Robot Motion Foundations

### Section 20: Probability Theory for Localization

#### Why Probability Theory in Robotics?

In real-world robotics, unlike ideal simulated environments, sensor measurements are affected by **uncertainty and noise**.

Because of this, probability theory becomes a fundamental tool to:

- **Model uncertainty** - Quantify the unknown aspects of the robot's state
- **Combine sensor information** - Fuse data from multiple noisy sensors
- **Estimate the robot's position** - Solve the localization problem
- **Build robust algorithms** - Create systems that work reliably in noisy environments

#### Events, Sets, and Robot Localization

Consider a robot moving inside a park.

- **B**: the set of all possible positions of the robot in the park
- **A**: a subset of B, representing the positions where the robot is on a specific path

So: `A ⊂ B`

Now assume the park is divided into three regions based on detectable landmarks:

- **B₁**: playground area
- **B₂**: lake area
- **B₃**: trees area

These subsets form a **partition** of the space B.

#### Total Probability Theorem

The set A (robot on the path) can be expressed as:

```
A = (A ∩ B₁) ∪ (A ∩ B₂) ∪ (A ∩ B₃)
```

From probability theory, this leads to:

```
P(A) = P(A ∩ B₁) + P(A ∩ B₂) + P(A ∩ B₃)
```

Using conditional probability:

```
P(A ∩ Bᵢ) = P(A | Bᵢ) · P(Bᵢ)
```

So the **Total Probability Theorem** becomes:

```
P(A) = ∑ P(A | Bᵢ) · P(Bᵢ)  for i = 1 to n
```

#### Bayes' Theorem

Bayes' theorem provides a systematic way to **update probabilities when new information is observed**.

From conditional probability:

```
P(A ∩ B) = P(A | B) · P(B)
P(A ∩ B) = P(B | A) · P(A)
```

Since intersections are symmetric:

```
P(A | B) · P(B) = P(B | A) · P(A)
```

Rearranging:

```
P(A | B) = [P(B | A) · P(A)] / P(B)
```

This is **Bayes' Theorem**.

#### Interpretation of Bayes' Theorem Terms

| Term | Symbol | Meaning | Localization Analogy |
|------|--------|---------|---------------------|
| **Posterior** | P(A | B) | Updated probability after observing new evidence | Robot's new belief about its position after sensor reading |
| **Prior** | P(A) | Initial belief before observing new data | Robot's initial guess of its position |
| **Likelihood** | P(B | A) | Probability of observing the evidence assuming A is true | How likely is this sensor reading if robot is at position A? |
| **Marginal Probability** | P(B) | Overall probability of observing the evidence | Normalization factor ensuring probabilities sum to 1 |

#### Example: Robot Localization

Let's see how Bayes' theorem applies to robot localization:

- **Initial uncertainty**: robot position known within **5 meters** (Prior)
- **Sensors detect no landmarks** → high uncertainty remains
- **Robot moves and detects a landmark** (e.g., a tree) → new evidence (Likelihood)
- **Uncertainty reduces** to **2 meters** (Posterior)

Bayes' theorem mathematically describes how this **belief update** happens when new sensor data becomes available.

#### Sensor Noise in the Real World

Real sensors do **not** produce clean signals.

**Sensor Noise** is an **undesired random fluctuation** added to sensor measurements that degrades signal quality.

**Causes of Noise:**

- **Intrinsic sensor properties** (e.g., temperature effects)
- **Electrical interference** from nearby components
- **Signal transmission** through cables
- **External environmental factors** (weather, lighting, obstacles)

As a result, sensor outputs are:

- Noisy
- Uncertain
- Sometimes incorrect

#### Importance in Robotics

Because robot localization relies heavily on sensor data:

| Challenge | Solution Using Probability |
|-----------|---------------------------|
| Noisy measurements | Model noise as probability distributions |
| Uncertainty in position | Represent belief as probability density |
| Multiple sensors | Fuse data using probabilistic methods |
| Dynamic environments | Update beliefs recursively |

Probability theory is essential for:

- **Recursive localization** - Updating position estimates over time
- **Probabilistic filters** (Kalman filters, Particle filters)
- **Sensor fusion** - Combining camera, LiDAR, and IMU data
- **Robust decision making** - Acting despite uncertainty

#### Key Takeaway

Probability theory allows robots to:

- **Reason under uncertainty** - Make decisions with incomplete information
- **Fuse noisy sensor data** - Combine multiple imperfect measurements
- **Continuously improve localization estimates** - Update beliefs as new data arrives

It forms the foundation of modern robotics, machine learning, and autonomous systems.

> **"Uncertainty is not a bug to be eliminated, but a feature to be modeled."**

---

### Section 21: Differential Kinematics

#### Objective

In this section, we study **Differential Kinematics** for a differential-drive robot. The main goal is to understand the relationship between the **wheel angular velocities** and the **robot's linear and angular velocities**.

#### Robot Model

The robot moves in a 2D plane, and its pose is represented by:

```
P = [x, y, θ]^T
```

where:

- **x, y** → position of the robot
- **θ (theta)** → orientation angle

Each wheel has:

- **Radius (R)**
- **Angular velocity:**
  - Right wheel → ω<sub>R</sub>
  - Left wheel → ω<sub>L</sub>
- **Distance between wheels:** L

#### Linear and Angular Velocities

**1. Linear Velocity**

```
v = (R/2) * (ωR + ωL)
```

→ The linear velocity is the **average** of both wheel velocities.

**2. Angular Velocity**

```
ω = (R/L) * (ωR - ωL)
```

→ The angular velocity depends on the **difference** between the two wheel speeds.

#### Matrix Form (Robot Frame)

We can express the relationship in a compact matrix form:

```
[v]   = [R/2    R/2 ] [ωR]
[ω]     [R/L   -R/L ] [ωL]
```

#### From Robot Frame to World Frame

To express the robot's motion in the **world coordinate system**, we use a rotation matrix:

```
[ẋ]   = [cosθ  -sinθ   0] [v]
[ẏ]     [sinθ   cosθ   0] [0]
[θ̇]     [0      0      1] [ω]
```

This transforms velocities from the **robot frame** to the **world frame**.

#### Final Differential Kinematics Equation

Combining both relations gives the full **differential kinematics model**:

```
[ẋ]   = [cosθ  -sinθ   0] [R/2   R/2 ] [ωR]
[ẏ]     [sinθ   cosθ   0] [0     0   ] [ωL]
[θ̇]     [0      0      1] [R/L  -R/L ]
```

#### Implementation in ROS 2

**Step 1:** `/cmd_vel` topic sends **linear** and **angular velocities** from the joystick:

- `linear.x` → forward/backward speed
- `angular.z` → rotation speed

**Step 2:** Convert them into **wheel angular velocities**:

```
ωR = (v + (ω * L/2)) / R
ωL = (v - (ω * L/2)) / R
```

**Step 3:** Publish these values to the wheel controllers:

- `/right_wheel/velocity`
- `/left_wheel/velocity`

So, the robot moves according to joystick commands.

---

### Section 22: Odometry Motion Model

#### Overview

The odometry motion model estimates how a robot moves **relative to a known initial position**. It computes the transformation between the **odom frame** (initial reference frame) and the **base_link frame** (robot's current frame).

Odometry answers questions such as:

- How far did the robot move?
- In which direction?
- At what speed?

#### Odometry Errors

Odometry is **never perfect**. Errors are unavoidable and **accumulate over time**.

Common sources of error:

- Incorrect wheel radius estimation
- Wheel wear
- Wheel slippage (e.g., wet or slippery floors)
- Uneven terrain

**Key property:** Odometry errors are *divergent*: they grow as the robot moves.

Even a small wheel radius error (e.g., 1 mm) can lead to meters of position error after long motion.

#### Why Odometry Alone Is Not Enough

All odometry methods:

- Are affected by noise
- Accumulate errors over time
- Cannot correct themselves without external information

Relying only on odometry is equivalent to navigating a city **without a map**.

#### Probabilistic Odometry Model

The robot motion between two time steps can be decomposed into:

1. **First rotation** (δrot₁)
2. **Translation** (δtrans)
3. **Second rotation** (δrot₂)

Any complex motion can be simplified into these three components.

**Noise Modeling:**

Each motion component is affected by **independent Gaussian noise**.

Noise is characterized by four parameters:

- α₁, α₂: rotational noise
- α₃, α₄: translational noise

These parameters are robot-specific and describe how motion uncertainty behaves.

**Motion Update Equation:**

Given:

- Initial pose (x, y, θ)
- Motion components (δrot₁, δtrans, δrot₂)

Final pose:

```
x' = x + δtrans · cos(θ + δrot₁)
y' = y + δtrans · sin(θ + δrot₁)
θ' = θ + δrot₁ + δrot₂
```

This model is the foundation for many localization algorithms.

---

## Part 6: Reference

### Section 23: High-Level Concept Comparison

| Concept | Communication Style | When to Use | Example |
|---------|---------------------|-------------|---------|
| **Topic** | Streaming (async) | Continuous data | Sensor data, velocity commands |
| **Service** | Request/Response (sync) | One-time operations | Reset, spawn, configuration |
| **Action** | Goal/Feedback/Result | Long-running tasks | Navigation, motion planning |
| **Parameter** | Configuration | Runtime tuning | PID gains, robot dimensions |
| **RViz** | Visualization | Debugging, testing | Viewing robot model, sensor data |
| **Launch File** | Automation | Starting multiple nodes | Complete robot bringup |

---

### Section 24: Final Summary

ROS2 enables the development of complex robotic systems by:

- **Enforcing modularity** - Each component has a single responsibility
- **Abstracting hardware** - Applications don't depend on specific hardware
- **Standardizing communication** - All components speak the same language
- **Supporting scalability** - From single robots to multi-robot fleets
- **Enabling real-time systems** - Industrial-grade performance when needed

| Concept | Key Point |
|---------|-----------|
| **Nodes** | Each node has one responsibility |
| **Topics** | Asynchronous streaming communication |
| **Services** | Synchronous request-response |
| **Actions** | Long-running tasks with feedback |
| **Parameters** | Runtime configuration |
| **RViz** | 3D visualization for debugging |
| **Launch Files** | Automate starting multiple nodes |
| **Probability Theory** | Foundation for handling uncertainty |
| **Differential Kinematics** | Relates wheel speeds to robot motion |
| **Odometry Model** | Probabilistic motion estimation |

---

## References

- **Main Course:** "Self-Driving and ROS 2: Learn by Doing - Map & Localization" (Udemy)
- **Additional Course:** "Self-Driving and ROS 2: Learn by Doing - Odometry & Control" (Udemy)  
  [Link to Course](https://www.udemy.com/course/self-driving-and-ros-2-learn-by-doing-odometry-control/)
- [ROS 2 Documentation](https://docs.ros.org/)
- [ROS 2 Design Documentation](https://design.ros2.org/)
- [DDS Foundation](https://www.dds-foundation.org/)
- [colcon Documentation](https://colcon.readthedocs.io/)
- [RViz Documentation](http://wiki.ros.org/rviz)
- [Probability Theory Basics](https://www.probabilitycourse.com/)
- [Probabilistic Robotics by Thrun, Burgard, Fox](https://www.probabilistic-robotics.org/)

---

## Notes

- This document combines content from Sections 3 of the main course
- Additional content is included from the Odometry & Control course
- All commands are included and ready to use
- Duplicate content has been removed for clarity
- Sections are organized logically from foundations to advanced concepts
- This provides a complete reference for robotics and ROS2 fundamentals