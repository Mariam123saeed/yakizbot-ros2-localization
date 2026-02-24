# YakizBot Localization  

> **Course Source**: This content is based on Section 5 of the Udemy course  
> **"Self-Driving and ROS 2: Learn by Doing - Map & Localization"**  
> [Link to Course](https://www.udemy.com/course/self-driving-and-ros-2-learn-by-doing-map-localization/)


## Table of Contents
1. [Section 5: Localization Overview (Theory)](#section-5-localization-overview-theory)
2. [Lab 1: Setting Up Simulation Environments](#lab-1-setting-up-simulation-environments)
3. [Lab 2: Implementing Odometry Motion Model](#lab-2-implementing-odometry-motion-model)
4. [Lab 3: Testing and Visualizing Particles](#lab-3-testing-and-visualizing-particles)
5. [Troubleshooting & Useful Commands](#troubleshooting--useful-commands)
6. [References](#references)

---

# Section 5: Localization Overview (Theory)

## 1. Localization in Robotics

Localization is the problem of determining a robot's position and orientation (pose) within an environment.
In mobile robotics, localization is usually divided into two related but distinct problems:

- **Local Localization (Odometry)**
- **Global Localization**

This section focuses on understanding local localization first, its limitations, and why global localization is necessary.

---

## 2. Local Localization (Odometry)

### 2.1 Definition

Local localization, also known as **odometry**, estimates how a robot moves **relative to a known initial position**.

It computes the transformation between:

- **Odom frame** (initial reference frame)
- **Base_link frame** (robot's current frame)

Odometry answers questions such as:

- How far did the robot move?
- In which direction?
- At what speed?

---

### 2.2 Intuition: Human Walking Analogy

Odometry is similar to estimating your position by:

- Counting steps
- Knowing step length
- Measuring time

If each step is 1 meter and takes 1 second:

- 3 steps → 3 meters traveled
- Speed = 3 m/s

Robots do the same, but using sensors instead of steps.

---

### 2.3 Wheel Odometry

One of the simplest odometry methods for wheeled robots.

**Principle:**

- Measure wheel rotations using encoders
- Convert rotations to distance using wheel radius

Distance per rotation:
```
d = 2πr
```

**Required information:**

- Wheel radius
- Number of wheel rotations
- Time

---

### 2.4 Odometry Errors (Wheel Odometry)

Odometry is **never perfect**. Errors are unavoidable and **accumulate over time**.

Common sources of error:

- Incorrect wheel radius estimation
- Wheel wear
- Wheel slippage (e.g., wet or slippery floors)
- Uneven terrain

**Key property:**

> Odometry errors are *divergent*: they grow as the robot moves.

Even a small wheel radius error (e.g., 1 mm) can lead to meters of position error after long motion.

---

## 3. Laser Odometry

A more advanced odometry technique that uses:

- 2D or 3D laser scanners

### 3.1 How It Works

- The robot scans the environment at time t₀
- Scans again at time t₁
- The algorithm aligns the two scans
- The transformation that aligns them represents robot motion

---

### 3.2 Limitations of Laser Odometry

Laser odometry accuracy depends heavily on **environmental features**.

Example:

- A long, straight corridor with parallel walls
- Consecutive scans may look identical
- Robot may have moved, but scans appear unchanged

**Conclusion:**
Even advanced odometry methods fail in feature-poor environments.

---

## 4. Why Odometry Alone Is Not Enough

All odometry methods:

- Are affected by noise
- Accumulate errors over time
- Cannot correct themselves without external information

Relying only on odometry is equivalent to navigating a city **without a map**.

---

## 5. Motivation for Global Localization

Global localization aims to:

- Correct odometry errors
- Use **global information**, such as a map
- Estimate the robot's position relative to the **map frame**

Instead of only asking:

> "How did I move from my last position?"

Global localization asks:

> "Where am I on the map?"

---

## 6. Paradigm Shift: Probabilistic Localization

Perfect localization is impossible in real-world robotics.

### Key idea:

- The robot's pose is **uncertain**
- Pose is modeled as a **random variable**
- Localization estimates a **probability distribution**, not a single pose

This allows us to:

- Model uncertainty
- Track how errors grow over time
- Combine sensor data intelligently

---

## 7. Odometry Motion Model (Probabilistic Model)

The robot motion between two time steps can be decomposed into:

1. **First rotation** (δrot₁)
2. **Translation** (δtrans)
3. **Second rotation** (δrot₂)

Any complex motion can be simplified into these three components.

---

### 7.1 Noise Modeling

Each motion component is affected by **independent Gaussian noise**.

Noise is characterized by four parameters:

- α₁, α₂: rotational noise
- α₃, α₄: translational noise

These parameters are robot-specific and describe how motion uncertainty behaves.

---

### 7.2 Motion Update Equation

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

## 8. From Odometry to Global Localization

Local localization (odometry):

- Estimates relative motion
- Suffers from drift

Global localization:

- Uses a map
- Corrects odometry errors
- Produces consistent pose estimates over time

**Goal of Section 5:**
Use global information to correct local errors and achieve robust localization.

---

# Lab 1: Setting Up Simulation Environments

## Overview
In this lab, we add Gazebo worlds to our workspace to simulate the robot in different 3D virtual environments. This enables realistic simulation for mapping and localization tasks.

## Environments Added
- **Small House**: A domestic environment provided by Amazon with common furniture and decorations
- **Small Warehouse**: An industrial environment with pallets and obstacles, ideal for testing mapping and localization algorithms
- **Empty World**: Default empty environment

## Setup Instructions

### 1. Download and Extract Files
```bash
# Extract the three zip files (worlds, photos, models)
# This will create three folders: worlds/, photos/, and models/
```

### 2. Copy Folders to Workspace
```bash
# Copy the folders to yakizbot_description package
cp -r models/ ~/yakizbot_ws/src/yakizbot_description/
cp -r photos/ ~/yakizbot_ws/src/yakizbot_description/
cp -r worlds/ ~/yakizbot_ws/src/yakizbot_description/
```

### 3. Update CMakeLists.txt
Add the following lines to `yakizbot_description/CMakeLists.txt`:
```cmake
install(DIRECTORY models worlds photos
  DESTINATION share/${PROJECT_NAME}
)
```

### 4. Modify Launch File
Update `gazebo.launch.py` to add world selection parameter:

```python
# Add world_name argument
arg_world_name = DeclareLaunchArgument(
    'world_name',
    default_value='empty',
    description='Name of the world to load (empty/small_house/small_warehouse)'
)

# Create world path
world_path = PathJoinSubstitution([
    FindPackageShare('yakizbot_description'),
    'worlds',
    PythonExpression(["'", LaunchConfiguration('world_name'), "' + '.world'"])
])
```

### 5. Set Environment Variable
```bash
# Add models folder to Gazebo resource path
export GAZEBO_MODEL_PATH=$GAZEBO_MODEL_PATH:~/yakizbot_ws/src/yakizbot_description/models
```

## Usage
```bash
# Build the workspace
cd ~/yakizbot_ws
colcon build

# Launch with different worlds
ros2 launch yakizbot_description gazebo.launch.py  # empty world (default)
ros2 launch yakizbot_description gazebo.launch.py world_name:=small_house
ros2 launch yakizbot_description gazebo.launch.py world_name:=small_warehouse
```

###  Output Examples
**Figure 1: Small House Environment**
```
![robot in small house environment](Sec5_images/smallHouse.png)
```

**Figure 2: Small Warehouse Environment**
```
![robot in small warehouse environment](Sec5_images/smallWareHouse.png)
```

---

# Lab 2: Implementing Odometry Motion Model

## Overview
In this lab, we develop a C++ node that implements the odometry motion model. The node subscribes to odometry messages, adds Gaussian noise to motion components, and publishes a set of particles representing possible robot positions.

## Files Created
- `include/yakizbot_localization/odometry_motion_model.hpp` - Class declaration
- `src/odometry_motion_model.cpp` - Class implementation

## Key Features
- Subscribes to `/yakizbot_controller/odom` topic
- Publishes particles to `/odometry_motion_model_samples` topic
- Configurable noise parameters (alpha1-alpha4)
- Configurable number of particles

## Implementation Details

### 1. Class Structure
```cpp
class OdometryMotionModel : public rclcpp::Node {
private:
    // Subscribers and Publishers
    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
    rclcpp::Publisher<geometry_msgs::msg::PoseArray>::SharedPtr pose_array_pub_;
    
    // Parameters
    double alpha1_, alpha2_, alpha3_, alpha4_;
    int num_samples_;
    
    // State variables
    double last_odom_x_, last_odom_y_, last_odom_theta_;
    bool is_first_odom_;
    geometry_msgs::msg::PoseArray samples_;
};
```

### 2. Parameter Declaration
```cpp
// In constructor
this->declare_parameter<double>("alpha1", 0.1);
this->declare_parameter<double>("alpha2", 0.1);
this->declare_parameter<double>("alpha3", 0.1);
this->declare_parameter<double>("alpha4", 0.1);
this->declare_parameter<int>("num_samples", 300);

// Get parameters
alpha1_ = this->get_parameter("alpha1").as_double();
alpha2_ = this->get_parameter("alpha2").as_double();
alpha3_ = this->get_parameter("alpha3").as_double();
alpha4_ = this->get_parameter("alpha4").as_double();
num_samples_ = this->get_parameter("num_samples").as_int();
```

### 3. Angle Difference Utility Function
```cpp
double angle_diff(double a, double b) {
    double diff = a - b;
    while (diff > M_PI) diff -= 2.0 * M_PI;
    while (diff < -M_PI) diff += 2.0 * M_PI;
    return diff;
}
```

### 4. Motion Components Calculation
```cpp
// Calculate motion components
double odom_x_inc = current_x - last_odom_x_;
double odom_y_inc = current_y - last_odom_y_;
double odom_theta_inc = angle_diff(current_theta, last_odom_theta_);

// Decompose motion into elementary components (as described in Section 7)
double delta_rot1 = angle_diff(atan2(odom_y_inc, odom_x_inc), last_odom_theta_);
double delta_trans = sqrt(odom_x_inc * odom_x_inc + odom_y_inc * odom_y_inc);
double delta_rot2 = angle_diff(odom_theta_inc, delta_rot1);
```

### 5. Noise Variance Calculation (Section 7.1 Implementation)
```cpp
// Calculate noise variances based on alpha parameters
double rot1_var = alpha1_ * fabs(delta_rot1) + alpha2_ * delta_trans;
double trans_var = alpha3_ * delta_trans + alpha4_ * (fabs(delta_rot1) + fabs(delta_rot2));
double rot2_var = alpha1_ * fabs(delta_rot2) + alpha2_ * delta_trans;
```

### 6. Particle Generation with Motion Update (Section 7.2 Implementation)
```cpp
// Generate random samples from Gaussian distributions
std::default_random_engine noise_gen(seed);
std::normal_distribution<double> rot1_noise(0.0, sqrt(rot1_var));
std::normal_distribution<double> trans_noise(0.0, sqrt(trans_var));
std::normal_distribution<double> rot2_noise(0.0, sqrt(rot2_var));

for (auto& sample : samples_.poses) {
    // Add noise to each particle
    double delta_rot1_draw = angle_diff(delta_rot1, rot1_noise(noise_gen));
    double delta_trans_draw = delta_trans - trans_noise(noise_gen);
    double delta_rot2_draw = angle_diff(delta_rot2, rot2_noise(noise_gen));
    
    // Update particle pose using motion model equations
    // x' = x + δtrans · cos(θ + δrot₁)
    // y' = y + δtrans · sin(θ + δrot₁)
    // θ' = θ + δrot₁ + δrot₂
}
```

## Dependencies
Add to `CMakeLists.txt` and `package.xml`:
- `geometry_msgs`
- `tf2`codeStructure
- `nav_msgs`
- `rclcpp`

###  Code Structure
**Figure 3: Code Structure in VS Code**
```
![code structure in VS Code](Sec5_images/codeStructure.png)
```

---

# Lab 3: Testing and Visualizing Particles

## Overview
In this lab, we test the odometry motion model node and visualize the particle distribution in RViz to understand how noise parameters affect uncertainty, connecting theory from Section 7 with practical implementation.

## Prerequisites
- Complete Lab 1 and Lab 2
- Build the workspace: `colcon build`

## Running the Simulation

### 1. Start the Robot Simulation
```bash
# Terminal 1
cd ~/yakizbot_ws
source install/setup.bash
ros2 launch yakizbot_bringup simulated_robot.launch.py
```

**Figure 4: Robot in Gazebo**
```
![robot in Gazebo empty world](Sec5_images/gazebo.png)
```

### 2. Start the Odometry Motion Model Node
```bash
# Terminal 2
cd ~/yakizbot_ws
source install/setup.bash
ros2 run yakizbot_localization odometry_motion_model
```

**Figure 5: Terminal Output**
```
![terminal showing node startup](Sec5_images/termenal1.png)
```

### 3. Launch RViz for Visualization
```bash
# Terminal 3
cd ~/yakizbot_ws
source install/setup.bash
rviz2
```

## RViz Configuration

1. Set Fixed Frame to `odom`
2. Add RobotModel plugin (topic: `/robot_description`)
3. Add PoseArray plugin (topic: `/odometry_motion_model_samples`)

**Figure 6: RViz Configuration**
```
![RViz with robot and particles](Sec5_images/Rviz.png)
```

## Save RViz Configuration
```bash
# Save configuration for future use
File → Save Config As → ~/yakizbot_ws/src/yakizbot_localization/rviz/odometry_motion_model.rviz
```

## Experimenting with Noise Parameters

### Default Configuration (α₁=α₂=α₃=α₄=0.1)
- Particles form a circular distribution
- Equal uncertainty in all directions (as expected from theory in Section 7.1)

**Figure 7: Default Particle Distribution**
```
[Placeholder: Screenshot showing circular particle distribution]
```

### Increased Rotational Noise (α₁=1.0)
```bash
ros2 run yakizbot_localization odometry_motion_model --ros-args -p alpha1:=1.0
```
- Particles spread more during rotation
- Larger uncertainty in orientation
- Demonstrates the effect of α₁ on rotational noise as described in Section 7.1

 
### Increased Translational Noise (α₃=1.0)
```bash
ros2 run yakizbot_localization odometry_motion_model --ros-args -p alpha3:=1.0
```
- Particles spread more during linear motion
- Larger uncertainty in position
- Demonstrates the effect of α₃ on translational noise as described in Section 7.1

## Observations

| Parameter | Effect | Visual Result |
|-----------|--------|---------------|
| Default (all 0.1) | Balanced noise | Circular particle distribution |
| α₁ = 1.0 | Increased rotational noise | Particles spread during rotation |
| α₃ = 1.0 | Increased translational noise | Particles spread during linear motion |

 
# Troubleshooting & Useful Commands

## Common Issues and Solutions

| Issue | Solution |
|-------|----------|
| Gazebo cannot find models | Check GAZEBO_MODEL_PATH environment variable |
| Particles not showing in RViz | Verify tocodeStructurepic name and message type |
| Node crashes on startup | Check parameter types and values |
| No odometry data | Ensure robot simulation is running |

## Useful Commands
```bash
# Check available topics
ros2 topic list

# Echo odometry data
ros2 topic echo /yakizbot_controller/odom

# View node parameters
ros2 param list /odometry_motion_model

# Get parameter value
ros2 param get /odometry_motion_model alpha1

# Set parameter while running
ros2 param set /odometry_motion_model alpha1 0.5

# Check node information
ros2 node info /odometry_motion_model
```

---

# References

- [ROS 2 Documentation](https://docs.ros.org/)
- [Gazebo Tutorials](http://gazebosim.org/tutorials)
- [Probabilistic Robotics by Thrun, Burgard, Fox](https://www.probabilistic-robotics.org/)
- [Amazon RoboMaker Worlds](https://docs.aws.amazon.com/robomaker/)

---

 