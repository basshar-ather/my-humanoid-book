```markdown

---
id: motion-control
title: Motion Control
sidebar_label: Motion Control
---


# Humanoid Robot Design

**Learning Outcomes:**

*   Understand the fundamental principles and challenges of humanoid robot design.
*   Apply kinematic and dynamic modeling techniques to humanoid robot locomotion.
*   Design and implement basic control algorithms for humanoid robot balance and movement.
*   Integrate sensors and actuators into a functional humanoid robot system.

**Overview:**

Humanoid robot design is a multifaceted field that combines mechanical engineering, electrical engineering, computer science, and control theory to create robots that mimic the form and function of humans. This chapter provides a comprehensive introduction to the key considerations in humanoid robot design, including kinematic and dynamic modeling, control algorithms, sensor integration, and actuator selection. We will explore the theoretical foundations of humanoid robotics and provide practical examples and hands-on activities to reinforce your understanding. By the end of this chapter, you will have a solid foundation for designing and building your own humanoid robot.

**Key Concepts:**

*   **Degrees of Freedom (DOF):** The number of independent parameters that define the configuration of a robot.
*   **Kinematics:** The study of motion without considering the forces that cause it. (Forward and Inverse).
*   **Dynamics:** The study of motion and the forces that cause it.
*   **Center of Mass (COM):** The point where the entire mass of the robot can be considered concentrated.
*   **Zero Moment Point (ZMP):** The point on the ground where the sum of all moments due to gravity and inertia equals zero.
*   **Actuators:** Devices that produce motion, such as electric motors, hydraulic cylinders, or pneumatic cylinders.
*   **Sensors:** Devices that measure physical quantities, such as position, velocity, force, and orientation.
*   **Control Algorithms:** Algorithms that regulate the robot's motion and behavior.
*   **Walking Gaits:** Predefined patterns of leg movements that enable the robot to walk.
*   **Balance Control:** Algorithms that maintain the robot's stability.

**Theory:**

#### Kinematics

Kinematics deals with the motion of the robot without considering the forces involved.  Forward kinematics calculates the end-effector position and orientation based on joint angles, while inverse kinematics determines the required joint angles to achieve a desired end-effector pose.

**Forward Kinematics:**

Given joint angles $θ = [θ_1, θ_2, ..., θ_n]$, calculate the end-effector pose. This is typically done using Denavit-Hartenberg (DH) parameters.

Transformation matrix between link $i-1$ and link $i$:

$$
T_{i-1,i} =
\begin{bmatrix}
\cos(θ_i) & -\sin(θ_i)\cos(α_{i-1}) & \sin(θ_i)\sin(α_{i-1}) & a_{i-1}\cos(θ_i) \\
\sin(θ_i) & \cos(θ_i)\cos(α_{i-1}) & -\cos(θ_i)\sin(α_{i-1}) & a_{i-1}\sin(θ_i) \\
0 & \sin(α_{i-1}) & \cos(α_{i-1}) & d_i \\
0 & 0 & 0 & 1
\end{bmatrix}
$$

The transformation from the base frame to the end-effector frame is:

$$
T_{0,n} = T_{0,1} \cdot T_{1,2} \cdot ... \cdot T_{n-1,n}
$$

**Inverse Kinematics:**

Given a desired end-effector pose, calculate the required joint angles $θ$. Analytical solutions exist for some robots, while numerical methods are used for more complex configurations.

**Dynamics**

Dynamics considers the forces and torques that cause motion. It's used to simulate the robot's behavior and design controllers that can compensate for gravity, inertia, and other forces.

**Equations of Motion (Lagrangian Formulation):**

$$
\frac{d}{dt} \frac{\partial L}{\partial \dot{q}} - \frac{\partial L}{\partial q} = τ
$$

where $L = T - U$ is the Lagrangian, $q$ is the vector of joint angles, and $τ$ is the vector of joint torques.

Also written as:

$$
M(q) \ddot{q} + C(q, \dot{q}) \dot{q} + G(q) = τ
$$

where:  

- $M(q)$ is the mass matrix  
- $C(q, \dot{q})$ is the Coriolis and centrifugal forces vector  
- $G(q)$ is the gravity vector  

**Balance Control**

Humanoid robots maintain balance using the Center of Mass (COM) and Zero Moment Point (ZMP).

- **COM:** Average position of all parts weighted by their masses.  
- **ZMP:** Point on the ground where the total moment acting on the robot is zero.  

ZMP equation:

$$
p_{zmp} = \frac{\sum_{i=1}^{n} r_i F_{zi}}{\sum_{i=1}^{n} F_{zi}}
$$

where $p_{zmp}$ is the ZMP location, $r_i$ is the position vector of the $i$-th force component, and $F_{zi}$ is the vertical component of the $i$-th force.

**Practical Examples:**

#### Python Code for Forward Kinematics (2-Link Arm)

```python
import numpy as np

def forward_kinematics(theta1, theta2, l1, l2):
  """
  Calculates the end-effector position of a 2-link arm.

  Args:
    theta1: Angle of the first joint (radians).
    theta2: Angle of the second joint (radians).
    l1: Length of the first link.
    l2: Length of the second link.

  Returns:
    A tuple containing the x and y coordinates of the end-effector.
  """
  x = l1 * np.cos(theta1) + l2 * np.cos(theta1 + theta2)
  y = l1 * np.sin(theta1) + l2 * np.sin(theta1 + theta2)
  return x, y

# Example usage:
theta1 = np.radians(30)
theta2 = np.radians(60)
l1 = 1.0  # meters
l2 = 0.8  # meters

x, y = forward_kinematics(theta1, theta2, l1, l2)
print(f"End-effector position: x = {x:.2f}, y = {y:.2f}")
```

#### ROS Code for Publishing Joint States (Simulation)

```python
#!/usr/bin/env python

import rospy
from sensor_msgs.msg import JointState

def joint_state_publisher():
  rospy.init_node('joint_state_publisher', anonymous=True)
  pub = rospy.Publisher('joint_states', JointState, queue_size=10)
  rate = rospy.Rate(10) # 10 Hz

  joint_names = ['joint1', 'joint2', 'joint3'] # Replace with your robot's joint names
  joint_positions = [0.0, 0.0, 0.0] # Initial joint positions

  while not rospy.is_shutdown():
    # Update joint positions (example: sinusoidal motion)
    joint_positions[0] = np.sin(rospy.Time.now().to_sec())
    joint_positions[1] = np.cos(rospy.Time.now().to_sec())
    joint_positions[2] = np.sin(rospy.Time.now().to_sec() * 2)


    joint_state = JointState()
    joint_state.header.stamp = rospy.Time.now()
    joint_state.name = joint_names
    joint_state.position = joint_positions

    pub.publish(joint_state)
    rate.sleep()

if __name__ == '__main__':
  try:
    joint_state_publisher()
  except rospy.ROSInterruptException:
    pass
```

This ROS node publishes simulated joint states, allowing you to visualize the robot's movements in a simulator like Gazebo or RViz.  Remember to adapt the `joint_names` to the actual names defined in your robot's URDF file.

**Hands-on Lab:  Simulating a Humanoid Leg in PyBullet**

**Objective:** Simulate a simple humanoid leg and test basic forward kinematics in PyBullet.

**Materials:**

*   Python 3.6+
*   PyBullet library installed (`pip install pybullet`)

**Steps:**

1.  **Setup:** Create a new Python file (e.g., `humanoid_leg_sim.py`).

2.  **Import Libraries:**

```python
import pybullet as p
import pybullet_data
import time
import numpy as np
```

3.  **Initialize PyBullet:**

```python
physicsClient = p.connect(p.GUI)  # or p.DIRECT for headless mode
p.setAdditionalSearchPath(pybullet_data.getDataPath()) #used by loadURDF
p.setGravity(0,0,-9.81)
```

4.  **Load the Leg URDF:** You'll need a simple URDF file for a humanoid leg (thigh, shin, foot).  Create a basic URDF or find a simple example online.  For example 'r2d2.urdf' in pybullet_data can serve as a starting point by adapting joint angles.

```python
leg_start_pos = [0,0,0.5]
leg_start_orientation = p.getQuaternionFromEuler([0,0,0])
leg = p.loadURDF("r2d2.urdf",leg_start_pos, leg_start_orientation) #replace "humanoid_leg.urdf"
```

5.  **Get Joint Information:**

```python
num_joints = p.getNumJoints(leg)
for joint_number in range (num_joints):
    info = p.getJointInfo(leg, joint_number)
    print(info)
```

   This will print information about each joint in your leg model, including its name, type, and limits.  Take note of the joint indices that correspond to the hip, knee, and ankle.

6.  **Set Joint Angles:**  Use `p.setJointMotorControl2` to set the desired angles for the hip and knee joints.

```python
hip_joint_index = 2  # Replace with the correct index from step 5
knee_joint_index = 3 # Replace with the correct index from step 5
ankle_joint_index = 1 # Replace with the correct index from step 5


p.setJointMotorControl2(leg, hip_joint_index, p.POSITION_CONTROL, targetPosition=0.5)
p.setJointMotorControl2(leg, knee_joint_index, p.POSITION_CONTROL, targetPosition=-1.0)
p.setJointMotorControl2(leg, ankle_joint_index, p.POSITION_CONTROL, targetPosition=0.2)
```

7.  **Run the Simulation:**

```python
for i in range (1000):
    p.stepSimulation()
    time.sleep(1./240.)
```

8.  **Get End-Effector Position:**  Use `p.getLinkState` to get the position and orientation of the foot (end-effector).

```python
foot_link_index = 6 # Replace with the correct index from step 5
link_state = p.getLinkState(leg, foot_link_index)
position = link_state[0] # End-effector position
print("End-effector position:", position)
```

9.  **Clean Up:**

```python
p.disconnect()
```

10. **Complete Code:**

```python
import pybullet as p
import pybullet_data
import time
import numpy as np

physicsClient = p.connect(p.GUI)
p.setAdditionalSearchPath(pybullet_data.getDataPath())
p.setGravity(0,0,-9.81)

leg_start_pos = [0,0,0.5]
leg_start_orientation = p.getQuaternionFromEuler([0,0,0])
leg = p.loadURDF("r2d2.urdf",leg_start_pos, leg_start_orientation) # replace with your leg URDF

num_joints = p.getNumJoints(leg)
for joint_number in range (num_joints):
    info = p.getJointInfo(leg, joint_number)
    print(info)

hip_joint_index = 2
knee_joint_index = 3
ankle_joint_index = 1
foot_link_index = 6

p.setJointMotorControl2(leg, hip_joint_index, p.POSITION_CONTROL, targetPosition=0.5)
p.setJointMotorControl2(leg, knee_joint_index, p.POSITION_CONTROL, targetPosition=-1.0)
p.setJointMotorControl2(leg, ankle_joint_index, p.POSITION_CONTROL, targetPosition=0.2)


for i in range (1000):
    p.stepSimulation()
    time.sleep(1./240.)

link_state = p.getLinkState(leg, foot_link_index)
position = link_state[0]
print("End-effector position:", position)

p.disconnect()
```

**Explanation:**

*   This code initializes PyBullet, loads a simple humanoid leg URDF, sets the joint angles for the hip and knee, runs the simulation, and then prints the position of the foot.
*   Make sure to replace `"humanoid_leg.urdf"` with the actual path to your URDF file and the `hip_joint_index`, `knee_joint_index`, and `foot_link_index` variables with the correct joint/link indices from your URDF.
*   Experiment with different joint angles to see how the end-effector position changes. This exercise demonstrates basic forward kinematics in a simulation environment.

**Project:  Design and Simulate a 2D Bipedal Walker**

**Hardware (Simulation):**

*   PyBullet or similar physics engine
*   Simple 2D Bipedal Walker Model (Can be built within the simulator)

**Steps:**

1.  **Model Design:** Design a simplified 2D bipedal walker model in your chosen simulation environment. This model should have at least two legs, each with a hip and knee joint, and a torso. You can represent the walker as a series of connected links with rotational joints.
2.  **Actuator Selection (Simulated):**  Define simulated actuators for each joint.  These actuators will apply torques to control the joint angles. In PyBullet, this involves setting the `p.POSITION_CONTROL` and specifying `targetPosition` or `p.TORQUE_CONTROL` and providing a torque value.
3.  **Gait Design:** Develop a simple walking gait for your bipedal walker. This involves defining a sequence of joint angle changes that will propel the walker forward.  For example:
    *   Leg 1: Hip flexion, Knee extension
    *   Leg 2: Hip extension, Knee flexion
    *   Alternating legs with a small phase shift to maintain balance.
4.  **Simulation:** Implement the gait in your simulation environment.  Use a loop to repeatedly update the joint angles based on your gait design.  Monitor the walker's position and stability.
5.  **Balance Control (Basic):**  Implement a simple balance control mechanism.  One approach is to monitor the walker's center of mass (COM) and adjust the hip joint angles to keep the COM within the support polygon (the area between the feet). You can approximate the COM position based on the joint angles and link lengths.
6.  **Iteration:**  Iterate on your gait design and balance control mechanism to improve the walker's speed, stability, and efficiency. Experiment with different joint angle trajectories and balance control strategies.

**Deliverables:**

*   A simulation environment with your 2D bipedal walker model.
*   A Python script (or equivalent) that implements the walking gait and balance control.
*   A video demonstrating the walker in operation.
*   A brief report describing your design, gait, balance control mechanism, and any challenges you encountered.

**Quiz:**

1.  What is the difference between forward and inverse kinematics?
    *   a) Forward kinematics calculates joint angles from end-effector pose, while inverse kinematics calculates end-effector pose from joint angles.
    *   b) Forward kinematics calculates end-effector pose from joint angles, while inverse kinematics calculates joint angles from end-effector pose.
    *   c) Forward kinematics deals with static configurations, while inverse kinematics deals with dynamic motion.
    *   d) Forward kinematics is simpler to solve than inverse kinematics.

2.  What is the Zero Moment Point (ZMP)?
    *   a) The point where the robot's center of mass is located.
    *   b) The point where the sum of all forces acting on the robot is zero.
    *   c) The point on the ground where the sum of all moments due to gravity and inertia equals zero.
    *   d) The point where the robot's velocity is zero.

3.  Which of the following is NOT a key consideration in humanoid robot design?
    *   a) Kinematics
    *   b) Dynamics
    *   c) Sensor Integration
    *   d) Color Palette

4.  What is the purpose of Denavit-Hartenberg (DH) parameters?
    *   a) To simplify the equations of motion.
    *   b) To describe the spatial relationship between robot links.
    *   c) To control the robot's joint angles.
    *   d) To measure the robot's velocity.

**Answers:**

1.  b
2.  c
3.  d
4.  b
```