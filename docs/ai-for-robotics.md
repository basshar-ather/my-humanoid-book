```markdown

---
id: ai-for-robotics
title: AI for Robotics
sidebar_label: AI for Robotics
---


# AI for Robotics

**Learning Outcomes:**

*   Understand the fundamental AI techniques employed in robotics.
*   Apply machine learning algorithms for robot perception and control.
*   Implement path planning and navigation strategies using AI.
*   Design and evaluate AI-powered robotic systems.

**Overview:**

Artificial Intelligence (AI) has become an indispensable component of modern robotics.  From enabling robots to perceive their environment and make intelligent decisions to allowing them to learn and adapt over time, AI empowers robots to perform complex tasks autonomously. This chapter explores the core AI techniques used in robotics, including machine learning, computer vision, natural language processing, and planning algorithms. We will delve into the theoretical foundations of these techniques and then demonstrate their practical application with real-world examples and hands-on exercises. This chapter aims to provide a comprehensive overview of AI for robotics, equipping you with the knowledge and skills to design and implement intelligent robotic systems.

**Key Concepts:**

*   **Machine Learning:** Supervised, unsupervised, and reinforcement learning for robot control and perception.
*   **Computer Vision:** Object detection, image segmentation, and SLAM for environmental understanding.
*   **Path Planning:** A*, RRT, and other algorithms for robot navigation.
*   **Localization:** Estimating the robot's pose in its environment.
*   **SLAM (Simultaneous Localization and Mapping):** Building a map of the environment while simultaneously localizing the robot within it.
*   **Reinforcement Learning:** Training robots to perform tasks through trial and error.
*   **ROS (Robot Operating System):** A framework for building robot software.
*   **Behavior Trees:** Hierarchical structures for controlling robot behavior.
*   **Natural Language Processing (NLP):** Enabling robots to understand and respond to human language.

**Theory:**

*   **Supervised Learning:**  Trains a model using labeled data (input-output pairs). The goal is to learn a mapping function f: X -> Y, where X is the input space and Y is the output space. Common algorithms include:
    *   *Linear Regression:*  Ŷ = w<sup>T</sup>x + b, where Ŷ is the predicted output, x is the input, w is the weight vector, and b is the bias.
    *   *Classification (Logistic Regression):* p(Y=1|x) = σ(w<sup>T</sup>x + b), where σ is the sigmoid function (σ(z) = 1 / (1 + e<sup>-z</sup>)), and p(Y=1|x) is the probability of the output being 1 given the input x.
    *   *Support Vector Machines (SVMs):* Maximizes the margin between different classes.
*   **Unsupervised Learning:**  Deals with unlabeled data.  The goal is to discover patterns and structures in the data.  Common algorithms include:
    *   *Clustering (K-Means):*  Partitions data points into k clusters, minimizing the within-cluster variance.
    *   *Dimensionality Reduction (PCA):*  Reduces the number of features while preserving the most important information.
*   **Reinforcement Learning (RL):** An agent learns to make decisions in an environment to maximize a cumulative reward.
    *   *Markov Decision Process (MDP):* Defined by a tuple (S, A, P, R, γ), where S is the state space, A is the action space, P is the transition probability (P(s'|s, a)), R is the reward function (R(s, a, s')), and γ is the discount factor (0 ≤ γ ≤ 1).
    *   *Q-learning:* An off-policy RL algorithm that learns the optimal Q-function, Q(s, a), which represents the expected cumulative reward for taking action a in state s and following the optimal policy thereafter.  The update rule is: Q(s, a) ← Q(s, a) + α[R(s, a, s') + γ max<sub>a'</sub> Q(s', a') - Q(s, a)], where α is the learning rate.
*   **Path Planning:**
    *   *A* Search Algorithm:*  Uses a heuristic function h(n) to estimate the cost from a node n to the goal. The evaluation function is f(n) = g(n) + h(n), where g(n) is the cost from the start node to node n.
*   **SLAM:**
    *   *Extended Kalman Filter (EKF) SLAM:*  Uses an EKF to estimate the robot's pose and the map.  The EKF consists of two steps: prediction and update.
        *   *Prediction:* x<sub>t</sub> = f(x<sub>t-1</sub>, u<sub>t</sub>), P<sub>t</sub> = F<sub>t</sub>P<sub>t-1</sub>F<sub>t</sub><sup>T</sup> + Q<sub>t</sub>, where x<sub>t</sub> is the state at time t, u<sub>t</sub> is the control input, P<sub>t</sub> is the covariance matrix, F<sub>t</sub> is the Jacobian of f with respect to x, and Q<sub>t</sub> is the process noise covariance.
        *   *Update:*  z<sub>t</sub> = h(x<sub>t</sub>, m),  y<sub>t</sub> = z<sub>t</sub> - h(x<sub>t</sub>, m),  S<sub>t</sub> = H<sub>t</sub>P<sub>t</sub>H<sub>t</sub><sup>T</sup> + R<sub>t</sub>, K<sub>t</sub> = P<sub>t</sub>H<sub>t</sub><sup>T</sup>S<sub>t</sub><sup>-1</sup>, x<sub>t</sub> = x<sub>t</sub> + K<sub>t</sub>y<sub>t</sub>, P<sub>t</sub> = (I - K<sub>t</sub>H<sub>t</sub>)P<sub>t</sub>, where z<sub>t</sub> is the measurement, m is the map, y<sub>t</sub> is the innovation, S<sub>t</sub> is the innovation covariance, H<sub>t</sub> is the Jacobian of h with respect to x, R<sub>t</sub> is the measurement noise covariance, and K<sub>t</sub> is the Kalman gain.

**Practical Examples (Python/ROS code):**

*   **Simple Obstacle Avoidance (Python):**

```python
import rospy
from geometry_msgs.msg import Twist
from sensor_msgs.msg import LaserScan

def callback(msg):
    # Get the distances from the laser scan
    front = msg.ranges[359]
    left = msg.ranges[89]
    right = msg.ranges[269]

    move = Twist()

    # Obstacle avoidance logic
    if front < 1.0 or left < 0.5 or right < 0.5:
        move.linear.x = 0.0
        move.angular.z = 0.5  # Turn to avoid
    else:
        move.linear.x = 0.2 # Go straight
        move.angular.z = 0.0

    pub.publish(move)

rospy.init_node('obstacle_avoidance')
pub = rospy.Publisher('/cmd_vel', Twist, queue_size=10)
sub = rospy.Subscriber('/scan', LaserScan, callback)

rospy.spin()
```

*   **K-Means Clustering for Object Recognition (Python with OpenCV):**

```python
import cv2
import numpy as np

# Load an image
image = cv2.imread('objects.jpg')
image = cv2.resize(image, (400, 300))
pixel_values = image.reshape((-1, 3))
pixel_values = np.float32(pixel_values)

# Define K-Means parameters
k = 3 # Number of clusters (objects)
criteria = (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 100, 0.2)

# Apply K-Means
_, labels, centers = cv2.kmeans(pixel_values, k, None, criteria, 10, cv2.KMEANS_RANDOM_CENTERS)

# Convert back to image
centers = np.uint8(centers)
segmented_image = centers[labels.flatten()]
segmented_image = segmented_image.reshape(image.shape)

# Show the original and segmented images
cv2.imshow('Original Image', image)
cv2.imshow('Segmented Image', segmented_image)
cv2.waitKey(0)
cv2.destroyAllWindows()
```

*   **Basic Path Planning using A* (Python):**

```python
import heapq

def a_star(grid, start, goal):
    # Grid: 2D array where 0 is free space and 1 is an obstacle
    # Start: (row, col) tuple
    # Goal: (row, col) tuple

    rows, cols = len(grid), len(grid[0])

    def heuristic(a, b): # Manhattan distance
        return abs(a[0] - b[0]) + abs(a[1] - b[1])

    def get_neighbors(node):
        neighbors = []
        for i, j in [(0, 1), (0, -1), (1, 0), (-1, 0)]:
            row, col = node[0] + i, node[1] + j
            if 0 <= row < rows and 0 <= col < cols and grid[row][col] == 0:
                neighbors.append((row, col))
        return neighbors

    open_set = [(0, start)] # (f_score, node)
    came_from = {}
    g_score = {start: 0}
    f_score = {start: heuristic(start, goal)}

    while open_set:
        current_f_score, current_node = heapq.heappop(open_set)

        if current_node == goal:
            path = []
            while current_node in came_from:
                path.append(current_node)
                current_node = came_from[current_node]
            path.append(start)
            path.reverse()
            return path

        for neighbor in get_neighbors(current_node):
            tentative_g_score = g_score[current_node] + 1 # Cost of moving to neighbor

            if neighbor not in g_score or tentative_g_score < g_score[neighbor]:
                came_from[neighbor] = current_node
                g_score[neighbor] = tentative_g_score
                f_score[neighbor] = tentative_g_score + heuristic(neighbor, goal)
                heapq.heappush(open_set, (f_score[neighbor], neighbor))

    return None # No path found

# Example usage:
grid = [
    [0, 0, 0, 0, 0],
    [0, 1, 1, 1, 0],
    [0, 0, 0, 0, 0],
    [0, 1, 1, 1, 0],
    [0, 0, 0, 0, 0]
]
start = (0, 0)
goal = (4, 4)

path = a_star(grid, start, goal)
print(path)
```

**Hands-on Lab (Step-by-Step):**

**Lab: Implementing a Q-Learning Agent for a Simple Grid World**

**Objective:**  Implement a Q-learning agent to navigate a simple grid world environment and reach a goal.

**Materials:**

*   Python 3
*   NumPy

**Steps:**

1.  **Define the Environment:** Create a simple grid world environment. Represent the grid as a 2D array. Designate a start state, a goal state, and possible obstacles. Assign rewards for reaching the goal and penalties for hitting obstacles.

```python
import numpy as np

# Define the grid world
grid_world = np.array([
    [0, 0, 0, 0],
    [0, 1, 0, 0],
    [0, 0, 0, 0],
    [0, 0, 1, 2]  # 2 is the goal
])

# Define actions (0: up, 1: down, 2: left, 3: right)
actions = [0, 1, 2, 3]

# Define rewards
reward_goal = 10
reward_obstacle = -10
reward_step = -1
```

2.  **Implement the Q-Table:** Initialize a Q-table to store the Q-values for each state-action pair.

```python
# Initialize the Q-table
q_table = np.zeros((grid_world.size, len(actions)))
```

3.  **Implement the Q-Learning Algorithm:**  Implement the Q-learning update rule.

```python
# Q-Learning parameters
learning_rate = 0.1
discount_factor = 0.9
epsilon = 0.1 # Exploration rate

def get_state(row, col):
    return row * grid_world.shape[1] + col

def get_row_col(state):
    row = state // grid_world.shape[1]
    col = state % grid_world.shape[1]
    return row, col

def step(state, action):
    row, col = get_row_col(state)
    if action == 0: # Up
        new_row = max(0, row - 1)
        new_col = col
    elif action == 1: # Down
        new_row = min(grid_world.shape[0] - 1, row + 1)
        new_col = col
    elif action == 2: # Left
        new_row = row
        new_col = max(0, col - 1)
    elif action == 3: # Right
        new_row = row
        new_col = min(grid_world.shape[1] - 1, col + 1)

    new_state = get_state(new_row, new_col)

    if grid_world[new_row, new_col] == 2:
        reward = reward_goal
    elif grid_world[new_row, new_col] == 1:
        reward = reward_obstacle
    else:
        reward = reward_step

    return new_state, reward

# Training loop
num_episodes = 1000
start_state = 0 # Top left corner
goal_state = get_state(3,3)

for episode in range(num_episodes):
    state = start_state
    done = False
    while not done:
        # Epsilon-greedy action selection
        if np.random.uniform(0, 1) < epsilon:
            action = np.random.choice(actions) # Explore
        else:
            action = np.argmax(q_table[state, :]) # Exploit

        next_state, reward = step(state, action)

        # Q-Learning update rule
        q_table[state, action] = q_table[state, action] + learning_rate * (
            reward + discount_factor * np.max(q_table[next_state, :]) - q_table[state, action]
        )

        state = next_state

        if state == goal_state:
            done = True

print("Q-table:")
print(q_table)
```

4.  **Train the Agent:** Run the Q-learning algorithm for a certain number of episodes.

5.  **Evaluate the Agent:** Test the trained agent by having it navigate from the start state to the goal state using the learned Q-values.

```python
# Evaluation
state = start_state
path = [get_row_col(state)]
while state != goal_state:
    action = np.argmax(q_table[state, :])
    state, _ = step(state, action)
    path.append(get_row_col(state))

print("Optimal Path:", path)
```

**Project (Hardware + Steps):**

**Project: Autonomous Line Following Robot with PID Control**

**Objective:** Build a robot that can autonomously follow a line using line sensors and PID control.

**Hardware:**

*   Robot chassis (e.g., a differential drive robot base)
*   Two DC motors with encoders
*   Motor driver board (e.g., L298N)
*   Line sensor array (e.g., QTR-8RC)
*   Microcontroller (e.g., Arduino Uno)
*   Power supply (e.g., batteries)
*   Jumper wires
*   Breadboard
*   USB cable for programming

**Software:**

*   Arduino IDE

**Steps:**

1.  **Hardware Setup:** Assemble the robot chassis, connect the motors to the motor driver, and connect the line sensor array and encoders to the microcontroller. Wire the power supply to the robot.

2.  **Sensor Calibration:** Calibrate the line sensor array to determine the black and white thresholds. This involves reading sensor values when the sensor is over a white surface and over a black line.

3.  **Implement Line Detection:** Write code to read the values from the line sensor array and determine the position of the line relative to the center of the robot. This usually involves calculating a weighted average of the sensor readings.

4.  **Implement PID Control:** Implement a PID (Proportional-Integral-Derivative) controller to adjust the robot's steering based on the line position. The PID controller will calculate an error value based on the line position and then adjust the motor speeds to minimize the error.

```arduino
// Define PID parameters
double Kp = 0.1;
double Ki = 0.01;
double Kd = 0.01;

// Variables for PID control
double lastError = 0;
double integral = 0;

// Function to calculate PID output
double calculatePID(double error) {
  // Proportional term
  double proportional = Kp * error;

  // Integral term
  integral += Ki * error;

  // Derivative term
  double derivative = Kd * (error - lastError);

  // Total PID output
  double output = proportional + integral + derivative;

  // Update last error
  lastError = error;

  return output;
}
```

5.  **Motor Control:** Write code to control the speed of the two DC motors based on the output of the PID controller. Ensure that the motor speeds are adjusted proportionally to the PID output.

6.  **Encoder Feedback:** Integrate encoder feedback to improve motor control accuracy and to implement closed-loop speed control. This will help the robot maintain a consistent speed even when encountering varying terrain.

7.  **Testing and Tuning:** Test the robot on a line and tune the PID parameters (Kp, Ki, Kd) to achieve stable and accurate line following.  This may require iterative adjustments.

8.  **Enhancements:**
    *   Add obstacle avoidance using ultrasonic sensors.
    *   Implement speed control using the encoders.
    *   Develop a more sophisticated line detection algorithm.

**Quiz with Answers:**

**1. What is Reinforcement Learning and how does it differ from Supervised Learning?**

*   **Answer:** Reinforcement learning is a type of machine learning where an agent learns to make decisions in an environment to maximize a reward. Unlike supervised learning, it doesn't require labeled data but learns through trial and error.

**2. Explain the purpose of the A* algorithm in path planning.**

*   **Answer:** A* is a pathfinding algorithm that finds the shortest path between two points in a graph or grid. It uses a heuristic function to estimate the cost from a given node to the goal, allowing it to efficiently explore the search space.

**3. What is SLAM and why is it important for autonomous robots?**

*   **Answer:** SLAM (Simultaneous Localization and Mapping) is the process of building a map of an unknown environment while simultaneously localizing the robot within that map. It is crucial for autonomous robots as it allows them to navigate and operate in unfamiliar environments.

**4. What are the main components of a PID controller and how do they contribute to control performance?**

*   **Answer:** The main components of a PID controller are Proportional (P), Integral (I), and Derivative (D). The proportional term responds to the current error, the integral term accumulates past errors to eliminate steady-state errors, and the derivative term predicts future errors based on the rate of change of the error. Together, they contribute to achieving stable and accurate control.

**5. What is the purpose of the Robot Operating System (ROS)?**

*   **Answer:** ROS (Robot Operating System) is a flexible framework for writing robot software. It provides tools and libraries for hardware abstraction, device drivers, communication between processes, and more, allowing developers to focus on higher-level robotics tasks.
```