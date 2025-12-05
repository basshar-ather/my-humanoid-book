```markdown

---
id: motion-control
title: Motion Control
sidebar_label: Motion Control
---


# Motion Control

**Learning Outcomes:**

*   Understand the fundamental principles of motion control in physical AI systems.
*   Implement basic motion control algorithms for robotic actuators.
*   Analyze the performance of different motion control strategies.
*   Apply motion control techniques to real-world humanoid robotics applications.

**Overview:**

Motion control is a critical aspect of Physical AI and Humanoid Robotics, enabling robots to interact with their environment and perform complex tasks. This chapter provides a comprehensive introduction to motion control, covering key concepts such as feedback control, PID control, trajectory planning, and force control. We will explore the theoretical foundations of these concepts and demonstrate their practical application through Python and ROS examples, concluding with a hands-on lab and project to solidify your understanding.

**Key Concepts:**

*   **Open-loop control:** Controlling a system without feedback.
*   **Closed-loop (feedback) control:** Using sensor feedback to adjust the control signal.
*   **Proportional (P) control:** Adjusting the control signal proportionally to the error.
*   **Integral (I) control:** Eliminating steady-state errors by accumulating the error over time.
*   **Derivative (D) control:** Damping oscillations by responding to the rate of change of the error.
*   **PID control:** Combining proportional, integral, and derivative control actions.
*   **Trajectory planning:** Generating a sequence of desired positions, velocities, and accelerations for the robot.
*   **Force control:** Controlling the forces exerted by the robot on its environment.
*   **Actuators:** Devices that convert electrical signals into physical motion (e.g., motors, servos).
*   **Sensors:** Devices that measure physical quantities (e.g., position, velocity, force).

**Theory:**

**1. Open-Loop Control:**

In open-loop control, the control signal *u(t)* is determined solely by the desired input *r(t)*, without any feedback from the system's output *y(t)*. This approach is simple to implement but susceptible to disturbances and inaccuracies.

*Equation:*

*   *u(t) = K * r(t)*

Where *K* is a gain.

**2. Closed-Loop Control (Feedback Control):**

Closed-loop control utilizes feedback to compare the actual output *y(t)* with the desired input *r(t)*, generating an error signal *e(t)* that is used to adjust the control signal *u(t)*.

*Equations:*

*   *e(t) = r(t) - y(t)*
*   *u(t) = f(e(t))*

Where *f* is a control law.

**3. Proportional (P) Control:**

P control adjusts the control signal proportionally to the error.

*Equation:*

*   *u(t) = Kp * e(t)*

Where *Kp* is the proportional gain.

**4. Integral (I) Control:**

I control eliminates steady-state errors by accumulating the error over time.

*Equation:*

*   *u(t) = Ki * ∫ e(τ) dτ*

Where *Ki* is the integral gain.

**5. Derivative (D) Control:**

D control dampens oscillations by responding to the rate of change of the error.

*Equation:*

*   *u(t) = Kd * de(t)/dt*

Where *Kd* is the derivative gain.

**6. PID Control:**

PID control combines proportional, integral, and derivative control actions for improved performance.

*Equation:*

*   *u(t) = Kp * e(t) + Ki * ∫ e(τ) dτ + Kd * de(t)/dt*

**7. Trajectory Planning:**

A common trajectory planning method is using polynomial interpolation.  For example, a cubic polynomial can be used to define a smooth trajectory:

*Equation:*
*   *q(t) = a*t^3 + b*t^2 + c*t + d*

Where *q(t)* is the position at time *t*, and *a*, *b*, *c*, and *d* are coefficients determined by boundary conditions (e.g., initial and final position, velocity).

**Practical Examples:**

**1. Python PID Control Example:**

```python
import time

class PIDController:
    def __init__(self, Kp, Ki, Kd):
        self.Kp = Kp
        self.Ki = Ki
        self.Kd = Kd
        self.prev_error = 0
        self.integral = 0

    def compute(self, setpoint, current_value):
        error = setpoint - current_value
        self.integral += error
        derivative = error - self.prev_error
        output = self.Kp * error + self.Ki * self.integral + self.Kd * derivative
        self.prev_error = error
        return output

# Example Usage
pid = PIDController(Kp=0.1, Ki=0.01, Kd=0.01)
setpoint = 100
current_value = 0

for _ in range(100):
    output = pid.compute(setpoint, current_value)
    current_value += output  # Simulate actuator response
    print(f"Current Value: {current_value}, Output: {output}")
    time.sleep(0.01)
```

**2. ROS (Python) Servo Control Example (Assuming a simple simulated servo):**

```python
import rospy
from std_msgs.msg import Float64

class ServoController:
    def __init__(self):
        rospy.init_node('servo_controller', anonymous=True)
        self.servo_pub = rospy.Publisher('/servo_position_controller/command', Float64, queue_size=10)
        self.rate = rospy.Rate(10) # 10 Hz

    def run(self):
        while not rospy.is_shutdown():
            desired_position = 1.0 # Example: Move to 1 radian
            self.servo_pub.publish(Float64(desired_position))
            self.rate.sleep()

if __name__ == '__main__':
    try:
        controller = ServoController()
        controller.run()
    except rospy.ROSInterruptException:
        pass
```

*(Note:  This ROS example assumes a simulated servo joint.  You will need to adapt it to your specific robot and ROS environment.)*

**Hands-on Lab: PID Control Simulation**

**Objective:** Simulate a simple robotic joint and implement a PID controller to control its position.

**Materials:**

*   Python 3.x
*   `matplotlib` library (for plotting)

**Steps:**

1.  **Create a Simulation:** Write a Python function that simulates a simple robotic joint. The joint's position should change based on the applied torque (control signal).  Include some damping (friction) and inertia to make it more realistic.  For example:

```python
def simulate_joint(current_position, torque, dt, damping=0.1, inertia=0.05):
    """Simulates a simple robotic joint.

    Args:
        current_position: The current position of the joint (in radians).
        torque: The torque applied to the joint (in Nm).
        dt: Time step (in seconds).
        damping: Damping coefficient (friction).
        inertia: Inertia of the joint.

    Returns:
        The new position of the joint after the time step.
    """
    acceleration = (torque - damping * (current_position)) / inertia #Simplified physics equation
    new_position = current_position + acceleration * dt #Simplified integration for position
    return new_position
```

2.  **Implement PID Control:** Use the PIDController class from the previous example.

3.  **Test the Controller:**  Set a desired position (setpoint) for the joint.  Run the simulation for a set number of iterations.  Plot the actual joint position over time.  Tune the PID gains (Kp, Ki, Kd) to achieve good performance (fast response, minimal overshoot, zero steady-state error).

4.  **Experiment with different PID gains:** Observe how changing Kp, Ki, and Kd affects the system response.  Document your findings.  What happens if you increase Kp too much?  What happens if you set Ki to zero?

5. **Add noise:** Add random noise to your simulated sensor readings. How does this impact your PID controller's performance?  How can you adjust your PID parameters to compensate?

**Project: Controlling a Servo Motor with PID**

**Objective:** Implement a PID controller to control the position of a real servo motor using an Arduino microcontroller.

**Hardware:**

*   Arduino Uno (or similar)
*   Servo motor (e.g., SG90)
*   Potentiometer (for position feedback)
*   Breadboard and connecting wires

**Software:**

*   Arduino IDE

**Steps:**

1.  **Hardware Setup:**
    *   Connect the servo motor to the Arduino.  The signal wire should be connected to a PWM pin (e.g., pin 9).
    *   Connect the potentiometer to the Arduino.  Connect the two outer pins to 5V and GND, and the center pin (wiper) to an analog input pin (e.g., A0).

2.  **Arduino Code:**

```arduino
#include <Servo.h>

Servo myservo;  // create servo object to control a servo
int potpin = A0;  // analog pin used to connect the potentiometer
int servoPin = 9; // Servo motor pin

// PID Parameters
double Kp = 2.0;
double Ki = 0.01;
double Kd = 0.5;

double setpoint = 90; // Desired servo position (degrees)
double integral = 0;
double previous_error = 0;

void setup() {
  myservo.attach(servoPin);  // attaches the servo on pin 9 to the servo object
  Serial.begin(9600);
}

void loop() {
  // Read the potentiometer value (0-1023) and map it to servo position (0-180)
  int sensorValue = analogRead(potpin);
  double current_position = map(sensorValue, 0, 1023, 0, 180);

  // PID Calculation
  double error = setpoint - current_position;
  integral += error;
  double derivative = error - previous_error;
  double output = Kp * error + Ki * integral + Kd * derivative;
  previous_error = error;

  // Limit the output to avoid exceeding servo limits
  output = constrain(output, -90, 90); //Adjust limits as needed for your servo and setup

  // Move the servo
  myservo.write(setpoint + output); // Add output to the setpoint to create feedback

  Serial.print("Setpoint: ");
  Serial.print(setpoint);
  Serial.print("  Current Position: ");
  Serial.print(current_position);
  Serial.print("  Output: ");
  Serial.println(output);

  delay(10); // Delay for stability
}
```

3.  **Upload Code:** Upload the Arduino code to your Arduino board.

4.  **Tune PID Gains:**  Adjust the Kp, Ki, and Kd values in the code until the servo smoothly reaches the desired position without excessive oscillations.  Use the Serial Monitor in the Arduino IDE to monitor the current position, setpoint, and output values.

5.  **Experiment:**  Change the setpoint and observe how the servo responds. Try adding disturbances (e.g., gently pushing the servo arm) and see how the controller compensates.

**Quiz:**

1.  What are the three components of a PID controller?
    a) Proportional, Integral, Derivative
    b) Position, Inertia, Damping
    c) Power, Input, Data
    d) Potential, Inductance, Delay

2.  What is the purpose of integral control in a PID controller?
    a) To speed up the response time.
    b) To eliminate steady-state error.
    c) To dampen oscillations.
    d) To increase stability.

3.  In open-loop control, what is the primary disadvantage?
    a) Requires complex calculations.
    b) Sensitive to disturbances and inaccuracies.
    c) Limited range of operation.
    d) High power consumption.

4.  What type of control uses sensor feedback to adjust the control signal?
    a) Open-loop control
    b) Feedforward control
    c) Closed-loop control
    d) Manual control

5. What does the derivative term in a PID controller primarily address?
    a) Steady-state error
    b) Overshoot and oscillations
    c) Response time
    d) Accuracy of setpoint

**Answers:**

1.  a) Proportional, Integral, Derivative
2.  b) To eliminate steady-state error.
3.  b) Sensitive to disturbances and inaccuracies.
4.  c) Closed-loop control
5.  b) Overshoot and oscillations
```