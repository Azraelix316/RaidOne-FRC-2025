## Common information

You should know these please

## FRC Glossary From the Website

https://docs.wpilib.org/en/stable/docs/software/frc-glossary.html

## Common Acronyms


1) MM – Motion Magic: A closed-loop control mode in the Talon SRX or Falcon 500 motor controllers, used for smooth, precise movement to a target position.

2) CCW/CW – Counter-clockwise/Clockwise: Describes the direction of rotation (typically used for motors, actuators, or wheels).

3) PID – Proportional-Integral-Derivative: A type of closed-loop control used to correct errors between the desired position or speed and the actual position or speed.

4) PWM – Pulse Width Modulation: A method of controlling the speed of motors by varying the width of electrical pulses.

4) (D)IO – (Digital) Input/Output: A set of ports on the robot used for digital signals, such as reading switches or sending digital signals to a device.

5) CTRE – Cross the Road Electronics: FRC electronics manufacturer, main motors used are a kraken or a falcon (both are talonFX in code but if someone references those motors, you should know they're from this company).

6) SparkMAX/Neo - Not the person Neo, but the motor neo, we're mostly using neo 550s. Also another type of motor from a differnt company.

7) IMU – Inertial Measurement Unit: A sensor used to measure the robot's orientation, often used for autonomous navigation. (Gyro)

8) API – Application Programming Interface: A set of routines and protocols for building software and interacting with hardware or software libraries.

9) LL - Limelight: A camera used to detect objects and targets in order to help the robot know its position or the position of what is around it.

## Types of Information 

1) Open-Loop Control -->
  
   Definition: Control where the output (e.g., motor speed) is set without feedback or correction. Commonly used in simpler control systems where precise accuracy isn’t crucial. (We will mostly use DutyCycle for this)
    
2) Closed-Loop Control

  Definition: A control system where feedback (e.g., sensor data) is used to adjust the system's behavior to maintain a desired state. (We will mostly use motion magic for this)

  Example: Using a PID controller to adjust motor speed based on encoder feedback.

3) Chassis

  Definition: The structural framework of the robot, including the base and often the drivetrain. It houses all of the robot’s components.

4) Deadband

   Definition: The range of values within which no action is taken, used to prevent oscillation or jitter when the error is within a small tolerance.

5) Degrees of Freedom (DoF)

    Definition: The number of ways a robot can move. Each movement (up/down, left/right, turning) counts as one degree of freedom. For example, a robot arm with 6      DoF can move in three directions (forward/backward, left/right, up/down) and also rotate in three ways (turning, tilting, twisting). More DoF allow the robot       to do more complex tasks and be more flexible in how it moves.

