# Day 2 Notes

## What I Built

Implemented a simaple proportional motion controler in ROS2.

System pipeline:

target position 
    -> 
control loop
    ->
velocity command
    ->
position update
---

## Key Concepts Learned

### Feedback Control

The controller updates the system state based on current error.

### Sampling Time

Large dt can cause unstable discrete-time behavior.

### Gain Turing

#### Kp 
Higher Kp increasing convergence speed but may reduce stablity.

Higer Kp
- Advantage
    - converge faster
    - disturbance rejection more strong
    - tracking closely
- Disadvantage Shortcoming
    - overshoot
    - oscillation
    - sensitive to noise
    - actuator saturation
    - energy consumption increase

Lower Kp
- Advantage
    - smoother
    - rubost to noise
    - not sensitive to timing
    - friendly to actuator
- Disadvantage Shortcoming
    - converge slow
    - disturbance recovery weakness
    - tracking error bigger
    - steady-state error obviously

---

## Experiments

### Experiment 1

kp = 1.0

Observation:
    slow convergence

### Experiment 2

kp = 20.0

Observation:
    aggressive response

---

### Experoment3

dt = 1.0

Observation:
    large state jumps
    potential instability

---

## Engineer Insights

Real Systems have actuator saturation.

Control System are constrained by timing and hardware limitations.

## Problems Encountered

### Problem

ROS2 build failure due to conda python confilct.

### Solution

Disable conda auto activation.

---

### Next Steps

- implement FK
- use Eigen for matrix operations
- start robot arm kinematics module