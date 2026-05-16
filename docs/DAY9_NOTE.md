# Day9 Notes — Cartesian Trajectory Generation

## What I Built

Today I implemented Cartesian trajectory generation for the PUMA560 end-effector.

Implemented trajectory generation methods:

- Linear time scaling
- Cubic time scaling
- Quintic time scaling

The trajectory generator computes:

- desired position
- desired velocity
- timestamp
- trajectory points exported to CSV

I also visualized:

- 3D Cartesian trajectory
- trajectory speed profile

Generated files:

```text
trajectory_points.csv
cartesian_trajectory_3d.png
trajectory_speed_profile.png
```

---

## Current Trajectory Setup

### Start Position

```text
[-0.14909, 0.92112, 0.02032]
```

### Target Position

```text
[0.05091, 0.77112, 0.17032]
```

This corresponds to a Cartesian displacement:

```text
[0.20, -0.15, 0.15]
```

The generated trajectory moves the end-effector from the start point to the target point along a straight Cartesian line.

---

## Path vs Trajectory

### Path

A path only describes the geometric route.

Example:

```text
start_position → target_position
```

It answers:

```text
Where should the robot move?
```

### Trajectory

A trajectory adds time information to the path.

It answers:

```text
Where should the robot be at each time?
How fast should it move?
What acceleration should it have?
```

So:

```text
path = geometry
trajectory = geometry + time
```

For robot control, trajectory is more useful than path because the controller needs time-indexed references.

---

## Cartesian Line Trajectory

The generated Cartesian trajectory has the form:

```text
p(t) = p_start + s(t) * (p_target - p_start)
```

Where:

```text
p_start  = start position
p_target = target position
s(t)     = time scaling function
```

The geometric path is a straight line.

The time scaling function determines how fast the end-effector moves along that line.

---

## Linear Time Scaling

Linear time scaling:

```text
s(τ) = τ
```

where:

```text
τ = t / T
```

Properties:

```text
s(0) = 0
s(1) = 1
```

But velocity is not zero at the start and end.

### Characteristics

- Simple
- Constant speed along the path
- Not smooth at start and end
- Can cause velocity discontinuity if directly executed on a real robot

Linear scaling is useful for simple visualization and debugging, but it is usually not ideal for real robot execution.

---

## Cubic Time Scaling

Cubic time scaling:

```text
s(τ) = 3τ² - 2τ³
```

It satisfies:

```text
s(0) = 0
s(1) = 1
s'(0) = 0
s'(1) = 0
```

### Meaning

The trajectory starts and ends with zero velocity.

### Characteristics

- Smoother than linear scaling
- Zero velocity at start and end
- Acceleration is not necessarily zero at start and end

Cubic time scaling is useful for simple point-to-point smooth motion.

---

## Quintic Time Scaling

Quintic time scaling:

```text
s(τ) = 10τ³ - 15τ⁴ + 6τ⁵
```

It satisfies:

```text
s(0) = 0
s(1) = 1

s'(0) = 0
s'(1) = 0

s''(0) = 0
s''(1) = 0
```

### Meaning

The trajectory starts and ends with:

```text
zero velocity
zero acceleration
```

### Characteristics

- Smoother than cubic
- Better for robot motion
- More suitable for trajectory tracking
- Reduces abrupt acceleration at the start and end

In this project, quintic time scaling is used as the default trajectory generation method.

---

## Why the Coefficients Are Not Arbitrary

The coefficients in cubic and quintic time scaling are not chosen randomly.

They are derived from boundary conditions.

For cubic:

```text
s(0) = 0
s(1) = 1
s'(0) = 0
s'(1) = 0
```

Solving these constraints gives:

```text
s(τ) = 3τ² - 2τ³
```

For quintic:

```text
s(0) = 0
s(1) = 1
s'(0) = 0
s'(1) = 0
s''(0) = 0
s''(1) = 0
```

Solving these constraints gives:

```text
s(τ) = 10τ³ - 15τ⁴ + 6τ⁵
```

Therefore, the coefficients are determined by desired boundary conditions, not simply because their sum equals 1.

---

## Velocity Computation

The end-effector velocity is computed from:

```text
p(t) = p_start + s(t) * displacement
```

where:

```text
displacement = p_target - p_start
```

Taking derivative:

```text
p_dot(t) = s_dot(t) * displacement
```

Since:

```text
τ = t / T
```

then:

```text
s_dot(t) = ds/dτ * 1/T
```

For quintic:

```text
s(τ) = 10τ³ - 15τ⁴ + 6τ⁵
```

The derivative is:

```text
ds/dτ = 30τ² - 60τ³ + 30τ⁴
```

Therefore:

```text
p_dot(t) = (ds/dτ / T) * displacement
```

This gives an analytical velocity instead of using finite difference.

---

## Experimental Results

The generated trajectory starts at:

```text
[-0.14909, 0.92112, 0.02032]
```

and ends at:

```text
[0.05091, 0.77112, 0.17032]
```

The exported CSV contains:

```text
time
x, y, z
vx, vy, vz
```

The trajectory visualization shows a straight Cartesian path from start to target.

The speed profile shows:

```text
speed starts near 0
speed increases smoothly
speed reaches maximum near the middle of the motion
speed decreases smoothly
speed returns to 0 at the end
```

This matches the expected behavior of quintic time scaling.

---

## Engineering Usage

In real robot systems, the choice of trajectory type depends on the task.

### Linear Scaling

Used for:

```text
debugging
simple interpolation
visualization
```

Not ideal for real execution because velocity changes abruptly at boundaries.

### Cubic Polynomial

Used for:

```text
basic point-to-point smooth motion
zero start/end velocity requirement
```

### Quintic Polynomial

Used for:

```text
smoother point-to-point motion
zero start/end velocity and acceleration
trajectory tracking
robot control demos
```

### Trapezoidal / S-Curve Profiles

Often used in industrial robot controllers.

They consider:

```text
maximum velocity
maximum acceleration
maximum jerk
```

S-curve profiles are especially useful when smooth acceleration and reduced mechanical shock are required.

### Trajectory Optimization

Used when the robot must satisfy more constraints:

```text
collision avoidance
joint limits
velocity limits
acceleration limits
torque limits
smoothness cost
dynamic feasibility
```

Examples include:

```text
TrajOpt
CHOMP
minimum-jerk optimization
MPC-based trajectory optimization
```

---

## Current Project Choice

For this project, quintic time scaling is a good default.

Reason:

```text
The goal is to generate a smooth Cartesian trajectory for IK tracking.
Quintic time scaling gives zero velocity and zero acceleration at the start and end.
This makes the generated trajectory more suitable for later tracking experiments.
```

The current project does not yet handle:

```text
obstacle avoidance
joint velocity limits
joint acceleration limits
torque limits
collision constraints
```

These are future extensions.

---

## Relationship to IK Trajectory Tracking

Day9 only generates desired Cartesian waypoints.

Day10 will use these waypoints for IK trajectory tracking.

The next step is:

```text
for each waypoint:
    use previous q_solution as IK initial guess
    solve position IK
    compute actual end-effector position
    record tracking error
```

The generated trajectory will be used as the desired trajectory.

The IK solver will try to make the actual end-effector position follow it.

---

## Important Insights

### 1. Trajectory generation is not just interpolation

A trajectory must consider time, velocity, and smoothness.

### 2. Time scaling controls motion profile

The same straight path can produce different velocity profiles depending on the chosen time scaling function.

### 3. Quintic scaling is smoother than cubic

Quintic scaling ensures both velocity and acceleration are zero at the start and end.

### 4. CSV export is important for debugging

Exporting trajectory data makes it easier to inspect, plot, and later feed into tracking experiments.

### 5. Visualization is part of engineering validation

The trajectory plot verifies the geometric path.

The speed profile verifies the time scaling behavior.

---

## Interview High-Frequency Points

### What is the difference between path and trajectory?

A path describes only the geometric route. A trajectory adds time information and describes position, velocity, and possibly acceleration at each time.

### Why use time scaling?

Time scaling controls how the robot moves along a geometric path. It can make the motion start and stop smoothly.

### Why is quintic time scaling smoother than cubic?

Cubic time scaling ensures zero velocity at the start and end. Quintic time scaling ensures both zero velocity and zero acceleration at the start and end.

### Why not directly execute a linear path?

A linear path without smooth time scaling may have velocity or acceleration discontinuities, which can cause vibration, tracking error, or unsafe motion on real robots.

### How is Cartesian velocity computed?

Given:

```text
p(t) = p_start + s(t)(p_target - p_start)
```

The velocity is:

```text
p_dot(t) = s_dot(t)(p_target - p_start)
```

where `s_dot(t)` is the derivative of the time scaling function.

### What trajectory type is commonly used in engineering?

Industrial robot systems often use trapezoidal velocity profiles, S-curve profiles, polynomial interpolation, or trajectory optimization depending on the task. For smooth point-to-point interpolation, quintic polynomial trajectories are commonly used.

---

## Current Status

Completed:

```text
trajectory_generator.hpp
trajectory_generator.cpp
linear time scaling
cubic time scaling
quintic time scaling
analytical velocity computation
trajectory_points.csv export
3D trajectory visualization
speed profile visualization
```

The project now supports generating smooth Cartesian trajectories for the PUMA560 end-effector.

---

## Next Steps

- Use generated trajectory waypoints for IK trajectory tracking.
- Record desired and actual end-effector positions.
- Export tracking error to CSV.
- Plot desired vs actual trajectory.
- Plot tracking error over time.
- Later integrate trajectory tracking into ROS2 nodes.
