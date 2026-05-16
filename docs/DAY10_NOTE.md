# Day10 Notes — IK Trajectory Tracking and Joint Trajectory Analysis

## What I Built

Today I implemented IK-based Cartesian trajectory tracking for the PUMA560 manipulator.

Completed:

- Used the Day9 Cartesian trajectory as the desired end-effector trajectory.
- Tracked each waypoint using DLS-based numerical IK.
- Used the previous waypoint's IK solution as the initial guess for the next waypoint.
- Exported desired and actual end-effector trajectories.
- Computed tracking error over time.
- Plotted:
  - Desired vs actual Cartesian trajectory
  - IK trajectory tracking error
  - Joint positions
  - Joint velocities
  - Joint accelerations

Generated files:

```text
tracking_result.csv
desired_vs_actual_trajectory.png
tracking_error_plot.png
joint_positions.png
joint_velocities.png
joint_accelerations.png
```

---

## Core Idea

Day9 generated a desired Cartesian trajectory:

```text
p_desired(t)
```

Day10 uses IK to compute a joint configuration for each desired waypoint:

```text
q(t) = IK(p_desired(t))
```

For each waypoint:

```text
1. target_position = waypoint.position
2. solvePositionIK(previous_q, target_position)
3. update previous_q = q_solution
4. compute actual_position = FK(q_solution)
5. tracking_error = ||target_position - actual_position||
```

The most important implementation detail is:

```text
Use the previous waypoint's q_solution as the next waypoint's initial q.
```

This helps maintain joint continuity and reduces the chance of IK solution jumps.

---

## IK Trajectory Tracking Procedure

The tracking loop is:

```cpp
q_current = q_initial;

for each waypoint in trajectory:
    result = solvePositionIK(
        robot,
        q_current,
        waypoint.position,
        options
    );

    q_current = result.q_solution;

    actual_position = robot.endEffectorPosition(q_current);

    tracking_error = (waypoint.position - actual_position).norm();

    record desired_position, actual_position, q_solution, tracking_error;
```

This converts a Cartesian trajectory into a sequence of joint configurations.

---

## Tracking Result

The generated Cartesian trajectory contains:

```text
101 waypoints
```

Tracking result:

```text
IK success rate: 101 / 101
Mean tracking error: approximately 7.3e-05 m
Max tracking error: approximately 9.84e-05 m
Min tracking error: 0 m
Max IK iterations: 6
Mean IK iterations: approximately 4.73
```

The desired and actual Cartesian trajectories almost overlap in the 3D plot.

The tracking error remains below:

```text
1e-4 m
```

for all waypoints.

This shows that the DLS-based position IK solver can accurately track the generated Cartesian trajectory.

---

## Desired vs Actual Cartesian Trajectory

The 3D trajectory plot shows that:

```text
desired trajectory ≈ actual trajectory
```

Because the tracking error is below `1e-4 m`, the desired and actual paths visually overlap.

This is expected and indicates successful position-level IK tracking.

---

## Tracking Error Analysis

The tracking error plot shows small fluctuations around the IK tolerance.

The error is not perfectly smooth because:

```text
1. Each waypoint is solved as a separate IK problem.
2. The IK solver stops once the error is below the tolerance.
3. Different waypoints require different numbers of IK iterations.
4. DLS, step size, and dq clamp affect the final residual error.
```

The error remains small enough for the current kinematics-level tracking demo.

---

## Why Use Previous q as Warm Start?

IK can have multiple valid solutions.

For a 6-DOF manipulator, different configurations may reach the same or similar end-effector position.

Examples:

```text
elbow-up solution
elbow-down solution
wrist-flip solution
```

If each waypoint starts from the same initial q, IK may jump between different solution branches.

Using the previous waypoint's solution as the next initial guess helps:

```text
maintain joint continuity
reduce IK iterations
avoid solution jumps
make the joint trajectory smoother
```

This is an important engineering practice.

---

## Joint Trajectory Analysis

Although the Cartesian tracking error is small, real robots execute joint commands.

Therefore, I analyzed the generated joint trajectory:

```text
q(t)
q_dot(t)
q_ddot(t)
```

This helps check whether the trajectory is physically executable.

---

## Joint Position Analysis

The joint position plot shows:

```text
q1, q2, q3, and q5 vary smoothly
q4 and q6 remain close to zero
no obvious IK solution jumps
no sudden discontinuities
```

This indicates that using previous q as the warm start worked well.

The IK solution stays on a continuous branch.

---

## Joint Velocity Analysis

The joint velocity plot shows:

```text
joint velocities are mostly smooth
q3 has the largest velocity magnitude
q2 also contributes significantly
q4 and q6 are almost inactive
```

This means the Cartesian motion is mainly achieved by joints 2 and 3, with some contribution from joints 1 and 5.

The joint velocity profile is acceptable for the current kinematics-level demo.

However, in real robot execution, the maximum joint velocity should be compared against the hardware velocity limits.

---

## Joint Acceleration Analysis

The joint acceleration plot shows local peaks near the beginning of the motion, especially for:

```text
q2_ddot
q3_ddot
```

This means that although the Cartesian trajectory is smooth, the mapped joint-space trajectory still contains local acceleration peaks.

This is an important engineering observation.

---

## Why Can Joint Acceleration Have Peaks?

### 1. Cartesian smoothness does not guarantee joint-space smoothness

The Day9 trajectory is smooth in Cartesian space:

```text
p(t) = p_start + s(t)(p_target - p_start)
```

But the IK mapping is nonlinear:

```text
q(t) = IK(p(t))
```

Therefore, even if `p(t)` is smooth, `q(t)` may have local velocity or acceleration variations.

### 2. IK is solved waypoint by waypoint

The current method solves:

```text
IK(p_1), IK(p_2), ..., IK(p_N)
```

Each waypoint is solved independently, only warm-started by the previous solution.

The solver minimizes position error, but it does not explicitly optimize:

```text
joint velocity smoothness
joint acceleration smoothness
minimum jerk
torque limits
energy
distance from singularity
```

Therefore, the resulting joint acceleration may not be optimal.

### 3. q2 and q3 carry most of the motion

From the joint plots:

```text
q3 changes the most
q2 also changes significantly
q1 and q5 contribute less
q4 and q6 are nearly unchanged
```

So q2 and q3 naturally show larger velocity and acceleration.

### 4. Numerical differentiation amplifies local variations

Joint acceleration was computed using finite differences:

```text
q_dot  ≈ dq / dt
q_ddot ≈ dq_dot / dt
```

Finite difference can amplify local variations, so acceleration plots are usually less smooth than position and velocity plots.

---

## Engineering Interpretation

The current trajectory is acceptable for kinematics-level validation:

```text
Cartesian tracking error is small
joint positions are continuous
joint velocities are mostly smooth
no obvious IK jump is observed
```

However, the joint acceleration peaks indicate that the trajectory is not yet fully optimized for real robot execution.

For real hardware, additional checks are needed:

```text
joint velocity limits
joint acceleration limits
torque limits
jerk limits
controller tracking performance
singularity margin
collision constraints
```

---

## Important Engineering Insight

A small Cartesian tracking error does not automatically mean the trajectory is safe or executable on a real robot.

A complete trajectory evaluation should also include:

```text
joint position continuity
joint velocity limits
joint acceleration limits
joint jerk
joint limits
singularity / condition number
controller feasibility
```

This is one of the most important lessons from Day10.

---

## Possible Improvements

### 1. Increase trajectory duration

If the trajectory duration increases:

```text
T becomes larger
```

then velocity and acceleration usually decrease.

For the same displacement:

```text
velocity scales approximately with 1/T
acceleration scales approximately with 1/T²
```

This is the simplest way to reduce acceleration peaks.

### 2. Decrease waypoint interval dt

Using a smaller `dt` gives more waypoints and can make tracking smoother.

Example:

```text
dt = 0.05  → 101 points for 5 seconds
dt = 0.02  → 251 points for 5 seconds
```

This increases computation cost but can improve numerical smoothness.

### 3. Smooth the joint trajectory

After computing IK waypoints, apply smoothing to:

```text
q(t)
```

However, after smoothing joint trajectories, FK should be recomputed to verify that Cartesian tracking error is still acceptable.

### 4. Joint-space retiming

A more engineering-oriented pipeline is:

```text
Cartesian path
    ↓
IK waypoints
    ↓
joint-space path
    ↓
time parameterization using velocity / acceleration limits
    ↓
executable joint trajectory
```

This is closer to industrial robot trajectory generation.

### 5. Resolved-rate control

Instead of solving independent IK problems for each waypoint, use velocity-level control:

```text
p_dot = Jv(q) q_dot
```

Then:

```text
q_dot = Jv⁺ (v_desired + Kp * position_error)
```

and integrate:

```text
q_next = q + q_dot * dt
```

This method tracks the trajectory at the velocity level and may produce smoother joint motion.

---

## Current Method vs Engineering Systems

Current project method:

```text
Cartesian trajectory
    ↓
waypoint-wise DLS IK
    ↓
joint trajectory
    ↓
tracking error analysis
```

More complete engineering pipeline:

```text
task command
    ↓
path planning
    ↓
time parameterization
    ↓
IK / constraint solving
    ↓
joint trajectory validation
    ↓
controller execution
    ↓
feedback monitoring
    ↓
replanning if necessary
```

The current system implements a core part of this pipeline, but does not yet include collision checking, dynamics, or real-time control.

---

## Limitations

Current implementation is still limited:

```text
position-only IK
no orientation tracking
no collision checking
no torque / dynamics constraints
no joint-space retiming
no jerk limit
no real controller execution
```

These limitations should be clearly stated in the README.

---

## Next Extensions

Recommended next steps:

```text
1. Add pose IK: position + orientation
2. Add condition number over trajectory
3. Add joint limit and velocity limit checks
4. Add resolved-rate tracking
5. Add MuJoCo PD tracking validation
6. Add ROS2 node and RViz visualization
```

---

## Interview High-Frequency Points

### Why use previous q as the initial guess for the next waypoint?

Because IK may have multiple valid solutions. Using the previous solution as the next initial guess improves continuity and reduces the chance of solution jumps.

### Does small Cartesian tracking error mean the trajectory is executable?

Not necessarily. Real robots execute joint trajectories. Even if Cartesian error is small, the joint trajectory may still have velocity or acceleration spikes.

### Why analyze joint velocity and acceleration?

Joint velocity and acceleration indicate whether the trajectory is physically executable and whether it may cause motor saturation, vibration, or tracking error on real hardware.

### Why can a smooth Cartesian trajectory produce non-smooth joint acceleration?

Because IK is a nonlinear mapping from Cartesian space to joint space. Cartesian smoothness does not automatically guarantee joint-space smoothness.

### What can be done if joint acceleration is too large?

Possible solutions include:

```text
increase trajectory duration
decrease waypoint interval
smooth joint trajectory
perform joint-space retiming
use S-curve / jerk-limited profile
use resolved-rate control
use trajectory optimization
```

### What is the difference between waypoint IK tracking and resolved-rate tracking?

Waypoint IK tracking solves a position IK problem for each waypoint.

Resolved-rate tracking directly computes joint velocity:

```text
q_dot = J⁺ x_dot
```

or with feedback:

```text
q_dot = J⁺ (x_dot_desired + Kp * error)
```

Resolved-rate control is more directly related to velocity-level control.

---

## Summary

Day10 completed a full kinematics-level trajectory tracking loop:

```text
Cartesian trajectory generation
    ↓
DLS numerical IK tracking
    ↓
actual end-effector trajectory
    ↓
tracking error analysis
    ↓
joint trajectory analysis
```

The result shows that the IK solver successfully tracks the Cartesian trajectory with sub-millimeter position error.

Joint position and velocity curves are continuous, indicating no obvious IK jumps.

Joint acceleration shows local peaks on q2 and q3 near the beginning of the motion, revealing that Cartesian smoothness does not automatically imply joint-space smoothness.

This is an important step from a simple IK demo toward a more engineering-oriented robot motion control system.
