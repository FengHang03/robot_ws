# Day11 Notes — Pose IK and Seed Sensitivity

## 1. What I Built

Today I extended the previous position-only IK solver to a full pose IK solver.

Implemented:

- `PoseIKResult`
- `computeOrientationError()`
- `solvePoseIK()`
- Full 6D pose error construction
- Pose IK using the full 6×n geometric Jacobian
- Pose IK tests with different target poses and initial seeds

Tested Pose IK with:

- target pose equal to start pose
- position-only target with fixed orientation
- position + orientation target
- different initial seeds

---

## 2. Core Theory

### Pose Representation

A pose consists of:

```text
pose = position + orientation
```

In this project, the target pose is represented as a 4×4 homogeneous transformation matrix:

```text
T = [R p
     0 1]
```

where:

```text
R: 3×3 rotation matrix
p: 3×1 position vector
```

---

### Position Error

The position error is computed as:

```text
e_p = p_target - p_current
```

---

### Orientation Error

The orientation error is computed from the relative rotation:

```text
R_error = R_target R_current^T
```

Since a rotation matrix is orthogonal:

```text
R_current^-1 = R_current^T
```

Therefore, `R_error` represents the relative rotation that brings the current orientation to the target orientation.

The relative rotation matrix is converted to axis-angle form:

```text
R_error → angle, axis
```

Then the orientation error is represented as a rotation vector:

```text
e_R = angle * axis
```

The direction of this vector represents the rotation axis, and its magnitude represents the rotation angle.

This gives a 3D orientation error vector that can be used together with the angular part of the geometric Jacobian.

---

### 6D Pose Error

The full pose error is:

```text
e = [e_p
     w_R e_R]
```

where:

```text
e_p: position error
e_R: orientation error
w_R: orientation weight
```

The orientation weight balances position error and orientation error because they have different units:

```text
position error: meter
orientation error: radian
```

---

### Damped Least Squares Pose IK

The full geometric Jacobian is used:

```text
J = [Jv
     Jw]
```

where:

```text
Jv: linear velocity part
Jw: angular velocity part
```

The DLS update is:

```text
dq = J^T (J J^T + λ² I)^-1 e
```

Then the update is scaled and clamped:

```text
dq = step_size * dq
dq = clamp(dq, max_delta_q)
q = q + dq
```

The `step_size` is used because the Jacobian is only a local first-order approximation. Taking the full `dq` may move too far, cause overshoot, or make the error increase.

---

## 3. Test Results

### Test 1 — target_pose = start_pose

Result:

```text
success: true
iterations: 0
final position error: 0
final orientation error: 0
```

Observation:

This is a sanity check. Since the target pose is exactly the same as the start pose, the solver should converge immediately without iteration.

---

### Test 2 — Position Change with Fixed Orientation

Result:

```text
success: true
final position error: 7.93e-07 m
final orientation error: 8.41e-04 rad
iterations: 30
```

Observation:

The target position was changed while the target orientation was kept fixed.

The solver successfully converged in both position and orientation.

During early iterations, the orientation error increased and then decreased. This shows that position and orientation are coupled in manipulator IK. Moving the end-effector position can temporarily disturb orientation, and the full pose IK solver must correct both errors simultaneously.

---

### Test 3 — Position + 5° Orientation Change

The target pose includes both a Cartesian position offset and a 5-degree rotation.

#### Zero Seed Result

```text
success: true
iterations: 30
final position error: 2.04e-06 m
final orientation error: 8.69e-04 rad
condition number range: 20.0072 - 1.94836e+08
```

Observation:

The solver converged successfully, but the initial condition number was extremely large. This indicates that the zero joint configuration is close to a singular or ill-conditioned configuration for full pose control.

#### Non-zero Seed Result

```text
success: true
iterations: 19
final position error: 5.84e-07 m
final orientation error: 9.22e-04 rad
condition number range: 13.4361 - 15.3864
```

Observation:

After changing the initial seed, the condition number became much smaller and more stable. The solver also required fewer iterations.

This shows that numerical IK is sensitive to the initial guess.

---

## 4. Observations

- Pose IK successfully controls both position and orientation.
- The full 6×n geometric Jacobian is required for pose control.
- The zero joint configuration is close to singular for full pose IK.
- Changing the initial seed greatly reduces the condition number.
- A better initial seed improves numerical stability and reduces iterations.
- Position and orientation are coupled in manipulator IK.
- The DLS damping term, step size, and dq clamp help keep the solver stable near ill-conditioned configurations.

---

## 5. Engineering Insights

### Initial Guess Matters

Numerical IK is sensitive to the initial guess.

For trajectory tracking, using the previous waypoint solution as the next initial guess is important because it helps maintain joint-space continuity and reduces solution jumps.

---

### Singularity Handling

In real systems, IK should avoid singular seeds and monitor the Jacobian condition number.

When the Jacobian becomes ill-conditioned, possible strategies include:

```text
increasing damping
reducing step size
clamping dq
changing the IK seed
slowing down the trajectory
replanning the path
```

---

### Step Size

The update from DLS is based on a first-order linear approximation:

```text
e ≈ J dq
```

This approximation is only reliable near the current configuration.

Therefore, using:

```text
dq = step_size * dq
```

makes the update more conservative and improves stability.

---

### Rotation Matrix and Rotation Vector

A rotation matrix and an axis-angle representation can describe the same 3D rotation, but they are different representations.

The rotation vector:

```text
angle * axis
```

converts the relative rotation into a 3D vector. This vector can be used as orientation error and is compatible with the angular part of the geometric Jacobian.

---

## 6. Limitations

- Current Pose IK only tests a single target pose.
- No pose trajectory tracking yet.
- No collision checking.
- No joint velocity or acceleration constraints in the IK objective.
- Orientation error uses axis-angle representation; behavior near 180-degree rotations needs care.
- The current solver does not explicitly optimize manipulability or avoid singularities except through damping and diagnostics.

---

## 7. Next Steps

- Add Pose IK demo to README.
- Test different orientation weights.
- Add pose trajectory tracking later.
- Add joint-space trajectory generation and retiming.
- Start ROS2 node integration after README cleanup.
