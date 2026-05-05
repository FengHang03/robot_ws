# Day4 Notes — PUMA560 Workspace plot, Compute Transform Chain and Geometric Jacobian

## What I Built
### Woekspace
- using pyplot plots PUMA560 workspace and XY, YZ, XZ plant plot.

### Compute Transform Chain
- Calculate the transformation matrix for each joint, laying the foundation for computing Gepmetric Jcaobian.
- A robot manipulator is represented by a chain of frame-to-frame transformations.

### Geometric Jacobian
- Jacobian maps joint velocity to end-effector velocity:

    x_dot = J(q) q_dot

- Established the Geometric Jacobian, for each joint the J of angular velocity omega is their Z-axis factor in transform matrix, and the velocity equal to omega cross q_end - q_i

### Why Transform Chain Is Needed for Jacobian

For each joint, geometric Jacobian requires:
- joint origin position
- joint axis direction
- end-effector position

These are extracted from the transform chain.

## Key Concepts
- Jacobian in robot kinematics 
    Position Kinematics:
    q → x
    Forward Kinematics

    Differential Kinematics:
    q_dot → x_dot
    Jacobian

    Inverse / Control Layer:
    x_desired → q_command
    IK / velocity control / operational control

- Jacobian using in work
    - Differential IK / 速度逆解
    - Numerical IK
    - Singularity analysis
    - Force / torque mapping
    - Operational Space Control
    - Trajectory tracking
    - Optimization / constraints

- T0i gives the pose of frame i expressed in the base frame.

    The rotation part R0i contains the directions of frame i's x, y, z axes expressed in the base frame.

    For a revolute joint using DH convention, the joint axis is the z axis. Therefore the angular velocity contribution direction of that joint is z_i, taken from the third column of R0i.

    The angular velocity contribution is:
    omega_i = z_i * qdot_i

    The linear velocity contribution at the end-effector is:
    v_i = omega_i × r = z_i × (p_end - p_i) * qdot_i

## Engineering Notes


## Interview High-Frequency Points

- What is Jacobian?
- Why does FK multiply transformations as T01 * T12 * T23?
- Why is Jacobian the derivative of FK?
- What is singularity?
- Why does matrix multiplication order matter in FK?
- What information is needed to compute geometric Jacobian?

Ask
- The Jacobian is the local linear mapping between joint velocity and end-effector spatial velocity. It is the differential form of forward kinematics. For a manipulator, it tells us how each joint contributes to the end-effector linear and angular velocity. It is used in velocity control, numerical IK, singularity analysis, force mapping, and operational-space control.
- Because each transform describes the pose of a child frame relative to its parent frame. Multiplying them in order composes the kinematic chain and expresses the end-effector frame with respect to the base frame.

## Next Steps

Jacobian

checkPositionJacobianFiniteDifference
    using eps n numercial differentiation to approximate Jacobian's i-th column.

The finite difference validation shows that the analytical geometric Jacobian linear part matches the numerical derivative of FK, which verifies the correctness of the transform-chain-based Jacobian implementation.