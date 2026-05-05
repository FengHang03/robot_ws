# Day5 Notes — PUMA560 Workspace Visualization, Transform Chain, and Geometric Jacobian

## What I Built
### Workspace Visualization

- Used Python and Matplotlib to plot the PUMA560 workspace.
- Generated 3D workspace visualization.
- Added XY, YZ, and XZ plane projections.

### Compute Transform Chain

- Added a function to compute the transformation matrix for each joint frame.
- The transform chain provides each joint frame pose expressed in the base frame.
- This lays the foundation for computing the geometric Jacobian.

    A robot manipulator can be represented by a chain of frame-to-frame transformations:

    T06 = T01 * T12 * T23 * T34 * T45 * T56

### Geometric Jacobian
- Implemented the geometric Jacobian for the PUMA560 robot model.

- The Jacobian maps joint velocity to end-effector spatial velocity:

    x_dot = J(q) q_dot

- For a revolute joint:

    Jv_i = z_i × (p_end - p_i)
    Jw_i = z_i

- Where:

    z_i     = joint axis expressed in the base frame
    p_i     = joint origin expressed in the base frame
    p_end   = end-effector position expressed in the base frame

- For a prismatic joint:

    Jv_i = z_i
    Jw_i = 0

### Why Transform Chain Is Needed for Jacobian

For each joint, geometric Jacobian requires:
- joint origin position
- joint axis direction
- end-effector position

- These values are extracted from the transform chain.

- Each transform matrix has the form:

    T0i =
    [ R0i  p0i ]
    [  0    1  ]

- The rotation part R0i contains the directions of frame i's x, y, and z axes expressed in the base frame:

    R0i = [x_i  y_i  z_i]   

- For a revolute joint using the DH convention, the joint axis is the z axis. Therefore, the angular velocity contribution direction is taken from the third column of R0i.

    omega_i = z_i * qdot_i

- The linear velocity contribution at the end-effector is:

    v_i = omega_i × r
        = z_i × (p_end - p_i) * qdot_i

## Key Concepts
### Forward Kinematics
- Forward kinematics maps joint positions to end-effector pose:

    q → x

FK tells us where the end-effector is.

### Differential Kinematics:
- Jacobian maps joint velocities to end-effector spatial velocity:

    q_dot → x_dot

The Jacobian is the differential form of forward kinematics.
    Inverse / Control Layer:
    x_desired → q_command
    IK / velocity control / operational control

### Position Jacobian

The position Jacobian describes how the end-effector position changes when joints move:

p_dot = Jv(q) q_dot

### Angular Jacobian

The angular Jacobian describes how the end-effector orientation rotates when joints move.

For revolute joints, each joint contributes angular velocity along its own rotation axis.

omega = Jw(q) q_dot

### Rotation Matrix and Angular Velocity

For a rotation matrix:

    R^T R = I

Angular velocity can be extracted from the derivative of the rotation matrix:

    [omega_body]x  = R^T R_dot
    [omega_space]x = R_dot R^T

However, the geometric Jacobian avoids directly differentiating the rotation matrix by using joint axes from the transform chain.

### Applications of Jacobian in Robotics

Jacobian is used in:

- Differential IK / velocity inverse kinematics
- Numerical IK
- Singularity analysis
- Force / torque mapping
- Operational space control
- Trajectory tracking
- Optimization and constraints

### Finite Difference Validation

I verified the linear velocity part of the geometric Jacobian using finite difference:

numeric_col ≈ (p(q + eps_i) - p(q)) / eps

This approximates the i-th column of the position Jacobian.

The finite difference validation shows that the analytical geometric Jacobian linear part matches the numerical derivative of FK, which verifies the correctness of the transform-chain-based Jacobian implementation.


- Geometric Jacobian is constructed from the FK transform chain. 
    The position part uses joint origins and end-effector position:
    Jv_i = z_i × (p_e - p_i).
    The angular part uses the joint rotation axis:
    Jw_i = z_i for revolute joints.
    Although angular velocity can also be extracted from R_dot R^T or R^T R_dot, geometric Jacobian avoids directly differentiating the rotation matrix by using joint axes.

- T0i gives the pose of frame i expressed in the base frame.

    The rotation part R0i contains the directions of frame i's x, y, z axes expressed in the base frame.

    For a revolute joint using DH convention, the joint axis is the z axis. Therefore the angular velocity contribution direction of that joint is z_i, taken from the third column of R0i.

    The angular velocity contribution is:
    omega_i = z_i * qdot_i

    The linear velocity contribution at the end-effector is:
    v_i = omega_i × r = z_i × (p_end - p_i) * qdot_i

## Engineering Notes


## Interview High-Frequency Points

### What is Jacobian?
- The Jacobian is the local linear mapping between joint velocity and end-effector spatial velocity. It is the differential form of forward kinematics. For a manipulator, it tells us how each joint contributes to the end-effector linear and angular velocity. It is used in velocity control, numerical IK, singularity analysis, force mapping, and operational-space control.

### Why does FK multiply transformations as T01 * T12 * T23?
- Because each transform describes the pose of a child frame relative to its parent frame. Multiplying them in order composes the kinematic chain and expresses the end-effector frame with respect to the base frame.

### What does each column of Geometric Jacobian represent?
- Each column represents the end-effector spatial velocity contribution caused by one joint moving at unit velocity.

For a revolute joint, the upper part is the linear velocity contribution and the lower part is the angular velocity contribution.

### How do you compute the geometric Jacobian for a serial manipulator?
- First, compute the forward transform chain from the base to each joint frame.

For each joint, extract the joint origin and joint axis expressed in the base frame.

For a revolute joint:

    Jv_i = z_i × (p_end - p_i)
    Jw_i = z_i

For a prismatic joint:

    Jv_i = z_i
    Jw_i = 0

Stacking these columns gives the 6 by n geometric Jacobian.

### Why is Jacobian the derivative of FK?
### What is singularity?
### Why does matrix multiplication order matter in FK?
### What information is needed to compute geometric Jacobian?

## Next Steps

- Implement numerical IK using the geometric Jacobian.
- Implement resolved-rate control for end-effector motion.
- Add damped least-squares pseudo-inverse.
- Analyze singularity using Jacobian rank / determinant / condition number.
