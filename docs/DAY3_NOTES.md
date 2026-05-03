# Day3 Rotation Notes

## What I implemented

- Rx, Ry, Rz
- fixed-axis and body-axis rotation comparison
- Rodrigues formula
- quaternion to rotation matrix

## Key observations

- Rotation order matters.
- Fixed-axis XYZ is equivalent to body-axis ZYX under corresponding angle order.
- Rodrigues rotation keeps the rotation axis unchanged.
- Quaternion rotation matrix matches Rodrigues result.

## Confusions / Questions
### Q1. Why do robots nedd multi coordinate frames?
Ask: I think the motion of robot contain both rotate and move, if just select a fixed coordinate farme, it is hard to express the motion of robot. Meanwhile the robot may has multi joints, using a coordinate frame to descripe it motion the computational workload was astonishing.
Robots need multiple coordinate frames because each link, joint, sensor, actuator, and end-effector may have its own local coordinate system. Using local frames makes it easier to describe relative motion, joint transformations, sensor measurements, and kinematic chains.

If we only use one fixed world frame, describing every joint and link directly in that frame becomes complicated. By assigning frames to each link, the robot motion can be represented as a chain of simple transformations.

### Q2. Why is matrix multiplication order important?
Matrix multiplication order is important because 3D rotations are generally non-commutative. Applying rotation A and then rotation B usually produces a different final orientation than applying rotation B and then rotation A.

For example:

Rx * Ry is generally not equal to Ry * Rx.

### Q3. Why can a robotic arm be described by a transformation chain?
Ask: I think the motion of machine can be devided by rotate and move, both of them can be described by transform chain, and the two motion not dependence each other.

A robotic arm can be described by a transformation chain because each joint/link transformation describes the relative pose between two neighboring frames. The end-effector pose can be obtained by multiplying all transformations from the base frame to the end-effector frame.

Each transformation may include both rotation and translation. By chaining them together, we can compute the final pose of the end-effector.

### Q4. Rotation around fixed axes vs. body axes
Ask: If rotate around fixed axis, means R' = R * I , if you rotate around a fixed axis, means the original vector need to left multiply a rotation matrix to get the new vector , and if rotate around the relative axis, T' = I * T , if you rotate around a axis that in youself, it means the original vector need to right a T matrix to get the new coordinate according to fixed axis.

Elementary rotation matrices such as Rx, Ry, and Rz do not themselves determine whether the rotation is fixed-axis or body-axis. The interpretation depends on multiplication order.

If the new rotation is defined with respect to the fixed/world frame, it left-multiplies the current orientation:

R_new = R_world * R_current

If the new rotation is defined with respect to the body/local frame, it right-multiplies the current orientation:

R_new = R_current * R_body

Therefore, fixed-axis XYZ rotation is equivalent to body-axis ZYX rotation when the angle order corresponds correctly.

### Q5. Rodrigues
Ask: There are two solution, geometry and algebra. As for geometry, rotate around a general axis v can be devieded by 5 step, first, rotate around z-axis alpha when x-z and v is in one plane, senond, rotate y-axis beta when z-axis and v coincide, third, rotate z-axis theta, fourth, rotate y-axis -beta, last, rotate z-axis -alpha degree.
And the geometry solution you can devide this vector to two part, one is perpendicular to v named av, and the other is paraller or coincident with v named ap, all you need is to calculate the sum of av rotated theta around v and ap. This is Rodrigues formula.

There are two ways to derive or understand rotation around an arbitrary axis.

#### Method 1: Coordinate alignment method

Given an arbitrary rotation axis, we can rotate the coordinate system so that the arbitrary axis aligns with the Z-axis. Then we perform a simple rotation around the Z-axis. Finally, we transform the result back to the original coordinate frame.

This method shows that arbitrary-axis rotation can be reduced to standard axis rotation by coordinate transformations.

#### Method 2: Geometric decomposition method

Given a vector p and a unit rotation axis k, the vector p can be decomposed into two parts:

- the component parallel to k
- the component perpendicular to k

The parallel component remains unchanged during rotation. The perpendicular component rotates in the plane perpendicular to k.

This leads to Rodrigues formula:

p_rot = p cos(theta) + (k × p) sin(theta) + k(k^T p)(1 - cos(theta))

In matrix form:

R = I cos(theta) + (1 - cos(theta))kk^T + [k]x sin(theta)

### Q6. Eular angle (expand)
Euler angles describe 3D orientation using three sequential rotations.

They are intuitive because they can be interpreted as roll, pitch, and yaw in many applications.

However, Euler angles depend heavily on rotation order. Different rotation orders can produce different final orientations.

A major drawback of Euler angles is singularity, also known as gimbal lock.

When one angle reaches certain configurations, the representation loses one degree of freedom.

Because of this, robotics systems often use quaternions for orientation representation, especially in state estimation, interpolation, and simulation.

## Interview High-Frequency Points
### 1. How do you check whether a matrix is a valid rotation matrix?

A valid rotation matrix should satisfy:

R^T R = I
det(R) = 1
### 2. Why does rotation order matter?

Because 3D rotations are generally non-commutative.

Rx * Ry != Ry * Rx
### 3. Why use quaternions instead of Euler angles?

Euler angles are intuitive but suffer from singularities such as gimbal lock.

Quaternions avoid local singularities and are better suited for orientation interpolation, integration, and state estimation.

## Day3 Core Takeaways

1. Rotation matrices describe orientation and coordinate transformations, but the interpretation depends on the frame convention.

2. Fixed-frame rotations are applied by left multiplication:
   R_new = R_world * R_current

3. Body-frame rotations are applied by right multiplication:
   R_new = R_current * R_body

4. Rotation order matters because 3D rotations are generally non-commutative.

5. A robotic arm can be modeled as a transformation chain because each joint/link defines a relative transformation between neighboring frames.

6. Rodrigues formula gives the rotation matrix for an arbitrary axis-angle rotation.

7. Quaternions and axis-angle representation are closely related. For the same axis and angle, they produce the same rotation matrix.

8. Rx, Ry, Rz are elementary rotation matrices. Whether a rotation is interpreted as fixed-axis or body-axis depends on multiplication order, not on the matrix alone.

Rx、Ry、Rz 本身只是基本旋转矩阵。固定轴旋转还是运动轴旋转，不是由矩阵本身决定，而是由乘法顺序和坐标系解释决定。
