# Day7 Notes — IK Solver Refactor, Damped Least Squares, and Lambda Sweep

## What I Built

- Refactored numerical IK functions into a reusable IK solver module.
- Created `ik_solver.hpp` and `ik_solver.cpp`.
- Implemented:
  - `pseudoInverse()`
  - `dampedLeastSquares()`
  - `clampVector()`
  - `computeConditionNumber()`
  - `solvePositionIK()`
- Added `IKOptions` to configure IK behavior.
- Added `IKResult` to return solver status, final error, iterations, and solution.
- Performed a lambda sweep experiment for damped least-squares IK.

---

## Project Structure Update

The project is now organized into separate layers:

```text
src/robot_model/
├── dh_transform.hpp
├── dh_transform.cpp
├── robot_model.hpp
├── robot_model.cpp
├── ik_solver.hpp
├── ik_solver.cpp
├── puma560_demo.cpp
└── plot_workspace.py
```

## Layer Responsibility
dh_transform:
    Basic transformation utilities.

robot_model:
    Robot model, forward kinematics, transform chain, and geometric Jacobian.

ik_solver:
    Numerical IK algorithms and IK-related utilities.

puma560_demo:
    Application-level demo and experiments.

This separation makes the code easier to test, extend, and integrate into future ROS2 nodes.

## IK Solver Design
### IKOptions

IKOptions stores configurable IK parameters:

max_iterations
tolerance
step_size
lambda
max_delta_q
use_damped_least_squares
verbose

This allows the IK solver to be adjusted without rewriting solver logic.

### IKResult

IKResult stores the output of the IK solver:

success
iterations
final_error
q_solution

This makes the solver result easier to inspect and use in later trajectory tracking tasks.

### Pseudo-Inverse

The pseudo-inverse solves:

J dq ≈ error

Using SVD:

J = U Σ V^T
J^+ = V Σ^+ U^T

Then:

dq = J^+ error
### Meaning

The pseudo-inverse can handle non-square Jacobians.

For position-only IK:

Jv: 3 × 6
error: 3 × 1
dq: 6 × 1

Because Jv is not square, ordinary inverse cannot be used.

The pseudo-inverse gives a least-squares / minimum-norm solution.

### Weakness

Near singular configurations, small singular values may cause very large joint updates because pseudo-inverse uses:

1 / sigma

If sigma is very small, the inverse term becomes very large.

## Damped Least Squares

Damped least squares solves a regularized least-squares problem:

    min ||J dq - error||² + lambda² ||dq||²

The first term reduces task-space error.

The second term penalizes large joint updates.

The solution used in implementation is:

    dq = J^T (J J^T + lambda² I)^-1 error

In code, the inverse is not computed explicitly. Instead, the linear system is solved using:

```code
.ldlt().solve(error)
```

This is more numerically stable than explicitly computing matrix inverse.

### Meaning of Lambda

lambda is the damping / regularization coefficient.

It controls the trade-off between:

task-space error reduction
vs
joint update stability

A smaller lambda:

behaves more like pseudo-inverse
may converge aggressively
may be unstable near singularities

A larger lambda:

produces smaller and more conservative joint updates
improves robustness near singularities
may converge more slowly
may fail to reach tight tolerance if too large

Important conclusion:

lambda is not the smaller the better, and not the larger the better.
It should be selected based on convergence behavior, stability, and singularity condition.

## Lambda Sweep Experiment
### Start Position
[-0.14909, 0.92112, 0.02032]
### Target Position
[-0.09909, 0.89112, 0.06032]
### Experiment Results
lambda: 0.001 success: true iterations: 21 final_error: 5.24909e-05
lambda: 0.005 success: true iterations: 21 final_error: 5.19146e-05
lambda: 0.01  success: true iterations: 21 final_error: 5.01353e-05
lambda: 0.05  success: true iterations: 18 final_error: 7.43113e-05
lambda: 0.1   success: true iterations: 27 final_error: 8.86745e-05
### Observations
All tested lambda values successfully converged.
lambda = 0.01 achieved the smallest final error in this test.
lambda = 0.05 required the fewest iterations.
lambda = 0.1 became more conservative and required more iterations.
The result shows that lambda affects both convergence speed and final accuracy.
The best lambda depends on the target, initial pose, Jacobian conditioning, and step size.
### Current Best Choice

For this specific test case:

lambda = 0.01

is a good default because it achieved the smallest final error while maintaining stable convergence.

However, lambda = 0.05 may be useful when faster convergence is preferred and slightly larger final error is acceptable.

## Singular Values and Condition Number
### Singular Values

Singular values describe the motion capability of the Jacobian in different task-space directions.

large singular value:
    the robot can move easily in that direction

small singular value:
    the robot has weak motion capability in that direction

near-zero singular value:
    the robot is close to singularity

### Condition Number

The condition number is:

condition_number = sigma_max / sigma_min

It describes how ill-conditioned the Jacobian is.

small condition number:
    Jacobian is healthy

large condition number:
    Jacobian is close to singularity and sensitive to noise

A large condition number means pseudo-inverse may produce large joint updates.

## Adaptive Lambda Idea

Lambda can be selected dynamically based on singular values or condition number.

A simple idea:

sigma_min small:
    robot is close to singularity
    use larger lambda

sigma_min large:
    robot is well-conditioned
    use smaller lambda

A smooth heuristic can be:

lambda = lambda_min
       + (lambda_max - lambda_min) * exp(-k * sigma_min);

This makes lambda close to lambda_max near singularity and close to lambda_min when the Jacobian is well-conditioned.

However, adaptive lambda should not be over-complicated too early.

Current priority:

1. Run fixed lambda sweep.
2. Observe convergence behavior.
3. Add adaptive lambda only after understanding fixed lambda behavior.

## dq Clamp

dq clamp limits the maximum joint update per iteration.

Purpose:

prevent sudden joint jumps
improve numerical stability
reduce overshooting
make IK behavior safer

Example:

max_delta_q = 0.05 rad

This means each joint can change at most about 2.86 degrees per iteration.

## Important Engineering Lessons
### 1. Do not directly compute matrix inverse in IK

Avoid:

    J.inverse()

Prefer:

    pseudoInverse(J)

or:

    dampedLeastSquares(J, error, lambda)

For linear solving, prefer:

    .ldlt().solve(error)

instead of explicitly computing inverse.

### 2. IK is not just a formula

IK should be understood as an iterative optimization process:

FK gives current position.
Jacobian gives local linear approximation.
IK solver computes a joint update.
The process repeats until error becomes small.
### 3. Stability requires multiple mechanisms

A practical IK solver usually needs:

damping
step size
dq clamp
joint limits
singularity detection
condition number monitoring

DLS alone does not solve every problem.

## Interview High-Frequency Points
### Why separate IK solver from demo code?

Because IK is a reusable algorithm module. Separating it from application-level demo code makes the system easier to test, configure, extend, and later integrate into ROS2 nodes.

### Why use pseudo-inverse?

Because the Jacobian is often non-square or not directly invertible. The pseudo-inverse gives a least-squares or minimum-norm solution.

### Why use damped least squares?

Damped least squares adds a regularization term to penalize large joint updates. It improves numerical stability near singularities and reduces noise amplification.

### What does lambda represent?

Lambda is the damping coefficient. It controls the trade-off between reducing task-space error and keeping joint updates small.

### Why does lambda need tuning?

Because different robot configurations, targets, and Jacobian conditioning can require different damping. A lambda that works well in one pose may be too conservative or too aggressive in another.

### What does condition number indicate?

The condition number indicates how ill-conditioned the Jacobian is. A large condition number means the robot is close to singularity and the pseudo-inverse may amplify noise or produce large joint updates.

### Why clamp dq?

Because Jacobian-based IK may produce large joint updates near singularities or when the target is far away. Clamping dq prevents sudden jumps and improves iteration stability.

## Current Status

Completed:

FK
workspace sampling
workspace plotting
transform chain
geometric Jacobian
finite difference validation
position-only numerical IK
pseudo-inverse IK
damped least-squares IK
IK solver refactor
lambda sweep experiment

The current system has evolved from a simple FK demo into a reusable PUMA560 kinematics and numerical IK engine.

## Next Steps
Add more detailed dq_norm logging.
Print singular values during IK iterations.
Export lambda sweep results to CSV.
Add joint limit handling.
Add dq clamp experiment.
Implement Cartesian trajectory generation.
Use IK to track multiple waypoints.
Later extend position-only IK to full pose IK.