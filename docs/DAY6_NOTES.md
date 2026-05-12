# Day6 Notes - Numerical IK, Pseudo - Inverse, and Damped Least Squares

## What I Built

- Implemented position-only numerical inverse kinematics.
- Implemented pseudo-inverse based IK.
- Implemented damped least squares IK.
- Verified that the PUMA560 end-effector can converge to a nearby target position.
- Compared pseudo-inverse and damped least-squares convergence(收敛) behavior.

## Current Experiment Result

### Start Positon

[-0.14909, 0.92112, 0.02032]

### Target Position

[-0.09909, 0.89112, 0.06032]

### Pseudo-Inverse IK Result

Final error: 7.16641e-05
Final q [rad]:
-0.0570258 0.208941 -0.524236 0.0300033 0.381783 -2.1911e-19

### Damped Least Squares IK Result
lambda = 0.01
Final error: 4.71702e-06
Final q [rad]:
-0.0567189 0.212496 -0.525673 0.0191287 0.337533 1.17442e-17

### Observation

Both pseudo-inverse IK and damped least-squares IK converged successfully.

In this test case, damped least squares converged faster and achieved a smaller finall error.
This does not mean DLS is always faster, but it show that proper damping can improve numerical stablity and produce more effective updates.

## Key Concepts

### Numerical IK
Numerical inverse kinematics solves IK iteratively(迭代).
Given

    p_current = FK(q)
    error = p_target - p_current

The goal is to find a joint update `dq` such that:

    Jv(q) dq ≈ error

The update:

    q_new = q + step_size * dq

This process repeats until the error is smaller than a tolerance.
---

### Relationship to Newton / Gauss-Newton Method
Forward kinematics is a nonlinear function:

    p = f(q)

Using first-order Taylor expansion:

    f(q + dq) ≈ f(q) + J(q) dq

To make the end-effector approach the target:

    p_target ≈ f(q) + J(q) dq

Therefore:

    J(q) dq ≈ p_target - f(q)

Numerical IK uses this local linear approximation repeatedly.

This is similar to Newton's method and closely related to Gauss-Newton for nonlinear least-squares problems.
---

### Pseudo-Inverse IK
Pseudo-inverse IK computes:

    dq = Jv⁺ error

The pseudo-inverse can handle non-square Jacobians.

For position-only IK with a 6-DOF robot:

    Jv: 3 × 6
    error: 3 × 1
    dq: 6 × 1

Since `Jv` is not square, it cannot be inverted directly.

The pseudo-inverse gives a least-squares / minimum-norm solution.

### SVD Form
Given:

    J = U Σ Vᵀ

The pseudo-inverse is:

    J⁺ = V Σ⁺ Uᵀ

where `Σ⁺` is obtained by inverting non-zero singular values.

### Problem Near Singularity

If a singular value is very small:

    σ ≈ 0

Then:

    1 / σ

becomes very large.

This can cause:

- large joint updates
- noise amplification
- oscillation
- instability near singular configurations

---

### Damped Least Squares IK
Damped least squares solves a regularized least-squares problemss:

    min ||J dq - error||² + lambda² ||dq||²

The first term reduce task-space error.

The second term penalizes(惩罚) large joint updates.

The solution is:

    dq = Jᵀ (J Jᵀ + lambda² I)⁻¹ error

In implementation, it is better to solve the linear system instead of explicitly computing the inverse.

#### Meaning of Lambda

`lambda` is the damping / regularization coefficient.

A small lambda:

- behaves more like pseudo-invese
- can be faster
- may be less stable near singularities

A large lambda:
- produces smaller joint updates
- is more stable
- may converge slower
- may fail to reach the required error tolerance if too large

A good lambda balances:
    tracking accuracy vs numerical stability

### Singular Values and Condition Number
#### Singular Values

Singular values describe how strongly the Jacobian maps joint-space motion into task-space motion.

Large singular value:

    The robot can move easily in that task-space direction.

Small singular value:

    The robot has weak motion capability in that direction.

Near-zero singular value:

    The robot is close to a singular configuration.

### Condition Number

The condition number is:

    condition_number = sigma_max / sigma_min

It describes how numerically healthy the Jacobian is.

Small condition number:

    The Jacobian is well-conditioned.

Large condition number:

    The Jacobian is ill-conditioned and close to singularity.

In IK, a large condition number may cause pseudo-inverse to generate large joint updates.

### Why IK Is Not Just Matrix Inversion

In robotics, the Jacobian is often:

- non-square
- rank-deficient
- noisy
- close to singular
- constrained by joint limits

Therefore, IK should be understood as an optimization problem:

    Find dq such that J dq ≈ error,
    while keeping dq small and respecting constraints.

Real IK solvers usually use:

- pseudo-inverse
- damped least squares
- step size
- dq clamp
- joint limit handling
- singularity detection
- constrained optimization / QP

## Implementation Notes
Pseudo-Inverse
Eigen::MatrixXd pseudoInverse(
    const Eigen::MatrixXd& J,
    const tolerance = 1e-6
) {
    Eigne::MatrixXd T = Eigen::MatrixXd.Identify();
    Eigne::JacobiSVD<Eigen::MatrixXd> svd(
        J, Eigen::ComputeThinU | Eigen::ComputeThinV
        );
    
    const auto& singular_values = svd.singularValues();

    Eigen::VectorXd singular_values_inv = 
        Eigen::VectorXd::Zero(singular_values.size());

    for(int i = 0; i < singular_values_inv.size(); ++i) {
        if (singular_values(i) > tolerance) {
            singular_values_inv = 1 / singular_values(i);
        }
    }

    return svd.matrixV() * singular_values_inv * svd.matrixU().transpose();
}

### Damped Least Squares
Eigen::VectorXd dampedLeastSquares(
    const Eigen::MatrixXd& J,
    const Eigen::vectorXd& error,
    const lambda
) {
    const Eigen::MatrixXd I = 
        Eigen::MatrixXd::Identity(J.rows(), J.rows());

    return J.transpose()
        * (J * J.transpose() + lambda * lambda * I).ldlt().solve(error);
}

Eigen::VectorXd dampedLeastSquares(
    const Eigen::MatrixXd& J,
    const Eigen::VectorXd& error,
    double lambda)
{
    const Eigen::MatrixXd I =
        Eigen::MatrixXd::Identity(J.rows(), J.rows());

    return J.transpose()
         * (J * J.transpose() + lambda * lambda * I)
               .ldlt()
               .solve(error);
}
### Position IK Loop
for each iteration:
    p_current = FK(q)
    error = p_target - p_current

    if ||error|| < tolerance:
        success

    J = geometricJacobian(q)
    Jv = top 3 rows of J

    dq = dampedLeastSquares(Jv, error, lambda)

    q = q + step_size * dq

Engineering Notes
- Do not directly use J.inverse() in robot IK.
- Prefer pseudo-inverse or damped least squares.
- Use .solve() instead of explicitly(显示) computing matrix inverse.
- Add step_size to avoid overshooting.
- Add dq clamp to prevent sudden large joint updates.
- Print dq.norm() to observe update magnitude.
- Print singular values and condition number to detect singularity.

## Interview High-Frequency Points
### What is numerical IK?

Numerical IK is an iterative method for solving inverse kinematics. It uses forward kinematics to compute the current end-effector pose, computes the task-space error, uses the Jacobian to locally linearize the relationship between joint motion and end-effector motion, and then updates joint variables until the error is small enough.

### Why is numerical IK related to Newton or Gauss-Newton methods?

Because it uses a first-order Taylor approximation:

f(q + dq) ≈ f(q) + J(q) dq

Then it solves a local linear problem:

J dq ≈ error

This is similar to Gauss-Newton for nonlinear least-squares problems.

### Why use pseudo-inverse?

Because the Jacobian is often non-square or not directly invertible. The pseudo-inverse gives a least-squares or minimum-norm solution.

### Why use damped least squares?

Damped least squares adds a regularization term to penalize large joint updates. It improves numerical stability near singularities and reduces noise amplification.

### What does lambda represent?

Lambda is the damping coefficient. It controls the trade-off between reducing task-space error and keeping joint updates small.

### What are singular values?

Singular values describe the Jacobian's motion capability in different task-space directions. Small singular values indicate weak motion capability and possible singularity.

### What is condition number?

The condition number is the ratio between the largest and smallest singular values. A large condition number means the Jacobian is ill-conditioned and sensitive to noise.

## Next Steps
- Add dq_norm logging.
- Add singular value and condition number logging.
- Run lambda sweep experiments.
- Add dq clamp.
- Add joint limit handling.
- Extend position-only IK to trajectory tracking.
- Later extend position IK to full pose IK.