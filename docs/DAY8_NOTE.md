# Day8 Notes — Joint Limits, dq Clamp, and IK Stability Experiments

## What I Built

- Added IK stability analysis experiments.
- Added / tested `dq clamp` behavior.
- Tested IK convergence under different target difficulty levels.
- Compared different damping values `lambda`.
- Compared different `max_delta_q` values.
- Logged:
  - success / failure
  - iteration count
  - final error
  - max dq norm
  - condition number range

---

## Key Concepts

### Mathematical IK vs Engineering IK

Mathematical IK tries to solve:

```text
J dq ≈ error
```

But real robot IK must also consider:

```text
joint limits
velocity limits
maximum joint update
singularity
noise
model error
safety
```

Therefore, a practical IK solver should not only converge when the target is reachable, but also fail safely when the target is difficult or unreachable.

---

### Damped Least Squares

Damped Least Squares solves:

```text
min ||J dq - error||² + lambda² ||dq||²
```

The first term reduces task-space error.

The second term penalizes large joint updates.

The update formula is:

```text
dq = Jᵀ(JJᵀ + lambda²I)⁻¹ error
```

### Meaning of lambda

`lambda` is the damping coefficient.

Small lambda:

```text
more aggressive
closer to pseudo-inverse
may converge faster
less stable near singularity
```

Large lambda:

```text
more conservative
smaller dq
more stable near singularity
may converge slower
may fail to reach tight tolerance
```

Important conclusion:

```text
lambda is not the smaller the better.
lambda is not the larger the better.
It controls the trade-off between error reduction and numerical stability.
```

---

### dq Clamp

`dq clamp` limits the maximum joint update per iteration.

Example:

```text
max_delta_q = 0.05 rad
```

This means each joint can change at most about:

```text
0.05 rad ≈ 2.86 degrees
```

per iteration.

### Purpose

`dq clamp` is used to:

```text
prevent sudden joint jumps
improve numerical stability
avoid unsafe large updates
make the solver behavior smoother
```

### Trade-off

Small `max_delta_q`:

```text
safer
more conservative
slower convergence
may stop far from difficult targets
```

Large `max_delta_q`:

```text
moves faster
may reduce final error
less smooth
potentially unsafe for real robot execution
```

---

### Condition Number

The condition number is:

```text
condition_number = sigma_max / sigma_min
```

where `sigma_max` and `sigma_min` are the largest and smallest singular values of the Jacobian.

### Interpretation

Small condition number:

```text
Jacobian is well-conditioned
robot has balanced motion capability
IK is more stable
```

Large condition number:

```text
Jacobian is ill-conditioned
robot may be close to singularity
pseudo-inverse may amplify noise
IK may generate large dq
```

In the experiments, large condition numbers often appeared when the solver tried to move toward difficult or unreachable targets.

---

## Experiment A — Normal Target

### Target

```text
Start position:
[-0.14909, 0.92112, 0.02032]

Target position:
[-0.09909, 0.89112, 0.06032]
```

### Results

```text
lambda: 0.001 success: true iterations: 21 final_error: 5.24909e-05 max dq norm: 0.0916424 condition number range: 9.52184 - 123.971
lambda: 0.005 success: true iterations: 21 final_error: 5.19146e-05 max dq norm: 0.0911285 condition number range: 9.5312 - 123.971
lambda: 0.01  success: true iterations: 21 final_error: 5.01353e-05 max dq norm: 0.0902183 condition number range: 9.5597 - 123.971
lambda: 0.05  success: true iterations: 18 final_error: 7.43113e-05 max dq norm: 0.0706593 condition number range: 9.16984 - 123.971
lambda: 0.1   success: true iterations: 27 final_error: 8.86745e-05 max dq norm: 0.055266  condition number range: 9.18349 - 123.971
```

### Observations

- All tested lambda values converged successfully.
- `lambda = 0.01` achieved the smallest final error.
- `lambda = 0.05` required the fewest iterations.
- Larger lambda reduced `max dq norm`.
- `lambda = 0.1` was more conservative and required more iterations.

### Conclusion

For normal targets, multiple lambda values can work.

A moderate lambda may give better convergence behavior than an extremely small lambda.

This shows that damping is not simply a penalty. Proper damping can improve numerical behavior.

---

## Experiment B — Far Target

### Target

```text
Start position:
[-0.14909, 0.92112, 0.02032]

Target position:
[0.05091, 0.77112, 0.17032]
```

### Results

```text
lambda: 0.001 success: true  iterations: 153 final_error: 9.61646e-05 max dq norm: 0.111803 condition number range: 5.49978 - 123.971
lambda: 0.005 success: true  iterations: 153 final_error: 9.6729e-05  max dq norm: 0.111803 condition number range: 5.50042 - 123.971
lambda: 0.01  success: true  iterations: 153 final_error: 9.84814e-05 max dq norm: 0.111803 condition number range: 5.5024 - 123.971
lambda: 0.05  success: false iterations: 200 final_error: 0.00306225 max dq norm: 0.102593 condition number range: 5.59327 - 123.971
lambda: 0.1   success: false iterations: 200 final_error: 0.000452435 max dq norm: 0.0868266 condition number range: 4.7943 - 123.971
```

### Observations

- Small lambda values successfully converged, but required many iterations.
- Larger lambda values were more conservative and did not reach tolerance within 200 iterations.
- `lambda = 0.1` did not succeed within 200 iterations, but its final error was already small.
- The repeated `max dq norm = 0.111803` suggests that `dq clamp` was actively limiting the solver.

### Conclusion

For far targets, convergence is affected not only by lambda, but also by:

```text
step_size
max_delta_q
max_iterations
target distance
```

In this case, the solver behavior was strongly influenced by `dq clamp`.

---

## Experiment C — Difficult / Possibly Unreachable Target

### Target

```text
Start position:
[-0.14909, 0.92112, 0.02032]

Target position:
[0.85091, 0.92112, 0.52032]
```

### Results

```text
lambda: 0.001 success: false iterations: 200 final_error: 0.55346  max dq norm: 0.111803 condition number range: 23.2835 - 1415.85
lambda: 0.005 success: false iterations: 200 final_error: 0.550701 max dq norm: 0.111803 condition number range: 23.2858 - 1430.24
lambda: 0.01  success: false iterations: 200 final_error: 0.485255 max dq norm: 0.111803 condition number range: 23.2926 - 3584.84
lambda: 0.05  success: false iterations: 200 final_error: 0.434743 max dq norm: 0.111803 condition number range: 32.1787 - 273.571
lambda: 0.1   success: false iterations: 200 final_error: 0.423401 max dq norm: 0.0902307 condition number range: 26.894 - 824.048
```

### Observations

- All lambda values failed to reach the tolerance within 200 iterations.
- Larger lambda values produced smaller final errors.
- Small lambda values caused very large condition numbers.
- `lambda = 0.01` reached a condition number as high as `3584.84`, indicating severe ill-conditioning.
- `lambda = 0.05` reduced the maximum condition number significantly.

### Conclusion

For difficult or possibly unreachable targets, larger damping can make the solver more stable.

A good IK solver should not only succeed on reachable targets, but also fail safely on difficult targets.

Safe failure means:

```text
no numerical explosion
no extremely large dq
clear success = false result
reasonable final error reporting
diagnostic information available
```

---

## Experiment D — dq Clamp Sweep

### Setup

```text
lambda = 0.01
target = difficult / possibly unreachable target
```

### Results

```text
max_delta_q ≈ 0.02 success: false iterations: 200 final_error: 0.52234  max dq norm: 0.0447214 condition number range: 22.9835 - 794.884
max_delta_q ≈ 0.05 success: false iterations: 200 final_error: 0.485255 max dq norm: 0.111803  condition number range: 23.2926 - 3584.84
max_delta_q ≈ 0.10 success: false iterations: 200 final_error: 0.469    max dq norm: 0.223607  condition number range: 16.1925 - 125.083
max_delta_q ≈ 0.20 success: false iterations: 200 final_error: 0.424687 max dq norm: 0.447214  condition number range: 12.3451 - 123.971
```

### Observations

- Increasing `max_delta_q` reduced final error.
- Smaller `max_delta_q` made the solver safer but more conservative.
- Larger `max_delta_q` allowed the solver to move farther in each iteration.
- The repeated structured values of `max dq norm` suggest that the clamp was active.
- Larger `max_delta_q` reduced final error for this difficult target, but may be unsafe for real robot execution.

### Conclusion

`max_delta_q` is a safety and stability parameter.

It is different from `lambda`.

```text
lambda:
    changes the least-squares solution direction and suppresses singular directions

step_size:
    scales the whole dq update

max_delta_q:
    limits the maximum update of each joint
```

These parameters should be tuned together.

---

## Overall Engineering Conclusions

### 1. IK convergence depends on target difficulty

Normal targets are easy to solve.

Far targets need more iterations.

Difficult or unreachable targets may fail, and the solver should fail safely.

---

### 2. Lambda controls damping

Lambda affects the balance between task-space error reduction and joint update stability.

A moderate lambda can sometimes converge faster than a very small lambda.

---

### 3. dq clamp controls safety

`dq clamp` prevents sudden large joint updates.

It can make the solver safer, but may slow convergence or increase final error for difficult targets.

---

### 4. Condition number is a useful diagnostic

Large condition number means the Jacobian is ill-conditioned.

It helps detect near-singular configurations and explain unstable IK behavior.

---

### 5. Solver diagnostics are important

A practical IK solver should report:

```text
success
iterations
final_error
max_dq_norm
condition_number_range
q_solution
```

This makes solver behavior easier to debug and evaluate.

---

## Interview High-Frequency Points

### Why does IK need dq clamp?

Because Jacobian-based IK can generate large joint updates near singularities, for far targets, or when the task is difficult. `dq clamp` limits the maximum joint update per iteration and improves safety and stability.

### Why do we monitor condition number?

Because condition number indicates how ill-conditioned the Jacobian is. A large condition number means the robot is close to singularity and IK may become unstable or sensitive to noise.

### Why can larger lambda be helpful for difficult targets?

Because larger lambda penalizes large joint updates and suppresses small singular value directions. This can prevent the solver from rushing into singular or unstable configurations.

### What is the difference between lambda, step_size, and max_delta_q?

```text
lambda:
    regularizes the least-squares solution

step_size:
    scales the computed dq

max_delta_q:
    clamps the maximum allowed update per joint
```

They all affect stability, but in different ways.

### Why should an IK solver handle failure?

Because real targets may be unreachable, unsafe, or outside the workspace. A practical solver should return diagnostic information instead of producing unstable commands or crashing.

---

## Current Status

Completed:

```text
FK
workspace sampling
workspace visualization
transform chain
geometric Jacobian
finite difference validation
position-only IK
pseudo-inverse IK
damped least-squares IK
IK solver refactor
lambda sweep
dq clamp sweep
condition number monitoring
IK stability experiments
```

The IK solver is now more than a simple demo. It has basic engineering stability analysis and diagnostic capability.

---

## Next Steps

- Implement Cartesian trajectory generation.
- Generate waypoints from start position to target position.
- Use IK to track multiple waypoints.
- Record desired path and actual end-effector path.
- Plot tracking error over time.
- Later extend position-only IK to full pose IK.
