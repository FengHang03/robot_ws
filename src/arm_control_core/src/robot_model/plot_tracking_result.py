import pandas as pd
import matplotlib.pyplot as plt
import numpy as np

data = pd.read_csv("tracking_result.csv")

t = data["time"]

desired_x = data["desired_x"]
desired_y = data["desired_y"]
desired_z = data["desired_z"]

actual_x = data["actual_x"]
actual_y = data["actual_y"]
actual_z = data["actual_z"]

joint_names = ["q1", "q2", "q3", "q4", "q5", "q6"]

q = data[joint_names].to_numpy()

# dt from time array
dt = np.mean(np.diff(t))

q_dot = np.gradient(q, dt, axis=0)
q_ddot = np.gradient(q_dot, dt, axis=0)

error = data["tracking_error"]

fig = plt.figure(figsize=(10, 8))
ax = fig.add_subplot(111, projection="3d")

ax.plot(
    desired_x,
    desired_y,
    desired_z,
    linewidth=2,
    label="Desired trajectory"
)

ax.plot(
    actual_x,
    actual_y,
    actual_z,
    linewidth=2,
    label="Actual trajectory"
)

# set the 散点图
ax.scatter(
    desired_x.iloc[0],
    desired_y.iloc[0],
    desired_z.iloc[0],
    s=60,
    label="Start"
)

ax.scatter(
    desired_x.iloc[-1],
    desired_y.iloc[-1],
    desired_z.iloc[-1],
    s=60,
    label="Target"
)

ax.set_title("Desired vs Actual Cartesian Trajectory")
ax.set_xlabel("X(m)")
ax.set_ylabel("Y(m)")
ax.set_zlabel("Z(m)")
ax.legend()

plt.tight_layout()
plt.savefig("desired_vs_actual_trajectory.png", dpi=300)
plt.show()

plt.figure(figsize=(10, 5))
plt.plot(t, error, linewidth=2)
plt.ylim(0, 1.2e-4)
plt.title("IK Trajectory Tracking Error")
plt.xlabel("Time (s)")
plt.ylabel("Tracking Error (m)")
plt.grid(True)
plt.tight_layout()
plt.savefig("tracking_error_plot.png", dpi=300)
plt.show()

# 1. joint position
plt.figure(figsize=(12, 6))
for i, name in enumerate(joint_names):
    plt.plot(t, q[:,i], label=name)

plt.title("Joint Positions")
plt.xlabel("Time (s)")
plt.ylabel("Joint Position (rad)")
plt.grid(True)
plt.legend()
plt.tight_layout()
plt.savefig("joint_positions.png", dpi=300)
plt.show()

# 2. Joint velocities
plt.figure(figsize=(12, 6))
for i, name in enumerate(joint_names):
    plt.plot(t, q_dot[:, i], label=f"{name}_dot")

plt.title("Joint Velocities")
plt.xlabel("Time (s)")
plt.ylabel("Joint Velocity (rad/s)")
plt.grid(True)
plt.legend()
plt.tight_layout()
plt.savefig("joint_velocities.png", dpi=300)
plt.show()

# 3. Joint accelerations
plt.figure(figsize=(12, 6))
for i, name in enumerate(joint_names):
    plt.plot(t, q_ddot[:, i], label=f"{name}_ddot")

plt.title("Joint Accelerations")
plt.xlabel("Time (s)")
plt.ylabel("Joint Acceleration (rad/s²)")
plt.grid(True)
plt.legend()
plt.tight_layout()
plt.savefig("joint_accelerations.png", dpi=300)
plt.show()

# Summary statistics
print("Joint trajectory summary:")
for i, name in enumerate(joint_names):
    print(
        f"{name}: "
        f"min={q[:, i].min():.6f}, max={q[:, i].max():.6f}, "
        f"max|q_dot|={np.max(np.abs(q_dot[:, i])):.6f}, "
        f"max|q_ddot|={np.max(np.abs(q_ddot[:, i])):.6f}"
    )
    