import pandas as pd
import matplotlib.pyplot as plt

data = pd.read_csv("trajectory_points.csv")

x = data["x"]
y = data["y"]
z = data["z"]
t = data["time"]

fig = plt.figure(figsize=(10, 8))

ax = fig.add_subplot(111, projection="3d")
ax.plot(x, y, z, linewidth=2, label="Cartesian trajectory")
ax.scatter(x.iloc[0], y.iloc[0], z.iloc[0], s=60, label="Start")
ax.scatter(x.iloc[-1], y.iloc[-1], z.iloc[-1], s=60, label="Target")

ax.set_title("PUMA560 Cartesian Trajectory")
ax.set_xlabel("X (m)")
ax.set_ylabel("Y (m)")
ax.set_zlabel("Z (m)")
ax.legend()

plt.tight_layout()
plt.savefig("cartesian_trajectory_3d.png", dpi=300)
plt.show()

speed = (data["vx"]**2 + data["vy"]**2 + data["vz"]**2) ** 0.5

plt.figure(figsize=(10, 5))
plt.plot(t, speed, linewidth=2)
plt.title("Trajectory Speed Profile")
plt.xlabel("Time (s)")
plt.ylabel("Speed (m/s)")
plt.grid(True)
plt.tight_layout()
plt.savefig("trajectory_speed_profile.png", dpi=300)
plt.show()