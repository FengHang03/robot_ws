import pandas as pd
import matplotlib.pyplot as plt

data = pd.read_csv("puma560_samples.csv")

required_columns = {"x", "y", "z"}
if not required_columns.issubset(data.columns):
    raise ValueError(f"CSV must contain columns {required_columns}")

x = data["x"]
y = data["y"]
z = data["z"]

fig = plt.figure(figsize=(14, 10))

ax = fig.add_subplot(221, projection="3d")
ax.scatter(x, y, z, s=1, alpha=0.25)
ax.set_title("PUMA 560 Workspace")
ax.set_xlabel("X (m)")
ax.set_ylabel("Y (m)")
ax.set_zlabel("Z (m)")

axy = fig.add_subplot(222)
axy.scatter(x, y, s=1, alpha=0.25)
axy.set_title("PUMA 560 XY Workspace")
axy.set_xlabel("X (m)")
axy.set_ylabel("Y (m)")
axy.axis("equal")
axy.grid(True)

axz = fig.add_subplot(223)
axz.scatter(x, z, s=1, alpha=0.25)
axz.set_title("PUMA 560 XZ Workspace")
axz.set_xlabel("X (m)")
axz.set_ylabel("Z (m)")
axz.axis("equal")
axz.grid(True)

ayz = fig.add_subplot(224)
ayz.scatter(y, z, s=1, alpha=0.25)
ayz.set_title("PUMA 560 YZ Workspace")
ayz.set_xlabel("Y (m)")
ayz.set_ylabel("Z (m)")
ayz.axis("equal")
ayz.grid(True)

plt.tight_layout()
plt.savefig("PUMA560_Workspace_AllViews.png", dpi=300, bbox_inches="tight")
plt.show()