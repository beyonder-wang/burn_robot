import numpy as np
import matplotlib.pyplot as plt
from matplotlib.gridspec import GridSpec


# =========================
# 1. UR5e approximate DH parameters
# Unit: meter
# =========================
# Standard DH parameters, approximate UR5e dimensions
A = np.array([0.0, -0.425, -0.3922, 0.0, 0.0, 0.0])
D = np.array([0.1625, 0.0, 0.0, 0.1333, 0.0997, 0.0996])
ALPHA = np.array([np.pi / 2, 0.0, 0.0, np.pi / 2, -np.pi / 2, 0.0])


def dh_transform(a, alpha, d, theta):
    """Standard DH transformation."""
    ct = np.cos(theta)
    st = np.sin(theta)
    ca = np.cos(alpha)
    sa = np.sin(alpha)

    return np.array([
        [ct, -st * ca,  st * sa, a * ct],
        [st,  ct * ca, -ct * sa, a * st],
        [0.0,     sa,      ca,      d],
        [0.0,    0.0,     0.0,    1.0],
    ])


def ur5e_fk(q):
    """
    Forward kinematics for UR5e.
    q: shape (6,)
    return: end-effector position, shape (3,)
    """
    T = np.eye(4)
    for i in range(6):
        T = T @ dh_transform(A[i], ALPHA[i], D[i], q[i])
    return T[:3, 3]


def rotz(theta):
    """Rotation matrix around Z axis."""
    c = np.cos(theta)
    s = np.sin(theta)
    return np.array([
        [c, -s, 0.0],
        [s,  c, 0.0],
        [0.0, 0.0, 1.0],
    ])


def transform_points(points, base_xyz, base_yaw):
    """
    Transform workspace points from robot base frame to world frame.
    """
    R = rotz(base_yaw)
    return points @ R.T + np.array(base_xyz)


def sample_workspace(n_samples=25000, seed=42):
    """
    Randomly sample UR5e joint configurations and compute end-effector positions.
    """
    rng = np.random.default_rng(seed)

    # Approximate joint limits for demonstration.
    # For PPT visualization, [-pi, pi] is enough.
    q_min = np.array([-np.pi, -np.pi, -np.pi, -np.pi, -np.pi, -np.pi])
    q_max = np.array([ np.pi,  np.pi,  np.pi,  np.pi,  np.pi,  np.pi])

    qs = rng.uniform(q_min, q_max, size=(n_samples, 6))
    pts = np.zeros((n_samples, 3))

    for i in range(n_samples):
        pts[i] = ur5e_fk(qs[i])

    return pts


# =========================
# 2. Scene layout
# Coordinate convention:
# X: along surgical bed
# Y: across surgical bed
# Z: height
# =========================
BED_Z = 0.80
BED_X_MIN, BED_X_MAX = -0.80, 0.80
BED_Y_MIN, BED_Y_MAX = -0.36, 0.36

# You can modify these base positions according to your Isaac Sim scene.
LEFT_BASE_POS = np.array([0.00, -0.85, BED_Z])
RIGHT_BASE_POS = np.array([0.00, 0.85, BED_Z])

# Yaw only affects display orientation.
LEFT_BASE_YAW = np.deg2rad(90)
RIGHT_BASE_YAW = np.deg2rad(-90)

# Burn target points on the bed surface
TARGETS = np.array([
    [-0.35, -0.10, BED_Z + 0.04],
    [ 0.00,  0.00, BED_Z + 0.04],
    [ 0.35,  0.12, BED_Z + 0.04],
])


# =========================
# 3. Generate workspace point clouds
# =========================
raw_pts = sample_workspace(n_samples=30000, seed=7)

left_pts = transform_points(raw_pts, LEFT_BASE_POS, LEFT_BASE_YAW)
right_pts = transform_points(raw_pts, RIGHT_BASE_POS, RIGHT_BASE_YAW)

# Filter points for cleaner PPT display
def filter_points(pts):
    mask = (
        (pts[:, 0] > -1.25) & (pts[:, 0] < 1.25) &
        (pts[:, 1] > -1.35) & (pts[:, 1] < 1.35) &
        (pts[:, 2] > 0.35) & (pts[:, 2] < 1.75)
    )
    return pts[mask]

left_pts = filter_points(left_pts)
right_pts = filter_points(right_pts)

# Downsample for plotting
rng = np.random.default_rng(0)
left_plot = left_pts[rng.choice(len(left_pts), size=min(9000, len(left_pts)), replace=False)]
right_plot = right_pts[rng.choice(len(right_pts), size=min(9000, len(right_pts)), replace=False)]


# =========================
# 4. Plot
# =========================
fig = plt.figure(figsize=(16, 9), dpi=200)
gs = GridSpec(2, 3, figure=fig, width_ratios=[2.2, 1.0, 1.0], height_ratios=[1, 1])

ax3d = fig.add_subplot(gs[:, 0], projection="3d")
ax_top = fig.add_subplot(gs[0, 1:])
ax_side = fig.add_subplot(gs[1, 1:])

fig.suptitle("Dual-arm Reachable Workspace", fontsize=26, fontweight="bold", y=0.96)

# ---- 3D point cloud ----
ax3d.scatter(left_plot[:, 0], left_plot[:, 1], left_plot[:, 2],
             s=2, alpha=0.18, label="Left UR5e workspace")
ax3d.scatter(right_plot[:, 0], right_plot[:, 1], right_plot[:, 2],
             s=2, alpha=0.18, label="Right UR5e workspace")

# Surgical bed plane
xx, yy = np.meshgrid([BED_X_MIN, BED_X_MAX], [BED_Y_MIN, BED_Y_MAX])
zz = np.ones_like(xx) * BED_Z
ax3d.plot_surface(xx, yy, zz, alpha=0.25, color="gray", edgecolor="black")

# Burn target points
ax3d.scatter(TARGETS[:, 0], TARGETS[:, 1], TARGETS[:, 2],
             s=90, marker="*", color="red", label="Burn target points")

# Robot bases
ax3d.scatter(*LEFT_BASE_POS, s=80, color="black", marker="s")
ax3d.scatter(*RIGHT_BASE_POS, s=80, color="black", marker="s")
ax3d.text(*LEFT_BASE_POS, "  Left base", fontsize=10)
ax3d.text(*RIGHT_BASE_POS, "  Right base", fontsize=10)

# Overlap region marker on bed
theta = np.linspace(0, 2 * np.pi, 200)
overlap_x = 0.55 * np.cos(theta)
overlap_y = 0.27 * np.sin(theta)
overlap_z = np.ones_like(theta) * (BED_Z + 0.025)
ax3d.plot(overlap_x, overlap_y, overlap_z, linestyle="--", linewidth=2.0, color="purple")
ax3d.text(0.10, 0.28, BED_Z + 0.08, "Overlap region", color="purple", fontsize=11)

ax3d.set_xlabel("X / m")
ax3d.set_ylabel("Y / m")
ax3d.set_zlabel("Z / m")
ax3d.set_xlim(-1.25, 1.25)
ax3d.set_ylim(-1.35, 1.35)
ax3d.set_zlim(0.35, 1.75)
ax3d.view_init(elev=24, azim=-52)
ax3d.set_title("3D Workspace Sampling", fontsize=15)
ax3d.legend(loc="upper left", fontsize=9)

# ---- Top view ----
ax_top.scatter(left_plot[:, 0], left_plot[:, 1], s=1, alpha=0.12, label="Left")
ax_top.scatter(right_plot[:, 0], right_plot[:, 1], s=1, alpha=0.12, label="Right")
ax_top.fill(
    [BED_X_MIN, BED_X_MAX, BED_X_MAX, BED_X_MIN],
    [BED_Y_MIN, BED_Y_MIN, BED_Y_MAX, BED_Y_MAX],
    alpha=0.20,
    color="gray",
    label="Surgical bed"
)
ax_top.scatter(TARGETS[:, 0], TARGETS[:, 1], s=80, marker="*", color="red")
ax_top.plot(overlap_x, overlap_y, linestyle="--", color="purple")
ax_top.set_title("Top View", fontsize=15)
ax_top.set_xlabel("X / m")
ax_top.set_ylabel("Y / m")
ax_top.set_aspect("equal", adjustable="box")
ax_top.grid(True, linestyle="--", alpha=0.4)
ax_top.legend(fontsize=8)

# ---- Side view ----
ax_side.scatter(left_plot[:, 0], left_plot[:, 2], s=1, alpha=0.12)
ax_side.scatter(right_plot[:, 0], right_plot[:, 2], s=1, alpha=0.12)
ax_side.plot([BED_X_MIN, BED_X_MAX], [BED_Z, BED_Z], linewidth=5, color="gray", alpha=0.5)
ax_side.scatter(TARGETS[:, 0], TARGETS[:, 2], s=80, marker="*", color="red")
ax_side.set_title("Side View", fontsize=15)
ax_side.set_xlabel("X / m")
ax_side.set_ylabel("Z / m")
ax_side.set_xlim(-1.25, 1.25)
ax_side.set_ylim(0.35, 1.75)
ax_side.grid(True, linestyle="--", alpha=0.4)

# Bottom formula and note
fig.text(
    0.5, 0.035,
    r"$\mathcal{W}_i=\{p_{ee}\ |\ p_{ee}=FK_i(q),\ q_{min}\leq q\leq q_{max}\}$"
    r"     $\mathcal{W}_{overlap}=\mathcal{W}_{left}\cap\mathcal{W}_{right}$",
    ha="center",
    fontsize=15
)

fig.text(
    0.5, 0.010,
    "Workspace visualization generated by kinematic sampling of two UR5e arms.",
    ha="center",
    fontsize=11
)

plt.tight_layout(rect=[0.02, 0.06, 0.98, 0.93])
plt.savefig("dual_ur5e_workspace.png", dpi=300)
plt.show()

print("Saved figure: dual_ur5e_workspace.png")