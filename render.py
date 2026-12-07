"""Renders, workspace plot and a step-cycle animation (matplotlib only)."""
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from mpl_toolkits.mplot3d.art3d import Poly3DCollection
from matplotlib.animation import FuncAnimation, PillowWriter
from leg_model import build_parts, link_frames, inverse_kinematics, foot_position, L1, L2, L3, ZF

OUT = "output"
parts = build_parts()
LIGHT = np.array([0.4, -0.6, 0.7]); LIGHT /= np.linalg.norm(LIGHT)

# tessellate once in each part's own frame
MESH = {}
for n, (s, f, printed, col) in parts.items():
    v, t = s.tessellate(0.4, 0.4)
    MESH[n] = (np.array([[p.x, p.y, p.z] for p in v]), np.array(t), f, np.array(col))


def tris(q):
    fr = link_frames(*q)
    polys, cols = [], []
    for n, (V, T, f, col) in MESH.items():
        M = fr[f]
        Vw = V @ M[:3, :3].T + M[:3, 3]
        tri = Vw[T]
        nrm = np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0])
        nrm /= np.linalg.norm(nrm, axis=1, keepdims=True) + 1e-12
        shade = 0.35 + 0.65 * np.abs(nrm @ LIGHT)
        polys.append(tri)
        cols.append(np.clip(col[None, :] * shade[:, None], 0, 1))
    return np.concatenate(polys), np.concatenate(cols)


def setup(ax, elev=22, azim=-60, lim=((-60, 230), (-120, 120), (-130, 120))):
    ax.set_xlim(*lim[0]); ax.set_ylim(*lim[1]); ax.set_zlim(*lim[2])
    ax.set_box_aspect([lim[0][1] - lim[0][0], lim[1][1] - lim[1][0], lim[2][1] - lim[2][0]])
    ax.view_init(elev=elev, azim=azim)
    ax.set_xlabel("x (mm)"); ax.set_ylabel("y (mm)"); ax.set_zlabel("z (mm)")


def draw(ax, q):
    P, C = tris(q)
    pc = Poly3DCollection(P, facecolors=C, edgecolors="none", linewidths=0)
    ax.add_collection3d(pc)
    return pc


# ---------- 1. hero render ----------
fig = plt.figure(figsize=(12, 7), dpi=130)
for i, (q, ttl, ea) in enumerate([((0, 20, -110), "Neutral pose  q = (0°, 20°, -110°)", (22, -60)),
                                    ((35, 45, -70), "Reaching  q = (35°, 45°, -70°)", (18, -35))]):
    ax = fig.add_subplot(1, 2, i + 1, projection="3d")
    draw(ax, q); setup(ax, *ea)
    ft = foot_position(*q); ax.scatter(*ft, color="k", s=20)
    ax.set_title(ttl, fontsize=11)
fig.suptitle("3-DOF climbing-robot leg (MG996R servos)  |  L1=60, L2=90, L3=130 mm", fontsize=13)
plt.tight_layout(); plt.savefig(f"{OUT}/render_leg.png"); plt.close()

# ---------- 2. printed parts laid out ----------
fig = plt.figure(figsize=(14, 4.2), dpi=120)
printed = [n for n in parts if parts[n][2]]
for i, n in enumerate(printed):
    V, T, f, col = MESH[n]
    ax = fig.add_subplot(1, len(printed), i + 1, projection="3d")
    tri = V[T]
    nrm = np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0])
    nrm /= np.linalg.norm(nrm, axis=1, keepdims=True) + 1e-12
    shade = 0.35 + 0.65 * np.abs(nrm @ LIGHT)
    ax.add_collection3d(Poly3DCollection(tri, facecolors=np.clip(col * shade[:, None], 0, 1), edgecolors="none"))
    lo, hi = V.min(0), V.max(0); c = (lo + hi) / 2; r = (hi - lo).max() / 2
    ax.set_xlim(c[0] - r, c[0] + r); ax.set_ylim(c[1] - r, c[1] + r); ax.set_zlim(c[2] - r, c[2] + r)
    ax.set_box_aspect([1, 1, 1]); ax.view_init(25, -55); ax.set_axis_off()
    ax.set_title(f"{n}\n{(hi - lo).round(0).astype(int)} mm", fontsize=10)
plt.suptitle("Printed parts (4)", fontsize=12); plt.tight_layout()
plt.savefig(f"{OUT}/render_parts.png"); plt.close()

# ---------- 3. workspace (within servo ranges) ----------
Q1 = (-60, 60); Q2 = (-60, 90); Q3 = (-130, 30)
q2s = np.linspace(*Q2, 90); q3s = np.linspace(*Q3, 90)
side = np.array([foot_position(0, a, b) for a in q2s for b in q3s])
q1s = np.linspace(*Q1, 60)
top = np.array([foot_position(a, 20, b) for a in q1s for b in q3s[::3]])
fig, axs = plt.subplots(1, 2, figsize=(13, 5.5), dpi=120)
axs[0].scatter(side[:, 0], side[:, 2], s=2, c="tab:blue", alpha=0.35)
for q in [(0, 20, -110), (0, 0, -90), (0, 60, -40)]:
    fr = link_frames(*q)
    pts = np.array([[0, 0, 0], [L1, 0, ZF], fr["T"][:3, 3], foot_position(*q)])
    axs[0].plot(pts[:, 0], pts[:, 2], "-o", lw=2)
axs[0].axhline(-75.7, color="gray", ls="--", lw=1); axs[0].text(5, -72, "wall / ground at neutral stance", fontsize=8, color="gray")
axs[0].set_title(f"Side view (q1=0): foot reach\nq2 {Q2}, q3 {Q3}"); axs[0].set_xlabel("x (mm)"); axs[0].set_ylabel("z (mm)")
axs[0].set_aspect("equal"); axs[0].grid(alpha=0.3)
axs[1].scatter(top[:, 0], top[:, 1], s=2, c="tab:orange", alpha=0.35)
axs[1].set_title(f"Top view (q2=20°): foot reach\nq1 {Q1}, q3 {Q3}"); axs[1].set_xlabel("x (mm)"); axs[1].set_ylabel("y (mm)")
axs[1].set_aspect("equal"); axs[1].grid(alpha=0.3)
plt.tight_layout(); plt.savefig(f"{OUT}/workspace.png"); plt.close()

# ---------- 4. step cycle animation using IK ----------
# Foot moves in a straight stance line on the wall (z = -75), then lifts and swings back.
N = 48
path = []
x0, z0, half = 155.0, -75.7, 50.0
for i in range(N):
    s = i / N
    if s < 0.6:                       # stance: foot on surface, slides backward (robot moves forward)
        u = s / 0.6
        path.append((x0, half - 2 * half * u, z0))
    else:                             # swing: lift and return
        u = (s - 0.6) / 0.4
        path.append((x0, -half + 2 * half * u, z0 + 45 * np.sin(np.pi * u)))
qs = [inverse_kinematics(*p) for p in path]
assert all(q is not None for q in qs)

fig = plt.figure(figsize=(7.5, 6), dpi=90)
ax = fig.add_subplot(projection="3d")
pathA = np.array(path)


def frame(i):
    ax.cla()
    setup(ax, 20, -50 + 0.6 * i, lim=((-60, 220), (-130, 130), (-120, 110)))
    draw(ax, qs[i])
    ax.plot(pathA[:, 0], pathA[:, 1], pathA[:, 2], "k--", lw=0.8)
    xx, yy = np.meshgrid([90, 200], [-110, 110])
    ax.plot_surface(xx, yy, np.full_like(xx, z0 - 0.5, dtype=float), color="lightgray", alpha=0.3)
    q = qs[i]
    ax.set_title(f"IK step cycle   q1={q[0]:5.1f}°  q2={q[1]:5.1f}°  q3={q[2]:6.1f}°", fontsize=10)
    return []


anim = FuncAnimation(fig, frame, frames=N, blit=False)
anim.save(f"{OUT}/step_cycle.gif", writer=PillowWriter(fps=12))
plt.close()
print("max joint ranges in cycle:", np.array(qs).min(0).round(1), np.array(qs).max(0).round(1))
