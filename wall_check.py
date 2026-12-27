"""Static 3D check of the whole robot on a wall: what each foot has to hold and
what each servo has to carry.

Frame: x points up the wall, y to the side, z away from the wall. Each leg is the
leg of leg_model.py, turned about z to where it sits on the body.

The feet share the load as equal springs (least-squares solution of the six
equilibrium equations). Not included: the weight of single legs, bending, and
forces the feet press against each other sideways.
"""
import itertools
import numpy as np
from leg_model import link_frames, foot_position, mat, Rz

G = 9.81
M_ROBOT = 1.5              # kg, whole robot (same guess as torque_check.py)
STALL = 0.92               # N*m, same as torque_check.py
COM = np.array([0.0, 0.0, 20.0])   # mm, centre of mass from the middle of the hips

# Hip places on the body (mm) and the direction of each leg (degrees from "up").
BODIES = {
    "4 legs, diagonal": [(70, 50, 45), (70, -50, -45), (-70, 50, 135), (-70, -50, -135)],
    "6 legs, sideways": [(90, 50, 60), (90, -50, -60), (0, 50, 90), (0, -50, -90),
                         (-90, 50, 120), (-90, -50, -120)],
}
POSES = {"Neutral": (0, 20, -110), "Reaching": (0, 45, -60), "Close": (0, 45, -135)}


def leg(hip, q):
    """Foot point, and axis and point of the three servos, in the body frame."""
    M = mat(Rz(hip[2]), (hip[0], hip[1], 0))
    fr = link_frames(*q)
    foot = (M @ np.append(foot_position(*q), 1))[:3]
    joints = []
    for name, axis in (("C", 2), ("F", 1), ("T", 1)):
        T = M @ fr[name]
        joints.append((T[:3, axis], T[:3, 3]))
    return foot, joints


def solve(hips, q, holding, gravity=(-1, 0, 0)):
    """Force of the wall on each holding foot (N) and torque of its servos (N*m).
    gravity (0, 0, -1) is a floor instead of a wall."""
    W = M_ROBOT * G * np.array(gravity, float)
    legs = [leg(hips[i], q) for i in holding]
    A = np.zeros((6, 3 * len(legs)))
    for k, (p, _) in enumerate(legs):
        A[:3, 3 * k:3 * k + 3] = np.eye(3)
        x, y, z = p - COM
        A[3:, 3 * k:3 * k + 3] = [[0, -z, y], [z, 0, -x], [-y, x, 0]]
    F = np.linalg.lstsq(A, np.concatenate([-W, np.zeros(3)]), rcond=None)[0].reshape(-1, 3)
    T = np.array([[abs(a @ np.cross(p - o, f)) / 1000 for a, o in joints]
                  for (p, joints), f in zip(legs, F)])
    return F, T


def worst(hips, q, n):
    """Largest values over every choice of n holding feet (6 legs, 3 feet: the two tripods)."""
    sets = itertools.combinations(range(len(hips)), n)
    if len(hips) == 6 and n == 3:
        sets = [(0, 3, 4), (1, 2, 5)]
    pull, shear, torque = 0.0, 0.0, np.zeros(3)
    for holding in sets:
        F, T = solve(hips, q, holding)
        pull = max(pull, -F[:, 2].min())
        shear = max(shear, np.hypot(F[:, 0], F[:, 1]).max())
        torque = np.maximum(torque, T.max(0))
    return pull, shear, torque


if __name__ == "__main__":
    print(f"{M_ROBOT} kg on a wall, percent of {STALL} N*m\n")
    print("| Robot | Pose | Feet holding | Pull-off per foot | Along the wall per foot | Hip yaw | Femur | Knee |")
    print("|---|---|---|---|---|---|---|---|")
    for (name, hips), (pose, q) in itertools.product(BODIES.items(), POSES.items()):
        for n in sorted({3, len(hips) - 1, len(hips)}):
            pull, shear, t = worst(hips, q, n)
            pct = " | ".join(f"{v:.2f} N·m ({100 * v / STALL:.0f}%)" for v in t)
            print(f"| {name} | {pose} | {n} | {pull:.1f} N | {shear:.1f} N | {pct} |")
