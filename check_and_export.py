"""Pose the leg, check for collisions between parts, export STEP / STL files."""
import itertools, os, json
import numpy as np
import cadquery as cq
from leg_model import build_parts, link_frames, apply, foot_position

OUT = "output"
os.makedirs(f"{OUT}/stl_print", exist_ok=True)
os.makedirs(f"{OUT}/step", exist_ok=True)

parts = build_parts()


def posed(q):
    fr = link_frames(*q)
    return {n: apply(s, fr[f]) for n, (s, f, _, _) in parts.items()}


# Pairs that are SUPPOSED to touch (screwed/bolted faces) are allowed contact but not overlap.
POSES = {
    "neutral (0, 20, -110)": (0, 20, -110),
    "femur level, tibia down": (0, 0, -90),
    "reach forward up": (40, 45, -60),
    "reach back low": (-40, -30, -120),
    "leg raised high": (0, 70, -40),
    "leg tucked": (0, 50, -140),
    "hip yaw +90": (90, 20, -110),
    "hip yaw -90": (-90, 20, -110),
}

report = {}
for label, q in POSES.items():
    P = posed(q)
    hits = []
    for a, b in itertools.combinations(P, 2):
        v = P[a].intersect(P[b]).Volume()
        if v > 1.0:
            hits.append((a, b, round(v, 1)))
    report[label] = {"angles": q, "foot_mm": [round(float(x), 1) for x in foot_position(*q)], "collisions": hits}
    print(label, report[label])

json.dump(report, open(f"{OUT}/collision_report.json", "w"), indent=2)

# ---- exports ----
# printable parts in their own frames (lay them flat in your slicer)
for n, (s, f, printed, c) in parts.items():
    if printed:
        cq.exporters.export(s, f"{OUT}/stl_print/{n}.stl", tolerance=0.05, angularTolerance=0.1)
        cq.exporters.export(s, f"{OUT}/step/{n}.step")

# full assembly at neutral pose with colours
asm = cq.Assembly(name="zbot_leg")
for n, s in posed(POSES["neutral (0, 20, -110)"]).items():
    asm.add(s, name=n, color=cq.Color(*parts[n][3]))
asm.save(f"{OUT}/step/leg_assembly_neutral.step")
print("exported")
