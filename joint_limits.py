"""Sweep each joint (others at neutral) and find where parts start to collide."""
import itertools, json
from leg_model import build_parts, link_frames, apply
parts = build_parts()
NEUTRAL = [0, 20, -110]

def collides(q):
    fr = link_frames(*q)
    P = {n: apply(s, fr[f]) for n, (s, f, _, _) in parts.items()}
    for a, b in itertools.combinations(P, 2):
        if parts[a][1] == parts[b][1]:
            continue  # same rigid body
        if P[a].intersect(P[b]).Volume() > 1.0:
            return f"{a} x {b}"
    return None

limits = {}
for j, rng in [(0, range(0, 181, 5)), (1, range(0, 121, 5)), (2, range(-110, 31, 5))]:
    for sign in (+1, -1):
        last_ok = NEUTRAL[j]
        hit = None
        vals = [NEUTRAL[j] + sign * abs(v - NEUTRAL[j]) for v in rng] if j != 2 else None
        steps = range(5, 181, 5)
        for d in steps:
            q = list(NEUTRAL); q[j] = NEUTRAL[j] + sign * d
            c = collides(q)
            if c:
                hit = c; break
            last_ok = q[j]
        limits[f"q{j+1} {'+' if sign>0 else '-'}"] = (last_ok, hit)
        print(f"q{j+1} {'+' if sign>0 else '-'}: free up to {last_ok} deg, then {hit}")
json.dump(limits, open("output/joint_limits.json", "w"), indent=2)
