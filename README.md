# Climbing Robot Leg — 3-DOF, 3D-printable (MG996R servos)

A 3-joint robot leg designed for a multi-legged climbing robot. It's fully parametric: change a number in `leg_model.py` and every part updates.

![leg](output/render_leg.png)

## Key numbers
| | |
|---|---|
| Joints | 3: hip yaw (coxa), hip pitch (femur), knee (tibia) |
| Link lengths | L1 = 60 mm, L2 = 90 mm, L3 = 130 mm |
| Actuators | 3 × MG996R (or any servo with the same 40×20 mm body) |
| Printed parts | 4: `body_mount`, `coxa_link`, `femur_link`, `tibia_link` |
| Neutral stance | foot 145 mm out, 76 mm below the hip |
| Collision-free range (tested) | hip yaw ±120°, femur −70°…+130°, knee −130°…+70° |

## Design decisions
1. **Every joint is supported on both sides.** A servo horn alone is weak because it bends the servo shaft. Each servo sits in a printed **cage**. The cage has a pivot boss on the back, on the same axis as the shaft. The next link is a **U-bracket**: one side bolts to the horn, and the other side turns on an M3 bolt in that boss. The servo only provides torque and no longer carries the bending load.
2. **Servo cage.** It holds the servo by its mounting tabs (4 × M3) with 0.3 mm clearance. It has a slot for the cable and a 4 mm hole for an M3 heat-set insert.
3. **The femur carries the knee servo near the knee**, with the servo body pointing back along the femur. That keeps the mass close to the hip and reduces femur torque.
4. **Foot**: a rounded tip with an M6 tapped hole, so you can screw in a suction cup stud or a rubber foot. Swap the foot to test different ways of gripping.
5. **Lightening holes** in the coxa post, femur spine and tibia beam.

## Checks I ran
- **Collisions**: the parts were placed in 8 poses and the overlap volume of every pair of parts was computed. Then each joint was swept to find the angle where parts start to hit. Results are in `output/collision_report.json` and `output/joint_limits.json`.
- **Inverse kinematics**: `inverse_kinematics(x, y, z)` in `leg_model.py` is an exact solution and was checked round-trip against forward kinematics. The animation below is driven by it: the foot slides along the surface (stance), then lifts and swings back.
- **Reach**: `output/workspace.png`.
- **Torque** (`torque_check.py`), for a 1.5 kg robot with 3 feet holding:

| Pose | Femur servo | Knee servo |
|---|---|---|
| Neutral (0°, 20°, −110°) | 0.41 N·m (45% of stall) | ~0 |
| Reaching (0°, 45°, −60°) | 0.93 N·m (101% ⚠) | 0.62 N·m (67%) |
| Fully stretched | 1.08 N·m (117% ⚠) | 0.64 N·m (69%) |

**What this means:** the MG996R is fine near the neutral pose, but it can't hold the robot with the leg stretched out. Possible fixes: keep the gait close to neutral, run the servos at 6 V, use a stronger servo (for example DS3218, about 2 N·m), or make L3 shorter.

- **On a wall** (`wall_check.py`): all holding feet and all three servos in 3D. The weight now pulls along the wall, so the **hip yaw** servo carries it, over the whole reach of the leg. The knee, which has almost nothing to do on the floor in the neutral pose, works as well.

| 1.5 kg, neutral pose | Feet holding | Pull-off per foot | Hip yaw | Femur | Knee |
|---|---|---|---|---|---|
| 4 legs | 3 | 4.1 N | 0.67 N·m (73%) | 0.38 N·m (41%) | 0.51 N·m (56%) |
| 6 legs | 3 | 4.3 N | 0.90 N·m (98% ⚠) | 0.08 N·m (9%) | 0.37 N·m (41%) |
| 6 legs | 5 | 3.5 N | 0.50 N·m (54%) | 0.15 N·m (17%) | 0.22 N·m (24%) |

![step cycle](output/step_cycle.gif)

## Files
```
leg_model.py          all geometry + forward/inverse kinematics (CadQuery)
check_and_export.py   collision check + STEP/STL export
joint_limits.py       joint sweep -> collision-free ranges
torque_check.py       static servo torque estimate
wall_check.py         forces on the feet and servo torques on a wall (3D)
render.py             renders, workspace plot, IK animation
output/step/          STEP files (open in Onshape / Fusion / SolidWorks)
output/stl_print/     STL files ready to slice
```
Rebuild everything: `pip install cadquery matplotlib`, then `python check_and_export.py && python render.py`.

## Open it in Onshape / Fusion
Import `output/step/leg_assembly_neutral.step` (the full assembly) or the separate part STEPs. In Onshape: *Create → Import*.

## Bill of materials
| Qty | Item |
|---|---|
| 3 | MG996R servo + round horn |
| 12 | M3 × 10 screws + nuts (servo tabs) |
| 3 | M3 × 12 bolts (pivots) + 3 M3 heat-set inserts |
| 12 | M2 × 6 screws (horn to link) |
| 4 | M3 screws to fix the body mount to the chassis |
| 1 | Suction cup with M6 stud, or a rubber foot |
| — | PLA or PETG, about 150 g |

## Printing
PETG if you have it, 0.2 mm layers, 4 walls, 30–40% gyroid infill. Lay each part on its largest flat face. Supports are needed under the U-bracket hubs and the cages.

## Before printing — known limits
- The servo dimensions are **approximate**. Measure your MG996R with calipers and update `S_*`, `TAB_*` and `HORN_HOLE_R` at the top of `leg_model.py`. The horn hole pattern is different between sellers.
- The renders are simple matplotlib previews, not photorealistic.
- `torque_check.py` is a static, 2D, vertical-load estimate for the floor. `wall_check.py` is static and 3D for a wall. It shares the load as if all feet were equal springs, and leaves out the weight of single legs and bending. Body size, hip places and centre of mass at the top of the file are guesses: change them to your robot.
- Next steps: FEA on the femur U-bracket, foot adhesion tests, and loading the leg into a PyBullet/MuJoCo simulation.

## How this was made
A learning project for climbing robots and robot hardware. The parametric model, kinematics and analysis scripts were made with AI help (Claude by Anthropic). Next steps: rebuild the parts by hand in Fusion 360, then print, assemble and test the leg.

## Status
- [x] Parametric CAD, collision check, inverse kinematics, torque estimate
- [ ] Rebuild in Fusion 360
- [ ] Print + assemble
- [ ] Foot adhesion tests (suction / magnet / spines)
