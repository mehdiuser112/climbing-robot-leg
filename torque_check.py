"""Static torque check for the femur and knee servos (simple 2D estimate)."""
from leg_model import link_frames, foot_position

M_ROBOT = 1.5        # kg, whole robot (guess - change it)
LEGS_HOLDING = 3     # legs carrying the load at once
STALL = 0.92         # N*m, MG996R stall torque at 4.8 V (~1.08 N*m at 6 V)
F = M_ROBOT * 9.81 / LEGS_HOLDING

print(f"Load per foot: {F:.2f} N (vertical)\n")
for q in [(0, 20, -110), (0, 0, -90), (0, 45, -60), (0, 0, 0)]:
    fr = link_frames(*q)
    ft = foot_position(*q)
    t_femur = F * abs(ft[0] - fr["F"][0, 3]) / 1000
    t_knee = F * abs(ft[0] - fr["T"][0, 3]) / 1000
    print(f"q={q}: femur {t_femur:.2f} N*m ({100*t_femur/STALL:.0f}% of stall), "
          f"knee {t_knee:.2f} N*m ({100*t_knee/STALL:.0f}% of stall)")
