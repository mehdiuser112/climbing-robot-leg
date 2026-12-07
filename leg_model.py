"""
3-DOF climbing-robot leg (coxa / femur / tibia) driven by MG996R servos.
Parametric CadQuery model. All units in mm, angles in degrees.

Link frames (each part is modeled in its own frame):
  B  base frame    : origin on coxa (hip-yaw) axis, at top face of coxa servo body. z up, x outward.
  C  coxa frame    : B rotated by q1 about z.
  F  femur frame   : in C at (L1, 0, ZF), rotated about y. x points along the femur.
  T  tibia frame   : in F at (L2, 0, 0), rotated about y. x points along the tibia to the foot.
  Foot tip         : (L3, 0, 0) in T.
"""
import numpy as np
import cadquery as cq

# ---------------- main parameters ----------------
L1 = 60.0     # coxa length  (hip-yaw axis -> femur axis)
L2 = 90.0     # femur length (femur axis -> knee axis)
L3 = 130.0    # tibia length (knee axis -> foot tip)
ZF = 23.5     # height of femur axis above coxa servo top face

WALL = 4.0    # printed plate thickness
CLR = 0.3     # clearance around servo body
SCREW_M3 = 3.3
INSERT_M3 = 4.0   # hole for M3 heat-set insert
HORN_HOLE_R = 8.0 # radius of the 4 horn screw holes (CHECK against your horn)

# ---------------- MG996R approximate geometry (servo local frame) ----------------
# Servo local frame: origin on output shaft axis, on top face of the body.
# Shaft points +z. Body extends toward -x.  (Verify with calipers!)
S_LEN, S_WID, S_H = 40.7, 19.7, 36.5
S_XMIN, S_XMAX = -30.7, 10.0
S_XC = (S_XMIN + S_XMAX) / 2           # body centre in x  (-10.35)
TAB_LEN, TAB_T = 54.5, 2.5
TAB_Z0 = -9.5                           # bottom of mounting tabs
TAB_HOLE_DX, TAB_HOLE_DY = 49.5, 10.0
HORN_R, HORN_Z0, HORN_Z1 = 12.0, 4.0, 6.5   # round horn disc
HW = S_WID / 2 + CLR                    # half width of cage opening (10.15)


# ---------------- helpers ----------------
def box(x0, x1, y0, y1, z0, z1):
    return cq.Solid.makeBox(x1 - x0, y1 - y0, z1 - z0, cq.Vector(x0, y0, z0))


def cyl(r, p0, p1):
    p0, p1 = np.array(p0, float), np.array(p1, float)
    d = p1 - p0
    h = np.linalg.norm(d)
    return cq.Solid.makeCylinder(r, h, cq.Vector(*p0), cq.Vector(*(d / h)))


def fuse(*shapes):
    s = shapes[0]
    for t in shapes[1:]:
        s = s.fuse(t)
    return s.clean()


def cut(a, *tools):
    for t in tools:
        a = a.cut(t)
    return a.clean()


def mat(R=np.eye(3), t=(0, 0, 0)):
    M = np.eye(4)
    M[:3, :3] = R
    M[:3, 3] = t
    return M


def Rz(deg):
    a = np.radians(deg); c, s = np.cos(a), np.sin(a)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])


def Ry(deg):
    a = np.radians(deg); c, s = np.cos(a), np.sin(a)
    return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])


def apply(shape, M):
    from OCP.gp import gp_Trsf
    from OCP.BRepBuilderAPI import BRepBuilderAPI_Transform
    t = gp_Trsf()
    t.SetValues(*[float(v) for v in M[:3, :].ravel()])
    return cq.Shape.cast(BRepBuilderAPI_Transform(shape.wrapped, t, True).Shape())


# Servo mounted "sideways": shaft along +y of the parent link, body toward parent's -x
R_SIDE = np.array([[1, 0, 0], [0, 0, 1], [0, -1, 0]], float)
SIDE_TOP_Y = 18.0   # y of servo top face (centres the servo + horn between the U-bracket plates)


# ---------------- servo dummy (not printed) ----------------
def servo_dummy():
    body = box(S_XMIN, S_XMAX, -S_WID / 2, S_WID / 2, -S_H, 0)
    tabs = box(S_XC - TAB_LEN / 2, S_XC + TAB_LEN / 2, -S_WID / 2, S_WID / 2, TAB_Z0, TAB_Z0 + TAB_T)
    holes = [cyl(2.3, (S_XC + sx * TAB_HOLE_DX / 2, sy * TAB_HOLE_DY / 2, TAB_Z0 - 1),
                 (S_XC + sx * TAB_HOLE_DX / 2, sy * TAB_HOLE_DY / 2, TAB_Z0 + TAB_T + 1))
             for sx in (-1, 1) for sy in (-1, 1)]
    boss = cyl(6.5, (0, 0, 0), (0, 0, 1.5))
    spline = cyl(2.9, (0, 0, 1.5), (0, 0, HORN_Z0))
    return cut(fuse(body, tabs, boss, spline), *holes)


def horn_dummy():
    return cyl(HORN_R, (0, 0, HORN_Z0), (0, 0, HORN_Z1))


# ---------------- printed servo cage (in servo local frame) ----------------
def servo_cage():
    """Holds the servo by its tabs and gives a coaxial pivot boss under the servo,
    so the next link is supported on BOTH sides (horn + pivot bolt)."""
    zc0, zc1 = TAB_Z0 - WALL, TAB_Z0                      # cradle plate
    cradle = box(S_XC - 31, S_XC + 31, -15, 15, zc0, zc1)
    opening = box(S_XMIN - CLR, S_XMAX + CLR, -HW, HW, zc0 - 1, zc1 + 1)
    tab_holes = [cyl(SCREW_M3 / 2, (S_XC + sx * TAB_HOLE_DX / 2, sy * TAB_HOLE_DY / 2, zc0 - 1),
                     (S_XC + sx * TAB_HOLE_DX / 2, sy * TAB_HOLE_DY / 2, zc1 + 1))
                 for sx in (-1, 1) for sy in (-1, 1)]
    zb1 = -S_H - CLR                                       # back plate top
    zb0 = zb1 - WALL + 0.3
    wx0, wx1 = S_XMIN - 3.3, S_XMAX + 3.0
    walls = [box(wx0, wx1, HW, HW + 3, zb0, zc0), box(wx0, wx1, -HW - 3, -HW, zb0, zc0)]
    back = box(wx0, wx1, -HW - 3, HW + 3, zb0, zb1)
    boss = cyl(6.0, (0, 0, zb0), (0, 0, zb0 - 4.0))
    insert = cyl(INSERT_M3 / 2, (0, 0, zb0 - 4.1), (0, 0, zb0 + 2.0))
    wire_slot = box(wx0 - 1, S_XMIN + 8, -5, 5, zb0 - 1, zb1 + 1)   # cable exit
    cage = fuse(cradle, *walls, back, boss)
    return cut(cage, opening, *tab_holes, insert, wire_slot)


CAGE_BOSS_Z = -S_H - CLR - WALL + 0.3 - 4.0   # bottom of pivot boss in servo frame (-44.5)


# ---------------- U-bracket hub (used by femur and tibia) ----------------
def u_bracket(bar_len=44.0, half_h=12.0, hub_r=14.0, bridge_x=(32.0, 44.0)):
    """Two side plates: one bolts to the servo horn (+y side), one rides on the
    pivot bolt in the cage boss (-y side). Joined by a bridge block."""
    y_horn0 = SIDE_TOP_Y + HORN_Z1                 # 24.5
    y_horn1 = y_horn0 + WALL
    y_back1 = SIDE_TOP_Y + CAGE_BOSS_Z - 0.2       # -26.7
    y_back0 = y_back1 - WALL

    def plate(y0, y1):
        return fuse(cyl(hub_r, (0, y0, 0), (0, y1, 0)),
                    box(0, bar_len, y0, y1, -half_h, half_h))

    horn_plate = plate(y_horn0, y_horn1)
    back_plate = plate(y_back0, y_back1)
    bridge = box(bridge_x[0], bridge_x[1], y_back0, y_horn1, -half_h, half_h)
    u = fuse(horn_plate, back_plate, bridge)
    # horn screw holes + centre access hole, pivot bolt hole
    holes = [cyl(3.0, (0, y_horn0 - 1, 0), (0, y_horn1 + 1, 0))]
    for k in range(4):
        a = np.radians(45 + 90 * k)
        holes.append(cyl(1.1, (HORN_HOLE_R * np.cos(a), y_horn0 - 1, HORN_HOLE_R * np.sin(a)),
                         (HORN_HOLE_R * np.cos(a), y_horn1 + 1, HORN_HOLE_R * np.sin(a))))
    holes.append(cyl(SCREW_M3 / 2, (0, y_back0 - 1, 0), (0, y_back1 + 1, 0)))
    return cut(u, *holes), (y_back0, y_horn1)


# ---------------- printed parts ----------------
def body_mount():
    """Frame B. Holds the coxa servo (shaft up) and bolts to the robot chassis."""
    cage = servo_cage()                    # servo local == B
    x0 = S_XC - 31
    plate = box(x0 - WALL, x0, -25, 25, CAGE_BOSS_Z - 2, 0)
    holes = [cyl(SCREW_M3 / 2, (x0 - WALL - 1, sy * 18, z), (x0 + 1, sy * 18, z))
             for sy in (-1, 1) for z in (-8, CAGE_BOSS_Z + 4)]
    return cut(fuse(cage, plate), *holes)


def coxa_link():
    """Frame C. Top plate on coxa horn, bottom plate on coxa pivot,
    side post, and the cage for the femur servo."""
    zt0 = HORN_Z1
    zt1 = zt0 + WALL
    top = fuse(cyl(15.0, (0, 0, zt0), (0, 0, zt1)),
               box(0, L1 + 8, -22.5, 14, zt0, zt1))
    zb1 = CAGE_BOSS_Z - 0.2
    zb0 = zb1 - WALL
    bottom = fuse(cyl(12.0, (0, 0, zb0), (0, 0, zb1)),
                  box(0, 36, -14, 14, zb0, zb1))
    post = box(26, 36, -14, 14, zb0, zt1)
    femur_cage = apply(servo_cage(), mat(R_SIDE, (L1, SIDE_TOP_Y, ZF)))
    link = fuse(top, bottom, post, femur_cage)
    holes = [cyl(3.0, (0, 0, zt0 - 1), (0, 0, zt1 + 1)),
             cyl(SCREW_M3 / 2, (0, 0, zb0 - 1), (0, 0, zb1 + 1))]
    for k in range(4):
        a = np.radians(45 + 90 * k)
        p = (HORN_HOLE_R * np.cos(a), HORN_HOLE_R * np.sin(a))
        holes.append(cyl(1.1, (*p, zt0 - 1), (*p, zt1 + 1)))
    # lightening window in the post
    holes.append(box(25, 37, -8, 8, zb1 + 6, zt0 - 6))
    return cut(link, *holes)


def femur_link():
    """Frame F. U-bracket around the femur servo + spine + cage for the tibia (knee) servo."""
    u, _ = u_bracket()
    spine = box(40, L2 - 39, SIDE_TOP_Y + CAGE_BOSS_Z + 4, SIDE_TOP_Y + TAB_Z0,
                -HW - 3, HW + 3)
    knee_cage = apply(servo_cage(), mat(R_SIDE, (L2, SIDE_TOP_Y, 0)))
    window = box(43, L2 - 42, -30, 30, -6, 6)
    return cut(fuse(u, spine, knee_cage), window)


def tibia_link():
    """Frame T. U-bracket around the knee servo, a long beam, and the foot."""
    u, _ = u_bracket()
    beam = box(40, L3 - 14, -8, 8, -9, 9)
    foot = fuse(cyl(11.0, (L3 - 19, 0, 0), (L3 - 11, 0, 0)),
                cq.Solid.makeSphere(11.0, cq.Vector(L3 - 11, 0, 0)))   # rounded tip exactly at x = L3
    m6 = cyl(2.5, (L3 + 1, 0, 0), (L3 - 15, 0, 0))   # tap M6 for suction cup / rubber foot stud
    beam_holes = [cyl(4.0, (x, -10, 0), (x, 10, 0)) for x in (60, 80, 100)]
    return cut(fuse(u, beam, foot), m6, *beam_holes)


# ---------------- kinematics ----------------
def link_frames(q1, q2, q3):
    """Return 4x4 transforms of frames B, C, F, T in the base frame.
    q1: hip yaw, q2: femur pitch (+ = up), q3: knee (-90 = tibia perpendicular to femur, pointing down)."""
    B = np.eye(4)
    C = mat(Rz(q1))
    F = C @ mat(Ry(-q2), (L1, 0, ZF))
    T = F @ mat(Ry(-q3), (L2, 0, 0))
    return {"B": B, "C": C, "F": F, "T": T}


def foot_position(q1, q2, q3):
    return (link_frames(q1, q2, q3)["T"] @ np.array([L3, 0, 0, 1]))[:3]


def inverse_kinematics(x, y, z, knee_down=True):
    """Analytic IK. Returns (q1, q2, q3) in degrees, or None if out of reach."""
    q1 = np.degrees(np.arctan2(y, x))
    r = np.hypot(x, y) - L1          # horizontal distance from femur axis
    h = z - ZF                       # vertical distance from femur axis
    d2 = r * r + h * h
    c3 = (d2 - L2 ** 2 - L3 ** 2) / (2 * L2 * L3)
    if abs(c3) > 1:
        return None
    s3 = -np.sqrt(1 - c3 ** 2) if knee_down else np.sqrt(1 - c3 ** 2)
    q3 = np.degrees(np.arctan2(s3, c3))
    q2 = np.degrees(np.arctan2(h, r) - np.arctan2(L3 * s3, L2 + L3 * c3))
    return q1, q2, q3


# parts and the frame each one lives in
def build_parts():
    servo = servo_dummy()
    horn = horn_dummy()
    side = mat(R_SIDE, (L1, SIDE_TOP_Y, ZF))
    knee = mat(R_SIDE, (L2, SIDE_TOP_Y, 0))
    return {
        # name: (shape in its link frame, frame, printed?, colour)
        "body_mount": (body_mount(), "B", True, (0.20, 0.45, 0.85)),
        "coxa_servo": (servo, "B", False, (0.15, 0.15, 0.15)),
        "coxa_horn": (horn, "C", False, (0.95, 0.95, 0.95)),
        "coxa_link": (coxa_link(), "C", True, (0.95, 0.55, 0.10)),
        "femur_servo": (apply(servo, side), "C", False, (0.15, 0.15, 0.15)),
        "femur_horn": (apply(horn, mat(R_SIDE, (0, SIDE_TOP_Y, 0))), "F", False, (0.95, 0.95, 0.95)),
        "femur_link": (femur_link(), "F", True, (0.20, 0.70, 0.40)),
        "tibia_servo": (apply(servo, knee), "F", False, (0.15, 0.15, 0.15)),
        "tibia_horn": (apply(horn, mat(R_SIDE, (0, SIDE_TOP_Y, 0))), "T", False, (0.95, 0.95, 0.95)),
        "tibia_link": (tibia_link(), "T", True, (0.85, 0.25, 0.30)),
    }
