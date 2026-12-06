"""
RC car chassis - parametric generator for Autodesk Fusion (Mariunder 3 car).

Run it in Fusion (Utilities > Scripts and Add-Ins) or through the Fusion MCP:
    build(step)  with step = "geometry" | "check" | "export" | "all"
It creates (or reuses) its own design document named "RC car chassis" and rebuilds
everything in it. The user's other documents are never modified.

Coordinate system (mm, the car standing on its wheels)
    X  forward, X = 0 is the rear axle centre line
    Y  to the left, Y = 0 is the car centre line
    Z  up, Z = 0 is the ground
Every dimension below is a parameter: change it and run again.

Layout (why it looks like this)
    * Battery (Parkside X12V, 90 x 56) lies across the car BEHIND the rear axle, like the
      Beetle's engine: rear-biased weight for a rear-driven car (~41/59 F/R) and the lowest
      possible battery height (its round cap needs the axis 44 mm above the ground).
    * Drive motor (40 x 64) lies lengthwise on the floor, ahead of the rear axle. The
      telescopic driveshaft (96-143 mm) runs almost straight from it to the pinion.
    * Rear: rigid axle in a printed split casing; 4-link: the two blue rods are the lower
      links, a printed upper wishbone (A-frame) with an M4 rod end locates the axle sideways.
    * Front: double wishbone. Printed lower arms, upper links made of two M4 rod ends each,
      ball-joint uprights (knuckles) with caster, Ackermann steering arms; the MG996R lies
      across the car, upside down, just ahead of the axle, and drives printed tie rods directly.
    * HC-SR04 inside the cabin, looking out through the open windscreen, tilted 10 deg up so
      its beam passes over the hood. The chassis ends in a small buffer just behind the front tyres.
    * Body: car_upper_body.stl at 165 %, held by two flush countersunk M3 screws through the
      hood into posts on the front tower and a magnet post under the engine lid. Two screws
      out, body up, battery out.
"""
import adsk.core
import adsk.fusion
import math
import os
import struct
import time

# =====================================================================================
# PATHS
# =====================================================================================
REPO = r"C:\Users\kiril\git\mariunder-three"
OUT_DIR = os.path.join(REPO, "car_chassis")
STL_DIR = os.path.join(OUT_DIR, "stl")
REF_DIR = os.path.join(OUT_DIR, "reference_meshes")
RENDER_DIR = os.path.join(OUT_DIR, "renders")
BODY_SRC = os.path.join(REPO, "images_rc_car", "car_upper_body.stl")
RIM_SRC = os.path.join(REPO, "images_rc_car", "rim.stl")
DOC_NAME = "RC car chassis"

# =====================================================================================
# PARAMETERS (mm)
# =====================================================================================
# ---- general layout ----------------------------------------------------------------
WB = 230.0                      # wheelbase (shortest that keeps the motor clear of the front arms)
TYRE_OD = 86.0                  # TPU tyre outer diameter (tyres are not designed yet: set yours)
TYRE_W = 38.0
AXLE_Z = TYRE_OD / 2            # wheel centre height at ride height
FLOOR_Z = 12.0                  # ground clearance under the floor
FLOOR_T = 3.0
FZ = FLOOR_Z + FLOOR_T          # floor top
CLR = 0.3                       # general print clearance

# ---- hardware ----------------------------------------------------------------------
M3_CLR, M3_TAP, M3_INS = 3.4, 2.7, 4.0      # clearance / self-tap / heat-set insert holes
M3_NUT_AF, M3_NUT_T = 5.7, 2.6
M4_CLR, M4_HEAD_AF, M4_HEAD_T = 4.4, 7.2, 3.0   # M4 hex-head bolt used as the stud for rod ends
M4_NUT_AF, M4_NUT_T = 7.2, 3.2
M5_CLR = 5.3
RODEND_BALL_TO_END = 18.6       # M4 rod end: ball centre to end of the threaded body
RODEND_EYE_OD, RODEND_EYE_T = 11.0, 7.5

# ---- rear axle (purchased) -----------------------------------------------------------
AXLE_L, AXLE_D, HEX_AF, HEX_L = 131.0, 3.0, 5.0, 10.0
CROWN_Y, CROWN_D, CROWN_T = 7.0, 14.0, 4.0  # crown gear centre on the axle (teeth face the car centre)
CROWN_HUB = (9.0, 19.0, 6.0)                # hub collar y0, y1, diameter
REAR_WHEEL_Y = AXLE_L / 2 + 6.0             # 71.5: hex fully in the rim socket
CASE_END_Y = 51.5                           # casing end (rim boss face at 52.5)
AXLE_BRG_D, AXLE_BRG_T = 6.0, 2.0
AXLE_BRG_Y = (-51.5, -6.0, 20.0, 49.5)      # start of each 2 mm bearing seat
PINION_Y = 1.5                              # pinion axis (meshes on the crown's inner face)
PINION_TIP_X, PINION_HEAD_L, PINION_L = 2.0, 5.0, 18.5
PIN_BRG_D, PIN_BRG_T = 7.0, 2.0
PIN_BRG_X = (7.5, 11.5)
SNOUT_X1 = 14.5
CASE_SPLIT_Z = AXLE_Z                       # casing halves split on the axle plane
CH_X0, CH_X1, CH_Y0, CH_Y1 = -11.0, 11.0, -10.0, 26.0   # gear chamber outer box
CH_Z0, CH_Z1 = 30.0, 56.0
TUBE_R = 7.5                                # axle tube outer radius

# ---- rear suspension (points: x, |y|, z) --------------------------------------------
RLL_AXLE = (3.0, 38.0, 30.0)                # lower link (blue rod) at the axle
RLL_CHAS = (66.0, 30.5, 24.0)               # lower link at the chassis (rear tower)
RAF_APEX = (4.0, PINION_Y, 60.0)            # upper wishbone ball joint on the casing
RAF_HX, RAF_HZ, RAF_HY = 75.0, 64.0, 35.5   # wishbone hinge (axis along Y), half length
RSH_BOT = (19.0, 40.0, 45.0)                # rear shock lower ball stud
RSH_TOP = (50.0, 33.0, 124.0)               # rear shock top (static length ~85 of 70-87)
RT_X0, RT_X1 = 56.0, 80.0                   # rear tower pillars
RT_Y0, RT_Y1 = 36.0, 46.0
RT_TOP = 130.0

# ---- battery (Parkside X12V PAPK 12, approx.) ------------------------------------------
BAT_X = -46.0                   # battery axis (across the car)
BAT_Z = FZ + 29.0               # cap diameter 56 + 1 mm over the floor
BAT_STEM = (50.0, 42.0, 10.0)   # stem width (X), height (Z), corner radius
BAT_Y = (-45.0, 17.0, 36.0, 45.0)   # stem start, collar start, cap start, end
BAT_COLLAR_D, BAT_CAP_D = 50.0, 56.0
CRADLE_X0, CRADLE_X1 = -81.0, -14.0
CRADLE_HALF_W = 48.5

# ---- drive motor + driveline -----------------------------------------------------------
MOTOR_D, MOTOR_L = 40.0, 64.0
MOTOR_X0 = 143.0                # rear face (the motor slides in the saddles until the straps are tight)
MOTOR_Y, MOTOR_Z = PINION_Y, FZ + 21.0
MOTOR_SHAFT_D, MOTOR_SHAFT_L = 4.0, 22.0
DS_REAR_X = 15.0                # driveshaft rear cup end (on the pinion shaft)
DS_LEN = 112.0                  # driveshaft length at this position (range 96-143)
COUPLER_D, COUPLER_L = 10.0, 21.0

# ---- front suspension (left side; the right side is mirrored) ----------------------------
FRONT_WHEEL_Y = 75.0
KNUCKLE_Y0, KNUCKLE_Y1 = 44.0, 55.0  # knuckle body (rim boss face at 56)
LBJ = (WB, 50.0, 27.0)               # lower ball joint (rod end on the lower arm)
UBJ = (WB - 2.0, 47.0, 60.0)         # upper ball joint -> caster ~3.5 deg, KPI ~5 deg
LA_PY, LA_PZ = 10.0, 21.0            # lower arm hinge axis (along X)
LA_X0, LA_X1 = WB - 10.5, WB + 12.5  # lower arm bushing length
UL_IN = (WB - 2.0, 7.0, 64.0)        # upper link inner ball (front tower tab)
FSH_BOT = (215.0, 38.0, 25.0)        # front shock lower eye (on the lower arm)
FSH_TOP = (213.0, 28.0, 97.0)        # front shock upper eye (front tower), static ~73 of 58-74
FT_X0, FT_X1 = 210.0, 218.0          # front tower plate
STEER_ARM_L = 16.0
STEER_Z = 36.0                       # tie rod height
# MG996R across the car, upside down, ahead of the axle. Its spline stays on the centre line
# (so both tie rods are equal); the body sticks out to one side of the spline.
SERVO_L, SERVO_W, SERVO_H = 40.5, 20.0, 43.0
SERVO_SPLINE_X = WB + 15.0           # spline axis: case just ahead of the upper links, tie rods ~square
SERVO_SPLINE_END = 10.2              # spline centre to the near end of the case
SERVO_SIDE = 1                       # +1: the case extends to the left (+Y) of the spline
SERVO_Z0 = 41.0                      # spline face (down)
SERVO_EAR_Z0, SERVO_EAR_T, SERVO_EAR_L = 53.1, 2.5, 7.0   # ear underside when inverted
SERVO_HOLE_PITCH, SERVO_HOLE_W = 48.0, 10.0               # ear holes: along the case, across it
HORN_R = 12.0
FRONT_X1 = 268.0                     # front bumper face (just behind the front tyres' 273)

# ---- electronics --------------------------------------------------------------------
DECK_X0, DECK_X1, DECK_HALF_W, DECK_T = 87.0, 140.0, 58.0, 3.0
SPLIT_X = 110.0                       # chassis halves join here (under the deck)
# HC-SR04 inside the cabin, looking out through the open windscreen. High up it can't see the
# floor (no false stops) but it misses obstacles lower than ~9 cm at 30 cm (beam check below).
SONAR_X = 139.0                       # front face of the transducer cans
SONAR_Z = 166.0                       # transducer axis height (at the can faces)
SONAR_CAN_Y, SONAR_CAN_D, SONAR_CAN_L = 13.0, 16.0, 12.0
SONAR_TILT_DEG = 10.0                 # nose up: the beam's lower edge passes over the hood
SONAR_PCB = (45.0, 20.0, 1.6)         # width (Y), height (Z), thickness
SONAR_BEAM_DEG = 15.0                 # half angle used for the beam check
SONAR_ARM_Y = 26.0                    # bracket side arms (outside the PCB, clear of the plug)

# ---- body (car_upper_body.stl) ---------------------------------------------------------
BODY_ROT_DEG = -42.0                  # undoes the print tilt: belt line level, nose raked down like the sample car
BODY_SCALE = 1.65                     # 201 mm -> 343 mm long (print the STL at 165 %)
BODY_FLIP = False                     # True turns the body 180 deg (nose/tail swap)
BODY_X_REAR = -88.0                   # body tail position
BODY_LOW_Z = 88.0                     # lowest point of the shell; lowest height that clears the tyres
                                      # at full bump + steering lock (see body_clearance)
# Body mount: two screw posts under the hood (front tower) + one magnet post under the
# engine lid (rear bumper). The post tops follow the inside of the shell.
BODY_POST_F = (214.0, 12.0)           # (x, |y|) front posts: M3 insert on top, countersunk M3 x 10
                                      # through the hood (flush: nothing on the hood for the sonar to see)
BODY_POST_F_SEC = (10.0, 10.0, 3.0)   # section x, y, corner radius
BODY_POST_R = (-77.8, 0.0)            # rear magnet post (centre line, between the strap slots)
BODY_POST_R_SEC = (12.0, 16.0, 3.0)
MAGNET_D, MAGNET_T = 10.0, 3.0        # 10 x 3 mm neodymium disc (one in the post, one glued in the body)

# =====================================================================================
# GEOMETRY HELPERS (temporary B-Rep: fast, no timeline)
# =====================================================================================
UNION = adsk.fusion.BooleanTypes.UnionBooleanType
DIFF = adsk.fusion.BooleanTypes.DifferenceBooleanType
INTER = adsk.fusion.BooleanTypes.IntersectionBooleanType


def cm(v):
    return v / 10.0


def P3(x, y, z):
    return adsk.core.Point3D.create(cm(x), cm(y), cm(z))


def V3(v):
    return adsk.core.Vector3D.create(v[0], v[1], v[2])


def tbm():
    return adsk.fusion.TemporaryBRepManager.get()


def vsub(a, b):
    return (a[0] - b[0], a[1] - b[1], a[2] - b[2])


def vadd(a, b):
    return (a[0] + b[0], a[1] + b[1], a[2] + b[2])


def vmul(a, k):
    return (a[0] * k, a[1] * k, a[2] * k)


def vlen(a):
    return math.sqrt(a[0] ** 2 + a[1] ** 2 + a[2] ** 2)


def vnorm(a):
    l = vlen(a)
    return (a[0] / l, a[1] / l, a[2] / l)


def vcross(a, b):
    return (a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0])


def vdot(a, b):
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]


def vrot(v, axis, ang):
    """Rodrigues rotation of v around unit axis."""
    k = vnorm(axis)
    c, s = math.cos(ang), math.sin(ang)
    return vadd(vadd(vmul(v, c), vmul(vcross(k, v), s)), vmul(k, vdot(k, v) * (1 - c)))


def box(x0, x1, y0, y1, z0, z1):
    xa, xb = sorted((x0, x1))
    ya, yb = sorted((y0, y1))
    za, zb = sorted((z0, z1))
    obb = adsk.core.OrientedBoundingBox3D.create(
        P3((xa + xb) / 2, (ya + yb) / 2, (za + zb) / 2), V3((1, 0, 0)), V3((0, 1, 0)),
        cm(xb - xa), cm(yb - ya), cm(zb - za))
    return tbm().createBox(obb)


def obox(c, u, v, lu, lv, lw):
    """Box centred at c: length lu along u, width lv along v, height lw along u x v."""
    obb = adsk.core.OrientedBoundingBox3D.create(P3(*c), V3(vnorm(u)), V3(vnorm(v)), cm(lu), cm(lv), cm(lw))
    return tbm().createBox(obb)


def bar(p, q, w, h, up=(0, 0, 1), ext=0.0):
    """Rectangular bar from p to q (extended by ext at both ends), w wide, h tall (towards 'up')."""
    d = vnorm(vsub(q, p))
    side = vcross(up, d)
    if vlen(side) < 1e-6:
        side = vcross((1, 0, 0), d)
    side = vnorm(side)
    c = vmul(vadd(p, q), 0.5)
    return obox(c, d, side, vlen(vsub(q, p)) + 2 * ext, w, h)


def cyl(p, q, r):
    return tbm().createCylinderOrCone(P3(*p), cm(r), P3(*q), cm(r))


def cone(p, q, r1, r2):
    return tbm().createCylinderOrCone(P3(*p), cm(r1), P3(*q), cm(r2))


def sph(c, r):
    return tbm().createSphere(P3(*c), cm(r))


def hexprism(p, q, af):
    """Hexagonal prism (nut / bolt-head pocket) along p->q with across-flats af."""
    d = vnorm(vsub(q, p))
    u0 = vcross(d, (0, 0, 1))
    if vlen(u0) < 1e-6:
        u0 = vcross(d, (0, 1, 0))
    u0 = vnorm(u0)
    c = vmul(vadd(p, q), 0.5)
    L = vlen(vsub(q, p))
    out = None
    for k in range(3):
        u = vrot(u0, d, k * math.pi / 3)
        slab = obox(c, d, u, L, af, af * 2)
        if out is None:
            out = slab
        else:
            tbm().booleanOperation(out, slab, INTER)
    return out


def U(*parts):
    parts = [p for p in parts if p is not None]
    base = parts[0]
    for p in parts[1:]:
        tbm().booleanOperation(base, p, UNION)
    return base


def D(base, *tools):
    for t in tools:
        if t is not None:
            tbm().booleanOperation(base, t, DIFF)
    return base


def rrect_z(x0, x1, y0, y1, z0, z1, r):
    """Box with vertical edges rounded."""
    r = min(r, (x1 - x0) / 2 - 0.01, (y1 - y0) / 2 - 0.01)
    parts = [box(x0 + r, x1 - r, y0, y1, z0, z1), box(x0, x1, y0 + r, y1 - r, z0, z1)]
    for x in (x0 + r, x1 - r):
        for y in (y0 + r, y1 - r):
            parts.append(cyl((x, y, z0), (x, y, z1), r))
    return U(*parts)


def vhole(x, y, z0, z1, d):
    return cyl((x, y, z0 - 0.5), (x, y, z1 + 0.5), d / 2)


def nut_from_below(x, y, depth=M3_NUT_T + 0.4):
    """M3 nut pocket in the underside of the floor."""
    return hexprism((x, y, FLOOR_Z - 1), (x, y, FLOOR_Z + depth), M3_NUT_AF)


def mirror_pt(p):
    return (p[0], -p[1], p[2])


def side_pt(p, s):
    return (p[0], s * p[1], p[2])


# =====================================================================================
# DERIVED GEOMETRY
# =====================================================================================
def kingpin_at(z, s=1):
    """Point on the steering axis (through LBJ and UBJ) at height z."""
    t = (z - LBJ[2]) / (UBJ[2] - LBJ[2])
    return (LBJ[0] + t * (UBJ[0] - LBJ[0]), s * (LBJ[1] + t * (UBJ[1] - LBJ[1])), z)


def steer_arm_tip(s=1):
    """Tie-rod ball on the knuckle arm: forward and outward by the Ackermann angle."""
    kp = kingpin_at(STEER_Z, 1)
    a = math.atan2(kp[1], WB)          # lines through the arm tips meet at the rear axle centre
    return (kp[0] + STEER_ARM_L * math.cos(a), s * (kp[1] + STEER_ARM_L * math.sin(a)), STEER_Z)


def horn_pt(s=1):
    return (SERVO_SPLINE_X, s * HORN_R, STEER_Z - 2.0)


def servo_case_y():
    """Y range of the (transverse) servo case, ears not included."""
    a = -SERVO_SIDE * SERVO_SPLINE_END
    b = a + SERVO_SIDE * SERVO_L
    return min(a, b), max(a, b)


def servo_holes():
    """(x, y) of the four ear screw holes."""
    y0, y1 = servo_case_y()
    cy = (y0 + y1) / 2
    return [(SERVO_SPLINE_X + dx, cy + dy) for dx in (-SERVO_HOLE_W / 2, SERVO_HOLE_W / 2)
            for dy in (-SERVO_HOLE_PITCH / 2, SERVO_HOLE_PITCH / 2)]


def sonar_pcb_x():
    """Front face of the HC-SR04 PCB (the cans stick out forward from it), before the tilt."""
    return SONAR_X - SONAR_CAN_L


def sonar_pt(p):
    """Tilt a point of the level sensor/holder model about the can-face centre line."""
    t = math.radians(SONAR_TILT_DEG)
    dx, dz = p[0] - SONAR_X, p[2] - SONAR_Z
    return (SONAR_X + dx * math.cos(t) - dz * math.sin(t), p[1], SONAR_Z + dx * math.sin(t) + dz * math.cos(t))


def sonar_xf(temp):
    """Tilt a temporary body modelled level (front face of the cans at SONAR_X) by SONAR_TILT_DEG."""
    m = adsk.core.Matrix3D.create()
    m.setToRotation(math.radians(SONAR_TILT_DEG), V3((0, -1, 0)), P3(SONAR_X, 0, SONAR_Z))
    tbm().transform(temp, m)
    return temp


def sonar_axis(s):
    """Beam origin (can face centre) and direction for the transducer on side s."""
    t = math.radians(SONAR_TILT_DEG)
    return (SONAR_X, s * SONAR_CAN_Y, SONAR_Z), (math.cos(t), 0.0, math.sin(t))


def sonar_tower_bolts():
    return [(RT_X0 + 12.0, s * 14.0) for s in (-1, 1)]


def ds_front():
    """Driveshaft front end (towards the motor shaft)."""
    p0 = (DS_REAR_X, PINION_Y, AXLE_Z)
    p1 = (MOTOR_X0 - MOTOR_SHAFT_L, MOTOR_Y, MOTOR_Z)
    d = vnorm(vsub(p1, p0))
    return vadd(p0, vmul(d, DS_LEN))


# =====================================================================================
# PRINTED PARTS
# =====================================================================================
def part_chassis(half):
    """Floor plate with battery cradle (rear half) or motor saddles + bumper (front half)."""
    x0, x1 = (CRADLE_X0, SPLIT_X) if half == "rear" else (SPLIT_X, FRONT_X1)
    pieces = []

    def floor(xa, xb, hw):
        xa, xb = max(xa, x0), min(xb, x1)
        if xb > xa:
            pieces.append(box(xa, xb, -hw, hw, FLOOR_Z, FZ))

    floor(CRADLE_X0, 46, CRADLE_HALF_W)
    floor(46, 180, 62.0)
    floor(180, 205, 30.0)      # front tyres sweep in to |y| ~34 at 30 deg lock
    floor(205, FRONT_X1, 18.0)
    # side rails (stiffness) on the wide middle part
    for s in (-1, 1):
        if x1 > 52 and x0 < 176:
            pieces.append(box(max(52, x0), min(176, x1), s * 59.0, s * 62.0, FZ, FZ + 7))
        if x0 < 46:
            pieces.append(box(max(-13, x0), min(46, x1), s * 45.5, s * 48.5, FZ, FZ + 7))
    # longitudinal ribs beside the driveline (kept clear of the deck and saddles)
    for s in (-1, 1):
        for xa, xb in ((20, DECK_X0), (DECK_X1, 145)):
            if xb > x0 and xa < x1:
                yy = 20.0
                pieces.append(box(max(xa, x0), min(xb, x1), s * yy, s * (yy + 3), FZ, FZ + 5))
    body = U(*pieces)
    cuts = []

    if half == "rear":
        # ---- battery cradle ---------------------------------------------------------
        cr = []
        cr.append(box(CRADLE_X0, CRADLE_X0 + 6, -CRADLE_HALF_W, CRADLE_HALF_W, FZ, FZ + 33))   # rear wall + bumper
        cr.append(box(CRADLE_X1 - 3, CRADLE_X1, -CRADLE_HALF_W, CRADLE_HALF_W, FZ, FZ + 35))   # front wall
        for s in (-1, 1):
            cr.append(box(CRADLE_X0, CRADLE_X1, s * (CRADLE_HALF_W - 3), s * CRADLE_HALF_W, FZ, FZ + 29))
        stem_bot = BAT_Z - BAT_STEM[1] / 2
        for ya, yb in ((-40, -22), (-8, 12)):          # saddles under the stem
            cr.append(box(BAT_X - 21, BAT_X + 21, ya, yb, FZ, stem_bot))
        body = U(body, *cr)
        cuts.append(battery_envelope(grow=0.6))
        # strap slots (hook-and-loop strap over the battery), spring-contact slots, switch
        for y in (-22.0, 22.0):
            cuts.append(box(CRADLE_X0 - 1, CRADLE_X0 + 7, y - 11, y + 11, FZ + 1, FZ + 4))
            cuts.append(box(CRADLE_X1 - 4, CRADLE_X1 + 1, y - 11, y + 11, FZ + 1, FZ + 4))
        for x in (BAT_X - 13, BAT_X + 13):
            cuts.append(box(x - 3.6, x + 3.6, -CRADLE_HALF_W - 1, -CRADLE_HALF_W + 4, stem_bot + 1, stem_bot + 9))
        cuts.append(box(CRADLE_X0 - 1, CRADLE_X0 + 7, -32 - 6.6, -32 + 6.6, FZ + 12, FZ + 31.5))   # rocker switch 13x19
        # rear tower feet
        for x in (RT_X0 - 3.0, RT_X1 + 3.0):
            for s in (-1, 1):
                cuts.append(vhole(x, s * 41.0, FLOOR_Z, FZ, M3_CLR))
                cuts.append(nut_from_below(x, s * 41.0))
    else:
        # ---- motor saddles ------------------------------------------------------------
        sad = []
        for xa in (MOTOR_X0 + 3, MOTOR_X0 + MOTOR_L - 9):
            sad.append(box(xa, xa + 6, MOTOR_Y - 28, MOTOR_Y + 28, FZ, MOTOR_Z))
        body = U(body, *sad)
        cuts.append(cyl((MOTOR_X0 - 5, MOTOR_Y, MOTOR_Z), (MOTOR_X0 + MOTOR_L + 5, MOTOR_Y, MOTOR_Z),
                        MOTOR_D / 2 + 0.25))
        for xa in (MOTOR_X0 + 3, MOTOR_X0 + MOTOR_L - 9):
            for s in (-1, 1):   # strap bolts: inserts in the saddle tops
                cuts.append(vhole(xa + 3, MOTOR_Y + s * 24.0, MOTOR_Z - 8, MOTOR_Z, M3_INS))
        # ---- front bumper (guards the servo; the sonar now looks out of the windscreen) -----
        body = U(body, rrect_z(FRONT_X1 - 8, FRONT_X1, -30, 30, FLOOR_Z, FZ + 18, 3))
        # front bulkhead bolts
        for x in (214.0, 248.0):
            for s in (-1, 1):
                cuts.append(vhole(x, s * 14.0, FLOOR_Z, FZ, M3_CLR))
                cuts.append(nut_from_below(x, s * 14.0))
    # deck / splice bolts (both halves)
    for x in (93.0, 103.0, 118.0, 130.0):
        if x0 < x < x1:
            for s in (-1, 1):
                cuts.append(vhole(x, s * 52.0, FLOOR_Z, FZ, M3_CLR))
                cuts.append(nut_from_below(x, s * 52.0))
    if half == "rear":
        # body magnet post on the bumper, standing in front of the tail's lower edge
        bx, by = BODY_POST_R
        sx, sy, sr = BODY_POST_R_SEC
        plane = body_underside_plane(bx, by, math.hypot(sx, sy) / 2 + 1)
        post = rrect_z(bx - sx / 2, bx + sx / 2, by - sy / 2, by + sy / 2, FLOOR_Z, plane[0] + 20, sr)
        body = U(body, D(post, above_plane(bx, by, plane, 0.5)))
        p0, n = plane_point(bx, by, plane, 0.5)
        cuts.append(cyl(vsub(p0, vmul(n, MAGNET_T + 0.2)), vadd(p0, vmul(n, 1.0)), MAGNET_D / 2 + 0.15))
    # weight-saving windows in the floor where nothing sits
    for xa, xb in ((157.0, 193.0),):
        if x0 < xa and xb < x1:
            for s in (-1, 1):
                cuts.append(rrect_z(xa, xb, s * 30 - 9, s * 30 + 9, FLOOR_Z - 1, FZ + 1, 4)
                            if s > 0 else rrect_z(xa, xb, -39, -21, FLOOR_Z - 1, FZ + 1, 4))
    return D(body, *cuts)


def battery_envelope(grow=0.0):
    sw, sh, sr = BAT_STEM
    g = grow
    stem = rrect_y(BAT_X, BAT_Z, sw + 2 * g, sh + 2 * g, sr, BAT_Y[0] - g, BAT_Y[1])
    collar = cyl((BAT_X, BAT_Y[1], BAT_Z), (BAT_X, BAT_Y[2], BAT_Z), BAT_COLLAR_D / 2 + g)
    cap = cyl((BAT_X, BAT_Y[2], BAT_Z), (BAT_X, BAT_Y[3] + g, BAT_Z), BAT_CAP_D / 2 + g)
    out = U(stem, collar, cap)
    if g > 0:   # open to the top so the battery lifts out
        out = U(out, box(BAT_X - sw / 2 - g, BAT_X + sw / 2 + g, BAT_Y[0] - g, BAT_Y[3] + g, BAT_Z, BAT_Z + 80))
        out = U(out, box(BAT_X - BAT_CAP_D / 2 - g, BAT_X + BAT_CAP_D / 2 + g, BAT_Y[1], BAT_Y[3] + g, BAT_Z, BAT_Z + 80))
    return out


def rrect_y(cx, cz, w, h, r, y0, y1):
    parts = [box(cx - w / 2 + r, cx + w / 2 - r, y0, y1, cz - h / 2, cz + h / 2),
             box(cx - w / 2, cx + w / 2, y0, y1, cz - h / 2 + r, cz + h / 2 - r)]
    for sx in (-1, 1):
        for sz in (-1, 1):
            x, z = cx + sx * (w / 2 - r), cz + sz * (h / 2 - r)
            parts.append(cyl((x, y0, z), (x, y1, z), r))
    return U(*parts)


def part_deck():
    """Electronics deck: splices the two chassis halves; 10 mm grid of M3 holes for any board."""
    body = box(DECK_X0, DECK_X1, -DECK_HALF_W, DECK_HALF_W, FZ, FZ + DECK_T)
    cuts = []
    for x in (93.0, 103.0, 118.0, 130.0):
        for s in (-1, 1):
            cuts.append(vhole(x, s * 52.0, FZ, FZ + DECK_T, M3_CLR))
    x = DECK_X0 + 6
    while x < DECK_X1 - 5:
        y = -DECK_HALF_W + 6
        while y < DECK_HALF_W - 5:
            if abs(y) > 14 and abs(abs(y) - 52.0) > 4 and abs(x - 93.0) > 3 and abs(x - 103.0) > 3:
                cuts.append(vhole(x, y, FZ, FZ + DECK_T, 3.2))
            y += 10.0
        x += 10.0
    cuts.append(rrect_z(DECK_X0 + 8, DECK_X1 - 8, -9, 9, FZ - 1, FZ + DECK_T + 1, 4))   # driveline clearance window
    return D(body, *cuts)


def part_bridge():
    """Small deck over the driveshaft for the Nano, nRF24 and the MPU-6050 (near the CG)."""
    x0, x1, z0 = 96.0, 128.0, 52.0
    body = rrect_z(x0, x1, -13, 13, z0, z0 + 3, 4)
    legs = []
    for x in (x0 + 2, x1 - 2):
        for s in (-1, 1):
            legs.append(box(x - 2, x + 2, s * 9, s * 12.5, FZ + DECK_T, z0))
    body = U(body, *legs)
    cuts = [vhole(x0 + 16, 0, z0, z0 + 3, 2.6)]          # MPU-6050 centre screw
    for x in (x0 + 5, x1 - 5):
        for y in (-8.0, 0.0, 8.0):
            cuts.append(vhole(x, y, z0, z0 + 3, 3.2))
    return D(body, *cuts)


def part_motor_strap(i):
    xa = (MOTOR_X0 + 3, MOTOR_X0 + MOTOR_L - 9)[i]
    r_in, r_out = MOTOR_D / 2 + 0.25, MOTOR_D / 2 + 4.0
    ring = D(cyl((xa, MOTOR_Y, MOTOR_Z), (xa + 6, MOTOR_Y, MOTOR_Z), r_out),
             cyl((xa - 1, MOTOR_Y, MOTOR_Z), (xa + 7, MOTOR_Y, MOTOR_Z), r_in),
             box(xa - 1, xa + 7, MOTOR_Y - 30, MOTOR_Y + 30, MOTOR_Z - 30, MOTOR_Z))
    ears = []
    cuts = []
    for s in (-1, 1):
        ears.append(box(xa, xa + 6, MOTOR_Y + s * 20, MOTOR_Y + s * 28, MOTOR_Z, MOTOR_Z + 4))
        cuts.append(vhole(xa + 3, MOTOR_Y + s * 24, MOTOR_Z, MOTOR_Z + 4, M3_CLR))
    return D(U(ring, *ears), *cuts)


def part_rear_casing(which):
    """Rigid rear axle casing, split on the axle plane. Holds 4 axle + 2 pinion bearings."""
    zc = CASE_SPLIT_Z
    solid = U(
        cyl((0, -CASE_END_Y, AXLE_Z), (0, CASE_END_Y, AXLE_Z), TUBE_R),                  # axle tube
        rrect_y(0, (CH_Z0 + CH_Z1) / 2, CH_X1 - CH_X0, CH_Z1 - CH_Z0, 5, CH_Y0, CH_Y1),  # gear chamber
        cyl((0, PINION_Y, AXLE_Z), (SNOUT_X1, PINION_Y, AXLE_Z), 7.0),                    # pinion snout
        box(-3.0, 9.0, -RLL_AXLE[1] - 8.5, -RLL_AXLE[1] - 3.75, RLL_AXLE[2] - 6, zc),       # lower link ears
        box(-3.0, 9.0, RLL_AXLE[1] + 3.75, RLL_AXLE[1] + 8.5, RLL_AXLE[2] - 6, zc),
    )
    for s in (-1, 1):
        # rear shock ball-stud bosses (studs point forward)
        solid = U(solid, cyl((4, s * RSH_BOT[1], RSH_BOT[2]), (RSH_BOT[0] - 7.5, s * RSH_BOT[1], RSH_BOT[2]), 5.0),
                  box(0, RSH_BOT[0] - 7.5, s * RSH_BOT[1] - 5, s * RSH_BOT[1] + 5, zc, RSH_BOT[2]))
        # clamp-bolt flanges at the tube ends
        for x in (-10.0, 10.0):
            solid = U(solid, box(x - 3.5, x + 3.5, s * 43.5, s * 50.5, zc - 6, zc + 6))
    # wishbone ball-joint boss on top
    solid = U(solid, cyl((RAF_APEX[0], RAF_APEX[1], CH_Z1 - 2), (RAF_APEX[0], RAF_APEX[1], RAF_APEX[2] - RODEND_EYE_T / 2 - 0.3), 5.0))

    cuts = []
    # axle bore + bearing seats
    cuts.append(cyl((0, -CASE_END_Y - 1, AXLE_Z), (0, CASE_END_Y + 1, AXLE_Z), AXLE_D / 2 + 0.6))
    for y in AXLE_BRG_Y:
        cuts.append(cyl((0, y, AXLE_Z), (0, y + AXLE_BRG_T + 0.1, AXLE_Z), AXLE_BRG_D / 2 + 0.05))
    # crown gear + hub cavity, pinion head cavity, pinion bearings, shaft bore
    cuts.append(cyl((0, CROWN_Y - CROWN_T / 2 - 1.5, AXLE_Z), (0, CROWN_Y + CROWN_T / 2 + 1.0, AXLE_Z), CROWN_D / 2 + 1.5))
    cuts.append(cyl((0, CROWN_HUB[0], AXLE_Z), (0, CROWN_HUB[1] + 0.5, AXLE_Z), CROWN_HUB[2] / 2 + 1.0))
    cuts.append(cyl((PINION_TIP_X - 1.5, PINION_Y, AXLE_Z), (PIN_BRG_X[0], PINION_Y, AXLE_Z), 5.0))
    for x in PIN_BRG_X:
        cuts.append(cyl((x, PINION_Y, AXLE_Z), (x + PIN_BRG_T + 0.1, PINION_Y, AXLE_Z), PIN_BRG_D / 2 + 0.05))
    cuts.append(cyl((PIN_BRG_X[0], PINION_Y, AXLE_Z), (SNOUT_X1 + 1, PINION_Y, AXLE_Z), 2.4))
    # lower link bolts (M3 along Y; nut outside)
    for s in (-1, 1):
        cuts.append(cyl((RLL_AXLE[0], s * (RLL_AXLE[1] - 4), RLL_AXLE[2]), (RLL_AXLE[0], s * (RLL_AXLE[1] + 10), RLL_AXLE[2]), M3_CLR / 2))
        cuts.append(hexprism((RLL_AXLE[0], s * (RLL_AXLE[1] + 6.0), RLL_AXLE[2]), (RLL_AXLE[0], s * (RLL_AXLE[1] + 10), RLL_AXLE[2]), M3_NUT_AF))
        # shock ball stud thread (M3, along X)
        cuts.append(cyl((2, s * RSH_BOT[1], RSH_BOT[2]), (RSH_BOT[0] - 7, s * RSH_BOT[1], RSH_BOT[2]), M3_TAP / 2))
        # clamp bolts (vertical) + nut pockets at the bottom
        for x in (-10.0, 10.0):
            cuts.append(cyl((x, s * 47.0, zc - 7), (x, s * 47.0, zc + 7), M3_CLR / 2))
            cuts.append(hexprism((x, s * 47.0, zc - 7), (x, s * 47.0, zc - 3.5), M3_NUT_AF))
    # chamber clamp bolts
    for x, y in ((-8.0, -7.5), (8.0, -7.5), (-8.0, 23.0), (8.0, 23.0)):
        cuts.append(cyl((x, y, CH_Z0 - 1), (x, y, CH_Z1 + 1), M3_CLR / 2))
        cuts.append(hexprism((x, y, CH_Z0 - 1), (x, y, CH_Z0 + M3_NUT_T + 0.4), M3_NUT_AF))
        cuts.append(cyl((x, y, CH_Z1 - 2.5), (x, y, CH_Z1 + 1), 3.2))                     # head counterbore
    # wishbone ball-joint bolt: heat-set insert from the top
    cuts.append(cyl((RAF_APEX[0], RAF_APEX[1], CH_Z1 - 6), (RAF_APEX[0], RAF_APEX[1], RAF_APEX[2]), M3_INS / 2))
    solid = D(solid, *cuts)
    half = box(-40, 40, -60, 60, zc, 90) if which == "upper" else box(-40, 40, -60, 60, 0, zc)
    tbm().booleanOperation(solid, half, INTER)
    return solid


def part_rear_tower():
    """Two pillars + top bar: rear shock tops, wishbone hinge, lower link chassis mounts."""
    parts = []
    for s in (-1, 1):
        ya, yb = s * RT_Y0, s * RT_Y1
        parts.append(box(RT_X0, RT_X1, ya, yb, FZ, RT_TOP))
        parts.append(box(RT_X0 - 6, RT_X1 + 6, ya, yb, FZ, FZ + 4))                    # foot
        parts.append(box(RSH_TOP[0] - 6, RT_X0, s * (RSH_TOP[1] + 3.2), s * (RSH_TOP[1] + 7.2), RSH_TOP[2] - 7, RSH_TOP[2] + 6))  # shock ear
        parts.append(cyl((RLL_CHAS[0], s * RT_Y0, RLL_CHAS[2]), (RLL_CHAS[0], s * (RLL_CHAS[1] + RODEND_EYE_T / 2 + 0.3), RLL_CHAS[2]), 5.0))
    parts.append(box(RT_X0 + 4, RT_X1 - 4, -RT_Y1, RT_Y1, RT_TOP - 8, RT_TOP))           # top bar
    parts.append(box(RT_X1 - 6, RT_X1, -RT_Y1, RT_Y1, RT_TOP - 30, RT_TOP))              # top bar web
    body = U(*parts)
    cuts = []
    for s in (-1, 1):
        cuts.append(cyl((RAF_HX, s * (RT_Y0 - 1), RAF_HZ), (RAF_HX, s * (RT_Y1 + 1), RAF_HZ), M3_CLR / 2))
        cuts.append(cyl((RSH_TOP[0], s * (RSH_TOP[1] + 2), RSH_TOP[2]), (RSH_TOP[0], s * (RSH_TOP[1] + 8), RSH_TOP[2]), M3_CLR / 2))
        cuts.append(cyl((RLL_CHAS[0], s * (RLL_CHAS[1]), RLL_CHAS[2]), (RLL_CHAS[0], s * (RT_Y1 + 1), RLL_CHAS[2]), M3_CLR / 2))
        cuts.append(hexprism((RLL_CHAS[0], s * (RT_Y1 - 3), RLL_CHAS[2]), (RLL_CHAS[0], s * (RT_Y1 + 1), RLL_CHAS[2]), M3_NUT_AF))
        for x in (RT_X0 - 3.0, RT_X1 + 3.0):
            cuts.append(vhole(x, s * 41.0, FZ, FZ + 4, M3_CLR))
        # lightening window in each pillar
        cuts.append(box(RT_X0 + 5, RT_X1 - 5, s * (RT_Y0 - 1), s * (RT_Y1 + 1), 34.0, 56.0))
        cuts.append(box(RT_X0 + 5, RT_X1 - 5, s * (RT_Y0 - 1), s * (RT_Y1 + 1), 72.0, 112.0))
    for x, y in sonar_tower_bolts():                               # sonar bracket inserts
        cuts.append(vhole(x, y, RT_TOP - 8, RT_TOP, M3_INS))
    return D(body, *cuts)


def part_rear_wishbone():
    """Upper A-frame: hinge tube on the rear tower, M4 rod end at the apex on the axle casing."""
    hx, hz, hy = RAF_HX, RAF_HZ, RAF_HY
    ax0 = RAF_APEX[0] + RODEND_BALL_TO_END + M4_NUT_T + 0.5     # apex block rear face
    ax1 = ax0 + 10.0
    az = RAF_APEX[2]
    apex = box(ax0, ax1, RAF_APEX[1] - 6, RAF_APEX[1] + 6, az - 5, az + 5)
    tube = cyl((hx, -hy, hz), (hx, hy, hz), 4.75)
    arms = []
    for s in (-1, 1):
        arms.append(bar((ax1 - 3, RAF_APEX[1] + s * 4, az), (hx, s * (hy - 4), hz), 7.0, 7.0))
    body = U(apex, tube, *arms, bar((ax1, RAF_APEX[1], az), (hx, RAF_APEX[1], hz), 5.0, 6.0))
    cuts = [cyl((hx, -hy - 1, hz), (hx, hy + 1, hz), M3_CLR / 2),
            cyl((ax0 - 1, RAF_APEX[1], az), (ax1 + 1, RAF_APEX[1], az), M4_CLR / 2),
            hexprism((ax1 - M4_HEAD_T - 0.4, RAF_APEX[1], az), (ax1 + 1, RAF_APEX[1], az), M4_HEAD_AF)]
    return D(body, *cuts)


def part_front_bulkhead():
    """Lower-arm hinge blocks, front shock tower, upper-link tab and servo hanger in one part."""
    parts = [
        box(208.0, 256.0, -17, 17, FZ, FZ + 4),                          # base
        box(FT_X0, FT_X1, -18, 18, FZ, LA_PZ + 6),                       # rear hinge block
        box(LA_X1 + 1.0, LA_X1 + 9.0, -18, 18, FZ, LA_PZ + 6),           # front hinge block
        box(FT_X0, FT_X1, -20, 20, LA_PZ + 6, FSH_TOP[2] + 5),           # tower plate
        box(FT_X1, SERVO_SPLINE_X - SERVO_W / 2 - 0.5, -13, 13,
            SERVO_EAR_Z0 + SERVO_EAR_T, UL_IN[2] - RODEND_EYE_T / 2 - 0.3),  # tab under the upper-link balls
    ]
    # servo cage: the transverse servo hangs by its ears from two struts joined by a top bar
    # that runs back to the tower plate
    sx0, sx1 = SERVO_SPLINE_X - SERVO_W / 2, SERVO_SPLINE_X + SERVO_W / 2
    sy0, sy1 = servo_case_y()
    ear_z1 = SERVO_EAR_Z0 + SERVO_EAR_T
    top_z0, top_z1 = SERVO_Z0 + SERVO_H + 0.5, SERVO_Z0 + SERVO_H + 6.5
    parts += [
        rrect_z(sx0, sx1, sy0 - SERVO_EAR_L - 0.5, sy0 - 0.5, ear_z1, top_z1, 2),           # strut
        rrect_z(sx0, sx1, sy1 + 0.5, sy1 + SERVO_EAR_L + 0.5, ear_z1, top_z1, 2),           # strut
        rrect_z(sx0, sx1, sy0 - SERVO_EAR_L - 0.5, sy1 + SERVO_EAR_L + 0.5, top_z0, top_z1, 2),
        box(FT_X0, sx0 + 1, -13, 13, top_z0, top_z1),                                     # back to the tower
    ]
    # tab -> strut on the spline side (beside the case end)
    cy = sy0 - 0.5 if SERVO_SIDE > 0 else sy1 + 0.5
    parts.append(box(sx0 - 1.5, sx0 + 1, -13 if SERVO_SIDE > 0 else 13, cy, ear_z1, UL_IN[2] - RODEND_EYE_T / 2 - 0.3))
    for s in (-1, 1):   # shock outriggers
        parts.append(box(FT_X1 - 2, FT_X1 + 5, s * 18, s * (FSH_TOP[1] + 6), FSH_TOP[2] - 5, FSH_TOP[2] + 5))
    # gusset under the cantilevered tab
    tab_z0 = SERVO_EAR_Z0 + SERVO_EAR_T
    parts.append(bar((FT_X1, 0, tab_z0 - 9), (FT_X1 + 9, 0, tab_z0), 7, 6, up=(0, 1, 0)))
    body = U(*parts)
    cuts = []
    for s in (-1, 1):
        cuts.append(cyl((FT_X0 - 1, s * LA_PY, LA_PZ), (LA_X1 + 10, s * LA_PY, LA_PZ), M3_CLR / 2))   # hinge pins
        cuts.append(cyl((FSH_TOP[0] + 2, s * FSH_TOP[1], FSH_TOP[2]), (FT_X1 + 4, s * FSH_TOP[1], FSH_TOP[2]), M3_CLR / 2))
        cuts.append(vhole(UL_IN[0], s * UL_IN[1], tab_z0, UL_IN[2], M3_INS))              # upper link balls
        cuts.append(vhole(UL_IN[0], s * UL_IN[1], top_z0 - 1, top_z1, 8.0))            # key access to those bolts
        for x in (214.0, 248.0):
            cuts.append(vhole(x, s * 14.0, FZ, FZ + 4, M3_CLR))
    # clearance between the hinge blocks for the arm bushings (+ swing)
    for s in (-1, 1):
        cuts.append(box(LA_X0 - 0.5, LA_X1 + 0.5, s * (LA_PY - 6.5), s * (LA_PY + 7.5), FZ - 1, LA_PZ + 6.5))
    # motor front shaft passes through the tower
    cuts.append(cyl((FT_X0 - 1, MOTOR_Y, MOTOR_Z), (FT_X1 + 1, MOTOR_Y, MOTOR_Z), 5.0))
    # servo ear screws (M3 self-tapping, from below through the ears) and a cable slot
    for hx, hy in servo_holes():
        cuts.append(vhole(hx, hy, ear_z1, ear_z1 + 8, M3_TAP))
    cable_y = sy0 - SERVO_EAR_L / 2 if SERVO_SIDE > 0 else sy1 + SERVO_EAR_L / 2   # cable leaves at the spline end
    cuts.append(box(SERVO_SPLINE_X - 4, SERVO_SPLINE_X + 4, cable_y - 5, cable_y + 5, top_z0 - 8, top_z0 - 1))
    # body posts on top of the tower: the hood rests on them, a countersunk M3 goes into an insert
    bx, ay = BODY_POST_F
    sx, sy, sr = BODY_POST_F_SEC
    for s in (-1, 1):
        by = s * ay
        plane = body_underside_plane(bx, by, math.hypot(sx, sy) / 2 + 1)
        post = rrect_z(bx - sx / 2, bx + sx / 2, by - sy / 2, by + sy / 2, FSH_TOP[2] - 10, plane[0] + 10, sr)
        body = U(body, D(post, above_plane(bx, by, plane, 0.5)))
        p0, n = plane_point(bx, by, plane, 0.5)
        cuts.append(cyl(vsub(p0, vmul(n, 8.0)), vadd(p0, vmul(n, 1.0)), M3_INS / 2))
    return D(body, *cuts)


def part_lower_arm(s):
    """Lower wishbone: hinge bushing, M4 stud for the lower ball joint, front shock lug."""
    y = lambda v: s * v
    bush = cyl((LA_X0, y(LA_PY), LA_PZ), (LA_X1, y(LA_PY), LA_PZ), 5.0)
    plate = box(LA_X0 + 0.5, LA_X1 - 0.5, y(LA_PY), y(44.0), LA_PZ - 4, LA_PZ + 1)
    stud_y0 = LBJ[1] - RODEND_BALL_TO_END - M4_NUT_T - 0.4
    stud = box(LBJ[0] - 6, LBJ[0] + 6, y(stud_y0 - 10), y(stud_y0), LA_PZ - 4, LBJ[2] + 5)
    lug = box(FSH_BOT[0] + 2.8, FSH_BOT[0] + 6.0, y(FSH_BOT[1] - 6), y(FSH_BOT[1] + 6), LA_PZ - 4, FSH_BOT[2] + 5)
    lug_base = box(FSH_BOT[0] + 2.8, LA_X0 + 1, y(FSH_BOT[1] - 6), y(FSH_BOT[1] + 6), LA_PZ - 4, LA_PZ + 1)
    body = U(bush, plate, stud, lug, lug_base)
    cuts = [
        cyl((LA_X0 - 1, y(LA_PY), LA_PZ), (LA_X1 + 1, y(LA_PY), LA_PZ), M3_CLR / 2),
        cyl((LBJ[0], y(stud_y0 - 11), LBJ[2]), (LBJ[0], y(stud_y0 + 1), LBJ[2]), M4_CLR / 2),
        hexprism((LBJ[0], y(stud_y0 - 11), LBJ[2]), (LBJ[0], y(stud_y0 - 10 + M4_HEAD_T + 0.4), LBJ[2]), M4_HEAD_AF),
        cyl((FSH_BOT[0] + 2, y(FSH_BOT[1]), FSH_BOT[2]), (FSH_BOT[0] + 7, y(FSH_BOT[1]), FSH_BOT[2]), M3_CLR / 2),
        cyl((LBJ[0], y(32.0), LA_PZ - 5), (LBJ[0], y(32.0), LA_PZ + 2), 4.5),             # lightening hole
    ]
    return D(body, *cuts)


def part_knuckle(s):
    """Ball-joint upright: M5 stub axle, lower/upper ball joints (inserts), Ackermann arm."""
    y = lambda v: s * v
    ky0, ky1 = KNUCKLE_Y0, KNUCKLE_Y1
    body = U(
        rrect_y(WB, (31.0 + 56.0) / 2, 18.0, 25.0, 4.0, y(ky0) if s > 0 else y(ky1), y(ky1) if s > 0 else y(ky0)),
        cyl((UBJ[0], y(UBJ[1]), 50.0), (UBJ[0], y(UBJ[1]), UBJ[2] - RODEND_EYE_T / 2 - 0.3), 5.0),
        box(UBJ[0] - 5, UBJ[0] + 5, y(UBJ[1] - 3), y(ky1 - 2), 50.0, UBJ[2] - RODEND_EYE_T / 2 - 0.3),
    )
    tip = steer_arm_tip(s)
    root = (WB + 7.0, y(48.5), STEER_Z - 5.9)
    arm_z1 = STEER_Z - RODEND_EYE_T / 2 - 0.3
    arm = U(bar(root, (tip[0], tip[1], STEER_Z - 5.9), 7.0, 2 * (arm_z1 - (STEER_Z - 5.9)), up=(0, 0, 1)),
            cyl((tip[0], tip[1], STEER_Z - 9.5), (tip[0], tip[1], arm_z1), 4.5))
    body = U(body, arm)
    cuts = [
        cyl((WB, y(ky0 - 1), AXLE_Z), (WB, y(ky1 + 1), AXLE_Z), M5_CLR / 2),
        cyl((LBJ[0], y(LBJ[1]), 30.0), (LBJ[0], y(LBJ[1]), 38.0), M3_INS / 2),
        cyl((UBJ[0], y(UBJ[1]), 50.0), (UBJ[0], y(UBJ[1]), UBJ[2]), M3_INS / 2),
        cyl((tip[0], tip[1], STEER_Z - 10), (tip[0], tip[1], STEER_Z), M3_INS / 2),
    ]
    return D(body, *cuts)


def part_tie_rod(s):
    """Tie rod: eye on the servo horn (M2), M4 stud for the rod end at the knuckle."""
    a = horn_pt(s)
    b = steer_arm_tip(s)
    d = vnorm(vsub(b, a))
    stud_end = vsub(b, vmul(d, RODEND_BALL_TO_END + M4_NUT_T + 0.4))
    stud_start = vsub(stud_end, vmul(d, 10.0))
    eye = cyl((a[0], a[1], a[2] - 2), (a[0], a[1], a[2] + 2), 4.0)
    rod = bar(a, stud_start, 5.0, 4.0)
    blk = bar(stud_start, stud_end, 9.0, 9.0)
    body = U(eye, rod, blk)
    cuts = [cyl((a[0], a[1], a[2] - 3), (a[0], a[1], a[2] + 3), 1.1),
            cyl(vsub(stud_start, vmul(d, 1)), vadd(stud_end, vmul(d, 1)), M4_CLR / 2),
            hexprism(vsub(stud_start, vmul(d, 1)), vadd(stud_start, vmul(d, M4_HEAD_T + 0.4)), M4_HEAD_AF)]
    return D(body, *cuts)


# ---- body shell surface (the post tops are fitted to the inside of the shell) ----------
def _fit_plane(pts):
    """Least squares z = a + b*dx + c*dy through (dx, dy, z) points."""
    s = [[0.0] * 4 for _ in range(3)]
    for dx, dy, z in pts:
        r = (1.0, dx, dy)
        for i in range(3):
            for j in range(3):
                s[i][j] += r[i] * r[j]
            s[i][3] += r[i] * z
    for i in range(3):                      # Gauss-Jordan on the 3 x 3 normal equations
        piv = max(range(i, 3), key=lambda k: abs(s[k][i]))
        s[i], s[piv] = s[piv], s[i]
        for k in range(3):
            if k != i:
                f = s[k][i] / s[i][i]
                s[k] = [s[k][j] - f * s[i][j] for j in range(4)]
    return tuple(s[i][3] / s[i][i] for i in range(3))


def _shell_column(x0, y0, r, which):
    """Lowest (underside) or the next-higher (outside) shell point per 2 mm cell in a disc."""
    cells = {}
    for x, y, z in body_verts():
        dx, dy = x - x0, y - y0
        if dx * dx + dy * dy <= r * r:
            k = (math.floor(dx / 2.0), math.floor(dy / 2.0))
            cells.setdefault(k, []).append((dx, dy, z))
    pts = []
    for v in cells.values():
        lo = min(v, key=lambda p: p[2])
        if which == "under":
            pts.append(lo)
        else:
            pts.append(max((p for p in v if p[2] < lo[2] + 8.0), key=lambda p: p[2]))
    return pts


def body_underside_plane(x0, y0, r):
    """Plane (a, b, c): z = a + b (x - x0) + c (y - y0), under the shell everywhere in the disc."""
    pts = _shell_column(x0, y0, r, "under")
    a, b, c = _fit_plane(pts)
    a -= max(0.0, max(a + b * dx + c * dy - z for dx, dy, z in pts))
    return (a, b, c)


def body_outside_plane(x0, y0, r):
    pts = _shell_column(x0, y0, r, "out")
    a, b, c = _fit_plane(pts)
    a += max(0.0, max(z - (a + b * dx + c * dy) for dx, dy, z in pts))
    return (a, b, c)


def plane_point(x0, y0, plane, gap):
    """Point of the plane (moved 'gap' down along its normal) above (x0, y0), and the normal."""
    a, b, c = plane
    n = vnorm((-b, -c, 1.0))
    return vsub((x0, y0, a), vmul(n, gap)), n


def above_plane(x0, y0, plane, gap, size=200.0):
    """Half space above the plane (lowered by gap), as a big box."""
    p0, n = plane_point(x0, y0, plane, gap)
    u = vnorm(vcross((0, 1, 0), n))
    v = vcross(n, u)
    return obox(vadd(p0, vmul(n, size / 2)), u, v, size, size, size)


def part_sonar_bracket():
    """HC-SR04 holder behind the windscreen, on two arms from the rear tower top. The cans push
    through the plate from behind (snug fit, a drop of hot glue) and the PCB rests on two ledges
    either side of the pin header; the plug hangs free below. The head is tilted SONAR_TILT_DEG up."""
    px = sonar_pcb_x()
    hw = SONAR_ARM_Y + 2.5
    pw, ph = SONAR_PCB[0], SONAR_PCB[1]
    pz0, pz1 = SONAR_Z - ph / 2 - 2, SONAR_Z + ph / 2 + 1
    head = [box(px, px + 3.0, -hw, hw, pz0, pz1)]                                       # plate
    for s in (-1, 1):
        head.append(box(px - SONAR_PCB[2] - 2.0, px + 1.0, s * 8.0, s * (pw / 2), pz0, SONAR_Z - ph / 2))  # ledge
    head = U(*head)
    for s in (-1, 1):
        D(head, cyl((px - 1, s * SONAR_CAN_Y, SONAR_Z), (px + 4, s * SONAR_CAN_Y, SONAR_Z), SONAR_CAN_D / 2 + 0.2))
    head = sonar_xf(head)
    base = box(RT_X0 + 4, RT_X1, -hw, hw, RT_TOP, RT_TOP + 4)
    parts = [base, head]
    for s in (-1, 1):
        end = sonar_pt((px + 1.5, s * SONAR_ARM_Y, pz0 + 3))
        parts.append(bar((RT_X1 - 3, s * SONAR_ARM_Y, RT_TOP + 4), end, 5.0, 6.0, ext=1.0))
    body = U(*parts)
    cuts = [vhole(x, y, RT_TOP, RT_TOP + 4, M3_CLR) for x, y in sonar_tower_bolts()]
    return D(body, *cuts)


# =====================================================================================
# PURCHASED / REFERENCE PARTS (not printed: for fit, interference and CG)
# =====================================================================================
def ref_parts():
    r = {}
    # rear axle + crown gear + pinion + bearings
    ax = cyl((0, -AXLE_L / 2 + HEX_L, AXLE_Z), (0, AXLE_L / 2 - HEX_L, AXLE_Z), AXLE_D / 2)
    for s in (-1, 1):
        ax = U(ax, hexprism((0, s * (AXLE_L / 2 - HEX_L), AXLE_Z), (0, s * AXLE_L / 2, AXLE_Z), HEX_AF))
    ax = U(ax, cyl((0, CROWN_Y - CROWN_T / 2, AXLE_Z), (0, CROWN_Y + CROWN_T / 2, AXLE_Z), CROWN_D / 2),
           cyl((0, CROWN_HUB[0], AXLE_Z), (0, CROWN_HUB[1], AXLE_Z), CROWN_HUB[2] / 2))
    r["axle"] = ax
    r["pinion"] = U(cone((PINION_TIP_X, PINION_Y, AXLE_Z), (PINION_TIP_X + PINION_HEAD_L, PINION_Y, AXLE_Z), 2.0, 4.0),
                    cyl((PINION_TIP_X + PINION_HEAD_L, PINION_Y, AXLE_Z), (PINION_TIP_X + PINION_L, PINION_Y, AXLE_Z), 2.0))
    brg = None
    for y in AXLE_BRG_Y:
        b = D(cyl((0, y, AXLE_Z), (0, y + AXLE_BRG_T, AXLE_Z), AXLE_BRG_D / 2), cyl((0, y - 1, AXLE_Z), (0, y + 3, AXLE_Z), AXLE_D / 2))
        brg = b if brg is None else U(brg, b)
    for x in PIN_BRG_X:
        brg = U(brg, D(cyl((x, PINION_Y, AXLE_Z), (x + PIN_BRG_T, PINION_Y, AXLE_Z), PIN_BRG_D / 2),
                       cyl((x - 1, PINION_Y, AXLE_Z), (x + 3, PINION_Y, AXLE_Z), 2.0)))
    r["bearings"] = brg
    # driveline
    p0 = (DS_REAR_X, PINION_Y, AXLE_Z)
    p1 = ds_front()
    r["driveshaft"] = U(cyl(p0, p1, 4.5), cyl(p0, vadd(p0, vmul(vnorm(vsub(p1, p0)), 12)), 6.0),
                        cyl(vsub(p1, vmul(vnorm(vsub(p1, p0)), 12)), p1, 6.0))
    m0 = (MOTOR_X0, MOTOR_Y, MOTOR_Z)
    r["motor"] = U(cyl(m0, (MOTOR_X0 + MOTOR_L, MOTOR_Y, MOTOR_Z), MOTOR_D / 2),
                   cyl((MOTOR_X0 - MOTOR_SHAFT_L, MOTOR_Y, MOTOR_Z), m0, MOTOR_SHAFT_D / 2),
                   cyl((MOTOR_X0 + MOTOR_L, MOTOR_Y, MOTOR_Z), (MOTOR_X0 + MOTOR_L + 23, MOTOR_Y, MOTOR_Z), MOTOR_SHAFT_D / 2))
    r["coupler"] = cyl((MOTOR_X0 - COUPLER_L + 2, MOTOR_Y, MOTOR_Z), (MOTOR_X0 + 1 - 1, MOTOR_Y, MOTOR_Z), COUPLER_D / 2)
    r["battery"] = battery_envelope(0.0)
    # servo (upside down) + horn
    sx0, sx1 = SERVO_SPLINE_X - SERVO_W / 2, SERVO_SPLINE_X + SERVO_W / 2
    sy0, sy1 = servo_case_y()
    sv = box(sx0, sx1, sy0, sy1, SERVO_Z0, SERVO_Z0 + SERVO_H)
    sv = U(sv, box(sx0, sx1, sy0 - SERVO_EAR_L, sy1 + SERVO_EAR_L, SERVO_EAR_Z0, SERVO_EAR_Z0 + SERVO_EAR_T),
           cyl((SERVO_SPLINE_X, 0, SERVO_Z0), (SERVO_SPLINE_X, 0, SERVO_Z0 - 4), 3.0),
           box(SERVO_SPLINE_X - 3, SERVO_SPLINE_X + 3, -HORN_R - 1, HORN_R + 1, SERVO_Z0 - 5, SERVO_Z0 - 3))
    r["servo"] = sv
    # wheels: tyres (rims are imported meshes)
    tyres = None
    for x, yw in ((0.0, REAR_WHEEL_Y), (WB, FRONT_WHEEL_Y)):
        for s in (-1, 1):
            t = D(cyl((x, s * (yw - TYRE_W / 2), AXLE_Z), (x, s * (yw + TYRE_W / 2), AXLE_Z), TYRE_OD / 2),
                  cyl((x, s * (yw - TYRE_W / 2 - 1), AXLE_Z), (x, s * (yw + TYRE_W / 2 + 1), AXLE_Z), 31.6))
            tyres = t if tyres is None else U(tyres, t)
    r["tyres"] = tyres
    # shocks (body + shaft), links
    def shock(a, b, d_body, eye):
        dd = vnorm(vsub(b, a))
        L = vlen(vsub(b, a))
        return U(cyl(vsub(b, vmul(dd, L * 0.55)), vsub(b, vmul(dd, eye)), d_body / 2),
                 cyl(vadd(a, vmul(dd, eye)), vsub(b, vmul(dd, L * 0.55)), 1.6),
                 cyl(vadd(a, vmul(dd, eye)), vadd(a, vmul(dd, eye + 4)), d_body / 2))
    shk = None
    for s in (-1, 1):
        for a, b, dbody in ((side_pt(RSH_BOT, s), side_pt(RSH_TOP, s), 16.0), (side_pt(FSH_BOT, s), side_pt(FSH_TOP, s), 14.0)):
            sh = shock(a, b, dbody, 10.0)
            shk = sh if shk is None else U(shk, sh)
    r["shocks"] = shk
    links = None
    for s in (-1, 1):
        for a, b, rad in ((side_pt(RLL_AXLE, s), side_pt(RLL_CHAS, s), 2.8),      # blue rods
                          (side_pt(UL_IN, s), side_pt(UBJ, s), 2.2),              # front upper links
                          (side_pt(LBJ, s), (LBJ[0], s * (LBJ[1] - RODEND_BALL_TO_END), LBJ[2]), 2.2),
                          (RAF_APEX, (RAF_APEX[0] + RODEND_BALL_TO_END, RAF_APEX[1], RAF_APEX[2]), 2.2),
                          (steer_arm_tip(s), vadd(steer_arm_tip(s), vmul(vnorm(vsub(horn_pt(s), steer_arm_tip(s))), RODEND_BALL_TO_END)), 2.2)):
            l = cyl(a, b, rad)
            links = l if links is None else U(links, l)
        for c in (side_pt(RLL_AXLE, s), side_pt(RLL_CHAS, s), side_pt(UL_IN, s), side_pt(UBJ, s), side_pt(LBJ, s), steer_arm_tip(s)):
            links = U(links, sph(c, 3.0))
    links = U(links, sph(RAF_APEX, 3.0))
    r["links"] = links
    # electronics boxes
    el = U(box(88, 138, 14, 60, FZ + DECK_T + 6, FZ + DECK_T + 46),          # HW-039 (BTS7960) + heatsink
           box(86, 140, -38, -14, FZ + DECK_T + 6, FZ + DECK_T + 20),        # 12V->5V buck converter
           box(100, 125, -12, 12, 55, 62))                                   # Nano + nRF24 + MPU on the bridge
    px = sonar_pcb_x()
    sonar = U(box(px - SONAR_PCB[2], px, -SONAR_PCB[0] / 2, SONAR_PCB[0] / 2,
                  SONAR_Z - SONAR_PCB[1] / 2, SONAR_Z + SONAR_PCB[1] / 2),                  # HC-SR04 PCB
              box(px - SONAR_PCB[2] - 2.5, px, -6, 6, SONAR_Z - SONAR_PCB[1] / 2 - 16, SONAR_Z - SONAR_PCB[1] / 2),  # pins + plug
              cyl((px, -SONAR_CAN_Y, SONAR_Z), (SONAR_X, -SONAR_CAN_Y, SONAR_Z), SONAR_CAN_D / 2),
              cyl((px, SONAR_CAN_Y, SONAR_Z), (SONAR_X, SONAR_CAN_Y, SONAR_Z), SONAR_CAN_D / 2))
    el = U(el, sonar_xf(sonar))
    r["electronics"] = el
    return r


# =====================================================================================
# MESH REFERENCES (rims, body): transformed in Python, then imported
# =====================================================================================
def read_stl(path):
    d = open(path, "rb").read()
    n = struct.unpack("<I", d[80:84])[0]
    tris = []
    for k in range(n):
        o = 84 + k * 50 + 12
        tris.append(struct.unpack_from("<9f", d, o))
    return tris


def write_stl(path, tris):
    out = bytearray(80)
    out += struct.pack("<I", len(tris))
    for t in tris:
        out += struct.pack("<3f", 0.0, 0.0, 0.0)
        out += struct.pack("<9f", *t)
        out += b"\x00\x00"
    with open(path, "wb") as f:
        f.write(out)


def map_tris(tris, fn):
    out = []
    for t in tris:
        a = fn(t[0], t[1], t[2])
        b = fn(t[3], t[4], t[5])
        c = fn(t[6], t[7], t[8])
        out.append(a + b + c)
    return out


def make_reference_meshes(log):
    os.makedirs(REF_DIR, exist_ok=True)
    rim = read_stl(RIM_SRC)
    files = []
    for name, x, yw in (("rim_RL", 0.0, REAR_WHEEL_Y), ("rim_RR", 0.0, -REAR_WHEEL_Y),
                        ("rim_FL", WB, FRONT_WHEEL_Y), ("rim_FR", WB, -FRONT_WHEEL_Y)):
        if yw > 0:   # rim z (inner face +18) -> towards the car centre
            fn = lambda rx, ry, rz, x=x, yw=yw: (x + rx, yw - (rz + 1.0), AXLE_Z + ry)
        else:
            fn = lambda rx, ry, rz, x=x, yw=yw: (x - rx, yw + (rz + 1.0), AXLE_Z + ry)
        p = os.path.join(REF_DIR, name + ".stl")
        write_stl(p, map_tris(rim, fn))
        files.append(p)
    # body shell in car coordinates
    bm = body_map()
    p = os.path.join(REF_DIR, "body_scaled.stl")
    write_stl(p, bm["tris"])
    files.append(p)
    V = bm["verts"]
    log.append("body: %.0f x %.0f x %.0f mm after scaling x%.2f, lowest point z = %.0f" %
               (max(q[0] for q in V) - min(q[0] for q in V), max(q[1] for q in V) - min(q[1] for q in V),
                max(q[2] for q in V) - min(q[2] for q in V), BODY_SCALE, min(q[2] for q in V)))
    return files


_BODY = {}


def body_map():
    """The body STL turned upright (undo the print tilt), scaled and placed. Cached."""
    key = (BODY_ROT_DEG, BODY_SCALE, BODY_FLIP, BODY_X_REAR, BODY_LOW_Z)
    if _BODY.get("key") == key:
        return _BODY
    src = read_stl(BODY_SRC)
    a = math.radians(BODY_ROT_DEG)
    c, s = math.cos(a), math.sin(a)
    rot = lambda x, y, z: (x, y * c - z * s, y * s + z * c)      # (width, height, length)
    pts = [rot(t[i], t[i + 1], t[i + 2]) for t in src for i in (0, 3, 6)]
    xmid = (min(p[0] for p in pts) + max(p[0] for p in pts)) / 2
    umin = min(p[1] for p in pts)
    lmin, lmax = min(p[2] for p in pts), max(p[2] for p in pts)
    k = BODY_SCALE
    sgn = -1.0 if BODY_FLIP else 1.0

    def fb(x, y, z):
        w_, u_, l_ = rot(x, y, z)
        along = (l_ - lmin) if not BODY_FLIP else (lmax - l_)
        return (BODY_X_REAR + along * k, sgn * (w_ - xmid) * k, BODY_LOW_Z + (u_ - umin) * k)
    tris = map_tris(src, fb)
    verts = list({(round(t[i], 2), round(t[i + 1], 2), round(t[i + 2], 2)) for t in tris for i in (0, 3, 6)})
    _BODY.clear()
    _BODY.update(key=key, tris=tris, verts=verts)
    return _BODY


def body_verts():
    return body_map()["verts"]


# =====================================================================================
# DOCUMENT / COMPONENTS
# =====================================================================================
def get_design():
    app = adsk.core.Application.get()
    for i in range(app.documents.count):
        doc = app.documents.item(i)
        try:
            des = adsk.fusion.Design.cast(doc.products.itemByProductType("DesignProductType"))
        except Exception:
            des = None
        if des and des.rootComponent.attributes.itemByName("car_chassis", "generated"):
            doc.activate()
            return des
    doc = app.documents.add(adsk.core.DocumentTypes.FusionDesignDocumentType)
    des = adsk.fusion.Design.cast(app.activeProduct)
    des.rootComponent.attributes.add("car_chassis", "generated", "1")
    return des


def clear(des):
    root = des.rootComponent
    if des.designType != adsk.fusion.DesignTypes.DirectDesignType:
        des.designType = adsk.fusion.DesignTypes.DirectDesignType
    for coll in (root.occurrences, root.bRepBodies, root.meshBodies, root.sketches):
        for i in range(coll.count - 1, -1, -1):
            coll.item(i).deleteMe()


def find_appearance(words):
    app = adsk.core.Application.get()
    for li in range(app.materialLibraries.count):
        lib = app.materialLibraries.item(li)
        try:
            apps = lib.appearances
        except Exception:
            continue
        for i in range(apps.count):
            a = apps.item(i)
            n = a.name.lower()
            if all(w in n for w in words):
                return a
    return None


PRINTED = [
    ("chassis_rear", lambda: part_chassis("rear")),
    ("chassis_front", lambda: part_chassis("front")),
    ("electronics_deck", part_deck),
    ("electronics_bridge", part_bridge),
    ("motor_strap_rear", lambda: part_motor_strap(0)),
    ("motor_strap_front", lambda: part_motor_strap(1)),
    ("rear_casing_lower", lambda: part_rear_casing("lower")),
    ("rear_casing_upper", lambda: part_rear_casing("upper")),
    ("rear_tower", part_rear_tower),
    ("rear_wishbone", part_rear_wishbone),
    ("front_bulkhead", part_front_bulkhead),
    ("lower_arm_L", lambda: part_lower_arm(1)),
    ("lower_arm_R", lambda: part_lower_arm(-1)),
    ("knuckle_L", lambda: part_knuckle(1)),
    ("knuckle_R", lambda: part_knuckle(-1)),
    ("tie_rod_L", lambda: part_tie_rod(1)),
    ("tie_rod_R", lambda: part_tie_rod(-1)),
    ("sonar_bracket", part_sonar_bracket),
]

# purchased-part masses (g) for the CG estimate; printed parts use their volume
REF_MASS = {"axle": 25, "pinion": 4, "bearings": 6, "driveshaft": 35, "motor": 300, "coupler": 8,
            "battery": 330, "servo": 55, "tyres": 4 * 60, "shocks": 2 * 22 + 2 * 28, "links": 60,
            "electronics": 110}
RIM_MASS = 45
PRINT_DENSITY = 1.27 * 0.55     # PETG, ~50 % infill -> effective g/cm3


def add_part(root, name, temp, appearance=None):
    occ = root.occurrences.addNewComponent(adsk.core.Matrix3D.create())
    comp = occ.component
    comp.name = name
    b = comp.bRepBodies.add(temp)
    b.name = name
    if appearance:
        b.appearance = appearance
    return occ, b


def build(step="all"):
    t0 = time.time()
    log = []
    des = get_design()
    root = des.rootComponent
    if step in ("all", "geometry"):
        clear(des)
        printed_app = find_appearance(["plastic", "matte", "black"]) or find_appearance(["plastic"])
        ref_app = find_appearance(["aluminum", "satin"]) or find_appearance(["steel"])
        tyre_app = find_appearance(["rubber"])
        for name, fn in PRINTED:
            add_part(root, name, fn(), printed_app)
        refs = ref_parts()
        for name, temp in refs.items():
            occ, b = add_part(root, "REF_" + name, temp, tyre_app if name == "tyres" else ref_app)
        files = make_reference_meshes(log)
        ref_occ = root.occurrences.addNewComponent(adsk.core.Matrix3D.create())
        ref_occ.component.name = "REF_meshes"
        for p in files:
            ref_occ.component.meshBodies.add(p, adsk.fusion.MeshUnits.MillimeterMeshUnit)
        log.append("geometry: %d printed parts, %d reference parts" % (len(PRINTED), len(refs)))
    if step in ("all", "check"):
        log += check(des)
        log += dynamic_checks(des)
        log += body_clearance(des)
        log += sonar_beam_check()
    if step in ("all", "export"):
        log += export(des)
    log.append("done in %.1f s" % (time.time() - t0))
    return "\n".join(log)


def bodies_by_prefix(root):
    printed, refs = [], []
    for i in range(root.occurrences.count):
        occ = root.occurrences.item(i)
        comp = occ.component
        for j in range(comp.bRepBodies.count):
            b = comp.bRepBodies.item(j)
            (refs if comp.name.startswith("REF_") else printed).append((comp.name, b))
    return printed, refs


def check(des):
    log = []
    root = des.rootComponent
    printed, refs = bodies_by_prefix(root)
    # mass + CG (body shell not included)
    tot, mx, mz = 0.0, 0.0, 0.0
    for name, b in printed:
        m = b.volume * PRINT_DENSITY
        c = b.physicalProperties.centerOfMass
        tot += m; mx += m * c.x * 10; mz += m * c.z * 10
    for name, b in refs:
        key = name[4:]
        m = REF_MASS.get(key, 0)
        c = b.physicalProperties.centerOfMass
        tot += m; mx += m * c.x * 10; mz += m * c.z * 10
    for x in (0.0, 0.0, WB, WB):     # rims
        tot += RIM_MASS; mx += RIM_MASS * x; mz += RIM_MASS * AXLE_Z
    xcg, zcg = mx / tot, mz / tot
    log.append("mass without body: %.0f g" % tot)
    log.append("CG: x = %.1f mm, z = %.1f mm  ->  front/rear = %.0f/%.0f %%" %
               (xcg, zcg, 100 * xcg / WB, 100 - 100 * xcg / WB))
    for name, b in printed:
        log.append("   %-20s %6.1f cm3  %5.0f g" % (name, b.volume, b.volume * PRINT_DENSITY))
    # interference between all solid bodies
    coll = adsk.core.ObjectCollection.create()
    for name, b in printed + refs:
        coll.add(b)
    ii = des.createInterferenceInput(coll)
    ii.areCoincidentFacesIncluded = False
    res = des.analyzeInterference(ii)
    hits = []
    for i in range(res.count):
        r = res.item(i)
        vol = r.interferenceBody.volume * 1000.0 if r.interferenceBody else 0.0
        if vol > 0.5:
            hits.append((vol, r.entityOne.name, r.entityTwo.name))
    hits.sort(reverse=True)
    log.append("interferences > 0.5 mm3: %d" % len(hits))
    for vol, a, b in hits:
        log.append("   %-20s x %-20s %9.1f mm3" % (a, b, vol))
    return log


def _xform(temp, m):
    tbm().transform(temp, m)
    return temp


def rot_m(p, q, ang_deg):
    m = adsk.core.Matrix3D.create()
    m.setToRotation(math.radians(ang_deg), V3(vnorm(vsub(q, p))), P3(*p))
    return m


def move_m(d):
    m = adsk.core.Matrix3D.create()
    m.translation = adsk.core.Vector3D.create(cm(d[0]), cm(d[1]), cm(d[2]))
    return m


def overlap_mm3(a, b):
    t = tbm().copy(a)
    tbm().booleanOperation(t, tbm().copy(b), INTER)
    if t is None or t.faces.count == 0:
        return 0.0
    return t.volume * 1000.0


def tyre_temp(x, yw):
    return D(cyl((x, yw - TYRE_W / 2, AXLE_Z), (x, yw + TYRE_W / 2, AXLE_Z), TYRE_OD / 2),
             cyl((x, yw - TYRE_W / 2 - 1, AXLE_Z), (x, yw + TYRE_W / 2 + 1, AXLE_Z), 31.6))


def dynamic_checks(des):
    """Steering lock, front bump, rear bump and roll against the fixed parts."""
    log = []
    printed, refs = bodies_by_prefix(des.rootComponent)
    fixed = {n: b for n, b in printed + refs}
    front_fixed = ["chassis_front", "front_bulkhead", "REF_servo", "REF_motor", "REF_electronics", "motor_strap_front"]
    rear_fixed = ["chassis_rear", "rear_tower", "REF_battery", "electronics_deck", "REF_electronics"]
    cases = []
    for s in (-1, 1):
        kp0, kp1 = side_pt(LBJ, s), side_pt(UBJ, s)
        for ang in (-32.0, 32.0):
            cases.append(("steer %s %+.0f deg" % ("L" if s > 0 else "R", ang),
                          _xform(tyre_temp(WB, s * FRONT_WHEEL_Y), rot_m(kp0, kp1, ang)), front_fixed))
        cases.append(("front bump %s +22 mm" % ("L" if s > 0 else "R"),
                      _xform(tyre_temp(WB, s * FRONT_WHEEL_Y), move_m((0, 0, 22))), front_fixed))
    rear_axle = lambda: U(tyre_temp(0, REAR_WHEEL_Y), tyre_temp(0, -REAR_WHEEL_Y),
                          part_rear_casing("lower"), part_rear_casing("upper"))
    cases.append(("rear bump +17 mm", _xform(rear_axle(), move_m((0, 0, 17))), rear_fixed))
    for ang in (-6.0, 6.0):
        cases.append(("rear roll %+.0f deg" % ang,
                      _xform(_xform(rear_axle(), rot_m((-50, 0, AXLE_Z), (50, 0, AXLE_Z), ang)), move_m((0, 0, 6))),
                      rear_fixed))
    for label, moving, names in cases:
        hits = []
        for n in names:
            if n in fixed:
                v = overlap_mm3(moving, fixed[n])
                if v > 0.5:
                    hits.append("%s %.0f mm3" % (n, v))
        log.append("   %-22s %s" % (label, ", ".join(hits) if hits else "clear"))
    return ["dynamic clearance:"] + log


def body_clearance(des, margin=2.0):
    """Body shell vs everything: shell vertices inside a part (grown by 'margin' via a
    sampled offset test), and inside the tyres at full bump with steering lock / axle roll."""
    # the shell rests on the post tops (0.5 mm gap by design): leave those spots out
    zones = [(BODY_POST_F[0], s * BODY_POST_F[1], 10.0) for s in (-1, 1)] + [(BODY_POST_R[0], BODY_POST_R[1], 12.0)]
    V = [p for p in body_verts()
         if all((p[0] - zx) ** 2 + (p[1] - zy) ** 2 > zr * zr for zx, zy, zr in zones)]
    inside = adsk.fusion.PointContainment.PointInsidePointContainment
    offs = [(0, 0, 0)] + [vmul(d, margin) for d in ((1, 0, 0), (-1, 0, 0), (0, 1, 0), (0, -1, 0), (0, 0, 1), (0, 0, -1))]

    def count(temp_or_body, m=margin):
        bb = temp_or_body.boundingBox
        lo = (bb.minPoint.x * 10 - m, bb.minPoint.y * 10 - m, bb.minPoint.z * 10 - m)
        hi = (bb.maxPoint.x * 10 + m, bb.maxPoint.y * 10 + m, bb.maxPoint.z * 10 + m)
        n = 0
        for p in V:
            if lo[0] < p[0] < hi[0] and lo[1] < p[1] < hi[1] and lo[2] < p[2] < hi[2]:
                for o in offs:
                    if temp_or_body.pointContainment(P3(*vadd(p, o))) == inside:
                        n += 1
                        break
        return n
    log = []
    printed, refs = bodies_by_prefix(des.rootComponent)
    for name, b in printed + refs:
        if name == "REF_tyres":
            continue
        n = count(b)
        if n:
            log.append("   %-22s %d shell points closer than %.0f mm" % (name, n, margin))
    cases = []
    for s in (-1, 1):
        kp0, kp1 = side_pt(LBJ, s), side_pt(UBJ, s)
        for ang in (-32.0, 0.0, 32.0):
            cases.append(("front tyre %s bump +22, steer %+.0f" % ("L" if s > 0 else "R", ang),
                          _xform(_xform(tyre_temp(WB, s * FRONT_WHEEL_Y), rot_m(kp0, kp1, ang)), move_m((0, 0, 22)))))
    for ang in (-6.0, 0.0, 6.0):
        rear = U(tyre_temp(0, REAR_WHEEL_Y), tyre_temp(0, -REAR_WHEEL_Y))
        cases.append(("rear tyres bump +17, roll %+.0f" % ang,
                      _xform(_xform(rear, rot_m((-50, 0, AXLE_Z), (50, 0, AXLE_Z), ang)), move_m((0, 0, 17)))))
    for label, t in cases:
        n = count(t)
        if n:
            log.append("   %-34s %d shell points closer than %.0f mm" % (label, n, margin))
    # at the post tops: no shell point may be inside a part (no margin)
    away = set(V)
    V, offs = [p for p in body_verts() if p not in away], [(0, 0, 0)]
    for name, b in printed:
        n = count(b, 0.0)
        if n:
            log.append("   %-22s %d shell points inside it at the body posts" % (name, n))
    return ["body shell clearance (%.0f mm margin, post seats exact): %s" %
            (margin, "all clear" if not log else "%d problems" % len(log))] + log


def sonar_beam_check(margin_deg=0.0):
    """Body shell inside the HC-SR04 beam: a cone of SONAR_BEAM_DEG (+margin) half angle from
    the 16 mm can face. Points are sampled on the shell triangles every ~2 mm. Steep hits
    (incidence < 60 deg, facing the sensor) would echo back; grazing ones reflect away."""
    tris = body_map()["tris"]
    tanh = math.tan(math.radians(SONAR_BEAM_DEG + margin_deg))
    r0 = SONAR_CAN_D / 2
    log = []
    for s in (-1, 1):
        o, ax = sonar_axis(s)
        n_all, steep, near = 0, 0, None
        for t in tris:
            A, B, C = t[0:3], t[3:6], t[6:9]
            if max(A[0], B[0], C[0]) < o[0] - 5 or max(A[2], B[2], C[2]) < 120:
                continue
            n = vcross(vsub(B, A), vsub(C, A))
            nl = vlen(n)
            if nl < 1e-9:
                continue
            k = max(1, int(max(vlen(vsub(B, A)), vlen(vsub(C, A)), vlen(vsub(C, B))) / 2.0))
            for i in range(k + 1):
                for j in range(k + 1 - i):
                    p = vadd(A, vadd(vmul(vsub(B, A), i / k), vmul(vsub(C, A), j / k)))
                    d = vsub(p, o)
                    a = vdot(d, ax)
                    if a <= 0 or a > 1000:
                        continue
                    if vlen(vsub(d, vmul(ax, a))) < r0 + a * tanh:
                        n_all += 1
                        dl = vlen(d)
                        if vdot(n, d) < 0 and abs(vdot(n, d)) / (nl * dl) > 0.5:
                            steep += 1
                        if near is None or dl < near[0]:
                            near = (dl, p)
        log.append("   %s transducer: %d shell points in the beam, %d of them steep%s" %
                   ("left" if s > 0 else "right", n_all, steep,
                    "" if near is None else ", nearest %.0f mm at (%.0f, %.0f, %.0f)" % (near[0], *near[1])))
    t = math.radians(SONAR_TILT_DEG - SONAR_BEAM_DEG)
    zb = SONAR_Z - SONAR_CAN_D / 2
    for dist in (250, 500, 1000):
        log.append("   %4d mm ahead of the car the beam reaches down to z = %.0f mm" %
                   (dist, zb + (FRONT_X1 - SONAR_X + dist) * math.tan(t)))
    return ["sonar beam (%.0f deg half angle + 16 mm aperture, tilt %.0f deg):" %
            (SONAR_BEAM_DEG + margin_deg, SONAR_TILT_DEG)] + log


def export(des):
    log = []
    os.makedirs(STL_DIR, exist_ok=True)
    em = des.exportManager
    printed, refs = bodies_by_prefix(des.rootComponent)
    for name, b in printed:
        opt = em.createSTLExportOptions(b, os.path.join(STL_DIR, name + ".stl"))
        opt.meshRefinement = adsk.fusion.MeshRefinementSettings.MeshRefinementHigh
        opt.sendToPrintUtility = False
        em.execute(opt)
    em.execute(em.createSTEPExportOptions(os.path.join(OUT_DIR, "car_chassis_assembly.step")))
    em.execute(em.createFusionArchiveExportOptions(os.path.join(OUT_DIR, "car_chassis.f3d")))
    log.append("exported %d STLs, STEP and F3D to %s" % (len(printed), OUT_DIR))
    return log


def run(_context):
    print(build("all"))
