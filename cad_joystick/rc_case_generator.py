"""
RC remote control case - parametric generator for Autodesk Fusion.

Run it as a Fusion script (Utilities > Scripts and Add-Ins) or through the Fusion MCP.
It (re)builds everything in the active design, which must be empty or one this script made.

Coordinate system (mm)
    origin = centre of the main PCB top surface
    +X     = right, as in the "PCB-TOP" photo
    +Y     = back edge (antenna / potentiometer side)
    +Z     = up (button side)
The case splits into TOP and BOTTOM at Z = Z_PART, which is the potentiometer shaft axis.
The pot bushings therefore sit in half-holes, so the PCB can drop straight in.

Every component position below was measured from the photos on the mm grid paper.
Expect +-1 mm error. Each value is a parameter: change it and run the script again.
"""
import adsk.core
import adsk.fusion
import math
import os
import time

# =====================================================================================
# PARAMETERS (mm)
# =====================================================================================
OUT_DIR = r"C:\Users\kiril\git\mariunder-three"

# ---- shell -------------------------------------------------------------------------
WALL = 2.5                 # wall / roof / floor thickness
Z_TOP_WING = 9.8           # outer top over buttons, display, joysticks (inner 7.3 sits just above the 7.0 button rings)
Z_TOP_SPINE = 14.0         # outer top of the raised centre "spine" at the back (inner 11.5; the SMA jack body reaches 10.7)
SPINE_FLAT_Y = 30.0        # the spine top is flat behind this Y (SMA jack, ESP32 USB opening) ...
SPINE_FRONT = (-28.5, 11.0)  # ... and slopes down to its front end (Y, Z), which stops short of the wings' front
                             # round; leaves 1.0 mm over the ESP32 module's front edge
Z_BOTTOM = -30.0           # outer bottom (18650 holder bottom sits at -27.0, floor inside at -27.5)
Z_PART = -14.6             # parting plane = pot axis (13 mm below the 1.6 mm PCB)
SPINE_X = (-36.5, 14.5)    # outer X limits of the spine (ESP32 left edge -33.7, nRF right edge 11.2)
R_TOP = 5.0                # top outer edge fillet
R_GRIP_TOP = 12.0          # top outer edge over the two handles (palm rest), same as the bottom
# Right handle (the left one is mirrored), points near the outline, in order along the edge:
# outer side: R_TOP -> R_GRIP_TOP between the first two, full R_GRIP_TOP around the tip,
# inner side: back to R_TOP between the last two. The change follows an S-curve (smoothstep).
GRIP_RAMP = ((113.0, -15.0), (110.0, -70.0), (64.5, -72.0), (48.0, -40.0))
R_BOTTOM = 12.0            # bottom outer edge fillet (rounded grips)
R_SPINE_V = 6.0            # spine vertical corners
R_SPINE_TOP = 3.0          # spine top edges (rounded on the spine alone, so low parts show only the top of the round)
R_SPINE_BASE = 1.0         # concave fillet where the spine meets the wings

# Outline, right half (X >= 0), from the back centre clockwise to the front centre.
# The left half is the mirror image. The script fits a smooth closed spline through the points.
OUTLINE_R = [(0, 41.3), (35, 41.3), (60, 41.0), (78, 39.8), (92, 37.2), (103, 32.0),
             (109.5, 22.0), (111.3, 8.0), (112.0, -8.0), (113.0, -26.0), (113.5, -45.0),
             (111.5, -65.0), (105.5, -82.0), (95.5, -92.5), (83.0, -95.5), (72.0, -90.5),
             (66.0, -78.0), (62.0, -60.0), (57.5, -47.0), (47.0, -39.5), (30.0, -36.0), (0, -35.2)]

# ---- main PCB (perfboard 130 x 60 x 1.6) -------------------------------------------
PCB_W, PCB_D, PCB_T = 130.0, 60.0, 1.6
PCB_CLR = 0.3

# ---- top-side parts (from the PCB-TOP photo) ---------------------------------------
BLUE_C = (37.0, -12.1)         # centre of the blue diamond
BLUE_DX, BLUE_DY = 12.0, 10.0  # half spacings: 24 mm left-right, 20 mm top-bottom
YELLOW = [(-54.4, -8.4), (-43.4, -21.4)]   # 17 mm apart
BTN_HOLE_D = 13.4              # 12 mm caps, extra clearance for photo error
YEL_HOLE_D = 13.0              # tighter: the lower yellow button sits next to the spine wall
LED_C, LED_HOLE_D = (-40.8, 23.3), 5.4
BUZZER_C = (3.0, 23.5)       # on the PCB UNDERSIDE, facing down: between the battery board and the PCB back edge
BUZZER_D, BUZZER_H = 12.0, 9.5
SOUND_HOLE_D, SOUND_HOLE_PITCH = 2.0, 4.0       # floor grille under the buzzer: 1 centre hole + a ring of 6
DISP_C = (35.0, 19.4)                           # 0.96" OLED visible area centre
DISP_WIN = (25.0, 14.0, 1.5)                    # window w, h, corner r (active area 21.7 x 10.9)
DISP_BEZEL = (29.0, 18.0, 3.0, 0.8)             # recessed bezel w, h, r, depth
JOY_C = [(-85.3, 4.3), (87.9, 1.8)]             # joystick module hole-pattern centres
JOY_HOLE_D, JOY_CHAMFER = 29.0, 1.5             # the 26 mm dome swings out to r 13.6 when tilted 15-30 deg
JOY_PITCH = (26.0, 20.0)                        # mounting hole spacing x, y
JOY_BOARD = (37.0, 26.0, 1.6)                   # from the side photo
JOY_BOARD_TOP_Z = -4.0                          # joystick boards sit 4 mm below the main PCB top (dome rim
                                                # 2.2 mm below the case top, inside the opening)
# Joystick module, heights above its board top (side photo): pivot (pot shafts), dome rim (26 mm),
# dome top / stem (10 mm), cap (20 mm) bottom and top
JOY_PIVOT_H, JOY_RIM_H, JOY_DOME_H, JOY_STEM_H, JOY_CAP_H = 7.5, 11.6, 19.7, 23.2, 28.9
JOY_CONN = (11.5, 13.0, 7.6)                    # connector at the inner board end: reach past the board, width, height
# The boards sit on posts that rise from the BOTTOM shell (screws from above): posts coming down from
# the top shell would be in the way of the dome rim when the stick is pushed diagonally.
JOY_POST_D = 8.0                                # posts for M3 heat-set inserts (2 mm wall)
JOY_INSERT_D, JOY_INSERT_DEPTH = 4.0, 7.0       # M3 insert (L 5.7) hole; deep enough for M3x8 screws
ESP_BOARD_TOP_Z = 4.5                           # top of the ESP32 DevKit PCB above the main PCB
NRF_BOARD_TOP_Z = 6.0                           # top of the nRF24 PCB above the main PCB
SMA_C, SMA_HOLE_D = (4.2, NRF_BOARD_TOP_Z + 0.4), 7.2   # (X, Z) antenna jack through the back wall
ESP_USB_C, ESP_USB_SLOT = (-19.7, ESP_BOARD_TOP_Z + 1.5), (12.5, 9.0, 2.0)  # (X, Z), plug-body channel (w, h, r)
# ESP32 micro-USB port housing: a tunnel in the top shell from the back wall to a thin plate just in front
# of the socket; the plate has a smaller opening for the plug tip, and the plug body seats against it.
ESP_USB_FACE_Y = 31.4            # front face of the ESP32's micro-USB socket (measure yours)
ESP_PORT_GAP, ESP_PORT_WALL = 0.5, 0.8          # socket face -> plate, plate thickness (plug stands off 1.3 mm)
ESP_PORT_OPEN = (10.0, 5.0, 1.5)                # plate opening for the plug tip (w, h, r); roomy for position error
ESP_PORT_SHELL = 1.5                            # tunnel wall thickness

# ---- potentiometers (bottom side, shafts out of the back wall) ---------------------
POT_X = 53.0                     # +-53 -> 106 mm apart
POT_Z = Z_PART
POT_HOLE_D = 8.6                 # 8 mm threaded bushing
POT_NUT_AF, POT_NUT_T = 10.0, 2.0   # hex nut: 10 mm across flats (11.5 across corners), thickness
POT_BUSHING_END_Y, POT_SHAFT_END_Y = 36.6, 44.0   # end of the threaded bushing / of the 6 mm shaft

# ---- potentiometer knobs (separate printed bodies, "soft touch T18" style) ------------------
KNOB_D, KNOB_H = 14.0, 14.0          # 1 mm clear all round inside the 16 mm pocket; 14 mm long
KNOB_GAP = 0.4                       # knob face to the end of the bushing
KNOB_BORE_D, KNOB_BORE_DEPTH = 6.1, 9.0          # takes up to 9 mm of shaft (trim longer shafts)
KNOB_SPLINES, KNOB_SPLINE_TIP_D = 18, 5.5        # 18 ribs that bite into a T18 knurled 6 mm shaft
KNOB_FLUTES, KNOB_FLUTE_R = 20, 0.9  # grip flutes (the two either side of the pointer are left out)
KNOB_TOP_R, KNOB_BASE_R = 2.0, 0.6
KNOB_MARK = (1.2, 0.8, 4.0)          # pointer line: width, depth, length down the side (separate inlay body)
POCKET_R = 8.0                   # round recess around each shaft: room for the nut and a 10 mm socket (OD <= 15)
POCKET_FLOOR_Y = (30.1, 32.6)    # wall the pot nut clamps against (inner face, outer face)

# ---- 18650 Battery Shield V3 (battery down, component side up) ---------------------
BAT_C = (2.5, -2.5)              # PCB centre: under the middle of the main PCB, clear of the pot bodies
BAT_PCB = (99.0, 29.0, 1.6)
BAT_HOLES = (95.0, 25.0)         # all four holes get standoffs
BAT_TOP_Z = -6.4                 # upward-facing side (micro-USB side, now unused); 4.8 mm under the main PCB
BAT_CELL_H = 19.0                # holder + cell below its PCB (measured); holder bottom 0.5 mm above the floor
BAT_STANDOFF_D, BAT_PILOT_D = 7.0, 2.6
USB_MICRO_FROM_END = 10.0        # micro-USB centre from the PCB end

# ---- TP4056 USB-C charger board (only its USB-C socket is used, wired to the battery shield) --
# The board lies flat in a cradle on the bottom shell, USB-C facing the back wall.
# The socket is centred on the parting plane, so its opening is split between the two shells.
TP_X = -30.0                     # board centre X (port sits between the left pot pocket and the ESP32 slot)
TP_BOARD = (17.0, 28.0, 1.0)     # width (X), length (Y), PCB thickness -- measure yours
TP_USB = (8.94, 3.26, 7.35, 0.5) # USB-C socket width, height, depth, overhang past the board end
TP_CLR = 0.3
TP_OPENING = (9.6, 3.9, 1.5)     # socket opening w, h, r
TP_PLUG_POCKET = (13.0, 7.5, 3.0)  # outside recess for the cable's plug body (w, h, r)
TP_PORT_WALL = 0.8               # wall left between the recess and the inside, so the plug seats fully
TP_HOOK_Y = (6.0, 12.0)          # snap hooks along the long edges, measured from the board's front end
TP_HOOK_OVER, TP_HOOK_T = 0.6, 2.0  # hook overlap onto the board edge, blade thickness

# ---- case bolts: M4 + heat-set inserts ---------------------------------------------
BOSS_D = 12.0                          # leaves ~1.8 mm around the 8.4 mm counterbore
INSERT_D, INSERT_DEPTH = 5.6, 10.0     # M4 heat-set insert (OD ~5.7-6.0, L 8.1)
BOLT_HEAD_D = 7.8                      # M4 screw head diameter (yours)
BOLT_D, CBORE_D, CBORE_DEPTH = 4.5, BOLT_HEAD_D + 0.6, 7.0   # M4x16: clearance hole, counterbore (0.3 mm/side), depth
BOLTS_FULL = [(88, 27), (-88, 27), (86, -68), (-86, -68), (63, -38), (-63, -38)]
BOLTS_LOW = [(-12, 32.0), (18, 32.0)]  # near the back wall, webbed to it; their top bosses stop under the PCB
                                       # (9.3 mm from the edge, so the counterbore clears the R12 bottom round)
BOLTS_LOW_TOP_Z = -3.0
BOLTS_LOW_D = (9.5, 12.0)              # (top boss, bottom boss): slim on top to clear the battery PCB

# ---- PCB clamping ------------------------------------------------------------------
BRACKET_DOWN = -4.0              # corner brackets in the top shell reach this Z (outside the PCB)
PCB_POSTS = [(62, -27), (-62, -27)]
PCB_POST_D = 6.0

# ---- stiffening ribs on the inside floor of the bottom shell -----------------------------------
# They join the screw bosses, joystick posts, PCB posts and battery standoffs (see rib_segments) and
# stay clear of the battery holder, the TP4056 cradle, the sound grille and the pots.
RIB_T, RIB_H = 3.0, 6.0                 # rib width, height above the floor

# ---- engraving on the underside of the bottom shell -------------------------------------------
ENGRAVE_TEXT = 'MARIUNDER 3'
ENGRAVE_C = (0.0, 0.0)          # centre of the text on the underside (between the handles and the sound grille)
ENGRAVE_H, ENGRAVE_DEPTH = 8.0, 0.6
ENGRAVE_FONTS = ('Arial Black', 'Arial')   # first one that is installed; Arial is set bold

# ---- alignment lip (bottom shell, rises into the top shell) ------------------------
LIP_T, LIP_H, LIP_CLR = 1.2, 2.0, 0.15

# =====================================================================================
# helpers
# =====================================================================================
JOIN = adsk.fusion.FeatureOperations.JoinFeatureOperation
CUT = adsk.fusion.FeatureOperations.CutFeatureOperation
INTERSECT = adsk.fusion.FeatureOperations.IntersectFeatureOperation
NEWBODY = adsk.fusion.FeatureOperations.NewBodyFeatureOperation
CT = adsk.core.Curve3DTypes


def cm(v):
    return v / 10.0


def mm(v):
    return v * 10.0


def P3(x, y, z):
    return adsk.core.Point3D.create(cm(x), cm(y), cm(z))


def VI(v):
    return adsk.core.ValueInput.createByReal(cm(v))


def tbm():
    return adsk.fusion.TemporaryBRepManager.get()


def t_box(x0, x1, y0, y1, z0, z1):
    xa, xb = sorted((x0, x1))
    ya, yb = sorted((y0, y1))
    za, zb = sorted((z0, z1))
    obb = adsk.core.OrientedBoundingBox3D.create(
        P3((xa + xb) / 2, (ya + yb) / 2, (za + zb) / 2),
        adsk.core.Vector3D.create(1, 0, 0), adsk.core.Vector3D.create(0, 1, 0),
        cm(xb - xa), cm(yb - ya), cm(zb - za))
    return tbm().createBox(obb)


def t_cyl(p1, p2, r1, r2=None):
    return tbm().createCylinderOrCone(P3(*p1), cm(r1), P3(*p2), cm(r1 if r2 is None else r2))


def t_union(parts):
    base = parts[0]
    for p in parts[1:]:
        tbm().booleanOperation(base, p, adsk.fusion.BooleanTypes.UnionBooleanType)
    return base


def t_box_rot45_y(xc, zc, y0, y1, a):
    """Square bar of side a along Y, rotated 45 deg and centred on (xc, zc): cuts a 45 deg chamfer."""
    s = math.sqrt(0.5)
    obb = adsk.core.OrientedBoundingBox3D.create(
        P3(xc, (y0 + y1) / 2, zc), adsk.core.Vector3D.create(0, 1, 0), adsk.core.Vector3D.create(s, 0, s),
        cm(abs(y1 - y0)), cm(a), cm(a))
    return tbm().createBox(obb)


def t_rrect_z(cx, cy, w, h, r, z0, z1):
    """Rounded rectangle prism along Z."""
    parts = [t_box(cx - w / 2 + r, cx + w / 2 - r, cy - h / 2, cy + h / 2, z0, z1),
             t_box(cx - w / 2, cx + w / 2, cy - h / 2 + r, cy + h / 2 - r, z0, z1)]
    for sx in (-1, 1):
        for sy in (-1, 1):
            x, y = cx + sx * (w / 2 - r), cy + sy * (h / 2 - r)
            parts.append(t_cyl((x, y, z0), (x, y, z1), r))
    return t_union(parts)


def t_rrect_y(cx, cz, w, h, r, y0, y1):
    """Rounded rectangle prism along Y (for holes in the back wall)."""
    parts = [t_box(cx - w / 2 + r, cx + w / 2 - r, y0, y1, cz - h / 2, cz + h / 2),
             t_box(cx - w / 2, cx + w / 2, y0, y1, cz - h / 2 + r, cz + h / 2 - r)]
    for sx in (-1, 1):
        for sz in (-1, 1):
            x, z = cx + sx * (w / 2 - r), cz + sz * (h / 2 - r)
            parts.append(t_cyl((x, y0, z), (x, y1, z), r))
    return t_union(parts)


def by_name(comp, name):
    for i in range(comp.bRepBodies.count):
        b = comp.bRepBodies.item(i)
        if b.name == name:
            return b
    raise RuntimeError('body not found: ' + name)


def pieces(comp, name):
    """A boolean can split a body into several, named 'X', 'X (1)', 'X (2)'... Return all of them."""
    out = []
    for i in range(comp.bRepBodies.count):
        b = comp.bRepBodies.item(i)
        if b.name == name or b.name.startswith(name + ' ('):
            out.append(b)
    return out


def combine(root, target, tools, op, keep=False):
    coll = adsk.core.ObjectCollection.create()
    for t in tools:
        coll.add(t)
    ci = root.features.combineFeatures.createInput(target, coll)
    ci.operation = op
    ci.isKeepToolBodies = keep
    return root.features.combineFeatures.add(ci)


def add_temp(comp, temp, name):
    b = comp.bRepBodies.add(temp)
    b.name = name
    return b


def extrude(root, profiles, z0, z1, op=NEWBODY, participants=None):
    coll = adsk.core.ObjectCollection.create()
    for p in profiles:
        coll.add(p)
    ei = root.features.extrudeFeatures.createInput(coll, op)
    ei.startExtent = adsk.fusion.OffsetStartDefinition.create(VI(z0))
    ei.setOneSideExtent(adsk.fusion.DistanceExtentDefinition.create(VI(z1 - z0)),
                        adsk.fusion.ExtentDirections.PositiveExtentDirection)
    if participants:
        ei.participantBodies = participants
    return root.features.extrudeFeatures.add(ei)


def fillet(root, sets):
    fi = root.features.filletFeatures.createInput()
    n = 0
    for edges, r in sets:
        if not edges:
            continue
        coll = adsk.core.ObjectCollection.create()
        for e in edges:
            coll.add(e)
        fi.edgeSetInputs.addConstantRadiusEdgeSet(coll, VI(r), True)
        n += len(edges)
    if n == 0:
        return None
    fi.isRollingBallCorner = True
    return root.features.filletFeatures.add(fi)


def grip_radii(pts, s):
    """Top edge radius at each sampled outline point (pts in mm, s = length along the edge):
    R_TOP on the main body, easing to R_GRIP_TOP over the handles (see GRIP_RAMP)."""
    r = [R_TOP] * len(pts)

    def nearest(p):
        return min(range(len(pts)), key=lambda i: (pts[i][0] - p[0]) ** 2 + (pts[i][1] - p[1]) ** 2)

    for sx in (1, -1):
        a, b, c, d = sorted(nearest((sx * x, y)) for x, y in GRIP_RAMP)   # either direction around
        for i in range(a, d + 1):
            if i <= b:
                t = (s[i] - s[a]) / (s[b] - s[a])
            elif i >= c:
                t = (s[d] - s[i]) / (s[d] - s[c])
            else:
                t = 1.0
            r[i] = R_TOP + (R_GRIP_TOP - R_TOP) * t * t * (3 - 2 * t)
    return r


def edge_chain(edges):
    """Order tangent-connected edges end to end. Returns [(edge, forward), ...]."""
    left = list(edges)

    def shared(v):
        return sum(1 for e in edges if e.startVertex == v or e.endVertex == v) > 1

    first = next((e for e in left if not shared(e.startVertex)), None)
    fwd = True
    if first is None:
        first = next((e for e in left if not shared(e.endVertex)), left[0])
        fwd = shared(first.startVertex) is False
    chain = [(first, fwd)]
    left.remove(first)
    while left:
        e0, f0 = chain[-1]
        tip = e0.endVertex if f0 else e0.startVertex
        nxt = next((e for e in left if e.startVertex == tip or e.endVertex == tip), None)
        if nxt is None:
            raise RuntimeError('edges do not form one chain')
        chain.append((nxt, nxt.startVertex == tip))
        left.remove(nxt)
    return chain


def fillet_variable(root, edges, radii_fn, step_mm=6.0):
    """Variable-radius fillet over a tangent chain of edges. radii_fn(points_mm, lengths) gives the radius
    at sampled points; control points go where it starts or stops changing and about every step_mm
    in between (positions are fractions of the chain length)."""
    chain = edge_chain(edges)
    n = 600
    pts, s_all = [], []
    run = 0.0
    for e, fwd in chain:
        ev = e.evaluator
        _, p0, p1 = ev.getParameterExtents()
        _, total = ev.getLengthAtParameter(p0, p1)
        for i in range(n + 1):
            s = total * i / n
            _, par = ev.getParameterAtLength(p0, s if fwd else total - s)
            _, pt = ev.getPointAtParameter(par)
            pts.append((mm(pt.x), mm(pt.y)))
            s_all.append(mm(run + s))
        run += total
    rs = radii_fn(pts, s_all)
    pos, rad = [], []
    last = -1e9
    for i in range(1, len(pts) - 1):
        flat_before, flat_after = abs(rs[i] - rs[i - 1]) < 1e-6, abs(rs[i + 1] - rs[i]) < 1e-6
        if flat_before != flat_after or (not flat_after and s_all[i] - last >= step_mm):
            if s_all[i] - last > 0.5:
                pos.append(adsk.core.ValueInput.createByReal(s_all[i] / mm(run)))
                rad.append(VI(rs[i]))
                last = s_all[i]
    coll = adsk.core.ObjectCollection.create()
    for e, _ in chain:
        coll.add(e)
    fi = root.features.filletFeatures.createInput()
    es = fi.edgeSetInputs.addVariableRadiusEdgeSet(coll, VI(rs[0]), VI(rs[-1]), False)
    if pos:
        es.setMidRadii(rad, pos)
    return root.features.filletFeatures.add(fi)


def zr(e):
    bb = e.boundingBox
    return mm(bb.minPoint.z), mm(bb.maxPoint.z)


def near(a, b, tol=0.05):
    return abs(a - b) < tol


def flat_at(e, z):
    a, b = zr(e)
    return near(a, z) and near(b, z)


def is_sharp(e, tol_deg=8.0):
    if e.faces.count != 2:
        return False
    p = e.pointOnEdge
    ok1, n1 = e.faces.item(0).evaluator.getNormalAtPoint(p)
    ok2, n2 = e.faces.item(1).evaluator.getNormalAtPoint(p)
    if not (ok1 and ok2):
        return True
    return math.degrees(n1.angleTo(n2)) > tol_deg


def ctype(e):
    return e.geometry.curveType


def outline_points():
    left = [(-x, y) for (x, y) in reversed(OUTLINE_R) if x != 0]
    return OUTLINE_R + left


def outline_sketch(root, with_spine_lines):
    sk = root.sketches.add(root.xYConstructionPlane)
    sk.isComputeDeferred = True
    pts = adsk.core.ObjectCollection.create()
    for x, y in outline_points():
        pts.add(P3(x, y, 0))
    spl = sk.sketchCurves.sketchFittedSplines.add(pts)
    spl.isClosed = True
    if with_spine_lines:
        for x in SPINE_X:
            sk.sketchCurves.sketchLines.addByTwoPoints(P3(x, -120, 0), P3(x, 80, 0))
    sk.isComputeDeferred = False
    return sk


def usb_micro_xz():
    return BAT_C[0] - BAT_PCB[0] / 2 + USB_MICRO_FROM_END, BAT_TOP_Z + 1.45


def bolt_positions():
    return BOLTS_FULL + BOLTS_LOW


def spine_z(y):
    """Outer top of the spine at Y."""
    if y >= SPINE_FLAT_Y:
        return Z_TOP_SPINE
    fy, fz = SPINE_FRONT
    return Z_TOP_SPINE - (Z_TOP_SPINE - fz) * (SPINE_FLAT_Y - y) / (SPINE_FLAT_Y - fy)


def t_spine_slope_cut():
    """Wedge that removes everything above the sloped spine top, in front of SPINE_FLAT_Y."""
    fy, fz = SPINE_FRONT
    th = math.atan2(Z_TOP_SPINE - fz, SPINE_FLAT_Y - fy)
    u = (0.0, math.cos(th), math.sin(th))        # up the slope, toward the back
    n = (0.0, -math.sin(th), math.cos(th))       # slope normal (up)
    length, height = (SPINE_FLAT_Y + 120.0) / math.cos(th), 40.0
    c = (0.0, SPINE_FLAT_Y - u[1] * length / 2 + n[1] * height / 2,
         Z_TOP_SPINE - u[2] * length / 2 + n[2] * height / 2)
    obb = adsk.core.OrientedBoundingBox3D.create(
        P3(*c), adsk.core.Vector3D.create(1, 0, 0), adsk.core.Vector3D.create(*u), cm(300.0), cm(length), cm(height))
    return tbm().createBox(obb)


def back_wall_inner_y():
    return OUTLINE_R[0][1] - WALL


def tp_geometry():
    """TP4056 board placement: (x0, x1, y_front, y_back, z_bottom, z_top) of its PCB."""
    w, l, t = TP_BOARD
    y_back = back_wall_inner_y()               # board end touches the inside of the back wall
    z_top = Z_PART - TP_USB[1] / 2             # socket centred on the parting plane
    return TP_X - w / 2, TP_X + w / 2, y_back - l, y_back, z_top - t, z_top


# =====================================================================================
# geometry stages
# =====================================================================================
def prepare(design, root):
    marker = root.attributes.itemByName('rc_case', 'generated')
    busy = root.bRepBodies.count or root.occurrences.count or root.sketches.count
    if busy and not marker:
        raise RuntimeError('The active design is not empty and was not made by this generator. '
                           'Open a new design and run again.')
    if design.designType != adsk.fusion.DesignTypes.DirectDesignType:
        design.designType = adsk.fusion.DesignTypes.DirectDesignType
    for coll in (root.occurrences, root.bRepBodies, root.sketches, root.constructionPlanes):
        for i in range(coll.count - 1, -1, -1):
            coll.item(i).deleteMe()
    root.attributes.add('rc_case', 'generated', '1')


def build_envelope(root, log):
    # Slab from the plain outline: its top edge is one closed edge, which takes the variable top round
    sk0 = outline_sketch(root, False)
    env = extrude(root, [sk0.profiles.item(0)], Z_BOTTOM, Z_TOP_WING).bodies.item(0)
    env.name = 'ENV'
    sk0.deleteMe()

    def edges(name, pred):
        return [e for e in by_name(root, name).edges if pred(e)]

    fillet(root, [(edges('ENV', lambda e: flat_at(e, Z_BOTTOM) and is_sharp(e)), R_BOTTOM)])
    fillet_variable(root, edges('ENV', lambda e: flat_at(e, Z_TOP_WING) and is_sharp(e)), grip_radii)

    # The spine is built as its own body that reaches down into the wings, sloped, and rounded on its own.
    # Where it rises only a little above the wings, just the top of its round shows. At the back it is
    # flush with the outline and reaches below the wings' top round.
    sk = outline_sketch(root, True)
    profs = [sk.profiles.item(i) for i in range(sk.profiles.count)]
    spine = [p for p in profs if SPINE_X[0] < mm(p.areaProperties().centroid.x) < SPINE_X[1]]
    if len(spine) != 1:
        raise RuntimeError('expected exactly one spine profile, got %d' % len(spine))
    z_sb = Z_TOP_WING - max(R_TOP, R_SPINE_TOP) - 0.5
    sb = extrude(root, spine, z_sb, Z_TOP_SPINE).bodies.item(0)
    sb.name = 'SPINE'
    sk.deleteMe()
    add_temp(root, t_union([t_spine_slope_cut(),
                            t_box(-300, 300, -300, SPINE_FRONT[0], -100, 100)]), 'SLOPE')   # + front end
    combine(root, by_name(root, 'SPINE'), pieces(root, 'SLOPE'), CUT)
    fillet(root, [(edges('SPINE', lambda e: ctype(e) == CT.Line3DCurveType and zr(e)[1] - zr(e)[0] > 1.0 and is_sharp(e)
                         and e.boundingBox.maxPoint.x - e.boundingBox.minPoint.x < 1e-4
                         and e.boundingBox.maxPoint.y - e.boundingBox.minPoint.y < 1e-4), R_SPINE_V)])
    fillet(root, [(edges('SPINE', lambda e: zr(e)[0] > z_sb + 0.5 and is_sharp(e)), R_SPINE_TOP)])
    combine(root, by_name(root, 'ENV'), [by_name(root, 'SPINE')], JOIN)

    def spine_face(f):    # faces that only exist above the wing top (spine sides, its rounds)
        return mm(f.boundingBox.minPoint.z) > Z_TOP_WING - 0.5

    try:
        fillet(root, [(edges('ENV', lambda e: flat_at(e, Z_TOP_WING) and is_sharp(e)
                             and all(spine_face(f) for f in e.faces)), R_SPINE_BASE)])
    except Exception as ex:  # cosmetic only
        log.append('spine base fillet skipped: %s' % ex)
    env = by_name(root, 'ENV')
    log.append('envelope volume %.0f cm3' % env.physicalProperties.volume)
    return env


def additive_solids():
    adds = []
    for (x, y) in BOLTS_FULL:
        adds.append(t_cyl((x, y, Z_BOTTOM - 1), (x, y, Z_TOP_SPINE + 1), BOSS_D / 2))
    for (x, y) in BOLTS_LOW:
        rt, rb = BOLTS_LOW_D[0] / 2, BOLTS_LOW_D[1] / 2
        adds.append(t_cyl((x, y, Z_PART - 0.01), (x, y, BOLTS_LOW_TOP_Z), rt))
        adds.append(t_box(x - rt, x + rt, y, 60, Z_PART - 0.01, BOLTS_LOW_TOP_Z))     # web to the back wall
        adds.append(t_cyl((x, y, Z_BOTTOM - 1), (x, y, Z_PART + 0.01), rb))
        adds.append(t_box(x - rb, x + rb, y, 60, Z_BOTTOM - 1, Z_PART + 0.01))
    # blocks that carry the potentiometer pockets
    for s in (1, -1):
        x0 = s * (POT_X - POCKET_R - WALL)
        x1 = s * (POT_X + POCKET_R + WALL)
        adds.append(t_box(x0, x1, POCKET_FLOOR_Y[0], 60, POT_Z - POCKET_R - WALL, POT_Z + POCKET_R + WALL))
    # PCB corner brackets (L-shaped once the PCB clearance is cut away)
    hx, hy = PCB_W / 2, PCB_D / 2
    for sx in (1, -1):
        for sy in (1, -1):
            adds.append(t_box(sx * (hx - 5), sx * (hx + 2), sy * (hy - 5), sy * (hy + 2),
                              BRACKET_DOWN, Z_TOP_SPINE + 1))
    # ESP32 USB port housing (the tunnel walls and the plate; the openings are cut in cutting_solids)
    ex, ez = ESP_USB_C
    hw, hh = ESP_USB_SLOT[0] / 2 + ESP_PORT_SHELL, ESP_USB_SLOT[1] / 2 + ESP_PORT_SHELL
    adds.append(t_box(ex - hw, ex + hw, ESP_USB_FACE_Y + ESP_PORT_GAP, 60, ez - hh, ez + hh))
    return t_union(adds)


def joy_holes():
    for (cx, cy) in JOY_C:
        for dx in (-1, 1):
            for dy in (-1, 1):
                yield cx + dx * JOY_PITCH[0] / 2, cy + dy * JOY_PITCH[1] / 2


def joy_conn_box(cx, cy):
    """Connector envelope at the board end that faces the main PCB, up to the main PCB's edge
    (how it steps onto the main PCB is not modelled)."""
    s = -1 if cx > 0 else 1
    x_end = cx + s * JOY_BOARD[0] / 2
    reach = min(JOY_CONN[0], abs(x_end) - PCB_W / 2 - 0.2)
    return (x_end - s * 4.0, x_end + s * reach, cy - JOY_CONN[1] / 2, cy + JOY_CONN[1] / 2,
            JOY_BOARD_TOP_Z, JOY_BOARD_TOP_Z + JOY_CONN[2])


def pocket_tools():
    tools = []
    for s in (1, -1):
        x = s * POT_X
        tools.append(t_cyl((x, POCKET_FLOOR_Y[1], POT_Z), (x, 60, POT_Z), POCKET_R))
    return t_union(tools)


def cutting_solids():
    cuts = []
    z0, z1 = Z_TOP_WING - WALL - 1.0, Z_TOP_SPINE + 2.0

    def vhole(x, y, d):
        cuts.append(t_cyl((x, y, z0), (x, y, z1), d / 2))

    bx, by = BLUE_C
    for dx, dy in ((BLUE_DX, 0), (-BLUE_DX, 0), (0, BLUE_DY), (0, -BLUE_DY)):
        vhole(bx + dx, by + dy, BTN_HOLE_D)
    for (x, y) in YELLOW:
        vhole(x, y, YEL_HOLE_D)
    vhole(LED_C[0], LED_C[1], LED_HOLE_D)
    # display window + recessed bezel
    cuts.append(t_rrect_z(DISP_C[0], DISP_C[1], DISP_WIN[0], DISP_WIN[1], DISP_WIN[2], z0, z1))
    cuts.append(t_rrect_z(DISP_C[0], DISP_C[1], DISP_BEZEL[0], DISP_BEZEL[1], DISP_BEZEL[2],
                          Z_TOP_WING - DISP_BEZEL[3], z1))
    # (joystick holes: see joystick_cuts, kept out of this union)
    # back wall: antenna, ESP32 USB, USB-C adapter
    yb0, yb1 = 34.0, 60.0
    cuts.append(t_cyl((SMA_C[0], yb0, SMA_C[1]), (SMA_C[0], yb1, SMA_C[1]), SMA_HOLE_D / 2))
    # ESP32 port housing: plug-body channel from outside down to the plate, plug-tip opening through the plate
    ex, ez = ESP_USB_C
    plate0 = ESP_USB_FACE_Y + ESP_PORT_GAP
    plate1 = plate0 + ESP_PORT_WALL
    cuts.append(t_rrect_y(ex, ez, ESP_USB_SLOT[0], ESP_USB_SLOT[1], ESP_USB_SLOT[2], plate1, yb1))
    cuts.append(t_rrect_y(ex, ez, ESP_PORT_OPEN[0], ESP_PORT_OPEN[1], ESP_PORT_OPEN[2], plate0 - 1.0, plate1 + 0.5))
    # TP4056 USB-C port: socket opening through the wall + outside recess for the cable's plug body
    cuts.append(t_rrect_y(TP_X, Z_PART, TP_OPENING[0], TP_OPENING[1], TP_OPENING[2], yb0, yb1))
    cuts.append(t_rrect_y(TP_X, Z_PART, TP_PLUG_POCKET[0], TP_PLUG_POCKET[1], TP_PLUG_POCKET[2],
                          back_wall_inner_y() + TP_PORT_WALL, yb1))
    # potentiometer knob pockets + shaft holes
    cuts.append(pocket_tools())
    for s in (1, -1):
        x = s * POT_X
        cuts.append(t_cyl((x, POCKET_FLOOR_Y[0] - 1, POT_Z), (x, POCKET_FLOOR_Y[1] + 0.5, POT_Z), POT_HOLE_D / 2))
    # PCB clearance inside the corner brackets
    hx, hy = PCB_W / 2, PCB_D / 2
    for sx in (1, -1):
        for sy in (1, -1):
            cuts.append(t_box(sx * (hx - 6), sx * (hx + PCB_CLR), sy * (hy - 6), sy * (hy + PCB_CLR),
                              BRACKET_DOWN - 1, 0.0))
    # bolts: insert hole in the top half, clearance + counterbore in the bottom half
    for (x, y) in bolt_positions():
        cuts.append(t_cyl((x, y, Z_PART - 0.01), (x, y, Z_PART + INSERT_DEPTH), INSERT_D / 2))
        cuts.append(t_cyl((x, y, Z_BOTTOM - 1), (x, y, Z_PART + 0.01), BOLT_D / 2))
        cuts.append(t_cyl((x, y, Z_BOTTOM - 1), (x, y, Z_BOTTOM + CBORE_DEPTH), CBORE_D / 2))
    return t_union(cuts)


def t_bar(p, q, w, z0, z1):
    """Straight rib from p to q (x, y), width w, from z0 to z1."""
    (x0, y0), (x1, y1) = p, q
    dx, dy = x1 - x0, y1 - y0
    length = math.hypot(dx, dy)
    obb = adsk.core.OrientedBoundingBox3D.create(
        P3((x0 + x1) / 2, (y0 + y1) / 2, (z0 + z1) / 2),
        adsk.core.Vector3D.create(dx / length, dy / length, 0), adsk.core.Vector3D.create(-dy / length, dx / length, 0),
        cm(length), cm(w), cm(z1 - z0))
    return tbm().createBox(obb)


def rib_segments():
    """Rib centre lines, from post centre to post centre."""
    segs = []
    bx, by = BAT_C
    hx, hy = BAT_HOLES[0] / 2, BAT_HOLES[1] / 2
    for s in (1, -1):
        cx, cy = JOY_C[1] if s > 0 else JOY_C[0]
        px, py = JOY_PITCH[0] / 2, JOY_PITCH[1] / 2
        j_in_f, j_out_f = (cx - s * px, cy - py), (cx + s * px, cy - py)
        j_in_b, j_out_b = (cx - s * px, cy + py), (cx + s * px, cy + py)
        handle, inner, back = sorted([b for b in BOLTS_FULL if b[0] * s > 0], key=lambda b: b[1])
        bat_f, bat_b = (bx + s * hx, by - hy), (bx + s * hx, by + hy)
        segs += [(handle, inner), (handle, j_out_f), (inner, j_in_f), (back, j_out_b),     # handle triangles
                 (j_in_f, j_out_f), (j_out_f, j_out_b), (j_out_b, j_in_b), (j_in_b, j_in_f),  # joystick posts
                 (bat_f, inner), (bat_f, j_in_f), (bat_b, back)]                          # battery standoffs out
    segs.append((PCB_POSTS[1], PCB_POSTS[0]))                                  # across the front
    segs.append((BOLTS_LOW[0], BOLTS_LOW[1]))                                  # across the back
    segs.append((BOLTS_LOW[1], (bx + hx, by + hy)))                            # back boss to battery standoff
    return segs


def joystick_cuts():
    """Joystick hole + 45 deg chamfer, and a 1 mm relief in the roof over each board's connector.
    Returned as separate tool bodies: merged into the big cut union they came out with a gap."""
    out = []
    for (cx, cy) in JOY_C:
        r = JOY_HOLE_D / 2
        out.append(t_cyl((cx, cy, Z_TOP_WING - WALL - 1.0), (cx, cy, Z_TOP_SPINE + 2.0), r))
        out.append(t_cyl((cx, cy, Z_TOP_WING - JOY_CHAMFER - 0.5), (cx, cy, Z_TOP_WING + 0.5),
                         r - 0.5, r + JOY_CHAMFER + 0.5))
        x0, x1, y0, y1, _, z1 = joy_conn_box(cx, cy)
        if z1 + 0.3 > Z_TOP_WING - WALL:   # connector close to the roof: relief pocket in the roof underside
            s = -1 if cx > 0 else 1      # reach into the joystick hole
            out.append(t_box(x0 - s * 3.0, x1, y0 - 1.5, y1 + 1.5, z1 - 3.0, max(z1 + 0.6, Z_TOP_WING - WALL + 1.0)))
    return out


def bottom_additions():
    adds, cuts = [], []
    floor_in = Z_BOTTOM + WALL
    side_a = BAT_TOP_Z - BAT_PCB[2]            # battery side, facing down
    bx, by = BAT_C
    # standoffs for all four mounting holes
    for sx in (-1, 1):
        for sy in (-1, 1):
            x, y = bx + sx * BAT_HOLES[0] / 2, by + sy * BAT_HOLES[1] / 2
            adds.append(t_cyl((x, y, floor_in - 0.5), (x, y, side_a), BAT_STANDOFF_D / 2))
            cuts.append(t_cyl((x, y, side_a - 10), (x, y, side_a + 1), BAT_PILOT_D / 2))
    # TP4056 cradle: seat, front stop and two snap hooks; the back end butts against the back wall
    x0, x1, yf, yb, zb, zt = tp_geometry()
    adds.append(t_box(x0 + 1.0, x1 - 1.0, yf, yb, floor_in - 0.5, zb))                       # seat
    cuts.append(t_box(TP_X - 5.5, TP_X + 5.5, yb - 9.0, yb + 0.1, zb - 1.2, zb + 0.01))       # socket-pin relief
    adds.append(t_box(x0, x1, yf - TP_CLR - 1.5, yf - TP_CLR, floor_in - 0.5, zb + 0.7))     # front stop
    hy0, hy1 = yf + TP_HOOK_Y[0], yf + TP_HOOK_Y[1]
    hook_z0, hook_z1 = zt + 0.1, zt + 1.0
    for edge, s in ((x0, -1), (x1, 1)):          # s points away from the board
        blade_in = edge + s * TP_CLR
        blade_out = blade_in + s * TP_HOOK_T
        tip = edge - s * TP_HOOK_OVER
        adds.append(t_box(blade_in, blade_out, hy0, hy1, floor_in - 0.5, hook_z1))           # flexible blade
        adds.append(t_box(tip, blade_in, hy0, hy1, hook_z0, hook_z1))                        # hook
        cuts.append(t_box_rot45_y(tip, hook_z1, hy0 - 1, hy1 + 1, TP_HOOK_OVER * math.sqrt(2) * 1.2))  # lead-in
    # rest pads under the cell holder
    cell_bottom = side_a - BAT_CELL_H
    for xo in (-25.0, 15.0):
        adds.append(t_box(bx + xo - 4, bx + xo + 4, by - 8, by + 8, floor_in - 0.5, cell_bottom - 0.1))
    # stiffening ribs; the bolt holes are cut again because the ribs run into the bosses
    for p, q in rib_segments():
        adds.append(t_bar(p, q, RIB_T, floor_in - 0.5, floor_in + RIB_H))
    for (x, y) in bolt_positions():
        cuts.append(t_cyl((x, y, Z_BOTTOM - 1), (x, y, Z_PART + 0.01), BOLT_D / 2))
        cuts.append(t_cyl((x, y, Z_BOTTOM - 1), (x, y, Z_BOTTOM + CBORE_DEPTH), CBORE_D / 2))
    # joystick board posts with M3 inserts at the top (screws go in from above, through the board)
    joy_bottom = JOY_BOARD_TOP_Z - JOY_BOARD[2]
    for (x, y) in joy_holes():
        adds.append(t_cyl((x, y, floor_in - 0.5), (x, y, joy_bottom), JOY_POST_D / 2))
        cuts.append(t_cyl((x, y, joy_bottom - JOY_INSERT_DEPTH), (x, y, joy_bottom + 1.0), JOY_INSERT_D / 2))
    # sound holes in the floor under the buzzer
    bzx, bzy = BUZZER_C
    for i in range(7):
        a = math.radians(60 * i)
        r = 0.0 if i == 6 else SOUND_HOLE_PITCH
        x, y = bzx + r * math.cos(a), bzy + r * math.sin(a)
        cuts.append(t_cyl((x, y, Z_BOTTOM - 1), (x, y, floor_in + 0.5), SOUND_HOLE_D / 2))
    # posts that push the main PCB up against the top-shell corner stops
    for (x, y) in PCB_POSTS:
        adds.append(t_cyl((x, y, floor_in - 0.5), (x, y, -PCB_T), PCB_POST_D / 2))
    return t_union(adds), t_union(cuts)


def build_lip(root):
    sk = outline_sketch(root, False)
    prof = sk.profiles.item(0)

    def ring(thickness, name):
        b = extrude(root, [prof], Z_PART, Z_PART + LIP_H).bodies.item(0)
        b.name = name
        faces = adsk.core.ObjectCollection.create()
        for f in b.faces:
            if f.geometry.surfaceType == adsk.core.SurfaceTypes.PlaneSurfaceType:
                faces.add(f)
        si = root.features.shellFeatures.createInput(faces, False)
        si.insideThickness = VI(thickness)
        root.features.shellFeatures.add(si)
        return by_name(root, name)

    outer = ring(WALL + LIP_CLR + LIP_T, 'LIP')
    inner = ring(WALL + LIP_CLR, 'LIP_IN')
    combine(root, outer, [inner], CUT)
    sk.deleteMe()
    return by_name(root, 'LIP')


def reference_parts():
    """Simplified electronics, for the interference check and to judge the fit by eye."""
    R = []
    R.append(('Main_PCB', t_box(-PCB_W / 2, PCB_W / 2, -PCB_D / 2, PCB_D / 2, -PCB_T, 0)))
    # ESP32 DevKit V1 on low headers
    ez = ESP_BOARD_TOP_Z
    R.append(('ESP32_board', t_box(-33.7, -5.6, -25.1, 31.4, ez - 1.6, ez)))
    R.append(('ESP32_WROOM', t_box(-28.6, -10.7, -24.2, 1.8, ez, ez + 3.2)))
    R.append(('ESP32_USB', t_box(-23.5, -15.9, 26.4, 31.4, ez, ez + 3.0)))
    R.append(('ESP32_headers', t_union([t_box(-33.5, -31.0, -24, 29, 0, ez - 1.6),
                                        t_box(-8.1, -5.6, -24, 29, 0, ez - 1.6)])))
    # nRF24L01+PA+LNA with SMA jack
    R.append(('nRF24_board', t_box(-3.6, 11.2, -2.7, 37.7, NRF_BOARD_TOP_Z - 1.6, NRF_BOARD_TOP_Z)))
    R.append(('nRF24_SMA', t_union([t_cyl((SMA_C[0], 32.5, SMA_C[1]), (SMA_C[0], 37.8, SMA_C[1]), 4.3),
                                     t_cyl((SMA_C[0], 37.8, SMA_C[1]), (SMA_C[0], 46.7, SMA_C[1]), 3.17)])))
    # OLED 0.96"
    R.append(('OLED_board', t_box(21.3, 48.6, 5.1, 32.9, 3.0, 4.6)))
    R.append(('OLED_glass', t_box(22.0, 47.9, 9.6, 28.9, 4.6, 6.0)))
    R.append(('OLED_header', t_box(30.0, 40.0, 5.6, 8.0, 0.0, 6.5)))
    # buttons (12x12 tact switch + 12 mm cap with 13 mm ring at 6-7 mm)
    bx, by = BLUE_C
    btns = [(bx + BLUE_DX, by), (bx - BLUE_DX, by), (bx, by + BLUE_DY), (bx, by - BLUE_DY)] + YELLOW
    for i, (x, y) in enumerate(btns):
        R.append(('Button%d' % i, t_union([t_box(x - 6, x + 6, y - 6, y + 6, 0, 3.8),
                                           t_cyl((x, y, 3.8), (x, y, 6.0), 1.8),
                                           t_cyl((x, y, 6.0), (x, y, 7.0), 6.5),
                                           t_cyl((x, y, 7.0), (x, y, 12.5), 6.0)])))
    R.append(('LED', t_cyl((LED_C[0], LED_C[1], 0), (LED_C[0], LED_C[1], 8.6), 2.5)))
    R.append(('Buzzer', t_cyl((BUZZER_C[0], BUZZER_C[1], -PCB_T), (BUZZER_C[0], BUZZER_C[1], -PCB_T - BUZZER_H),
                              BUZZER_D / 2)))
    # joysticks (board, gimbal, dome 26 / stem 10 / cap 20 mm, connector), sizes from the side photo
    for i, (x, y) in enumerate(JOY_C):
        z = JOY_BOARD_TOP_Z
        R.append(('Joy%d_board' % i, t_box(x - JOY_BOARD[0] / 2, x + JOY_BOARD[0] / 2, y - JOY_BOARD[1] / 2,
                                          y + JOY_BOARD[1] / 2, z - JOY_BOARD[2], z)))
        R.append(('Joy%d_gimbal' % i, t_cyl((x, y, z), (x, y, z + JOY_RIM_H - 0.5), 10.7)))
        R.append(('Joy%d_cap' % i, t_union([t_cyl((x, y, z + JOY_RIM_H), (x, y, z + JOY_RIM_H + 1.0), 13.0),
                                            t_cyl((x, y, z + JOY_RIM_H + 1.0), (x, y, z + JOY_DOME_H), 13.0, 5.0),
                                            t_cyl((x, y, z + JOY_DOME_H), (x, y, z + JOY_STEM_H), 5.0),
                                            t_cyl((x, y, z + JOY_STEM_H), (x, y, z + JOY_CAP_H), 10.0)])))
        x0, x1, y0, y1, z0, z1 = joy_conn_box(x, y)
        R.append(('Joy%d_connector' % i, t_box(x0, x1, y0, y1, z0, z1)))
    # potentiometers
    for s, tag in ((1, 'R'), (-1, 'L')):
        x = s * POT_X
        R.append(('Pot%s' % tag, t_union([t_cyl((x, 19.0, POT_Z), (x, 29.6, POT_Z), 8.0),
                                         t_cyl((x, 29.6, POT_Z), (x, POT_BUSHING_END_Y, POT_Z), 3.9),
                                         t_cyl((x, POT_BUSHING_END_Y, POT_Z), (x, POT_SHAFT_END_Y, POT_Z), 3.0)])))
        y0 = POCKET_FLOOR_Y[1]                              # nut sits on the pocket floor
        R.append(('Pot%s_nut' % tag, t_cyl((x, y0, POT_Z), (x, y0 + POT_NUT_T, POT_Z),
                                           POT_NUT_AF / math.sqrt(3))))   # across-corners radius
    # 18650 battery shield
    bx, by = BAT_C
    zt = BAT_TOP_Z
    za = zt - BAT_PCB[2]
    R.append(('BAT_pcb', t_box(bx - 49.5, bx + 49.5, by - 14.5, by + 14.5, za, zt)))
    R.append(('BAT_holder_cell', t_box(bx - 42.7, bx + 32.3, by - 10.3, by + 10.3, za - BAT_CELL_H, za)))
    R.append(('BAT_usbA', t_box(bx + 40.5, bx + 59.3, by - 7.9, by + 5.5, za - 7.0, za)))
    R.append(('BAT_switch', t_box(bx + 34.1, bx + 40.3, by + 11.0, by + 16.5, za - 3.5, za)))
    ux, uz = usb_micro_xz()
    R.append(('BAT_microUSB', t_box(ux - 3.75, ux + 3.75, by + 9.6, by + 14.5, zt, zt + 2.9)))
    # TP4056 USB-C charger board
    x0, x1, yf, yb, zb, zt = tp_geometry()
    uw, uh, ud, uo = TP_USB
    R.append(('TP4056_board', t_box(x0, x1, yf, yb, zb, zt)))
    R.append(('TP4056_usbc', t_box(TP_X - uw / 2, TP_X + uw / 2, yb + uo - ud, yb + uo, zt, zt + uh)))
    R.append(('TP4056_parts', t_box(TP_X - 5.0, TP_X + 5.0, yf + 2.0, yf + 18.0, zt, zt + 1.8)))
    return R


def engrave_bottom(root, log):
    """Cut ENGRAVE_TEXT into the underside. It is mirrored in the sketch (seen from above), so it reads
    correctly from below with the back edge up, i.e. with the remote turned over top-away."""
    pi = root.constructionPlanes.createInput()
    pi.setByOffset(root.xYConstructionPlane, VI(Z_BOTTOM))
    plane = root.constructionPlanes.add(pi)
    sk = root.sketches.add(plane)
    cx, cy = ENGRAVE_C
    half_w, half_h = 60.0, ENGRAVE_H
    c1 = sk.modelToSketchSpace(P3(cx - half_w, cy - half_h, Z_BOTTOM))
    c2 = sk.modelToSketchSpace(P3(cx + half_w, cy + half_h, Z_BOTTOM))
    texts = sk.sketchTexts
    ti = texts.createInput2(ENGRAVE_TEXT, cm(ENGRAVE_H))
    ti.setAsMultiLine(c1, c2, adsk.core.HorizontalAlignments.CenterHorizontalAlignment,
                      adsk.core.VerticalAlignments.MiddleVerticalAlignment, 0)
    for font in ENGRAVE_FONTS:
        try:
            ti.fontName = font
            break
        except Exception:
            continue
    if ti.fontName == 'Arial':
        ti.textStyle = adsk.fusion.TextStyles.TextStyleBold
    flip = 'isHorizontalFlip' if sk.modelToSketchSpace(P3(1, 0, Z_BOTTOM)).x > sk.modelToSketchSpace(P3(0, 0, Z_BOTTOM)).x \
        else 'isVerticalFlip'
    try:
        setattr(ti, flip, True)
    except Exception as ex:
        log.append('engraving flip not set: %s' % ex)
    st = texts.add(ti)
    ei = root.features.extrudeFeatures.createInput(st, CUT)
    ei.setOneSideExtent(adsk.fusion.DistanceExtentDefinition.create(VI(ENGRAVE_DEPTH)),
                        adsk.fusion.ExtentDirections.PositiveExtentDirection)
    ei.participantBodies = [by_name(root, 'BOTTOM')]
    root.features.extrudeFeatures.add(ei)
    log.append('engraved "%s" (%s, %.0f mm, %.1f mm deep)' % (ENGRAVE_TEXT, ti.fontName, ENGRAVE_H, ENGRAVE_DEPTH))
    sk.deleteMe()
    plane.deleteMe()


def build_knobs(root):
    """One knob per pot shaft, plus its pointer inlay. Returns [(knob, mark), ...] (right, left)."""
    out = []
    r = KNOB_D / 2
    for s, tag in ((1, 'R'), (-1, 'L')):
        x, z = s * POT_X, POT_Z
        y0 = POT_BUSHING_END_Y + KNOB_GAP
        y1 = y0 + KNOB_H
        name = 'Knob_' + tag
        knob = add_temp(root, t_cyl((x, y0, z), (x, y1, z), r), name)

        def rim(yv):
            return [e for e in by_name(root, name).edges if ctype(e) == CT.Circle3DCurveType
                    and near(mm(e.boundingBox.minPoint.y), yv) and near(mm(e.boundingBox.maxPoint.y), yv)]

        fillet(root, [(rim(y1), KNOB_TOP_R), (rim(y0), KNOB_BASE_R)])
        tools = []
        # grip flutes, half a pitch off the pointer (+Z); the two next to it are left out
        for i in range(KNOB_FLUTES):
            a = (i + 0.5) * 2 * math.pi / KNOB_FLUTES
            if abs(math.degrees(a) - 90.0) < 15.0:
                continue
            fx, fz = x + (r + 0.3) * math.cos(a), z + (r + 0.3) * math.sin(a)
            tools.append(t_cyl((fx, y0 - 1, fz), (fx, y1 - KNOB_TOP_R - 1.0, fz), KNOB_FLUTE_R))
        # bore: 6.1 mm with 18 ribs (start 0.8 mm in, after a 0.5 mm lead-in chamfer)
        rb = KNOB_BORE_D / 2
        bore = t_union([t_cyl((x, y0 - 1, z), (x, y0 + KNOB_BORE_DEPTH, z), rb),
                        t_cyl((x, y0 - 0.01, z), (x, y0 + 0.5, z), rb + 0.5, rb)])
        side = 0.6
        rc = KNOB_SPLINE_TIP_D / 2 + side * math.sqrt(0.5)
        for i in range(KNOB_SPLINES):
            a = i * 2 * math.pi / KNOB_SPLINES
            obb = adsk.core.OrientedBoundingBox3D.create(
                P3(x + rc * math.cos(a), (y0 + 0.8 + y0 + KNOB_BORE_DEPTH + 1) / 2, z + rc * math.sin(a)),
                adsk.core.Vector3D.create(0, 1, 0),
                adsk.core.Vector3D.create(math.cos(a + math.pi / 4), 0, math.sin(a + math.pi / 4)),
                cm(KNOB_BORE_DEPTH + 0.2), cm(side), cm(side))
            tbm().booleanOperation(bore, tbm().createBox(obb), adsk.fusion.BooleanTypes.DifferenceBooleanType)
        tools.append(bore)
        combine(root, by_name(root, name), [add_temp(root, t, 'KCUT%d' % k) for k, t in enumerate(tools)], CUT)
        # pointer line across the top and down the side at +Z: cut a groove, and keep the groove as an inlay
        mw, md, ml = KNOB_MARK
        groove = t_union([t_box(x - mw / 2, x + mw / 2, y1 - md, y1 + 1, z + 1.2, z + r + 1),
                          t_box(x - mw / 2, x + mw / 2, y1 - ml, y1 + 1, z + r - md, z + r + 1)])
        mark = tbm().copy(by_name(root, name))
        tbm().booleanOperation(mark, tbm().copy(groove), adsk.fusion.BooleanTypes.IntersectionBooleanType)
        mark_b = add_temp(root, mark, name + '_mark')
        combine(root, by_name(root, name), [add_temp(root, groove, 'KGROOVE')], CUT)
        out.append((by_name(root, name), mark_b))
    return out


def print_copy(root, body, name):
    """Copy of a knob body turned upright for printing: shaft axis -> +Z, knob face on Z = 0."""
    x = POT_X if body.name.endswith('R') or body.name.endswith('R_mark') else -POT_X
    m = adsk.core.Matrix3D.create()
    m.translation = adsk.core.Vector3D.create(cm(-x), cm(-(POT_BUSHING_END_Y + KNOB_GAP)), cm(-POT_Z))
    rot = adsk.core.Matrix3D.create()
    rot.setToRotation(math.pi / 2, adsk.core.Vector3D.create(1, 0, 0), P3(0, 0, 0))   # top of the knob up
    m.transformBy(rot)
    t = tbm().copy(body)
    tbm().transform(t, m)
    return add_temp(root, t, name)


def write_parts_3mf(parts, out_path, name):
    """Pack binary STLs (same coordinates, mm) into one 3MF object made of several parts, so multi-colour
    slicers (Bambu Studio, OrcaSlicer, PrusaSlicer) load it as one object and each part gets its own filament.
    parts: [(stl_path, part_name, '#RRGGBB'), ...]"""
    import struct
    import zipfile

    def read_stl(path):
        b = open(path, 'rb').read()
        n = struct.unpack('<I', b[80:84])[0]
        if len(b) != 84 + 50 * n:
            raise RuntimeError('not a binary STL: ' + path)
        verts, index, tris = [], {}, []
        for i in range(n):
            v = struct.unpack('<12f', b[84 + 50 * i: 84 + 50 * i + 48])
            t = []
            for k in (3, 6, 9):
                key = (round(v[k], 5), round(v[k + 1], 5), round(v[k + 2], 5))
                if key not in index:
                    index[key] = len(verts)
                    verts.append(key)
                t.append(index[key])
            if len(set(t)) == 3:
                tris.append(t)
        return verts, tris

    mats = ''.join('<base name="%s" displaycolor="%sFF"/>' % (pn, col) for _, pn, col in parts)
    objs, comps = [], []
    for i, (path, pn, _) in enumerate(parts):
        verts, tris = read_stl(path)
        vx = ''.join('<vertex x="%.5f" y="%.5f" z="%.5f"/>' % v for v in verts)
        tx = ''.join('<triangle v1="%d" v2="%d" v3="%d"/>' % tuple(t) for t in tris)
        objs.append('<object id="%d" name="%s" type="model" pid="1" pindex="%d"><mesh><vertices>%s</vertices>'
                    '<triangles>%s</triangles></mesh></object>' % (i + 2, pn, i, vx, tx))
        comps.append('<component objectid="%d"/>' % (i + 2))
    top_id = len(parts) + 2
    model = ('<?xml version="1.0" encoding="UTF-8"?>'
             '<model unit="millimeter" xml:lang="en-US" xmlns="http://schemas.microsoft.com/3dmanufacturing/core/2015/02">'
             '<resources><basematerials id="1">%s</basematerials>%s'
             '<object id="%d" name="%s" type="model"><components>%s</components></object></resources>'
             '<build><item objectid="%d"/></build></model>') % (mats, ''.join(objs), top_id, name, ''.join(comps), top_id)
    ctypes = ('<?xml version="1.0" encoding="UTF-8"?>'
              '<Types xmlns="http://schemas.openxmlformats.org/package/2006/content-types">'
              '<Default Extension="rels" ContentType="application/vnd.openxmlformats-package.relationships+xml"/>'
              '<Default Extension="model" ContentType="application/vnd.ms-package.3dmanufacturing-3dmodel+xml"/></Types>')
    rels = ('<?xml version="1.0" encoding="UTF-8"?>'
            '<Relationships xmlns="http://schemas.openxmlformats.org/package/2006/relationships">'
            '<Relationship Target="/3D/3dmodel.model" Id="rel0" '
            'Type="http://schemas.microsoft.com/3dmanufacturing/2013/01/3dmodel"/></Relationships>')
    with zipfile.ZipFile(out_path, 'w', zipfile.ZIP_DEFLATED) as z:
        z.writestr('[Content_Types].xml', ctypes)
        z.writestr('_rels/.rels', rels)
        z.writestr('3D/3dmodel.model', model)


def find_appearance(app, words):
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


# =====================================================================================
# main
# =====================================================================================
def build(stop_after=None, export=True, check=True):
    t0 = time.time()
    log = []
    app = adsk.core.Application.get()
    design = adsk.fusion.Design.cast(app.activeProduct)
    root = design.rootComponent
    prepare(design, root)

    env = build_envelope(root, log)
    if stop_after == 'envelope':
        return '\n'.join(log)

    case = env.copyToComponent(root)
    case.name = 'CASE'
    coll = adsk.core.ObjectCollection.create()
    coll.add(case)
    si = root.features.shellFeatures.createInput(coll, False)
    si.insideThickness = VI(WALL)
    root.features.shellFeatures.add(si)
    if stop_after == 'shell':
        return '\n'.join(log)

    add_temp(root, additive_solids(), 'ADD')
    for b in pieces(root, 'ADD'):
        combine(root, b, [by_name(root, 'ENV')], INTERSECT, keep=True)
    combine(root, by_name(root, 'CASE'), pieces(root, 'ADD'), JOIN)
    add_temp(root, cutting_solids(), 'CUT')
    jcuts = [add_temp(root, b, 'JCUT%d' % i) for i, b in enumerate(joystick_cuts())]
    combine(root, by_name(root, 'CASE'), pieces(root, 'CUT') + jcuts, CUT)
    if len(pieces(root, 'CASE')) != 1:
        raise RuntimeError('case body fell apart: %s' % [b.name for b in pieces(root, 'CASE')])
    if stop_after == 'features':
        return '\n'.join(log)

    pi = root.constructionPlanes.createInput()
    pi.setByOffset(root.xYConstructionPlane, VI(Z_PART))
    plane = root.constructionPlanes.add(pi)
    spi = root.features.splitBodyFeatures.createInput(by_name(root, 'CASE'), plane, True)
    root.features.splitBodyFeatures.add(spi)   # returns None in direct-modeling designs
    halves = [root.bRepBodies.item(i) for i in range(root.bRepBodies.count)
              if root.bRepBodies.item(i).name.startswith('CASE')]
    log.append('split produced %d bodies' % len(halves))
    tops = [b for b in halves if mm(b.boundingBox.maxPoint.z) > Z_PART + 0.5]
    bots = [b for b in halves if b not in tops]
    top, bottom = tops[0], bots[0]
    if len(tops) > 1:
        combine(root, top, tops[1:], JOIN)
    if len(bots) > 1:
        combine(root, bottom, bots[1:], JOIN)
    top.name, bottom.name = 'TOP', 'BOTTOM'
    plane.deleteMe()

    badd, bcut = bottom_additions()
    add_temp(root, badd, 'BADD')
    for b in pieces(root, 'BADD'):     # trim anything that would poke through the rounded bottom edge
        combine(root, b, [by_name(root, 'ENV')], INTERSECT, keep=True)
    combine(root, by_name(root, 'BOTTOM'), pieces(root, 'BADD'), JOIN)
    add_temp(root, bcut, 'BCUT')
    combine(root, by_name(root, 'BOTTOM'), pieces(root, 'BCUT'), CUT)
    build_lip(root)
    for b in pieces(root, 'LIP'):
        combine(root, b, [by_name(root, 'TOP')], CUT, keep=True)
    # no lip where the knob pockets and the USB-C socket go through the wall
    add_temp(root, t_union([pocket_tools(),
                            t_box(TP_X - TP_PLUG_POCKET[0] / 2 - 1, TP_X + TP_PLUG_POCKET[0] / 2 + 1, 30, 60,
                                  Z_PART - 6, Z_PART + 6)]), 'PKT')
    for b in pieces(root, 'LIP'):
        combine(root, b, pieces(root, 'PKT'), CUT, keep=True)
    for b in pieces(root, 'PKT'):
        b.deleteMe()
    lips = [b for b in pieces(root, 'LIP') if b.physicalProperties.volume > 0.01]   # drop slivers
    for b in pieces(root, 'LIP'):
        if b not in lips:
            b.deleteMe()
    combine(root, by_name(root, 'BOTTOM'), lips, JOIN)
    for b in pieces(root, 'BOTTOM') + pieces(root, 'TOP'):
        if b.name not in ('TOP', 'BOTTOM'):
            log.append('WARNING stray body %s (%.2f cm3)' % (b.name, b.physicalProperties.volume))
    engrave_bottom(root, log)
    by_name(root, 'ENV').deleteMe()
    if stop_after == 'split':
        return '\n'.join(log)

    # Fusion "Part" documents hold a single component, so everything stays as named bodies in root.
    top_b, bot_b = by_name(root, 'TOP'), by_name(root, 'BOTTOM')
    top_b.name, bot_b.name = 'Case_Top', 'Case_Bottom'
    knobs = build_knobs(root)
    ref_bodies = [add_temp(root, temp, 'REF_' + name) for name, temp in reference_parts()]
    for b, label in ((top_b, 'TOP'), (bot_b, 'BOTTOM')):
        bb = b.boundingBox
        log.append('%s: %.1f x %.1f x %.1f mm, volume %.1f cm3' % (
            label, mm(bb.maxPoint.x - bb.minPoint.x), mm(bb.maxPoint.y - bb.minPoint.y),
            mm(bb.maxPoint.z - bb.minPoint.z), b.physicalProperties.volume))

    try:
        white = find_appearance(app, ['plastic', 'glossy', 'white']) or find_appearance(app, ['plastic', 'white'])
        black = find_appearance(app, ['plastic', 'matte', 'black']) or find_appearance(app, ['plastic', 'black'])
        green = find_appearance(app, ['paint', 'green']) or find_appearance(app, ['green'])
        if white:
            top_b.appearance = white
        if black:
            bot_b.appearance = black
        red = find_appearance(app, ['paint', 'red']) or find_appearance(app, ['plastic', 'red']) or find_appearance(app, ['red'])
        grey = find_appearance(app, ['plastic', 'matte', 'grey']) or find_appearance(app, ['plastic', 'gray']) or black
        for k, mk in knobs:
            if grey:
                k.appearance = grey
            if red:
                mk.appearance = red
        for rb in ref_bodies:
            rb.opacity = 0.85
            if green and rb.name == 'REF_Main_PCB':
                rb.appearance = green
    except Exception as ex:
        log.append('appearance skipped: %s' % ex)

    if check:
        ents = adsk.core.ObjectCollection.create()
        ents.add(top_b)
        ents.add(bot_b)
        for k, _ in knobs:
            ents.add(k)
        for rb in ref_bodies:
            ents.add(rb)
        ii = design.createInterferenceInput(ents)
        ii.areCoincidentFacesIncluded = False
        res = design.analyzeInterference(ii)
        hits = []
        for i in range(res.count):
            r = res.item(i)
            vol = r.interferenceBody.volume * 1000.0 if r.interferenceBody else 0.0
            hits.append((vol, r.entityOne.name, r.entityTwo.name))
        hits.sort(reverse=True)
        log.append('interference pairs: %d' % len(hits))
        for vol, a, b in hits:
            log.append('   %-16s x %-16s %8.1f mm3' % (a, b, vol))

    if export:
        em = design.exportManager
        for name, b in (('rc_case_top', top_b), ('rc_case_bottom', bot_b)):
            opt = em.createSTLExportOptions(b, os.path.join(OUT_DIR, name + '.stl'))
            opt.meshRefinement = adsk.fusion.MeshRefinementSettings.MeshRefinementHigh
            opt.sendToPrintUtility = False
            em.execute(opt)
        # knob + pointer inlay, upright and in the same coordinates (print 2 of each; the knobs are identical)
        for name, b in (('rc_knob', knobs[0][0]), ('rc_knob_pointer', knobs[0][1])):
            pc = print_copy(root, b, 'PRINT_' + name)
            opt = em.createSTLExportOptions(pc, os.path.join(OUT_DIR, name + '.stl'))
            opt.meshRefinement = adsk.fusion.MeshRefinementSettings.MeshRefinementHigh
            opt.sendToPrintUtility = False
            em.execute(opt)
            pc.deleteMe()
        write_parts_3mf([(os.path.join(OUT_DIR, 'rc_knob.stl'), 'knob', '#3A3A3A'),
                         (os.path.join(OUT_DIR, 'rc_knob_pointer.stl'), 'pointer', '#D0202A')],
                        os.path.join(OUT_DIR, 'rc_knob_2color.3mf'), 'rc_knob')
        em.execute(em.createSTEPExportOptions(os.path.join(OUT_DIR, 'rc_case_assembly.step')))
        em.execute(em.createFusionArchiveExportOptions(os.path.join(OUT_DIR, 'rc_case.f3d')))
        log.append('exported STL/STEP/F3D to ' + OUT_DIR)

    log.append('done in %.1f s' % (time.time() - t0))
    return '\n'.join(log)


def run(_context):
    msg = build()
    adsk.core.Application.get().userInterface.messageBox(msg, 'RC case generator')
