"""
RC car chassis - parametric generator for Autodesk Fusion (Mariunder 3 car).

Run it in Fusion (Utilities > Scripts and Add-Ins) or through the Fusion MCP:
    build(step)   step = "geometry" | "check" | "sweep_front" | "sweep_rear" | "export" | "all"
It creates (or reuses) its own design document named "RC car chassis" and rebuilds
everything in it. The user's other documents are never modified.
kinematics_report() and strength_report() are pure Python (no Fusion needed).

Coordinate system (mm, the car standing on its wheels at ride height)
    X  forward, X = 0 is the rear axle centre line
    Y  to the left, Y = 0 is the car centre line
    Z  up, Z = 0 is 47 mm under the axles: the ground with the original 94 mm tyres. The
       tyres are now 10 % bigger (103.4 mm), which stands the whole car 4.7 mm higher, so the
       ground is at Z = GROUND_Z (-4.7). A height above the ground is Z - GROUND_Z.
Every dimension below is a parameter: change it and run again.

Layout
    * Wheelbase 255 mm: both axles sit under the wheel arches of car_upper_body.stl (165 %),
      the body as low as the rear arches allow, with bump stops on the rear shocks.
    * Rear: rigid axle in a 3-part housing - upper half, lower half (split on the axle plane,
      8 bolts) and a pinion carrier with both pinion bearings (4 screws, shims set the mesh).
      4-link: the two blue rods are the lower links (rod ends at both ends, parallel, clevises
      on the housing and the rear tower), a printed A-frame with an M4 rod end at the apex is
      the upper link and locates the axle sideways. Laid-down shocks from clevises on the
      housing (M3 bolt and nut) to the tower (M4 bolt and nut).
    * Front (TT-02 style): printed lower A-arm on a long M3 hinge pin through three blocks of
      the front bulkhead; a C-hub on the arm's tongue (M3 pin, double shear); the knuckle turns
      on MR74 bearings in the C-hub, on a shoulder screw below and a dowel pin above;
      the upper link is two M4 rod ends;
      near-vertical shocks, bolted (M3 and nyloc) to a bridge between the arm's legs and to
      the hoop of the bulkhead, with a bump stop on each shaft. Each front wheel (rim_front.stl) turns on two 5x14x5 bearings on an M5
      socket-head bolt from the outside, clamped through a boss on the knuckle into a nyloc in
      the knuckle.
    * Steering: MG996R upside down across the car ahead of the axle, hanging in a cage on the
      bulkhead. A printed yoke on its aluminium disc horn holds both tie rods (M4 rod ends) on
      one M3 screw in double shear, on 2 mm bosses so the plates stand clear of the rods.
      ~75 % Ackermann (the right tie-rod end has to stay clear of the rim hub), bump steer
      under 1 deg except the last few mm of droop. Yoke lock +-30 deg (35 on the 94 mm tyres),
      turning circle ~1.15 m.
    * Battery (Parkside X12V) across the car between the rear tower and the motor, above the
      driveshaft. Its stem slides into a dock on the cradle's right wall, where two spring-loaded
      contacts press on its + and - plates; a hinged clamp holds it there.
    * Motor lengthwise ahead of the battery; telescopic driveshaft to the pinion.
    * Electronics on the rear spine above the rear axle; HC-SR04 behind the windscreen on a
      mast on the battery cradle.
    * Ground clearance 34.7 mm under the floor (unsprung: rear housing 35.2, front C-hub 30.7,
      lower arms 31.7); 103.4 x 40.7 mm TPU tyres (10 % bigger than the first 94 x 37 mm).
    * Body: on magnets, two posts on the front shock hoop + two on the tail (no screws, no
      holes in the hood) + two on the battery clamp, under a bar glued between the doors. Hood
      up, body off, battery out.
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
DOC_NAME = "RC car chassis"

# =====================================================================================
# PARAMETERS (mm)
# =====================================================================================
# ---- general layout ----------------------------------------------------------------
WB = 255.0                      # wheelbase: both axles under the body's wheel arches
TYRE_OD = 103.4                 # printed TPU tyre (part_tyre) outer diameter (94 before: +10 %)
TYRE_W = 40.7                   # over the rim lips (37 before)
AXLE_Z = 47.0                   # wheel centre in the model frame (the layout was made on 94 mm tyres)
GROUND_Z = AXLE_Z - TYRE_OD / 2  # the ground: the bigger tyres stand the car this much lower than Z = 0
FLOOR_Z = 30.0                  # floor underside (ground clearance = FLOOR_Z - GROUND_Z)
FLOOR_T = 3.0
FZ = FLOOR_Z + FLOOR_T          # floor top
CLR = 0.3                       # general print clearance

# ---- hardware ----------------------------------------------------------------------
M3_CLR, M3_TAP, M3_INS = 3.4, 2.7, 4.0      # clearance / self-tap / heat-set insert holes
M3_FIT = 3.2                                # snug hole for the suspension's bolts and pins: no rattle
M3_NUT_AF, M3_NUT_T = 5.7, 2.6
M3_HEAD_D, M3_HEAD_T = 5.7, 3.0
M3_CSK_D = 6.2                              # countersunk head
M4_CLR, M4_INS = 4.4, 5.6
M4_HEAD_AF, M4_HEAD_T = 7.2, 3.0            # M4 hex-head bolt
M4_NUT_AF, M4_NUT_T = 7.2, 3.2
M4_FIT = 4.2                                # snug hole for the rear shock tops' bolts
M4_NUT_REAL_AF, M4_NUT_REAL_T = 7.0, 3.2    # the nut itself (drawn)
M4_SHCS_D, M4_SHCS_T = 7.0, 4.0             # M4 socket head (drawn)
M5_CLR = 5.3
M5_NYLOC_AF, M5_NYLOC_T = 8.0, 5.0
# rod ends (M4 thread, ball bored 3 mm): every bolt through a ball is an M3 class 12.9
# socket-head screw, nut or insert on the far side
RE_BOLT_CLR, RE_BOLT_CORE = M3_FIT, 2.39
RE_BALL_TO_END = 18.6           # M4 rod end: ball centre to end of the threaded body
                                # (modelled ball 7.2 x 7.5 is a clearance envelope; the real
                                # ball is ~5.2 mm, shim the clevis gaps with M3 washers)
RE_EYE_R, RE_HOUSING_T = 5.5, 5.5   # rod-end housing radius, housing thickness
RE_BALL_R, RE_BALL_W = 3.6, 7.5     # ball radius, ball width (sits between the clevis ears)
RE_BODY_R = 3.5
CLEVIS_GAP = RE_BALL_W + 0.5        # 8.0 - double-shear clevis for every rod end
M3_NUT_REAL_AF, M3_NUT_REAL_T, M3_NYLOC_T = 5.5, 2.4, 4.0   # the nuts themselves (drawn)
KP_SHOULDER_D = 4.0             # lower kingpin: ISO 7379 shoulder screw d4 (M3 thread)
KP_SCREW = (5.0, 7.0, 3.0, 5.0) # its shoulder length, head diameter and height, thread length
KP_PIN = (4.0, 10.0)            # upper kingpin: ISO 2338 dowel 4 h8 x 10 (slips through the bearing), pressed
                                # into the knuckle: no head to hit the upper link's rod end
KP_PIN_HOLE = 4.0               # its hole in the knuckle: prints ~0.1 small, a press fit
KP_PIN_TOP = 0.6                # its top below the upper plate's top face
KP_BRG = (4.0, 7.0, 2.5)        # MR74ZZ in the C-hub plates
KP_SPOT_R = 5.5                 # spot face round each bearing, square to the kingpin (knuckle boss r 5)

# ---- rear axle (purchased) -----------------------------------------------------------
AXLE_L, AXLE_D, HEX_AF, HEX_L = 131.0, 3.0, 5.0, 10.0
CROWN_Y, CROWN_D, CROWN_T = 7.0, 14.0, 4.0  # crown gear centre on the axle (teeth face the car centre)
CROWN_HUB = (9.0, 19.0, 6.0)                # hub collar y0, y1, diameter
TRACK_ADD = 6.0                             # front wheel bearings this much further out on the M5 than at first
REAR_RIM_SHIFT = 10.0                       # rim_rear.stl: hex socket this much deeper than in rim.stl
REAR_RIM_HUB_EXT = 5.0 + REAR_RIM_SHIFT + HEX_L - 18.0   # 7: hub extended inward (socket flush with its face)
REAR_WHEEL_Y = AXLE_L / 2 + 6.0 + REAR_RIM_SHIFT          # 81.5: rim centre plane (track 164, as the front).
                                            # Any further out bends the 3 mm axle too much (SF under 1.5)
CASE_END_Y = 54.5                           # housing end (rim hub face at 55.5, where the hex starts)
AXLE_BRG_D, AXLE_BRG_T = 6.0, 2.0           # 3 x 6 x 2
AXLE_BRG_LIP, AXLE_LIP_D = 1.0, 4.8         # lip at each tube end outboard of the outer bearing, so it can't
                                            # walk out; its hole clears the turning inner ring (about 4 mm)
AXLE_BRG_Y = (-CASE_END_Y + AXLE_BRG_LIP, -6.0, 20.0, CASE_END_Y - AXLE_BRG_LIP - AXLE_BRG_T)   # start of
                                            # each 2 mm bearing seat (outer ones just inside the tube ends)
PINION_Y = 1.5                              # pinion axis (meshes on the crown's inner face)
PINION_TIP_X, PINION_HEAD_L, PINION_L = 2.0, 5.0, 18.5
PIN_BRG_D, PIN_BRG_T = 7.0, 2.0             # 4 x 7 x 2
PIN_BRG_X = (7.5, 11.5)
PIN_LEDGE_D = 5.8                           # hole in the ledge between the pinion bearings: the ledge bears on
                                            # the outer rings only, clear of the turning inner rings (~5 mm)

# ---- rear axle housing (3 parts) ------------------------------------------------------
CASE_SPLIT_Z = AXLE_Z                       # upper / lower half split on the axle plane
TUBE_R = 7.5                                # axle tube outer radius
CH_X0, CH_X1, CH_Y0, CH_Y1, CH_Z0, CH_Z1 = -13.0, 13.0, -10.0, 26.0, 34.0, 60.0   # gear chamber
CARRIER_X0, CARRIER_X1 = 7.5, 18.0          # pinion carrier: spigot rear end, flange front face (5 mm
                                            # flange; 2.5 before)
CARRIER_R, CARRIER_HALF = 6.75, (20.5, 12.5)   # spigot radius (3.2 mm wall round the bearings; 6
                                            # before), flange half size across (y) and up (z): 24 x 24 before
CARRIER_POCKET = (15.5, 7.5)                # pocket in the flange's front for the driveshaft cup: floor x,
                                            # radius. The cup stays where it was, on 4 mm of the pinion shaft
CARRIER_PAD = (6.5, 21.5, 13.0)             # pad on the chamber's front wall under the flange: depth, half
                                            # size across and up (the wall's rounded edges cut into the inserts).
                                            # Right of the chamber a block behind it ties it to the tube
CARRIER_SCREWS = [(PINION_Y + dy, AXLE_Z + dz) for dy in (-16.0, 16.0) for dz in (-8.0, 8.0)]   # (y, z): 32 mm
                                            # apart across (16 before, when the lower right insert came 0.24 mm
                                            # from the front chamber screw's hole: 2.8 mm now); 3 mm of pad round
                                            # each insert (2 before)
CARRIER_SCREW_L = 12.0                      # M3 x 12 through the flange: the insert's whole length (x 10: 4 mm)
CASE_BOLTS = [(-9.5, -7.5), (5.0, -8.5), (-9.5, 23.0), (5.0, 24.5)]   # chamber bolts (x, y), from below. The
                                            # two at x 5 moved 1 / 1.5 mm out: their inserts touched the axle
                                            # bearings' seats
TUBE_BOLTS = [(x, s * 49.5) for x in (-10.0, 10.0) for s in (-1, 1)]  # tube end bolts (x, y), clear of the
                                                                      # lower-link bolt heads
HOUSING_POCKET_R = M3_HEAD_D / 2 + 0.3      # head pockets of the 8 housing screws (from below)
CASE_BOSS_R = HOUSING_POCKET_R + 2.0        # bosses round the chamber screws, the same in both halves: 2 mm
                                            # walls round the head pockets below, 3.15 mm round the inserts
                                            # above (2 mm before, a step in from the lower half's boss). The
                                            # pockets broke out of the chamber's end faces and bottom edges, and
                                            # the inserts had 0.5 mm walls to the end faces
TUBE_HEAD_Z = CASE_SPLIT_Z - 4.0            # tube-end screws' head faces: 4 mm of plastic under the heads
TUBE_BLOCK = (HOUSING_POCKET_R + 12.0, 44.5, CASE_SPLIT_Z - 7.0, CASE_SPLIT_Z + 7.5)   # one block at each tube
                                            # end round both screws (half width, inner y, bottom z, top z), tied
                                            # through the tube: 2 mm walls round the head pockets, 1.7 mm round the
                                            # nut pockets, 3.5 mm under the nuts. Before, 7 x 6 mm pads with
                                            # 0.35 mm walls round the heads and 1 mm round inserts. 0.75 mm clear
                                            # of the lower-link and shock bolt heads
TUBE_BOLT_L = 14.0                          # tube-end screws: M3 x 14 up through both halves into a nyloc in a hex
                                            # pocket in the block's top (flush), 2.5 mm out of it. They went into
                                            # inserts; a nut bears on 3.5 mm of plastic instead of knurls

# ---- rear suspension (points: x, |y|, z) --------------------------------------------
RLL_AXLE = (11.5, 36.0, 36.5)               # lower link (blue rod) rod end on the housing, bolt along Y
RLL_CHAS = (81.0, 36.0, 44.0)               # lower link rod end on the rear tower (69.9 mm, parallel links:
                                            # the links stay clear of the pillars when the axle shifts in roll)
RLL_GAP = (CLEVIS_GAP, CLEVIS_GAP)          # clevis gaps: housing end, tower end
RAF_APEX = (3.0, PINION_Y, 67.0)            # A-frame rod end (ball) on the housing, bolt along Y
RAF_HX, RAF_HZ, RAF_HY = 64.0, 72.0, 22.0   # A-frame hinge (axis along Y), half length
RSH_BOT = (-4.5, 38.0, 58.0)                # rear shock bottom eye on the upper housing half (M3 bolt along Y)
RSH_TOP = (62.5, 38.0, 103.0)               # rear shock top eye on the rear tower (M4 bolt along Y, 6.5 spacer)
REAR_SHOCK = (87.0, 70.0, 16.0)             # extended, compressed eye to eye, body diameter
RSH_GAP = CLEVIS_GAP                        # bottom clevis gap: eye + M3 washers to shim it to the middle
RSH_EAR_Y0 = 26.0                           # inner ear's inner face (on the left it is the gear chamber's wall)
RSH_OUT_EAR_T = 5.0                         # outer ear (it runs into the tube-end screw's boss)
RSH_NUT_IN = 1.5                            # nut slot in the inner ear: this far from the gap
RT_X0, RT_X1 = 50.0, 82.0                   # rear tower pillars
RT_Y0, RT_Y1 = 22.5, 28.5
RT_TOP_Z0, RT_TOP = 102.0, 110.0            # top bar (the spine sits on it)
RT_WIN_X = (RT_X0 + 5.0, RT_X1 - 6.0)       # windows through each pillar's wall: x range,
RT_WIN_Z = ((50.0, 64.0), (80.0, 96.0))     # z ranges (lower, upper)
RT_DIAG_W = 5.0                             # a 45 deg diagonal across each window (as deep as the pillar's wall)
TIE_GAP = 0.2                               # rear tower pads to the cradle's rear wall (the bolts pull it shut)
TIE_PAD_Z0 = 58.0                           # pads start above the wall's notch for the lower-link clevises
TIE_BOLTS = [(s * y, 74.0) for s in (-1, 1) for y in (6.0, 16.5)]   # (y, z): M3 x 12 csk along X, from inside
                                            # the cradle through its rear wall into nuts in the tower's front wall
TIE_SLOT_W = 7.0                # slots in the rear battery saddles to reach them
TIE_BOLT_L = 12.0
TIE_NUT_X = 79.4                            # tie-bolt nuts' front faces: 4.4 mm of wall in front of each nut
                                            # (to the wall's face at 83.8) takes the pull
TIE_WALL_X0 = 74.0                          # back face of the tower's front wall (between the pillars)
RT_FOOT_T = 5.0                             # tower feet (flanges inside the pillars) on the rear floor
TOWER_BOLT_L = 14.0                         # floor screws: M3 x 14 csk up through the floor brace, the floor
                                            # and a foot into an M3 nyloc in a hex pocket in the foot's top:
                                            # it stands 1.4 mm out of the pocket, the tip 0.6 mm out of it
RL_EAR_T = 5.5                              # rear suspension mount ears (housing and tower clevises, shock ear)
RH_IN_EAR_T = 7.0                           # housing lower-link inner ear: the M3 nut sits in a slot in it
RAF_BOSS = 1.5                              # bosses round the A-frame hinge pin on the pillars' outer faces
RSH_BUMP_STOP = 5.0                         # spacer on each rear shock's shaft (10 M3 washers): the bump stop.
                                            # Without it the rear tyres reached the body (then 2 mm higher)
                                            # from about +7.5 mm heave at 12 deg roll, inside the shocks' stroke
REAR_HEAVE = (-13.0, 11.3)                  # axle-centre heave straight: droop used for the checks / on the
                                            # bump stop (rear_travel)
REAR_ROLL = 12.0                            # axle articulation (deg), checked on the bump stop (heave ~ +4.5)

# ---- battery (Parkside X12V PAPK 12 A1: 80 mm long, 185 g as Lidl lists the 2 Ah packs)
# The stem is a rounded triangle round its 3 cells (traced on graph paper: 40 x 38 mm), label and T
# flat down. Its 2 contact plates lie in slots on the upper flats, open at the stem's end: + towards
# the front (+X), - towards the rear. (The T contact on the bottom flat is for the charger.) The
# collar (latch housing, buttons and grey ring) and the red cap are ovals, taller than wide, that
# reach below the stem's flat and above its ridge. The cap (48 x 52) and the length are measured;
# the collar and how far each reaches below the flat are from photos, approximate.
BAT_X = 115.0                   # stem centre line (x): the cap clears the cradle's front and rear walls
BAT_BOT = 74.0                  # stem's bottom flat: the collar's underside (68) clears the driveshaft
BAT_TRI = (18.4, 10.9)          # stem: arcs of radius R (2nd) round an equilateral triangle of side a (1st)
BAT_END_Y = -52.0               # stem end, home against the dock's end wall
BAT_L = (45.0, 70.0, 80.0)      # from the stem end: collar start, cap start, cap end
BAT_COLLAR = (46.0, 50.0, -6.0)         # oval: width, height, bottom (z from the stem's flat)
BAT_CAP = (48.0, 52.0, -8.0)            # its centre about level with the stem's middle (end view)
BAT_OVAL_N = 48                         # sides of the polygons the ovals are drawn with (outside them)
BAT_PLATE = (7.0, 2.0, 2.0, 18.0)       # contact plates: width, depth below the flat, from / to (y from the end)
BAT_SLOT_W = 9.0                        # the slots they lie in
BAT_SLIDE = 13.0                # the battery goes in this far left of home, then slides right into the dock
BAT_LATCH = 10.0                # the latch tabs on the stem's sides lie within this of the collar: the saddles
                                # stay under the stem there
CRADLE_X0, CRADLE_X1 = 84.0, 148.5
CRADLE_HALF_W, CRADLE_TOP = 48.5, 80.0
CR_FRONT_T = 6.5                # cradle front wall (4 before, as thick as the mast's insert holes): 1 mm
                                # from the battery's cap, the inserts down its middle
TUNNEL_Y = (-6.5, 9.5)          # driveshaft tunnel under the battery
TUNNEL_Z1 = 67.1                # its roof (the rear tower's front wall's underside): over the driveshaft at full bump
# battery dock (part of floor_rear): a sleeve round the stem's end on the cradle's right wall. A cheek
# on each upper flat holds a spring-loaded contact square to its plate: an M3 acorn nut (its dome on
# the plate) screwed fully onto an M3 x 20 that slides in the cheek, pushed in by a spring behind the
# nut. Outside the cheek, an M3 nut on the screw clamps the wire's ring terminal under the head and
# stops the contact when the battery is out.
DOCK_DEPTH, DOCK_END_T = 12.0, 3.5      # sleeve: from the stem end to its mouth; end wall
DOCK_CLR, DOCK_WALL = 0.5, 3.5          # round the stem
DOCK_LEAD = 2.0                         # lead-in at the mouth (4 steps)
DOCK_PIN_Y = 7.0                        # contacts this far from the stem end: 5 mm onto the plates
DOCK_CHEEK = (10.0, 12.0)               # cheek round each contact: along Y, along the flat
ACORN = (5.5, 7.0, 4.0)                 # M3 acorn nut (DIN 1587): across flats, height, thread depth
DOCK_SCREW_L, DOCK_TERM_T = 20.0, 0.8   # contact screw; ring terminal under its head
DOCK_STROKE = 1.0                       # the dome stands this far past the plate with the battery out
DOCK_HEAD_T = 0.05 + ACORN[1] - ACORN[2] + DOCK_SCREW_L         # screw head's underside (from the plate,
DOCK_FACE_T = DOCK_HEAD_T - DOCK_TERM_T - M3_NUT_REAL_T - DOCK_STROKE   # along the contact), cheek face:
DOCK_PIN = (3.5, DOCK_FACE_T - 3.0, DOCK_FACE_T)   # pocket radius (nut and spring), spring seat, cheek face.
                                        # The rear screw head stays clear of the rear tower's shock ear
# battery clamp: a frame over the battery, hinged along the cradle's left wall (the battery's thick
# cap end) on an M3 x 70 pin, swung up and over to the left to lift the battery out. Two screws
# hold it shut: into a lug on the rear tower's top bar, and into a boss on the dock's end wall.
# The sonar mast's posts and head cage the front brace's foot, so nothing that swings on this hinge
# can be screwed to the brace there: the hinge's front knuckle sits on the cradle's front wall,
# where the brace's foot is bolted down.
BC_HINGE = (52.5, 77.0)         # hinge axis (y, z), along X
BC_KNUCKLE_R = 5.0
BC_FLOOR_KNUCKLES = ((84.0, 91.5), (140.5, 148.5))   # floor_rear's knuckles (x); the clamp's tube between
BC_TOP = 127.0                  # top of the clamp: the beam over the collar is 7.5 mm thick
BC_PAD_GAP = 1.5                # pressing faces this far over the battery: 2 mm foam tape on them
BC_BEAM_HW = 6.0                # centre beam over the stem's top, from the tower's lug
BC_BARS = ((92.0, 98.0), (136.0, 142.0))   # cross bars (x ranges): the battery's front and rear sides
BC_RAIL_L = (18.0, 35.5)        # cap rail: over the cap's top, on to the pusher (y)
BC_RAIL_R = (-39.0, -33.0)      # right rail over the stem's ridge, just left of the dock's mouth (y)
BC_PUSH = (BAT_X - 10.0, BAT_X + 10.0, 80.0, 6.0)   # pusher on the cap's end: x range, bottom z, thickness.
                                # Closing the clamp pushes the battery home if it isn't
BC_ARM_Y = (46.5, 51.5)         # arms down to the hinge tube, beside the cap's end
BC_ARM_X = ((92.0, 102.0), (130.0, 140.0))   # the arms' x ranges: 10 mm along the tube, from its ends
BC_ARM_GUSSET = (8.0, 14.0)     # inside each arm's top corner a gusset (legs) under a corner plate; outside
                                # its foot a gusset from the tube's outer side this high up the arm
BC_HEEL_R = 8.0                 # and inside its foot this radius from the arm's inner face, 1 mm inboard of the tube's
                                # side, round into the tube, tangent to both (a square step before)
BC_LUG = (80.0, 91.0, 7.0, 92.0)   # rear tower lug: x0, x1 (1.4 mm short of the battery), half width, gusset foot z
                                # (top = RT_TOP)
BC_REAR_SCREW = (87.2, 0.0)     # M3 x 16 down through the beam's rear tongue into an insert in the lug: 3 mm of wall
                                # behind it (0.8 before, and the head's counterbore broke out through the end)
BC_REAR_SEAT = RT_TOP + 12.0    # its head sits in a counterbore, 12 mm over the lug
BC_LATCH_X = (BAT_X - 6.0, BAT_X + 6.0)   # latch tongue: from the right rail over the dock onto its boss
BC_LATCH_SCREW = (BAT_X, -56.5) # M3 x 10 down through the tongue into an insert in the boss on the dock's end wall
BC_LATCH_Z = BC_TOP - 5.0       # boss top (= the tongue's underside)
BC_PIN_L, BC_REAR_SCREW_L, BC_LATCH_SCREW_L = 70.0, 16.0, 10.0
FLOOR_R_X0, FLOOR_R_HW = 46.0, 28.5     # rear floor: starts here, half width under the tower

# ---- drive motor + driveline -----------------------------------------------------------
MOTOR_D, MOTOR_L = 40.0, 64.0
MOTOR_X0 = 156.0                # rear face
MOTOR_Y, MOTOR_Z = PINION_Y, FZ + 21.0
MOTOR_SHAFT_D, MOTOR_SHAFT_L = 4.0, 22.0
COUPLER_D, COUPLER_L = 10.0, 21.0
DS_REAR_X = CARRIER_POCKET[0] + 1.0   # driveshaft rear cup end (on the pinion shaft), in the flange's pocket
STRAP_W = 10.0                  # motor straps and saddles, along X
STRAP_X = (157.0, 174.5, 192.0) # their rear faces: 3 along the motor (the front one ends where it
                                # used to, clear of the front tyres at full lock)
STRAP_BOLT_DY = 25.0            # strap bolts from the motor axis (|y|), vertical
STRAP_EAR = (20.0, 28.5, 10.0)  # strap side blocks: from / to |y| off the motor axis, height above it
STRAP_CB_Z = 3.0                # the bolt head seats 3 mm above the axis, in a pocket open at the top and side
STRAP_BOLT_L = 16.0             # M3 x 16 into an M3 nyloc in a slot in the saddle, pushed in from the side
STRAP_NUT_Z = 5.0               # nyloc slot top, below the saddle top
FLANGE_T = 3.0                  # front floor flange, bolted to the cradle front wall
FLOOR_F_HW = ((202.0, 30.0), (229.5, 25.0), (WB - 22.6, 20.5), (WB - 13.4, 6.0), (WB + 11.4, 9.0),
              (WB + 20.6, 6.0), (400.0, 22.0))   # front floor half width up to x: a keel between the lower arms
                                                 # (20.5 under the bulkhead's rear tabs: the shock-bottom bolt
                                                 # heads pass that corner at full droop)
FF_RAIL_W, FF_RAIL_H = 4.0, 14.0   # front floor side rails on the floor edges (top z 47: under the strap ears)
FF_RAIL_B_X = (190.0, 229.0)       # the rails step in where the floor narrows, on past the bulkhead's rear screws
FF_GUSSET_Z = (76.0, 53.0)         # flange gusset webs: top on the flange, top at the first saddle
FF_HOLE = (206.0, 222.0, 10.0)     # lightening hole under the motor's front end: x range, half width
# floor brace: a separate brace screwed under both floors (they print on their undersides), from the
# rear tower's feet to the front bulkhead's front floor screws. It bridges the joint between the two
# floors under the battery cradle's front wall
FB_T, FB_W = 4.0, 8.0              # thickness, member width
FB_X = (162.0, 227.0)              # the front floor's X (cross member centres): under the rear motor saddle,
                                   # on the bulkhead's rear floor screws
FB_HW = (22.0, 15.0)               # half width of the X's corners at the rear / front cross member
FB_REAR_X = (56.0, 76.0, 116.0)    # plate under the rear tower's feet (its 4 floor screws: x range), cross
                                   # member under the battery cradle's middle saddle (centre)
FB_REAR_HW = 17.0                  # rails at the tower's feet screws (they widen to FB_HW[0] at FB_X[0])
FB_KEEL_HW = 6.0                   # strip under the keel between the lower arms (as wide as the keel)
FB_FRONT_X, FB_FRONT_HW = 286.0, 15.0   # front cross member, on the bulkhead's front floor screws
CR_RIB_W, CR_RIB_H = 3.0, 8.0      # battery cradle floor ribs (under the side-wall windows)
CR_WINDOWS = ((BAT_X - 16.0, BAT_X - 4.0), (BAT_X + 4.0, BAT_X + 16.0))   # side-wall windows (x): either side of the middle saddle
CR_WEB_Z1 = TUNNEL_Z1 - 0.7     # top of the cradle's tunnel webs
FRONT_X1 = 314.0                # front bumper face (clear of the yoke's sweep)
BUMPER_T, BUMPER_HW, BUMPER_TOP = 7.0, 22.0, 66.0    # front bumper wall: thickness, half width, top z
BUMPER_GUSSET = ((293.5, FZ), (301.5, 46.0), (FRONT_X1 - BUMPER_T, 65.0))   # back edge (x, z) of its gussets: from
                                # 1.5 mm ahead of the front bulkhead, outside the yoke's sweep, to the wall near its top
BUMPER_GUSSET_Y = (17.0, 21.0)  # their |y|
BUMPER_R = 3.0                  # its corners, seen from above
BUMPER_HOLE_D = 7.0             # its 3 openings for the TPU pad's pins: 2 on the lower arms' hinge axes (F_LA), big
                                # enough for a hinge pin's 5.5 mm head, and 1 in the middle near the top
BUMPER_TOP_HOLE = (57.0, 3.0, 9.6)   # the top one: z, wall left at the front, and the diameter of the pocket behind that
                                # for the pin's head: the yoke swings 2.5 mm behind the bumper there
BPAD_T, BPAD_LIP, BPAD_WRAP = 8.0, 2.2, 5.0     # TPU pad: thickness ahead of the bumper, lip round its top and ends, how
                                # far back the lip reaches
BPAD_FIT = 0.2                  # gap between the lip and the bumper
BPAD_PIN = (6.6, 8.8, 5.2, 5.6, 1.6)    # its pins: shank, head and tip diameters, head length behind the wall, slit width
BPAD_TOP_HEAD = 4.5             # the top pin's head length: 0.5 mm of it stands out of the pocket, 2 mm from the yoke

# ---- front suspension (left side; the right side is mirrored) ----------------------------
FRONT_RIM_SHIFT = 4.5                    # rim_front.stl: the bearing bore sits this much further out in the
                                         # rim (and the hub's inner stub is this much shorter), so the wheel
                                         # sits this much further in on the same bearings: track 164, as the rear
FRONT_WHEEL_Y = 75.0 + TRACK_ADD + 5.0 - FRONT_RIM_SHIFT   # 81.5: rim_front.stl on its bearings (see FW_*
                                         # below); + 5: the lower arms were lengthened (room for the shock
                                         # bridge at droop)
F_LA = (5.5, 38.0)                   # lower-arm hinge axis (|y|, z), along X
F_LA_BUSH = ((WB - 22.0, WB - 14.0), (WB + 12.0, WB + 20.0))   # arm bushings (x ranges)
F_HINGE_BLOCKS = ((224.0, WB - 22.3), (WB - 13.7, WB + 11.7), (WB + 20.3, 285.0))
F_LO = (WB, 42.5, 31.5)              # C-hub pivot on the arm tongue (pin along X)
F_UL_IN = (WB - 3.0, 6.5, 76.0)      # upper link rod end on the bulkhead (bolt along X)
F_UL_OUT = (WB, 50.0, 69.5)          # upper link rod end on the C-hub (bolt along X)
F_KP0 = (WB, 52.0, AXLE_Z)           # kingpin axis through this point
F_KPI, F_CASTER = 6.0, 4.0
F_W = (WB, FRONT_WHEEL_Y + 0.5, AXLE_Z)   # tyre centre (rim centre offset 0.5)
F_SB = (WB - 18.0, 24.0, 40.0)       # front shock bottom eye on the arm (M3 bolt along X, single shear)
F_ST = (WB - 19.0, 20.0, 108.3)      # front shock eye on the hoop (bolt along X)
FRONT_SHOCK = (74.0, 58.0, 14.0)     # extended, compressed, body diameter
FSH_BUMP_STOP = 2.5                  # spacer on each front shock's shaft (5 M3 washers): the bump stop. Without
                                     # it the longer arms let the wheel up to +21.7 mm, and at full lock the
                                     # inner tyre into the arch from about +15
FSH_EYE_W = 6.0                      # shock eye width
FSH_SEAT = FSH_EYE_W / 2 + 0.5       # bottom eye centre to the rear face of the arm's shock bridge (an M3
                                     # washer between). No double-shear clevis: its rear ear would sweep
                                     # through the front floor and the bulkhead's floor tab at droop. The
                                     # bridge runs from the rear leg to the front leg's front face; the bolt
                                     # goes through it into a nyloc in a slot just behind that face
F_ARM_Z = (60.5, 51.5)               # tie-rod ball height on the steering arm, left / right
ARM_RISER = 1.0                      # washer under the ball on the arm (rod-end swivel room)
F_ARM_L, F_ACK = 18.0, 1.4           # steering arm length, Ackermann factor (x the 100 % angle): the R tie-rod
                                     # end must stay clear of the rim hub (0.5 mm)
F_KP_PLATES = ((30.5, 34.5), (59.5, 63.5))   # C-hub lower / upper plate z
F_CH_WALL = (36.0, 41.5)             # C-hub back wall and posts (|y|): the knuckle sweeps by 1.1 mm outside at full lock
F_CH_PAD = 2.5                       # pad on the wall's inner face, between the arm (droop) and the upper link (bump)
KNUCKLE_Y0, KNUCKLE_Y1, KNUCKLE_Z0, KNUCKLE_Z1 = 46.0, 60.0, 39.0, 55.0
# front wheel axle: M5 x 40 socket-head bolt (45 mm overall, 18 mm plain shank) in from the
# outside of the wheel, through an M5 washer, a 5x14x5 bearing, 2 M5 washers, a second bearing (both
# on the plain shank), an M5 washer and the knuckle's boss, into an M5 nyloc in a pocket in the
# knuckle. The stack is clamped: head - washer - inner race - 2 washers - inner race - washer -
# boss - knuckle - nyloc. In the rim, a ridge between the bearings holds the outer races.
FW_BOLT_D, FW_BOLT_L, FW_BOLT_SHANK = 5.0, 40.0, 18.0   # length under the head
FW_HEAD_D, FW_HEAD_H = 8.5, 5.0
FW_BRG = (5.0, 14.0, 5.0)            # bore, OD, width (two per wheel, one each side of the ridge)
FW_BRG_BORE = 14.1                   # press fit in the printed hub
FW_WASHER = (5.3, 10.0, 1.0)         # M5 washer (10 mm OD: it must not reach the outer race)
FW_SPACER_T = 2 * FW_WASHER[2]       # 2 washers between the inner races
FW_RIDGE_D, FW_RIDGE_T = 11.0, 1.8   # ridge in the middle of the rim's bore: each bearing is pressed in
                                     # from its own face against it, so the rim is held both ways. It is
                                     # thinner than the spacer, so the bolt can't squeeze the bearings
                                     # against it; the spacer washers pass through its hole
FW_BOSS_R = 5.5                      # knuckle boss = spacer to the inner bearing
FW_BOLT_END = KNUCKLE_Y0 - 0.5       # bolt tip just through the nyloc
FW_HEAD_Y = FW_BOLT_END + FW_BOLT_L  # underside of the head (|y|)
FW_BRG_Y = (FW_HEAD_Y - FW_WASHER[2] - 2 * FW_BRG[2] - FW_SPACER_T, FW_HEAD_Y - FW_WASHER[2])   # both bearings
FW_BRGS = ((FW_BRG_Y[0], FW_BRG_Y[0] + FW_BRG[2]), (FW_BRG_Y[1] - FW_BRG[2], FW_BRG_Y[1]))     # inner, outer
FW_BOSS_Y = FW_BRG_Y[0] - FW_WASHER[2]   # end of the knuckle boss
FW_BOLT_ALLOW = 225.0                # MPa: stainless A2-70, about half of the yield strength
KP_PLATE_R = 6.5                     # C-hub lower plate round about the kingpin (rim hub 1 mm away)
FRONT_HEAVE = (-11.5, 16.5)          # tyre-centre travel straight ahead: shock fully extended / on the bump
                                     # stop. Steered, the inner wheel goes lower and less high (front_travel)
STEER_MAX = 30.0                     # yoke angle at full lock (deg): 35 with the 94 mm tyres; the
                                     # 10 % bigger ones touch the floor and the front motor strap past 30
HOOP_X = (229.0, 243.0)              # front shock hoop
HOOP_Z = (102.5, 116.0)
HOOP_PLATE_T = 5.5                   # hoop plates either side of the shock eyes (grown outwards from 3.5)
HOOP_PLATES = ((HOOP_X[0] + 3.5 - HOOP_PLATE_T, HOOP_X[0] + 3.5), (HOOP_X[1] - 3.5, HOOP_X[1] - 3.5 + HOOP_PLATE_T))
F_EAR_T = 5.5                        # C-hub ears on the arm tongue, upper-link tower front plate
F_UL_EAR_T = 5.0                     # C-hub upper clevis plates (the left tie-rod end passes in front at lock)
F_UL_NUT_X = HOOP_X[1] - 1.5         # upper-link bolt's nyloc: in a slot in the hoop column, open to the side
F_ARM_W, F_ARM_H = 10.0, 9.0         # steering arm section: width (in the tie-rod pull), height
F_LEG_W, F_LEG_H = 7.0, 10.0         # lower-arm legs (grown upwards from 8 mm: ground clearance)

# ---- steering (MG996R upside down across the car, spline down) --------------------------
SERVO_L, SERVO_W, SERVO_H = 40.5, 20.0, 43.0
SPLINE_X = WB + 19.0                 # spline axis (on the centre line)
SERVO_SPLINE_END = 10.2              # spline centre to the near end of the case
SERVO_SIDE = 1                       # +1: the case extends to the left (+Y) of the spline
SERVO_FACE_Z = 82.0                  # spline face (down)
SERVO_EAR_Z0, SERVO_EAR_T, SERVO_EAR_L = SERVO_FACE_Z + 12.4, 2.5, 7.0
SERVO_HOLE_PITCH, SERVO_HOLE_W = 48.0, 10.0
HORN_R, HORN_Z = 10.0, (76.5, 79.0)  # aluminium 25T disc horn
HORN_X = 18.0                        # tie-rod bolt on the yoke, ahead of the spline
HORN_EYE_Z = (66.5, 57.5)            # tie-rod ball heights on the yoke bolt, left / right (1.5 spacer)
YOKE_TOP, YOKE_BOT = (73.0, 76.5), (47.5, 51.0)   # 0.75 washers on 2 mm bosses: ~19 deg rod-end swivel
YOKE_BOSS = 2.0                      # bosses around the tie-rod bolt; the plates stand clear of the rods
YOKE_WEB_T, YOKE_WEB_W = 6.0, 15.0
YOKE_CROWN = (74.5, 80.5, 10.0, HORN_R + 0.7)   # the top plate is this thick (bottom z, top z) and wide (half) ahead
                                     # of the horn's rim (radius round the spline). The tie rods pull 8-19 mm under
                                     # the horn, so they twist the plate. Its bottom stays over the tilted rod
                                     # ends, its top 1.5 mm under the servo
YOKE_HUB_R = 9.5                     # its round end under the horn (8 before: the rear horn screw's hole broke out)
YOKE_CBORE_R = 3.25                  # counterbore in it for the tie-rod screw's head (its seat stays at YOKE_TOP)
CAGE_TOP = 129.5
CAGE_POST_W = 4.0                    # side posts of the servo cage

# ---- TPU tyre (fits images_rc_car/rim.stl) ---------------------------------------------
RIM_SEAT_D, RIM_LIP_D = 62.0, 63.0
RIM_SEAT_W, RIM_RIDGE_W = 35.0, 1.0
RIM_CENTRE_OFF = 0.5
TYRE_BORE_D = 61.4              # 0.6 mm stretch on the seat
TYRE_SHOULDER_R = 5.0
TREAD_DEPTH, TREAD_PITCHES, TREAD_GROOVE_W = 3.0, 18, 3.5
TPU_DENSITY = 1.21 * 0.30       # TPU 95A, 3 walls + 12 % gyroid -> effective g/cm3

# ---- rear spine (electronics deck) and tail -------------------------------------------
SPINE_X0, SPINE_X1, SPINE_HW = -24.0, 82.0, 24.0
SPINE_Z0, SPINE_Z1 = RT_TOP, RT_TOP + 4.0
SPINE_RIB_Y, SPINE_RIB_Z0 = (10.0, 14.0), 100.0
TAIL_BUMPER = (-66.0, -58.0, 30.0, 45.0, 72.0)   # x0, x1, half width, z0, z1
TAIL_SADDLE = (-24.0, -6.0, 96.0)     # block under the deck's rear end, round the ribs: x0, x1, bottom z
TAIL_WEB_Y = (10.0, 14.0)             # |y| of the 2 side webs from the saddle down to the bumper
TAIL_BOLT_L = 10.0                    # M3 down through the deck into inserts in the saddle
TAIL_PLATE = (("MARIUNDER", "3"), 7.1, 1.5, 1.0, 3.0, 0.8)   # lettering cut into the bumper's back face (it
                                      # looks like a number plate): lines, cap height, stroke width, gap
                                      # between letters, gap between the lines, depth
SG_X, SG_Z0 = 16.0, 84.0              # spine gussets on the tower's back: reach back under the ribs, bottom z (45 deg)
SG_Y = (8.0, 16.0)                    # |y| of the gussets (the ribs above them get 8 mm bosses at the bolts)
SG_WEB_T = 4.0                        # cross web between the pillars' back edges that carries them

# HC-SR04 inside the cabin, looking out through the open windscreen.
SONAR_X = 159.0                       # front face of the transducer cans
SONAR_CAN_Y, SONAR_CAN_D, SONAR_CAN_L = 13.0, 16.0, 12.0
SONAR_TILT_DEG = 10.0                 # nose up: the beam's lower edge passes over the hood
SONAR_PCB = (45.0, 20.0, 1.6)         # width (Y), height (Z), thickness
SONAR_BEAM_DEG = 15.0
SONAR_ARM_Y = 26.0                    # mast posts (outside the PCB and the cans)

# ---- body (car_upper_body.stl) ---------------------------------------------------------
BODY_ROT_DEG = -42.0                  # undoes the print tilt
BODY_SCALE = 1.65                     # 201 mm -> 343 mm long (print the STL at 165 %)
BODY_FLIP = False
BODY_X_REAR = -68.0                   # body tail position (arches over both axles)
BODY_LOW_Z = 87.0                     # lowest point of the shell: 5.5 mm higher on the chassis than with
                                     # the 94 mm tyres (4.7 for the taller tyre). The posts and the sonar
                                     # follow it. The rear tyres on their bump stops (RSH_BUMP_STOP) at full
                                     # roll set it; the hood over the brace cap would allow about 5 mm less
SONAR_Z = BODY_LOW_Z + 78.0           # transducer axis at the can faces: fixed place in the windscreen
BODY_POST_F = (234.0, 12.0)           # (x, |y|) posts on the hoop. Their heads lean outwards to the magnets:
BODY_MAG_F = (234.0, 21.0)            # (x, |y|) where the 2 front magnets meet the hood. Out here, because the
                                      # front brace (12 mm half width) goes in from above between the heads
BODY_NOSE_DROP = 1.0                  # the body is tipped nose-down about the tail's magnets, so the hood sits
                                      # this much lower at the front magnets (the front posts follow it).
                                      # At 1.0 a rear tyre on its bump stop at full roll still clears by 0.5 mm
BODY_HEAD_F = (7.6, 5.0)              # magnet head: half width, corner radius
BODY_SEAT_F = (0.8, 5.4, 6.1)         # the head's rim ends this far under the hood, round the hood's magnet:
                                      # radius at the magnets' joint and at the rim. It keeps the hood from
                                      # sliding (a magnet alone holds little sideways); the cone guides it home
# front brace: from the back of the shock hoop over the motor to the sonar mast's base, where the
# mast's two bolts (now M3 x 14) clamp its foot on top of the mast base
BRACE_W, BRACE_H = 10.0, 12.0         # bar section (Y, Z)
BRACE_FOOT_HW, BRACE_FOOT_T = 14.0, 4.0
BRACE_LIP = (3.5, 76.0)               # lip down in front of the mast base and the flange: thickness, bottom z
BRACE_PLATE = (5.0, 12.0, 96.0)       # plate on the hoop's back face: thickness, half width, bottom z
BRACE_BOLTS = [(s * 8.5, 108.5) for s in (-1, 1)]   # (y, z): M3 x 12 along X into inserts in the hoop
BRACE_BOLT_L, MAST_BOLT_L = 12.0, 14.0
BRACE_WEB_GAP = 3.0                   # web under the bar: its lower edge this far over the motor straps
# the brace goes on forward over the front suspension's mounts: up the plate, over the hoop's top
# between the body posts, then a cap on the servo cage's roof over the upper-link tower
BRACE_CAP_T, BRACE_CAP_HW = 5.0, 12.0 # cap on the cage roof: thickness, half width (the roof's)
BRACE_CAP_BOLTS = [(249.5, s * 5.0) for s in (-1, 1)]   # (x, y): M3 x 10 down into inserts in the tower
BRACE_CAP_BOLT_L = 10.0
BRACE_GUSSET_X = 200.0                # gusset from the bar's top edge here up to the cap
BODY_POST_F_SEC = (10.0, 10.0, 3.0)
BODY_POSTS_R = [(-57.0, s * 17.0) for s in (-1, 1)]   # (x, y) where the 2 tail posts' magnets meet the
                                      # engine lid: on its slope, just ahead of its rounded bottom edge
BODY_POST_R_SEC = (14.0, 3.0, 1.6)    # width (y), corner radius, wall ahead of the magnet pocket
MAGNET_D, MAGNET_T = 10.0, 3.0
MAGNET_GAP = MAGNET_T + 0.3           # post top under the lid: room for the glued magnet and its epoxy
# bar between the doors, just over the battery clamp: glued into the body, 2 magnets hold it on the clamp.
# Everything on it starts at its rear face (the print bed). Ahead of the clamp's latch screw (x to 121)
BAR_X, BAR_W, BAR_T = 122.0, 10.0, 4.0
BAR_Z = BC_TOP + 1.0                  # underside
BAR_RIB = (3.0, 6.0)                  # rib along its top: width, height. Without it the bar would bend ~8 times
                                      # as much; its top (138) stays just under the window sills (140)
BAR_PAD = (20.0, 108.0, 73.5)         # end pads glued to the doors: length (x), bottom z, inner face |y|
BAR_GLUE = 0.4                        # epoxy between the pads and the doors
BAR_MAG = (129.0, 28.0)               # (x, |y|) of its magnets: over the clamp's cap rail and a pad on its right rail
BAR_BOSS = (7.0, 0.7)                 # boss round each magnet: half width, height under the bar
BAR_SEAT = (1.0, 5.4, 5.8)            # the bar's magnets sit this deep in the clamp: radius at the joint, at the top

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


def mirror_pt(p):
    return (p[0], -p[1], p[2])


def side_pt(p, s):
    return (p[0], s * p[1], p[2])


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


def prism_xz(pts, y0, y1):
    """Convex polygon in the XZ plane ((x, z) corners in order), extruded from y0 to y1."""
    xs, zs = [p[0] for p in pts], [p[1] for p in pts]
    body = box(min(xs), max(xs), y0, y1, min(zs), max(zs))
    cx, cz = sum(xs) / len(xs), sum(zs) / len(zs)
    big = 1000.0
    for i, p in enumerate(pts):
        q = pts[(i + 1) % len(pts)]
        if abs(q[0] - p[0]) < 1e-9 or abs(q[1] - p[1]) < 1e-9:
            continue                                   # axis-aligned edges lie on the box already
        d = vnorm((q[0] - p[0], 0.0, q[1] - p[1]))
        n = (-d[2], 0.0, d[0])
        mx, mz = (p[0] + q[0]) / 2, (p[1] + q[1]) / 2
        if n[0] * (cx - mx) + n[2] * (cz - mz) > 0:
            n = vmul(n, -1.0)
        c = (mx + n[0] * big / 2, (y0 + y1) / 2, mz + n[2] * big / 2)
        D(body, obox(c, d, (0, 1, 0), big, abs(y1 - y0) + 2, big))
    return body


def prism_yz(pts, x0, x1):
    """Convex polygon in the YZ plane ((y, z) corners in order), extruded from x0 to x1."""
    ys, zs = [p[0] for p in pts], [p[1] for p in pts]
    body = box(x0, x1, min(ys), max(ys), min(zs), max(zs))
    cy, cz = sum(ys) / len(ys), sum(zs) / len(zs)
    big = 1000.0
    for i, p in enumerate(pts):
        q = pts[(i + 1) % len(pts)]
        if abs(q[0] - p[0]) < 1e-9 or abs(q[1] - p[1]) < 1e-9:
            continue                                   # axis-aligned edges lie on the box already
        d = vnorm((0.0, q[0] - p[0], q[1] - p[1]))
        n = (0.0, -d[2], d[1])
        my, mz = (p[0] + q[0]) / 2, (p[1] + q[1]) / 2
        if n[1] * (cy - my) + n[2] * (cz - mz) > 0:
            n = vmul(n, -1.0)
        c = ((x0 + x1) / 2, my + n[1] * big / 2, mz + n[2] * big / 2)
        D(body, obox(c, d, (1, 0, 0), big, abs(x1 - x0) + 2, big))
    return body


def cyl(p, q, r):
    return tbm().createCylinderOrCone(P3(*p), cm(r), P3(*q), cm(r))


def cone(p, q, r1, r2):
    return tbm().createCylinderOrCone(P3(*p), cm(r1), P3(*q), cm(r2))


def sph(c, r):
    return tbm().createSphere(P3(*c), cm(r))


def torus(c, axis, R, r):
    return tbm().createTorus(P3(*c), V3(vnorm(axis)), cm(R), cm(r))


def hexprism(p, q, af, turn=0.0):
    """Hexagonal prism (nut / bolt-head pocket) along p->q with across-flats af (turned by turn
    radians about its axis: pi / 6 puts the flats on top and bottom of a horizontal pocket)."""
    d = vnorm(vsub(q, p))
    u0 = vcross(d, (0, 0, 1))
    if vlen(u0) < 1e-6:
        u0 = vcross(d, (0, 1, 0))
    u0 = vnorm(u0)
    c = vmul(vadd(p, q), 0.5)
    L = vlen(vsub(q, p))
    out = None
    for k in range(3):
        u = vrot(u0, d, turn + k * math.pi / 3)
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


def I(base, tool):
    tbm().booleanOperation(base, tool, INTER)
    return base


def rrect_z(x0, x1, y0, y1, z0, z1, r):
    """Box with vertical edges rounded."""
    x0, x1 = sorted((x0, x1))
    y0, y1 = sorted((y0, y1))
    r = min(r, (x1 - x0) / 2 - 0.01, (y1 - y0) / 2 - 0.01)
    parts = [box(x0 + r, x1 - r, y0, y1, z0, z1), box(x0, x1, y0 + r, y1 - r, z0, z1)]
    for x in (x0 + r, x1 - r):
        for y in (y0 + r, y1 - r):
            parts.append(cyl((x, y, z0), (x, y, z1), r))
    return U(*parts)


def rrect_x(x0, x1, y0, y1, z0, z1, r):
    """Box with its X-parallel edges rounded."""
    y0, y1 = sorted((y0, y1))
    r = min(r, (y1 - y0) / 2 - 0.01, (z1 - z0) / 2 - 0.01)
    parts = [box(x0, x1, y0 + r, y1 - r, z0, z1), box(x0, x1, y0, y1, z0 + r, z1 - r)]
    for y in (y0 + r, y1 - r):
        for z in (z0 + r, z1 - r):
            parts.append(cyl((x0, y, z), (x1, y, z), r))
    return U(*parts)


def rrect_y(cx, cz, w, h, r, y0, y1):
    """Box along Y (y0..y1), w along X, h along Z, centred (cx, cz), Y-parallel edges rounded."""
    parts = [box(cx - w / 2 + r, cx + w / 2 - r, y0, y1, cz - h / 2, cz + h / 2),
             box(cx - w / 2, cx + w / 2, y0, y1, cz - h / 2 + r, cz + h / 2 - r)]
    for sx in (-1, 1):
        for sz in (-1, 1):
            x, z = cx + sx * (w / 2 - r), cz + sz * (h / 2 - r)
            parts.append(cyl((x, y0, z), (x, y1, z), r))
    return U(*parts)


def ear_y(x, z, y0, y1, r, z_top=None, x0=None, x1=None):
    """Clevis ear for a bolt along Y at (x, z): round end of radius r below, block up to z_top."""
    parts = [cyl((x, y0, z), (x, y1, z), r)]
    if z_top is not None:
        parts.append(box(x - r if x0 is None else x0, x + r if x1 is None else x1, y0, y1, z, z_top))
    return U(*parts)


def vhole(x, y, z0, z1, d):
    return cyl((x, y, z0 - 0.5), (x, y, z1 + 0.5), d / 2)


def csk_from_below(x, y, z_face, length):
    """M3 countersunk screw from below: flush head at z_face, clearance hole up 'length'."""
    return U(cone((x, y, z_face - 0.01), (x, y, z_face + (M3_CSK_D - M3_CLR) / 2), M3_CSK_D / 2, M3_CLR / 2),
             cyl((x, y, z_face - 1), (x, y, z_face + length), M3_CLR / 2))


def insert_up(x, y, z_face, depth=6.0):
    """M3 heat-set insert pressed in from a face at z_face (pointing down)."""
    return cyl((x, y, z_face - 0.5), (x, y, z_face + depth), M3_INS / 2)


def insert_down(x, y, z_face, depth=6.0):
    """M3 heat-set insert pressed in from a face at z_face (pointing up)."""
    return cyl((x, y, z_face - depth), (x, y, z_face + 0.5), M3_INS / 2)


def hole_y(x, z, y0, y1, d):
    return cyl((x, y0, z), (x, y1, z), d / 2)


def hole_x(y, z, x0, x1, d):
    return cyl((x0, y, z), (x1, y, z), d / 2)


# =====================================================================================
# KINEMATICS (pure Python: rigid motions (R, t), p' = R p + t)
# =====================================================================================
I3 = ((1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, 1.0))
RT0 = (I3, (0.0, 0.0, 0.0))


def m_rot(axis, ang):
    x, y, z = vnorm(axis)
    c, s = math.cos(ang), math.sin(ang)
    C = 1 - c
    return ((c + x * x * C, x * y * C - z * s, x * z * C + y * s),
            (y * x * C + z * s, c + y * y * C, y * z * C - x * s),
            (z * x * C - y * s, z * y * C + x * s, c + z * z * C))


def m_mul(A, B):
    return tuple(tuple(sum(A[i][k] * B[k][j] for k in range(3)) for j in range(3)) for i in range(3))


def m_vec(A, v):
    return tuple(A[i][0] * v[0] + A[i][1] * v[1] + A[i][2] * v[2] for i in range(3))


def rt_about(axis, ang, c):
    R = m_rot(axis, ang)
    return R, vsub(c, m_vec(R, c))


def rt_inv(rt):
    R, t = rt
    Rt = tuple(tuple(R[j][i] for j in range(3)) for i in range(3))
    return Rt, vmul(m_vec(Rt, t), -1.0)


def rt_apply(rt, p):
    return vadd(m_vec(rt[0], p), rt[1])


def rt_compose(a, b):
    """a after b."""
    return m_mul(a[0], b[0]), vadd(m_vec(a[0], b[1]), a[1])


def rot_between(a, b):
    a, b = vnorm(a), vnorm(b)
    ax = vcross(a, b)
    s, c = vlen(ax), vdot(a, b)
    if s < 1e-12:
        return I3
    return m_rot(ax, math.atan2(s, c))


def rt_two_point(p0, q0, p1, q1):
    """Rigid motion taking segment p0-q0 onto p1-q1 (shortest rotation)."""
    R = rot_between(vsub(q0, p0), vsub(q1, p1))
    return R, vsub(p1, m_vec(R, p0))


def rt_mirror(rt):
    """Motion of the mirror-image part (y -> -y)."""
    R, t = rt
    M = (1.0, -1.0, 1.0)
    return tuple(tuple(R[i][j] * M[i] * M[j] for j in range(3)) for i in range(3)), (t[0], -t[1], t[2])


def bisect(f, a, b, n=60):
    fa = f(a)
    for _ in range(n):
        m = (a + b) / 2
        fm = f(m)
        if (fm > 0) == (fa > 0):
            a, fa = m, fm
        else:
            b = m
    return (a + b) / 2


def roots(f, a, b, step):
    """All sign changes of f on [a, b], refined by bisection."""
    out = []
    x0, f0 = a, f(a)
    x = a
    while x < b:
        x1 = min(b, x + step)
        f1 = f(x1)
        if f0 == 0:
            out.append(x0)
        elif (f0 > 0) != (f1 > 0):
            out.append(bisect(f, x0, x1, 50))
        x0, f0, x = x1, f1, x1
    return out


# ---- front ------------------------------------------------------------------------
def kp_dir():
    """Kingpin direction (bottom -> top), left side: top leans back (caster) and in (KPI)."""
    a, c = math.radians(F_KPI), math.radians(F_CASTER)
    return vnorm((-math.tan(c), -math.tan(a), 1.0))


def kp_at(z, s=1):
    k = kp_dir()
    t = (z - F_KP0[2]) / k[2]
    return side_pt(vadd(F_KP0, vmul(k, t)), s)


def arm_z(s):
    return F_ARM_Z[0] if s > 0 else F_ARM_Z[1]


def eye_z(s):
    return HORN_EYE_Z[0] if s > 0 else HORN_EYE_Z[1]


def arm_tip(s=1):
    """Tie-rod ball on the steering arm: forward and outward by F_ACK x the Ackermann angle."""
    kp = kp_at(arm_z(s), 1)
    a = F_ACK * math.atan2(kp[1], WB)
    return side_pt((kp[0] + F_ARM_L * math.cos(a), kp[1] + F_ARM_L * math.sin(a), arm_z(s)), s)


def horn_hole(s, alpha=0.0):
    """Tie-rod ball centre of side s on the yoke bolt, yoke turned by alpha (rad, + = to the left)."""
    return (SPLINE_X + HORN_X * math.cos(alpha), HORN_X * math.sin(alpha), eye_z(s))


def front_chub(theta):
    """Left lower arm turned by theta (rad, + = bump): rigid motions of the arm and of the C-hub
    (held by the upper link), and the C-hub's roll psi."""
    X = (1.0, 0.0, 0.0)
    L_ul = vlen(vsub(F_UL_OUT, F_UL_IN))
    arm = rt_about(X, theta, (0.0, F_LA[0], F_LA[1]))
    LO = rt_apply(arm, F_LO)

    def chub(psi):
        R = m_rot(X, psi)
        return R, vsub(LO, m_vec(R, F_LO))
    psi = bisect(lambda q: vlen(vsub(rt_apply(chub(q), F_UL_OUT), F_UL_IN)) - L_ul, -1.2, 1.2)
    return arm, chub(psi), psi


def front_pose(s, dz=0.0, alpha=0.0):
    """Front corner of side s with the tyre centre dz above ride height and the yoke at alpha.
    Solved for the left side (the right side is mirrored). Returns the rigid motions of the
    arm, C-hub, knuckle (+ tyre), upper link, tie rod and yoke, and the moved points."""
    tip0 = side_pt(arm_tip(s), s)                     # left frame
    H0 = horn_hole(s, 0.0)
    Hs = horn_hole(s, alpha)
    H = (Hs[0], s * Hs[1], Hs[2])                     # yoke hole in the left frame
    L_tr = vlen(vsub(tip0, H0))

    def solve(theta):
        arm, ch, psi = front_chub(theta)
        KP = rt_apply(ch, F_KP0)
        k = m_vec(ch[0], kp_dir())

        def kn(d):
            return rt_compose(rt_about(k, d, KP), ch)
        rs = roots(lambda d: vlen(vsub(rt_apply(kn(d), tip0), H)) - L_tr, -1.3, 1.3, 0.05)
        d = min(rs, key=abs) if rs else float("nan")
        return dict(theta=theta, psi=psi, delta=d, arm=arm, ch=ch, kn=kn(d) if rs else ch, k=k, KP=KP)
    th = bisect(lambda t: rt_apply(solve(t)["kn"], F_W)[2] - (AXLE_Z + dz), -1.0, 1.0)
    r = solve(th)
    kn = r["kn"]
    tip = rt_apply(kn, tip0)
    ul = rt_two_point(F_UL_IN, F_UL_OUT, F_UL_IN, rt_apply(r["ch"], F_UL_OUT))
    tr = rt_two_point(H0, tip0, H, tip)
    axle = m_vec(kn[0], (0.0, 1.0, 0.0))
    out = dict(theta=math.degrees(th), psi=math.degrees(r["psi"]), dz=dz, alpha=math.degrees(alpha),
               steer=math.degrees(math.atan2(-axle[0], axle[1])) * s,
               camber=-math.degrees(math.asin(axle[2])),          # + = top of the tyre out
               W=rt_apply(kn, F_W), SB=rt_apply(r["arm"], F_SB), tip=tip, H=H,
               arm=r["arm"], ch=r["ch"], kn=kn, ul=ul, tr=tr, L_tr=L_tr,
               UL_OUT=rt_apply(r["ch"], F_UL_OUT))
    if s < 0:
        for key in ("arm", "ch", "kn", "ul", "tr"):
            out[key] = rt_mirror(out[key])
        for key in ("W", "SB", "tip", "H", "UL_OUT"):
            out[key] = mirror_pt(out[key])
    out["yoke"] = rt_about((0, 0, 1), alpha, (SPLINE_X, 0.0, 0.0))
    out["shock"] = vlen(vsub(out["SB"], side_pt(F_ST, s)))
    return out


def front_travel(s, alpha=0.0):
    """Tyre-centre travel (droop, bump) of side s with the yoke at alpha: where the shock is fully
    extended and where it sits on its bump stop (straight ahead: FRONT_HEAVE)."""
    f = lambda L: bisect(lambda d: front_pose(s, d, alpha)["shock"] - L, -25.0, 30.0, 30)
    return f(FRONT_SHOCK[0]), f(FRONT_SHOCK[1] + FSH_BUMP_STOP)


def rear_travel(roll_deg=0.0):
    """Axle-centre heave (droop, bump) at this roll: where the longer rear shock is fully extended
    and where the shorter one sits on its bump stop (straight: about REAR_HEAVE)."""
    f = lambda L, pick: bisect(lambda h: pick(rear_pose(h, roll_deg)["shock"].values()) - L, -30.0, 40.0, 30)
    return f(REAR_SHOCK[0], max), f(REAR_SHOCK[1] + RSH_BUMP_STOP, min)


# ---- rear -------------------------------------------------------------------------
REAR_C0 = (0.0, 0.0, AXLE_Z)


def m_rpy(roll, pitch, yaw):
    return m_mul(m_rot((0, 0, 1), yaw), m_mul(m_rot((0, 1, 0), pitch), m_rot((1, 0, 0), roll)))


def rear_pose(heave=0.0, roll_deg=0.0):
    """Rigid axle position for a heave (mm, at the axle centre) and roll: 4-link solved by
    Newton for x shift, y shift, pitch and yaw. Constraints: both lower-link lengths, A-frame
    apex stays on its arc around the hinge (and at its y)."""
    roll = math.radians(roll_deg)
    L_ll = vlen(vsub(RLL_AXLE, RLL_CHAS))
    L_af = math.hypot(RAF_APEX[0] - RAF_HX, RAF_APEX[2] - RAF_HZ)

    def rt_of(u):
        M = m_rpy(roll, u[2], u[3])
        t = (u[0], u[1], heave)
        return M, vsub(vadd(REAR_C0, t), m_vec(M, REAR_C0))

    def F(u):
        rt = rt_of(u)
        out = [vlen(vsub(rt_apply(rt, side_pt(RLL_AXLE, s)), side_pt(RLL_CHAS, s))) - L_ll for s in (1, -1)]
        ap = rt_apply(rt, RAF_APEX)
        out.append(ap[1] - RAF_APEX[1])
        out.append(math.hypot(ap[0] - RAF_HX, ap[2] - RAF_HZ) - L_af)
        return out
    u = [0.0, 0.0, 0.0, 0.0]
    for _ in range(40):
        f = F(u)
        if max(abs(x) for x in f) < 1e-10:
            break
        J = []
        for j in range(4):
            v = list(u)
            v[j] += 1e-6
            fj = F(v)
            J.append([(fj[i] - f[i]) / 1e-6 for i in range(4)])
        A = [[J[j][i] for j in range(4)] + [-f[i]] for i in range(4)]
        for i in range(4):
            p = max(range(i, 4), key=lambda k: abs(A[k][i]))
            A[i], A[p] = A[p], A[i]
            for k in range(4):
                if k != i:
                    m = A[k][i] / A[i][i]
                    A[k] = [A[k][c] - m * A[i][c] for c in range(5)]
        u = [u[i] + A[i][4] / A[i][i] for i in range(4)]
    axle = rt_of(u)
    pin = rt_apply(axle, (DS_REAR_X, PINION_Y, AXLE_Z))
    mot = ds_front()
    hc = (RAF_HX, PINION_Y, RAF_HZ)
    out = dict(heave=heave, roll=roll_deg, x=u[0], y=u[1], pitch=math.degrees(u[2]), yaw=math.degrees(u[3]),
               axle=axle, pin=pin, mot=mot,
               aframe=rt_two_point(hc, RAF_APEX, hc, rt_apply(axle, RAF_APEX)),
               wheel_z=[rt_apply(axle, (0, s * REAR_WHEEL_Y, AXLE_Z))[2] - AXLE_Z for s in (1, -1)])
    out["links"] = {s: rt_two_point(side_pt(RLL_CHAS, s), side_pt(RLL_AXLE, s), side_pt(RLL_CHAS, s),
                                    rt_apply(axle, side_pt(RLL_AXLE, s))) for s in (1, -1)}
    out["shock"] = {s: vlen(vsub(rt_apply(axle, side_pt(RSH_BOT, s)), side_pt(RSH_TOP, s))) for s in (1, -1)}
    d = vnorm(vsub(mot, pin))
    pin_ax = m_vec(axle[0], (1.0, 0.0, 0.0))
    out["ds_len"] = vlen(vsub(mot, pin))
    out["ds_joints"] = (math.degrees(math.acos(max(-1.0, min(1.0, vdot(d, pin_ax))))),
                        math.degrees(math.acos(max(-1.0, min(1.0, d[0])))))
    return out


def ds_front():
    """Driveshaft front end (in the coupler on the motor shaft)."""
    return (MOTOR_X0 - COUPLER_L + 2.0, MOTOR_Y, MOTOR_Z)


def _swivel(d, bolt):
    """Rod-end swivel: angle of the link out of the plane perpendicular to its bolt (deg)."""
    return math.degrees(math.asin(min(1.0, abs(vdot(vnorm(d), vnorm(bolt))))))


def kinematics_report():
    """Suspension and steering movement: camber, bump steer, Ackermann, shock and driveshaft
    travel, rod-end swivel angles. Pure Python."""
    log = ["front suspension (tyre centre travel from ride height; steer + = to the left):"]
    for s in (1, -1):
        name = "left" if s > 0 else "right"
        rows = []
        prev = None
        for dz in (FRONT_HEAVE[0], -5.0, 0.0, 5.0, 10.0, FRONT_HEAVE[1]):
            r = front_pose(s, dz)
            mr = "" if prev is None else "  MR %.2f" % ((prev[1] - r["shock"]) / (dz - prev[0]))
            prev = (dz, r["shock"])
            ul_d = vsub(r["UL_OUT"], side_pt(F_UL_IN, s))
            rows.append("   %-5s dz %+5.1f  arm %+5.1f deg  camber %+5.2f  track %+5.1f  bump steer %+5.2f deg"
                        "  shock %5.1f%s  UL swivel %4.1f / tie-rod swivel %4.1f deg"
                        % (name, dz, r["theta"], r["camber"], (abs(r["W"][1]) - F_W[1]), r["steer"],
                           r["shock"], mr, _swivel(ul_d, (1, 0, 0)), _swivel(vsub(r["tip"], r["H"]), (0, 0, 1))))
        log += rows
    lo, hi = front_pose(1, FRONT_HEAVE[1])["shock"], front_pose(1, FRONT_HEAVE[0])["shock"]
    log.append("   front shock %.1f .. %.1f mm in use (shock %.0f extended / %.0f compressed)" %
               (lo, hi, FRONT_SHOCK[0], FRONT_SHOCK[1]))
    a = math.radians(STEER_MAX)
    for sign, label in ((1, "left"), (-1, "right")):
        inner = front_pose(sign, 0.0, sign * a)["steer"]
        outer = front_pose(-sign, 0.0, sign * a)["steer"]
        ideal = math.degrees(math.atan(1.0 / (1.0 / math.tan(math.radians(abs(inner))) + 2 * F_KP0[1] / WB)))
        log.append("   full lock %s (yoke %.0f deg): inner wheel %.1f, outer %.1f deg (100 %% Ackermann: %.1f) "
                   "-> turning circle ~%.0f mm (outer front tyre)" % (label, STEER_MAX, abs(inner), abs(outer), ideal,
                                                                     2 * WB / math.sin(math.radians(abs(outer)))))
    for s in (1, -1):
        for lock, name in ((s * a, "inner"), (-s * a, "outer")):
            d0, d1 = front_travel(s, lock)
            sw = [_swivel(vsub(r["tip"], r["H"]), (0, 0, 1)) for r in (front_pose(s, d0, lock), front_pose(s, d1, lock))]
            log.append("   %s wheel at full lock (%s): travel %+.1f .. %+.1f, tie-rod swivel %.1f / %.1f deg" %
                       ("left" if s > 0 else "right", name, d0, d1, sw[0], sw[1]))
    log.append("   tie rods (ball to ball): left %.1f, right %.1f mm; upper links %.1f mm" %
               (front_pose(1)["L_tr"], front_pose(-1)["L_tr"], vlen(vsub(F_UL_OUT, F_UL_IN))))
    log.append("rear suspension (heave = axle centre travel):")
    st = rear_pose(0.0)
    for hv in (REAR_HEAVE[0], -5.0, 0.0, 5.0, 10.0, REAR_HEAVE[1]):
        r = rear_pose(hv)
        log.append("   heave %+5.1f  shock %5.1f  driveshaft %5.1f (joints %4.1f / %4.1f deg)  pinion pitch %+5.2f"
                   "  axle x %+5.2f" % (hv, r["shock"][1], r["ds_len"], r["ds_joints"][0], r["ds_joints"][1],
                                        r["pitch"], r["x"]))
    h_roll = rear_travel(REAR_ROLL)[1]
    for hv, rl in ((h_roll, REAR_ROLL), (h_roll, -REAR_ROLL), (0.0, 8.0)):
        r = rear_pose(hv, rl)
        # lower-link rod ends: swivel on the tower bolt and on the housing bolt (turns with the axle)
        eye = 0.0
        for s in (1, -1):
            d = vsub(rt_apply(r["axle"], side_pt(RLL_AXLE, s)), side_pt(RLL_CHAS, s))
            eye = max(eye, _swivel(d, (0, 1, 0)), _swivel(d, m_vec(r["axle"][0], (0, 1, 0))))
        log.append("   roll %+5.1f at heave %+.1f: wheels %+5.1f / %+5.1f  shocks L %5.1f R %5.1f  axle steer %+5.2f deg"
                   "  y shift %+5.2f  apex rod-end swivel %.1f  lower-link rod-end swivel %.1f deg"
                   % (rl, hv, r["wheel_z"][0], r["wheel_z"][1], r["shock"][1], r["shock"][-1], r["yaw"], r["y"],
                      abs(rl), eye))
    lo, hi = rear_pose(REAR_HEAVE[1])["shock"][1], rear_pose(REAR_HEAVE[0])["shock"][1]
    log.append("   rear shock %.1f .. %.1f mm in use (shock %.0f extended / %.0f compressed, %.1f mm bump stop)" %
               (lo, hi, REAR_SHOCK[0], REAR_SHOCK[1], RSH_BUMP_STOP))
    for rl in (0.0, 6.0, REAR_ROLL):
        h0, h1 = rear_travel(rl)
        r = rear_pose(h1, rl)
        log.append("   roll %4.1f: heave %+5.1f .. %+5.1f (shock fully extended / on the bump stop), highest wheel %+5.1f"
                   % (rl, h0, h1, max(r["wheel_z"])))
    return log


# ---- strength (hand calculations for the load cases that size the parts) -----------
PETG_ALLOW = 20.0      # MPa: allowable stress in printed PETG across layers (tensile ~45, layers ~25)
BOLT_ALLOW = 300.0     # MPa: class 8.8 steel, about half of the yield strength
BOLT129_ALLOW = 500.0  # MPa: class 12.9 socket-head screws (yield ~1080)


def strength_report(mass=1.6, front_share=0.5, g_land=5.0):
    """Hand-calculated stresses for a g_land landing and full servo stall."""
    log = ["strength (landing %.0f g, car %.2f kg, %.0f/%.0f F/R; servo stall 1.1 N m):" %
           (g_land, mass, 100 * front_share, 100 - 100 * front_share)]
    g = 9.81
    Fr = mass * (1 - front_share) / 2 * g * g_land      # one rear wheel, N
    Ff = mass * front_share / 2 * g * g_land            # one front wheel
    def W_round(d):
        return math.pi * d ** 3 / 32
    def W_tube(D, d):
        return math.pi * (D ** 4 - d ** 4) / (32 * D)
    def W_rect(b, h):
        return b * h * h / 6

    def row(name, sigma, allow, note=""):
        sf = allow / sigma if sigma > 0 else 99
        log.append("   %-46s %6.1f MPa  (allow %3.0f, SF %4.1f)%s%s" %
                   (name, sigma, allow, sf, "  <- WEAK" if sf < 1.5 else "", note))
    # rear axle shaft (purchased, 3 mm steel) at the outer bearing
    lever = REAR_WHEEL_Y + RIM_CENTRE_OFF - (AXLE_BRG_Y[3] + AXLE_BRG_T / 2)
    row("rear axle 3 mm at the outer bearing", Fr * lever / W_round(AXLE_D), 450.0,
        "  (hardened steel; wheel load %.0f N x %.0f mm)" % (Fr, lever))
    # housing tube at the chamber
    lever = REAR_WHEEL_Y - CH_Y1
    row("housing tube at the chamber (one half)", Fr * lever / (W_tube(2 * TUBE_R, AXLE_BRG_D) / 2), PETG_ALLOW)
    # rear shock force and the tower
    mr = 0.52
    Fs = Fr / mr
    d = vnorm(vsub(RSH_BOT, RSH_TOP))
    row("rear tower pillar root (shock %.0f N)" % Fs, abs(d[0]) * Fs * (RSH_TOP[2] - FZ) /
        W_rect(RT_Y1 - RT_Y0, RT_X1 - RT_X0), PETG_ALLOW)
    row("rear shock top bolt M4 (double shear)", Fs / (2 * math.pi * 3.14 ** 2 / 4), BOLT_ALLOW)
    row("rear shock bottom bolt M3 (double shear)", Fs / (2 * math.pi * 2.4 ** 2 / 4), BOLT_ALLOW)
    # lower links: traction (mu 1) + braking through the eye bolts
    Ft = mass * (1 - front_share) * g * 1.0
    row("lower-link rod-end bolt M3 (2x shear, traction)", Ft / (2 * math.pi * 2.4 ** 2 / 4), BOLT_ALLOW)
    # A-frame rod end: side force (1 g cornering on the rear axle)
    Fy = mass * (1 - front_share) * g * 1.5
    row("A-frame apex M4 stud (side %.0f N, 6 mm lever)" % Fy, Fy * 6.0 / W_round(3.14), BOLT_ALLOW)
    row("A-frame apex clevis ear 12 x %.1f + buttress (side %.0f N)" % (RL_EAR_T, Fy),
        Fy * (RAF_APEX[2] - CH_Z1) / W_rect(12.0, RL_EAR_T), PETG_ALLOW)
    # chassis floor: both front wheels' landing load, the front floor a cantilever off the
    # battery cradle (no credit taken for the parts ahead of the section)
    def W_sec(rects):
        """Section modulus of rectangles (width, z0, z1) about their common horizontal axis."""
        A = sum(b * (z1 - z0) for b, z0, z1 in rects)
        zc = sum(b * (z1 - z0) * (z0 + z1) / 2 for b, z0, z1 in rects) / A
        I = sum(b * (z1 - z0) ** 3 / 12 + b * (z1 - z0) * ((z0 + z1) / 2 - zc) ** 2 for b, z0, z1 in rects)
        return I / max(zc - min(r[1] for r in rects), max(r[2] for r in rects) - zc)
    hw0, hw1 = FLOOR_F_HW[0][1], FLOOR_F_HW[1][1]
    rails = (2 * FF_RAIL_W, FZ, FZ + FF_RAIL_H)
    xf = CRADLE_X1 + FLANGE_T
    for name, x, rects in (
            ("front floor at the flange (%.0f x %.0f + 2 gusset webs)" % (2 * hw0, FLOOR_T), xf,
             [(2 * hw0, FLOOR_Z, FZ), (2 * FF_RAIL_W, FZ, FF_GUSSET_Z[0])]),
            ("front floor between the saddles (%.0f x %.0f + 2 rails %.0f x %.0f)" %
             (2 * hw0, FLOOR_T, FF_RAIL_W, FF_RAIL_H), STRAP_X[0] + STRAP_W, [(2 * hw0, FLOOR_Z, FZ), rails]),
            ("front floor at the lightening hole (%.0f x %.0f + 2 rails)" % (2 * (hw1 - FF_HOLE[2]), FLOOR_T),
             FF_HOLE[0], [(2 * (hw1 - FF_HOLE[2]), FLOOR_Z, FZ), rails])):
        row(name, 2 * Ff * (WB - x) / W_sec(rects), PETG_ALLOW)
    hw = CRADLE_HALF_W
    row("battery cradle at the side-wall windows (floor, walls, tunnel webs)", 2 * Ff * (WB - sum(CR_WINDOWS[0]) / 2) /
        W_sec([(2 * hw, FLOOR_Z, FZ), (6.0, FZ, FZ + 8), (6.0, CRADLE_TOP - 16, CRADLE_TOP - 8),
               (2 * CR_RIB_W, FZ, CR_WEB_Z1)]), PETG_ALLOW)
    # front
    Fsf = Ff / 0.59
    row("front lower arm leg at the shock bridge (%.0f x %.0f)" % (F_LEG_W, F_LEG_H),
        Ff * (F_LO[1] - F_SB[1]) / W_rect(F_LEG_W, F_LEG_H), PETG_ALLOW)
    row("front hinge pin M3 (bending between blocks)", Fsf / 2 * 4.0 / W_round(2.4), BOLT_ALLOW)
    row("front shock top bolt M3 (double shear)", Fsf / (2 * math.pi * 2.4 ** 2 / 4), BOLT_ALLOW)
    row("front shock bottom bolt M3 12.9 (single shear, %.1f mm lever)" % FSH_SEAT,
        Fsf * FSH_SEAT / W_round(RE_BOLT_CORE), BOLT129_ALLOW)
    # the bridge holds that bolt along its hole up to the nyloc's slot; taken unclamped (the bolt
    # rocks in the hole, the bearing pressure falls off linearly along it), the hole's rear end
    # bears the most
    L = fsh_nut_x() - (F_SB[0] + FSH_SEAT)
    row("front shock bridge: bolt bearing at the rear of its %.1f mm hole" % L,
        Fsf / L * (1.0 + 6.0 * (FSH_SEAT + L / 2) / L) / 3.0, PETG_ALLOW)
    row("front shock hoop crossbar", Fsf * (F_ST[1] - 9.0) / (2 * W_rect(HOOP_PLATE_T, HOOP_Z[1] - HOOP_Z[0])), PETG_ALLOW)
    # body bar: 15 N on each magnet when the body is pulled off; ends taken as hinged (they are glued)
    A1, A2 = BAR_W * BAR_T, BAR_RIB[0] * BAR_RIB[1]
    h = BAR_T + BAR_RIB[1]
    zn = (A1 * BAR_T / 2 + A2 * (BAR_T + BAR_RIB[1] / 2)) / (A1 + A2)
    Ib = (BAR_W * BAR_T ** 3 + BAR_RIB[0] * BAR_RIB[1] ** 3) / 12 + A1 * (zn - BAR_T / 2) ** 2 + A2 * (BAR_T + BAR_RIB[1] / 2 - zn) ** 2
    row("body bar at its magnets (15 N each, pulling the body off)", 15.0 * (BAR_PAD[2] - BAR_MAG[1]) * (h - zn) / Ib, PETG_ALLOW)
    kp_span = sum(F_KP_PLATES[1]) / 2 - sum(F_KP_PLATES[0]) / 2
    Fkp = Ff * (AXLE_Z + (F_W[1] - kp_at(0.0)[1])) / kp_span
    row("kingpin d4: shoulder screw / dowel (shear, %.0f N)" % Fkp, Fkp / (math.pi * 4.0 ** 2 / 4), BOLT_ALLOW)
    depth = F_KP_PLATES[0][1] - (F_LO[2] - 5.5)
    blk = 2 * (4.5 + F_EAR_T)
    row("C-hub lower block at the ears (%.0f x %.1f)" % (blk, depth),
        Ff * (kp_at(sum(F_KP_PLATES[0]) / 2)[1] - F_LO[1]) / W_rect(blk, depth), PETG_ALLOW)
    row("front axle M5 bolt at the knuckle face (thread, bending)", Ff * (F_W[1] - KNUCKLE_Y1) / W_round(4.1),
        FW_BOLT_ALLOW)
    # steering: servo stall into one arm
    Fst = 1.08e3 / HORN_X
    row("steering arm root %.0f x %.0f (stall %.0f N)" % (F_ARM_W, F_ARM_H, Fst), Fst * F_ARM_L / W_rect(F_ARM_H, F_ARM_W),
        PETG_ALLOW)
    row("tie-rod M3 12.9 screw on the steering arm (single)",
        Fst * (RE_BALL_W / 2 + ARM_RISER + 0.3) / W_round(RE_BOLT_CORE), BOLT129_ALLOW)
    row("tie-rod M3 screw on the yoke (double shear)", Fst / (2 * math.pi * RE_BOLT_CORE ** 2 / 4), BOLT_ALLOW)
    row("yoke web %.0f x %.0f" % (YOKE_WEB_W, YOKE_WEB_T),
        Fst / 2 * (YOKE_TOP[0] - YOKE_BOT[1]) / W_rect(YOKE_WEB_W, YOKE_WEB_T), PETG_ALLOW)
    lever = (HORN_Z[0] + YOKE_TOP[0]) / 2 - (HORN_EYE_Z[0] + HORN_EYE_Z[1]) / 2
    log.append("   servo output shaft side load %.0f N at %.0f mm below the horn (%.0f N mm): "
               "use the metal-gear MG996R and an aluminium horn" % (Fst, lever, Fst * lever))
    return log


# =====================================================================================
# DERIVED GEOMETRY
# =====================================================================================
def servo_case_y():
    a = -SERVO_SIDE * SERVO_SPLINE_END
    b = a + SERVO_SIDE * SERVO_L
    return min(a, b), max(a, b)


def servo_holes():
    y0, y1 = servo_case_y()
    cy = (y0 + y1) / 2
    return [(SPLINE_X + dx, cy + dy) for dx in (-SERVO_HOLE_W / 2, SERVO_HOLE_W / 2)
            for dy in (-SERVO_HOLE_PITCH / 2, SERVO_HOLE_PITCH / 2)]


def sonar_pcb_x():
    return SONAR_X - SONAR_CAN_L


def sonar_pt(p):
    t = math.radians(SONAR_TILT_DEG)
    dx, dz = p[0] - SONAR_X, p[2] - SONAR_Z
    return (SONAR_X + dx * math.cos(t) - dz * math.sin(t), p[1], SONAR_Z + dx * math.sin(t) + dz * math.cos(t))


def sonar_xf(temp):
    m = adsk.core.Matrix3D.create()
    m.setToRotation(math.radians(SONAR_TILT_DEG), V3((0, -1, 0)), P3(SONAR_X, 0, SONAR_Z))
    tbm().transform(temp, m)
    return temp


def sonar_axis(s):
    t = math.radians(SONAR_TILT_DEG)
    return (SONAR_X, s * SONAR_CAN_Y, SONAR_Z), (math.cos(t), 0.0, math.sin(t))


def floor_f_hw(x):
    for xe, hw in FLOOR_F_HW:
        if x <= xe:
            return hw
    return FLOOR_F_HW[-1][1]


FLANGE_BOLTS = [(s * 22.0, z) for s in (-1, 1) for z in (44.0, 72.0)]     # (y, z) along X
TOWER_BOLTS = [(x, s * 17.0) for x in (56.0, 76.0) for s in (-1, 1)]
SPINE_BOLTS = [(x, s * 14.0) for x in (56.0, 76.0) for s in (-1, 1)]
TAIL_BOLTS = [(x, s * 19.0) for x in (-20.0, -10.0) for s in (-1, 1)]     # through the deck into the tail's saddle
SG_BOLTS = [(RT_X0 - 6.0, s * 12.0) for s in (-1, 1)]       # M3 x 20 through the deck and a rib boss into a gusset
BULKHEAD_BOLTS = [(227.0, 15.0), (227.0, -15.0), (286.0, 15.0), (286.0, -15.0), (WB - 8.0, 0.0), (WB + 6.0, 0.0)]
FB_THROUGH = TOWER_BOLTS + BULKHEAD_BOLTS   # floor screws up through the floor brace and the floor (tower:
                                            # M3 x 14 into nuts, bulkhead: M3 x 12 into inserts)


def _fb_rail_y(x):
    return FB_HW[0] + (FB_HW[1] - FB_HW[0]) * (x - FB_X[0]) / (FB_X[1] - FB_X[0])


def _fb_rear_rail_y(x):
    """The brace's rails under the battery cradle: from the tower's feet screws out to the X."""
    return FB_REAR_HW + (FB_HW[0] - FB_REAR_HW) * (x - FB_REAR_X[1]) / (FB_X[0] - FB_REAR_X[1])


# floor brace screws (countersunk M3 x 10 from below into inserts in the rear and front motor saddles,
# and in the battery cradle's middle saddle)
FB_SCREWS = [(FB_X[0], s * 20.0) for s in (-1, 1)] + \
            [(STRAP_X[2] + STRAP_W / 2, s * _fb_rail_y(STRAP_X[2] + STRAP_W / 2)) for s in (-1, 1)]
FB_CRADLE_SCREWS = [(FB_REAR_X[2], s * _fb_rear_rail_y(FB_REAR_X[2])) for s in (-1, 1)]
MAST_BOLTS = [(CRADLE_X1 - CR_FRONT_T / 2, s * 10.0) for s in (-1, 1)]


# =====================================================================================
# PRINTED PARTS
# =====================================================================================
def bat_tri(grow=0.0):
    """Centres ((x, z)) of the stem's 3 arcs, bottom left, bottom right, top, and their radius
    grown by 'grow'."""
    a, R = BAT_TRI
    zb = BAT_BOT + R
    return [(BAT_X - a / 2, zb), (BAT_X + a / 2, zb), (BAT_X, zb + a * math.sqrt(3) / 2)], R + grow


def tri_y(y0, y1, grow=0.0):
    """The stem's section (the hull of its 3 arcs) grown by 'grow', along Y from y0 to y1."""
    cs, r = bat_tri(grow)
    pts = []
    for (i, j), ang in (((0, 1), -90.0), ((1, 2), 30.0), ((2, 0), 150.0)):   # the 3 flats' tangent points
        n = (math.cos(math.radians(ang)), math.sin(math.radians(ang)))
        pts += [(cs[i][0] + r * n[0], cs[i][1] + r * n[1]), (cs[j][0] + r * n[0], cs[j][1] + r * n[1])]
    return U(prism_xz(pts, y0, y1), *[cyl((x, y0, z), (x, y1, z), r) for x, z in cs])


def bat_tops():
    """Top of the stem's ridge, of the collar and of the cap."""
    cs, R = bat_tri()
    return cs[2][1] + R, BAT_BOT + BAT_COLLAR[2] + BAT_COLLAR[1], BAT_BOT + BAT_CAP[2] + BAT_CAP[1]


def oval_c(o):
    """Centre z of an oval (BAT_COLLAR / BAT_CAP)."""
    return BAT_BOT + o[2] + o[1] / 2


def oval_y(o, y0, y1, grow=0.0):
    """An oval (BAT_COLLAR / BAT_CAP) grown by 'grow', along Y from y0 to y1: a polygon of
    BAT_OVAL_N sides round it."""
    a, c, n = o[0] / 2 + grow, o[1] / 2 + grow, BAT_OVAL_N
    k = 1.0 / math.cos(math.pi / n)
    zc = oval_c(o)
    pts = [(BAT_X + k * a * math.cos(2 * math.pi * (i + 0.5) / n), zc + k * c * math.sin(2 * math.pi * (i + 0.5) / n))
           for i in range(n)]
    return prism_xz(pts, y0, y1)


def battery_envelope(grow=0.0, slide=0.0):
    """The battery at home (stem end on the dock's end wall), grown by 'grow' and swept 'slide' to
    the left, where it goes in. Grown, it is open to the top above each section's widest level,
    so the battery lifts straight out: the cradle's cut."""
    g, y0 = grow, BAT_END_Y
    ys, yc, ye = (y0 + d for d in BAT_L)
    out = U(tri_y(y0 - g, ys + slide, g), oval_y(BAT_COLLAR, ys, yc + slide, g), oval_y(BAT_CAP, yc, ye + slide + g, g))
    if g > 0:
        cs, r = bat_tri(g)
        out = U(out, box(cs[0][0] - r, cs[1][0] + r, y0 - g, ys + slide, cs[0][1], BAT_BOT + 120))
        for o, ya, yb in ((BAT_COLLAR, ys, yc + slide), (BAT_CAP, yc, ye + slide + g)):
            out = U(out, box(BAT_X - o[0] / 2 - g, BAT_X + o[0] / 2 + g, ya, yb, oval_c(o), BAT_BOT + 120))
    return out


def dock_pin(s):
    """Contact s (+1: +, on the front flat; -1: -, on the rear one) with the battery home: the
    point on its plate under the acorn nut's tip, and the plate's outward normal."""
    cs, R = bat_tri()
    a = math.radians(30.0 if s > 0 else 150.0)
    n = (math.cos(a), 0.0, math.sin(a))
    c1, c2 = cs[1 if s > 0 else 0], cs[2]
    d = R - BAT_PLATE[1]
    return ((c1[0] + c2[0]) / 2 + d * n[0], BAT_END_Y + DOCK_PIN_Y, (c1[1] + c2[1]) / 2 + d * n[2]), n


def battery_ref():
    """The battery at home, with its 2 contact slots (their floor is the plate)."""
    bat = battery_envelope(0.0)
    for s in (-1, 1):
        p, n = dock_pin(s)
        c = vadd((p[0], BAT_END_Y + BAT_PLATE[3] / 2, p[2]), vmul(n, 2.0))
        bat = D(bat, obox(c, n, (0, 1, 0), 4.0, BAT_PLATE[3] + 2.0, BAT_SLOT_W))
    return bat


def battery_dock():
    """The stem's socket on the cradle's right wall (part of floor_rear): a sleeve round the stem's
    end, DOCK_DEPTH deep, with a lead-in at its mouth and an end wall the stem stops on. Filled
    down onto the right wall, and 45 deg underneath past the wall. A cheek on each upper flat
    holds a contact: a pocket for the acorn nut and its spring, square to the plate, and a 3.4 mm
    hole for the screw. A boss on the end wall takes the clamp's latch screw (insert); + and -
    stand raised on the end wall beside their contacts."""
    y0 = BAT_END_Y
    ym, yw = y0 + DOCK_DEPTH, y0 - DOCK_END_T
    g = DOCK_CLR + DOCK_WALL
    cs, r = bat_tri(g)
    hw = CRADLE_HALF_W
    zf = BAT_BOT - g - 1.0
    parts = [tri_y(yw, ym, g), box(cs[0][0] - r, cs[1][0] + r, yw, ym, zf, cs[0][1])]
    parts.append(prism_yz([(-hw + 0.5, zf - 7.5), (-hw + 0.5, zf + 0.5), (yw, zf + 0.5)],     # 45 deg under
                          cs[0][0] - r, cs[1][0] + r))                                       # the overhang
    for s in (-1, 1):
        p, n = dock_pin(s)
        t0, t1 = 1.0, DOCK_PIN[2]
        parts.append(obox(vadd(p, vmul(n, (t0 + t1) / 2)), n, (0, 1, 0), t1 - t0, DOCK_CHEEK[0], DOCK_CHEEK[1]))
        # polarity on the end wall's outer face: + (2 bars) at the front contact, - at the rear one
        x, z = BAT_X + s * 14.0, BAT_BOT + 20.0
        parts.append(box(x - 3.0, x + 3.0, yw - 0.6, yw + 0.1, z - 0.75, z + 0.75))
        if s > 0:
            parts.append(box(x - 0.75, x + 0.75, yw - 0.6, yw + 0.1, z - 3.0, z + 3.0))
    lx, ly = BC_LATCH_SCREW
    zl = BC_LATCH_Z - 12.0
    parts.append(box(lx - 6.0, lx + 6.0, ly - 4.0, y0 - 1.0, zl, BC_LATCH_Z))
    parts.append(prism_yz([(yw + 0.5, zl - 5.5), (yw + 0.5, zl + 0.5), (ly - 4.0, zl + 0.5)], lx - 6.0, lx + 6.0))
    cuts = [tri_y(y0, ym + 1.0, DOCK_CLR)]
    for i in range(1, 5):
        cuts.append(tri_y(ym - DOCK_LEAD + (i - 1) * DOCK_LEAD / 4, ym + 1.0, DOCK_CLR + i * DOCK_LEAD / 4))
    for s in (-1, 1):
        p, n = dock_pin(s)
        cuts.append(cyl(vadd(p, vmul(n, 1.0)), vadd(p, vmul(n, DOCK_PIN[1])), DOCK_PIN[0]))
        cuts.append(cyl(vadd(p, vmul(n, DOCK_PIN[1] - 0.5)), vadd(p, vmul(n, DOCK_PIN[2] + 0.5)), M3_CLR / 2))
    cuts.append(insert_down(lx, ly, BC_LATCH_Z))
    return D(U(*parts), *cuts)


def dock_contacts():
    """The 2 contacts with the battery home: acorn nut on the plate, spring, M3 x 20 screw, the
    stop nut DOCK_STROKE off the cheek and the ring terminal under the head."""
    out = []
    af, h, dt = ACORN
    nt = M3_NUT_REAL_T
    for s in (-1, 1):
        p, n = dock_pin(s)
        at = lambda t, p=p, n=n: vadd(p, vmul(n, t))
        t = 0.05                                    # the dome's tip
        th = DOCK_HEAD_T
        tn = th - DOCK_TERM_T - nt                  # stop nut
        out.append(U(sph(at(t + af / 2), af / 2), hexprism(at(t + af / 2), at(t + h), af),
                     D(cyl(at(t + h), at(DOCK_PIN[1]), 2.5), cyl(at(t + h - 1), at(DOCK_PIN[1] + 1), 2.0)),
                     cyl(at(th - DOCK_SCREW_L), at(th), 1.5), cyl(at(th), at(th + 3.0), 2.75),
                     hexprism(at(tn), at(tn + nt), M3_NUT_REAL_AF),
                     D(cyl(at(tn + nt), at(th), 3.2), cyl(at(tn + nt - 1), at(th + 1), 1.7))))
    return U(*out)


def part_floor_rear():
    """Rear floor: seat of the rear tower (4 screws up through the floor brace into nuts in the
    tower feet), battery cradle with the driveshaft tunnel underneath, a 6.5 mm front wall for the
    front floor's flange (4 inserts along X) and the sonar mast (2 inserts down). The cradle has a
    web along each tunnel wall (rear wall to front wall, through the saddles, up to under the
    battery), an X of floor ribs in each bay, and 2 inserts from below in the middle saddle for
    the floor brace. The battery clamp's hinge knuckles sit on the left wall's ends. On the right
    wall stands the battery's dock (see battery_dock), with the clamp's latch boss on its end wall.
    The saddles on the right hold the stem round its lower arcs, so it slides straight into the
    dock; on the left, where only the collar and the cap pass, they are shaped to the cap's oval,
    BC_PAD_GAP under it (2 mm foam tape on them, as on the clamp)."""
    x0, x1 = FLOOR_R_X0, CRADLE_X1
    hw = CRADLE_HALF_W
    parts = [box(x0, CRADLE_X0, -FLOOR_R_HW, FLOOR_R_HW, FLOOR_Z, FZ),
             box(CRADLE_X0, x1, -hw, hw, FLOOR_Z, FZ),
             box(CRADLE_X0, CRADLE_X0 + 3, -hw, hw, FZ, CRADLE_TOP),                   # rear wall
             box(x1 - CR_FRONT_T, x1, -hw, hw, FZ, CRADLE_TOP)]                        # front wall
    for s in (-1, 1):
        parts.append(box(CRADLE_X0, x1, s * (hw - 3), s * hw, FZ, CRADLE_TOP - 8))     # side walls
        zs = BAT_BOT + BAT_TRI[1] if s < 0 else oval_c(BAT_CAP)     # (the left ones cut to the cap, below)
        for xa, xb in ((92.0, 98.0), (BAT_X - 4, BAT_X + 4), (134.0, 140.0)):          # saddle ribs
            ya, yb = (TUNNEL_Y[1], hw - 3) if s > 0 else (-hw + 3, TUNNEL_Y[0])
            parts.append(box(xa, xb, ya, yb, FZ, zs))
            if xa == 134.0:             # the front ones are filled up to the front wall (a 2 mm slot before)
                parts.append(box(xb - 1.0, x1 - CR_FRONT_T + 0.1, ya, yb, FZ, CRADLE_TOP))
                if s < 0:               # and on to the dock's corner, over the side wall
                    parts.append(box(xb - 1.0, x1 - CR_FRONT_T + 0.1, -hw + 0.5, ya + 0.1, CRADLE_TOP - 8.5, CRADLE_TOP))
        # a web along each tunnel wall from the rear wall to the front wall, through the saddles
        # and as tall as them (up to under the battery), and an X of low floor ribs in each bay
        # between the saddles (the side-wall windows start above them)
        y_t = TUNNEL_Y[1] if s > 0 else TUNNEL_Y[0]
        parts.append(box(CRADLE_X0 + 3, x1 - CR_FRONT_T, y_t, y_t + s * CR_RIB_W, FZ, CR_WEB_Z1))
        y_in, y_out = y_t + s * CR_RIB_W, s * (hw - 3)
        zc = FZ + CR_RIB_H / 2
        for xa, xb in ((98.0, BAT_X - 4), (BAT_X + 4, 134.0)):
            parts.append(bar((xa, y_in, zc), (xb, y_out, zc), CR_RIB_W, CR_RIB_H))
            parts.append(bar((xa, y_out, zc), (xb, y_in, zc), CR_RIB_W, CR_RIB_H))
    # battery clamp: hinge knuckles on the left wall's ends (on the rear wall and on the front wall,
    # where the front brace's foot is bolted down), each on a gusset down the wall's outer face
    hy, hz = BC_HINGE
    kr = BC_KNUCKLE_R
    for xa, xb in BC_FLOOR_KNUCKLES:
        parts.append(cyl((xa, hy, hz), (xb, hy, hz), kr))
        zg = hz - (hy + kr - hw) * math.tan(math.radians(60.0))
        parts.append(prism_yz([(hw - 2.9, zg), (hw - 2.9, hz), (hy + kr, hz), (hw, zg)], xa, xb))
    body = U(*parts)
    cuts = [battery_envelope(grow=0.6, slide=BAT_SLIDE),
            box(CRADLE_X0 - 1, x1 - CR_FRONT_T, TUNNEL_Y[0], TUNNEL_Y[1], FZ, TUNNEL_Z1),   # tunnel
            box(CRADLE_X0 - 1, CRADLE_X0 + 4, TUNNEL_Y[0], TUNNEL_Y[1], FZ, TUNNEL_Z1),
            hole_x(MOTOR_Y, MOTOR_Z, x1 - CR_FRONT_T - 1, x1 + 1, 2 * 7.5),                     # coupler
            box(CRADLE_X0 + 3, x1 - CR_FRONT_T, BAT_END_Y + BAT_L[0] - BAT_LATCH, TUNNEL_Y[0] + 0.1,   # room for
                BAT_BOT - 0.6, CRADLE_TOP + 40),                                                   # the latch tabs
            # left saddles: shaped to the cap's oval, BC_PAD_GAP under it for 2 mm foam tape (the collar
            # passes inside the cap's outline)
            oval_y(BAT_CAP, TUNNEL_Y[1] - 1.0, hw - 3.0, BC_PAD_GAP),
            box(BAT_X - BAT_CAP[0] / 2 - BC_PAD_GAP, BAT_X + BAT_CAP[0] / 2 + BC_PAD_GAP, TUNNEL_Y[1] - 1.0, hw - 3.0,
                oval_c(BAT_CAP), CRADLE_TOP + 40)]
    # the left saddles' tops are cut flat where the oval leaves less than 2 mm of them: the front one level
    # with the front wall behind it
    ov = lambda x: oval_c(BAT_CAP) - (BAT_CAP[1] / 2 + BC_PAD_GAP) * math.sqrt(
        1.0 - ((x - BAT_X) / (BAT_CAP[0] / 2 + BC_PAD_GAP)) ** 2)
    cuts.append(box(91.0, 99.0, TUNNEL_Y[1] - 1.0, hw - 3.0, ov(94.0), CRADLE_TOP + 40))
    cuts.append(box(133.0, 141.0, TUNNEL_Y[1] - 1.0, hw - 3.0, CRADLE_TOP, CRADLE_TOP + 40))
    # and the rear saddles have a slot, open at the top, in front of each tie bolt: it goes in, and the hex key,
    # through there (the wall is only 5 mm behind the saddles)
    for y, z in TIE_BOLTS:
        cuts.append(box(91.0, 99.0, y - TIE_SLOT_W / 2, y + TIE_SLOT_W / 2, z - TIE_SLOT_W / 2, CRADLE_TOP + 40))
    # battery clamp: hinge pin through the knuckles
    cuts.append(hole_x(hy, hz, BC_FLOOR_KNUCKLES[0][0] - 1, BC_FLOOR_KNUCKLES[1][1] + 1, M3_FIT))
    # the rear tower's lower-link clevises (and the nylocs inside the pillars) reach into the
    # cradle's rear wall
    for s in (-1, 1):
        cuts.append(box(CRADLE_X0 - 0.5, CRADLE_X0 + 3.5, s * (RT_Y0 - 0.5), s * (RLL_CHAS[1] + RLL_GAP[1] / 2 + RL_EAR_T + 0.5),
                        FZ, RLL_CHAS[2] + 13.5))
        cuts.append(box(CRADLE_X0 - 0.5, CRADLE_X0 + 1.5, s * (RT_Y0 - M3_NYLOC_T - 0.5), s * RT_Y0,
                        RLL_CHAS[2] - 4.0, RLL_CHAS[2] + 4.0))
    # rear tower: screws from below (through the floor brace) into the tower feet, and tie bolts from inside
    # the cradle through its rear wall into the tower's front wall (flush, clear of the battery)
    for x, y in TOWER_BOLTS:            # up through the floor brace: its countersinks take the heads
        cuts.append(vhole(x, y, FLOOR_Z - 1, FZ + 1, M3_CLR))
    for x, y in FB_CRADLE_SCREWS:       # floor brace: inserts up into the cradle's middle saddle
        cuts.append(insert_up(x, y, FLOOR_Z))
    xi = CRADLE_X0 + 3
    for y, z in TIE_BOLTS:
        cuts.append(cone((xi + 0.01, y, z), (xi - (M3_CSK_D - M3_CLR) / 2, y, z), M3_CSK_D / 2, M3_CLR / 2))
        cuts.append(hole_x(y, z, CRADLE_X0 - 1, xi, M3_CLR))
    # flange bolts (along X) into inserts in the front wall, sonar mast inserts on top
    for y, z in FLANGE_BOLTS:
        cuts.append(cyl((x1 - CR_FRONT_T - 1.5, y, z), (x1 + 0.5, y, z), M3_INS / 2))    # 1 mm past the screw's tip
    for x, y in MAST_BOLTS:     # 8 deep: the mast's bolts also pass through the front brace's foot
        cuts.append(insert_down(x, y, CRADLE_TOP, 8.0))
    # lightening windows in the side walls
    for s in (-1, 1):
        for xa, xb in CR_WINDOWS:
            cuts.append(box(xa, xb, s * (hw - 4), s * (hw + 1), FZ + 8, CRADLE_TOP - 16))
    return U(D(body, *cuts), battery_dock())


def part_floor_front():
    """Front floor: flange to the battery cradle, 3 motor saddles (a slot in each side for the
    strap bolts' nylocs), seat of the front bulkhead (6 screws up through the floor brace), keel between the
    lower arms, front bumper. Stiffened by a rail on each floor edge (stepping in where the
    floor narrows, on past the bulkhead's rear screws), a solid gusset web from the flange down
    onto each rail and the floor, and an X of ribs on each side of the motor between the
    saddles (trimmed clear of the motor)."""
    x0 = CRADLE_X1
    xf = x0 + FLANGE_T
    hw0, hw1 = FLOOR_F_HW[0][1], FLOOR_F_HW[1][1]
    parts = [box(x0, xf, -hw0, hw0, FZ, CRADLE_TOP)]
    xa = x0
    for xe, hw in FLOOR_F_HW:
        xb = min(xe, FRONT_X1)
        if xb > xa:
            parts.append(box(xa, xb, -hw, hw, FLOOR_Z, FZ))
        xa = xb
    zr = FZ + FF_RAIL_H
    ribs = []           # trimmed clear of the motor
    for s in (-1, 1):
        ya, yb = s * (hw0 - FF_RAIL_W), s * hw0
        parts.append(box(xf, FLOOR_F_HW[0][0], ya, yb, FZ, zr))                             # outer rail
        parts.append(box(FF_RAIL_B_X[0], FF_RAIL_B_X[1], s * (hw1 - FF_RAIL_W), s * hw1, FZ, zr))
        parts.append(box(FF_RAIL_B_X[0], FLOOR_F_HW[0][0], s * (hw1 - FF_RAIL_W), yb, FZ, zr))  # step
        # gusset: a solid web on the rail, fused to the flange and the floor, up to the first
        # saddle (its top edge stays under the strap ears)
        yc = s * (hw0 - FF_RAIL_W / 2)
        p, q = (xf, yc, FF_GUSSET_Z[0]), (STRAP_X[0], yc, FF_GUSSET_Z[1])
        d = vnorm(vsub(q, p))
        n = (-d[2], 0.0, d[0])                                                               # up, off the edge
        slab = bar(vadd(p, vmul(n, 15.0)), vadd(q, vmul(n, 15.0)), FF_RAIL_W + 6, 30.0, up=n, ext=20.0)
        parts.append(D(box(xf, STRAP_X[0], ya, yb, FZ, FF_GUSSET_Z[0]), slab))
        # X of ribs between the saddles, from the rail in under the motor's flank
        zc = FZ + FF_RAIL_H / 2
        y_out, y_in = s * (hw0 - FF_RAIL_W), MOTOR_Y + s * 16.0
        for xa, xb in zip([x + STRAP_W for x in STRAP_X[:-1]], STRAP_X[1:]):
            ribs.append(bar((xa, y_out, zc), (xb, y_in, zc), 3.0, FF_RAIL_H))
            ribs.append(bar((xa, y_in, zc), (xb, y_out, zc), 3.0, FF_RAIL_H))
    parts.append(D(U(*ribs), cyl((STRAP_X[0], MOTOR_Y, MOTOR_Z), (STRAP_X[-1] + STRAP_W, MOTOR_Y, MOTOR_Z),
                                 MOTOR_D / 2 + 1.0)))
    for xs in STRAP_X:
        parts.append(box(xs, xs + STRAP_W, -hw0, hw0, FZ, MOTOR_Z))
    parts.append(rrect_z(FRONT_X1 - BUMPER_T, FRONT_X1, -BUMPER_HW, BUMPER_HW, FLOOR_Z, BUMPER_TOP, BUMPER_R))   # bumper
    xw = FRONT_X1 - BUMPER_T / 2                                           # inside the wall: it has round corners
    for s in (-1, 1):       # its gussets: solid webs, flat on the floor and the wall and filling the corner
        for (xa, za), (xb, zb) in zip(BUMPER_GUSSET[:-1], BUMPER_GUSSET[1:]):
            parts.append(prism_xz([(xw, za), (xa, za), (xb, zb), (xw, zb)], s * BUMPER_GUSSET_Y[0], s * BUMPER_GUSSET_Y[1]))
    body = U(*parts)
    cuts = [cyl((STRAP_X[0] - 1, MOTOR_Y, MOTOR_Z), (STRAP_X[-1] + STRAP_W + 1, MOTOR_Y, MOTOR_Z), MOTOR_D / 2 + 0.25),
            hole_x(MOTOR_Y, MOTOR_Z, x0 - 1, x0 + FLANGE_T + 1, 2 * 7.5)]
    for y, z in FLANGE_BOLTS:
        cuts.append(hole_x(y, z, x0 - 1, x0 + FLANGE_T + 1, M3_CLR))
    # strap bolts: down through each saddle into a nyloc in a slot open to the floor's edge
    w = (M3_NUT_REAL_AF + 0.4) / 2
    zt = MOTOR_Z - STRAP_NUT_Z
    tip = MOTOR_Z + STRAP_CB_Z - STRAP_BOLT_L
    for xs in STRAP_X:
        xc = xs + STRAP_W / 2
        for s in (-1, 1):
            yb = MOTOR_Y + s * STRAP_BOLT_DY
            cuts.append(vhole(xc, yb, tip - 0.5, MOTOR_Z + 0.5, M3_CLR))
            cuts.append(box(xc - w, xc + w, yb - s * w / math.cos(math.pi / 6), s * (hw0 + 1),
                            zt - M3_NYLOC_T - 0.4, zt))
    for x, y in BULKHEAD_BOLTS:
        if (x, y) in FB_THROUGH:        # through the floor brace: its countersink takes the head
            cuts.append(vhole(x, y, FLOOR_Z - 1, FZ + 1, M3_CLR))
        else:
            cuts.append(csk_from_below(x, y, FLOOR_Z, FLOOR_T + 1))
    for x, y in FB_SCREWS:              # floor brace: inserts up into the motor saddles
        cuts.append(insert_up(x, y, FLOOR_Z))
    cuts.append(box(FF_HOLE[0], FF_HOLE[1], -FF_HOLE[2], FF_HOLE[2], FLOOR_Z - 1, FZ + 1))   # lightening
    for s in (-1, 1):                   # openings for the TPU pad's pins, with a lead-in
        y, r = s * F_LA[0], BUMPER_HOLE_D / 2
        cuts += [cyl((FRONT_X1 - BUMPER_T - 1, y, F_LA[1]), (FRONT_X1 + 1, y, F_LA[1]), r),
                 cone((FRONT_X1 - 0.8, y, F_LA[1]), (FRONT_X1 + 0.01, y, F_LA[1]), r, r + 0.81)]
    z, tw, dp = BUMPER_TOP_HOLE         # and the top one, with a pocket behind it for the pin's head
    cuts += [cyl((FRONT_X1 - BUMPER_T - 1, 0, z), (FRONT_X1 + 1, 0, z), r),
             cone((FRONT_X1 - 0.8, 0, z), (FRONT_X1 + 0.01, 0, z), r, r + 0.81),
             cyl((FRONT_X1 - BUMPER_T - 1, 0, z), (FRONT_X1 - tw, 0, z), dp / 2)]
    for xa, xb in F_LA_BUSH:      # 0.6 mm reliefs: the arm legs' corners pass here at full droop
        cuts.append(box(xa - 0.5, xb + 0.5, -11.0, 11.0, FZ - 0.6, FZ + 1))
    return D(body, *cuts)


def part_bumper_pad():
    """Soft pad on the front bumper (TPU): BPAD_T thick, with a lip round the bumper's top and ends that
    locates it. 3 pins push through the bumper's openings, 2 low down and 1 in the middle near the top.
    Each is split, so its wider head squeezes through and springs open behind the wall (the top one in a
    pocket in the wall, clear of the yoke); the head's 45 deg shoulder lets it pull out again. The pad
    prints on its front face, pins up, without supports."""
    xw, xr = FRONT_X1, FRONT_X1 - BUMPER_T                   # the bumper's front and rear faces
    hw, z0, z1 = BUMPER_HW + BPAD_FIT + BPAD_LIP, FLOOR_Z, BUMPER_TOP + BPAD_FIT + BPAD_LIP
    xf, c = xw + BPAD_T, 2.5
    body = box(xw - BPAD_WRAP, xf, -hw, hw, z0, z1)
    d = 1 / math.sqrt(2)
    zc = (z0 + z1) / 2
    for s in (-1, 1):                   # 45 deg bevels round its front face
        off = c * d + 10.0
        body = D(body, obox((xf - c + off * d, s * (hw - c + off * d), zc), (d, s * d, 0), (-d, s * d, 0), 20.0, 60.0, 80.0),
                 obox((xf - c + off * d, 0, (z1 - c if s > 0 else z0 + c) + s * off * d), (d, 0, s * d), (0, 1, 0), 20.0, 120.0, 60.0))
    body = D(body, rrect_z(xr - 1.0, xw, -BUMPER_HW - BPAD_FIT, BUMPER_HW + BPAD_FIT, z0 - 1.0, BUMPER_TOP + BPAD_FIT,
                           BUMPER_R + BPAD_FIT),
             box(xr, xw, -BUMPER_HW - BPAD_FIT, BUMPER_HW + BPAD_FIT, z0 - 1.0, FZ + BPAD_FIT))     # the floor's square corners
    ds, dh, dt, lh, sl = BPAD_PIN
    rs, rh, rt = ds / 2, dh / 2, dt / 2
    pins, slits = [], []
    z_top, tw, _ = BUMPER_TOP_HOLE
    # (y, z), x of the face the head springs open behind, head length, x where the slit ends
    for y, z, xs, ln, xe in ((-F_LA[0], F_LA[1], xr, lh, xw - 3.0), (F_LA[0], F_LA[1], xr, lh, xw - 3.0),
                             (0.0, z_top, xw - tw, BPAD_TOP_HEAD, xw + 1.0)):
        at = lambda x: (x, y, z)
        x1 = xs - 0.3                                        # the head's shoulder starts just behind that face
        x2 = x1 - (rh - rs)                                  # 45 deg shoulder
        pins += [cyl(at(xw + 0.5), at(x1), rs), cone(at(xw + 0.01), at(xw - 0.8), rs + 0.6, rs),
                 cone(at(x1), at(x2), rs, rh), cyl(at(x2), at(x2 - 0.8), rh), cone(at(x2 - 0.8), at(xs - ln), rh, rt)]
        slits.append(box(xs - ln - 1.0, xe, y - sl / 2, y + sl / 2, z - rh - 1, z + rh + 1))
    return D(U(body, *pins), *slits)


def part_floor_brace():
    """Brace under both floors, FB_T thick, from the rear tower's feet to the front bulkhead's
    front floor screws. A separate part: the floors print on their undersides, so ribs under them
    could not print. From the rear:
    * a plate under the rear tower's feet, which takes the tower's 4 floor screws;
    * under the battery cradle, a rail along each side and an X in each of its two bays, with a
      cross member under the cradle's middle saddle (2 countersunk M3 x 10 up into inserts). It
      crosses the joint between the two floors under the cradle's front wall;
    * under the front floor, the X from the rear motor saddle to the bulkhead's rear floor screws
      (4 countersunk M3 x 10 up into inserts in the rear and front motor saddles);
    * a strip under the keel between the lower arms, on the bulkhead's 2 centre floor screws, to
      a cross member on its 2 front floor screws.
    The tower's 4 floor screws (M3 x 14, into nylocs in its feet) and the bulkhead's 6 (M3 x 12,
    into inserts) go up through it."""
    xp0, xp1, xm = FB_REAR_X
    (xr, xf), (hr, hf) = FB_X, FB_HW
    w, z0, z1 = FB_W, FLOOR_Z - FB_T, FLOOR_Z
    zc = (z0 + z1) / 2
    hp = FB_REAR_HW + w / 2 + 1.0
    hm = _fb_rear_rail_y(xm)
    parts = [box(xp0 - w / 2, xp1 + w / 2, -hp, hp, z0, z1),                                  # plate
             box(xm - w / 2, xm + w / 2, -(hm + w / 2), hm + w / 2, z0, z1),                  # cradle saddle
             box(xr - w / 2, xr + w / 2, -(hr + w / 2), hr + w / 2, z0, z1),
             box(xf - w / 2, xf + w / 2, -(hf + w / 2), hf + w / 2, z0, z1),
             box(xf, FB_FRONT_X, -FB_KEEL_HW, FB_KEEL_HW, z0, z1),                            # keel strip
             box(FB_FRONT_X - w / 2, FB_FRONT_X + w / 2, -(FB_FRONT_HW + w / 2), FB_FRONT_HW + w / 2, z0, z1)]
    nodes = [(xp1, FB_REAR_HW), (xm, hm), (xr, hr), (xf, hf)]
    for s in (-1, 1):
        for (xa, ya), (xb, yb) in zip(nodes[:-1], nodes[1:]):
            parts.append(bar((xa, s * ya, zc), (xb, s * yb, zc), w, FB_T))          # side rail
            parts.append(bar((xa, s * ya, zc), (xb, -s * yb, zc), w, FB_T))         # diagonal
    cuts = [csk_from_below(x, y, z0, FB_T + 1) for x, y in FB_SCREWS + FB_CRADLE_SCREWS + FB_THROUGH]
    return D(U(*parts), *cuts)


def part_battery_clamp():
    """Frame over the battery, hinged along the cradle's left wall: a tube on the M3 x 70 pin
    between floor_rear's two knuckles, an arm up from it at each end of the battery (10 mm along
    the tube, a gusset outside its foot onto the tube, its inner face rounded into the tube, and a
    gusset inside its top corner), a cross bar
    from each arm over to a right rail, a cap rail on the cap's top with a pusher down its end, a
    centre beam on the collar's top and a right rail on the stem's ridge. The beam runs back onto
    the rear tower's lug (M3 x 16 down into an insert); a tongue runs from the right rail over the
    dock onto the boss on its end wall (M3 x 10). Undo those 2 screws and swing it up and over to
    the left; the battery then slides out of the dock and lifts out. 2 magnets in its top, in the cap
    rail and in a pad on the right rail, hold the bar between the body's doors. The pressing faces stand
    BC_PAD_GAP off the battery: 2 mm foam tape on them takes up the battery's tolerance. The
    pusher holds the stem home in the dock, and closing the clamp pushes it home if it isn't."""
    hy, hz = BC_HINGE
    ridge, collar_top, cap_top = bat_tops()
    zr = ridge + BC_PAD_GAP                                 # right rail, on the stem's ridge
    zb = max(ridge, collar_top) + BC_PAD_GAP                # centre beam, on the collar
    zc = cap_top + BC_PAD_GAP                               # cap rail
    zx = max(zb, zc)                                        # cross bars: clear of the collar's and the cap's corners
    (xa, _), (_, xb) = BC_BARS
    xt0 = BC_LUG[0] + 2.5                                   # just ahead of the spine's front edge
    k0, k1 = BC_FLOOR_KNUCKLES[0][1] + 0.5, BC_FLOOR_KNUCKLES[1][0] - 0.5
    lx0, lx1 = BC_LATCH_X
    yp = BAT_END_Y + BAT_L[2] + BC_PAD_GAP                  # pusher face
    px0, px1, pz0, pt = BC_PUSH
    parts = [box(xt0, xb, -BC_BEAM_HW, BC_BEAM_HW, zb, BC_TOP),          # centre beam
             box(xt0, xa, -BC_BEAM_HW, BC_BEAM_HW, RT_TOP, BC_TOP),      # its tongue on the lug
             box(xa, xb, BC_RAIL_L[0], BC_RAIL_L[1], zc, BC_TOP),        # cap rail
             box(px0, px1, yp, yp + pt, pz0, BC_TOP),                    # pusher
             box(xa, xb, BC_RAIL_R[0], BC_RAIL_R[1], zr, BC_TOP),        # right rail
             box(lx0, lx1, BC_LATCH_SCREW[1] - 4.5, BC_RAIL_R[1], BC_LATCH_Z, BC_TOP),   # latch tongue
             cyl((k0, hy, hz), (k1, hy, hz), BC_KNUCKLE_R),             # hinge tube
             box(BAR_MAG[0] - 7.5, BAR_MAG[0] + 7.5, BC_RAIL_R[0], -BAR_MAG[1] + 7.5, BC_TOP - 7.0, BC_TOP)]  # body magnet's pad
    ya, yb = BC_ARM_Y
    gt, gb = BC_ARM_GUSSET
    # each arm's heel: an arc on the arm's inner face (at its lower end, zh) that runs into the tube at (yt, zt)
    yc, dr = ya + BC_HEEL_R, BC_HEEL_R - BC_KNUCKLE_R
    zh = hz + math.sqrt(dr ** 2 - (yc - hy) ** 2)
    yt, zt = hy - (yc - hy) / dr * BC_KNUCKLE_R, hz - (zh - hz) / dr * BC_KNUCKLE_R
    for (x0, x1), (ax0, ax1) in zip(BC_BARS, BC_ARM_X):
        parts.append(box(x0, x1, BC_RAIL_R[0], yb, zx, BC_TOP))                    # cross bar
        parts.append(box(ax0, ax1, ya, yb, zh, BC_TOP))                            # arm
        parts.append(I(cyl((ax0, yc, zh), (ax1, yc, zh), BC_HEEL_R),               # its heel
                       box(ax0 - 1, ax1 + 1, ya - 1, yt + 0.5, zt, zh + 0.1)))
        parts.append(box(ax0, ax1, ya - gt, yb, zx, BC_TOP))                       # corner plate
        parts.append(prism_yz([(ya, zx), (ya - gt, zx), (ya, zx - gt)], ax0, ax1))  # top gusset
        parts.append(prism_yz([(yb, hz), (hy + BC_KNUCKLE_R, hz), (yb, hz + gb)], ax0, ax1))   # foot gusset
    cuts = [hole_x(hy, hz, k0 - 1, k1 + 1, M3_CLR),
            vhole(BC_REAR_SCREW[0], BC_REAR_SCREW[1], RT_TOP, BC_TOP, M3_CLR),
            vhole(BC_REAR_SCREW[0], BC_REAR_SCREW[1], BC_REAR_SEAT, BC_TOP + 1.0, 6.6),     # head's counterbore
            vhole(BC_LATCH_SCREW[0], BC_LATCH_SCREW[1], BC_LATCH_Z, BC_TOP, M3_CLR)]
    for s in (-1, 1):                   # the body bar's magnets: a pocket each, and a seat for the bar's magnet over it
        x, y, zj = BAR_MAG[0], s * BAR_MAG[1], BC_TOP - BAR_SEAT[0]
        cuts += [cyl((x, y, zj - MAGNET_T - 0.2), (x, y, zj + 0.1), MAGNET_D / 2 + 0.15),
                 cone((x, y, zj), (x, y, BC_TOP), BAR_SEAT[1], BAR_SEAT[2])]
    return D(U(*parts), *cuts)


def battery_clamp_bolts():
    """The clamp's hinge pin (M3 x 70 along X, head at the rear, nyloc at the front) and its 2
    screws: M3 x 16 into the rear tower's lug, M3 x 10 into the dock's boss."""
    hy, hz = BC_HINGE
    out = [m3_bolt_x(hy, hz, BC_FLOOR_KNUCKLES[0][0], 1, BC_PIN_L, nut=BC_FLOOR_KNUCKLES[1][1], nut_t=M3_NYLOC_T)]
    for (x, y), L, zh in ((BC_REAR_SCREW, BC_REAR_SCREW_L, BC_REAR_SEAT),
                          (BC_LATCH_SCREW, BC_LATCH_SCREW_L, BC_TOP)):
        out.append(U(cyl((x, y, zh - L), (x, y, zh), 1.5), cyl((x, y, zh), (x, y, zh + 3.0), 2.75)))
    return U(*out)


def part_motor_strap(i):
    """Clamp over the top half of the motor, STRAP_W wide, with a solid block at each side. The
    M3 bolt's head sits in a pocket in the block (open at the top and the outer side, clear of
    the ring), and the bolt goes down into a nyloc in the saddle."""
    xa, xb = STRAP_X[i], STRAP_X[i] + STRAP_W
    r_in, r_out = MOTOR_D / 2 + 0.25, MOTOR_D / 2 + 4.0
    ring = cyl((xa, MOTOR_Y, MOTOR_Z), (xb, MOTOR_Y, MOTOR_Z), r_out)
    ears, cuts = [], [cyl((xa - 1, MOTOR_Y, MOTOR_Z), (xb + 1, MOTOR_Y, MOTOR_Z), r_in),
                      box(xa - 1, xb + 1, MOTOR_Y - 30, MOTOR_Y + 30, MOTOR_Z - 30, MOTOR_Z)]
    xc = (xa + xb) / 2
    for s in (-1, 1):
        ears.append(box(xa, xb, MOTOR_Y + s * STRAP_EAR[0], MOTOR_Y + s * STRAP_EAR[1], MOTOR_Z, MOTOR_Z + STRAP_EAR[2]))
        yb = MOTOR_Y + s * STRAP_BOLT_DY
        cuts.append(vhole(xc, yb, MOTOR_Z - 1, MOTOR_Z + STRAP_EAR[2] + 1, M3_CLR))
        r_cb = (M3_HEAD_D + 0.5) / 2
        cuts.append(vhole(xc, yb, MOTOR_Z + STRAP_CB_Z, MOTOR_Z + STRAP_EAR[2] + 1, 2 * r_cb))
        cuts.append(box(xc - r_cb, xc + r_cb, yb, MOTOR_Y + s * (STRAP_EAR[1] + 1),
                        MOTOR_Z + STRAP_CB_Z, MOTOR_Z + STRAP_EAR[2] + 1))      # pocket open to the side
    return D(U(ring, *ears), *cuts)


def motor_strap_bolts():
    """M3 x 16 socket-head bolts down through the straps into nylocs in the saddles' slots."""
    out = []
    head = MOTOR_Z + STRAP_CB_Z
    nut = MOTOR_Z - STRAP_NUT_Z
    for xs in STRAP_X:
        xc = xs + STRAP_W / 2
        for s in (-1, 1):
            yb = MOTOR_Y + s * STRAP_BOLT_DY
            out.append(U(cyl((xc, yb, head - STRAP_BOLT_L), (xc, yb, head), 1.5),
                         cyl((xc, yb, head), (xc, yb, head + 3.0), 2.75),
                         hexprism((xc, yb, nut), (xc, yb, nut - M3_NYLOC_T), M3_NUT_REAL_AF)))
    return U(*out)


def part_rear_housing(which):
    """Rear axle housing half ("upper" / "lower"), split on the axle plane. Bearing seats for the
    4 axle bearings (a 1 mm lip at each tube end keeps the outer ones in), cavities for the crown
    gear and the pinion head, bore for the pinion carrier.
    Lower half: box clevises for the lower-link rod ends (M3 bolts along Y from the outside, nut
    in a slot in the inner ear). Upper half: double-shear clevises for the shocks' bottom eyes
    (M3 bolt from outside, nut in a slot open at the top of the inner ear) and the clevis for the
    A-frame rod end (M3 bolt + nyloc), with a wide foot and side buttresses.
    The halves are held by 8 M3 screws from below: round the chamber into inserts in the upper half,
    at the tube ends through both halves into nylocs in hex pockets in the upper half's top. They
    sit in a boss round each chamber screw and in a block at each tube end round both of its
    screws, tied through the tube."""
    zc = CASE_SPLIT_Z
    solid = U(cyl((0, -CASE_END_Y, AXLE_Z), (0, CASE_END_Y, AXLE_Z), TUBE_R),
              rrect_y(0, (CH_Z0 + CH_Z1) / 2, CH_X1 - CH_X0, CH_Z1 - CH_Z0, 5, CH_Y0, CH_Y1))
    for s in (-1, 1):
        g, ly = RLL_GAP[0] / 2, RLL_AXLE[1]
        for ya, yb in ((ly - g - RH_IN_EAR_T, ly - g), (ly + g, ly + g + RL_EAR_T)):
            solid = U(solid, ear_y(RLL_AXLE[0], RLL_AXLE[2], s * ya, s * yb, 6.0, zc, x0=-1.0),
                      box(-1.0, RLL_AXLE[0], s * ya, s * yb, RLL_AXLE[2] - 6.0, RLL_AXLE[2]))   # square behind the bolt
        # web behind the rod-end eye: with the tube above, the clevis is a closed box. It joins both ears down
        # to its bottom edge (they were round behind the bolt too, and its lowest 6 mm hung free)
        solid = U(solid, box(-1.0, RLL_AXLE[0] - RE_EYE_R - 1.0, s * (ly - g), s * (ly + g), RLL_AXLE[2] - 6.0, zc))
        # shock bottom: double-shear clevis on the tube (the eye between two ears, M3 bolt along Y)
        sx, sy, sz = RSH_BOT
        for ya, yb in ((RSH_EAR_Y0, sy - RSH_GAP / 2), (sy + RSH_GAP / 2, sy + RSH_GAP / 2 + RSH_OUT_EAR_T)):
            solid = U(solid, ear_y(sx, sz, s * ya, s * yb, 6.0), box(sx - 6, sx + 6, s * ya, s * yb, zc, sz))
        # one block at the tube end round both screws (head pockets below, inserts above), through the tube
        bw, by0, bz0, bz1 = TUBE_BLOCK
        solid = U(solid, box(-bw, bw, s * by0, s * CASE_END_Y, bz0, bz1))
    for x, y in CASE_BOLTS:                 # bosses round the chamber screws' head pockets and inserts
        zt = TUBE_BLOCK[3]                  # over the inserts they taper into the chamber's rounded top edge
        solid = U(solid, cyl((x, y, CH_Z0), (x, y, zt), CASE_BOSS_R),
                  cone((x, y, zt), (x, y, zt + 2.5), CASE_BOSS_R, CASE_BOSS_R - 2.5))
    g = CLEVIS_GAP / 2
    for ya, yb in ((-g - RL_EAR_T, -g), (g, g + RL_EAR_T)):
        solid = U(solid, ear_y(RAF_APEX[0], RAF_APEX[2], RAF_APEX[1] + ya, RAF_APEX[1] + yb, 6.0))
        solid = U(solid, box(RAF_APEX[0] - 6, RAF_APEX[0] + 6, RAF_APEX[1] + ya, RAF_APEX[1] + yb, CH_Z1 - 1, RAF_APEX[2]))
        solid = U(solid, box(RAF_APEX[0] - 9, RAF_APEX[0] + 9, RAF_APEX[1] + ya, RAF_APEX[1] + yb, CH_Z1 - 1, CH_Z1 + 2.5))
    # side buttresses outboard of both apex ears (the sideways load of the axle goes through them)
    for ya, yb in ((-g - RL_EAR_T - 3.0, -g - RL_EAR_T), (g + RL_EAR_T, g + RL_EAR_T + 3.0)):
        solid = U(solid, box(RAF_APEX[0] - 6, RAF_APEX[0] + 6, RAF_APEX[1] + ya, RAF_APEX[1] + yb, CH_Z1 - 1, CH_Z1 + 2.5))
    # pad under the pinion carrier's flange (the chamber's front edges are rounded, and the carrier's
    # inserts sat half in them). Right of the chamber it overhangs: a block behind it ties it to the tube
    pl, phy, phz = CARRIER_PAD
    solid = U(solid, rrect_x(CH_X1 - pl, CH_X1, PINION_Y - phy, PINION_Y + phy, AXLE_Z - phz, AXLE_Z + phz, 3.0),
              box(CH_X1 - 13.0, CH_X1 - pl + 0.5, PINION_Y - phy, CH_Y0 + 0.5, AXLE_Z - phz, AXLE_Z + phz))

    cuts = [cyl((0, -CASE_END_Y - 1, AXLE_Z), (0, CASE_END_Y + 1, AXLE_Z), AXLE_D / 2 + 0.6)]
    for y in AXLE_BRG_Y:                    # the 0.1 mm play goes on the side away from the lip
        a, b = (y - 0.1, y + AXLE_BRG_T) if y > CASE_END_Y / 2 else (y, y + AXLE_BRG_T + 0.1)
        cuts.append(cyl((0, a, AXLE_Z), (0, b, AXLE_Z), AXLE_BRG_D / 2 + 0.05))
    for s in (-1, 1):                       # the lips' holes: they bear on the outer rings only
        cuts.append(cyl((0, s * (CASE_END_Y - AXLE_BRG_LIP - 0.01), AXLE_Z), (0, s * (CASE_END_Y + 1), AXLE_Z), AXLE_LIP_D / 2))
    cuts.append(cyl((0, CROWN_Y - CROWN_T / 2 - 1.5, AXLE_Z), (0, CROWN_Y + CROWN_T / 2 + 1.0, AXLE_Z), CROWN_D / 2 + 1.5))
    cuts.append(cyl((0, CROWN_HUB[0], AXLE_Z), (0, CROWN_HUB[1] + 0.5, AXLE_Z), CROWN_HUB[2] / 2 + 1.0))
    cuts.append(cyl((PINION_TIP_X - 1.5, PINION_Y, AXLE_Z), (CARRIER_X0 + 0.5, PINION_Y, AXLE_Z), 5.0))
    cuts.append(cyl((CARRIER_X0 - 0.5, PINION_Y, AXLE_Z), (CH_X1 + 1, PINION_Y, AXLE_Z), CARRIER_R + 0.2))
    for y, z in CARRIER_SCREWS:             # insert, and room behind it for the screw's tip
        cuts += [cyl((CH_X1 - 6, y, z), (CH_X1 + 0.5, y, z), M3_INS / 2),
                 cyl((CH_X1 - 8, y, z), (CH_X1 - 5.9, y, z), M3_CLR / 2)]
    for s in (-1, 1):
        g, ly = RLL_GAP[0] / 2, RLL_AXLE[1]
        cuts.append(hole_y(RLL_AXLE[0], RLL_AXLE[2], s * (ly - g - RH_IN_EAR_T - 1.0), s * (ly + g + RL_EAR_T + 1.0), M3_FIT))
        # M3 nut slot in the inner ear, open to the front (the nut slides in, the bolt comes from outside)
        ns1 = ly - g - 2.0
        cuts.append(box(RLL_AXLE[0] - 3.5, RLL_AXLE[0] + 12.0, s * (ns1 - M3_NUT_REAL_T - 0.4), s * ns1,
                        RLL_AXLE[2] - (M3_NUT_REAL_AF + 0.4) / 2, RLL_AXLE[2] + (M3_NUT_REAL_AF + 0.4) / 2))
        # shock bottom: bolt hole through both ears, room for the eye in the gap (it dips 0.4 mm
        # into the tube's top), and a slot for the nut in the inner ear, open at the top
        sx, sy, sz = RSH_BOT
        g0, g1 = sy - RSH_GAP / 2, sy + RSH_GAP / 2
        cuts.append(hole_y(sx, sz, s * (RSH_EAR_Y0 + 0.5), s * (g1 + RSH_OUT_EAR_T + 1), M3_FIT))
        cuts.append(cyl((sx, s * (g0 - 0.01), sz), (sx, s * (g1 + 0.01), sz), 5.5))
        nf = g0 - RSH_NUT_IN
        w = (M3_NUT_REAL_AF + 0.4) / 2
        cuts.append(box(sx - w, sx + w, s * (nf - M3_NUT_REAL_T - 0.4), s * nf, sz - 3.4, sz + 8))
    cuts.append(hole_y(RAF_APEX[0], RAF_APEX[2], RAF_APEX[1] - 11, RAF_APEX[1] + 11, RE_BOLT_CLR))
    for x, y in CASE_BOLTS:
        cuts += [vhole(x, y, CH_Z0 - 1, zc, M3_CLR), insert_up(x, y, zc),
                 cyl((x, y, CH_Z0 - 5), (x, y, CH_Z0 + 3), HOUSING_POCKET_R)]    # (and the key's way in past
                                                                                  # the left lower-link ear)
    for x, y in TUBE_BOLTS:                 # through both halves, nyloc in a hex pocket in the block's top
        cuts += [vhole(x, y, TUBE_BLOCK[2] - 1, TUBE_BLOCK[3], M3_CLR),
                 cyl((x, y, TUBE_BLOCK[2] - 1), (x, y, TUBE_HEAD_Z), HOUSING_POCKET_R),
                 hexprism((x, y, TUBE_BLOCK[3] - M3_NYLOC_T), (x, y, TUBE_BLOCK[3] + 1.0), M3_NUT_AF)]
    solid = D(solid, *cuts)
    half = box(-40, 40, -60, 60, zc, 90) if which == "upper" else box(-40, 40, -60, 60, 0, zc)
    return I(solid, half)


def part_pinion_carrier():
    """Pinion carrier: both pinion bearings in one part, spigot in the housing bore, 4 M3 screws
    into inserts in the pad on the chamber's front wall, 32 mm apart across (shim washers under
    the flange set the gear mesh). The rear bearing goes in from behind, the front one from the
    front; both sit against the ledge between them. The 5 mm flange has a pocket in front for
    the driveshaft cup."""
    y, z = PINION_Y, AXLE_Z
    hy, hz = CARRIER_HALF
    body = U(cyl((CARRIER_X0, y, z), (CH_X1, y, z), CARRIER_R),
             rrect_x(CH_X1, CARRIER_X1, y - hy, y + hy, z - hz, z + hz, 3.0))
    cuts = [cyl((CARRIER_X0 - 1, y, z), (PIN_BRG_X[0] + PIN_BRG_T + 0.1, y, z), PIN_BRG_D / 2 + 0.05),
            cyl((PIN_BRG_X[0], y, z), (PIN_BRG_X[1], y, z), PIN_LEDGE_D / 2),
            cyl((PIN_BRG_X[1], y, z), (CARRIER_X1 + 1, y, z), PIN_BRG_D / 2 + 0.05),
            cyl((CARRIER_POCKET[0], y, z), (CARRIER_X1 + 1, y, z), CARRIER_POCKET[1]),
            cyl((0, CROWN_Y - CROWN_T / 2 - 1.5, AXLE_Z), (0, CROWN_Y + CROWN_T / 2 + 1.0, AXLE_Z), CROWN_D / 2 + 1.5)]
    for yy, zz in CARRIER_SCREWS:
        cuts.append(hole_x(yy, zz, CH_X1 - 1, CARRIER_X1 + 1, M3_CLR))
    return D(body, *cuts)


def part_rear_tower():
    """Two pillars + top bar on the rear floor (4 floor screws into nylocs in hex pockets in the
    tops of the feet: a 6 mm insert would break through a 5 mm foot). Carries the A-frame hinge
    pin (bosses on the outer faces), the shock eyes (double shear: pillar + outer ear, M4 bolt,
    nut in a slot in the top bar) and the lower links' rod ends (box clevis: pad on the pillar, outer ear,
    bridges above and below the eye; nyloc on the pillar's inner face). The spine bolts on top.
    A front wall joins the pillars' front ends (a pad on each pillar beside it) and meets the
    battery cradle's rear wall: 4 M3 tie bolts into nuts dropped into slots in its top. Its
    underside is the cradle's tunnel roof, so the driveshaft passes under it.
    At the back, a cross web between the pillars carries 2 triangular gussets under the spine's
    ribs, so the spine's overhang sits on them (an M3 down through each rib into an insert).
    Each pillar has 2 windows, each with a 45 deg diagonal across it."""
    parts = []
    for s in (-1, 1):
        parts.append(box(RT_X0, RT_X1, s * RT_Y0, s * RT_Y1, FZ, RT_TOP))
        parts.append(box(RT_X0, RT_X1, s * 12.0, s * RT_Y0, FZ, FZ + RT_FOOT_T))           # foot
        # shock eye: outer ear + bridges in front and above the eye
        sy = RSH_TOP[1]
        ya, yb = sy + 3.3, sy + 3.3 + RL_EAR_T       # eye 6 wide; spacer tube between it and the pillar
        parts.append(ear_y(RSH_TOP[0], RSH_TOP[2], s * ya, s * yb, 6.0, RT_TOP + 3))
        parts.append(box(RSH_TOP[0] + 6, RSH_TOP[0] + 14, s * RT_Y1, s * yb, RSH_TOP[2] - 8, RT_TOP + 3))
        parts.append(box(RSH_TOP[0] - 6, RSH_TOP[0] + 14, s * RT_Y1, s * yb, RT_TOP, RT_TOP + 3))
        # A-frame hinge: boss round the pin on the pillar's outer face
        parts.append(cyl((RAF_HX, s * (RT_Y1 - 0.5), RAF_HZ), (RAF_HX, s * (RT_Y1 + RAF_BOSS), RAF_HZ), 5.5))
        # lower-link rod end: pad on the pillar (inner ear), outer ear, bridge above the eye
        lx, lz = RLL_CHAS[0], RLL_CHAS[2]
        y_in, y_out = RLL_CHAS[1] - RLL_GAP[1] / 2, RLL_CHAS[1] + RLL_GAP[1] / 2
        zb = FZ                                       # bottom of the clevis box
        parts.append(cyl((lx, s * RT_Y0, lz), (lx, s * RT_Y1, lz), 6.0))
        for ya, yb in ((RT_Y1 - 0.5, y_in), (y_out, y_out + RL_EAR_T)):
            parts.append(ear_y(lx, lz, s * ya, s * yb, 6.0, lz + 13))
            parts.append(box(lx - 6, lx + 6, s * ya, s * yb, zb, lz))
        parts.append(box(lx - 6, lx + 6, s * RT_Y1, s * (y_out + RL_EAR_T), lz + 6.5, lz + 13))   # bridge above the eye
        parts.append(box(lx - 4, lx + 6, s * RT_Y1, s * (y_out + RL_EAR_T), zb, lz - 6.5))        # bridge below it
    parts.append(box(RT_X0 + 2, RT_X1 - 2, -RT_Y1, RT_Y1, RT_TOP_Z0, RT_TOP))                # top bar
    # lug on the top bar's front, over the cradle's rear wall: the battery clamp screws into it
    lx0, lx1, lhw, lz0 = BC_LUG
    parts.append(prism_xz([(lx0, lz0), (lx0, RT_TOP), (lx1, RT_TOP), (lx1, lz0 + (lx1 - lx0))], -lhw, lhw))
    # cross web between the pillars' back edges (under the spine's ribs, which end on the top bar)
    parts.append(box(RT_X0, RT_X0 + SG_WEB_T, -RT_Y0 - 0.5, RT_Y0 + 0.5, SG_Z0, SPINE_RIB_Z0))
    parts.append(box(RT_X0 + 2, RT_X0 + SG_WEB_T, -RT_Y0 - 0.5, RT_Y0 + 0.5, SPINE_RIB_Z0 - 0.5, RT_TOP_Z0 + 0.5))
    for s in (-1, 1):                                                                        # spine gussets
        parts.append(prism_xz([(RT_X0 + 0.5, SPINE_RIB_Z0), (RT_X0 + 0.5, SG_Z0), (RT_X0 - SG_X, SPINE_RIB_Z0)],
                              s * SG_Y[0], s * SG_Y[1]))
    # pads on the pillars' front faces, up against the cradle's rear wall (tie bolts)
    for s in (-1, 1):
        parts.append(box(RT_X1 - 6.0, CRADLE_X0 - TIE_GAP, s * (RT_Y0 - 1.5), s * (RT_Y1 + 1.5),
                         TIE_PAD_Z0, CRADLE_TOP))
    # front wall between the pillars, against the cradle's rear wall: it closes the tower's front
    # into a box. Its underside (the cradle's tunnel roof, over the driveshaft at full bump) bridges
    # the pillars, with a 45 deg gusset at each end down to the pads' bottom.
    zw, xf = TUNNEL_Z1, CRADLE_X0 - TIE_GAP
    parts.append(box(TIE_WALL_X0, xf, -RT_Y0 - 0.5, RT_Y0 + 0.5, zw, CRADLE_TOP))
    for s in (-1, 1):
        g = zw + 0.5 - TIE_PAD_Z0
        parts.append(prism_yz([(s * (RT_Y0 + 0.5), TIE_PAD_Z0), (s * (RT_Y0 + 0.5), zw + 0.5),
                               (s * (RT_Y0 + 0.5 - g), zw + 0.5)], TIE_WALL_X0, xf))
    body = U(*parts)
    cuts = []
    for s in (-1, 1):
        cuts.append(hole_y(RAF_HX, RAF_HZ, s * (RT_Y0 - 1), s * (RT_Y1 + RAF_BOSS + 1), M3_FIT))
        cuts.append(hole_y(RSH_TOP[0], RSH_TOP[2], s * (RT_Y0 - 7), s * (RSH_TOP[1] + 3.3 + RL_EAR_T + 1), M4_FIT))
        # shock-top M4 nut: slot in the top bar, open downwards, against the inside of the pillar
        ns1 = RT_Y0 - 1.0
        cuts.append(box(RSH_TOP[0] - (M4_NUT_REAL_AF + 0.4) / 2, RSH_TOP[0] + (M4_NUT_REAL_AF + 0.4) / 2,
                        s * (ns1 - M4_NUT_REAL_T - 0.4), s * ns1, RT_TOP_Z0 - 1,
                        RSH_TOP[2] + M4_NUT_REAL_AF / math.sqrt(3) + 0.25))
        cuts.append(hole_y(RLL_CHAS[0], RLL_CHAS[2], s * (RT_Y0 - 1), s * (RLL_CHAS[1] + RLL_GAP[1] / 2 + RL_EAR_T + 1), M3_FIT))
        for z0, z1 in RT_WIN_Z:                                                               # windows
            cuts.append(box(RT_WIN_X[0], RT_WIN_X[1], s * (RT_Y0 - 1), s * (RT_Y1 + 0.1), z0, z1))
    # floor screws: up through the floor brace, the floor and the foot into a nyloc in a hex
    # pocket in the foot's top (dropped in from above, so it can't turn)
    zf = FZ + RT_FOOT_T
    for x, y in TOWER_BOLTS:
        cuts.append(vhole(x, y, FZ, zf, M3_CLR))
        cuts.append(hexprism((x, y, zf - M3_NUT_T), (x, y, zf + 1.0), M3_NUT_AF))
    for x, y in SPINE_BOLTS:
        cuts.append(insert_down(x, y, RT_TOP))
    cuts.append(insert_down(BC_REAR_SCREW[0], BC_REAR_SCREW[1], RT_TOP))
    for x, y in SG_BOLTS:
        cuts.append(insert_down(x, y, SPINE_RIB_Z0))
    # tie bolts: through the front wall into an M3 nut dropped into a slot in the wall's top (flats
    # to the sides, so it can't turn; resting on the slot's floor, it sits on the bolt's axis)
    w = (M3_NUT_REAL_AF + 0.4) / 2
    for y, z in TIE_BOLTS:
        cuts.append(hole_x(y, z, TIE_WALL_X0 - 1, CRADLE_X0, M3_CLR))
        cuts.append(box(TIE_NUT_X - M3_NUT_REAL_T - 0.4, TIE_NUT_X, y - w, y + w,
                        z - M3_NUT_REAL_AF / math.sqrt(3) - 0.1, CRADLE_TOP + 1))
    body = D(body, *cuts)
    # a 45 deg diagonal across each window, in the pillar's wall (added after the windows are cut):
    # the lower one from the window's bottom front corner (by the lower-link clevis) up and back,
    # the upper one from its bottom rear corner up and forward. They meet the rail between the
    # windows either side of the A-frame hinge boss, and print without supports.
    (xa, xb), ((l0, l1), (u0, u1)) = RT_WIN_X, RT_WIN_Z
    yc = (RT_Y0 + RT_Y1) / 2
    diags = []
    for s in (-1, 1):
        for (pa, za), (pb, zb) in (((xb, l0), (xb - (l1 - l0), l1)), ((xa, u0), (xa + (u1 - u0), u1))):
            diags.append(bar((pa, s * yc, za), (pb, s * yc, zb), RT_Y1 - RT_Y0, RT_DIAG_W, ext=2.0))
    return U(body, *diags)


def part_a_frame():
    """Upper link: hinge tube on an M3 pin between the tower pillars, M4 rod end at the apex
    (on an M4 bolt used as a stud: head captured in the apex block, jam nut on the rod end)."""
    hx, hz, hy = RAF_HX, RAF_HZ, RAF_HY
    ap = RAF_APEX
    d = vnorm((hx - ap[0], 0.0, hz - ap[2]))
    a0 = RE_BALL_TO_END + M4_NUT_T + 0.5
    c = vadd(ap, vmul(d, a0 + 6.0))
    blk = obox(c, d, (0, 1, 0), 12.0, 12.0, 10.0)
    tube = cyl((hx, -hy, hz), (hx, hy, hz), 4.75)
    arms = []
    for s in (-1, 1):
        arms.append(bar(vadd(c, (0, s * 3.0, 0)), (hx, s * (hy - 4.0), hz), 7.0, 7.0))
    body = U(blk, tube, *arms)
    cuts = [cyl((hx, -hy - 1, hz), (hx, hy + 1, hz), M3_FIT / 2),
            cyl(vadd(ap, vmul(d, a0 - 1)), vadd(ap, vmul(d, a0 + 13)), M4_CLR / 2),
            hexprism(vadd(ap, vmul(d, a0 + 12 - M4_HEAD_T - 0.4)), vadd(ap, vmul(d, a0 + 13)), M4_HEAD_AF)]
    return D(body, *cuts)


def part_rear_spine():
    """Electronics deck over the rear axle: bolted on the rear tower top (4 M3), two ribs
    underneath. Behind the tower the ribs sit on the tower's gussets (an M3 through a boss on
    each rib); the tail's saddle takes the ribs' rear ends (4 M3 through the deck). 10 mm grid
    of M3 holes for the boards."""
    body = U(box(SPINE_X0, SPINE_X1, -SPINE_HW, SPINE_HW, SPINE_Z0, SPINE_Z1),
             *[box(SPINE_X0, RT_X0 + 2, s * SPINE_RIB_Y[0], s * SPINE_RIB_Y[1], SPINE_RIB_Z0, SPINE_Z0)
               for s in (-1, 1)],
             *[cyl((x, y, SPINE_RIB_Z0), (x, y, SPINE_Z0 + 0.5), (SG_Y[1] - SG_Y[0]) / 2) for x, y in SG_BOLTS])
    cuts = [vhole(x, y, SPINE_Z0, SPINE_Z1, M3_CLR) for x, y in SPINE_BOLTS + TAIL_BOLTS]
    cuts += [vhole(x, y, SPINE_RIB_Z0, SPINE_Z1, M3_CLR) for x, y in SG_BOLTS]
    x = SPINE_X0 + 6
    while x < SPINE_X1 - 4:
        y = -SPINE_HW + 4
        while y < SPINE_HW - 3:
            if all(math.hypot(x - bx, y - by) > 5 for bx, by in SPINE_BOLTS + TAIL_BOLTS + SG_BOLTS) and \
                    not (SPINE_RIB_Y[0] - 2 < abs(y) < SPINE_RIB_Y[1] + 2 and x < RT_X0 + 3):
                cuts.append(vhole(x, y, SPINE_Z0, SPINE_Z1, 3.2))
            y += 10.0
        x += 10.0
    return D(body, *cuts)


def _arc_pts(cu, cv, ru, rv, a0, a1):
    """Points along an elliptical arc (centre, radii, start and end angle in deg), every 15 deg or less."""
    n = max(3, int(math.ceil(abs(a1 - a0) / 15.0)))
    return [(cu + ru * math.cos(math.radians(a0 + (a1 - a0) * i / n)),
             cv + rv * math.sin(math.radians(a0 + (a1 - a0) * i / n))) for i in range(n + 1)]


# stroke font for engraved lettering: glyph -> (width, polylines), in units of the cap height,
# (across, up) from the bottom left of the strokes' centre lines. Narrow, like a number plate's.
STROKE_FONT = {
    "M": (0.6, [[(0, 0), (0, 1), (0.3, 0.38), (0.6, 1), (0.6, 0)]]),
    "A": (0.55, [[(0, 0), (0.275, 1), (0.55, 0)], [(0.0935, 0.34), (0.4565, 0.34)]]),
    "R": (0.48, [[(0, 0), (0, 1), (0.24, 1)] + _arc_pts(0.24, 0.75, 0.24, 0.25, 90, -90) + [(0, 0.5)],
                 [(0.22, 0.5), (0.48, 0)]]),
    "I": (0.0, [[(0, 0), (0, 1)]]),
    "U": (0.48, [[(0, 1)] + _arc_pts(0.24, 0.26, 0.24, 0.26, 180, 360) + [(0.48, 1)]]),
    "N": (0.48, [[(0, 0), (0, 1), (0.48, 0), (0.48, 1)]]),
    "D": (0.48, [[(0, 0), (0, 1), (0.16, 1)] + _arc_pts(0.16, 0.68, 0.32, 0.32, 90, 0)
                 + _arc_pts(0.16, 0.32, 0.32, 0.32, 0, -90) + [(0, 0)]]),
    "E": (0.43, [[(0.43, 1), (0, 1), (0, 0), (0.43, 0)], [(0, 0.5), (0.36, 0.5)]]),
    "3": (0.48, [[(0.03, 1), (0.46, 1)] + _arc_pts(0.24, 0.29, 0.24, 0.29, 110, -150)]),
    " ": (0.3, []),
}


def engraving(lines, x0, depth, yc, zc, h, sw, gap, line_gap):
    """Lettering to cut into a face at x = x0 that looks towards -X (read from behind the car, so
    it runs towards -Y): round-ended strokes sw wide and depth deep, cap height h between the
    strokes' centre lines. Each line is centred across; the block of lines on (yc, zc)."""
    pitch = h + sw + line_gap
    strokes = []
    for i, text in enumerate(lines):
        line, u = [], 0.0
        for ch in text:
            w, ss = STROKE_FONT[ch]
            line += [[(u + a * h, b * h) for a, b in s] for s in ss]
            u += w * h + (sw + gap if ss else 0.0)
        uc = (u - sw - gap) / 2
        zb = zc - h / 2 + ((len(lines) - 1) / 2 - i) * pitch           # this line's bottom centre line
        strokes += [[(yc - (a - uc), zb + b) for a, b in s] for s in line]
    xa, xb = x0 - 1.0, x0 + depth
    parts = []
    for pts in strokes:
        for (y0, z0), (y1, z1) in zip(pts, pts[1:]):
            L = math.hypot(y1 - y0, z1 - z0)
            if L > 1e-6:
                parts.append(obox(((xa + xb) / 2, (y0 + y1) / 2, (z0 + z1) / 2), (0, y1 - y0, z1 - z0), (1, 0, 0),
                                  L, xb - xa, sw))
        parts += [cyl((xa, y, z), (xb, y, z), sw / 2) for y, z in pts]
    return U(*parts)


def part_tail():
    """Rear bumper with the body's 2 magnet posts, hung from the spine's rear end. A saddle block
    under the deck takes the spine's 2 ribs in slots and bears on the deck's underside; 4 M3
    come down through the deck into inserts in it. A sloping plate and 2 triangular side webs
    (a channel open underneath) carry the bumper. Clear of the axle housing at full bump.
    The posts stand on the bumper over the webs, their back faces flush with its back face (the
    print bed). Each top follows the engine lid MAGNET_GAP under it, square to the lid, with a
    magnet pocket in it: the second magnet sits on the first and is glued to the lid.
    TAIL_PLATE's lettering is cut into the bumper's back face, centred on it, in 2 lines."""
    bx0, bx1, bhw, bz0, bz1 = TAIL_BUMPER
    sx0, sx1, sz0 = TAIL_SADDLE
    saddle = box(sx0, sx1, -SPINE_HW, SPINE_HW, sz0, SPINE_Z0)
    p, q = (-14.0, 0, SPINE_RIB_Z0 - 2), (bx1 + 2, 0, bz1 - 6)
    # on along its slope into the bumper. Its square end stopped 0.9 mm short and the webs 0.5 mm, so the
    # bumper and its posts were a separate piece
    plate = bar(p, vadd(p, vmul(vsub(q, p), (bx1 - 3.0 - p[0]) / (q[0] - p[0]))), 28.0, 4.0)
    webs = [prism_xz([(sx1, sz0 + 0.5), (bx1 - 1.0, bz0 + 1.0), (bx1 - 1.0, bz1), (sx0, sz0 + 0.5)],
                     s * TAIL_WEB_Y[0], s * TAIL_WEB_Y[1]) for s in (-1, 1)]
    bumper = rrect_z(bx0, bx1, -bhw, bhw, bz0, bz1, 4.0)
    body = U(saddle, plate, *webs, bumper)
    sy, sr, wall = BODY_POST_R_SEC
    rm = MAGNET_D / 2 + 0.15
    posts, cuts = [], []
    for mx, my in BODY_POSTS_R:
        plane = body_underside_plane(mx, my, MAGNET_D / 2 + 2, level=True)   # the nose tips about these magnets
        p0, n = plane_point(mx, my, plane, MAGNET_GAP)
        pb = vsub(p0, vmul(n, MAGNET_T + 0.2))                  # pocket floor: the lid leans back, so the
        x1 = pb[0] + rm * math.sqrt(1 - n[0] ** 2) + wall       # pocket runs forward and down into the post
        yc = (p0[1] + pb[1]) / 2
        post = rrect_z(bx0, x1, yc - sy / 2, yc + sy / 2, bz0, plane[0] + 20, sr)
        chamfer = prism_xz([(bx1, bz0 - 1), (bx1, bz1), (x1 + 1, bz1 + x1 + 1 - bx1), (x1 + 1, bz0 - 1)],
                           yc - sy, yc + sy)                    # 45 deg up from the bumper's front edge
        posts.append(D(post, chamfer, above_plane(mx, my, plane, MAGNET_GAP)))
        cuts.append(cyl(pb, vadd(p0, vmul(n, 1.0)), rm))
    body = U(body, *posts)
    cuts += [box(sx0 - 1, sx1 + 1, s * (SPINE_RIB_Y[0] - 0.2), s * (SPINE_RIB_Y[1] + 0.2),
                 SPINE_RIB_Z0 - 0.2, SPINE_Z0 + 1) for s in (-1, 1)]                    # slots for the ribs
    cuts += [insert_down(x, y, SPINE_Z0) for x, y in TAIL_BOLTS]
    lines, th, tsw, tgap, tlgap, tdepth = TAIL_PLATE
    cuts.append(engraving(lines, bx0, tdepth, 0.0, (bz0 + bz1) / 2, th, tsw, tgap, tlgap))
    return D(body, *cuts)


def part_front_bulkhead():
    """Front bulkhead on the front floor (6 inserts): three hinge blocks for the lower arms'
    M3 pins (the front block tied to the tower by a bridge over the front bushings), the shock
    hoop (eyes in double shear) with the body's magnet posts, the upper-link tower (rod ends in
    double shear, M3 bolt into a nyloc in a slot in the hoop column), and the servo cage."""
    zb = F_LA[1] + 5.5
    parts = []
    for i, (xa, xb) in enumerate(F_HINGE_BLOCKS):
        hw = 9.0 if i == 1 else 11.0      # the arm legs sweep beside the middle block
        parts.append(box(xa, xb, -hw, hw, FZ, zb))
    # bridge over the front bushings, from the upper-link tower to the front block, and a rib down
    # onto the front block (narrow: the yoke's bottom plate passes in front of it at lock)
    parts.append(box(F_UL_IN[0] + CLEVIS_GAP / 2, F_HINGE_BLOCKS[2][0] + 3.0, -9, 9, F_LA[1] + 8.5, F_LA[1] + 12.5))
    parts.append(box(F_HINGE_BLOCKS[2][0], F_HINGE_BLOCKS[2][0] + 5.2, -4, 4, zb - 0.5, F_LA[1] + 12.5))
    # the bridge stands on the middle and front blocks over its full width. It is 3 mm higher than the
    # blocks only for the bushings' swing between them; over the blocks that left two slits, and only
    # the rib tied the bridge to the front block
    parts.append(box(F_UL_IN[0] + CLEVIS_GAP / 2, F_HINGE_BLOCKS[1][1], -9, 9, zb - 0.5, F_LA[1] + 9.0))
    parts.append(box(F_HINGE_BLOCKS[2][0], F_HINGE_BLOCKS[2][0] + 3.0, -9, 9, zb - 0.5, F_LA[1] + 9.0))
    for s in (-1, 1):
        parts.append(box(222.0, F_HINGE_BLOCKS[0][1], s * 10, s * 20, FZ, FZ + 5))      # rear tabs
        parts.append(box(F_HINGE_BLOCKS[2][0] + 4, 292.0, s * 10, s * 20, FZ, FZ + 5))   # front tabs
    # hoop: column + crossbar (two plates with the shock eyes between) + centre block
    parts.append(box(HOOP_X[0], HOOP_X[1], -9, 9, FZ, HOOP_Z[1]))
    for xa, xb in HOOP_PLATES:
        parts.append(rrect_x(xa, xb, -29, 29, HOOP_Z[0], HOOP_Z[1], 4))
    parts.append(box(HOOP_PLATES[0][0], HOOP_PLATES[1][1], -12.5, 12.5, HOOP_Z[0], HOOP_Z[1]))
    # upper-link tower: two plates around the rod-end balls, bridged to the hoop
    ux = F_UL_IN[0]
    g = CLEVIS_GAP / 2
    ul_top = F_UL_IN[2] + 7.0
    for xa, xb in ((HOOP_X[1], ux - g), (ux + g, ux + g + F_EAR_T)):
        parts.append(box(xa, xb, -9, 9, FZ, ul_top))
        parts.append(box(xa, xb, -12, 12, 50.0, ul_top))
    parts.append(box(ux - g, ux + g, -9, 9, FZ, F_UL_IN[2] - RE_EYE_R - 1.5))
    # servo cage: rear wall on the tower, ear shelves, side posts and a top bar
    sx0, sx1 = SPLINE_X - SERVO_W / 2, SPLINE_X + SERVO_W / 2
    sy0, sy1 = servo_case_y()
    # the frame is symmetric about the centre line although the servo case is not
    e1 = max(SERVO_EAR_L + 0.5 - sy0, sy1 + SERVO_EAR_L + 0.5)
    e0 = -e1
    shelf_z0 = SERVO_EAR_Z0 + SERVO_EAR_T + 0.1
    parts.append(box(ux + g, sx0 - 0.5, -12, 12, ul_top - 2, CAGE_TOP))
    parts.append(box(ux + g, sx0 - 0.5, e0, e1, shelf_z0 - 2, CAGE_TOP))   # wide above the C-hubs' bump travel
    # shelves: under both ears, the short side carried on out to its side post
    for ya, yb in ((e0, sy0 - 0.5), (sy1 + 0.5, e1)):
        parts.append(box(sx0 - 0.5, sx1 + 0.5, ya, yb, shelf_z0, shelf_z0 + 5))
    for ya, yb in ((e0, e0 + CAGE_POST_W), (e1 - CAGE_POST_W, e1)):
        parts.append(box(sx0 - 0.5, sx1 + 0.5, ya, yb, shelf_z0, CAGE_TOP))
    parts.append(box(sx0 - 0.5, sx1 + 0.5, e0, e1, SERVO_FACE_Z + SERVO_H + 0.5, CAGE_TOP))
    # the cage is tied back to the shock hoop: two walls and a roof over the upper-link tower
    for s in (-1, 1):
        parts.append(box(HOOP_X[1] - 0.5, ux + g + 0.5, s * 8.5, s * 12.0, ul_top + 3.0, CAGE_TOP))
    parts.append(box(HOOP_X[1] - 0.5, ux + g + 0.5, -12.0, 12.0, CAGE_TOP - 4.0, CAGE_TOP))
    # solid under the roof, from the hoop's top: the front brace's cap bolts into it
    parts.append(box(HOOP_X[1] - 0.5, ux + g, -9.0, 9.0, HOOP_Z[1], CAGE_TOP))
    body = U(*parts)
    cuts = []
    # lower-arm pins (M3 x 60): head counterbored at the rear, nut pocket at the front
    for s in (-1, 1):
        y, z = s * F_LA[0], F_LA[1]
        cuts.append(hole_x(y, z, F_HINGE_BLOCKS[0][0] - 1, F_HINGE_BLOCKS[2][1] + 1, M3_FIT))
        cuts.append(hole_x(y, z, F_HINGE_BLOCKS[0][0] - 1, F_HINGE_BLOCKS[0][0] + 3, M3_HEAD_D + 0.6))
        cuts.append(hexprism((F_HINGE_BLOCKS[2][1] - M3_NUT_T - 0.4, y, z), (F_HINGE_BLOCKS[2][1] + 1, y, z), M3_NUT_AF))
    # room for the arm bushings (+ swing) between the blocks
    for xa, xb in F_LA_BUSH:
        cuts.append(box(xa - 0.3, xb + 0.3, -13.5, 13.5, FZ - 1, F_LA[1] + 8.0))
    # motor front shaft through the hoop column
    cuts.append(hole_x(MOTOR_Y, MOTOR_Z, HOOP_X[0] - 1, HOOP_X[1] + 1, 6.0))
    # shock eyes (M3 along X) and the body posts
    for s in (-1, 1):
        cuts.append(box(HOOP_X[0] + 3.5, HOOP_X[1] - 3.5, s * 13.0, s * 30.0, HOOP_Z[0] - 1, HOOP_Z[1] + 1))
        cuts.append(hole_x(s * F_ST[1], F_ST[2], HOOP_PLATES[0][0] - 1, HOOP_PLATES[1][1] + 1, M3_FIT))
    # upper-link rod ends: gap + M3 bolt from the front into a nyloc in the hoop column
    cuts.append(box(ux - g, ux + g, -12.5, 12.5, F_UL_IN[2] - RE_EYE_R - 1.5, ul_top + 1))
    for s in (-1, 1):
        y, z = s * F_UL_IN[1], F_UL_IN[2]
        cuts.append(hole_x(y, z, F_UL_NUT_X - M3_NYLOC_T - 2.5, ux + g + F_EAR_T + 1, RE_BOLT_CLR))
        nz = (M3_NUT_REAL_AF + 0.4) / 2           # slot: the nyloc slides in from the side, flats top and bottom
        cuts.append(box(F_UL_NUT_X - M3_NYLOC_T - 0.4, F_UL_NUT_X, s * (F_UL_IN[1] - 3.4), s * 10.0, z - nz, z + nz))
    # front brace: inserts along X in the back of the hoop
    for y, z in BRACE_BOLTS:
        cuts.append(hole_x(y, z, HOOP_PLATES[0][0] - 0.5, HOOP_PLATES[0][0] + BRACE_BOLT_L - BRACE_PLATE[0] + 0.5, M3_INS))
    for x, y in BRACE_CAP_BOLTS:
        cuts.append(insert_down(x, y, CAGE_TOP))
    # servo ear screws from below into inserts in the shelves
    for hx, hy in servo_holes():
        cuts.append(insert_up(hx, hy, shelf_z0, 5.0))
    # floor screws
    for x, y in BULKHEAD_BOLTS:
        cuts.append(insert_up(x, y, FZ))
    body = D(body, *cuts)
    posts, cuts = front_body_posts()
    return D(U(body, *posts), *cuts)


def front_body_posts():
    """The hood's 2 magnet posts on the shock hoop: (solids, cuts). Each rises from the hoop beside
    the front brace's block, then leans out at 45 deg to a head beside the brace's plate and cap
    (which go in from above). The head's top follows the hood. In it a magnet MAGNET_GAP under the
    hood, and round it a conical seat for the magnet glued to the hood."""
    bx, ay = BODY_POST_F
    sx, sy, sr = BODY_POST_F_SEC
    mx, my = BODY_MAG_F
    hw, hr = BODY_HEAD_F
    rim, r0, r1 = BODY_SEAT_F
    ztop = HOOP_Z[1] + 13.0                       # the post's inner face leans out from here
    zlean = ztop - 14.0 + sy                      # its outer face from here: the lean is 10 mm thick
    solids, cuts = [], []
    for s in (-1, 1):
        plane = body_underside_plane(mx, s * my, hw + 0.4)
        p0, n = plane_point(mx, s * my, plane, MAGNET_GAP)          # where the two magnets meet
        pb = vsub(p0, vmul(n, MAGNET_T + 0.2))                      # pocket floor
        xc, yc, _ = plane_point(mx, s * my, plane, rim)[0]          # the head is centred on the rim (the
        yc = abs(yc)                                                # hood leans, so the pocket does too)
        yi, yo = yc - hw, yc + hw
        zi = ztop + yi - (ay - sy / 2)
        post = D(rrect_z(bx - sx / 2, bx + sx / 2, s * (ay - sy / 2), s * (ay + sy / 2), HOOP_Z[1] - 2, zi, sr),
                 prism_yz([(s * (ay - sy / 2 - 1), ztop - 1), (s * yi, zi), (s * yi, zi + 1),
                           (s * (ay - sy / 2 - 1), zi + 1)], bx - sx, bx + sx))
        z0 = zlean + yi - (ay + sy / 2)                             # the head's lowest point, on the post
        head = rrect_z(xc - hw, xc + hw, s * yi, s * yo, z0, plane[0] + 10, hr)
        under = [prism_yz([(s * (yi - 1), z0 - 1), (s * (yo + 1), z0 + 2 * hw + 1), (s * (yo + 1), z0 - 1)],
                          xc - hw - 1, xc + hw + 1)]                # 45 deg out from the post's outer face
        for d in (-1, 1):                                           # and from its front and back faces
            xf = bx + d * sx / 2
            under.append(prism_xz([(xf - d, z0 - 1), (xf + 4 * d, z0 + 4), (xf + 4 * d, z0 - 1)], s * (yi - 1), s * (yo + 1)))
        solids += [post, D(head, *under, above_plane(mx, s * my, plane, rim))]
        cuts += [cyl(pb, vadd(p0, vmul(n, 0.1)), MAGNET_D / 2 + 0.15),
                 cone(p0, vadd(p0, vmul(n, MAGNET_GAP)), r0, r0 + (r1 - r0) * MAGNET_GAP / (MAGNET_GAP - rim))]
    return solids, cuts


def door_planes(s):
    """The inside of a door (s = 1: left) where the bar's end is glued: planes (x0, z0, a, b, c),
    |y| = a + b (x - x0) + c (z - z0), BAR_GLUE inside the shell. One for the flat part of the
    door, one for the waist rail over it. Sampled with rays, because the mesh has few points there."""
    x1 = BAR_X + BAR_PAD[0]
    near = [t for t in body_map()["tris"]
            if min(t[0], t[3], t[6]) < x1 + 1 and max(t[0], t[3], t[6]) > BAR_X - 1 and
            min(t[2], t[5], t[8]) < 137 and max(t[2], t[5], t[8]) > BAR_PAD[1] - 1 and min(s * t[1], s * t[4], s * t[7]) > 60]

    def inner(x, z):
        best = None
        for ax, ay, az, bx, by, bz, cx, cy, cz in near:
            d = (bz - cz) * (ax - cx) + (cx - bx) * (az - cz)
            if abs(d) < 1e-9:
                continue
            u = ((bz - cz) * (x - cx) + (cx - bx) * (z - cz)) / d
            w = ((cz - az) * (x - cx) + (ax - cx) * (z - cz)) / d
            if u >= 0 and w >= 0 and u + w <= 1:
                y = s * (u * ay + w * by + (1 - u - w) * cy)
                best = y if best is None or y < best else best
        return best
    out = []
    for z0, z1, n in ((BAR_PAD[1], BAR_Z - 2.0, 7), (BAR_Z - 2.0, 136.0, 6)):
        xm, zm = (BAR_X + x1) / 2, (z0 + z1) / 2
        pts = []
        for i in range(6):
            for j in range(n):
                x, z = BAR_X + (x1 - BAR_X) * i / 5 + 0.013, z0 + (z1 - z0) * j / (n - 1) + 0.017
                pts.append((x - xm, z - zm, inner(x, z)))
        a, b, c = _fit_plane(pts)
        a -= max(0.0, max(a + b * dx + c * dz - y for dx, dz, y in pts)) + BAR_GLUE
        out.append((xm, zm, a, b, c))
    return out


def part_body_bar():
    """Bar between the body's doors, just over the battery clamp: BAR_W x BAR_T with a rib along its
    top, a gusseted pad at each end glued to the inside of the door, and 2 bosses under it with
    the magnets that sit in the clamp's. It ties the doors together and holds the middle of the
    body down. Printed on its rear face: every section is drawn along the bar, with no supports."""
    x1, zt = BAR_X + BAR_W, BAR_Z + BAR_T
    pl, pz, py = BAR_PAD
    hb, db = BAR_BOSS
    zj = BC_TOP - BAR_SEAT[0]                          # where the magnets meet
    parts = [box(BAR_X, x1, -84.0, 84.0, BAR_Z, zt),
             box(BAR_X, BAR_X + BAR_RIB[0], -84.0, 84.0, zt - 0.5, zt + BAR_RIB[1])]
    cuts = []
    for s in (-1, 1):
        parts.append(box(BAR_X, BAR_X + pl, s * py, s * 84.0, pz, BAR_Z))                               # pad
        parts.append(prism_yz([(s * (py + 0.5), BAR_Z + 0.5), (s * (py - 12.0), BAR_Z + 0.5),
                               (s * (py + 0.5), BAR_Z - 12.0)], BAR_X, x1))                             # gusset
        parts.append(box(BAR_X, BAR_MAG[0] + hb, s * (BAR_MAG[1] - hb), s * (BAR_MAG[1] + hb), BAR_Z - db, zt))
        cuts.append(cyl((BAR_MAG[0], s * BAR_MAG[1], zj), (BAR_MAG[0], s * BAR_MAG[1], zj + MAGNET_T + 0.2), MAGNET_D / 2 + 0.15))
        for xm, zm, a, b, c in door_planes(s):         # off with all that is outside the door's inside
            n = vnorm((-b, s, -c))
            u = vnorm(vcross((0, 0, 1), n))
            cuts.append(obox(vadd((xm, s * a, zm), vmul(n, 50.0)), u, vcross(n, u), 100.0, 100.0, 100.0))
    return D(U(*parts), *cuts)


def magnet_pairs():
    """Where the body's magnets meet, and the direction up to the body's own: front 2, tail 2, clamp 2."""
    out = []
    for mx, my, r, level in ([(BODY_MAG_F[0], s * BODY_MAG_F[1], BODY_HEAD_F[0] + 0.4, False) for s in (-1, 1)] +
                             [(x, y, MAGNET_D / 2 + 2, True) for x, y in BODY_POSTS_R]):
        out.append(plane_point(mx, my, body_underside_plane(mx, my, r, level), MAGNET_GAP))
    return out + [((BAR_MAG[0], s * BAR_MAG[1], BC_TOP - BAR_SEAT[0]), (0.0, 0.0, 1.0)) for s in (-1, 1)]


def magnets(pairs, up):
    """One magnet of each pair: the body's (up = 1), or the car's under it (-1)."""
    return U(*[cyl(p, vadd(p, vmul(n, up * MAGNET_T)), MAGNET_D / 2) for p, n in pairs])


def fsh_bridge_x1():
    """Front face of the left front leg at the shock bolt's y: where the shock bridge ends."""
    c0x = (F_LA_BUSH[1][0] + F_LA_BUSH[1][1]) / 2
    c1x, c1y = F_LO[0] + 4.3 - 2.5, F_LO[1] - 5.5
    t = (F_SB[1] - F_LA[0]) / (c1y - F_LA[0])
    phi = math.atan2(c0x - c1x, c1y - F_LA[0])
    return c0x + (c1x - c0x) * t + F_LEG_W / 2 / math.cos(phi)


def fsh_nut_x():
    """Bearing face of the shock-bottom bolt's nyloc (the bolt's tip 0.5 mm past the nyloc)."""
    return F_SB[0] - FSH_SEAT + FRONT_BOLTS["front shock bottom"][0] - 0.5 - M3_NYLOC_T


def part_lower_arm(s):
    """Front lower A-arm: two bushings on the hinge pin, legs to the tongue that carries the
    C-hub (M3 pin along X), cross brace, and a bridge from the rear leg to the front leg for the
    shock's bottom eye (M3 bolt from behind through the bridge into a nyloc in a slot open at the
    top, near the front leg's front face)."""
    y = lambda v: s * v
    la_y, la_z = F_LA
    lo = side_pt(F_LO, s)
    parts = [cyl((xa, y(la_y), la_z), (xb, y(la_y), la_z), 4.5) for xa, xb in F_LA_BUSH]
    tx0, tx1 = F_LO[0] - 4.3, F_LO[0] + 4.3
    parts.append(cyl((tx0, lo[1], lo[2]), (tx1, lo[1], lo[2]), 4.5))
    parts.append(box(tx0, tx1, y(F_LO[1] - 8.0), y(F_LO[1]), lo[2] - 4.5, lo[2] + 4.0))
    rear_c = ((F_LA_BUSH[0][0] + F_LA_BUSH[0][1]) / 2, y(la_y), la_z)
    front_c = ((F_LA_BUSH[1][0] + F_LA_BUSH[1][1]) / 2, y(la_y), la_z)
    # legs: 8 mm tall at the bushings (they swing past the bulkhead there at bump), F_LEG_H from
    # halfway out to the tongue, over the shock bridge (the extra height is on top: ground clearance)
    up = (0.0, 0.0, (F_LEG_H - 8.0) / 2)
    legs = ((rear_c, (tx0 + 2.5, y(F_LO[1] - 5.5), lo[2] + 0.5)), (front_c, (tx1 - 2.5, y(F_LO[1] - 5.5), lo[2] + 0.5)))
    for c0, c1 in legs:
        parts.append(bar(c0, c1, F_LEG_W, 8.0))
        parts.append(bar(vadd(vadd(c0, vmul(vsub(c1, c0), 0.5)), up), vadd(c1, up), F_LEG_W, F_LEG_H))
    parts.append(bar((F_LA_BUSH[0][1] + 5.0, y(20.0), 35.0), (F_LA_BUSH[1][0] - 3.5, y(20.0), 35.0), 6.0, 6.0))
    # shock bridge from the rear leg to the front leg's front face (it ends flush with it): the
    # eye sits against its rear face on an M3 bolt from behind
    sb = side_pt(F_SB, s)
    bf, fx = sb[0] + FSH_SEAT, fsh_bridge_x1()
    c0, c1 = legs[1]
    fwd = vnorm(vcross((0.0, 0.0, 1.0), vsub(c1, c0)))
    fwd = fwd if fwd[0] > 0 else vmul(fwd, -1.0)
    ahead = bar(vadd(c0, vmul(fwd, F_LEG_W / 2 + 10.0)), vadd(c1, vmul(fwd, F_LEG_W / 2 + 10.0)), 20.0, 40.0, ext=5.0)
    parts.append(D(U(cyl((bf, sb[1], sb[2]), (fx + 3.0, sb[1], sb[2]), 5.0),
                     box(bf, fx + 3.0, sb[1] - 5.0, sb[1] + 5.0, 32.0, sb[2])), ahead))
    body = U(*parts)
    nf, w = fsh_nut_x(), (M3_NUT_REAL_AF + 0.4) / 2
    cuts = [hole_x(y(la_y), la_z, F_LA_BUSH[0][0] - 1, F_LA_BUSH[1][1] + 1, M3_FIT),
            hole_x(lo[1], lo[2], tx0 - 1, tx1 + 1, M3_FIT),
            hole_x(sb[1], sb[2], bf - 0.5, fx + 3.0, M3_FIT),
            # its nyloc: a slot open at the top, flats to the sides
            box(nf, nf + M3_NYLOC_T + 0.4, sb[1] - w, sb[1] + w, sb[2] - 3.4, sb[2] + 8.0)]
    body = D(body, *cuts)
    # nothing of the arm may reach the centre line between the bushings (the legs' roots end with the
    # bushings, 0.3 mm from the middle hinge block), nor the C-hub's ears
    return D(body, box(F_LA_BUSH[0][1], F_LA_BUSH[1][0], y(-20), y(12.0), 20, 60),
             box(F_LO[0] - 12.0, F_LO[0] - 4.4, y(F_LO[1] - 8.5), y(F_LO[1] + 8.5), 20, 60),
             box(F_LO[0] + 4.4, F_LO[0] + 12.0, y(F_LO[1] - 8.5), y(F_LO[1] + 8.5), 20, 60))


def part_c_hub(s):
    """C-hub: clevis on the arm tongue (M3 pin along X, double shear), lower / upper plates with
    the MR74 kingpin bearings, upper clevis for the rod end of the upper link (M3 along X). The
    back wall joining the plates is 5.5 mm (8 mm at the pad), with a gusset under the upper plate;
    a groove across their tops lets the upper link's rod end tip down at full bump. Below the pin
    the ears are square on the outboard side, down to the deep lower block, so clevis and block
    are one piece. The lower kingpin screw's head sits in a counterbore under the lower plate.
    Round the bearings the plates are spot-faced square to the kingpin, so the knuckle's bosses
    stand 0.5 mm off them all round."""
    y = lambda v: s * v
    lo = side_pt(F_LO, s)
    ex = ((F_LO[0] - 4.5 - F_EAR_T, F_LO[0] - 4.5), (F_LO[0] + 4.5, F_LO[0] + 4.5 + F_EAR_T))
    (pz0, pz1), (qz0, qz1) = F_KP_PLATES
    kl, ku = kp_at((pz0 + pz1) / 2, s), kp_at((qz0 + qz1) / 2, s)
    parts = []
    ear_top = lo[2] + 4.5               # flat-topped pin bosses: the steering arm passes over at full lock
    xw = (F_LO[0] - 8.5, F_LO[0] + 8.5)  # above the pin bosses the C-hub stays 17 mm long (servo at bump)
    w0, w1 = F_CH_WALL
    for xa, xb in ex:
        parts.append(I(cyl((xa, lo[1], lo[2]), (xb, lo[1], lo[2]), 5.5), box(xa, xb, y(35.0), y(50.0), 0, ear_top)))
        parts.append(box(xa, xb, y(36.0), y(48.0), lo[2], ear_top))
        # square below the pin on the outboard side, out to the deep lower block: the round boss left a
        # notch between ear and block. The arm's tongue stays between the ears, so it never reaches the
        # ears' own width there
        parts.append(box(xa, xb, y(F_LO[1]), y(48.0), lo[2] - 5.5, lo[2]))
        parts.append(box(max(xa, xw[0]), min(xb, xw[1]), y(w0), y(w1), ear_top, qz1))       # posts
    parts.append(box(xw[0], xw[1], y(w0), y(w1), 42.0, qz1))                                   # back wall
    # pad on the wall's inner face: above the arm at full droop (its rear leg rises higher behind
    # the tongue), below the upper link at full bump; 45 deg undersides print without support
    pt = 58.5
    for xa, xb, zb in ((xw[0], ex[0][1], 49.0), (ex[0][1], xw[1], 43.5)):
        parts.append(prism_yz([(y(w0), zb), (y(w0 - F_CH_PAD), zb + F_CH_PAD), (y(w0 - F_CH_PAD), pt), (y(w0), pt)],
                              xa, xb))
    k = kp_dir() if s > 0 else mirror_pt(kp_dir())
    # lower plate: its outboard end is round about the kingpin, so the steered rim never meets it
    parts.append(I(U(box(kl[0] - 8.0, kl[0] + 8.0, y(47.5), kl[1], pz0, pz1),
                     cyl(vsub(kl, vmul(k, 3.0)), vadd(kl, vmul(k, 3.0)), KP_PLATE_R)),
                   box(kl[0] - 9, kl[0] + 9, y(47.5), y(65.0), pz0, pz1)))
    parts.append(box(ex[0][0], ex[1][1], y(47.5), kl[1] - s * 1.0, lo[2] - 5.5, pz1))      # deep lower block
    parts.append(rrect_z(ku[0] - 7.5, ku[0] + 6.5, y(36.0), y(56.5), qz0, qz1, 3.0))          # upper plate
    # 3 mm gusset under the upper plate along the wall (the knuckle's top stays below it)
    parts.append(prism_yz([(y(w1), qz0 - 3.0), (y(w1), qz0), (y(w1 + 3.0), qz0)], ku[0] - 7.5, ku[0] + 6.5))
    uo = side_pt(F_UL_OUT, s)
    g = CLEVIS_GAP / 2
    for xa, xb in ((uo[0] - g - F_UL_EAR_T, uo[0] - g), (uo[0] + g, uo[0] + g + F_UL_EAR_T)):
        parts.append(rrect_x(xa, xb, uo[1] - 5.5, uo[1] + 5.5, qz1 - 0.5, uo[2] + 5.5, 4.0))
        parts.append(box(xa, xb, uo[1] - 5.5, uo[1] + 5.5, qz1 - 0.5, uo[2]))     # square foot, full width
    # the upper plate runs on under the front clevis plate: it stood on the plate's front edge by
    # 1.5 mm (the left tie-rod end passes 1.4 mm in front of the extension at worst)
    parts.append(box(ku[0] + 3.5, uo[0] + g + F_UL_EAR_T, uo[1] - 5.5, uo[1] + 5.5, qz0, qz1))
    # and joins that foot to the wall's front end (a 3 mm gap was left between them; nothing passes there)
    parts.append(box(ku[0] + 3.5, xw[1], y(w1 - 1.0), y(F_UL_OUT[1] - 4.5), qz0, qz1))
    # kingpin spot faces (cut below): where the level plate face lies short of the square face, a pad
    # up to it, so the gap to the knuckle's boss is the same all round
    for c, inward in ((kl, 1.0), (ku, -1.0)):
        face = vadd(c, vmul(k, inward * 2.0))
        parts.append(cyl(vsub(face, vmul(k, inward * 1.0)), face, KP_SPOT_R))
    body = U(*parts)
    cuts = [hole_x(lo[1], lo[2], ex[0][0] - 1, ex[1][1] + 1, M3_FIT),
            hole_x(uo[1], uo[2], uo[0] - g - F_UL_EAR_T - 1, uo[0] + g + F_UL_EAR_T + 1, RE_BOLT_CLR)]
    # relief for the arm's rear leg: the C-hub tips inward relative to the arm at droop
    arm = part_lower_arm(s)
    for dz in (FRONT_HEAVE[0] - 2.0, FRONT_HEAVE[0] - 0.5, FRONT_HEAVE[0] + 1.0, FRONT_HEAVE[0] + 2.5):
        p = front_pose(s, dz, 0.0)
        cuts.append(moved(arm, rt_compose(rt_inv(p["ch"]), p["arm"])))
    # groove for the upper link: from about +13 mm of bump its rod-end body tips down across the
    # top of the upper plate and the wall, inboard of the clevis. The link's angle on the C-hub
    # depends only on the arm's: 0.5 mm clearance up to 2 deg past the bump stop
    th1 = front_pose(s, front_travel(s)[1])["theta"] + 2.0
    groove = []
    for i in range(int((th1 - 15.0) / 2.0) + 2):
        ch = front_chub(math.radians(min(15.0 + 2.0 * i, th1)))[1]
        d = vnorm(vsub(rt_apply(rt_inv(ch), F_UL_IN), F_UL_OUT))
        groove.append(cyl(side_pt(vadd(F_UL_OUT, vmul(d, RE_EYE_R - 0.5)), s),
                          side_pt(vadd(F_UL_OUT, vmul(d, RE_BALL_TO_END + 1.0)), s), RE_BODY_R + 0.5))
    cuts.append(I(U(*groove), box(uo[0] - 10, uo[0] + 10, y(15.0), y(F_UL_OUT[1] - 5.5), qz0 - 6.0, qz1 + 1.0)))
    # kingpin: shoulder (d4) through each plate, MR74 bearing pressed in from the knuckle side
    for c, inward in ((kl, 1.0), (ku, -1.0)):
        cuts.append(cyl(vsub(c, vmul(k, 4)), vadd(c, vmul(k, 4)), KP_SHOULDER_D / 2 + 0.3))
        face = vadd(c, vmul(k, inward * 2.0))
        cuts.append(cyl(vsub(face, vmul(k, inward * KP_BRG[2])), vadd(face, vmul(k, inward * 1.0)), KP_BRG[1] / 2 + 0.05))
        # spot face square to the kingpin, flush with the bearing, 0.5 mm wider than the knuckle's boss:
        # the boss ends are square to the kingpin, which leans 7.2 deg, so against the level plate face
        # their rims ran 0.13 mm into it on one side and the gap opened to 1.1 mm on the other
        cuts.append(cyl(face, vadd(face, vmul(k, inward * 1.0)), KP_SPOT_R))
    # counterbore for the lower screw's head (up to 8 mm): the deep lower block reaches to 1 mm
    # from the kingpin axis; its floor is square to the axis, 0.5 mm above the head
    b = kp_at(pz1 + 0.5, s)
    cuts.append(cyl(vsub(b, vmul(k, KP_SCREW[0] + KP_SCREW[2] + 4.0)), vsub(b, vmul(k, KP_SCREW[0] - 0.5)),
                    KP_SCREW[1] / 2 + 0.8))
    return D(body, *cuts)


def part_knuckle(s):
    """Knuckle: turns on the kingpins - a shoulder screw from below into an M3 insert in the lower
    boss, a dowel pressed into the upper boss (a 2.6 mm channel along the kingpin axis lets a
    2 mm punch push it out from below) - steering arm with the tie-rod ball on an M3 screw (nut
    captured underneath). The wheel bolt comes in from the outside through a boss (the spacer to
    the inner wheel bearing) into an M5 nyloc in a pocket on the inner face (flats top and
    bottom: clear of the kingpin holes)."""
    y = lambda v: s * v
    k0, k1 = kp_at(28.0, s), kp_at(66.0, s)
    body = I(box(WB - 8, WB + 8, y(KNUCKLE_Y0), y(KNUCKLE_Y1), KNUCKLE_Z0, KNUCKLE_Z1), cyl(k0, k1, 10.0))
    (pz0, pz1), (qz0, qz1) = F_KP_PLATES
    pin_z0 = qz1 - KP_PIN_TOP - KP_PIN[1] * kp_dir()[2]
    body = U(body, cyl(kp_at(pz1 + 0.5, s), kp_at(KNUCKLE_Z0 + 1, s), 5.0),
             cyl(kp_at(KNUCKLE_Z1 - 1, s), kp_at(qz0 - 0.5, s), 5.0))
    tip = arm_tip(s)
    top = arm_z(s) - RE_BALL_W / 2 - ARM_RISER - 0.3
    zc = top - 4.5
    root = (WB + 5.0, y(53.0), zc)
    # the arm is F_ARM_W wide at the root, where it bends most, and 8 mm at the tip (tie-rod room)
    tz = (tip[0], tip[1], zc)
    arm = U(bar(root, tz, 8.0, F_ARM_H), bar(root, vadd(root, vmul(vsub(tz, root), 0.45)), F_ARM_W, F_ARM_H),
            cyl((tip[0], tip[1], top - 9.0), (tip[0], tip[1], top), 5.0))
    body = U(body, arm)
    cuts = [hole_y(WB, AXLE_Z, y(KNUCKLE_Y0 - 1), y(KNUCKLE_Y1 + 1), M5_CLR),
            hexprism((WB, y(KNUCKLE_Y0 - 1), AXLE_Z), (WB, y(KNUCKLE_Y0 + M5_NYLOC_T + 0.4), AXLE_Z),
                     M5_NYLOC_AF + 0.2, math.pi / 6),
            cyl(kp_at(pz1, s), kp_at(pz1 + 7.0, s), M3_INS / 2),
            cyl(kp_at(pin_z0 - 0.1, s), kp_at(qz0, s), KP_PIN_HOLE / 2),
            cyl(kp_at(pz1 + 6.0, s), kp_at(pin_z0, s), 1.3),
            cyl((tip[0], tip[1], top - 10), (tip[0], tip[1], top + 1), RE_BOLT_CLR / 2),
            hexprism((tip[0], tip[1], top - 10), (tip[0], tip[1], top - 9.0 + M3_NUT_T + 0.4), M3_NUT_AF)]
    body = D(body, *cuts)
    # keep the arm and its rod end inside the rim
    body = D(body, box(WB - 30, WB + 30, y(KNUCKLE_Y1 + 0.01), y(80.0), 0, 90))
    # boss out to the inner wheel bearing's washer (inside the rim's bearing bore)
    boss = U(cone((WB, y(KNUCKLE_Y1 - 0.5), AXLE_Z), (WB, y(KNUCKLE_Y1 + 3.0), AXLE_Z), 7.5, FW_BOSS_R),
             cyl((WB, y(KNUCKLE_Y1 + 2.9), AXLE_Z), (WB, y(FW_BOSS_Y - 0.5), AXLE_Z), FW_BOSS_R),
             cone((WB, y(FW_BOSS_Y - 0.6), AXLE_Z), (WB, y(FW_BOSS_Y), AXLE_Z), FW_BOSS_R, FW_WASHER[1] / 2))
    return U(body, D(boss, hole_y(WB, AXLE_Z, y(KNUCKLE_Y1 - 1), y(FW_BOSS_Y + 1), M5_CLR)))


def part_steering_yoke():
    """Printed yoke under the aluminium disc horn (2 M3 + the spline screw): the M3 screw for both
    tie-rod ends passes through its top and bottom plates (double shear); the web closes the C
    in front of the bolt, where the tie rods never point. Ahead of the horn the top plate is
    YOKE_CROWN thick and wide: it and its corner with the web take the twist from the tie rods,
    which pull below it."""
    hx = SPLINE_X + HORN_X
    t0, t1 = YOKE_TOP
    b0, b1 = YOKE_BOT
    wx0, wx1 = hx + 6.2, hx + 6.2 + YOKE_WEB_T
    top = U(cyl((SPLINE_X, 0, t0), (SPLINE_X, 0, t1), YOKE_HUB_R), box(SPLINE_X, wx1, -6.5, 6.5, t0, t1))
    bot = U(cyl((hx, 0, b0), (hx, 0, b1), 6.5), box(hx, wx1, -6.5, 6.5, b0, b1))
    web = box(wx0, wx1, -YOKE_WEB_W / 2, YOKE_WEB_W / 2, b0, t1)
    # conical bosses (washer seat r 3.9): the tilted rod-end bodies pass close by at full droop / bump
    bosses = U(cone((hx, 0, t0 + 0.5), (hx, 0, t0 - YOKE_BOSS), 5.5, 3.9),
               cone((hx, 0, b1 - 0.5), (hx, 0, b1 + YOKE_BOSS), 5.5, 3.9))
    # crown: the thick top, round the horn's rim. Its front corners are cut at 45 deg where it is wider
    # than the web, so it prints on the web's front face without supports
    c0, c1, hw, r0 = YOKE_CROWN
    crown = D(box(SPLINE_X, wx1, -hw, hw, c0, c1), cyl((SPLINE_X, 0, t1), (SPLINE_X, 0, c1 + 1), r0),
              cyl((hx, 0, t1), (hx, 0, c1 + 1), YOKE_CBORE_R))
    q = YOKE_WEB_W / 2
    xq = SPLINE_X + math.sqrt((HORN_X + 12.5) ** 2 - q * q)     # the rounded front's x at the web's edge
    d = 1 / math.sqrt(2)
    for s in (-1, 1):
        crown = D(crown, obox((xq + 10.0 * d, s * (q + 10.0 * d), (c0 + c1) / 2), (d, s * d, 0), (-d, s * d, 0), 20.0, 40.0, 20.0))
    body = I(U(top, bot, web, bosses, crown), cyl((SPLINE_X, 0, b0 - 1), (SPLINE_X, 0, c1 + 1), HORN_X + 12.5))
    cuts = [vhole(hx, 0, b0, t1, RE_BOLT_CLR), vhole(SPLINE_X, 0, t0, t1, 7.0),
            hexprism((hx, 0, b0 - 1), (hx, 0, b0 + M3_NUT_T + 0.4), M3_NUT_AF)]
    cuts += [vhole(SPLINE_X + dx, 0, t0, t1, M3_CLR) for dx in (-6.5, 6.5)]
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
    for i in range(3):
        piv = max(range(i, 3), key=lambda k: abs(s[k][i]))
        s[i], s[piv] = s[piv], s[i]
        for k in range(3):
            if k != i:
                f = s[k][i] / s[i][i]
                s[k] = [s[k][j] - f * s[i][j] for j in range(4)]
    return tuple(s[i][3] / s[i][i] for i in range(3))


def _shell_column(x0, y0, r, which):
    cells = {}
    for x, y, z in body_map()["level"]:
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


def body_underside_plane(x0, y0, r, level=False):
    """Plane (a, b, c): z = a + b (x - x0) + c (y - y0), under the shell everywhere in the disc.
    It is fitted to the shell before its nose is tipped down (level: that plane), then tipped with
    it: a fit to a few mesh points must not change with the tip."""
    pts = _shell_column(x0, y0, r, "under")
    a, b, c = _fit_plane(pts)
    a -= max(0.0, max(a + b * dx + c * dy - z for dx, dy, z in pts))
    if level:
        return (a, b, c)
    x, _, z = nose_tip(x0, y0, a)
    ct, st = _nose_angle()
    b, c = (b * ct - st) / (ct + b * st), c / (ct + b * st)
    return (z + b * (x0 - x), b, c)


def plane_point(x0, y0, plane, gap):
    a, b, c = plane
    n = vnorm((-b, -c, 1.0))
    return vsub((x0, y0, a), vmul(n, gap)), n


def above_plane(x0, y0, plane, gap, size=200.0):
    p0, n = plane_point(x0, y0, plane, gap)
    u = vnorm(vcross((0, 1, 0), n))
    v = vcross(n, u)
    return obox(vadd(p0, vmul(n, size / 2)), u, v, size, size, size)


def part_sonar_mast():
    """HC-SR04 holder behind the windscreen on two posts from the battery cradle's front wall
    (2 M3 into inserts). The cans push through the plate from behind, the PCB rests on two
    ledges either side of the pin header; the plug hangs free between the posts."""
    px = sonar_pcb_x()
    hw = SONAR_ARM_Y + 6.0
    pw, ph = SONAR_PCB[0], SONAR_PCB[1]
    pz0, pz1 = SONAR_Z - ph / 2 - 2, SONAR_Z + ph / 2 + 1
    head = [box(px, px + 3.0, -hw, hw, pz0, pz1)]
    for s in (-1, 1):
        head.append(box(px - SONAR_PCB[2] - 2.0, px + 1.0, s * 8.0, s * (pw / 2), pz0, SONAR_Z - ph / 2))
    head = U(*head)
    for s in (-1, 1):
        D(head, cyl((px - 1, s * SONAR_CAN_Y, SONAR_Z), (px + 4, s * SONAR_CAN_Y, SONAR_Z), SONAR_CAN_D / 2 + 0.2))
    head = sonar_xf(head)
    bx0, bx1 = CRADLE_X1 - CR_FRONT_T, CRADLE_X1 + FLANGE_T     # the base: on the front wall and the flange
    base = box(bx0, bx1, -hw, hw, CRADLE_TOP, CRADLE_TOP + 4)
    parts = [base, head]
    for s in (-1, 1):
        end = sonar_pt((px + 1.5, s * SONAR_ARM_Y, pz0 + 3))
        parts.append(bar((CRADLE_X1 - 0.5, s * SONAR_ARM_Y, CRADLE_TOP + 2), end, 6.0, 6.0, up=(1, 0, 0), ext=1.0))
    body = U(*parts)
    cuts = [vhole(x, y, CRADLE_TOP, CRADLE_TOP + 4, M3_CLR) for x, y in MAST_BOLTS]
    return D(body, *cuts)


def part_front_brace():
    """Brace from the back of the front shock hoop, over the motor, to the sonar mast's base on
    the battery cradle's front wall. Its foot sits on the mast base and the mast's 2 bolts clamp
    both into the wall's inserts; a lip hangs down in front of the mast base and the floor's
    flange. At the front a plate bears on the hoop's back face (and the column under it), with
    2 M3 bolts along X into inserts in the hoop. With the floor, the hoop column and the cradle
    wall it closes the front of the chassis into a frame."""
    x0, x1 = CRADLE_X1 - CR_FRONT_T, CRADLE_X1 + FLANGE_T       # the mast base
    zf = CRADLE_TOP + 4.0                                        # top of the mast base
    hw = BRACE_FOOT_HW
    t, phw, pz0 = BRACE_PLATE
    xp = HOOP_PLATES[0][0]                                       # the hoop's back face
    parts = [box(x0, x1, -hw, hw, zf, zf + BRACE_FOOT_T),                       # foot
             box(x1, x1 + BRACE_LIP[0], -hw, hw, BRACE_LIP[1], zf + BRACE_FOOT_T),  # lip
             box(xp - t, xp, -phw, phw, pz0, HOOP_Z[1]),                        # front plate
             box(xp, HOOP_X[0], -9.0, 9.0, pz0, HOOP_Z[0])]                     # onto the column
    p = (CRADLE_X1 - 1.5, 0.0, zf + BRACE_FOOT_T + BRACE_H / 2 - 0.5)
    q = (xp - t, 0.0, HOOP_Z[0] + 1.0)
    parts.append(bar(p, q, BRACE_W, BRACE_H, ext=1.0))
    # stiffening web under the bar, as wide as the bar: from the lip, its lower edge BRACE_WEB_GAP
    # over the motor straps, then up to the bottom of the front plate. The bar becomes a deep beam
    zw = MOTOR_Z + MOTOR_D / 2 + 4.0 + BRACE_WEB_GAP              # strap ring: motor radius + 4
    xw0, xw1 = x1 + BRACE_LIP[0] - 0.5, STRAP_X[-1] + STRAP_W + 2.0
    zc = lambda x: p[2] + (q[2] - p[2]) * (x - p[0]) / (q[0] - p[0])     # the bar's centre line
    parts.append(prism_xz([(xw0, zw), (xw1, zw), (q[0], pz0), (q[0], q[2]), (xw0, zc(xw0))],
                          -BRACE_W / 2, BRACE_W / 2))
    # on forward over the suspension's mounts: the plate goes on up past the hoop's top, a block as
    # wide as the bar runs over the hoop between the body posts, and a cap lies on the servo cage's
    # roof over the upper-link tower to the cage's rear wall (2 M3 down into the tower). A gusset
    # from the bar's top edge carries the bar's line up into the cap.
    zt = CAGE_TOP + BRACE_CAP_T
    xc0 = BODY_POST_F[0] + BODY_POST_F_SEC[0] / 2 + 1.0          # just ahead of the body posts
    xc1 = SPLINE_X - SERVO_W / 2 - 0.5                           # the cage's rear wall, front face
    parts += [box(xp - t, xp, -phw, phw, HOOP_Z[1] - 1.0, zt),
              box(xp - 0.5, HOOP_X[1] - 0.5, -BRACE_W / 2, BRACE_W / 2, HOOP_Z[1], zt),
              box(xc0, xc1, -BRACE_CAP_HW, BRACE_CAP_HW, CAGE_TOP, zt)]
    xg = xp - t + 0.5
    parts.append(prism_xz([(BRACE_GUSSET_X, zc(BRACE_GUSSET_X) + BRACE_H / 2 - 0.5), (xg, zt), (xg, zc(xg))],
                          -BRACE_W / 2, BRACE_W / 2))
    body = U(*parts)
    cuts = [vhole(x, y, CRADLE_TOP, zf + BRACE_FOOT_T + 1, M3_CLR) for x, y in MAST_BOLTS]
    for y, z in BRACE_BOLTS:
        cuts.append(hole_x(y, z, xp - t - 1, xp + 1, M3_CLR))
    for x, y in BRACE_CAP_BOLTS:
        cuts.append(vhole(x, y, CAGE_TOP, zt, M3_CLR))
    return D(body, *cuts)


def brace_bolts():
    """The brace's bolts: 2 x M3 x 12 along X into the hoop, 2 x M3 x 10 down through the cap
    into the upper-link tower, and the sonar mast's 2 bolts (M3 x 14) down through the brace's
    foot and the mast base into the cradle wall."""
    out = []
    xh = HOOP_PLATES[0][0] - BRACE_PLATE[0]
    for y, z in BRACE_BOLTS:
        out.append(m3_bolt_x(y, z, xh, 1, BRACE_BOLT_L))
    zt = CAGE_TOP + BRACE_CAP_T
    for x, y in BRACE_CAP_BOLTS:
        out.append(U(cyl((x, y, zt - BRACE_CAP_BOLT_L), (x, y, zt), 1.5), cyl((x, y, zt), (x, y, zt + 3.0), 2.75)))
    zh = CRADLE_TOP + 4.0 + BRACE_FOOT_T
    for x, y in MAST_BOLTS:
        out.append(U(cyl((x, y, zh - MAST_BOLT_L), (x, y, zh), 1.5), cyl((x, y, zh), (x, y, zh + 3.0), 2.75)))
    return U(*out)


def part_tyre():
    """One TPU tyre at the origin, axis along Y, symmetric about y = 0 (the rim's centre ridge)."""
    R, hw, rs = TYRE_OD / 2, TYRE_W / 2, TYRE_SHOULDER_R
    body = U(cyl((0, -hw, 0), (0, hw, 0), R - rs),
             cyl((0, -hw + rs, 0), (0, hw - rs, 0), R),
             torus((0, -hw + rs, 0), (0, 1, 0), R - rs, rs),
             torus((0, hw - rs, 0), (0, 1, 0), R - rs, rs))
    cuts = [cyl((0, -hw - 1, 0), (0, hw + 1, 0), TYRE_BORE_D / 2),
            cyl((0, -RIM_RIDGE_W / 2 - 0.3, 0), (0, RIM_RIDGE_W / 2 + 0.3, 0), RIM_LIP_D / 2 + 0.3)]
    for s in (-1, 1):
        cuts.append(cyl((0, s * RIM_SEAT_W / 2, 0), (0, s * (hw + 1), 0), RIM_LIP_D / 2 + 0.5))
    pitch = 2 * math.pi / TREAD_PITCHES
    rc = R - TREAD_DEPTH + 2.0
    for s in (-1, 1):
        for i in range(TREAD_PITCHES):
            a = i * pitch + (pitch / 2 if s < 0 else 0.0)
            tan = (-math.sin(a), 0.0, math.cos(a))
            y0, y1 = -2.0 * s, s * (hw + 2.0)
            cuts.append(obox((rc * math.cos(a), (y0 + y1) / 2, rc * math.sin(a)), (0, 1, 0), tan,
                             abs(y1 - y0), TREAD_GROOVE_W, 4.0))
    return D(body, *cuts)


def wheel_positions():
    return [("RL", 0.0, REAR_WHEEL_Y), ("RR", 0.0, -REAR_WHEEL_Y),
            ("FL", WB, FRONT_WHEEL_Y), ("FR", WB, -FRONT_WHEEL_Y)]


def tyre_centre_y(yw):
    return yw + math.copysign(RIM_CENTRE_OFF, yw)


RIM_F3D = os.path.join(REPO, "images_rc_car", "rim.f3d")
_RIM = {}


def rim_solid():
    """rim.f3d (its two bodies united, as printed from rim.stl) as a temporary BRep in the rim's
    own coordinates: axis Z, inner hub face at z = +18, outer edge at z = -20. Imported into a
    scratch document that is closed again unsaved."""
    if "b" not in _RIM:
        app = adsk.core.Application.get()
        prev = app.activeDocument
        doc = app.documents.add(adsk.core.DocumentTypes.FusionDesignDocumentType)
        bodies = []
        try:
            d = adsk.fusion.Design.cast(doc.products.itemByProductType("DesignProductType"))
            im = app.importManager
            im.importToTarget(im.createFusionArchiveImportOptions(RIM_F3D), d.rootComponent)

            def walk(c):
                for i in range(c.bRepBodies.count):
                    bodies.append(tbm().copy(c.bRepBodies.item(i)))
                for i in range(c.occurrences.count):
                    walk(c.occurrences.item(i).component)
            walk(d.rootComponent)
        finally:
            doc.close(False)
            if prev:
                prev.activate()
        _RIM["b"] = U(*bodies) if len(bodies) > 1 else bodies[0]
    return tbm().copy(_RIM["b"])


def rim_rear_local():
    """rim.stl with the 5 mm hex socket moved 10 mm deeper (old socket filled, hub 7 mm longer on
    the inside, socket flush with the new hub face, centre screw hole lengthened): on the same
    axle hex the wheel sits 10 mm further out. Rim coordinates (z inward)."""
    z_floor = 5.0 + REAR_RIM_SHIFT
    z_face = z_floor + HEX_L
    body = U(rim_solid(), cyl((0, 0, 4.9), (0, 0, 18.05), 3.4), cyl((0, 0, 17.95), (0, 0, z_face), 13.0))
    return D(body, hexprism((0, 0, z_floor), (0, 0, z_face + 1.0), HEX_AF),
             cyl((0, 0, -5.0), (0, 0, z_floor + 0.1), 1.05))


def rim_front_local():
    """rim.stl for the front wheels: the hex socket and centre hole bored out to 14 mm seats for two
    5x14x5 bearings, one pressed in from each face against a ridge in the middle of the bore, so
    the rim is held on its bearings both ways. The spacer washers between the bearings' inner
    races pass through the ridge's 11 mm hole. The bore sits FRONT_RIM_SHIFT (4.5 mm) further out
    in the rim than it did at first (the outer bearing ends 1 mm inside the hub's outer face), and
    the hub's inner stub is as much shorter, so its face stays 1 mm from the C-hub's lower plate at
    full lock: the wheel sits 4.5 mm further in. Rim coordinates (z inward, z = FRONT_WHEEL_Y - 1 - |y|)."""
    zc = FRONT_WHEEL_Y - 1.0 - (FW_BRGS[0][1] + FW_BRGS[1][0]) / 2     # middle of the gap between them
    z0, z1 = zc - FW_RIDGE_T / 2, zc + FW_RIDGE_T / 2
    return D(rim_solid(), cyl((0, 0, -10.0), (0, 0, z0), FW_BRG_BORE / 2),
             cyl((0, 0, z0 - 0.01), (0, 0, z1 + 0.01), FW_RIDGE_D / 2),
             cyl((0, 0, z1), (0, 0, 19.0), FW_BRG_BORE / 2),
             cyl((0, 0, 18.0 - FRONT_RIM_SHIFT), (0, 0, 19.0), 14.0))


def rim_to_car(temp, x, yw):
    """Place a body in rim coordinates on the wheel at (x, yw): rim z points to the car centre."""
    s = 1.0 if yw > 0 else -1.0
    m = adsk.core.Matrix3D.create()
    m.setWithCoordinateSystem(P3(x, yw - s * 1.0, AXLE_Z), V3((s, 0, 0)), V3((0, 0, 1)), V3((0, -s, 0)))
    tbm().transform(temp, m)
    return temp


def part_rims_front():
    """The two front rims (rim_front.stl: print two)."""
    base = rim_front_local()
    return [(n, rim_to_car(tbm().copy(base), x, yw)) for n, x, yw in wheel_positions() if x > 1.0]


def part_rims_rear():
    """The two rear rims (rim_rear.stl: print two)."""
    base = rim_rear_local()
    return [(n, rim_to_car(tbm().copy(base), x, yw)) for n, x, yw in wheel_positions() if x < 1.0]


def part_tyres():
    """The four tyres on the rims (one STL is exported: print four)."""
    base = part_tyre()
    out = []
    for name, x, yw in wheel_positions():
        t = tbm().copy(base)
        tbm().transform(t, move_m((x, tyre_centre_y(yw), AXLE_Z)))
        out.append((name, t))
    return out


# =====================================================================================
# PURCHASED / REFERENCE PARTS (not printed: for fit, interference, movement and CG)
# =====================================================================================
def rim_envelope(x, yw):
    """Solid stand-in for the rims (hub, spoke dish, barrel) for the movement sweeps and the body
    check. The rear rims (rim_rear.stl) have a hub 7 mm longer inside, the front ones
    (rim_front.stl) 4.5 mm shorter."""
    s = 1 if yw > 0 else -1
    y = lambda v: yw - s * v          # v measured inward from the rim's centre plane
    hub = 19.0 + (REAR_RIM_HUB_EXT if abs(x) < 1.0 else -FRONT_RIM_SHIFT)
    return U(cyl((x, y(hub), AXLE_Z), (x, y(1.0), AXLE_Z), 14.0),
             cyl((x, y(6.6), AXLE_Z), (x, y(-7.5), AXLE_Z), 24.0),
             D(cyl((x, y(18.0), AXLE_Z), (x, y(-19.0), AXLE_Z), 31.0),
               cyl((x, y(19.0), AXLE_Z), (x, y(-20.0), AXLE_Z), 24.0)))


def wheel_temp(x, yw, tread=False):
    yc = tyre_centre_y(yw)
    tyre = D(cyl((x, yc - TYRE_W / 2, AXLE_Z), (x, yc + TYRE_W / 2, AXLE_Z), TYRE_OD / 2),
             cyl((x, yc - TYRE_W / 2 - 1, AXLE_Z), (x, yc + TYRE_W / 2 + 1, AXLE_Z), RIM_SEAT_D / 2))
    return U(tyre, rim_envelope(x, yw))


def ref_rod_end(ball, bolt, toward, length=RE_BALL_TO_END):
    """M4 rod end: ball (on its bolt axis), housing square to the link, threaded body."""
    d = vnorm(vsub(toward, ball))
    b = vnorm(bolt)
    h = vnorm(vsub(b, vmul(d, vdot(b, d))))           # housing axis: bolt made square to the link
    eye = U(cyl(vsub(ball, vmul(b, RE_BALL_W / 2)), vadd(ball, vmul(b, RE_BALL_W / 2)), RE_BALL_R),
            cyl(vsub(ball, vmul(h, RE_HOUSING_T / 2)), vadd(ball, vmul(h, RE_HOUSING_T / 2)), RE_EYE_R))
    eye = D(eye, cyl(vsub(ball, vmul(b, RE_BALL_W)), vadd(ball, vmul(b, RE_BALL_W)), 1.6))     # bore for its bolt
    return U(eye, cyl(vadd(ball, vmul(d, RE_EYE_R - 0.5)), vadd(ball, vmul(d, length)), RE_BODY_R))


def ref_link(a, bolt_a, b, bolt_b):
    """Two rod ends joined by a threaded rod (upper links, tie rods)."""
    L = vlen(vsub(b, a))
    out = U(ref_rod_end(a, bolt_a, b, min(RE_BALL_TO_END, L / 2)), ref_rod_end(b, bolt_b, a, min(RE_BALL_TO_END, L / 2)))
    if L > 2 * RE_BALL_TO_END + 1:
        d = vnorm(vsub(b, a))
        out = U(out, cyl(vadd(a, vmul(d, RE_BALL_TO_END)), vsub(b, vmul(d, RE_BALL_TO_END)), 2.0))
    return out


def ref_blue_rod(axle_pt, chas_pt, bolt=(0, 1, 0)):
    """Lower link ("blue rod"): M4 threaded rod with a rod end at each end (M3 bolts along Y),
    so the link can follow the axle's roll and lateral shift without binding."""
    return ref_link(axle_pt, bolt, chas_pt, (0, 1, 0))


def ref_shock(ball, eye, bolt, d_body, eye_w=6.0, bot_bolt=None, top_hole=3.2, bot_hole=3.2):
    """Shock: body with the eye at the top (bolt axis 'bolt'); at the bottom a ball cup on a stud,
    or with bot_bolt an eye on that bolt axis (its pivot ball lets it follow the bolt)."""
    d = vnorm(vsub(eye, ball))
    L = vlen(vsub(eye, ball))
    body_len = min(42.0, L - 14.0)

    def eye_ring(c, axis, hole):
        b = vnorm(axis)
        return D(cyl(vsub(c, vmul(b, eye_w / 2)), vadd(c, vmul(b, eye_w / 2)), 4.8),
                 cyl(vsub(c, vmul(b, eye_w)), vadd(c, vmul(b, eye_w)), hole / 2))
    bottom = sph(ball, 4.2) if bot_bolt is None else eye_ring(ball, bot_bolt, bot_hole)
    return U(bottom,
             cyl(vadd(ball, vmul(d, 3.0 if bot_bolt is None else 4.0)), vsub(eye, vmul(d, body_len)), 1.6),
             cyl(vsub(eye, vmul(d, body_len)), vsub(eye, vmul(d, 6.5)), d_body / 2),
             eye_ring(eye, bolt, top_hole))


def ref_driveshaft(p0, p1):
    d = vnorm(vsub(p1, p0))
    return U(cyl(p0, p1, 4.5), cyl(p0, vadd(p0, vmul(d, 12)), 6.0), cyl(vsub(p1, vmul(d, 12)), p1, 6.0))


def ref_servo():
    sx0, sx1 = SPLINE_X - SERVO_W / 2, SPLINE_X + SERVO_W / 2
    sy0, sy1 = servo_case_y()
    return U(box(sx0, sx1, sy0, sy1, SERVO_FACE_Z, SERVO_FACE_Z + SERVO_H),
             box(sx0, sx1, sy0 - SERVO_EAR_L, sy1 + SERVO_EAR_L, SERVO_EAR_Z0, SERVO_EAR_Z0 + SERVO_EAR_T),
             cyl((SPLINE_X, 0, HORN_Z[1]), (SPLINE_X, 0, SERVO_FACE_Z), 3.0),
             cyl((SPLINE_X, 0, HORN_Z[0]), (SPLINE_X, 0, HORN_Z[1]), HORN_R))


def front_links(s, pose=None):
    """Upper link and tie rod of side s (built at a pose)."""
    if pose is None:
        uo, tip, H = side_pt(F_UL_OUT, s), arm_tip(s), horn_hole(s)
    else:
        uo, tip, H = pose["UL_OUT"], pose["tip"], pose["H"]
    ul = ref_link(side_pt(F_UL_IN, s), (1, 0, 0), uo, (1, 0, 0))
    tr = ref_link(H, (0, 0, 1), tip, (0, 0, 1))
    return ul, tr


def front_axle_hw(s):
    """One front wheel's M5 bolt, two 5x14x5 bearings, four M5 washers and the nyloc, and the
    knuckle's kingpins (they turn with it): the shoulder screw below, its shoulder butting the
    lower boss, and the dowel pressed into the upper boss (both drawn 0.1 thin)."""
    c = lambda a, b, r: cyl((WB, s * a, AXLE_Z), (WB, s * b, AXLE_Z), r)
    (i0, i1), (o0, o1) = FW_BRGS
    wt, wr = FW_WASHER[2], FW_WASHER[1] / 2
    k = kp_dir() if s > 0 else mirror_pt(kp_dir())
    (pz0, pz1), (qz0, qz1) = F_KP_PLATES
    sh, hd, ht, th = KP_SCREW
    b = kp_at(pz1 + 0.5, s)
    top = kp_at(qz1 - KP_PIN_TOP, s)
    kp = U(cyl(vsub(b, vmul(k, sh)), b, KP_SHOULDER_D / 2 - 0.05), cyl(b, vadd(b, vmul(k, th)), 1.45),
           cyl(vsub(b, vmul(k, sh + ht)), vsub(b, vmul(k, sh)), hd / 2),
           cyl(vsub(top, vmul(k, KP_PIN[1])), top, KP_PIN[0] / 2 - 0.05))
    return U(c(FW_BOLT_END, FW_HEAD_Y, FW_BOLT_D / 2), c(FW_HEAD_Y, FW_HEAD_Y + FW_HEAD_H, FW_HEAD_D / 2),
             c(i0, i1, FW_BRG[1] / 2), c(o0, o1, FW_BRG[1] / 2),
             c(i0 - wt, i0, wr), c(i1, o0, wr), c(o1, o1 + wt, wr),
             hexprism((WB, s * KNUCKLE_Y0, AXLE_Z), (WB, s * (KNUCKLE_Y0 + M5_NYLOC_T), AXLE_Z),
                      M5_NYLOC_AF, math.pi / 6), kp)


def m3_bolt_y(x, z, y_head, sgn, L, nut=None, nut_t=M3_NUT_REAL_T, turn=0.0, d=3.0, head=(5.5, 3.0),
              nut_af=M3_NUT_REAL_AF):
    """Socket-head bolt along Y (M3 unless d / head (diameter, height) / nut_af say otherwise):
    head underside at y_head, shank L towards sgn; nut (bearing face at y = nut) of thickness
    nut_t on the shank."""
    parts = [cyl((x, y_head, z), (x, y_head + sgn * L, z), d / 2),
             cyl((x, y_head - sgn * head[1], z), (x, y_head, z), head[0] / 2)]
    if nut is not None:
        parts.append(hexprism((x, nut, z), (x, nut + sgn * nut_t, z), nut_af, turn))
    return U(*parts)


def m3_bolt_x(y, z, x_head, sgn, L, nut=None, nut_t=M3_NUT_REAL_T, turn=0.0):
    """M3 socket-head bolt along X: head underside at x_head, shank L towards sgn; nut (bearing
    face at x = nut) of thickness nut_t on the shank."""
    parts = [cyl((x_head, y, z), (x_head + sgn * L, y, z), 1.5),
             cyl((x_head - sgn * 3.0, y, z), (x_head, y, z), 2.75)]
    if nut is not None:
        parts.append(hexprism((nut, y, z), (nut + sgn * nut_t, y, z), M3_NUT_REAL_AF, turn))
    return U(*parts)


FRONT_BOLTS = {   # name: (length, nut) - drawn by front_chassis_bolts / front_hub_bolts / front_arm_bolts
    "lower-arm hinge pin": (60.0, "M3 nut in the front block's pocket"),
    "front shock top": (25.0, "M3 nyloc"),
    "front shock bottom": (30.0, "M3 nyloc in the slot at the arm's front leg"),
    "upper link at the bulkhead": (25.0, "M3 nyloc in the slot in the hoop column"),
    "C-hub pin": (25.0, "M3 nyloc"),
    "upper link at the C-hub": (25.0, "M3 nyloc"),
}


def front_chassis_bolts():
    """Bolts on the front bulkhead: lower-arm hinge pins (head in the rear counterbore, nut in the
    front pocket), shock tops (from behind, nyloc in front) and the upper links' inner ends (from
    the front, nyloc in the slot in the hoop column)."""
    ux, g = F_UL_IN[0], CLEVIS_GAP / 2
    out = []
    for s in (-1, 1):
        out.append(m3_bolt_x(s * F_LA[0], F_LA[1], F_HINGE_BLOCKS[0][0] + 3.0, 1, FRONT_BOLTS["lower-arm hinge pin"][0],
                             F_HINGE_BLOCKS[2][1] - M3_NUT_T - 0.4))
        out.append(m3_bolt_x(s * F_ST[1], F_ST[2], HOOP_PLATES[0][0], 1, FRONT_BOLTS["front shock top"][0],
                             HOOP_PLATES[1][1], M3_NYLOC_T))
        out.append(m3_bolt_x(s * F_UL_IN[1], F_UL_IN[2], ux + g + F_EAR_T, -1, FRONT_BOLTS["upper link at the bulkhead"][0],
                             F_UL_NUT_X, M3_NYLOC_T, math.pi / 6))
    return U(*out)


def front_hub_bolts(s):
    """Bolts on the C-hub of side s (they move with it): the pin on the arm tongue and the
    upper link's outer end, both from behind with a nyloc in front; and the two MR74 kingpin
    bearings, flush with the plates' inner faces."""
    lo, uo, g = side_pt(F_LO, s), side_pt(F_UL_OUT, s), CLEVIS_GAP / 2
    k = kp_dir() if s > 0 else mirror_pt(kp_dir())
    brgs = []
    for zc, inward in ((sum(F_KP_PLATES[0]) / 2, 1.0), (sum(F_KP_PLATES[1]) / 2, -1.0)):
        face = vadd(kp_at(zc, s), vmul(k, inward * 2.0))
        p, q = vsub(face, vmul(k, inward * KP_BRG[2])), face
        brgs.append(D(cyl(p, q, KP_BRG[1] / 2), cyl(vsub(p, vmul(k, inward)), vadd(q, vmul(k, inward)), KP_BRG[0] / 2)))
    return U(*brgs, m3_bolt_x(lo[1], lo[2], F_LO[0] - 4.5 - F_EAR_T, 1, FRONT_BOLTS["C-hub pin"][0],
                       F_LO[0] + 4.5 + F_EAR_T, M3_NYLOC_T, math.pi / 6),
             m3_bolt_x(uo[1], uo[2], uo[0] - g - F_UL_EAR_T, 1, FRONT_BOLTS["upper link at the C-hub"][0],
                       uo[0] + g + F_UL_EAR_T, M3_NYLOC_T, math.pi / 6))


def front_arm_bolts(s):
    """Shock-bottom bolt on the lower arm of side s (it moves with the arm): from behind through
    a washer, the eye's pivot ball, a second washer and the bridge into a nyloc in its slot."""
    sb = side_pt(F_SB, s)
    xh, bf = sb[0] - FSH_SEAT, sb[0] + FSH_SEAT
    washer = lambda x0: D(cyl((x0, sb[1], sb[2]), (x0 + 0.5, sb[1], sb[2]), 3.5),
                          cyl((x0 - 1, sb[1], sb[2]), (x0 + 1.5, sb[1], sb[2]), 1.6))
    return U(m3_bolt_x(sb[1], sb[2], xh, 1, FRONT_BOLTS["front shock bottom"][0], fsh_nut_x(), M3_NYLOC_T),
             washer(xh), washer(bf - 0.5))


REAR_BOLTS = {   # name: (length, nut) - drawn by rear_axle_bolts / rear_tower_bolts
    "lower link at the housing": (20.0, "M3 nut in the inner ear's slot"),
    "A-frame apex": (25.0, "M3 nyloc"),
    "lower link at the tower": (30.0, "M3 nyloc inside the pillar"),
    "shock bottom": (20.0, "M3 nut in the inner ear's slot"),
    "shock top": (30.0, "M4 nut in the top bar's slot"),
    "A-frame hinge": (65.0, "M3 nyloc"),
}


def rear_axle_bolts():
    """Bolts on the axle housing (they move with the axle): lower-link rod ends and the shocks'
    bottom eyes (from outside, nut in the inner ear's slot), the A-frame apex rod end (nyloc),
    the 4 tube-end screws (up through both halves into nylocs in the upper half's pockets) and
    the pinion carrier's 4 screws (into inserts in the chamber's pad)."""
    g = CLEVIS_GAP / 2
    out = []
    zn = TUBE_BLOCK[3] - M3_NYLOC_T
    for x, y in TUBE_BOLTS:
        out.append(U(cyl((x, y, TUBE_HEAD_Z - M3_HEAD_T), (x, y, TUBE_HEAD_Z), 2.75),
                     cyl((x, y, TUBE_HEAD_Z), (x, y, TUBE_HEAD_Z + TUBE_BOLT_L), 1.5),
                     hexprism((x, y, zn), (x, y, zn + M3_NYLOC_T), M3_NUT_REAL_AF)))
    for s in (-1, 1):
        ly = RLL_AXLE[1]
        out.append(m3_bolt_y(RLL_AXLE[0], RLL_AXLE[2], s * (ly + g + RL_EAR_T), -s, REAR_BOLTS["lower link at the housing"][0],
                             s * (ly - g - 2.0), turn=math.pi / 6))
        sx, sy, sz = RSH_BOT
        out.append(m3_bolt_y(sx, sz, s * (sy + RSH_GAP / 2 + RSH_OUT_EAR_T), -s, REAR_BOLTS["shock bottom"][0],
                             s * (sy - RSH_GAP / 2 - RSH_NUT_IN)))
    out.append(m3_bolt_y(RAF_APEX[0], RAF_APEX[2], RAF_APEX[1] - g - RL_EAR_T, 1, REAR_BOLTS["A-frame apex"][0],
                         RAF_APEX[1] + g + RL_EAR_T, M3_NYLOC_T))
    out += [m3_bolt_x(y, z, CARRIER_X1, -1, CARRIER_SCREW_L) for y, z in CARRIER_SCREWS]
    return U(*out)


def rear_tower_bolts():
    """Bolts on the rear tower: lower-link rod ends (nyloc on the pillar's inner face), shock
    eyes (M4, 6.5 mm spacer, nut in a slot in the top bar), the A-frame hinge pin (nyloc), the 4
    countersunk tie bolts from the battery cradle into nuts in the tower's front wall and the 4 countersunk
    floor screws (up through the floor brace into a nyloc in a pocket in each foot)."""
    out = []
    for s in (-1, 1):
        yo = RLL_CHAS[1] + RLL_GAP[1] / 2 + RL_EAR_T
        out.append(m3_bolt_y(RLL_CHAS[0], RLL_CHAS[2], s * yo, -s, REAR_BOLTS["lower link at the tower"][0],
                             s * RT_Y0, M3_NYLOC_T))
        ye = RSH_TOP[1] + 3.3 + RL_EAR_T
        out.append(m3_bolt_y(RSH_TOP[0], RSH_TOP[2], s * ye, -s, REAR_BOLTS["shock top"][0], s * (RT_Y0 - 1.0),
                             M4_NUT_REAL_T, d=4.0, head=(M4_SHCS_D, M4_SHCS_T), nut_af=M4_NUT_REAL_AF))
        out.append(D(cyl((RSH_TOP[0], s * RT_Y1, RSH_TOP[2]), (RSH_TOP[0], s * (RSH_TOP[1] - 3.1), RSH_TOP[2]), 3.5),
                     cyl((RSH_TOP[0], s * (RT_Y1 - 1), RSH_TOP[2]), (RSH_TOP[0], s * RSH_TOP[1], RSH_TOP[2]), 2.05)))
    yb = RT_Y1 + RAF_BOSS
    out.append(m3_bolt_y(RAF_HX, RAF_HZ, -yb, 1, REAR_BOLTS["A-frame hinge"][0], yb, M3_NYLOC_T))
    # tie bolts: countersunk heads flush in the cradle's rear wall, nuts in the front wall's slots
    xi = CRADLE_X0 + 3 - 0.1
    for y, z in TIE_BOLTS:
        out.append(U(cone((xi, y, z), (xi - 1.4, y, z), 2.95, 1.5),
                     cyl((xi, y, z), (CRADLE_X0 + 3 - TIE_BOLT_L, y, z), 1.5),
                     hexprism((TIE_NUT_X - M3_NUT_REAL_T, y, z), (TIE_NUT_X, y, z), M3_NUT_REAL_AF)))
    # floor screws: countersunk heads flush under the floor brace, nylocs in the feet's pockets
    zh, zn = FLOOR_Z - FB_T + 0.1, FZ + RT_FOOT_T - M3_NUT_T
    for x, y in TOWER_BOLTS:
        out.append(U(cone((x, y, zh), (x, y, zh + 1.4), 2.95, 1.5),
                     cyl((x, y, zh), (x, y, zh - 0.1 + TOWER_BOLT_L), 1.5),
                     hexprism((x, y, zn), (x, y, zn + M3_NYLOC_T), M3_NUT_REAL_AF)))
    return U(*out)


def ref_parts():
    r = {}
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
    r["driveshaft"] = ref_driveshaft((DS_REAR_X, PINION_Y, AXLE_Z), ds_front())
    m0 = (MOTOR_X0, MOTOR_Y, MOTOR_Z)
    r["motor"] = U(cyl(m0, (MOTOR_X0 + MOTOR_L, MOTOR_Y, MOTOR_Z), MOTOR_D / 2),
                   cyl((MOTOR_X0 - MOTOR_SHAFT_L, MOTOR_Y, MOTOR_Z), m0, MOTOR_SHAFT_D / 2),
                   cyl((MOTOR_X0 + MOTOR_L, MOTOR_Y, MOTOR_Z), (MOTOR_X0 + MOTOR_L + 23, MOTOR_Y, MOTOR_Z), MOTOR_SHAFT_D / 2))
    r["coupler"] = cyl((ds_front()[0], MOTOR_Y, MOTOR_Z), (MOTOR_X0 - 0.2, MOTOR_Y, MOTOR_Z), COUPLER_D / 2)
    r["battery"] = battery_ref()
    r["dock_contacts"] = dock_contacts()
    r["servo"] = ref_servo()
    shk = None
    for s in (-1, 1):
        for sh in (ref_shock(side_pt(RSH_BOT, s), side_pt(RSH_TOP, s), (0, 1, 0), REAR_SHOCK[2], bot_bolt=(0, 1, 0),
                             top_hole=M4_FIT),
                   ref_shock(side_pt(F_SB, s), side_pt(F_ST, s), (1, 0, 0), FRONT_SHOCK[2], FSH_EYE_W,
                             bot_bolt=(1, 0, 0))):
            shk = sh if shk is None else U(shk, sh)
    r["shocks"] = shk
    re = ref_rod_end(RAF_APEX, (0, 1, 0), (RAF_HX, PINION_Y, RAF_HZ))
    for s in (-1, 1):
        ul, tr = front_links(s)
        re = U(re, ul, tr)
    r["rod_ends"] = re
    r["blue_rods"] = U(*[ref_blue_rod(side_pt(RLL_AXLE, s), side_pt(RLL_CHAS, s)) for s in (-1, 1)])
    r["front_axles"] = U(front_axle_hw(1), front_axle_hw(-1))
    r["axle_bolts"] = rear_axle_bolts()
    r["tower_bolts"] = rear_tower_bolts()
    r["front_bolts"] = front_chassis_bolts()
    r["motor_bolts"] = motor_strap_bolts()
    r["brace_bolts"] = brace_bolts()
    r["clamp_bolts"] = battery_clamp_bolts()
    mp = magnet_pairs()
    r["post_magnets"], r["clamp_magnets"], r["body_magnets"] = magnets(mp[:4], -1), magnets(mp[4:], -1), magnets(mp, 1)
    r["hub_bolts"] = U(front_hub_bolts(1), front_hub_bolts(-1), front_arm_bolts(1), front_arm_bolts(-1))
    el = U(box(28, 78, -25, 25, SPINE_Z1, SPINE_Z1 + 43),           # HW-039 (BTS7960) + heatsink
           box(-20, 23, 4, 24, SPINE_Z1, SPINE_Z1 + 14),              # 12V->5V buck converter
           box(-20, 23, -24, -4, SPINE_Z1, SPINE_Z1 + 16))            # Nano + nRF24 + MPU-6050
    px = sonar_pcb_x()
    sonar = U(box(px - SONAR_PCB[2], px, -SONAR_PCB[0] / 2, SONAR_PCB[0] / 2,
                  SONAR_Z - SONAR_PCB[1] / 2, SONAR_Z + SONAR_PCB[1] / 2),
              box(px - SONAR_PCB[2] - 2.5, px, -6, 6, SONAR_Z - SONAR_PCB[1] / 2 - 16, SONAR_Z - SONAR_PCB[1] / 2),
              cyl((px, -SONAR_CAN_Y, SONAR_Z), (SONAR_X, -SONAR_CAN_Y, SONAR_Z), SONAR_CAN_D / 2),
              cyl((px, SONAR_CAN_Y, SONAR_Z), (SONAR_X, SONAR_CAN_Y, SONAR_Z), SONAR_CAN_D / 2))
    r["electronics"] = U(el, sonar_xf(sonar))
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
        out.append(fn(t[0], t[1], t[2]) + fn(t[3], t[4], t[5]) + fn(t[6], t[7], t[8]))
    return out


def make_reference_meshes(log):
    os.makedirs(REF_DIR, exist_ok=True)
    files = []
    bm = body_map()
    p = os.path.join(REF_DIR, "body_scaled.stl")
    write_stl(p, bm["tris"])
    files.append(p)
    V = bm["verts"]
    log.append("body: %.0f x %.0f x %.0f mm after scaling x%.2f, lowest point z = %.1f (%.1f above the ground), "
               "x %.0f .. %.0f" %
               (max(q[0] for q in V) - min(q[0] for q in V), max(q[1] for q in V) - min(q[1] for q in V),
                max(q[2] for q in V) - min(q[2] for q in V), BODY_SCALE, min(q[2] for q in V),
                min(q[2] for q in V) - GROUND_Z, min(q[0] for q in V), max(q[0] for q in V)))
    return files


_BODY = {}


def _nose_angle():
    """(cos, sin) of the body's nose-down tip."""
    s = BODY_NOSE_DROP / (BODY_MAG_F[0] - BODY_POSTS_R[0][0])
    return math.sqrt(1 - s * s), s


def nose_tip(x, y, z):
    """The body's nose-down tip, about the tail's magnets on the engine lid."""
    ct, st = _nose_angle()
    dx, dz = x - BODY_POSTS_R[0][0], z - (BODY_LOW_Z + 20.0)
    return (BODY_POSTS_R[0][0] + dx * ct + dz * st, y, BODY_LOW_Z + 20.0 - dx * st + dz * ct)


def body_map():
    """The body STL turned upright (undo the print tilt), scaled, placed and tipped nose-down by
    BODY_NOSE_DROP about the tail's magnets. Cached. "level": its vertices before the tip."""
    key = (BODY_ROT_DEG, BODY_SCALE, BODY_FLIP, BODY_X_REAR, BODY_LOW_Z, BODY_NOSE_DROP)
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
    pts_of = lambda tt: list({(round(t[i], 2), round(t[i + 1], 2), round(t[i + 2], 2)) for t in tt for i in (0, 3, 6)})
    tris = map_tris(src, fb)
    level = pts_of(tris)
    tris = map_tris(tris, nose_tip)
    verts = pts_of(tris)
    _BODY.clear()
    _BODY.update(key=key, tris=tris, verts=verts, level=level)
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
    ("floor_rear", part_floor_rear),
    ("floor_front", part_floor_front),
    ("bumper_pad", part_bumper_pad),
    ("floor_brace", part_floor_brace),
    ("battery_clamp", part_battery_clamp),
    ("rear_tower", part_rear_tower),
    ("rear_spine", part_rear_spine),
    ("tail", part_tail),
    ("rear_housing_lower", lambda: part_rear_housing("lower")),
    ("rear_housing_upper", lambda: part_rear_housing("upper")),
    ("pinion_carrier", part_pinion_carrier),
    ("a_frame", part_a_frame),
    ("front_bulkhead", part_front_bulkhead),
    ("lower_arm_L", lambda: part_lower_arm(1)),
    ("lower_arm_R", lambda: part_lower_arm(-1)),
    ("c_hub_L", lambda: part_c_hub(1)),
    ("c_hub_R", lambda: part_c_hub(-1)),
    ("knuckle_L", lambda: part_knuckle(1)),
    ("knuckle_R", lambda: part_knuckle(-1)),
    ("steering_yoke", part_steering_yoke),
    ("motor_strap_rear", lambda: part_motor_strap(0)),
    ("motor_strap_mid", lambda: part_motor_strap(1)),
    ("motor_strap_front", lambda: part_motor_strap(2)),
    ("sonar_mast", part_sonar_mast),
    ("front_brace", part_front_brace),
    ("body_bar", part_body_bar),
    ("tyre", part_tyres),
    ("rim_front", part_rims_front),
    ("rim_rear", part_rims_rear),
]

# purchased-part masses (g) for the CG estimate; printed parts use their volume
REF_MASS = {"axle": 25, "pinion": 4, "bearings": 10, "driveshaft": 35, "motor": 300, "coupler": 8,
            "battery": 185, "servo": 60, "shocks": 2 * 22 + 2 * 28, "rod_ends": 50, "blue_rods": 20,
            "front_axles": 2 * 20.5, "axle_bolts": 6, "tower_bolts": 14, "front_bolts": 20, "hub_bolts": 17.5,
            "motor_bolts": 11, "brace_bolts": 7, "clamp_bolts": 6, "dock_contacts": 7, "electronics": 110,
            "post_magnets": 4 * 1.8, "clamp_magnets": 2 * 1.8}    # the body's own 6 magnets: see check()
BODY_PARTS = {"body_bar"}       # printed parts that lift off with the body: not in the car's mass
PETG_DENSITY = 1.27             # g/cm3
PRINT_INFILL = 0.40             # inside the shell: 4 walls of 0.42 mm, 5 solid layers of 0.2 mm top and bottom
PRINT_SKIN = 0.068              # cm: sets how much of a part is shell (see print_mass)
TPU_PARTS = {"tyre", "bumper_pad"}
SOLID_PARTS = {"knuckle_L", "knuckle_R", "c_hub_L", "c_hub_R", "lower_arm_L", "lower_arm_R", "steering_yoke",
               "a_frame", "rear_housing_lower", "rear_housing_upper"}     # printed at 100 % infill
MAGNET_MASS = 1.8               # g


def print_mass(name, cm3, cm2):
    """Printed weight (g) from a part's volume and surface. The parts are mostly 3-6 mm thick, so the solid
    walls and skins are most of them. The share of a part's volume that is infill comes out as
    (1 - PRINT_SKIN * surface / volume) ** 2: within 3 % of a voxel count of walls, skins and infill for
    nearly all the parts (floor_brace: 10 % high)."""
    if name in TPU_PARTS:
        return cm3 * TPU_DENSITY
    if name in SOLID_PARTS:
        return cm3 * PETG_DENSITY
    core = cm3 * max(0.0, 1.0 - PRINT_SKIN * cm2 / cm3) ** 2
    return PETG_DENSITY * (cm3 - (1.0 - PRINT_INFILL) * core)


def body_shell_mass():
    """The body shell's printed weight (g) and centre of gravity (x, z) in mm, from its mesh."""
    vol, area, mx, mz = 0.0, 0.0, 0.0, 0.0
    for t in body_map()["tris"]:
        a, b, c = t[0:3], t[3:6], t[6:9]
        n = vcross(vsub(b, a), vsub(c, a))
        v = vdot(a, n) / 6.0
        vol += v
        area += vlen(n) / 2.0
        mx += v * (a[0] + b[0] + c[0]) / 4.0
        mz += v * (a[2] + b[2] + c[2]) / 4.0
    return print_mass("body", abs(vol) / 1000.0, area / 100.0), mx / vol, mz / vol


def add_part(root, name, temp, appearance=None):
    """One component; temp is a temporary body or a list of (label, body) copies."""
    occ = root.occurrences.addNewComponent(adsk.core.Matrix3D.create())
    comp = occ.component
    comp.name = name
    first = None
    for label, t in (temp if isinstance(temp, list) else [(None, temp)]):
        b = comp.bRepBodies.add(t)
        b.name = name if label is None else "%s_%s" % (name, label)
        if appearance:
            b.appearance = appearance
        first = first or b
    return occ, first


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
            add_part(root, name, fn(), (tyre_app or printed_app) if name in TPU_PARTS else printed_app)
        refs = ref_parts()
        for name, temp in refs.items():
            add_part(root, "REF_" + name, temp, ref_app)
        files = make_reference_meshes(log)
        ref_occ = root.occurrences.addNewComponent(adsk.core.Matrix3D.create())
        ref_occ.component.name = "REF_meshes"
        for p in files:
            ref_occ.component.meshBodies.add(p, adsk.fusion.MeshUnits.MillimeterMeshUnit)
        log.append("geometry: %d printed parts, %d reference parts" % (len(PRINTED), len(refs)))
    if step in ("all", "check"):
        log += check(des)
        log += body_clearance(des)
        log += sonar_beam_check()
        log += kinematics_report()
    if step in ("all", "sweep_front"):
        log += sweep_front(des)
    if step in ("all", "sweep_rear"):
        log += sweep_rear(des)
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


# pairs that touch by design (press fits, seats) - not reported as interference
TOUCHING = {frozenset(("tyre", "rim_front")), frozenset(("tyre", "rim_rear")), frozenset(("REF_axle", "rim_rear")),
            frozenset(("REF_bearings", "REF_axle")),
            frozenset(("REF_pinion", "REF_bearings")), frozenset(("REF_driveshaft", "REF_pinion")),
            frozenset(("REF_coupler", "REF_motor")), frozenset(("REF_coupler", "REF_driveshaft")),
            frozenset(("REF_axle", "REF_pinion")),
            frozenset(("REF_driveshaft", "REF_motor"))}


def check(des):
    log = []
    root = des.rootComponent
    printed, refs = bodies_by_prefix(root)
    tot, mx, mz = 0.0, 0.0, 0.0
    lift = [body_shell_mass()]                      # what comes off with the body
    lift.append((6 * MAGNET_MASS,) + lift[0][1:])
    for name, b in printed:
        m = print_mass(name, b.volume, b.area)
        c = b.physicalProperties.centerOfMass
        if name in BODY_PARTS:
            lift.append((m, c.x * 10, c.z * 10))
            continue
        tot += m
        mx += m * c.x * 10
        mz += m * c.z * 10
    for name, b in refs:
        m = REF_MASS.get(name[4:], 0)
        c = b.physicalProperties.centerOfMass
        tot += m
        mx += m * c.x * 10
        mz += m * c.z * 10
    xcg, zcg = mx / tot, mz / tot
    log.append("mass without body: %.0f g" % tot)
    log.append("CG: x = %.1f mm, z = %.1f mm (%.1f mm above the ground)  ->  front/rear = %.0f/%.0f %%" %
               (xcg, zcg, zcg - GROUND_Z, 100 * xcg / WB, 100 - 100 * xcg / WB))
    all_up = tot + sum(m for m, _, _ in lift)
    xup = (mx + sum(m * x for m, x, _ in lift)) / all_up
    zup = (mz + sum(m * z for m, _, z in lift)) / all_up
    log.append("with the body (%.0f g): %.0f g, CG x = %.1f mm, %.1f mm above the ground  ->  front/rear = %.0f/%.0f %%" %
               (all_up - tot, all_up, xup, zup - GROUND_Z, 100 * xup / WB, 100 - 100 * xup / WB))
    listed = set()
    for name, b in printed:
        if name not in listed:
            listed.add(name)
            n = sum(1 for q, _ in printed if q == name)
            log.append("   %-20s %6.1f cm3  %5.0f g%s" % (name, b.volume, print_mass(name, b.volume, b.area),
                                                        "  (x%d)" % n if n > 1 else ""))
    loose = ["%s (%d)" % (name, b.lumps.count) for name, b in printed if b.lumps.count != 1]
    log.append("printed parts in more than one piece: %s" % (", ".join(loose) or "none"))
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
        a, b = r.entityOne.parentComponent.name, r.entityTwo.parentComponent.name
        if vol > 0.5 and frozenset((a, b)) not in TOUCHING:
            hits.append((vol, r.entityOne.name, r.entityTwo.name))
    hits.sort(reverse=True)
    log.append("static interferences > 0.5 mm3: %d" % len(hits))
    for vol, a, b in hits:
        log.append("   %-22s x %-22s %9.1f mm3" % (a, b, vol))
    log += strength_report(all_up / 1000.0, xup / WB)
    return log


def _xform(temp, m):
    tbm().transform(temp, m)
    return temp


def rt_matrix(rt):
    R, t = rt
    m = adsk.core.Matrix3D.create()
    m.setWithCoordinateSystem(P3(*t), V3((R[0][0], R[1][0], R[2][0])), V3((R[0][1], R[1][1], R[2][1])),
                              V3((R[0][2], R[1][2], R[2][2])))
    return m


def moved(temp, rt):
    return _xform(tbm().copy(temp), rt_matrix(rt))


def move_m(d):
    m = adsk.core.Matrix3D.create()
    m.translation = adsk.core.Vector3D.create(cm(d[0]), cm(d[1]), cm(d[2]))
    return m


def _bb_overlap(a, b, g=0.0):
    A, B = a.boundingBox, b.boundingBox
    return (A.minPoint.x - g < B.maxPoint.x and B.minPoint.x - g < A.maxPoint.x and
            A.minPoint.y - g < B.maxPoint.y and B.minPoint.y - g < A.maxPoint.y and
            A.minPoint.z - g < B.maxPoint.z and B.minPoint.z - g < A.maxPoint.z)


def overlap_mm3(a, b):
    if not _bb_overlap(a, b):
        return 0.0
    t = tbm().copy(a)
    try:
        tbm().booleanOperation(t, tbm().copy(b), INTER)
    except Exception:
        return -1.0
    if t is None or t.faces.count == 0:
        return 0.0
    return t.volume * 1000.0


def _clash(cases, fixed, pairs_fixed, pairs_moving, log):
    """cases: [(label, {name: temp})]; report every overlap > 0.5 mm3."""
    worst = {}
    for label, mv in cases:
        hits = []
        for a in mv:
            for fname in pairs_fixed.get(a, ()):
                if fname in fixed:
                    v = overlap_mm3(mv[a], fixed[fname])
                    if v > 0.5 or v < 0:
                        hits.append("%s x %s %.0f mm3" % (a, fname, v))
        for a, b in pairs_moving:
            if a in mv and b in mv:
                v = overlap_mm3(mv[a], mv[b])
                if v > 0.5 or v < 0:
                    hits.append("%s x %s %.0f mm3" % (a, b, v))
        log.append("   %-30s %s" % (label, "; ".join(hits) if hits else "clear"))
        for h in hits:
            worst[h.split(" ")[0] + " x " + h.split(" ")[2]] = label
    return worst


def front_moving(s, pose, base):
    """Temporary bodies of the front corner of side s in a pose (base: static temps)."""
    mv = {"arm": moved(base["arm"], pose["arm"]), "c_hub": moved(base["c_hub"], pose["ch"]),
          "knuckle": moved(base["knuckle"], pose["kn"]), "wheel": moved(base["wheel"], pose["kn"]),
          "yoke": moved(base["yoke"], pose["yoke"])}
    mv["upper_link"], mv["tie_rod"] = front_links(s, pose)
    mv["shock"] = ref_shock(pose["SB"], side_pt(F_ST, s), (1, 0, 0), FRONT_SHOCK[2], FSH_EYE_W,
                            bot_bolt=m_vec(pose["arm"][0], (1, 0, 0)))
    return mv


def sweep_front(des, sides=(1, -1)):
    """Move each front corner through droop / ride / bump and both steering locks with the
    real parts (solved kinematics) and report every collision."""
    printed, refs = bodies_by_prefix(des.rootComponent)
    fixed = {n: b for n, b in printed + refs}
    log = ["front movement sweep (tyre centre travel, yoke angle):"]
    fx = ["front_bulkhead", "floor_front", "bumper_pad", "floor_brace", "REF_servo", "REF_motor", "motor_strap_front", "motor_strap_mid",
          "REF_motor_bolts", "REF_front_bolts", "front_brace", "REF_brace_bolts"]
    pairs_fixed = {k: fx for k in ("arm", "c_hub", "knuckle", "wheel", "upper_link", "tie_rod", "shock", "yoke")}
    pairs_fixed["yoke"] = ["front_bulkhead", "floor_front", "bumper_pad", "REF_front_bolts", "REF_servo"]
    pairs_moving = [("wheel", "arm"), ("wheel", "c_hub"), ("wheel", "upper_link"), ("wheel", "tie_rod"),
                    ("wheel", "shock"), ("knuckle", "c_hub"), ("knuckle", "arm"), ("knuckle", "upper_link"),
                    ("knuckle", "shock"), ("c_hub", "arm"), ("c_hub", "tie_rod"), ("c_hub", "shock"),
                    ("c_hub", "upper_link"), ("tie_rod", "upper_link"), ("tie_rod", "arm"), ("tie_rod", "shock"),
                    ("tie_rod", "yoke"), ("upper_link", "yoke"), ("upper_link", "arm"), ("upper_link", "shock"), ("shock", "arm"),
                    ("tie_rod", "knuckle")]
    worst = {}
    for s in sides:
        base = {"arm": U(part_lower_arm(s), front_arm_bolts(s)), "c_hub": U(part_c_hub(s), front_hub_bolts(s)),
                "knuckle": U(part_knuckle(s), front_axle_hw(s)),
                "wheel": wheel_temp(WB, s * FRONT_WHEEL_Y), "yoke": part_steering_yoke()}
        cases = []
        for a in (-STEER_MAX, 0.0, STEER_MAX):
            d0, d1 = front_travel(s, math.radians(a))      # the shock's ends at this lock
            for dz in (d0, 0.0, d1):
                pose = front_pose(s, dz, math.radians(a))
                cases.append(("%s dz %+5.1f yoke %+3.0f (steer %+5.1f)" % ("L" if s > 0 else "R", dz, a, pose["steer"]),
                              front_moving(s, pose, base)))
        worst.update(_clash(cases, fixed, pairs_fixed, pairs_moving, log))
    log.append("   -> %s" % ("no collisions" if not worst else "%d colliding pairs" % len(worst)))
    return log


def sweep_rear(des):
    """Move the rear axle through droop, bump and articulation (solved 4-link) with the real
    parts and report every collision."""
    printed, refs = bodies_by_prefix(des.rootComponent)
    fixed = {n: b for n, b in printed + refs}
    housing = U(part_rear_housing("lower"), part_rear_housing("upper"), part_pinion_carrier(), rear_axle_bolts())
    wheels = U(wheel_temp(0.0, REAR_WHEEL_Y), wheel_temp(0.0, -REAR_WHEEL_Y))
    aframe = part_a_frame()
    fx = ["rear_tower", "rear_spine", "tail", "floor_rear", "REF_battery", "REF_electronics", "REF_tower_bolts",
          "battery_clamp", "REF_clamp_bolts", "REF_dock_contacts", "floor_brace"]
    pairs_fixed = {k: fx for k in ("housing", "wheels", "a_frame", "links", "shocks", "driveshaft", "apex")}
    pairs_moving = [("wheels", "shocks"), ("wheels", "links"), ("wheels", "a_frame"), ("a_frame", "housing"),
                    ("a_frame", "driveshaft"), ("a_frame", "shocks"), ("driveshaft", "housing"),
                    ("shocks", "links"), ("shocks", "housing"), ("links", "housing"), ("apex", "housing"),
                    ("apex", "driveshaft")]
    cases = []
    h_roll, h_mid = rear_travel(REAR_ROLL)[1], rear_travel(REAR_ROLL / 2)[1]   # on the bump stop
    for hv, rl in ((REAR_HEAVE[0], 0.0), (REAR_HEAVE[1], 0.0), (h_roll, REAR_ROLL), (h_roll, -REAR_ROLL),
                   (h_mid, REAR_ROLL / 2), (REAR_HEAVE[0] + 4, -REAR_ROLL / 2)):
        r = rear_pose(hv, rl)
        ax = r["axle"]
        mv = {"housing": moved(housing, ax), "wheels": moved(wheels, ax), "a_frame": moved(aframe, r["aframe"]),
              "driveshaft": ref_driveshaft(r["pin"], r["mot"])}
        mv["links"] = U(*[ref_blue_rod(rt_apply(ax, side_pt(RLL_AXLE, s)), side_pt(RLL_CHAS, s), m_vec(ax[0], (0, 1, 0)))
                          for s in (1, -1)])
        mv["shocks"] = U(*[ref_shock(rt_apply(ax, side_pt(RSH_BOT, s)), side_pt(RSH_TOP, s), (0, 1, 0), REAR_SHOCK[2],
                                     bot_bolt=m_vec(ax[0], (0, 1, 0)), top_hole=M4_FIT)
                           for s in (1, -1)])
        mv["apex"] = ref_rod_end(rt_apply(ax, RAF_APEX), m_vec(ax[0], (0, 1, 0)), rt_apply(r["aframe"], (RAF_HX, PINION_Y, RAF_HZ)))
        cases.append(("heave %+5.1f roll %+5.1f" % (hv, rl), mv))
    log = ["rear movement sweep (axle heave, roll):"]
    worst = _clash(cases, fixed, pairs_fixed, pairs_moving, log)
    log.append("   -> %s" % ("no collisions" if not worst else "%d colliding pairs" % len(worst)))
    return log


BODY_NEAR = {"front_bulkhead": 0.5}     # the hood may come this close to the servo cage (it sat 0.7 mm
                                        # above it on the 94 mm tyres; about 5 mm now)
BODY_NEAR["REF_body_magnets"] = 0.0     # glued to the shell
BODY_NEAR["body_bar"] = 0.2             # and so are the bar's ends, with BAR_GLUE of epoxy


def body_clearance(des, margin=2.0, tyre_margin=0.01):
    """Body shell vs every part (grown by 'margin' via a sampled offset test; BODY_NEAR parts by
    their own margin), and vs the tyres at the extreme kinematic poses (front: on the bump stop at
    full lock; rear: on the bump stop at 0, 6 and 12 deg roll) - those are the end of the travel, so
    only real contact counts."""
    zones = [(BODY_MAG_F[0], s * BODY_MAG_F[1], 10.0) for s in (-1, 1)]   # the rear posts stay MAGNET_GAP under the lid
    V = [p for p in body_verts()
         if all((p[0] - zx) ** 2 + (p[1] - zy) ** 2 > zr * zr for zx, zy, zr in zones)]
    inside = adsk.fusion.PointContainment.PointInsidePointContainment
    def mk_offs(m):
        return [(0, 0, 0)] + [vmul(d, m) for d in ((1, 0, 0), (-1, 0, 0), (0, 1, 0), (0, -1, 0), (0, 0, 1), (0, 0, -1))]
    offs = mk_offs(margin)

    def count(temp_or_body, m=margin, pts=None, o=None):
        bb = temp_or_body.boundingBox
        lo = (bb.minPoint.x * 10 - m, bb.minPoint.y * 10 - m, bb.minPoint.z * 10 - m)
        hi = (bb.maxPoint.x * 10 + m, bb.maxPoint.y * 10 + m, bb.maxPoint.z * 10 + m)
        n = 0
        for p in (V if pts is None else pts):
            if lo[0] < p[0] < hi[0] and lo[1] < p[1] < hi[1] and lo[2] < p[2] < hi[2]:
                for q in (offs if o is None else o):
                    if temp_or_body.pointContainment(P3(*vadd(p, q))) == inside:
                        n += 1
                        break
        return n
    log = []
    printed, refs = bodies_by_prefix(des.rootComponent)
    for name, b in printed + refs:
        if name in ("tyre", "rim_front", "rim_rear"):
            continue
        m = BODY_NEAR.get(name, margin)
        n = count(b, m, None, mk_offs(m))
        if n:
            log.append("   %-22s %d shell points closer than %.1f mm" % (name, n, m))
    cases = []
    for s in (-1, 1):
        for a in (-STEER_MAX, 0.0, STEER_MAX):
            dz = front_travel(s, math.radians(a))[1]        # on the bump stop
            pose = front_pose(s, dz, math.radians(a))
            cases.append(("front tyre %s bump %+.1f, yoke %+.0f" % ("L" if s > 0 else "R", dz, a),
                          moved(wheel_temp(WB, s * FRONT_WHEEL_Y), pose["kn"])))
    for rl in (-REAR_ROLL, -REAR_ROLL / 2, 0.0, REAR_ROLL / 2, REAR_ROLL):   # on the bump stop: the highest
        hv = rear_travel(rl)[1]                                              # the axle gets at that roll
        r = rear_pose(hv, rl)
        cases.append(("rear tyres heave %+.1f roll %+.0f" % (hv, rl),
                      moved(U(wheel_temp(0.0, REAR_WHEEL_Y), wheel_temp(0.0, -REAR_WHEEL_Y)), r["axle"])))
    for label, t in cases:
        n = count(t, tyre_margin, None, mk_offs(tyre_margin))
        if n:
            log.append("   %-36s %d shell points closer than %.1f mm" % (label, n, tyre_margin))
    away = set(V)
    post_pts = [p for p in body_verts() if p not in away]
    for name, b in printed:
        if name in ("tyre", "rim_front", "rim_rear"):
            continue
        n = count(b, 0.0, post_pts, [(0, 0, 0)])
        if n:
            log.append("   %-22s %d shell points inside it at the body posts" % (name, n))
    return ["body shell clearance (%.0f mm margin, servo cage %.1f mm, tyres at full travel: no contact; "
            "front post seats exact): %s" % (margin, BODY_NEAR["front_bulkhead"],
                                       "all clear" if not log else "%d problems" % len(log))] + log


def sonar_beam_check(margin_deg=0.0):
    """Body shell inside the HC-SR04 beam: cone of SONAR_BEAM_DEG half angle from the 16 mm can."""
    tris = body_map()["tris"]
    tanh = math.tan(math.radians(SONAR_BEAM_DEG + margin_deg))
    r0 = SONAR_CAN_D / 2
    log = []
    for s in (-1, 1):
        o, ax = sonar_axis(s)
        n_all, steep, near = 0, 0, None
        for t in tris:
            A, B, C = t[0:3], t[3:6], t[6:9]
            if max(A[0], B[0], C[0]) < o[0] - 5 or max(A[2], B[2], C[2]) < 115:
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
        log.append("   %4d mm ahead of the car the beam reaches down to %.0f mm above the ground" %
                   (dist, zb + (FRONT_X1 - SONAR_X + dist) * math.tan(t) - GROUND_Z))
    return ["sonar beam (%.0f deg half angle + 16 mm aperture, tilt %.0f deg, cans %.0f mm above the ground):" %
            (SONAR_BEAM_DEG + margin_deg, SONAR_TILT_DEG, SONAR_Z - GROUND_Z)] + log


def export(des):
    log = []
    os.makedirs(STL_DIR, exist_ok=True)
    em = des.exportManager
    printed, refs = bodies_by_prefix(des.rootComponent)
    done = set()
    for name, b in printed:
        if name in done:
            continue
        done.add(name)
        opt = em.createSTLExportOptions(b, os.path.join(STL_DIR, name + ".stl"))
        opt.meshRefinement = adsk.fusion.MeshRefinementSettings.MeshRefinementHigh
        opt.sendToPrintUtility = False
        em.execute(opt)
    em.execute(em.createSTEPExportOptions(os.path.join(OUT_DIR, "car_chassis_assembly.step")))
    em.execute(em.createFusionArchiveExportOptions(os.path.join(OUT_DIR, "car_chassis.f3d")))
    log.append("exported %d STLs, STEP and F3D to %s" % (len(done), OUT_DIR))
    return log


def run(_context):
    print(build("all"))
