# Mariunder 3 RC car: 3D-printed chassis

This is a rear-wheel-drive chassis for the RC car in
[docs/rc-car-schematic.md](../docs/rc-car-schematic.md). It is built around the parts in
[images_rc_car/](../images_rc_car/) and carries the Beetle body `car_upper_body.stl`. One
parametric Autodesk Fusion script, [car_chassis_generator.py](car_chassis_generator.py),
generates everything: change a number and run it again.

The design follows the two reference pictures:

* At the rear, a **split axle housing** in three parts, `rear_axle_example.jpg`.
* At the front, a **lower A-arm with a C-hub**, `front_suspension_example.jpg`.

Every joint is either bolted or a real pivot: rod ends, hinge pins, or kingpin bearings. The
suspension was swept through its full travel in Fusion to find clashes, and the parts that
take the loads were sized by hand calculation. Both results are below.

![Car with body](renders/01_car_iso.png)

| | |
|---|---|
| ![Chassis](renders/02_chassis_iso.png) | ![Side](renders/03_side.png) |
| ![Top](renders/04_chassis_top.png) | ![Chassis side](renders/07_chassis_side.png) |
| ![Rear: housing, 4-link, tower, spine](renders/05_rear_detail.png) | ![Front: bulkhead, arms, C-hubs, servo](renders/06_front_detail.png) |
| ![Rear axle housing and links, wheels off](renders/11_rear_axle_no_wheels.png) | ![Front corner, wheel off](renders/12_front_corner_no_wheels.png) |
| ![Articulation: front L on its bump stop (+15.4 mm) / R -10 mm, steered 25 deg, rear axle rolled 12 deg](renders/13_articulation_iso.png) | ![Articulation, front view](renders/14_articulation_front.png) |
| ![Articulation, rear view](renders/15_articulation_rear.png) | ![TPU tyre on the rim](renders/10_tyre.png) |
| ![HC-SR04 mast](renders/08_sonar_detail.png) | ![HC-SR04 behind the windscreen](renders/09_sonar_windscreen.png) |
| ![Servo cage from the front: symmetric frame, tied back to the shock hoop](renders/16_servo_cage_front.png) | ![Rear rim with the deeper hex socket](renders/17_rear_rim.png) |
| ![Front hub cut through the axle: M5 bolt, two 5 x 14 x 5 bearings either side of the rim's centre ridge, washers, knuckle boss, nyloc](renders/18_front_hub_section.png) | ![Rear housing mounts: box clevises for the lower links, shock-bottom clevises, buttressed apex clevis, the pinion carrier's wide flange and its 4 screws, bolts and nuts](renders/19_rear_housing_mounts.png) |
| ![Rear tower mounts: lower-link box clevis, A-frame hinge boss and nyloc, shock-top ear and M4 bolt](renders/20_rear_tower_mounts.png) | ![Front bulkhead mounts: upper-link tower with its bolts and the nyloc slot, bridge to the front hinge block, hinge pins](renders/21_front_bulkhead_mounts.png) |
| ![Front corner mounts: C-hub ears and upper clevis with their bolts and nylocs](renders/22_front_corner_mounts.png) | ![Floor ribs: X ribs and the full-height webs along the driveshaft tunnel in the battery cradle, rails, gussets and X ribs on the front floor](renders/23_floor_ribs.png) |
| ![Front floor from the side: gusset web from the flange onto the rail, motor in its saddles, cradle X ribs through the windows](renders/24_floor_front_gussets.png) | ![Rear tower tied to the battery cradle: countersunk tie bolts flush in the cradle's rear wall, seen from inside the cradle, the nut slots in the top of the tower's front wall behind it](renders/25_tower_cradle_tie.png) |
| ![Tower-to-cradle joint from the side: the pillar's pad against the cradle's rear wall, and the 45 deg diagonals across the pillar's two windows](renders/26_tower_cradle_tie_side.png) | ![Motor in three 10 mm straps: bolt heads in pockets in the side blocks, nylocs in the slots in the saddles' sides](renders/27_motor_straps.png) |
| ![Front brace: foot on the sonar mast's base, bar with a stiffening web under it over the motor straps, a gusset up to the plate bolted to the back of the shock hoop, then a block over the hoop between the body posts and a cap on the servo cage's roof over the upper-link tower, 2 bolts down into the tower](renders/28_front_brace.png) | ![Spine gussets from below: cross web between the tower's pillars, triangular gussets under the spine's ribs with the rib bosses, the tail's saddle round the ribs](renders/29_spine_gussets.png) |
| ![Rear spine and tail: the tail's saddle under the deck's rear end, plate and side webs down to the bumper, the two magnet posts for the body on the bumper](renders/30_tail_saddle.png) | ![Floor brace from below, from the rear tower's feet to the front bulkhead's front screws: a plate under the tower, an X in each of the battery cradle's two bays, the X under the front floor, a strip under the keel and a front cross member; 16 countersunk screws](renders/31_floor_brace.png) |
| ![Battery clamp shut: hinged along the top of the cradle's left wall on an M3 x 70 pin, centre beam screwed down onto the rear tower's lug, pusher on the battery's cap end, the body bar's 2 magnets in its top](renders/32_battery_clamp.png) | ![Battery clamp swung open to the left on its hinge, battery slid out of its dock and lifting out](renders/33_battery_clamp_open.png) |
| ![Battery dock on the cradle's right wall: the stem's end in its sleeve, the + (front) and - (rear) contacts in their cheeks with the wire's ring terminal under each screw head, the clamp's tongue screwed down onto the boss on the end wall](renders/37_battery_dock.png) | ![Inside the battery dock, battery out: the 2 acorn-nut contacts' domes in their pockets on the upper flats, stepped lead-in at the mouth, the saddles shaped to the stem's lower corners](renders/38_battery_dock_inside.png) |
| ![Rear tower's front wall: it joins the pillars over the driveshaft, with a 45 deg gusset at each end and 4 slots in its top for the tie bolts' nuts](renders/34_tower_front_wall.png) | ![Battery cradle's front wall from inside the cradle: 6.5 mm thick, the sonar mast's 2 insert holes down the middle of its top, the flange's insert holes through it. A web along the driveshaft tunnel runs from it back through the saddles to the rear wall](renders/35_cradle_front_wall.png) |
| ![Front shock bottom on the lower arm, seen from the front: the eye on an M3 x 30 bolt from behind, washers either side, the bridge from the rear leg to the front leg, the nyloc in the slot open at the top of its front end](renders/36_front_shock_bottom.png) | ![The bumper's back face, like a number plate: MARIUNDER over 3, engraved 0.8 mm deep](renders/39_tail_plate.png) |
| ![Front body mount, hood off: a magnet in each post's head, 3.3 mm under the hood, with a rim round the hood's own magnet. The posts lean out, so the front brace drops in between them](renders/40_front_magnets.png) | ![Body bar, raised 25 mm off the battery clamp with the body and the sonar mast hidden: a rib along its top, a pad at each end for the doors, and the 2 magnets in their seats in the clamp's top](renders/41_body_bar.png) |
| ![The body from below with its bar: the end pads glued to the insides of the doors, the bar's 2 magnets and one of the hood's](renders/42_body_bar_doors.png) | ![Rear housing from behind: the bosses round the chamber screws run through both halves at the same width and taper into the chamber's top edge](renders/43_rear_housing_back.png) |
| ![Steering yoke under the servo's horn: the top plate is thick ahead of the horn's rim, with the tie-rod screw's counterbore in it; both tie rods' inner balls on the screw between the plates](renders/44_steering_yoke.png) | ![Front bumper from behind: a solid gusset on each side, flat on the floor and on the bumper's wall, with the yoke turning between them](renders/45_front_bumper_gussets.png) |
| ![Left C-hub and knuckle from the front and above: the front clevis plate's foot joined to the front end of the back wall, the upper link's groove across the wall](renders/46_c_hub_top.png) | ![Tail from below: the sloping plate and both side webs run into the back of the bumper](renders/47_tail_joint.png) |
| ![TPU bumper pad from behind: 3 split pins with wider heads, 2 low down and 1 in the middle near the top](renders/48_bumper_pad.png) | ![The pad on the front bumper, from behind: the lower pins' heads behind the wall, the top one in its pocket](renders/49_bumper_pad_fitted.png) |
| ![Battery cradle from above: flat tops on the left saddles, the front ones joined to the front wall, slots in the rear ones in front of the tie bolts](renders/50_battery_saddles.png) | |

## Key numbers

| | |
|---|---|
| Wheelbase | **255 mm**: both axles sit centred under the body's wheel arches |
| Track front / rear | **164 / 164 mm**, 13 / 20 mm wider than on the plain rims (205 mm over the tyres) |
| Overall length | 390 mm with the TPU pad on the front bumper, 382 mm without it. The chassis is 380 mm without the pad; the body is 343 x 173 x 108 mm |
| Tyres | Printed TPU, **103.4 x 40.7 mm** (10 % bigger than the first 94 x 37 mm), on `rim_front.stl` and `rim_rear.stl` (both made from `rim.stl`) |
| Ground clearance | **34.7 mm** under the floor, **30.7 mm** under the floor brace (from the rear tower to the front of the bulkhead). The unsprung parts (they rise with the wheel): front C-hubs 30.7 mm, lower arms 31.7 mm, rear housing 35.2 mm |
| Body | Lowest point 90.9 mm above the ground, about as low as the rear tyres allow on their bump stops at full axle roll. The hood sits about 5.1 mm above the servo cage |
| Mass | About **2.2 kg** with the battery and the hardware, **2.5 kg** with the body. Calculated as printed: 4 walls and 40 % infill, the crash parts solid |
| Centre of gravity | 72.0 mm above the ground, 138.8 mm ahead of the rear axle. With the body: 82.0 mm and 134.0 mm |
| Weight split | 54 % front / 46 % rear (53 / 47 with the body) |
| Front suspension | Lower A-arm + C-hub + rod-end upper link. Travel -11.5 / +16.5 mm at the wheel, set by the shocks (with a 2.5 mm bump stop). Caster 4 deg, KPI 6 deg |
| Rear suspension | Rigid axle on a 4-link: 2 parallel lower links + an A-frame. Travel -13 / +11.3 mm at the axle centre, set by the shocks (with a 5 mm bump stop). +-12 deg axle roll, on the stops at +4.5 mm heave |
| Steering | Yoke +-30 deg (35 with the first tyres). Inner wheel 30 deg, outer 26 deg (about 75 % Ackermann). Turning circle about 1.15 m |

## Layout and why

The Robak 2 files were a reference only. The layout is chosen for these exact parts and
for these goals: strong suspension mounts, real suspension travel, more ground clearance,
the axles under the body's wheel arches, and the battery out by lifting the body.

* **Wheelbase 255 mm, body as low as the tyres allow.** The body (`car_upper_body.stl` at
  165 %) fixes where its wheel arches are. The wheelbase was increased from 230 to 255 mm
  so both axles sit under them. On the first 94 mm tyres the body then came down 12.5 mm,
  until the hood sat 0.7 mm above the servo cage and the rear tyres just cleared the rear
  arches. The 10 % bigger tyres put it back up 5.5 mm on the chassis (91.7 mm above the
  ground):
  * 4.7 mm because the tyres reach 4.7 mm higher above the axles.
  * 0.8 mm more, so the rear tyres clear their arches by about 0.8 mm with the axle rolled
    12 deg on the rear shocks' bump stops (see the rear suspension, below). That is now the
    limit. It was 2 mm higher before those stops: without them the axle could rise further
    while rolled. A front tyre at full bump and full lock, on its shock's bump stop, clears
    the inside of its arch by about 1.6 mm.

  The nose is then tipped down 1 mm at the front magnets, about the tail's magnets
  (`BODY_NOSE_DROP`). That leaves the rear tyres about 0.5 mm and the front ones about 1.4 mm
  at those extremes. The hood now sits about 5.1 mm above the servo cage. Everything else
  keeps at least 2 mm.
* **Track wider, 164 mm front and rear:**
  * **Rear:** `rim_rear.stl` is `rim.stl` with its hex socket 10 mm deeper and its hub 7 mm
    longer on the inside, so the same axle hex holds the wheel 10 mm further out. The
    housing tube is 3 mm longer at each end, and the outer axle bearings moved out 2 mm with
    it (they sit behind a 1 mm lip at the tube end). The 3 mm axle then has 8 mm more lever
    to the wheel, not 10. That left it a safety factor of 1.5, the least the strength
    check accepts, and with the printed parts' real weight it is 1.4. So the rear can't go
    any wider on this axle.
  * **Front:** the wheel bearings sit 6 mm further out on the axle bolt, and a boss on the
    knuckle fills the gap (see the front wheel, below). The lower arms are also 5 mm longer
    than at first (see the shock's bottom mount, below). `rim_front.stl` takes 4.5 mm of
    that back, so the front track matches the rear: its bearing bore sits further out in
    the rim.
* **Battery ahead of the rear axle**, across the car between the rear tower and the motor,
  above the driveshaft. That leaves the space behind the axle to the 4-link and the
  housing's travel, and keeps the heaviest part inside the wheelbase. Once the body is off
  and its clamp is swung open, it slides out of its dock and lifts out.
  * The cradle has a tunnel underneath for the driveshaft.
  * Its connector end slides into a dock on the cradle's right wall, where two
    spring-loaded contacts press on its + and - plates (see the battery dock, below).
  * A clamp hinged on the cradle's left wall holds it down and home in the dock (see the
    battery clamp, below).
* **Motor** lengthwise on the front floor in three saddles with clamp straps. The TF2
  driveshaft (96-143 mm) runs at about 120 mm. Over the whole rear travel it changes by
  only 1.2 mm, and its joints stay under 10 deg.
  * Each strap is 10 mm wide (up from 6 mm) and has a solid block at each side. The front
    strap ends where the old front one did, clear of the front tyres at full lock (at least
    5.1 mm over the whole travel).
  * Each block takes an **M3 x 16** socket-head bolt, 25 mm off the motor axis. Its head
    sits in a pocket that is open at the top and the outer side, so it clears the strap's
    ring and a hex key goes straight down. The head is 2.4 mm from the motor can.
  * The bolt goes down into an **M3 nyloc** in a slot in the side of the saddle. The nyloc
    is pushed in from the floor's edge, flats facing front and back, until it stops over
    the hole. (Before, the bolts screwed into heat-set inserts, and their heads sat against
    the curve of the ring.)
* **Electronics on the rear spine.** The spine is a 106 x 48 mm deck on top of the rear
  tower, over the rear axle, with a 10 mm grid of M3 holes. Two ribs underneath stiffen
  it. Behind the tower they sit on two triangular gussets, and the tail hangs from the
  deck's rear end on a saddle (see the rear tower, below).
* **HC-SR04 behind the windscreen**, on a mast that stands on the battery cradle's front wall
  (see below).
* **Front brace** from the sonar mast's base on the battery cradle, over the motor, to the
  front shock hoop, and on over the hoop and the upper-link tower. A stiffening web runs under
  its bar (see the front suspension, below).
* **Floor in two parts.** A 3 mm flange on the front floor bolts to the cradle's front wall
  (4 x M3 along X, into inserts in the wall, which is 6.5 mm thick). The floor is 34.7 mm above the ground, up from 16 mm. The floor plate is
  only 3 mm thick, so ribs stiffen it:
  * **Front floor, lengthwise:** a 4 x 14 mm rail along each edge, from the flange to past
    the front bulkhead's rear screws. Where the floor narrows in front of the motor, the
    rail steps in to |y| 21-25 mm, clear of the bulkhead's tabs. The tops stay at z 47, under
    the motor straps.
  * **Flange gussets:** the two thin diagonal bars beside the motor are now solid 4 mm webs
    on the rails. Each is fused along its full height to the flange and along its full
    length to the floor and the rail, and runs into the first motor saddle. The top edge
    slopes from 76 mm on the flange to 53 mm at the saddle, under the strap's side block.
  * **Front bumper:** a solid 4 mm gusset on each side, flat on the floor and on the bumper's
    wall, fills the corner between them. They replace two tilted bars whose square ends only
    half touched the floor and left a slit behind the wall: each joint with the floor went from
    12 to 53 mm2, and with the wall from 75 to 127 mm2. Their back edge is bent so that it
    stays about 2 mm outside the yoke's sweep, and they start 1.5 mm ahead of the front
    bulkhead.
  * **Bumper pad:** a soft TPU pad (`bumper_pad.stl`, 6 g), 8 mm thick, takes the first knock. It
    has a lip round the bumper's top and ends, and 3 pins that push through 7 mm openings in the
    bumper: 2 low down and 1 in the middle near the top. Each pin is split and has an 8.8 mm
    head, so the head squeezes through and springs open behind the wall. Its shoulder is at 45
    deg, so a firm pull takes the pad off again. The steering yoke swings only 2.5 mm behind the
    bumper near its top, so the top pin's head sits in a pocket in the wall, 2 mm clear of the yoke.
    The 2 lower openings are on the lower arms' hinge axes and wide enough for a hinge pin's head.
  * **Front floor, diagonal:** an X of 3 mm ribs on each side of the motor in each gap
    between the saddles, from the rail in under the motor's flank. They are trimmed 1 mm clear of the
    motor, so it still drops straight into its saddles.
  * **Battery cradle, lengthwise:** a 3 mm web along each wall of the driveshaft tunnel,
    from the rear wall to the front wall. It passes through the 3 saddles under the battery
    and is 33 mm tall, from the floor to just under the tunnel's roof. So each side
    of the tunnel is a deep beam tying the rear wall (and the rear tower behind it) to the
    front wall. It was a 3 x 8 mm rib; the stress at the side-wall windows is now half
    (3.0 MPa instead of 5.8). The driveshaft passes between the webs with 2 mm to spare at
    rest and 1.6 mm at full articulation, as at the saddles.
  * **Battery cradle, diagonal:** an X of 3 x 8 mm ribs in each bay between the saddles,
    under the side-wall windows.
  * **Floor brace, under both floors:** a separate 4 mm brace (`floor_brace.stl`, 30 g,
    238 mm long), from the rear tower's feet to the front bulkhead's front floor screws.
    From the rear:
    * A plate under the rear tower's feet.
    * Under the battery cradle, a rail along each side and an X in each of its two bays,
      with a cross member under the cradle's middle saddle. Two countersunk M3 x 10 go up
      into inserts in that saddle.
    * Under the front floor, the X from the rear motor saddle to the bulkhead's rear floor
      screws, as before. Four countersunk M3 x 10 go up into inserts in the rear and front
      motor saddles.
    * A 12 mm strip under the keel between the lower arms (as wide as the keel), to a cross
      member on the bulkhead's front floor screws.

    The tower's 4 floor screws and all 6 of the bulkhead's go up through the brace and the
    floor: M3 x 14 into nylocs in the tower's feet, M3 x 12 into inserts in the bulkhead's
    base (both were M3 x 8). So the brace ties the tower, the cradle, the front floor and
    the bulkhead together underneath. It also crosses the joint between the two
    floors under the cradle's front wall, so the front floor no longer hangs off the cradle
    on the flange's 4 bolts alone.
    * **Why a separate part:** the floors print on their undersides, so ribs fused under
      them would leave the rest of the floor printing in mid-air.
    * **Clearance:** it costs 4 mm under the floor from the rear tower to the front of the
      bulkhead (30.7 mm, the same as the front C-hubs). Now that it reaches the middle of
      the wheelbase, the breakover angle drops from about 30.5 to 28.5 deg. The front tyres
      keep at least 7.0 mm from it at full lock and full droop, and the rear links 12.6 mm
      at full axle roll. The lower arms pass 2.4 mm from the keel strip's edge at full droop.
  * **No ribs on the floor under the motor:** the motor sits 1 mm above it.

### Rear: split axle housing and 4-link

The purchased rear axle (3 mm shaft, crown gear, pinion) runs in a printed housing made
of **three parts**:

* **Lower half and upper half**, split on the axle plane. Each half has seats for the four
  3 x 6 x 2 axle bearings and the cavities for the crown gear and the pinion head. Eight M3
  screws come up from below: 4 around the gear chamber into inserts in the upper half, and
  2 at each tube end through both halves into nylocs. The axle tube is 15 mm in diameter.
  For the wider track its ends reach 3 mm further out, and the outer bearings moved out
  2 mm with them.
  * **Tube-end screws:** both screws at each tube end sit in one solid block, 30 mm across
    the tube, in both halves. Each M3 x 14 goes up through both halves into a nyloc in a
    hex pocket in the block's top, flush with it, and comes 2.5 mm out of the nut. The
    heads sit 4 mm under the joint in pockets with 2 mm walls; the nuts bear on 3.5 mm of
    plastic over the joint, with 1.7 mm walls round them. A nut can't pull out of the
    plastic the way an insert's knurls can, and the tube ends are where the wheel loads try
    to open the joint. Before, each screw went into an insert in its own 7 x 6 mm pad,
    joined to the tube by a sliver, with 0.35 mm of wall round the head and 1 mm round the
    insert. The block and the nuts stop 0.75 mm short of the lower-link and shock bolt
    heads.
  * **Chamber screws:** each has a boss through both halves, 10.3 mm across, with 2 mm of
    wall round its head pocket and 3.15 mm round its insert. Over the insert it tapers into the
    chamber's top edge. The upper half's bosses were narrower than the lower half's (8 mm, a
    2 mm wall round the insert). Before that, the head pockets broke out of the chamber's end
    faces and bottom edges, and the inserts had 0.5 mm walls to the end faces. The two front screws
    moved 1 and 1.5 mm outwards: their inserts touched the axle bearings' seats.
  * The outer bearings sit 1 mm in from the tube ends, behind a 1 mm lip in both halves, so
    they can't walk out of their seats. The lip's hole is 4.8 mm, so it bears on the outer
    ring only and clears the turning inner ring (about 4 mm across).
* **Pinion carrier**, which holds both 4 x 7 x 2 pinion bearings. Its spigot centres it in
  the bore of the housing, and 4 M3 screws hold its flange to the chamber's front wall.
  Shim washers under the flange set the gear mesh. The carrier and pinion slide out to the
  front without opening the housing.
  * The flange is 41 x 25 mm (24 x 24 before). Its 4 screws are 32 mm apart across the car
    instead of 16, so they hold it twice as hard against twisting sideways. Up and down they
    are still 16 mm apart: the chamber is only 26 mm tall. There is 2.8 mm of flange round
    each screw hole (2.3 before).
  * The screws are **M3 x 12** (x 10 before), so they use the insert's whole length instead
    of about 4 mm of it. A short hole behind each insert takes the screw's tip.
  * The flange is 5 mm thick (2.5 before). A pocket in its front face takes the driveshaft
    cup, so the cup still grips 4 mm of the pinion shaft.
  * The spigot's wall is 3.2 mm round the bearings (2.45 before).
  * The bearings sit against a ledge between them. Its hole is 5.8 mm, so it bears on the
    outer rings only and clears the turning inner rings (about 5 mm across).
  * The chamber's front wall has a 43 x 26 mm pad under the flange, with at least 3 mm of
    wall round each insert (2 before). The pad sticks out past the chamber's right side, so
    a block behind that part ties it to the tube.
  * History: the chamber's rounded front edges used to cut into the carrier's 4 inserts,
    hence the pad. Then the lower right insert sat 0.24 mm from the front chamber screw's
    hole; it is 2.8 mm away now.

The housing is located by a **4-link**:

* **Two lower links**, one per side, run between box clevises on the lower half and on the
  rear tower. They are parallel to each other (y = +-36 mm, 69.9 mm ball to ball) and have
  a rod end at both ends on M3 bolts. Parallel links never reach the tower pillars when the
  axle shifts sideways in roll. With a rod end at each end, the links swivel (5.9 deg at
  full roll) instead of twisting the bolts.
  * **Housing end:** the outer ear is 5.5 mm thick and the inner ear 7 mm. A web behind the
    eye closes the clevis into a box. Behind the bolt the ears are square, so the web joins
    them down to its bottom edge (they were round there, and its lowest 6 mm hung free). By a
    finite-element estimate the bolt moves 8-26 % less under load. On the left, the inner ear is
    notched for the head of the chamber screw beside it. The M3 x 20 goes in from outside. Its
    nut sits in a slot in the inner ear, open to the front, because the gear chamber leaves no
    room for a spanner.
  * **Tower end:** a pad on the pillar and a 5.5 mm outer ear, joined by bridges above and
    below the eye. The M3 x 30 goes in from outside, through the pillar, into a nyloc on
    the pillar's inner face.
* **A printed A-frame** is the upper link. It hinges on an M3 x 65 pin through both tower
  pillars, with a boss round the pin on each pillar's outer face. Its apex carries an M4
  rod end, bolted into a clevis on top of the housing (M3 x 25, 12.9, with a nyloc). The
  clevis ears are 5.5 mm thick, on an 18 mm wide foot, with a 3 mm buttress outboard of
  each ear. Unlike a Panhard rod, the A-frame barely steers the axle in roll: 0.33 deg at
  12 deg roll on the bump stops, 0.8 deg at 8 deg roll at ride height.
  * **No extra diagonal rods are needed.** A classic 4-link has two upper links set
    diagonally, so that together they hold the axle sideways. The A-frame is those two
    diagonal links, joined at one rod end on top of the housing.
  * The 4 mm sideways shift at full roll is the axle swinging about the apex, not play.
* **Laid-down shocks** are bolted at both ends, as the shocks are made to be: M3 at the
  bottom, M4 at the top. The mounting points are where the ball studs were, so the travel
  is the same. The shocks could use 70.2-86.7 mm of their 70-87 mm stroke.
  * **Bump stop:** a 5 mm spacer on each shaft (10 M3 washers) stops the shocks at
    75.0 mm. The axle then rises up to +11.3 mm straight, +7.7 mm at 6 deg of roll and
    +4.5 mm at 12 deg (the high wheel at +21.5 mm). Without the stops, a rear tyre reached
    its arch whenever the axle was both compressed and rolled, from about +7.5 mm of heave
    at 12 deg, even with the body 2 mm higher than now.
  * **Bottom:** a double-shear clevis on the upper half's tube, 8 mm gap. The inner ear is
    8 mm thick; on the left it is part of the gear chamber's wall. The outer ear is 5 mm
    and runs into the tube end's screw boss. The M3 x 20 goes in from outside. Its nut
    sits in a slot in the inner ear, open at the top. M3 washers shim the eye to the
    middle of the gap. The tube's top is cut away a little between the ears so the eye
    clears it.
  * **Top:** each eye is in double shear between the pillar and a 5.5 mm outer ear, with a
    6.5 mm spacer. The M4 x 30 goes in from outside. Its nut sits in a slot under the top
    bar, against the inside of the pillar.

**What holds the axle sideways: the A-frame.** Seen from above, it is a triangle. Its
base is the hinge pin, held in both pillars 51 mm apart, and its tip is the rod end on the
housing. The tip can swing up and down about the pin, but it can't move sideways without
bending the triangle. So the housing can't move sideways either. In roll it only swings
about the apex. The lower links don't help: with a rod end at each end, they would let
the axle slide sideways. A sideways push on a rear tyre goes tyre -> housing -> apex
clevis -> rod end -> A-frame -> hinge pin -> both pillars -> floor. That is why the apex
clevis has the buttresses and the hinge has the bosses. Any play at the apex is play of
the whole axle, so shim the apex ball tight in its 8 mm gap.

The **rear tower** is two pillars and a top bar. It stands on the rear floor on 4
countersunk M3 x 14 screws, up through the floor brace and the floor into M3 nylocs in hex
pockets in the tops of its feet. Each nyloc stands 1.4 mm out of its 2.6 mm pocket, and the
screw's tip 0.6 mm out of the nyloc. (They used to go into inserts, but a 6 mm insert would
break through a 5 mm foot, then into plain nuts with thread locker.) It carries the A-frame hinge, the shock eyes and the lower
links' tower clevises. The spine bolts on top of it.

Each pillar's wall has two windows (21 x 14 mm and 21 x 16 mm), and each window has a
**45 deg diagonal** across it, 5 mm wide and as deep as the wall (6 mm). The lower one rises
back from the window's bottom front corner, by the lower-link clevis. The upper one rises
forward from its bottom rear corner. They meet the rail between the windows below and above
the A-frame hinge boss. So each pillar is a truss instead of a frame round two open panels:
fore-and-aft loads from the lower links and the A-frame run along the diagonals instead of
bending the thin posts round the windows. At 45 deg they print without supports (a
corner-to-corner bar would lie at 34-37 deg).

The tower is also **bolted to the battery cradle**. A pad on each pillar's front face (9 x
22 mm, z 58-80) closes the old 2 mm gap to the cradle's rear wall down to 0.2 mm, so the
pillars can still drop in past the wall. Between the pads, a **front wall** (10 mm thick,
z 67-80) joins the two pillars, so the tower's front is closed too and the tower is a box.
Its underside is level with the roof of the cradle's driveshaft tunnel, 2 mm over the
driveshaft at full bump, and a 45 deg gusset at each end runs down to the pads' bottom.
Four M3 x 12 countersunk screws go in from inside the cradle, through its rear wall, into
M3 nuts in the front wall, and pull the joint shut. The nuts drop into slots in the
wall's top, with 4.4 mm of wall in front of each to take the pull (they used to be
inserts in the pads). The heads sit flush in the cradle's wall, clear of the battery. The
rear battery saddles stand only 5 mm in front of that wall, so each has a 7 mm slot, open at
the top, in front of the screws. Without them the outer left screw could not go in at all.
With the floor screws 40 mm lower, the tower and the cradle now form one box, so the
pillars no longer rock fore and aft on their feet. Below the pads, the lower-link clevises
still sit in the cradle wall's notches as before.

**Spine gussets.** The spine's deck used to stick out 76 mm behind the tower, held only by
its 4 bolts on the tower's top bar, with the tail hanging from its end. Now:

* A 4 mm **cross web** joins the backs of the two pillars, from the top bar down to 84 mm.
  It also ties the pillars together at the back.
* Two **triangular gussets** on the web, 8 mm wide, stand right under the spine's two ribs.
  Their top edge is 16 mm long and carries the ribs; their underside is at 45 deg.
* An **M3 x 20** goes down through the deck and each rib into an insert in each gusset. The
  ribs have an 8 mm boss round the bolt, because a 4 mm rib has no wall left round a 3.4 mm
  hole.

The deck now overhangs 58 mm instead of 76 mm. A downward load at the tail presses the ribs
onto the gussets, and the gussets push against the tower, so the 4 deck bolts no longer
pry against the top bar's back edge. The gussets stay 4.7 mm above the A-frame at full
bump.

**The tail** hangs from the deck's rear end on a **saddle**: an 18 x 48 x 14 mm block under
the deck, with slots that take the spine's ribs.

* Its top bears on the underside of the deck.
* **4 x M3 x 10** come down through the deck into inserts in its top, 2 on each side of the
  ribs.
* A sloping plate and two triangular **side webs** (4 mm, under the plate's edges) run from
  the saddle down to the bumper, so the tail is a channel instead of a plate on two thin
  bars. Both now run into the bumper: the plate used to stop 0.9 mm short of it and the webs
  0.5 mm, so the bumper with its two posts was a separate piece that touched nothing.
* The bumper's back face looks like a number plate, so it reads **MARIUNDER** with **3**
  under it. The letters are 8.6 mm tall with 1.5 mm strokes, engraved 0.8 mm deep in a narrow
  font that the generator draws from round-ended strokes (`TAIL_PLATE`, `STROKE_FONT`). The
  face prints on the bed, so the letters are slots in the first 4 layers. A paint pen makes
  them stand out.

Before, the tail had a 14 mm flange under the ribs, held by 2 x M3 x 20 down through the
ribs. The 3.4 mm holes left the 4 mm ribs about 0.3 mm of wall each side. The bolts now go
through the full-width deck. When a hit on the bumper tries to tip the tail, they hold it
with twice the lever (14 mm from the saddle's far edge instead of 7 mm), and the saddle's
slots hold the ribs from both sides, so the tail can't twist sideways. The saddle stays
8 mm above the axle housing at full bump.

Every rear bolt and nut is drawn in the model (`REF_axle_bolts` moves with the axle,
`REF_tower_bolts` stays with the tower), and the static check and `sweep_rear` include
them. The exception is the 4 chamber screws, which sit inside the housing.

### Front: TT-02 style lower arm and C-hub

* **Lower A-arm:** two bushings on one long M3 hinge pin, which runs through three hinge
  blocks of the front bulkhead (x 224-285 mm, axis 5.5 mm off the centre line, 38 mm up).
  The arm's tongue carries the C-hub, 37 mm out from the hinge axis (5 mm more than at
  first: room for the shock bridge, below). The legs are 10 mm tall from halfway out to the
  tongue, over the shock bridge where they bend most. Near the bushings they stay 8 mm,
  because they swing past the bulkhead there at full bump. Beside the middle hinge block the
  legs' roots end with the bushings, 0.3 mm clear of the block's faces. They used to run
  flush up to them and would have rubbed there.
* **C-hub:** a clevis on the arm tongue, on an M3 pin along X in double shear (M3 x 25 from
  behind, nyloc in front). Its ears are 5.5 mm thick. Its lower and upper plates hold two
  MR74ZZ bearings (4 x 7 x 2.5) for the kingpin.
  * Caster is 4 deg and KPI 6 deg.
  * Round each bearing the plate is spot-faced square to the kingpin, 11 mm across and flush
    with the bearing. The knuckle's bosses end square to the kingpin too, so the gap is an
    even 0.5 mm all round. Against level plate faces the kingpin's 7.2 deg lean made it a
    wedge: each boss's rim ran 0.13 mm into its plate on one side (rear-inboard below,
    front-outboard above) and stood 1.1 mm off on the other.
  * The lower plate is rounded about the kingpin, so the steered rim never touches it.
  * The deep block under the ears takes the landing load. It reaches to 1 mm from the
    kingpin axis, so the lower kingpin screw's head sits in an 8.6 mm counterbore in it,
    square to the kingpin and 0.5 mm clear of the head. Below the pin the ears are square on
    their outboard side and run flat into the block; their round bosses left a notch there.
    The arm's tongue stays between the ears, so it never reaches their width there.
  * The back wall joining the two plates is 5.5 mm thick (it was 3.5). That leaves the
    knuckle 1.1 mm to spare at full lock. A 2.5 mm pad on the inner face makes the middle
    of the wall 8 mm thick; it sits above the arm at full droop and below the upper link at
    full bump. A 3 mm gusset ties the wall to the underside of the upper plate, above the
    knuckle.
  * From about +13 mm of bump, the upper link's rod end tips down across the top of the
    upper plate and the wall, inboard of the clevis. A groove there, up to about 2.4 mm deep
    at the wall, gives it 0.5 mm of clearance up to 2 deg past the bump stop. Without the
    groove it would stop the wheel about 3 mm short of the bump stop.
* **Knuckle:** it turns on two 4 mm kingpins in the C-hub's bearings. It carries the wheel
  bolt (below) and an 18 mm steering arm, 10 mm wide at the root and 8 mm at the tip.
  * **Lower kingpin:** an ISO 7379 d4 shoulder screw, from below into an insert in the lower
    boss.
  * **Upper kingpin:** a 4 x 10 mm dowel pin pressed into the upper boss. The upper link's
    rod end passes only 0.5 mm above the plate there, so a screw head would hit it. The
    pin's top sits 0.6 mm below the plate's top face, about 1 mm under the rod end, which
    keeps it from creeping out.
  * A 2.6 mm channel runs along the kingpin axis from the lower insert to the pin, through
    the axle bolt's hole. A 2 mm punch pushes the pin out through it from below, and it lets
    the air out when the pin goes in. It takes two small notches out of the M5 nyloc's seat,
    so don't overtighten the axle bolt.
* **Upper link:** two M4 rod ends on a short M4 stud, 44.1 mm ball to ball. Both ends sit in
  double shear on M3 x 25 (12.9) bolts along X, with nylocs. Screw the ends in or out to set
  camber, about 1.5 deg per mm.
  * **Bulkhead end:** between the tower's 5 mm rear plate and 5.5 mm front plate. The bolt
    goes in from the front. Its nyloc sits in a slot in the hoop column, pushed in from the
    side. (It used to screw into an insert.)
  * **C-hub end:** between the C-hub's two 5 mm clevis plates, bolt from behind. Both
    plates stand on square feet, full width, on the C-hub's upper plate, which runs on
    under the front one. Before, the front plate stood on the upper plate's front edge by
    only 1.5 mm, and its rounded bottom corners narrowed that joint further. At worst the
    left tie-rod end passes 1.4 mm in front of the extension. The 3 mm gap that was left
    between this foot and the front end of the back wall is filled, so the front plate is
    tied straight to the wall. Nothing passes there: the nearest part, the left tie rod,
    stays about 3 mm away.
* **Shock:** bolted at both ends with M3 bolts and nylocs, both bolts along X like the arm's
  hinge pin, so the eyes only turn about their bolts. The 1/14 shocks work at a motion ratio
  of about 0.48 and set the wheel travel: fully extended at -11.5 mm, and at +16.5 mm on a
  **2.5 mm bump stop** on the shaft (5 M3 washers). So they use 60.5-74.0 mm of their
  58-74 mm stroke. Without the stop the longer arms would let the wheel up to about +21.7 mm,
  and at full lock the inner tyre would reach its arch from about +15 mm.
  * **Top:** the eye sits in double shear between two 5.5 mm hoop plates, on an M3 x 25
    put in from behind the hoop with a nyloc in front.
  * **Bottom:** the eye sits against the rear face of a bridge on the arm, where the ball
    stud was. The bridge runs along the bolt from the rear leg to the front leg and ends
    flush with the front leg's front face. An M3 x 30 (12.9) goes in from behind through a
    washer, the eye's pivot ball, a second washer and the bridge into an M3 nyloc. The nyloc
    sits in a slot open at the top, just behind the front leg's front face, with 3 mm of wall
    ahead of it. The bolt clamps the ball, and the eye swivels on it. This joint is in single
    shear: a second ear behind the eye would sweep through the front floor and the
    bulkhead's floor tab at full droop. With the eye 3.5 mm from the bridge, the bolt still
    has a safety factor of 3.5.
    * The bridge holds the bolt along 18.5 mm of hole and ties the two legs together under
      the shock. Taken with the bolt loose in its hole, the plastic at the rear of the hole
      bears 5.1 MPa at a 5 g landing (safety factor 4.0). The old 8 mm boss on the rear leg
      held the bolt in a 3.6 mm wall behind a plain nut: 9.7 MPa (2.1).
    * A bridge this long only fits because the lower arms are 5 mm longer than at first.
      On the old arms the C-hub's posts hit it from 5.5 mm of droop. Now nothing touches the
      C-hub before the shock is fully extended. The C-hub, the knuckle and the wheel all
      moved 5 mm out with the arm's tongue.
    * The front floor is 1.5 mm narrower beside the bulkhead's rear tabs, so the bolt heads
      clear it at full droop with full lock.
* **Front bulkhead:** stands on the front floor on 6 countersunk screws, up through the
  floor brace and the floor into inserts. It carries the hinge blocks, the shock hoop with
  the body's two front magnet posts, the upper-link tower and the servo cage. A bridge over the front
  bushings ties the front hinge block to the upper-link tower. It stands on the middle and
  front blocks over its full 18 mm width. It has to clear the bushings' swing between the
  blocks, 3 mm above their tops; over the blocks that height used to leave two 3 mm slits,
  and only an 8 mm rib tied the bridge to the front block. Before, the front block stood on
  its own, held only by its 2 floor screws, and a short piece of that bridge floated loose
  in the STL. The cage's roof over the upper-link tower is solid down to the hoop's top,
  with 2 inserts for the front brace.

Every front suspension bolt and nut is drawn in the model (`REF_front_bolts` on the
bulkhead, `REF_hub_bolts` on the C-hubs, moving with them in `sweep_front`). So are the
kingpins (with the wheel bolts in `REF_front_axles`, turning with the knuckles) and their
MR74ZZ bearings (in `REF_hub_bolts`). The
suspension's bolt holes, front and rear, are 3.2 mm instead of 3.4 mm, so the bolts and
the hinge pins don't rattle in them.

**Front brace.** The shock hoop used to reach the rest of the chassis only down through the
bulkhead's base and the 3 mm front floor. A brace (`front_brace.stl`, 26 g) now ties the hoop
and the upper-link tower straight back to the battery cradle:

* **Front end:** a 5 mm plate bears on the hoop's back face, with a block under it onto the
  hoop's column. Two M3 x 12 go in from behind, through the plate, into inserts in the back
  of the hoop.
* **Over the suspension's mounts:** the brace goes on forward over the shock tops and the
  upper-link tower.
  * The plate goes on up past the hoop's top.
  * A block as wide as the bar runs from the plate over the hoop's top, between the two
    body posts (2 mm each side). It ends against the servo cage's roof, so a push forward
    bears on the roof.
  * A 5 mm cap, 24 mm wide, lies on the cage's roof over the upper-link tower, as far as
    the cage's rear wall. Two M3 x 10 go down through it into inserts in the tower.
  * A gusset carries the bar's line up into the cap. It starts on the bar's top edge, 27 mm
    behind the hoop.
  * The cap and its bolt heads stay at least 7.2 mm under the hood.
* **Bar:** 10 x 12 mm, on the centre line, from the plate down over the motor straps to the
  mast. The strap bolts, at 25 mm off the centre line, stay reachable with a hex key.
* **Web:** a stiffening web under the bar, as wide as the bar. It runs from the lip at the
  back to the bottom of the front plate. Its lower edge stays 3 mm over the motor straps,
  then rises to the plate. The bar becomes a beam 19-24 mm deep instead of 12, about 4 to 8
  times stiffer in bending. The motor's wires have 7 mm between the motor's top and the
  web at the back.
* **Rear end:** a 4 mm foot lies on the sonar mast's base. The mast's 2 bolts (M3 x 14) go
  down through both and 6 mm into inserts in the cradle's front wall, through the whole
  insert. A lip hangs down in front of the mast base and the top of the floor's flange, so a
  push back from the front of the car bears on the flange instead of shearing the bolts.
* **The cradle's front wall** is 6.5 mm thick, up from 4 mm:
  * At 4 mm the wall was only as thick as the mast inserts' 4 mm holes, so the holes broke
    out of both faces and left nothing round the inserts. The flange's 4 inserts (5-6 mm
    long) stuck out of the back of the wall.
  * Now the mast's inserts sit down the middle of the wall, with 1.25 mm of wall each side
    of the hole, and the flange's inserts sit fully in it. The flange's M3 x 10 bolts end
    0.5 mm past the wall's back face, clear of the battery (3 mm past before).
  * The wall grew backwards, into the gap in front of the battery: its back face is now
    1 mm from the battery's end (3.5 mm before). The mast's base and the brace's foot grew
    back with it, so the bolt holes stay inside them.

With the floor, the hoop's column and the cradle's front wall, the brace closes the front
of the chassis into a frame. A frame model of the brace without its web and its cap (the
cradle held rigid, the joints taken as ideal) gives:

| 100 N load | Without the brace | With the brace |
|---|---|---|
| Up at the bulkhead's base (the front wheels' landing load) | 1.10 mm | 0.33 mm (about 3 x stiffer) |
| Fore and aft at the top of the hoop (shock and upper-link loads) | 3.69 mm | 0.05 mm (about 75 x stiffer) |

The bolted joints give a little, so the real gain is smaller, but the hoop no longer leans
on the floor alone. The brace clears the body, the sonar beam and the front suspension at
full travel, and its bolts are drawn in the model (`REF_brace_bolts`).

**The brace sits over the motor.** To lift the motor out, take out the brace's 6 bolts and
lift it off first.

**How stiff the upper link is.** The upper link only pushes and pulls along its length:
it has a ball at each end, so it can't be bent. Along its length it is steel, and the two
rod-end bodies are only 7 mm apart on the stud, so the link itself doesn't flex. What gives
is its ends: the play of the plastic rod ends on their balls, the bolts in their holes and
the plates that hold the balls. The plates are now thicker, the holes snug and both ends
on nylocs. To take out the rest:

* Lock the two rod ends against a thin M4 nut (DIN 439, 2.2 mm) between them, so neither
  can turn on the stud.
* Shim each ball tight in its 8 mm gap.
* If the plastic rod ends wear, aluminium M4 rod ends with a steel ball are the next step.
* **Front wheel:** the axle is an **M5 x 40 socket-head bolt** (45 mm overall, 18 mm plain
  shank), put in from the outside of the wheel. From the outside in:
  * The head, on an M5 washer, sits just outside the bearing bore in the centre of
    `rim_front.stl`, in the wheel's outer recess.
  * A **5 x 14 x 5 bearing** on the plain shank, pressed into the 14 mm bore from the hub's
    outer face, up to a 1.8 mm ridge in the middle of the bore.
  * Two M5 washers (2 mm together) between the two bearings' inner races. They sit in the
    ridge's 11 mm hole.
  * A second **5 x 14 x 5 bearing**, pressed in from the hub's inner face up to the ridge.
  * A fourth M5 washer, then a boss on the knuckle (11 mm across, 11.5 mm long) that
    reaches into the bore.
  * The thread runs through the knuckle into an **M5 nyloc** in a pocket on the knuckle's
    inner face. The tip ends 0.5 mm past the nyloc.
  * The bore sits 4.5 mm further out in the rim than at first, and the hub's inner stub is
    4.5 mm shorter, so the wheel sits 4.5 mm further in on the same bearings and the front
    track matches the rear (164 mm). The outer bearing ends 1 mm inside the hub's outer
    face. The tyre's centre now falls between the two bearings instead of outside them,
    and the scrub radius at the ground drops from about 29 to 25 mm: less kick through the
    steering and less load on the servo.

  Tightening the bolt clamps the inner races and the washers between them, from the head to
  the boss, so the bolt is rigid in the knuckle and only the outer races turn with the
  wheel. The ridge sits between the outer races, so a bearing holds the rim each way:
  * Pushed inward (the outside wheel in a turn): the ridge bears on the inner bearing.
  * Pulled outward (the inside wheel, or a knock on the tyre's inner side): the ridge bears
    on the outer bearing. The press fit only centres the bearings.

  The ridge is 0.2 mm thinner than the two washers, so tightening the bolt can't squeeze the
  bearings against it. The bearings sit on the plain shank; the thread starts 5 mm inside
  the inner one.

### Steering

* **Servo:** the MG996R hangs upside down across the car, just ahead of the front axle, in a
  cage on the bulkhead (4 M3 screws through its ears into inserts). Its spline is on the
  centre line.
* **Servo cage:** the frame is symmetric about the centre line, although the servo case is
  not (its spline is off-centre in the case).
  * A 4 mm post stands at each end, 37.8 mm out. On the short side, the ear shelf is
    carried out to its post.
  * A bar joins the two posts over the servo.
  * Two walls and a roof tie the top of the cage back over the upper-link tower to the shock
    hoop. The cage is braced against the hoop as well as the tower.
* **Yoke:** a printed yoke is screwed under the aluminium 25T disc horn (2 M3 and the spline
  screw). Both tie-rod ends sit on **one M3 screw through the yoke's top and bottom plates**,
  18 mm ahead of the spline, so that screw is in double shear. The left end sits above the
  right one, with a 1.5 mm spacer between them. Conical bosses keep the plates clear of the
  tilted rod ends.
  * **Thick top:** the tie rods pull 10 and 19 mm below the horn, so they twist the top plate.
    Ahead of the horn's rim the plate is now 7.5 mm thick and 20 mm wide (3.5 x 13 mm before),
    up to and including its corner with the web. With one rod taking the servo's whole stall
    force (60 N), a stress model of the yoke gave 14 MPa at most instead of 34, and the lower
    ball moved 0.6 mm sideways instead of 1.35. The corner itself went from 8 to 5 MPa: the
    weak place was the thin plate between the horn and the screw.
  * The tie-rod screw's head sits in a 6.5 mm counterbore, on the same seat as before, so the
    screw, the rods and the steering angles are unchanged. The thick top stays at least 1.5 mm
    from the servo and from the rods at full lock and travel.
* **Tie rods:** two M4 rod ends on an M4 stud, 59.5 mm (left) and 60.2 mm (right) ball to
  ball. They go to the steering arms. The ball on each arm sits on an M3 screw with the nut
  captured under the arm.
* **Ackermann:** about 75 % at the 30 deg lock. The arms are 18 mm long. Full Ackermann would put the right
  tie-rod end into the rim hub at full lock.

### Battery dock and contacts

The Parkside X12V's stem (the part that goes into a tool) is a rounded triangle round its
three cells, about 40 x 38 mm, with one flat side wider than the other two. Its + and -
plates lie in slots in the two narrower flats, open at the stem's end. Looking at the end
with the wide flat at the top, + is on the lower left and - on the lower right. (The T plate
on the wide flat is for the charger, and nothing touches it.) The battery lies across the
car, stem's end on the right and the wide flat (the one with the label) down, so + faces the
front and - the rear.

* **Dock:** a sleeve round the last 12 mm of the stem, on the cradle's right wall. It is
  0.5 mm clear of the stem, with a 2 mm lead-in at its mouth and an end wall the stem stops
  on. It stands on the right wall and slopes at 45 deg underneath where it reaches past it,
  so it prints without supports.
* **Contacts:** a cheek on each upper flat holds a spring-loaded contact square to the
  plate, 5 mm in from the plate's end:
  * An **M3 acorn nut** (DIN 1587, brass or nickel-plated) presses its dome on the plate.
  * It is screwed fully onto an **M3 x 20**, which slides in a 3.4 mm hole in the cheek.
  * A **compression spring** behind the nut (about 5 mm outside, 12-15 mm long, 0.5 mm
    wire) pushes it on with a few newtons. The pocket is 7 mm across.
  * Outside the cheek, an **M3 nut** on the screw clamps the wire's **M3 ring terminal**
    under the head. The nut is the stop: with the battery out, the dome stands 1 mm past
    where the plate will be. That assumes the acorn nut's thread is 4 mm deep. If the dome
    stands out further, put an M3 washer under the head.
  * The rear screw's head is 2.3 mm clear of the rear tower's shock ear behind it.
  * The two springs push the battery down. Along the car their pushes cancel, and neither
    pushes it out of the dock.
* **Polarity:** + and - stand raised on the dock's end wall, beside their contacts. Check
  them on your battery with a multimeter before you connect anything.
* **Current:** two domes on the plates suit the few amps an RC car draws. If they get warm,
  fit stiffer springs.
* **Wires:** 1.5 mm2 (16 AWG) with M3 ring terminals, from the contacts to the main switch
  and the electronics.
* **Putting it in:** the cradle has room for the battery 13 mm left of home. Lower it in
  there, then slide it right into the dock until it stops. The domes enter the plate slots
  at their open ends and ride up onto the plates. The saddles on the right hold the stem
  round its lower corners, so it lines up with the sleeve. Next to the collar they stay
  under the stem, leaving room for the latch tabs.
* **Shape:** the battery is 80 mm long: 45 mm of stem, a 25 mm collar (the latch housing
  with its buttons and the grey ring) and a 10 mm red cap. The stem's section was traced 1:1
  on graph paper. The cap is an oval, 48 mm wide and 52 mm tall as the battery lies in the
  car, with its centre about level with the stem's middle; it reaches 8 mm below the stem's
  flat and 6 mm above its ridge. The collar is drawn as a slightly smaller oval (46 x 50 mm).
  The collar and the cap's height on the stem (and the plates' positions) were taken from
  photos. Lidl lists the X12V 2 Ah packs at 185 g. Measure yours (see what to check, below).

### Battery clamp

The battery used to be held by two hook-and-loop straps through slots in the cradle's floor.
Now a printed frame (`battery_clamp.stl`, 35 g) holds it down. It is hinged along the top
of the cradle's left wall, on the side of the battery's thick cap end, and the strap slots
are gone.

* **Hinge:** a knuckle on top of the left wall at each end of the cradle (x 84-91.5 and
  140.5-148.5 mm), each on a 60 deg gusset down the wall's outer face. The clamp's tube fills
  the gap between them. An **M3 x 70** pin goes through all three, head at the rear, nyloc
  at the front.
* **Frame:** an arm up from each end of the tube, a cross bar over each side of the
  battery, a rail over the cap on the left, a rail over the stem's ridge on the right, and a
  12 mm beam along the middle of the collar's top. The arms are 10 mm wide along the tube and
  5 mm thick. A gusset outside each arm's foot runs 14 mm up it from the tube's outer side. The
  arm's inner face runs into the tube in an 8 mm radius (it ended in a square 1 mm step before).
  Inside each top corner an 8 mm gusset sits under a corner plate, so the arms' joints to the
  tube and to the cross bars are no longer bare corners. The faces that press on the battery stand
  1.5 mm clear of it. 2 mm foam tape on them takes up the battery's tolerance and stops it
  rattling. The saddles under the cap are shaped to its oval and stand 1.5 mm clear of it,
  with the same foam tape. Their tops are flat, at least 2 mm wide (they ran out to a knife edge
  before), and the front saddles are joined to the cradle's front wall, where there was a 2 mm slot.
* **Pusher:** a 6 mm pad hangs from the cap rail onto the cap's end, so the battery can't
  back out of the dock. Closing the clamp pushes the battery the rest of the way home if it
  isn't. With the battery 13 mm short of home, the pad meets the cap's end, low down, at
  51 deg open (35 deg at 8 mm, 3 deg at 2 mm). With the battery home it doesn't touch it.
* **Two screws hold it shut.** Both heads point up, so a hex key reaches them from above
  once the body is off.
  * **Rear:** the centre beam runs back over the cradle's rear wall onto a lug on the front
    of the rear tower's top bar (11 x 14 mm, its underside at 45 deg). An **M3 x 16** goes
    down through the beam's end into an insert in the lug, with 3 mm of the beam behind it (0.8
    before). The head sits in a 6.6 mm counterbore, ahead of the spine's front edge, 6 mm clear
    of the HW-039.
  * **Right:** a tongue runs from the right rail over the dock onto a boss on its end wall.
    An **M3 x 10** goes down through the tongue into an insert in the boss.
* **Opening:** undo the 2 screws and swing the clamp up and over to the left. Past 90 deg
  the battery slides 13 mm left, out of the dock, and lifts straight out. Let go and the
  clamp falls on to about 187 deg, where it rests against the outside of the cradle's left
  wall, out of the way. Nothing is in its way over the whole swing.
* **Stiffness:** the cradle used to be an open-topped box. The clamp closes its top: it
  ties the top of the left wall (the hinge, along the whole battery), the dock on the right
  wall (the latch) and the rear tower's top bar (the lug) together, so the walls can't
  spread and the tower's top is held to the cradle as well as its pads. The hinge's front
  knuckle sits on the cradle's front wall, where the front brace's foot is bolted down. The
  joints are a pin and two screws, so no number is worked out for the gain.
* **Why it isn't screwed to the front brace:** the brace's foot sits on the sonar mast's
  base, between the mast's two posts and under its head. Nothing that swings on the hinge
  can reach in there to be screwed to it.

The clamp clears the body and the spine. Its pin and screws are drawn in the model
(`REF_clamp_bolts`), and so are the contacts (`REF_dock_contacts`). The static check and
`sweep_rear` include them.

### HC-SR04 behind the windscreen

The sensor looks out through the open windscreen from a holder on two posts. The posts are
bolted to the top of the battery cradle's front wall, and the same 2 bolts clamp the front
brace's foot on the mast's base. The can faces are 170 mm above the
ground and 155 mm behind the front bumper. The holder tilts the sensor **10 deg up**, so the
beam passes over the hood.

* **Beam check:** the beam is 15 deg half angle from the 16 mm can face. It just clears the
  hood, by about 1 mm, and a hood that close would only be grazed, which reflects the sound
  away. Being high up, the sensor does not see the floor either.
* **Low obstacles up close are missed.** The lowest point the beam reaches is about 126 mm
  at 25 cm in front of the car, 104 mm at 50 cm and 61 mm at 1 m.

The firmware subtracts the 16 cm setback (`SONAR_SETBACK_CM` in
[car_firmware/rc_car/config.h](../car_firmware/rc_car/config.h)), so its distances count from
the front of the car.

### Tyres

The tyres are printed in TPU (95A) to fit `rim.stl`. `rim_front.stl` and `rim_rear.stl` keep
its seat. The rim is a plain 62 mm seat, 35 mm wide between two 0.5 mm lips, with a 1 mm
ridge in the middle.

* **Size:** 103.4 x 40.7 mm, 10 % bigger than the first 94 x 37 mm tyres. The chassis was
  laid out for 94 mm. The axles stay where they were, so the bigger tyres stand the whole
  car 4.7 mm higher. The rim is the same, so all the extra size is rubber: the tyre is
  21 mm deep from the seat to the tread (16.3 mm before), and each side stands 1.85 mm
  proud of the rim's edge (flush before).
* **Fit:** the bore is 61.4 mm, so the tyre stretches 0.6 mm onto the seat. A groove inside
  snaps over the rim's centre ridge, and the sides reach over both lips, so the tyre can't
  walk off sideways.
* **Tread:** staggered lateral grooves, 3 mm deep, 18 per side, run from each shoulder to just
  past the centre line. The pattern isn't directional, so all four tyres are the same. The
  shoulders are rounded (5 mm).
* **Cushioning:** the model is solid. Low gyroid infill in the slicer makes it a soft,
  foam-like tyre (settings below).

**What the bigger tyres changed.** The chassis and the suspension are the same, and the
axles sit where they did on the chassis.

* The car stands 4.7 mm higher: 34.7 mm under the floor instead of 30.
* The body sits 5.5 mm higher on the chassis (see the layout, above). The front body posts,
  the tail's body post and the sonar mast are 5.5 mm taller to match.
* The steering lock is 30 deg instead of 35. Past 30 deg, the front tyre on the inside of
  the turn touches the front floor beside the motor (at full droop) and the front motor
  strap (at full bump). At 30 deg they kept 0.8 and 1.6 mm, and now, with the kingpins 5 mm
  further out (see the shock's bottom mount), 2.8 and 5.1 mm. The turning circle grows from
  about 1.02 to 1.15 m.
* Each tyre is about 27 g heavier (76 g). That took the rear axle and the front axle bolts
  from a safety factor of 2.0 to 1.9 (see the strength table for what they are now).
* The CG is 72.8 mm above the ground instead of 69.1.
* The sonar sits 10 mm higher, so the lowest point its beam reaches ahead of the car is
  about 10 mm higher too.

### The body

`car_upper_body.stl` (201 mm long as supplied) is scaled to **165 %**. It is turned upright:
the belt line is level and the nose rakes down. The shell's lowest point is 90.9 mm above the
ground, and the hood sits about 5.1 mm above the servo cage.

**Mounting (6 pairs of magnets, no screws and no holes in the hood):**

* **Front:** two posts on the front shock hoop hold a 10 x 3 mm magnet each, 42 mm apart,
  3.3 mm under the hood. A second magnet, glued inside the hood, sits on each one. (It used
  to be two countersunk screws through the hood.) The body is tipped 1 mm nose-down about the
  tail's magnets, so the posts are 1 mm shorter than the level body would need.
  * The posts lean out at 45 deg to their heads, because the front brace goes in from above
    between them. They need no supports.
  * Each head has a rim round the hood's magnet, to 0.8 mm under the hood. It keeps the hood
    from sliding, because magnets hold much less sideways than straight up. The rim's inside
    is a cone, so the hood finds its place and still tilts off.
  * Each pair pulls about 15 N (worked out for N35 magnets with paint between them, not
    measured), so about 30 N holds the front down.
* **Rear:** two posts on the tail reach the engine lid, 35 mm apart, so the body can't rock
  sideways on a single point. Each post's top is square to the lid's slope (about 62 deg)
  and sits 3.3 mm under it. A 10 x 3 mm magnet in each top holds a second magnet glued
  inside the lid, with about 1 mm of epoxy.
* **Middle:** a bar (`body_bar.stl`) ties the two doors together just over the battery clamp,
  and two magnets hold it down on the clamp.
  * It is 10 mm wide and 4 mm thick, with a 3 x 6 mm rib along its top. The span is 150 mm.
    Without the rib the magnets would bend it about 18 mm before they let go; with it, about
    2 mm (worked out for hinged ends; glued ends bend less). The rib's top stays 2 mm under the
    window sills.
  * Each end has a pad, 20 x 20 mm, glued to the flat inside of the door with 0.5-1 mm of
    epoxy, and a gusset under the bar.
  * Its 2 magnets are 56 mm apart. They sit 1 mm deep in seats in the clamp's top, over
    the clamp's two magnets: one in the cap rail, one in a pad on the right rail. So the
    doors can't slide sideways or rattle.
  * It is a separate part, so the body still prints as it comes.
  * Run the sonar's cable through the gap beside the clamp's centre beam, under the bar, so
    the bar doesn't pinch it.
* **Battery change:** hold the chassis down with one hand and pull the hood up. The front and
  the middle pairs let go almost together, at up to about 45 N at the hood (worked out), which
  is more than the car weighs. Then lift the body off the tail's posts. The bar comes off with
  it. Then undo the
  battery clamp's 2 screws and swing it open to the left. Slide the battery 13 mm left, out
  of its dock, and lift it out. Put the new one in the same way, and close the clamp.

## Suspension check: travel, clashes and weak points

The generator moves the real parts through their travel and tests every pair for
interference (`sweep_front`, `sweep_rear`). It also reports the kinematics and the
hand-calculated stresses (`check`).

**Swept with no collisions:**

* **Front:** the yoke at -30, 0 and +30 deg, each with the wheel at ride height and at the
  shock's two ends, both sides. Straight ahead the ends are at -11.5 and +16.5 mm. At full
  lock the inner wheel reaches -12.9 / +15.1 mm and the outer -10.7 / +17.1 mm.
* **Rear:** heave -13 and +11.3 mm, roll +-12 deg on the bump stops (+4.5 mm heave), and two
  mixed poses: (+7.7 mm, +6 deg, on the stops) and (-9 mm, -6 deg).
* **Static:** no interference in the assembled car.

**Front kinematics** (wheel travel from ride height):

| | -11.5 (droop) | -5 | +5 | +10 | +16.5 (bump) |
|---|---|---|---|---|---|
| Camber (deg) | +1.0 | +0.3 | -0.2 | -0.1 | +0.2 |
| Track change (mm) | -3.5 | -1.1 | +0.5 | +0.4 | -0.8 |
| Bump steer L / R (deg) | +2.8 / -3.3 | +0.9 / -1.1 | -0.5 / +0.6 | -0.5 / +0.6 | +0.1 / -0.2 |
| Shock length (mm) | 74.0 | 70.9 | 66.0 | 63.6 | 60.5 |

The arms are 5 mm longer than at first, so camber, track and bump steer all change a little
less per mm of travel. The bump steer stays under about 1 deg from -5 to +16.5 mm. It rises
to about 3 deg only in the last few millimetres of droop, when the wheel is nearly unloaded.
The tie-rod ends swivel 17.1 deg at most (the outer wheel at full lock and full droop), and
the upper-link ends 3.9 deg.

The longer arms also lower the shocks' motion ratio from about 0.55 to 0.48. The same
springs then feel about a quarter softer at the wheel. If the front sits low, add spring
preload or fit stiffer springs.

**Rear kinematics:**

| | -13 (droop) | 0 | +10 | +11.3 (bump stop) |
|---|---|---|---|---|
| Shock length (mm) | 86.7 | 80.7 | 75.7 | 75.0 |
| Driveshaft joints (deg) | 9.3 / 9.6 | 3.3 / 3.3 | 0.7 / 1.3 | 1.1 / 1.9 |
| Axle moves forward (mm) | 2.6 | 0 | -0.2 | -0.2 |

At 12 deg of axle roll, on the bump stop (+4.5 mm heave, wheels at +21.5 and -12.4 mm), the
shocks are at 75.0 and 82.6 mm. The axle steers 0.33 deg and moves 4.2 mm sideways.

**Strength** is checked for two cases:

* A **5 g landing** on all four wheels with the body on (2.52 kg). The printed parts weigh
  what their walls, skins and infill come to. They used to count at half their solid weight,
  which left out about 0.2 kg.
* **Full servo stall** (1.1 N m) into one steering arm.

The PETG allowable is 20 MPa across the layers. Steel bolts are taken at half their yield
strength.

| Part | Stress | Safety factor |
|---|---|---|
| Rear axle, 3 mm, at the outer bearing (purchased) | 326 MPa | **1.4** |
| Housing tube at the chamber | 10.1 MPa | 2.0 |
| Rear tower pillar root | 3.2 MPa | 6.2 |
| A-frame apex M4 stud (1.5 g sideways) | 34.8 MPa | 8.6 |
| A-frame apex clevis ear, 12 x 5.5 mm (1.5 g sideways) | 2.0 MPa | 9.8 |
| Front floor at the flange: 60 x 3 mm plate + 2 gusset webs | 1.7 MPa | 11.7 |
| Front floor between the motor saddles: 60 x 3 mm plate + 2 rails 4 x 14 mm | 10.1 MPa | 2.0 |
| Front floor at the lightening hole: 30 x 3 mm plate + 2 rails | 6.2 MPa | 3.2 |
| Battery cradle at the side-wall windows: floor, wall strips, tunnel webs | 3.1 MPa | 6.4 |
| Front lower arm leg at the shock bridge, 7 x 10 mm | 5.1 MPa | 3.9 |
| Front shock bottom bolt: M3 **12.9**, single shear with a 3.5 mm lever | 143 MPa | 3.5 |
| Front shock bridge: bolt bearing at the rear of its 18.5 mm hole (bolt taken loose) | 5.1 MPa | 4.0 |
| Front hinge pin M3, bending between the blocks | 81 MPa | 3.7 |
| Front shock hoop crossbar | 1.8 MPa | 11.1 |
| C-hub block under the ears | 1.5 MPa | 13.5 |
| Front axle bolt M5, thread at the knuckle face (taken as stainless A2-70) | 105 MPa | 2.1 |
| Steering arm root, 10 x 9 mm, at servo stall | 7.2 MPa | 2.8 |
| Tie-rod screw on the steering arm: M3 **12.9**, single shear with a 5 mm lever | 226 MPa | 2.2 |
| Yoke web, 15 x 6 mm | 7.3 MPa | 2.7 |

The other shock bolts and the lower-link, kingpin and yoke bolts all have safety factors
over 40.

The floor rows treat the front floor as a cantilever off the battery cradle, carrying both
front wheels' landing load. They take no credit for the parts ahead of the section, for
the front brace, which carries part of that load straight to the cradle, or for the floor
brace, which is only screwed on (it now runs under the flange's joint too). So the real stress is lower. Before the ribs, the bare 3 mm plate came out at about 50 MPa between
the saddles and 75 MPa at the lightening hole: the weakest place in the chassis.

**Changes from the first version:**

* **Ground clearance and travel:**
  * The floor is 34.7 mm up instead of 16 mm (30 mm from the chassis, 4.7 mm from the
    bigger tyres).
  * The front has -11.5 / +16.5 mm of wheel travel.
  * The rear has -13 / +11.3 mm (on 5 mm bump stops), and the axle rolls +-12 deg instead
    of +-6 deg.
* **Rear axle:**
  * The pinion bearings sit in their own carrier (5 mm flange, 3.2 mm wall round the
    bearings), and shims set the mesh. Its 4 screws are 32 mm apart across the car.
  * Every link is in a double-shear clevis, and so is each end of the shocks.
  * The parallel lower links have rod ends at both ends.
  * The housing halves are bolted around the gear chamber and at both tube ends, the
    screws in solid blocks and bosses. The tube-end screws go through to nylocs.
  * The mounts are thicker: 5.5 mm ears (7 mm for the lower links' inner ears at the
    housing), box clevises for the lower links, a buttressed apex clevis and bosses round
    the A-frame hinge. Where there is no room for a spanner, the nut sits in a slot.
* **Rear spine and tail:**
  * The spine's ribs sit on two triangular gussets on a cross web at the back of the rear
    tower, bolted through rib bosses.
  * The tail hangs on a saddle round the ribs, with 4 bolts through the deck instead of 2
    through the thin ribs. Side webs make it a channel down to the bumper.
* **Front:**
  * The knuckle used to swivel on two rod-end balls on single-shear studs. It now turns on
    steel kingpins in ball bearings (a shoulder screw below, a dowel pin above), in a C-hub
    pinned in double shear.
  * The C-hub's plates are spot-faced square to the kingpin round the bearings. Their faces
    were level, so the leaning kingpin's bosses rubbed them on one side.
  * The upper kingpin is a dowel pin, not a second shoulder screw: the screw's head hit the
    upper link's rod end at every point of the travel. The lower screw's head overlapped the
    C-hub's deep block and now sits in a counterbore. The kingpins and their bearings are
    drawn, so `check` and `sweep_front` see them.
  * The lower arm runs on one pin through three hinge blocks.
  * The upper link and the shock eyes are held in double shear at the chassis end. The
    shocks' bottom eyes are bolted to the arms (M3 12.9 through a bridge between the arm's
    legs into a nyloc, clamping the eye's pivot ball) instead of snapped onto ball studs.
  * Each front wheel runs on two 5 x 14 x 5 bearings, one each side of a ridge in a printed
    rim (`rim_front.stl`), on an M5 socket-head bolt clamped through a boss on the knuckle.
  * The mounts are stiffer: 5.5 mm C-hub ears and hoop plates, the ears square below the pin
    into the C-hub's deep block, a thicker C-hub back wall (5.5 mm, 8 mm at its pad) with a
    gusset under the upper plate and a groove on top that clears the upper link at full
    bump, the C-hub's upper clevis plates on square feet over a longer upper plate, thicker
    upper-link clevis plates at the bulkhead (5 and 5.5 mm), taller lower-arm legs and a
    wider steering-arm root. The upper link's chassis end is bolted through to a nyloc
    instead of an insert, and the front hinge block is joined to the tower by a bridge that
    stands on the middle and front blocks over its full width.
  * A brace ties the shock hoop and the upper-link tower back over the motor to the battery
    cradle (4 bolts at the front, 2 at the back). A web under its bar makes it a deep beam,
    and a cap carries it on over the hoop and the tower.
  * The suspension's bolt holes are 3.2 mm, front and rear, so nothing rattles.
* **Steering:**
  * The printed tie rods on M2 screws are gone. Both tie rods are now rod ends on one
    double-shear screw through a printed yoke, which sits on an aluminium horn.
  * The steering-arm screw is grade 12.9.
  * The servo's output shaft still takes a 60 N side load at stall (765 N mm), so use the
    **metal-gear MG996R and an aluminium horn**.
  * The servo cage is symmetric and braced back to the shock hoop.
* **Floor:**
  * Rails along the front floor's edges, solid gusset webs from the flange onto the floor
    instead of two thin bars, and X ribs beside the motor.
  * Webs along the driveshaft tunnel, from the battery cradle's rear wall to its front wall
    through the saddles, and X ribs in the cradle's bays.
  * A separate brace screwed under both floors, from the rear tower's feet to the front of
    the bulkhead, across the joint between the floors.
  * The rear tower is bolted to the cradle's rear wall (4 x M3, gap closed from 2 mm to
    0.2 mm), through a front wall that joins its pillars over the driveshaft.
  * The rear tower's 4 floor screws and its 4 tie bolts to the cradle go into nuts instead
    of inserts.
  * A 45 deg diagonal across each of the 4 windows in the rear tower's pillars, so each
    pillar is a truss.
  * The cradle's front wall is 6.5 mm thick instead of 4, so the inserts for the sonar mast
    (and the front brace's foot) and for the flange sit fully in it.
* **Motor mount:** three 10 mm straps instead of two 6 mm ones, bolted down with M3 x 16
  into nylocs in slots in the saddles instead of into inserts.
* **Battery:** a hinged clamp over it instead of two hook-and-loop straps. It screws to the
  rear tower's top bar and the cradle's right side, and closes the cradle's open top.
* **Battery contacts:** a dock on the cradle's right wall takes the battery's connector end,
  with a spring-loaded contact on each of its + and - plates. It replaces the slots in the
  right wall for spring contacts. The clamp's pusher holds the battery home in the dock, and
  its latch screws down onto the dock.
* **Track and body:**
  * The track is wider, 164 mm front and rear: deeper hex sockets in the rear rims, a 3 mm
    longer housing tube each side, the front bearings 6 mm further out on the axle bolt and
    front lower arms 5 mm longer, less 4.5 mm in the front rims.
  * The body sat 12.5 mm lower, just over the servo cage. The bigger tyres then put it
    back up 7.5 mm, and the rear shocks' bump stops let it come 2 mm back down.
* **Tyres:** 10 % bigger, 103.4 x 40.7 mm instead of 94 x 37 mm. The car stands 4.7 mm
  higher, and the steering lock is 30 deg instead of 35.

**What is left:**

* **The 3 mm rear axle** is the most loaded part (safety factor 1.4, down from 2.4 with the
  wider track, the heavier rear and the bigger tyres). That is under the 1.5 the strength
  check asks for, so `check` marks it WEAK: it holds up to a landing of about 4.5 g with that
  margin. It is purchased and cannot be thicker, and it is why the track stops at 164 mm.
  Every 100 g off the car gives back about 0.06. Keep a spare axle.
* **The most loaded printed parts** are the housing tube (safety factor 2.0), the yoke web
  (2.7) and the steering arm root (2.8, up from 1.8). The front shock mounts went from 2.1
  to 4.0 with the bridge. The yoke's top plate is lower still at its worst point: 1.4 in the
  stress model with one rod taking the servo's whole stall force (0.6 before it was
  thickened). Print the knuckles, the yoke and the housing halves at 100 %
  infill.
* **The most loaded bolts** are the front axle bolts (2.1, taken as stainless A2-70) and
  the steering-arm screws (2.2, grade 12.9). A steel 12.9 axle bolt would double the
  axle bolts' margin.
* **The CG is higher** (72.0 mm, 82.0 with the body). That is the price of the clearance, the travel and the
  bigger tyres.
* **Little margin at the arches.** On their bump stops at full axle roll, the rear tyres
  clear theirs by about 0.5 mm (about 9 mm straight). On its bump stop at full lock, the
  front tyre on the inside of the turn clears its arch by about 1.4 mm. Without the bump
  stops they would rub (see the values to confirm).
* **Less steering lock.** 30 deg instead of 35, so the turning circle is about 1.15 m
  instead of 1.02 m. At 30 deg the front tyre now leaves 2.8 mm to the front floor
  and 5.1 mm to the front motor strap, so a little more lock may fit. That hasn't been
  checked.

## Files

| File | What it is |
|---|---|
| [car_chassis_generator.py](car_chassis_generator.py) | The parametric generator (Fusion Python API). Every dimension is a parameter at the top |
| [stl/](stl/) | The 29 printable parts, one STL each, in **car coordinates** (orient them in the slicer, see below) |
| [scan_prints.py](scan_prints.py) | Scans the STLs for thin walls, slits and ribs that stop short of the wall they should join (see [Running the generator](#running-the-generator)) |
| [car_chassis_assembly.step](car_chassis_assembly.step) | The whole assembly (printed parts + stand-ins for the purchased parts) for other CAD tools |
| [car_chassis.f3d](car_chassis.f3d) | Fusion archive of the generated design, with the rims and the scaled body |
| [renders/](renders/) | The pictures above |
| `reference_meshes/` | The scaled body, written by the generator on each run. Not needed for printing; git-ignored |

## Printed parts

PETG is a good default: 0.2 mm layers, 4 walls, 40 % gyroid infill. Print the parts that
take crash and steering loads at **100 % infill**, or in PA-CF or ASA if you have it:

* knuckles
* C-hubs
* lower arms
* steering yoke
* A-frame
* both housing halves

Volumes and masses come from the generator. It weighs the parts as printed: 4 walls of 0.42 mm,
5 solid layers top and bottom and 40 % infill, or solid for the parts in this list.

| STL | Qty | Volume | Print it | Notes |
|---|---|---|---|---|
| floor_rear | 1 | 170 cm3 | Floor on the bed | Battery cradle with webs along the driveshaft tunnel and floor ribs, rear tower seat, 6.5 mm front wall. 2 hinge knuckles on top of the left wall for the battery clamp, each on a 60 deg gusset. The battery's dock on the right wall: its sleeve's roof is 30 deg off vertical with an 11 mm bridge along the ridge, the contact pockets print as holes, and it slopes at 45 deg underneath past the wall. 4 countersunk holes in the rear wall for the tower tie bolts. Inserts: 4 for the flange, 2 for the mast (in 8 mm deep holes, for the longer bolts), 1 in the latch boss on the dock's end wall, 2 from below in the middle saddle for the floor brace |
| floor_front | 1 | 64 cm3 | Floor on the bed | Flange with gusset webs, edge rails, 3 motor saddles (a nyloc slot in each side) with X ribs between them, front bulkhead seat, keel between the arms, bumper with 2 gussets and 3 openings for its pad. 4 inserts from below in the rear and front saddles, for the floor brace |
| bumper_pad | 1 | 17 cm3 (about 6 g) | **TPU 95A**, front face on the bed, pins up, no supports. 3 walls, 12-15 % gyroid | Soft pad for the front bumper, with 3 split pins that snap into its openings |
| floor_brace | 1 | 29 cm3 | Flat, countersinks on the bed. It is 238 x 52 mm: on a 220 mm bed, lay it diagonally | Plate under the rear tower's feet, rails with an X in each of the battery cradle's two bays and under the front floor, strip under the keel, front cross member; 4 mm thick. 16 countersunk holes |
| battery_clamp | 1 | 38 cm3 | **Flip**: top on the bed, supports under the hinge tube | Frame over the battery: hinge tube, 2 arms gusseted at both ends (the gussets need no supports), 2 cross bars, 2 rails, the pusher, the seats for the body bar's 2 magnets, a centre beam with a tongue onto the rear tower's lug and a latch tongue onto the dock. 3.4 mm holes for the hinge pin and the 2 screws; no inserts |
| motor_strap_rear / _mid / _front | 1 + 1 + 1 | 3 cm3 | On the flat ring face | 10 mm wide. Pocket in each side block for the bolt head |
| rear_housing_lower | 1 | 25 cm3 | **Flip**: split face on the bed, clevises up | Bearing seats print as holes. A slot for an M3 nut in each inner lower-link ear |
| rear_housing_upper | 1 | 24 cm3 | Split face on the bed | 4 inserts for the chamber screws, and a hex pocket for a nyloc in the top of each tube-end block. A slot for an M3 nut in the top of each inner shock ear |
| pinion_carrier | 1 | 4.9 cm3 | Flange on the bed | Both pinion bearings. The roof of the driveshaft cup's pocket is a short bridge. Its 4 inserts go in the pad on the chamber's front wall |
| rear_tower | 1 | 66 cm3 | Feet on the bed, 5 walls | Bridges above every eye, below the lower-link eyes, under the cross web at the back (45 mm between the pillars) and under the front wall (27 mm between its 45 deg gussets). The undersides of the spine gussets, of the battery clamp's lug (on the front of the top bar) and of the diagonals across the pillars' windows are at 45 deg. A slot for an M4 nut under the top bar at each shock bolt, 4 in the top of the front wall for the cradle tie bolts, and a hex pocket for one in the top of each foot. Inserts: 4 on top for the spine, 2 in the spine gussets, 1 in the clamp's lug |
| a_frame | 1 | 6.5 cm3 | As in the car (it is nearly flat), supports under the hinge tube and the apex block | The M4 bolt's head is captured in a hex pocket in the apex block |
| rear_spine | 1 | 25 cm3 | **Flip**: deck on the bed, ribs up | Electronics deck, 10 mm M3 grid. An 8 mm boss on each rib for the gusset bolt |
| tail | 1 | 46 cm3 | Bumper's back face on the bed (the engraved lettering prints as slots in the first layers): the plate, the side webs and the posts' front chamfers then rise at 45 deg or steeper. Supports only under the saddle's back face | Rear bumper with MARIUNDER 3 engraved in its back face, 2 magnet posts, saddle with slots for the spine's ribs. 4 inserts in the saddle's top |
| front_bulkhead | 1 | 99 cm3 | Base on the bed, supports under the servo-cage shelves, the cage roof, the hoop and the bridge over the front bushings | 14 inserts: 6 in the base, 4 on the servo shelves, 4 for the front brace (2 in the back of the hoop, 2 in the top of the cage roof over the upper-link tower). A magnet pocket in each body post. A slot in each side of the hoop column for an upper-link nyloc |
| lower_arm_L / _R | 1 + 1 | 6.9 cm3 | Flat side down, small supports under the bushings | The shock bridge between the legs, with a slot in its top at the front leg for an M3 nyloc |
| c_hub_L / _R | 1 + 1 | 6.9 cm3 | As in the car (kingpin vertical, so the bearing seats print round), supports under the upper plate and under the lower plate's outer end, round the screw counterbore | The back wall's pad and the gusset under the upper plate have 45 deg undersides |
| knuckle_L / _R | 1 + 1 | 5.4 cm3 | As in the car, supports under the steering arm and the wheel boss | 1 insert in the lower boss, for the kingpin screw. A 4 mm hole in the upper boss for the dowel pin (a press fit), with a 2.6 mm channel down the kingpin axis. Pocket for the M5 nyloc on the inner face |
| steering_yoke | 1 | 6.5 cm3 | On the web ("lay on face"), no supports | |
| sonar_mast | 1 | 11 cm3 | Front face of the holder plate on the bed | HC-SR04 holder, tilted 10 deg up |
| front_brace | 1 | 31 cm3 | On its side, foot and lip on the bed, supports under the bar, its web and gusset, the front plate and the cap. The bar's load then runs along the layers | Sonar mast's base to the hoop, over the motor, with a stiffening web under the bar, then on over the hoop and the upper-link tower |
| body_bar | 1 | 14 cm3 | On its rear face (the long flat side with the rib), no supports. The layers then run along the bar | Ties the body's doors together over the battery clamp. 2 magnet pockets in the bosses under it; the end pads are glued to the doors |
| tyre | **4** | 208 cm3 (about 76 g at the settings below) | **TPU 95A**, lying flat, no supports | 103.4 x 40.7 mm. One STL: print it four times |
| rim_front | **2** | 56 cm3 | Like `rim.stl` | The two front rims: 14.1 mm seats for two 5 x 14 x 5 bearings, one pressed in from each face against a 1.8 mm ridge in the middle of the bore. The bore sits 4.5 mm further out in the rim, so the wheel sits 4.5 mm further in |
| rim_rear | **2** | 65 cm3 | Like `rim.stl` | The two rear rims. The 5 mm hex socket is 10 mm deeper, so the wheel sits 10 mm further out on the axle |

**Tyres (TPU 95A):**

* 0.2 mm layers, 3 walls, 3 top and bottom layers.
* **12 % gyroid** infill. More infill makes a harder tyre.
* 20-30 mm/s.
* Retraction short or off.
* No supports. The step over the rim lips is a 1.3 mm overhang.

**Body:** print `images_rc_car/car_upper_body.stl` at **165 %**. In its supplied (tilted)
orientation it needs a 175 x 215 x 285 mm build volume. On a smaller printer, use the
slicer's cut tool with dowel connectors to split it across the roof behind the doors, then
glue the halves.

## Purchased parts and hardware

**Parts you specified:**

* Rear axle (3 mm, crown gear, 5 mm hexes) with its pinion.
* Bearings: 4 axle bearings (3 x 6 x 2), 2 pinion bearings (4 x 7 x 2), 4 front wheel
  bearings (5 x 14 x 5, size 605).
* 2 front axle bolts: M5 x 40 socket head (45 mm overall, 18 mm plain shank).
* TF2 driveshaft and motor coupler.
* Drive motor (40 x 64 mm).
* MG996R servo. Use the metal-gear version, with an **aluminium 25T disc horn**.
* 2 front shocks (1/14, 74/58 mm) and 2 rear shocks (87/70 mm).
* 2 blue rods.
* 4 ball-headed bolts. None are used now (see below).
* M4 rod ends.
* Rims: printed from `rim_front.stl` and `rim_rear.stl` (above), which are made from your
  `rim.stl`. The tyres are printed too.
* Parkside X12V battery (the 2 Ah PAPK 12 A1 was measured).

**New parts:**

* 4 x **MR74ZZ** bearings (4 x 7 x 2.5) for the kingpins.
* 2 x **ISO 7379 shoulder screws**, d4 with an M3 thread and a 5 mm shoulder (head up to
  8 mm across), for the lower kingpins.
* 2 x **dowel pins 4 x 10 mm**, ISO 2338 h8, so they slip through the bearings, for the
  upper kingpins.
* **Kingpin shims**, 4 mm bore and about 5.5 mm outside, so they touch only the bearings'
  inner rings: about 1 mm per knuckle, in 0.1-0.3 mm sizes.

**Rod ends.** Every rod end is an M4-thread rod end like the black one in the photos, with
the ball on an **M3** screw. The design needs **11**; you have 10:

| Use | Qty |
|---|---|
| Front upper links (2 per side, on a short M4 stud) | 4 |
| Tie rods (2 per side, on an M4 stud with a jam nut each) | 4 |
| A-frame apex (on an M4 bolt used as a stud, with a jam nut) | 1 |
| Rear lower links: replaces the plain eye on each blue rod (see below) | 2 |

**The ball-headed bolts** are not used any more: every shock eye is bolted through, front
and rear, so all 4 are spare.

**Fasteners and small parts.** The lengths are what the parts are designed around: check
them against your bolts. Use **class 12.9 socket-head screws** (the usual black ones) for
every screw that passes through a rod-end ball.

| Item | Qty | Where |
|---|---|---|
| M3 heat-set insert (4 mm hole, 5-6 mm long) | 48 | rear floor 9, front floor 4, rear housing 8, rear tower 7, tail 4, front bulkhead 14, knuckles 2 |
| M3 x 12 countersunk | 6 | Up through the floor brace and the floor into the front bulkhead's base |
| M3 x 12 countersunk + M3 nut | 4 | Rear tower to the battery cradle: from inside the cradle, through its rear wall into the tower's front wall, nut in the slot in the wall's top. Use thread locker |
| M3 x 14 countersunk + nyloc | 4 | Rear tower's feet: up through the floor brace and the floor, nyloc in the pocket in the top of each foot |
| M3 x 10 countersunk | 6 | Floor brace up into the motor saddles 4 and the battery cradle's middle saddle 2 |
| M3 x 10 | 15 | Floor flange 4, spine to tower 4, tail saddle 4 (down through the deck), front brace's cap 2 (down into the upper-link tower), battery clamp's latch 1 (down into the dock) |
| M3 x 12 | 6 | Front brace to the back of the shock hoop, from behind 2, pinion carrier 4 (with shim washers under the flange) |
| M3 x 14 | 2 | Sonar mast and the front brace's foot, down into the cradle's front wall |
| M3 x 8 | 6 | Servo ears 4, yoke to the aluminium horn 2 |
| M3 x 16 | 5 | Rear housing, around the gear chamber 4 (from below); battery clamp down into the rear tower's lug 1 |
| M3 x 14 + nyloc | 4 | Rear housing tube ends: up from below through both halves into a nyloc in the pocket in the top of each block |
| M3 x 16 + nyloc | 6 | Motor straps: down through each side block into a nyloc in the slot in the saddle's side |
| M3 x 20 | 2 | Spine's ribs onto the tower's gussets: down through the deck and the rib bosses |
| M3 x 20 + M3 nut | 4 | Lower links at the housing clevises 2, rear shock bottoms 2: in from outside, nut in the slot in the inner ear. Use thread locker |
| M3 x 30 + nyloc | 2 | Lower links at the tower clevises: in from outside, nyloc on the pillar's inner face |
| M4 x 30 + 6.5 mm spacer (for M4, 7 mm outside) + M4 nut | 2 | Rear shock tops: in from outside, nut in the slot under the top bar. Use thread locker |
| M3 x 65 + nyloc (or M3 threaded rod and 2 nuts) | 1 | A-frame hinge, through both tower pillars |
| M3 x 70 + nyloc (or M3 threaded rod and 2 nuts) | 1 | Battery clamp hinge, along the top of the cradle's left wall |
| M3 x 20 + M3 acorn nut (DIN 1587, brass or nickel-plated) + M3 nut | 2 | Battery contacts: through the dock's cheeks, acorn nut inside (screwed fully on), the nut outside clamps the wire's ring terminal under the head |
| Compression spring, about 5 mm outside x 12-15 mm, 0.5 mm wire | 2 | Battery contacts, behind the acorn nuts |
| M3 ring terminal for 1.5 mm2 wire | 2 | Battery wires, on the contacts |
| M3 x 25 (12.9) + nyloc | 1 | A-frame rod end in the housing clevis |
| M4 x 20 hex head + M4 nut | 1 | A-frame apex stud (head in the hex pocket) and jam nut |
| M3 x 60 + nut | 2 | Front lower-arm hinge pins (head in the rear counterbore, nut in the front pocket) |
| M3 x 25 + nyloc | 2 | C-hub pins on the arm tongues: from behind, nyloc in front |
| M3 x 25 (12.9) + nyloc | 2 | Upper links at the bulkhead: from the front, nyloc in the slot in the hoop column |
| M3 x 25 (12.9) + nyloc | 2 | Upper links at the C-hubs: from behind |
| M3 x 25 + nyloc | 2 | Front shock tops: through the hoop from behind |
| M3 x 30 (12.9) + nyloc | 2 | Front shock bottoms: from behind through a washer, the eye's pivot ball, a washer and the arm's bridge into the nyloc in the slot at its front end |
| M3 x 18 (12.9) + nut | 2 | Tie-rod balls on the steering arms: screw down through the ball, nut in the pocket under the arm |
| M3 x 30 (12.9) + nut | 1 | Both tie-rod balls on the yoke: down through the top plate, nut in the bottom plate |
| M4 threaded rod | 2 x 23 mm, 2 x 38 mm | Upper-link studs, tie-rod studs |
| M4 nuts | 5 | Tie rods 2 each, A-frame 1 |
| Thin M4 nut (DIN 439, 2.2 mm) | 2 | Upper links: one between the two rod ends |
| M3 washers | about 64 | Shim each rod-end ball and each rear shock's bottom eye to the middle of its 8 mm clevis gap; either side of each front shock's bottom eye; under the tie-rod balls on the steering arms; 5 on each front shock's shaft and 10 on each rear shock's shaft as the bump stops |
| M5 nyloc | 2 | Front axle bolts, in the pocket on each knuckle's inner face |
| M5 washer, **10 mm** outside diameter (5.3 x 10 x 1) | 8 | Front axles, 4 per wheel: one under the head, two between the bearings, one between the inner bearing and the knuckle boss. The 15 mm washers would rub on the bearing's outer race |
| Neodymium magnet 10 x 3 mm | 12 | Body mount: one in each of the 2 front posts and the 2 tail posts, one glued in the body over each; 2 in the battery clamp's top and 2 in the body bar |
| Foam tape, 2 mm thick, 12 mm wide | about 25 cm | Battery clamp: under the centre beam and both rails and on the pusher, where they press on the battery; and on the 3 saddles under the cap |

## Assembly

1. **Inserts:** press all the heat-set inserts in with a soldering iron.
2. **Rear axle:**
   * Put the 4 axle bearings on the axle and lay it, with the crown gear, into the lower
     housing half so each bearing drops into its seat. The outer two sit inside the lips at
     the tube ends.
   * Drop an M3 nyloc into each of the 4 hex pockets in the tops of the upper half's tube
     ends, nylon ring up. A strip of tape over them keeps them in if you turn the housing
     over.
   * Put the upper half on and fit the 8 screws from below: M3 x 16 into the inserts round
     the chamber, M3 x 14 through the tube ends into the nylocs. Check that the axle turns
     freely.
   * Press the 2 pinion bearings into the carrier, both against the ledge between them: the
     rear one from the spigot end, the front one from the flange side. Push the pinion
     through.
   * Slide the carrier into the housing's front bore and fit its 4 screws (M3 x 12). Add
     shim washers under the flange until the gears mesh without binding or slack.
3. **Chassis:**
   * Bolt the front floor's flange to the cradle's front wall (4 x M3 x 10).
   * Drop an M3 nyloc, nylon ring up, into each of the 4 pockets in the tops of the rear
     tower's feet (the front two from behind, under the front wall), and a plain M3 nut into
     each of the 4 slots in the top of its front wall. Stand the tower and the front bulkhead in their seats. Hold the floor
     brace under both floors and
     fit its 6 countersunk M3 x 10 up into the cradle's middle saddle and the rear and front
     motor saddles. Then fit the countersunk screws up through the brace and the floor:
     4 x M3 x 14 into the nylocs in the tower's feet (hold each one down in its pocket until
     the screw bites), 6 x M3 x 12 into the bulkhead's base.
   * Tie the tower to the cradle: 4 x M3 x 12 countersunk from inside the cradle, through
     its rear wall into the nuts in the tower's front wall (with thread locker). Use a short
     2 mm hex key, through the slots in the rear battery saddles; the battery must be out.
   * Battery clamp: set its tube between the two knuckles on the cradle's left wall and push
     the M3 x 70 hinge pin through from the rear, with the nyloc at the front. Snug the nyloc,
     but stop while the clamp still swings freely.
4. **Rear suspension:**
   * Lower links: set both to 69.9 mm ball to ball, and shim each ball to the middle of its
     gap.
     * At the tower first, before the axle, the A-frame and the driveshaft are in the way:
       bolt each link in from outside through the pillar (M3 x 30). Hold the nyloc on the
       pillar's inner face with a 5.5 mm spanner from behind, under the tower's front wall
       (the wall closes the way in from above).
     * At the housing, push an M3 nut into the slot in each inner ear from the front. Then
       bolt the link in from outside (M3 x 20, thread locker).
   * A-frame: fit its hinge pin through the tower pillars (M3 x 65 + nyloc). Screw the rod
     end onto its stud and bolt it into the clevis on top of the housing (M3 x 25 + nyloc).
     Shim the ball tight in the gap: any play here lets the axle move sideways.
   * Shocks, before the rear wheels go on:
     * Bump stops first: unscrew each rear shock's bottom eye from its shaft, slide 10 M3
       washers (5 mm) onto the shaft and screw the eye back on. Any 5 mm spacer that fits
       the shaft does the same.
     * Bottom: drop an M3 nut into the slot in the top of each inner ear on the upper half.
       Set the eye in the gap with M3 washers either side to centre it, then bolt it in from
       outside (M3 x 20, thread locker).
     * Top: push an M4 nut up into the slot under the top bar, then bolt each top in from
       outside: outer ear, eye, 6.5 mm spacer, pillar (M4 x 30, thread locker).
   * Spine: lower it onto the tower so its ribs sit on the two gussets. Bolt it to the top
     bar (4 x M3 x 10) and through the rib bosses into the gussets (2 x M3 x 20).
   * Tail: push its saddle up under the deck's rear end so the ribs drop into its slots,
     then bolt it from above (4 x M3 x 10). Do this before the electronics go on, because
     the bolts sit under the boards.
5. **Front suspension:**
   * Shock bottoms, on the bench: the bolt head is hard to reach once the arm is on the car.
     * Bump stops first: unscrew each front shock's bottom eye from its shaft, slide 5 M3
       washers (2.5 mm) onto the shaft and screw the eye back on. Any 2.5 mm spacer that
       fits the shaft does the same.
     * Drop an M3 nyloc into the slot in the top of each arm's bridge, at the front leg,
       flats to the sides and nylon ring forward. Bolt the eye on from behind (M3 x 30,
       12.9): washer, eye, washer, bridge. Tighten it snug, so the eye's metal pivot ball is
       clamped and the bolt can't rock in its hole; the eye swivels on the ball. The bridge
       is plastic, so don't crank it. If the eye won't swivel, the washers are pressing on
       its plastic: use washers that touch only the ball.
   * Lower arms, with the shocks hanging from them: pin them to the bulkhead (M3 x 60
     through the three blocks). They should swing freely without play. Do this before the
     motor goes in: the pins go in from behind, and the motor sits right behind the rear
     hinge block.
   * C-hubs: pin them to the arm tongues (M3 x 25 from behind, nyloc in front).
   * Knuckles: press the MR74ZZ bearings into the C-hub plates from the knuckle side.
     * Choose the shims first. The knuckle's bosses stand 0.5 mm off the bearings, so it
       needs about 1 mm of shims, split between the top and the bottom. Stack them until
       the knuckle just slides in between the bearings with no up-and-down play. Use the
       small shims that touch only the inner rings: an M4 washer would also rub the outer
       ring.
     * With the knuckle and its shims in place, prop it from below on a 3-3.5 mm rod (a
       drill shank) through the lower bearing, standing on the bench, so the bearings take
       no blows. Press the dowel pin in from above, through the upper bearing, until it
       bottoms out in the boss. Its top ends 0.6 mm below the plate's top face.
     * Take the rod out and screw the shoulder screw in from below, through the counterbore
       and the lower bearing, into the insert until the shoulder stops on the boss.
     * The knuckle should turn freely without play.
     * To take a knuckle off again, remove the wheel (its M5 bolt and nyloc), the lower
       shoulder screw and the upper link's bolt at the C-hub, and swing the link clear. Then
       push the pin up and out with a 2 mm punch from below, through the lower bearing, the
       insert and the channel.
   * Upper links: two rod ends on a 23 mm M4 stud, 44.1 mm ball to ball. Lock them against
     a thin M4 nut between them.
     * At the bulkhead, push an M3 nyloc into the slot in the side of the hoop column, flats
       top and bottom. Then bolt the rod end in from the front (M3 x 25, 12.9).
     * At the C-hub, bolt it in from behind (M3 x 25, 12.9) with a nyloc in front.
     * Shim both balls tight in their gaps.
   * Shock tops: bolt them through the hoop from behind (M3 x 25 + nyloc).
   * Tyres: fit them on all four rims. Start one side over the rim's inner lip and roll the
     rest on, until the groove inside the tyre clicks over the centre ridge and both sides
     sit over the lips. Warming the tyre in hot water makes it easier. If a rear tyre slips
     on the rim under power, put a few drops of CA glue on the seat.
   * Front wheels:
     * Press a bearing into the outer face of each `rim_front`, until it sits against the
       ridge in the middle of the bore. A vise with flat jaws does it.
     * Turn the rim over and drop two washers into the bore, onto the bearing's inner race.
       They sit in the ridge's hole.
     * Press the second bearing in from the inner face, up to the ridge. If the bearings go
       in loose, put a drop of CA glue on their outer races.
     * Push an M5 nyloc into the pocket on the knuckle's inner face, nylon ring facing the
       car's centre line.
     * Put a washer on the bolt and push it through the rim from the outside. If it catches
       on the two washers inside, wiggle the tip to centre them. Put the fourth washer on the
       bolt where it comes out of the inner bearing, then slide the bolt through the knuckle
       boss and screw it into the nyloc.
     * Tighten it firmly: it clamps the bearings' inner races. The wheel should still spin
       freely.
   * Rear wheels: push the `rim_rear` rims onto the axle hexes. If you hold them with a screw
     into the axle end, it must be 10 mm longer than with `rim.stl`.
6. **Driveline:**
   * Push an M3 nyloc into each of the 6 slots in the saddles' sides, flats facing front and
     back, until it stops. Lay the motor in the saddles and fit the 3 straps, 2 x M3 x 16 each.
   * Fit the coupler and the driveshaft. Slide the motor in the saddles until the
     driveshaft can telescope both ways, then tighten the straps.
   * Sonar mast and front brace: stand the mast on the cradle's front wall and lay the
     brace's foot on the mast's base, with its lip down in front. Fit 2 x M3 x 14 down
     through both into the wall, then bolt the brace's plate to the back of the hoop
     (2 x M3 x 12 from behind) and its cap down into the upper-link tower (2 x M3 x 10).
     To take the motor out later, remove these 6 bolts and lift the brace off. A lower
     arm's hinge pin only comes out with the motor out.
7. **Steering:**
   * Centre the servo with the firmware first.
   * Slide it into the cage from the front, upside down, and screw its ears to the shelves.
   * Screw the yoke under the aluminium horn (2 x M3 x 8). Then fit the horn on the spline
     with the yoke's tie-rod screw ahead of the spline.
   * Tie rods: two rod ends on a 38 mm M4 stud each, 59.5 mm (left) and 60.2 mm (right)
     ball to ball. Stack both inner balls on the yoke screw, left above right, with a
     1.5 mm spacer between them. Bolt the outer balls on top of the steering arms.
   * Toe: set it by turning one rod end in half-turn steps (0.35 mm each). Start at 0 to
     1 mm toe-in, then lock the jam nuts.
   * End points: set `SERVO_TRAVEL_US` in
     [car_firmware/rc_car/config.h](../car_firmware/rc_car/config.h) so the yoke stops just
     short of 30 deg each way. It starts at 250 us, which is safe with any MG996R (about 22 deg
     on most, 30 on some); most need about 330. That is the lock that was checked for clashes. Past it, the
     bigger front tyres touch the floor beside the motor and the front motor strap.
   * Bumper pad: push its 3 pins into the front bumper's openings together, until the heads snap
     through. Turn the steering lock to lock and check that the yoke clears the top one.
8. **Electronics** on the spine:
   * Put the HW-039 (BTS7960) with its heatsink at the front end of the spine.
   * Put the buck converter, the Nano, the nRF24 and the MPU-6050 behind it, over the rear
     axle, on standoffs in the M3 grid.
   * Mount the MPU flat. The firmware uses its yaw rate, which is the same anywhere on the
     car. If the steering assist corrects the wrong way, flip `GYRO_DIRECTION` in the
     firmware.
   * The main switch can go on the spine or on the tail.
   * Wiring as in the schematic.
   * Sensor: push the HC-SR04's cans through the holder plate from behind until the PCB sits
     on the two ledges, and fix it with a drop of hot glue. (The mast went on with the
     front brace in step 6.)
9. **Battery:**
   * Contacts: put the wire's ring terminal on each M3 x 20 and tighten an M3 nut against
     it, under the head. Push the screw through the cheek's hole from outside, put the
     spring on it inside the pocket, and screw the acorn nut fully on from inside the dock,
     holding the screw with a hex key (a drop of thread locker). Each dome should now stand
     about 1 mm past where the plate will be: if it stands out further, add a washer under
     the head.
   * Check the polarity on your battery with a multimeter: + on the front contact, - on the
     rear one, as marked on the dock's end wall.
   * Stick 2 mm foam tape under the clamp's centre beam and both rails, on the pusher, and
     on the 3 saddles under the cap on the cradle's left side.
   * Swing the clamp open to the left. Lower the battery into the cradle 13 mm left of home,
     cap end on the left and the wide flat down, and slide it right into the dock until it
     stops.
   * Close the clamp and fit its 2 screws: M3 x 16 down through the beam's rear end into the
     rear tower's lug, and M3 x 10 down through the latch tongue into the boss on the
     dock's end wall.
10. **Body:**
    * Glue a magnet into each of the 4 posts (2 on the shock hoop, 2 on the tail) with a drop
      of superglue, flush with the bottom of the rim at the front and with the post's top at
      the tail. Without glue, the body pulls them out when you lift it.
    * Lay a piece of cling film over each post, so that no glue gets onto it. Stick a second
      magnet on each (it turns itself the right way round to attract). At the front it sits
      inside the rim.
    * Roughen the inside of the hood and the engine lid over the magnets with sandpaper. Put a
      dab of epoxy on top of each magnet and lower the body on. Check that it sits straight
      and leave it until the epoxy has set. The magnets set in exactly the right place.
    * Pull the hood up, lift the body off and take the film away.
    * Bar: glue 2 magnets into the pockets in the battery clamp's top. When they hold, lay cling
      film over them and stick the bar's 2 magnets on top (they turn themselves the right way
      round to attract). Put epoxy in the bar's 2 pockets and press the bar down onto them, rib
      at the rear. The magnets stand about 1.3 mm out of it.
    * When that has set, leave the bar on the clamp. Roughen the inside of both doors at its
      pads. Put epoxy on the pads, lower the body onto its 4 magnets and tape the doors against
      the pads until it has set.
    * If the pads keep the body from going down onto its magnets, sand the pads.

## Before printing: values to confirm

* **Snug bolt holes.** The suspension's bolt and pin holes are 3.2 mm (3.4 elsewhere), so
  nothing rattles. Horizontal holes print slightly small and oval: run a 3.2 mm drill
  through each one by hand. The lower arms must swing and the C-hubs pivot freely on their
  pins.
* **Rod ends.** Your rod ends' balls look bored 3 mm (about 5.2 mm ball in the photo), so
  every screw through a ball is M3.
  * The model uses a larger ball (7.2 mm), so all clearances include margin. Every clevis
    gap is 8 mm: fill it with M3 washers so the ball sits in the middle.
  * If your balls are bored 4 mm, set `RE_BOLT_CLR = M4_CLR` and `RE_BOLT_CORE = 3.14` and
    run the generator again.
* **Blue rods.** Each has one ball end and one plain eye. A plain eye can't swivel, and the
  lower links twist 6 deg when the axle rolls. If the eye unscrews (it's a turnbuckle),
  replace it with an M4 rod end; that uses the spare and **one more**. Otherwise, make each
  lower link from two rod ends on an M4 stud, which needs 3 more rod ends. Either way, set
  both to **69.9 mm ball to ball**.
* **Shocks.** The design uses front 74/58 mm and rear 87/70 mm (eye to ball, extended and
  compressed). If yours differ, change `FRONT_SHOCK` / `REAR_SHOCK` and run `check`,
  `sweep_front` and `sweep_rear`.
* **Servo horn.** The yoke's two M3 holes are 6.5 mm either side of the spline. Check them
  against your aluminium horn.
* **Kingpins.** The C-hub plates are 4 mm thick, with an even 0.5 mm gap to the knuckle
  bosses (the plates are spot-faced square to the kingpin round the bearings).
  The lower shoulder screw needs a 5 mm shoulder: it stops on the knuckle's boss, and the
  head then sits 0.5 mm below the plate in the counterbore. The dowel pin's hole is 4.0 mm
  (`KP_PIN_HOLE`), which prints about 0.1 mm small for a press fit. Print one knuckle and
  try a pin first. If it's loose, lower `KP_PIN_HOLE`; if it won't go in, open the hole
  with a 4 mm drill.
* **Tyre fit.** Print one tyre first. If it won't go on the rim, raise `TYRE_BORE_D`
  (61.4 mm; 62 is no stretch). If it's loose, lower it.
* **Front axle bolt.** The design takes it as 40 mm under the head (45 mm overall, as in
  the photo) with an 18 mm plain shank. Its tip ends 0.5 mm past the nyloc. If yours is
  longer under the head, add M5 washers under the head until the tip ends just past the
  nyloc; the head has room in the wheel's outer recess. The strength check takes it as
  stainless A2-70. A steel 8.8 or 12.9 bolt is stronger.
* **Front wheel bearings.** The seats are 14.1 mm for a press fit. If they print too tight,
  ream them lightly; if too loose, glue the outer races with CA. The ridge between them is
  1.8 mm, so the 2 mm of washers between the inner races keeps the bolt from squeezing the
  bearings against it. If a wheel turns rough once the bolt is tight, the ridge printed
  thicker than the washers: add a thin M5 shim between them.
* **Pinion bearings.** Their seats are 7.1 mm for a press fit, the same way.
  * The rear seat is open for 1 mm at its back end, on the crown gear's side: the carrier is
    cut back there to clear the gear. The bearing is 0.5 mm from the crown gear's rim.
  * The mesh pushes the pinion forward, its head against the rear bearing. The head is 8 mm
    across and the bearing 7 mm, so the head would rub the bearing's outer ring. Put a thin
    washer that touches only the inner ring (4 mm hole, under 6 mm across) between them.
    There is 0.5 mm of room.
* **Wheel arches.** With the front shocks on their 2.5 mm bump stops at full lock, the
  front tyre on the inside of the turn clears its arch by about 1.4 mm. With the rear
  shocks on their 5 mm stops at full axle roll (12 deg), the rear tyres clear theirs by
  about 0.5 mm. Without the stops they would rub. If a tyre rubs, trim the arch lip, or add
  a washer to that shock's bump stop.
* **Battery.** The Parkside X12V shape (`BAT_*`) is approximate: measure yours. Check
  most of all the stem's section (`BAT_TRI`: the dock is 0.5 mm clear of it), where the
  plates are (`BAT_PLATE`, `DOCK_PIN_Y`), and the collar's and the cap's ovals: their size
  and how far below the stem's flat they reach (`BAT_COLLAR`, `BAT_CAP`).
* **Driveshaft.** It is fitted at about 120 mm (the TF2 range is 96-143 mm).
* **Sonar echoes off the hood.** With the body on and nothing in front, the serial monitor
  (`dist=`) should show -1 (no echo) or a long distance. A short steady reading means the
  hood is echoing: increase `SONAR_TILT_DEG` and print the mast again.

## Running the generator

The generator runs in Fusion. Use **Utilities > Scripts and Add-Ins > +** and select
`car_chassis_generator.py`, or call it through the Fusion MCP. `run()` does everything;
`build(step)` does one step:

| step | does |
|---|---|
| `"geometry"` | Rebuilds every part in its own document (other documents are untouched) and writes the body reference mesh |
| `"check"` | Mass and CG, static interference, body-shell clearance, the sonar beam, front and rear kinematics, strength |
| `"sweep_front"` | Moves both front corners through droop / bump x full lock and tests every part pair |
| `"sweep_rear"` | Moves the axle through heave, roll and mixed poses and tests every part pair |
| `"export"` | Writes `stl/*.stl`, the STEP file and the F3D archive |

`kinematics_report()` and `strength_report()` are plain Python, so they also run without
Fusion.

After an export, scan the STLs too. It needs Python 3 with numpy and scipy, and takes about 2 minutes:

```
python scan_prints.py
```

It checks that each part is one closed piece, and lists walls under 1.2 mm and slits and notches up to about 3.5 mm wide, such as a rib that stops
short of the wall it should join, and ends with exit code 1 if it finds a new one. What is meant
(nut slots, sharp corners) or still to be fixed (marked LATER) is listed with its reason in `KNOWN`
at the top of the script.

Latest `check` results (abridged):

```
mass without body: 2223 g
CG: x = 138.8 mm, z = 67.3 mm (72.0 mm above the ground)  ->  front/rear = 54/46 %
with the body (295 g): 2518 g, CG x = 134.0 mm, 82.0 mm above the ground  ->  front/rear = 53/47 %
printed parts in more than one piece: none
static interferences > 0.5 mm3: 0
body shell clearance (2 mm margin, servo cage 0.5 mm, tyres at full travel: no contact; front post seats exact): all clear
sonar beam (15 deg half angle + 16 mm aperture, tilt 10 deg, cans 170 mm above the ground):
   right transducer: 0 shell points in the beam, 0 of them steep
   left transducer: 0 shell points in the beam, 0 of them steep
    250 mm ahead of the car the beam reaches down to 126 mm above the ground
    500 mm ahead of the car the beam reaches down to 104 mm above the ground
   1000 mm ahead of the car the beam reaches down to 61 mm above the ground
   front shock 60.5 .. 74.1 mm in use (shock 74 extended / 58 compressed)
   full lock left (yoke 30 deg): inner wheel 30.0, outer 26.3 deg (100 % Ackermann: 25.1) -> turning circle ~1152 mm
   left wheel at full lock (inner): travel -12.9 .. +15.1, tie-rod swivel 16.1 / 10.8 deg
   left wheel at full lock (outer): travel -10.7 .. +17.1, tie-rod swivel 17.1 / 9.6 deg
   tie rods (ball to ball): left 59.5, right 60.2 mm; upper links 44.1 mm
   roll +12.0 at heave +4.5: ... axle steer +0.33 deg  y shift +4.18 ... lower-link rod-end swivel 5.9 deg
   rear shock 75.0 .. 86.7 mm in use (shock 87 extended / 70 compressed, 5.0 mm bump stop)
   roll  0.0: heave -13.6 .. +11.3 (shock fully extended / on the bump stop), highest wheel +11.3
   roll 12.0: heave  -4.8 ..  +4.5 (shock fully extended / on the bump stop), highest wheel +21.5
```

`sweep_front` and `sweep_rear` found no collisions in any of the poses listed above.

Paths are set at the top of the script (`REPO`). Fusion works in cm internally; the script
works in mm. The coordinate system:

* X points forward, with 0 at the rear axle.
* Y points left, with 0 on the centre line.
* Z points up, with 0 where the ground was on the first 94 mm tyres (47 mm under the
  axles). The 10 % bigger tyres put the ground at `GROUND_Z` (-4.7 mm). Heights in this
  README are above the real ground; a height above the ground is Z - `GROUND_Z`.
