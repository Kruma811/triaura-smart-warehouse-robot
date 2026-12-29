"""TRIAURA robot - single source of truth for the mechanical design.

Used by TRIAURA_Build.py (inside Fusion 360) and tools/validate.py (independent
CAD kernel), so both build exactly the same robot.

Frame (ROS REP-103): origin on the floor midway between the drive wheels
(= base_footprint). X forward, Y left, Z up. Lengths in mm.
"""

# name, expression, status, note.   Status:
#   DRAWING  = read from the manufacturer drawing of the reference part
#   DESIGN   = design choice, free to edit
#   DERIVED  = computed from other parameters, do not edit
#   MEASURE  = NOT verified: measure the real part before printing what uses it
#   PRINTER  = depends on printer/material: confirm with a test coupon
PARAMS = [
 # --- drive (reference: Pololu 37D gearmotor + 64 CPR encoder, hub 1999, wheel 1439)
 ("WheelDiameter", "90 mm", "DRAWING", "Pololu 90x10 wheel"),
 ("WheelWidth", "10 mm", "DRAWING", "Hub width of Pololu 90x10 wheel"),
 ("GearboxDia", "36.8 mm", "DRAWING", "Pololu 37D"),
 ("GearboxLength", "24 mm", "DRAWING", "L for 50:1 and 70:1 (20 to 26.5 by ratio)"),
 ("MotorCanDia", "34.8 mm", "DRAWING", "Pololu 37D"),
 ("MotorCanLength", "30.7 mm", "DRAWING", "Pololu 37D"),
 ("EncoderDia", "34 mm", "DRAWING", "Pololu 37D"),
 ("EncoderLength", "15.4 mm", "DRAWING", "Pololu 37D"),
 ("ShaftDia", "6 mm", "DRAWING", "D shaft"),
 ("ShaftLength", "22 mm", "DRAWING", "From gearbox face, includes boss"),
 ("ShaftOffset", "7 mm", "DRAWING", "Shaft to gearbox centre"),
 ("BossDia", "12 mm", "DRAWING", "Gearbox output boss"),
 ("BossLength", "6 mm", "DRAWING", "Gearbox output boss"),
 ("MotorBoltCircle", "31 mm", "DRAWING", "6 x M3, thread depth 3.0 max"),
 ("HubFlangeDia", "25.4 mm", "DRAWING", "Pololu hub 1999"),
 ("HubFlangeThk", "5 mm", "DRAWING", "Pololu hub 1999"),
 ("HubBarrelDia", "12 mm", "DRAWING", "Pololu hub 1999"),
 ("HubBarrelLen", "4.2 mm", "DRAWING", "Pololu hub 1999"),
 ("MotorFaceY", "82 mm", "DESIGN", "Gearbox face from robot centreline"),
 ("MotorTopGap", "1.6 mm", "DESIGN", "Gearbox top to chassis underside"),
 ("BracketThk", "5 mm", "DESIGN", "M3x8 + 0.5 washer gives 2.5 mm engagement"),
 ("BracketEarHeight", "7 mm", "DESIGN", "Motor bracket ears"),
 # --- caster (Pololu 955)
 ("CasterHeight", "20.9 mm", "DRAWING", "Pololu 955, no spacers"),
 ("CasterDia", "22.9 mm", "DRAWING", "Pololu 955"),
 ("CasterBallDia", "19.05 mm", "DRAWING", "3/4 inch ball"),
 ("CasterHolePitch", "15.5 mm", "DRAWING", "2 x M2"),
 ("CasterPilotDia", "1.7 mm", "PRINTER", "Self-tapping M2 pilot"),
 ("Wheelbase", "166 mm", "DESIGN", "Drive axle to caster contact"),
 # --- chassis
 ("ChassisLength", "280 mm", "DESIGN", "Split into two sections"),
 ("ChassisWidth", "180 mm", "DESIGN", "Fits between the wheels"),
 ("ChassisThickness", "5 mm", "DESIGN", "Deck plate"),
 ("FrontOverhang", "100 mm", "DESIGN", "Axle to front edge"),
 ("SeamOffset", "60 mm", "DESIGN", "Axle to front/rear joint"),
 ("RimHeight", "8 mm", "DESIGN", "Stiffening rim above deck"),
 ("RimWall", "3 mm", "DESIGN", "Stiffening rim"),
 ("CornerRadius", "8 mm", "DESIGN", "Outer chassis corners"),
 ("SpliceWidth", "36 mm", "DESIGN", "Joint plate, along X"),
 ("SpliceThk", "5 mm", "DESIGN", "Joint plate"),
 ("PegDia", "8 mm", "DESIGN", "Joint alignment pegs"),
 ("PegClear", "0.4 mm", "PRINTER", "Diametral peg clearance"),
 # --- holes and nuts
 ("M3Clear", "3.4 mm", "PRINTER", "M3 clearance hole"),
 ("M3NutAF", "5.7 mm", "PRINTER", "M3 nut pocket, nut is 5.5 across flats"),
 ("M3NutDepth", "2.6 mm", "PRINTER", "M3 nut is 2.4 thick"),
 ("M25Clear", "2.9 mm", "PRINTER", "M2.5 clearance hole"),
 ("M25NutAF", "5.2 mm", "PRINTER", "M2.5 nut pocket, nut is 5.0 across flats"),
 ("M25NutDepth", "2.2 mm", "PRINTER", "M2.5 nut is 2.0 thick"),
 ("M2Clear", "2.4 mm", "PRINTER", "M2 clearance hole"),
 # --- battery bay: an envelope, not a battery model
 ("BatteryMaxW", "45 mm", "MEASURE", "Largest battery width accepted"),
 ("BatteryMaxH", "30 mm", "MEASURE", "Largest battery height accepted"),
 ("BatteryMaxL", "150 mm", "MEASURE", "Largest battery length accepted"),
 ("TrayX", "116 mm", "DESIGN", "Axle to battery tray centre"),
 ("TrayLength", "170 mm", "DESIGN", "Along Y"),
 ("TrayWall", "3 mm", "DESIGN", "Battery tray"),
 ("TrayFlange", "10 mm", "DESIGN", "Battery tray"),
 ("TrayFlangeThk", "4 mm", "DESIGN", "Battery tray"),
 # --- lidar (hole patterns for both RPLIDAR A1M8 and A2M8)
 ("LidarX", "45 mm", "DESIGN", "Scan axis ahead of axle"),
 ("FrameHeight", "50 mm", "DESIGN", "LiDAR tower side frame height"),
 ("FrameY", "34 mm", "DESIGN", "Side frame centre from centreline"),
 ("FrameThk", "10 mm", "DESIGN", "Side frame"),
 ("LidarPlateThk", "4 mm", "DESIGN", "LiDAR plate"),
 ("LidarStandoff", "25 mm", "DESIGN", "A1 only: its motor hangs 21 mm below its feet"),
 ("LidarScanAboveFeet", "20.8 mm", "MEASURE", "A1: scaled off the drawing. A2: 31 with no standoff"),
 ("A2HoleOffset", "20.86 mm", "DRAWING", "A2: 4 x M3 on R29.5 at 45 deg"),
 # --- electronics
 ("BoardPlateL", "108 mm", "DESIGN", "Pi and driver plates"),
 ("BoardPlateThk", "3 mm", "DESIGN", "Pi and driver plates"),
 ("BoardX", "94.5 mm", "DESIGN", "Axle back to board centres"),
 ("PiY", "39 mm", "DESIGN", "Pi centre, left of centreline"),
 ("DriverY", "41 mm", "DESIGN", "Driver centre, right of centreline"),
 ("BoardBossH", "7.5 mm", "DESIGN", "Air gap under boards"),
 ("PiHoleX", "58 mm", "DRAWING", "Raspberry Pi 4"),
 ("PiHoleY", "49 mm", "DRAWING", "Raspberry Pi 4"),
 ("DriverHoleX", "78.74 mm", "DRAWING", "Cytron MDD10A (marked approximate)"),
 ("DriverHoleY", "55.88 mm", "DRAWING", "Cytron MDD10A (marked approximate)"),
 ("CameraX", "80 mm", "DESIGN", "Rear face of camera plate"),
 ("CameraAboveDeck", "32 mm", "DESIGN", "Lens height above deck"),
 ("CamHolePitchY", "21 mm", "DRAWING", "Camera Module 2 and 3"),
 ("CamHolePitchZ", "12.5 mm", "DRAWING", "Camera Module 2 and 3"),
 ("ImuHolePitch", "15.24 mm", "MEASURE", "GY-521 assumed, no drawing found"),
 ("ImuHoleX", "5.5 mm", "MEASURE", "GY-521 hole row from board centre, assumed"),
 ("ImuBossH", "5.5 mm", "DESIGN", "IMU stand-off"),
 # --- derived
 ("AxleZ", "WheelDiameter/2", "DERIVED", "Drive axle height"),
 ("MotorZ", "AxleZ - ShaftOffset", "DERIVED", "Gearbox centre height"),
 ("ChassisZ", "MotorZ + GearboxDia/2 + MotorTopGap", "DERIVED", "Chassis underside"),
 ("DeckZ", "ChassisZ + ChassisThickness", "DERIVED", "Deck top"),
 ("CameraZ", "DeckZ + CameraAboveDeck", "DERIVED", "Lens height above floor"),
 ("GroundClearance", "MotorZ - GearboxDia/2", "DERIVED", "Lowest point, under gearbox"),
 ("TrackWidth", "2*(MotorFaceY + ShaftLength + WheelWidth/2)", "DERIVED", "Wheel centre to wheel centre"),
 ("LidarPlateZ", "DeckZ + FrameHeight", "DERIVED", "LiDAR plate underside"),
 ("LidarScanZ", "LidarPlateZ + LidarPlateThk + LidarStandoff + LidarScanAboveFeet", "DERIVED", "Scan plane height"),
 ("TrayInnerH", "BatteryMaxH + 2 mm", "DERIVED", "Battery bay height"),
 ("TrayInnerW", "BatteryMaxW + 1 mm", "DERIVED", "Battery bay width"),
 ("FrontLen", "FrontOverhang + SeamOffset", "DERIVED", "Front section length"),
 ("RearLen", "ChassisLength - FrontLen", "DERIVED", "Rear section length"),
]


def box(mode, x, y, z, r=None, rside=None):
    """x,y = (centre, width); z = (start, height). r rounds vertical edges."""
    return dict(shape="box", mode=mode, x=x, y=y, z=z, r=r, rside=rside)


def cyl(mode, axis, pts, d, start, h):
    """pts are in-plane centres: axis z -> (x,y); y -> (x,z); x -> (y,z)."""
    return dict(shape="cyl", mode=mode, axis=axis, pts=pts, d=d, start=start, h=h)


def hexa(mode, pts, af, start, h):   # corners point along Y, flats face X
    return dict(shape="hex", mode=mode, axis="z", pts=pts, af=af, start=start, h=h)


def ball(mode, c, d):
    return dict(shape="ball", mode=mode, c=c, d=d)


def neg(e):
    return "-(%s)" % e


def grid(cx, dx, cy, dy):
    """Four points centred on cx,cy at +-dx, +-dy."""
    return [("%s + (%s)*%d" % (cx, dx, i), "%s + (%s)*%d" % (cy, dy, j)) for i in (1, -1) for j in (1, -1)]


# ---- shared hole locations ------------------------------------------------
P_BRKT = [("28.25 mm*%d" % i, y) for i in (1, -1) for y in ("62 mm", "77 mm")]
P_BRKT_R = [(x, neg(y)) for x, y in P_BRKT]
P_FRAME = [(x, "FrameY*%d" % s) for x in ("LidarX - 69 mm", "LidarX + 32 mm") for s in (1, -1)]
P_CAM = [("CameraX - 16 mm", "9 mm*%d" % s) for s in (1, -1)]
P_IMU = [("0 mm", "19 mm*%d" % s) for s in (1, -1)]
P_SPL_F = [("10 mm - SeamOffset", y) for y in ("0 mm", "80 mm", "-80 mm")]
P_SPL_R = [("-10 mm - SeamOffset", y) for y in ("0 mm", "80 mm", "-80 mm")]
P_PEG_F = [("10 mm - SeamOffset", y) for y in ("45 mm", "-45 mm")]
P_PEG_R = [("-10 mm - SeamOffset", y) for y in ("45 mm", "-45 mm")]
_bp = "BoardPlateL/2 - 4.5 mm"
P_BOARD_F = [("-BoardX + (%s)" % _bp, "%s + 20 mm*%d" % (c, s)) for c in ("PiY", "-DriverY") for s in (1, -1)]
P_BOARD_R = [("-BoardX - (%s)" % _bp, "%s + 20 mm*%d" % (c, s)) for c in ("PiY", "-DriverY") for s in (1, -1)]
_tx = "TrayInnerW/2 + TrayWall + TrayFlange/2"
P_TRAY = [("-TrayX + (%s)*%d" % (_tx, i), y) for i in (1, -1) for y in ("0 mm", "80 mm", "-80 mm")]
P_CASTER = grid("-Wheelbase", "7 mm", "0 mm", "26 mm")
P_CASTER_M2 = [("-Wheelbase", "CasterHolePitch/2*%d" % s) for s in (1, -1)]
P_PI = [("-BoardX - PiHoleX/2 + 10 mm + PiHoleX*%d" % i, "PiY + PiHoleY/2*%d" % j) for i in (0, 1) for j in (1, -1)]
P_DRV = grid("-BoardX", "DriverHoleX/2", "-DriverY", "DriverHoleY/2")
P_A1 = [("LidarX + 28 mm", "28 mm"), ("LidarX + 28 mm", "-28 mm"), ("LidarX - 42 mm", "20 mm"), ("LidarX - 42 mm", "-20 mm")]
P_A2 = grid("LidarX", "A2HoleOffset", "0 mm", "A2HoleOffset")
P_IMUB = [("ImuHoleX", "ImuHolePitch/2*%d" % s) for s in (1, -1)]
P_CAMB = [("CamHolePitchY/2*%d" % s, z) for s in (1, -1) for z in ("CameraZ", "CameraZ + CamHolePitchZ")]
P_MOTOR = [("MotorBoltCircle/2*(%s)" % c, "MotorZ + MotorBoltCircle/2*(%s)" % s) for c, s in
           (("1", "0"), ("0.5", "sqrt(3)/2"), ("-0.5", "sqrt(3)/2"), ("-1", "0"), ("-0.5", "-sqrt(3)/2"), ("0.5", "-sqrt(3)/2"))]

PARTS = []   # dict(name, group, kind, ops, color, print)


def part(name, group, kind, ops, color, **kw):
    PARTS.append(dict(name=name, group=group, kind=kind, ops=ops, color=color, **kw))


FULLH = "ChassisThickness + RimHeight"
_deck = ("ChassisZ", "ChassisThickness")
_nut = ("ChassisZ", "M3NutDepth")

# ---- printed: chassis -----------------------------------------------------
_front_c = "FrontOverhang - FrontLen/2"
_f_accessory = P_CAM + P_IMU + P_BOARD_F
part("Chassis_Front", "Chassis", "printed", [
    box("new", (_front_c, "FrontLen"), ("0 mm", "ChassisWidth"), ("ChassisZ", FULLH), r="CornerRadius", rside="+x"),
    box("cut", (_front_c + " - RimWall/2 - 1 mm", "FrontLen - RimWall + 2 mm"), ("0 mm", "ChassisWidth - 2*RimWall"), ("DeckZ", "RimHeight + 1 mm")),
    cyl("cut", "z", P_BRKT + P_BRKT_R + P_FRAME + P_SPL_F + _f_accessory, "M3Clear", *_deck),
    hexa("cut", _f_accessory, "M3NutAF", *_nut),
    cyl("cut", "z", P_PEG_F, "PegDia + PegClear", "ChassisZ", "3.4 mm"),
    box("cut", ("32 mm", "12 mm"), ("0 mm", "40 mm"), _deck),
    box("cut", ("-36 mm", "8 mm"), ("0 mm", "30 mm"), _deck),
    box("cut", ("50 mm", "4 mm"), ("20 mm", "12 mm"), _deck),
    box("cut", ("50 mm", "4 mm"), ("-20 mm", "12 mm"), _deck),
], (70, 90, 120), orient="as-is", settings="PETG, 4 walls, 30-40% infill, no supports")

_rear_c = "-SeamOffset - RearLen/2"
part("Chassis_Rear", "Chassis", "printed", [
    box("new", (_rear_c, "RearLen"), ("0 mm", "ChassisWidth"), ("ChassisZ", FULLH), r="CornerRadius", rside="-x"),
    box("cut", (_rear_c + " + RimWall/2 + 1 mm", "RearLen - RimWall + 2 mm"), ("0 mm", "ChassisWidth - 2*RimWall"), ("DeckZ", "RimHeight + 1 mm")),
    cyl("cut", "z", P_SPL_R + P_TRAY + P_CASTER + P_BOARD_R, "M3Clear", *_deck),
    hexa("cut", P_BOARD_R, "M3NutAF", *_nut),
    cyl("cut", "z", P_PEG_R, "PegDia + PegClear", "ChassisZ", "3.4 mm"),
    box("cut", ("-164 mm", "10 mm"), ("50 mm", "20 mm"), _deck),
    box("cut", ("-164 mm", "10 mm"), ("-50 mm", "20 mm"), _deck),
], (70, 90, 120), orient="as-is", settings="PETG, 4 walls, 30-40% infill, no supports")

part("Chassis_JointPlate", "Chassis", "printed", [
    box("new", ("-SeamOffset", "SpliceWidth"), ("0 mm", "ChassisWidth - 2*RimWall"), ("ChassisZ - SpliceThk", "SpliceThk"), r="3 mm"),
    cyl("join", "z", P_PEG_F + P_PEG_R, "PegDia", "ChassisZ", "3 mm"),
    cyl("cut", "z", P_SPL_F + P_SPL_R, "M3Clear", "ChassisZ - SpliceThk", "SpliceThk"),
], (110, 130, 160), orient="as-is", settings="PETG, 5 walls, 60% infill, no supports")

# ---- printed: motor brackets ----------------------------------------------
for side, sg in (("Left", 1), ("Right", -1)):
    s = (lambda e, sg=sg: e if sg == 1 else neg(e))
    ystart = "MotorFaceY" if sg == 1 else "-MotorFaceY - BracketThk"
    ear_l = "30 mm"
    ops = [box("new", ("0 mm", "72 mm"), (s("MotorFaceY + BracketThk/2"), "BracketThk"), ("GroundClearance", "ChassisZ - GroundClearance"))]
    for i in (1, -1):
        ops.append(box("join", ("28.25 mm*%d" % i, "15.5 mm"), (s("MotorFaceY + BracketThk - 15 mm"), ear_l), ("ChassisZ - BracketEarHeight", "BracketEarHeight")))
        ops.append(box("join", ("34 mm*%d" % i, "4 mm"), (s("MotorFaceY + BracketThk - 15 mm"), ear_l), ("GroundClearance + 8 mm", "ChassisZ - GroundClearance - 8 mm")))
    ops += [cyl("cut", "z", P_BRKT if sg == 1 else P_BRKT_R, "M3Clear", "ChassisZ - BracketEarHeight", "BracketEarHeight"),
            cyl("cut", "y", [("0 mm", "AxleZ")], "BossDia + 1 mm", ystart, "BracketThk"),
            cyl("cut", "y", P_MOTOR, "M3Clear", ystart, "BracketThk")]
    part("MotorBracket_" + side, side + "MotorAssembly", "printed", ops, (200, 110, 50), orient="outer-face-down",
         settings="PETG, 5 walls, 50% infill, no supports", same_as="MotorBracket_Left")

    # reference hardware
    gy = lambda a, L, sg=sg: a if sg == 1 else "-(%s) - (%s)" % (a, L)
    ops = [cyl("new", "y", [("0 mm", "MotorZ")], "GearboxDia", gy("MotorFaceY - GearboxLength", "GearboxLength"), "GearboxLength"),
           cyl("join", "y", [("0 mm", "MotorZ")], "MotorCanDia", gy("MotorFaceY - GearboxLength - MotorCanLength", "MotorCanLength"), "MotorCanLength"),
           cyl("join", "y", [("0 mm", "MotorZ")], "EncoderDia", gy("MotorFaceY - GearboxLength - MotorCanLength - EncoderLength", "EncoderLength"), "EncoderLength"),
           cyl("join", "y", [("0 mm", "AxleZ")], "BossDia", gy("MotorFaceY", "BossLength"), "BossLength"),
           cyl("join", "y", [("0 mm", "AxleZ")], "ShaftDia", gy("MotorFaceY + BossLength", "ShaftLength - BossLength"), "ShaftLength - BossLength"),
           cyl("cut", "y", P_MOTOR, "3 mm", gy("MotorFaceY - 3 mm", "3 mm"), "3 mm")]
    part("Gearmotor_" + side, side + "MotorAssembly", "hardware", ops, (170, 170, 175))
    hubf = "MotorFaceY + ShaftLength"
    ops = [cyl("new", "y", [("0 mm", "AxleZ")], "HubFlangeDia", gy(hubf + " - HubFlangeThk", "HubFlangeThk"), "HubFlangeThk"),
           cyl("join", "y", [("0 mm", "AxleZ")], "HubBarrelDia", gy(hubf + " - HubFlangeThk - HubBarrelLen", "HubBarrelLen"), "HubBarrelLen"),
           cyl("cut", "y", [("0 mm", "AxleZ")], "ShaftDia", gy(hubf + " - HubFlangeThk - HubBarrelLen", "HubFlangeThk + HubBarrelLen"), "HubFlangeThk + HubBarrelLen")]
    part("WheelHub_" + side, side + "Wheel", "hardware", ops, (190, 190, 200))
    ops = [cyl("new", "y", [("0 mm", "AxleZ")], "WheelDiameter", gy(hubf, "WheelWidth"), "WheelWidth"),
           cyl("cut", "y", [("0 mm", "AxleZ")], "WheelDiameter - 14 mm", gy(hubf + " + 5 mm", "WheelWidth - 5 mm"), "WheelWidth - 5 mm")]
    part("Wheel_" + side, side + "Wheel", "hardware", ops, (35, 35, 35))

# ---- printed: caster mount ------------------------------------------------
_cz = "ChassisZ - CasterHeight"
part("CasterMount", "CasterAssembly", "printed", [
    box("new", ("-Wheelbase", "24 mm"), ("0 mm", "24 mm"), ("CasterHeight", _cz)),
    box("join", ("-Wheelbase", "24 mm"), ("0 mm", "64 mm"), ("ChassisZ - 4 mm", "4 mm")),
    cyl("cut", "z", P_CASTER, "M3Clear", "ChassisZ - 4 mm", "4 mm"),
    cyl("cut", "z", P_CASTER_M2, "CasterPilotDia", "CasterHeight", "10 mm"),
], (200, 110, 50), orient="flip", settings="PETG, 4 walls, 40% infill, no supports")
part("BallCaster", "CasterAssembly", "hardware", [
    cyl("new", "z", [("-Wheelbase", "0 mm")], "CasterDia", "CasterHeight - 14.5 mm", "14.5 mm"),
    ball("join", ("-Wheelbase", "0 mm", "CasterBallDia/2"), "CasterBallDia"),
    cyl("cut", "z", P_CASTER_M2, "2.4 mm", "CasterHeight - 14.5 mm", "14.5 mm"),
], (120, 120, 125))

# ---- printed: battery tray ------------------------------------------------
_out = "TrayInnerW + 2*TrayWall"
_tz = "ChassisZ - TrayInnerH - TrayWall"
part("BatteryTray", "BatteryAssembly", "printed", [
    box("new", ("-TrayX", _out), ("0 mm", "TrayLength"), (_tz, "TrayInnerH + TrayWall")),
    box("join", ("-TrayX", _out + " + 2*TrayFlange"), ("0 mm", "TrayLength"), ("ChassisZ - TrayFlangeThk", "TrayFlangeThk")),
    box("cut", ("-TrayX", "TrayInnerW"), ("TrayWall", "TrayLength"), ("ChassisZ - TrayInnerH", "TrayInnerH")),
    box("cut", ("-TrayX", _out), ("40 mm", "46 mm"), ("ChassisZ - TrayInnerH + 6 mm", "TrayInnerH - 16 mm")),
    box("cut", ("-TrayX", _out), ("-40 mm", "46 mm"), ("ChassisZ - TrayInnerH + 6 mm", "TrayInnerH - 16 mm")),
    cyl("cut", "z", P_TRAY, "M3Clear", "ChassisZ - TrayFlangeThk", "TrayFlangeThk"),
    cyl("cut", "x", [("TrayLength/2 - 5 mm", "ChassisZ - TrayInnerH/2")], "4 mm", "-TrayX - TrayInnerW", "2*TrayInnerW"),
], (60, 140, 90), orient="closed-end-down", settings="PETG, 4 walls, 30% infill, brim, no supports")
part("BatteryEnvelope_MAX", "BatteryAssembly", "envelope", [
    box("new", ("-TrayX", "BatteryMaxW"), ("-3 mm", "BatteryMaxL"), ("ChassisZ - TrayInnerH", "BatteryMaxH")),
], (40, 90, 220))

# ---- printed: electronics mounts ------------------------------------------
_bz = ("DeckZ", "BoardPlateThk")
_boss = ("DeckZ", "BoardPlateThk + BoardBossH")
part("RaspberryPi_Platform", "RaspberryPiAssembly", "printed", [
    box("new", ("-BoardX", "BoardPlateL"), ("PiY", "62 mm"), _bz, r="4 mm"),
    cyl("join", "z", P_PI, "6 mm", "DeckZ + BoardPlateThk", "BoardBossH"),
    box("cut", ("-BoardX + 10 mm", "40 mm"), ("PiY", "36 mm"), _bz),
    cyl("cut", "z", P_PI, "M25Clear", *_boss),
    hexa("cut", P_PI, "M25NutAF", "DeckZ", "M25NutDepth"),
    cyl("cut", "z", [P_BOARD_F[0], P_BOARD_F[1], P_BOARD_R[0], P_BOARD_R[1]], "M3Clear", *_bz),
], (60, 140, 90), orient="as-is", settings="PLA or PETG, 3 walls, 30% infill, no supports")
_pz = "DeckZ + BoardPlateThk + BoardBossH"
_pcb = _pz + " + 1.5 mm"
# Pi is rotated 180 deg about Z: USB/Ethernet to the rear, USB-C/HDMI to the left side
part("RaspberryPi4", "RaspberryPiAssembly", "hardware", [
    box("new", ("-BoardX", "85 mm"), ("PiY", "56 mm"), (_pz, "1.5 mm"), r="3 mm"),
    cyl("cut", "z", P_PI, "2.7 mm", _pz, "1.5 mm"),
    box("join", ("-BoardX - 34.9 mm", "21.3 mm"), ("PiY - 17.75 mm", "15.6 mm"), (_pcb, "13.5 mm")),
    box("join", ("-BoardX - 36.8 mm", "17.4 mm"), ("PiY + 1 mm", "13.2 mm"), (_pcb, "16 mm")),
    box("join", ("-BoardX - 36.8 mm", "17.4 mm"), ("PiY + 19 mm", "13.2 mm"), (_pcb, "16 mm")),
    box("join", ("-BoardX + 10 mm", "50.8 mm"), ("PiY - 24.5 mm", "5 mm"), (_pcb, "8.5 mm")),
    box("join", ("-BoardX + 31.3 mm", "8.9 mm"), ("PiY + 25.5 mm", "7.4 mm"), (_pcb, "3.2 mm")),
    box("join", ("-BoardX + 16.5 mm", "6.2 mm"), ("PiY + 25.5 mm", "7.4 mm"), (_pcb, "3 mm")),
    box("join", ("-BoardX + 3 mm", "6.2 mm"), ("PiY + 25.5 mm", "7.4 mm"), (_pcb, "3 mm")),
], (30, 130, 60))
part("MotorDriver_Mount", "MotorDriverAssembly", "printed", [
    box("new", ("-BoardX", "BoardPlateL"), ("-DriverY", "70 mm"), _bz, r="4 mm"),
    cyl("join", "z", P_DRV, "7 mm", "DeckZ + BoardPlateThk", "BoardBossH"),
    box("cut", ("-BoardX", "60 mm"), ("-DriverY", "38 mm"), _bz),
    cyl("cut", "z", P_DRV, "M3Clear", *_boss),
    hexa("cut", P_DRV, "M3NutAF", "DeckZ", "M3NutDepth"),
    cyl("cut", "z", [P_BOARD_F[2], P_BOARD_F[3], P_BOARD_R[2], P_BOARD_R[3]], "M3Clear", *_bz),
], (60, 140, 90), orient="as-is", settings="PLA or PETG, 3 walls, 30% infill, no supports")
part("MotorDriver_MDD10A", "MotorDriverAssembly", "hardware", [
    box("new", ("-BoardX", "84.5 mm"), ("-DriverY", "62 mm"), (_pz, "1.6 mm"), r="3 mm"),
    box("join", ("-BoardX", "60 mm"), ("-DriverY", "44 mm"), (_pz + " + 1.6 mm", "12 mm")),
    cyl("cut", "z", P_DRV, "3 mm", _pz, "1.6 mm"),
], (30, 30, 40))
part("IMU_Mount", "ImuAssembly", "printed", [
    box("new", ("0 mm", "22 mm"), ("0 mm", "46 mm"), _bz, r="3 mm"),
    cyl("join", "z", P_IMUB, "6 mm", "DeckZ + BoardPlateThk", "ImuBossH"),
    cyl("cut", "z", P_IMUB, "M25Clear", "DeckZ", "BoardPlateThk + ImuBossH"),
    hexa("cut", P_IMUB, "M25NutAF", "DeckZ", "M25NutDepth"),
    cyl("cut", "z", P_IMU, "M3Clear", *_bz),
], (60, 140, 90), orient="as-is", settings="PLA or PETG, 4 walls, 60% infill, no supports")
_iz = "DeckZ + BoardPlateThk + ImuBossH"
part("IMU_Board", "ImuAssembly", "hardware", [
    box("new", ("0 mm", "16 mm"), ("0 mm", "21 mm"), (_iz, "1.6 mm")),
    box("join", ("-1 mm", "4 mm"), ("0 mm", "4 mm"), (_iz + " + 1.6 mm", "1 mm")),
    cyl("cut", "z", P_IMUB, "3 mm", _iz, "1.6 mm"),
], (40, 80, 180))

# ---- printed: camera bracket ----------------------------------------------
part("Camera_Bracket", "CameraAssembly", "printed", [
    box("new", ("CameraX + 2 mm", "4 mm"), ("0 mm", "30 mm"), ("DeckZ", "CameraZ + CamHolePitchZ + 3.5 mm - DeckZ")),
    box("join", ("CameraX - 9 mm", "26 mm"), ("0 mm", "30 mm"), ("DeckZ", "4 mm")),
    box("join", ("CameraX - 4 mm", "8 mm"), ("13.5 mm", "3 mm"), ("DeckZ", "22 mm")),
    box("join", ("CameraX - 4 mm", "8 mm"), ("-13.5 mm", "3 mm"), ("DeckZ", "22 mm")),
    cyl("join", "x", P_CAMB, "4.6 mm", "CameraX + 4 mm", "4 mm"),
    cyl("cut", "x", P_CAMB, "M2Clear", "CameraX", "8 mm"),
    box("cut", ("CameraX + 2 mm", "4 mm"), ("0 mm", "14 mm"), ("CameraZ - 14 mm", "22 mm")),
    cyl("cut", "z", P_CAM, "M3Clear", "DeckZ", "4 mm"),
], (200, 110, 50), orient="on-side", settings="PETG, 4 walls, 40% infill, no supports")
_cx = "CameraX + 8 mm"
part("Camera_Module3", "CameraAssembly", "hardware", [
    box("new", (_cx + " + 0.56 mm", "1.12 mm"), ("0 mm", "25 mm"), ("CameraZ - 9.362 mm", "23.862 mm")),
    box("join", (_cx + " + 3.27 mm", "4.3 mm"), ("0 mm", "10.8 mm"), ("CameraZ - 5.4 mm", "10.8 mm")),
    cyl("join", "x", [("0 mm", "CameraZ")], "5.75 mm", _cx + " + 5.42 mm", "3.1 mm"),
    box("join", (_cx + " - 1.375 mm", "2.75 mm"), ("0 mm", "19.61 mm"), ("CameraZ - 9.362 mm", "5.71 mm")),
    cyl("cut", "x", P_CAMB, "2.2 mm", _cx, "1.12 mm"),
], (30, 130, 60))

# ---- printed: LiDAR tower --------------------------------------------------
_fx = "LidarX - 18.5 mm"
for side, sg in (("Left", 1), ("Right", -1)):
    fy = "FrameY*%d" % sg
    pts = [p for p in P_FRAME if p[1] == fy]
    ops = [box("new", (_fx, "113 mm"), (fy, "FrameThk"), ("DeckZ", "FrameHeight")),
           box("cut", (_fx, "89 mm"), (fy, "FrameThk"), ("DeckZ + 10 mm", "FrameHeight - 20 mm")),
           cyl("cut", "z", pts, "M3Clear", "DeckZ", "14 mm"),
           cyl("cut", "z", pts, "M3Clear", "LidarPlateZ - 14 mm", "14 mm")]
    for px, py in pts:
        for z in ("DeckZ + 6 mm", "LidarPlateZ - 6 mm - M3NutDepth"):
            ops.append(box("cut", (px, "M3NutAF"), ("(FrameY + 0.85 mm)*%d" % sg, "8.3 mm"), (z, "M3NutDepth")))
    part("LidarFrame_" + side, "LidarAssembly", "printed", ops, (200, 110, 50), orient="on-side",
         settings="PETG, 4 walls, 40% infill, no supports", same_as="LidarFrame_Left")
part("Lidar_Plate", "LidarAssembly", "printed", [
    box("new", (_fx, "113 mm"), ("0 mm", "80 mm"), ("LidarPlateZ", "LidarPlateThk"), r="5 mm"),
    cyl("cut", "z", P_FRAME + P_A2, "M3Clear", "LidarPlateZ", "LidarPlateThk"),
    cyl("cut", "z", P_A1, "M25Clear", "LidarPlateZ", "LidarPlateThk"),
    box("cut", ("LidarX", "26 mm"), ("0 mm", "24 mm"), ("LidarPlateZ", "LidarPlateThk")),
], (200, 110, 50), orient="as-is", settings="PETG, 4 walls, 50% infill, no supports")
_lz = "LidarPlateZ + LidarPlateThk"
_lf = _lz + " + LidarStandoff"
part("Lidar_Standoffs", "LidarAssembly", "hardware",
     [cyl("new", "z", [p], "5 mm", _lz, "LidarStandoff") for p in P_A1], (200, 170, 80))
part("RPLIDAR_A1M8", "LidarAssembly", "hardware", [
    cyl("new", "z", [("LidarX", "0 mm")], "70 mm", _lf, "30 mm"),
    box("join", ("LidarX + 7 mm - 14 mm", "70 mm"), ("0 mm", "46 mm"), (_lf, "5.5 mm")),
    cyl("join", "z", [("LidarX - 45.6 mm", "0 mm")], "32 mm", _lf + " - 21 mm", "26.5 mm"),
    box("join", ("LidarX - 6 mm", "46 mm"), ("0 mm", "57 mm"), (_lf + " - 7.5 mm", "7.5 mm")),
], (25, 25, 30))

# ---- fasteners (simplified) -----------------------------------------------
FASTENERS = []   # (name, qty, use)


def bolts(name, use, pts, z_head, length, d="3 mm", hd="5.5 mm", hh="1.65 mm", up=False, nut=None, axis="z"):
    """Heads at z_head. up=False: head on top, shank pointing down."""
    FASTENERS.append((name, len(pts), use))
    if up:
        o = [cyl("new", axis, pts, d, z_head, length), cyl("new", axis, pts, hd, z_head + " - " + hh, hh)]
    else:
        o = [cyl("new", axis, pts, d, "%s - %s" % (z_head, length), length), cyl("new", axis, pts, hd, z_head, hh)]
    if nut:
        FASTENERS.append((nut[0], len(pts), use))
        if nut[1]:
            o.append(hexa("new", pts, "5.5 mm" if "M3" in nut[0] else "5 mm", nut[1], "2.4 mm" if "M3" in nut[0] else "2 mm"))
    return o


_f = []
_f += bolts("M3x16 button head", "Motor brackets to chassis", P_BRKT + P_BRKT_R, "DeckZ", "16 mm", nut=("M3 nut", "ChassisZ - BracketEarHeight - 2.4 mm"))
_f += bolts("M3x16 button head", "Chassis joint plate", P_SPL_F + P_SPL_R, "DeckZ", "16 mm", nut=("M3 nut", "ChassisZ - SpliceThk - 2.4 mm"))
_f += bolts("M3x12 button head", "Battery tray to chassis", P_TRAY, "DeckZ", "12 mm", nut=("M3 nut", "ChassisZ - TrayFlangeThk - 2.4 mm"))
_f += bolts("M3x12 button head", "Caster mount to chassis", P_CASTER, "DeckZ", "12 mm", nut=("M3 nut", "ChassisZ - 6.4 mm"))
_f += bolts("M3x8 button head", "Pi and driver plates to chassis", P_BOARD_F + P_BOARD_R, "DeckZ + BoardPlateThk", "8 mm", nut=("M3 nut", "ChassisZ + 0.1 mm"))
_f += bolts("M3x8 button head", "IMU mount to chassis", P_IMU, "DeckZ + BoardPlateThk", "8 mm", nut=("M3 nut", "ChassisZ + 0.1 mm"))
_f += bolts("M3x10 button head", "Camera bracket to chassis", P_CAM, "DeckZ + 4 mm", "10 mm", nut=("M3 nut", "ChassisZ + 0.1 mm"))
_f += bolts("M3x16 button head", "LiDAR frames to chassis (from below)", P_FRAME, "ChassisZ", "16 mm", up=True, nut=("M3 nut", "DeckZ + 6.1 mm"))
_f += bolts("M3x16 button head", "LiDAR plate to frames", P_FRAME, "LidarPlateZ + LidarPlateThk", "16 mm", nut=("M3 nut", "LidarPlateZ - 6 mm - M3NutDepth + 0.1 mm"))
_f += bolts("M2.5x12 pan head", "Raspberry Pi 4", P_PI, _pcb, "12 mm", d="2.5 mm", hd="4.7 mm", nut=("M2.5 nut", "DeckZ + 0.1 mm"))
_f += bolts("M3x12 button head", "Motor driver", P_DRV, _pz + " + 1.6 mm", "12 mm", nut=("M3 nut", "DeckZ + 0.1 mm"))
_f += bolts("M2.5x10 pan head", "IMU board (hole pattern unverified)", P_IMUB, _iz + " + 1.6 mm", "10 mm", d="2.5 mm", hd="4.7 mm", nut=("M2.5 nut", "DeckZ + 0.1 mm"))
part("Fasteners", "Fasteners", "hardware", _f, (210, 210, 215))
FASTENERS += [
    ("M3x8 button head + 0.5 mm washer", 12, "Motors to brackets. NEVER longer: 3.0 mm thread depth"),
    ("M3x8 pan head", 12, "Wheels to hubs"),
    ("M2x10 self-tapping / machine", 2, "Ball caster to mount"),
    ("M2x12 pan head + M2 nut", 4, "Camera to bracket"),
    ("M2.5 x 25 mm M-F standoff + M2.5x8 screw + M2.5 nut", 4, "RPLIDAR A1 only"),
    ("M3x8 button head", 4, "RPLIDAR A2 only, instead of standoffs. Max 4 mm into LiDAR"),
    ("Cable tie, 3.6 mm", 6, "Battery stop, converter and cable strain relief"),
]


# ---- evaluation for the non-Fusion kernel ---------------------------------
def values(overrides=None):
    import math
    env = {"sqrt": math.sqrt, "__builtins__": {}}
    out = {}
    for n, e, _, _ in PARAMS:
        if overrides and n in overrides:
            e = overrides[n]
        env[n] = out[n] = float(eval(str(e).replace(" mm", ""), env))
    return out


def ev(expr, vals):
    import math
    return float(eval(str(expr).replace(" mm", ""), {"sqrt": math.sqrt, "__builtins__": {}}, vals))
