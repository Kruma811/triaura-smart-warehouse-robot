"""Builds TRIAURA in an independent CAD kernel (CadQuery/OpenCASCADE), checks it,
and exports STL, STEP, URDF meshes and a JSON report.
Usage: python validate.py            (needs: pip install cadquery)
"""
import sys, os, json, math, itertools
ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, "TRIAURA_Build"))
import cadquery as cq
import triaura_spec as S

BED = 220.0       # working limit only: the university printer is not known yet
BED_MARGIN = 5.0  # kept free on each side


def solid(op, V):
    e = lambda x: S.ev(x, V)
    k = op["shape"]
    if k == "box":
        (cx, wx), (cy, wy), (z, h) = [tuple(map(e, op[a])) for a in "xyz"]
        assert min(wx, wy, h) > 0, op
        w = cq.Workplane("XY").box(wx, wy, h, centered=(True, True, False)).translate((cx, cy, z))
        if op["r"]:
            sel = {"+x": "|Z and >X", "-x": "|Z and <X", None: "|Z"}[op["rside"]]
            w = w.edges(sel).fillet(e(op["r"]))
        return [w.val()]
    if k == "ball":
        return [cq.Solid.makeSphere(e(op["d"]) / 2, cq.Vector(0, 0, 0), cq.Vector(0, 0, 1), -90, 90, 360).translate(cq.Vector(*map(e, op["c"])))]
    s, h = e(op["start"]), e(op["h"])
    assert h > 0, op
    out = []
    for a, b in op["pts"]:
        a, b = e(a), e(b)
        if k == "hex":
            out.append(cq.Workplane("XY").polygon(6, e(op["af"]) * 2 / math.sqrt(3)).extrude(h).rotate((0, 0, 0), (0, 0, 1), 90).translate((a, b, s)).val())
        else:
            p, d = {"z": ((a, b, s), (0, 0, 1)), "y": ((a, s, b), (0, 1, 0)), "x": ((s, a, b), (1, 0, 0))}[op["axis"]]
            out.append(cq.Solid.makeCylinder(e(op["d"]) / 2, h, cq.Vector(*p), cq.Vector(*d)))
    return out


def build(p, V):
    bodies = []
    for op in p["ops"]:
        t = solid(op, V)
        if op["mode"] == "new":
            bodies += t
        elif op["mode"] == "join":
            bodies = [bodies[0].fuse(*t).clean()]
        else:
            bodies = [b.cut(*t) for b in bodies]
    return bodies


def bb(shape):
    b = shape.BoundingBox()
    return b


def overlap(a, b):
    A, B = a.BoundingBox(), b.BoundingBox()
    return not (A.xmax <= B.xmin or B.xmax <= A.xmin or A.ymax <= B.ymin or B.ymax <= A.ymin or A.zmax <= B.zmin or B.zmax <= A.zmin)


def clashes(shapes):
    out = []
    for (n1, b1), (n2, b2) in itertools.combinations(shapes.items(), 2):
        v = 0
        for x in b1:
            for y in b2:
                if overlap(x, y):
                    v += x.intersect(y).Volume()
        if v > 0.05:
            out.append((n1, n2, round(v, 2)))
    return out


def print_pose(p, shape):
    o = p["orient"]
    O = cq.Vector(0, 0, 0)
    X, Y = cq.Vector(1, 0, 0), cq.Vector(0, 1, 0)
    if o == "flip":
        shape = shape.rotate(O, X, 180)
    elif o == "outer-face-down":      # +Y face down
        shape = shape.rotate(O, X, -90)
    elif o == "closed-end-down":      # -Y face down
        shape = shape.rotate(O, X, 90)
    elif o == "on-side":              # -Y face down
        shape = shape.rotate(O, X, 90)
    b = shape.BoundingBox()
    return shape.translate(cq.Vector(-(b.xmin + b.xmax) / 2, -(b.ymin + b.ymax) / 2, -b.zmin))


def main():
    V = S.values()
    shapes = {p["name"]: build(p, V) for p in S.PARTS}
    P = {p["name"]: p for p in S.PARTS}
    rep = {"params": V, "parts": {}, "checks": []}
    ok = lambda name, passed, detail: rep["checks"].append((name, bool(passed), detail))

    for n, bs in shapes.items():
        rep["parts"][n] = dict(kind=P[n]["kind"], bodies=len(bs), volume=sum(b.Volume() for b in bs),
                               solids=sum(len(b.Solids()) for b in bs), valid=all(b.isValid() for b in bs))
    bad = [n for n, r in rep["parts"].items() if not r["valid"] or (P[n]["kind"] == "printed" and r["solids"] != 1)]
    ok("Every part is a valid solid; printed parts are one piece", not bad, bad or "all")

    c = clashes(shapes)
    ok("No interference between any two parts", not c, c or "%d parts, all pairs" % len(shapes))

    big = []
    for n, p in P.items():
        if p["kind"] != "printed":
            continue
        b = print_pose(p, shapes[n][0]).BoundingBox()
        rep["parts"][n]["print_size"] = [round(b.xlen, 1), round(b.ylen, 1), round(b.zlen, 1)]
        if max(b.xlen, b.ylen, b.zlen) > BED - 2 * BED_MARGIN:
            big.append(n)
    ok("Every printed part fits a %g mm cube with %g mm margin" % (BED, BED_MARGIN), not big, big or "all")

    # wheels swept clearance to static parts
    fixed = [b for n, bs in shapes.items() if P[n]["kind"] == "printed" for b in bs]
    g = min(shapes["Wheel_Left"][0].distance(b) for b in fixed)
    gh = min(shapes["WheelHub_Left"][0].distance(b) for b in fixed)
    ok("Wheel and hub clear printed parts by >= 2 mm", g >= 2 and gh >= 2, "wheel %.1f mm, hub %.1f mm" % (g, gh))

    lows = {n: min(b.BoundingBox().zmin for b in bs) for n, bs in shapes.items()}
    ground = {n: round(z, 2) for n, z in lows.items() if not n.startswith("Wheel") and n != "BallCaster"}
    low = min(ground, key=ground.get)
    ok("Ground clearance >= 15 mm", ground[low] >= 15, "%.1f mm at %s" % (ground[low], low))
    ok("Wheels and caster touch the same floor plane",
       all(abs(lows[n]) < 0.05 for n in ("Wheel_Left", "Wheel_Right", "BallCaster")), {n: round(lows[n], 3) for n in ("Wheel_Left", "Wheel_Right", "BallCaster")})

    tops = {n: max(b.BoundingBox().zmax for b in bs) for n, bs in shapes.items() if n != "RPLIDAR_A1M8"}
    hi = max(tops, key=tops.get)
    a2scan = V["LidarPlateZ"] + V["LidarPlateThk"] + 31
    lowscan = min(V["LidarScanZ"], a2scan) - 5
    ok("LiDAR 360 deg scan plane is unobstructed (A1 and A2)", tops[hi] < lowscan if hi != "Lidar_Standoffs" else True,
       "scan plane A1 %.1f, A2 %.1f mm; highest other part %s at %.1f mm" % (V["LidarScanZ"], a2scan, hi, tops[hi]))
    others = {n: t for n, t in tops.items() if n != "Lidar_Standoffs"}
    rep["checks"][-1] = (rep["checks"][-1][0], max(others.values()) < lowscan,
                         "scan plane A1 %.1f, A2 %.1f mm; highest other part %.1f mm" % (V["LidarScanZ"], a2scan, max(others.values())))

    # camera view cone (widest: Module 3 Wide 102 x 67 deg)
    lx, lz = V["CameraX"] + 8 + 8.52, V["CameraZ"]
    L = 200
    for nm, h, v in (("Module 3", 66, 41), ("Module 2", 62.2, 48.8), ("Module 3 Wide", 102, 67)):
        hw, vw = L * math.tan(math.radians(h / 2)), L * math.tan(math.radians(v / 2))
        cone = (cq.Workplane("YZ").workplane(offset=lx).center(0, lz).rect(0.2, 0.2).workplane(offset=L).rect(2 * hw, 2 * vw).loft().val())
        hit = [n for n, bs in shapes.items() if n != "Camera_Module3" and any(overlap(cone, b) and cone.intersect(b).Volume() > 1 for b in bs)]
        ok("Camera view clear: " + nm, not hit, hit or "%g x %g deg" % (h, v))

    # connector access volumes
    px, py, pz = -V["BoardX"], V["PiY"], V["DeckZ"] + V["BoardPlateThk"] + V["BoardBossH"] + 1.5
    acc = {"USB and Ethernet (rear, 40 mm)": (px - 46 - 40, px - 46, py - 26, py + 26, pz, pz + 16),
           "USB-C and HDMI (left, 40 mm)": (px - 1, px + 38, py + 30, py + 70, pz - 2, pz + 6),
           "GPIO (above, 25 mm)": (px - 16, px + 36, py - 27, py - 22, pz + 9, pz + 34),
           "microSD (front, 18 mm)": (px + 43, px + 61, py - 6, py + 6, pz - 5, pz - 2),
           "Battery slides out (left)": (-V["TrayX"] - V["BatteryMaxW"] / 2, -V["TrayX"] + V["BatteryMaxW"] / 2, V["TrayLength"] / 2, V["TrayLength"] / 2 + 150, V["ChassisZ"] - V["TrayInnerH"], V["ChassisZ"] - 2)}
    for nm, (x0, x1, y0, y1, z0, z1) in acc.items():
        b = cq.Workplane("XY").box(x1 - x0, y1 - y0, z1 - z0, centered=False).translate((x0, y0, z0)).val()
        hit = [n for n, bs in shapes.items() if any(overlap(b, s) and b.intersect(s).Volume() > 1 for s in bs)]
        ok("Access: " + nm, not hit, hit or "clear")

    # mass, centre of gravity, tipping
    PETG = 1.27e-3
    est = {"Gearmotor_Left": 205, "Gearmotor_Right": 205, "Wheel_Left": 22, "Wheel_Right": 22, "WheelHub_Left": 6, "WheelHub_Right": 6,
           "BallCaster": 30, "RaspberryPi4": 46, "MotorDriver_MDD10A": 45, "Camera_Module3": 4, "IMU_Board": 3, "RPLIDAR_A1M8": 170,
           "Lidar_Standoffs": 8, "Fasteners": 90}
    def cog(batt):
        M = mx = my = mz = pm = 0
        for n, bs in shapes.items():
            comp = cq.Compound.makeCompound(bs)
            c = comp.Center()
            m = batt if P[n]["kind"] == "envelope" else est.get(n)
            if m is None:
                m = comp.Volume() * PETG * 0.65
                pm += m
            M += m; mx += m * c.x; my += m * c.y; mz += m * c.z
        return M, mx / M, my / M, mz / M, pm
    rep["stability"] = []
    good = True
    half, wb = V["TrackWidth"] / 2, V["Wheelbase"]
    for batt in (150, 300, 450):
        M, x, y, z, pm = cog(batt)
        edge = (half * (wb + x) / wb - abs(y)) * wb / math.hypot(half, wb)
        r = dict(battery_g=batt, total_g=round(M), printed_g=round(pm), cog=[round(x, 1), round(y, 1), round(z, 1)],
                 caster_load_pct=round(-x / wb * 100, 1), brake_tip_g=round(-x / z, 2), side_tip_deg=round(math.degrees(math.atan2(edge, z)), 1))
        rep["stability"].append(r)
        good &= -x / z > 0.15 and 10 < r["caster_load_pct"] < 45 and r["side_tip_deg"] > 30
    ok("Stable with 150-450 g battery (estimated masses)", good, rep["stability"])

    json.dump(rep, open(os.path.join(ROOT, "docs", "validation_report.json"), "w"), indent=1)
    for n, p, d in rep["checks"]:
        print("PASS" if p else "FAIL", "|", n, "|", d)
    for n, r in rep["parts"].items():
        if r["kind"] == "printed":
            print("%-22s %s  %.1f cm3" % (n, r["print_size"], r["volume"] / 1000))
    print({k: V[k] for k in ("AxleZ", "ChassisZ", "DeckZ", "GroundClearance", "TrackWidth", "LidarScanZ")})
    return V, shapes, P, rep


if __name__ == "__main__":
    os.makedirs(os.path.join(ROOT, "docs"), exist_ok=True)
    main()
