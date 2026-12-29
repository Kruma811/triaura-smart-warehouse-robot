"""Exports print STLs (print orientation), assembly STEP, URDF meshes + xacro,
drawings PDF, BOM and renders. Run after validate.py passes."""
import os, sys, csv, math
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import validate as W
import cadquery as cq
import triaura_spec as S
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.backends.backend_pdf import PdfPages
from matplotlib.collections import LineCollection
from mpl_toolkits.mplot3d.art3d import Poly3DCollection
from OCP.HLRBRep import HLRBRep_Algo, HLRBRep_HLRToShape
from OCP.HLRAlgo import HLRAlgo_Projector
from OCP.gp import gp_Ax2, gp_Pnt, gp_Dir
from OCP.BRepLib import BRepLib

R = W.ROOT
j = lambda *a: os.path.join(R, *a)
for d in ("exports/stl_print", "exports/step", "drawings", "docs", "triaura_description/meshes", "triaura_description/urdf"):
    os.makedirs(j(*d.split("/")), exist_ok=True)

V = S.values()
P = {p["name"]: p for p in S.PARTS}
SH = {n: W.build(p, V) for n, p in P.items()}
QTY = {}
for n, p in P.items():
    if p["kind"] == "printed":
        QTY[p.get("same_as", n)] = QTY.get(p.get("same_as", n), 0) + 1
HOLD = {"MotorBracket_Left": "motor not chosen", "CasterMount": "caster not chosen; M2 pilot needs test print",
        "BatteryTray": "battery not chosen", "IMU_Mount": "IMU hole spacing unverified", "Lidar_Plate": "LiDAR model to be identified",
        "MotorDriver_Mount": "driver not bought; drawing marks holes approximate", "Camera_Bracket": "camera version to be confirmed"}


def tri(shapes, tol=0.15):
    T = []
    for s in shapes:
        v, t = s.tessellate(tol, 0.3)
        v = np.array([p.toTuple() for p in v])
        T.append(v[np.array(t)])
    return np.concatenate(T)


def stl_write(path, T):
    n = np.cross(T[:, 1] - T[:, 0], T[:, 2] - T[:, 0])
    n /= np.maximum(np.linalg.norm(n, axis=1, keepdims=True), 1e-12)
    a = np.zeros(len(T), dtype=[("n", "<f4", 3), ("v", "<f4", (3, 3)), ("a", "<u2")])
    a["n"], a["v"] = n, T
    with open(path, "wb") as f:
        f.write(b"TRIAURA".ljust(80)); f.write(np.uint32(len(T)).tobytes()); f.write(a.tobytes())


# --- print STLs and STEP
for n in QTY:
    stl_write(j("exports", "stl_print", "%s_x%d.stl" % (n, QTY[n])), tri([W.print_pose(P[n], SH[n][0])], 0.05))
asm = cq.Assembly(name="TRIAURA")
for n, bs in SH.items():
    asm.add(cq.Compound.makeCompound(bs), name=n, color=cq.Color(*[c / 255 for c in P[n]["color"]]))
asm.export(j("exports", "step", "TRIAURA_Assembly.step"))

# --- URDF meshes (metres are applied by scale in the xacro)
mv = lambda T, x, y, z: T - np.array([x, y, z])
az = V["AxleZ"]
wheels = ("Wheel_", "WheelHub_")
skip = wheels + ("RPLIDAR", "Lidar_Standoffs", "Camera_Module3", "IMU_Board", "BallCaster", "Fasteners", "BatteryEnvelope")
stl_write(j("triaura_description", "meshes", "base_link.stl"), mv(tri([b for n, bs in SH.items() if not n.startswith(skip) for b in bs], 0.3), 0, 0, az))
stl_write(j("triaura_description", "meshes", "battery.stl"), mv(tri(SH["BatteryEnvelope_MAX"]), 0, 0, az))
wy = V["TrackWidth"] / 2
stl_write(j("triaura_description", "meshes", "left_wheel.stl"), mv(tri(SH["Wheel_Left"] + SH["WheelHub_Left"], 0.3), 0, wy, az))
stl_write(j("triaura_description", "meshes", "right_wheel.stl"), mv(tri(SH["Wheel_Right"] + SH["WheelHub_Right"], 0.3), 0, -wy, az))
stl_write(j("triaura_description", "meshes", "caster.stl"), mv(tri(SH["BallCaster"], 0.3), -V["Wheelbase"], 0, V["CasterBallDia"] / 2))
stl_write(j("triaura_description", "meshes", "lidar.stl"), mv(tri(SH["RPLIDAR_A1M8"] + SH["Lidar_Standoffs"], 0.3), V["LidarX"], 0, V["LidarScanZ"]))
camx = V["CameraX"] + 8 + 8.52
stl_write(j("triaura_description", "meshes", "camera.stl"), mv(tri(SH["Camera_Module3"], 0.2), camx, 0, V["CameraZ"]))
imuz = V["DeckZ"] + V["BoardPlateThk"] + V["ImuBossH"] + 1.6
stl_write(j("triaura_description", "meshes", "imu.stl"), mv(tri(SH["IMU_Board"], 0.2), 0, 0, imuz))

m = lambda x: "%.5f" % (x / 1000)
MASS = {"base": 1.05, "wheel": 0.028, "caster": 0.030, "lidar": 0.178, "camera": 0.004, "imu": 0.003, "battery": 0.300}
bx, bw = V["ChassisLength"], V["ChassisWidth"]


def inertial(mass, dims=None, cyl=None, xyz="0 0 0"):
    if cyl:
        r, h = cyl
        i = (mass * (3 * r * r + h * h) / 12, mass * r * r / 2, mass * (3 * r * r + h * h) / 12)
    else:
        x, y, z = dims
        i = (mass * (y * y + z * z) / 12, mass * (x * x + z * z) / 12, mass * (x * x + y * y) / 12)
    return ('<inertial><origin xyz="%s"/><mass value="%.4f"/><inertia ixx="%.3e" iyy="%.3e" izz="%.3e" ixy="0" ixz="0" iyz="0"/></inertial>' % ((xyz, mass) + tuple(max(q, 1e-7) for q in i)))


def link(name, mesh, color, inert, coll):
    return ('  <link name="%s">\n    <visual><geometry><mesh filename="package://triaura_description/meshes/%s.stl" scale="0.001 0.001 0.001"/></geometry>'
            '<material name="%s"/></visual>\n%s    %s\n  </link>\n' % (name, mesh, color, coll, inert))


def cbox(x, y, z, sx, sy, sz):
    return '    <collision><origin xyz="%s %s %s"/><geometry><box size="%s %s %s"/></geometry></collision>\n' % tuple(map(m, (x, y, z, sx, sy, sz)))


def joint(name, typ, parent, child, x, y, z, extra=""):
    return '  <joint name="%s" type="%s"><parent link="%s"/><child link="%s"/><origin xyz="%s %s %s" rpy="0 0 0"/>%s</joint>\n' % (name, typ, parent, child, m(x), m(y), m(z), extra)


cx = V["FrontOverhang"] - bx / 2
zc = V["ChassisZ"] + (V["ChassisThickness"] + V["RimHeight"]) / 2 - az
base_c = (cbox(cx, 0, zc, bx, bw, V["ChassisThickness"] + V["RimHeight"])
          + cbox(0, 0, (V["GroundClearance"] + V["ChassisZ"]) / 2 - az, 72, 2 * (V["MotorFaceY"] + 5), V["ChassisZ"] - V["GroundClearance"])
          + cbox(-V["TrayX"], 0, V["ChassisZ"] - (V["TrayInnerH"] + 3) / 2 - az, 72, V["TrayLength"], V["TrayInnerH"] + 3)
          + cbox(V["LidarX"] - 18.5, 0, (V["DeckZ"] + V["LidarPlateZ"] + 4) / 2 - az, 113, 80, V["FrameHeight"] + 4)
          + cbox(-V["BoardX"], 0, V["DeckZ"] + 14 - az, 108, 154, 28))
Tyre = 6.5
wc = '    <collision><origin rpy="1.570796 0 0"/><geometry><cylinder radius="%s" length="%s"/></geometry></collision>\n' % (m(V["WheelDiameter"] / 2), m(Tyre))
x = ['<?xml version="1.0"?>\n<!-- GENERATED by tools/export_all.py from triaura_spec.py. Do not edit dimensions here.\n'
     '     Masses are estimates until the real parts are weighed. -->\n<robot name="triaura" xmlns:xacro="http://www.ros.org/wiki/xacro">\n']
for k in ("WheelDiameter", "TrackWidth", "Wheelbase", "ChassisLength", "ChassisWidth"):
    x.append('  <xacro:property name="%s" value="%s"/>\n' % (k, m(V[k])))
for c, rgba in (("chassis", "0.27 0.35 0.47 1"), ("black", "0.12 0.12 0.12 1"), ("steel", "0.6 0.6 0.62 1"), ("green", "0.12 0.5 0.24 1"), ("blue", "0.15 0.35 0.85 1")):
    x.append('  <material name="%s"><color rgba="%s"/></material>\n' % (c, rgba))
x.append('  <link name="base_footprint"/>\n' + joint("base_joint", "fixed", "base_footprint", "base_link", 0, 0, az))
x.append(link("base_link", "base_link", "chassis", inertial(MASS["base"], (bx / 1000, bw / 1000, 0.06), xyz="%s 0 %s" % (m(-20), m(12))), base_c))
x.append(link("battery_link", "battery", "blue", inertial(MASS["battery"], (0.045, 0.15, 0.03), xyz="%s %s %s" % (m(-V["TrayX"]), m(-3), m(V["ChassisZ"] - V["TrayInnerH"] + 15 - az))), ""))
x.append(joint("battery_joint", "fixed", "base_link", "battery_link", 0, 0, 0))
dyn = '<axis xyz="0 1 0"/><limit effort="1.0" velocity="20.0"/><dynamics damping="0.001" friction="0.0"/>'
for s, y in (("left", wy), ("right", -wy)):
    x.append(link(s + "_wheel_link", s + "_wheel", "black", inertial(MASS["wheel"], cyl=(V["WheelDiameter"] / 2000, 0.01)), wc))
    x.append(joint(s + "_wheel_joint", "continuous", "base_link", s + "_wheel_link", 0, y, 0, dyn))
rb = V["CasterBallDia"] / 2
x.append(link("caster_link", "caster", "steel", inertial(MASS["caster"], (0.02, 0.02, 0.02)), '    <collision><geometry><sphere radius="%s"/></geometry></collision>\n' % m(rb)))
x.append(joint("caster_joint", "fixed", "base_link", "caster_link", -V["Wheelbase"], 0, rb - az))
x.append(link("lidar_link", "lidar", "black", inertial(MASS["lidar"], (0.09, 0.07, 0.05)), cbox(-8, 0, -5, 97, 70, 30)))
x.append(joint("lidar_joint", "fixed", "base_link", "lidar_link", V["LidarX"], 0, V["LidarScanZ"] - az))
x.append(link("camera_link", "camera", "green", inertial(MASS["camera"], (0.01, 0.025, 0.024)), ""))
x.append(joint("camera_joint", "fixed", "base_link", "camera_link", camx, 0, V["CameraZ"] - az))
x.append('  <link name="camera_optical_frame"/>\n  <joint name="camera_optical_joint" type="fixed"><parent link="camera_link"/><child link="camera_optical_frame"/><origin xyz="0 0 0" rpy="-1.570796 0 -1.570796"/></joint>\n')
x.append(link("imu_link", "imu", "blue", inertial(MASS["imu"], (0.016, 0.021, 0.003)), ""))
x.append(joint("imu_joint", "fixed", "base_link", "imu_link", 0, 0, imuz - az))
x.append('  <gazebo reference="caster_link"><mu1>0.01</mu1><mu2>0.01</mu2></gazebo>\n</robot>\n')
open(j("triaura_description", "urdf", "triaura.urdf.xacro"), "w").write("".join(x))
open(j("triaura_description", "package.xml"), "w").write('<?xml version="1.0"?>\n<package format="3">\n  <name>triaura_description</name>\n  <version>0.1.0</version>\n  <description>TRIAURA robot description generated from the CAD parameters</description>\n  <maintainer email="todo@example.com">TRIAURA</maintainer>\n  <license>TODO</license>\n  <buildtool_depend>ament_cmake</buildtool_depend>\n  <exec_depend>xacro</exec_depend>\n  <exec_depend>robot_state_publisher</exec_depend>\n  <export><build_type>ament_cmake</build_type></export>\n</package>\n')
open(j("triaura_description", "CMakeLists.txt"), "w").write('cmake_minimum_required(VERSION 3.8)\nproject(triaura_description)\nfind_package(ament_cmake REQUIRED)\ninstall(DIRECTORY urdf meshes DESTINATION share/${PROJECT_NAME})\nament_package()\n')

# --- BOM
with open(j("docs", "BOM.csv"), "w", newline="", encoding="utf-8-sig") as f:
    w = csv.writer(f)
    w.writerow(["Type", "Item", "Qty", "Material / reference part", "Status"])
    for n, q in QTY.items():
        w.writerow(["Printed", n, q, P[n]["settings"].split(",")[0], "HOLD: " + HOLD[n] if n in HOLD else "Ready for a test print once the printer is confirmed"])
    for r in (("12 V 37 mm gearmotor with encoder", 2, "Reference: Pololu 37D with 64 CPR encoder", "NOT CHOSEN"), ("Hub, 6 mm shaft, M3", 2, "Reference: Pololu 1999 (sold as a pair)", "Follows motor"),
              ("Wheel 90 x 10 mm", 2, "Reference: Pololu 1435-1439 (sold as a pair)", "NOT CHOSEN"), ("Ball caster 3/4 in metal", 1, "Reference: Pololu 955", "NOT CHOSEN"),
              ("2D LiDAR", 1, "In hand; plate fits RPLIDAR A1M8 or A2M8", "IDENTIFY MODEL"), ("Raspberry Pi 4 Model B", 1, "In hand", "OK"), ("Raspberry Pi Camera Module", 1, "In hand; bracket fits Module 2 and 3", "CONFIRM VERSION"),
              ("IMU", 1, "GY-521 (MPU6050) assumed", "MEASURE HOLES"), ("Motor driver", 1, "Cytron MDD10A", "NOT BOUGHT"),
              ("Battery, 3S", 1, "Must fit %g x %g x %g mm" % (V["BatteryMaxL"], V["BatteryMaxW"], V["BatteryMaxH"]), "NOT CHOSEN"), ("5 V converter for the Pi, fuse, power switch, E-stop", 1, "Not modelled; strap slots at the front of the deck", "NOT CHOSEN")):
        w.writerow(("Purchased",) + r)
    tot = {}
    for n, q, u in S.FASTENERS:
        tot.setdefault(n, [0, []]); tot[n][0] += q; tot[n][1].append("%d %s" % (q, u))
    for n, (q, u) in tot.items():
        w.writerow(["Fastener", n, q, "; ".join(u), ""])

# --- drawings
DIRS = {"top": ((0, 0, 1), (0, -1, 0)), "side": ((0, -1, 0), (1, 0, 0)), "front": ((1, 0, 0), (0, 1, 0)), "bottom": ((0, 0, -1), (0, 1, 0))}


def hlr(shapes, view):
    d, xd = DIRS[view]
    a = HLRBRep_Algo()
    for s in shapes:
        a.Add(s.wrapped)
    a.Projector(HLRAlgo_Projector(gp_Ax2(gp_Pnt(0, 0, 0), gp_Dir(*d), gp_Dir(*xd))))
    a.Update(); a.Hide()
    t = HLRBRep_HLRToShape(a)
    segs = []
    for c in (t.VCompound(), t.OutLineVCompound()):
        if c.IsNull():
            continue
        BRepLib.BuildCurves3d_s(c)
        for e in cq.Shape.cast(c).Edges():
            k = 2 if e.geomType() == "LINE" else 73
            segs.append(np.array([[p.x, p.y] for p in (e.positionAt(q) for q in np.linspace(0, 1, k))]))
    return segs


def dimline(ax, p, q, text, off, vert=False):
    if vert:
        xo = off
        ax.plot([p[0], xo], [p[1]] * 2, "b", lw=.35); ax.plot([q[0], xo], [q[1]] * 2, "b", lw=.35)
        ax.annotate("", (xo, p[1]), (xo, q[1]), arrowprops=dict(arrowstyle="<->", color="b", lw=.6))
        ax.text(xo, (p[1] + q[1]) / 2, text, color="b", fontsize=7, rotation=90, ha="right", va="center")
    else:
        ax.plot([p[0]] * 2, [p[1], off], "b", lw=.35); ax.plot([q[0]] * 2, [q[1], off], "b", lw=.35)
        ax.annotate("", (p[0], off), (q[0], off), arrowprops=dict(arrowstyle="<->", color="b", lw=.6))
        ax.text((p[0] + q[0]) / 2, off, text, color="b", fontsize=7, ha="center", va="bottom")


def page(pdf, title, note, segs, pad=45):
    fig = plt.figure(figsize=(16.54, 11.69))
    ax = fig.add_axes([.03, .1, .94, .84]); ax.set_aspect("equal"); ax.axis("off")
    ax.add_collection(LineCollection(segs, colors="k", linewidths=.7))
    a = np.concatenate(segs)
    ax.set_xlim(a[:, 0].min() - pad, a[:, 0].max() + pad); ax.set_ylim(a[:, 1].min() - pad, a[:, 1].max() + pad)
    fig.text(.03, .03, "TRIAURA  |  %s\n%s" % (title, note), fontsize=10)
    fig.text(.97, .03, "Units mm. Not to scale. PRELIMINARY: motor, battery, caster,\nLiDAR model and printer are not confirmed", fontsize=9, ha="right", color="r")
    return fig, ax, a


def close(pdf, fig, name):
    pdf.savefig(fig); fig.savefig(j("drawings", name + ".png"), dpi=75); plt.close(fig)


allb = [b for n, bs in SH.items() for b in bs]
ext = lambda n, i: (lambda b: [(b.xmin, b.xmax), (b.ymin, b.ymax), (b.zmin, b.zmax)][i])(cq.Compound.makeCompound(SH[n]).BoundingBox())
with PdfPages(j("drawings", "TRIAURA_Drawings.pdf")) as pdf:
    # page axes: top view -> (u = -Y, v = X); side view from the right -> (u = X, v = Z)
    fig, ax, a = page(pdf, "Assembly, top view", "Forward is up", hlr(allb, "top"))
    W2, F, B = V["ChassisWidth"] / 2, V["FrontOverhang"], V["FrontOverhang"] - V["ChassisLength"]
    ow = wy + V["WheelWidth"] / 2
    dimline(ax, (-ow, 0), (ow, 0), "%.0f overall width" % (2 * ow), F + 32)
    dimline(ax, (-wy, 0), (wy, 0), "%.0f track" % V["TrackWidth"], F + 20)
    dimline(ax, (-W2, B), (W2, B), "%.0f chassis" % (2 * W2), B - 16)
    dimline(ax, (-W2, B), (-W2, F), "%.0f" % V["ChassisLength"], -ow - 28, True)
    dimline(ax, (ow, 0), (ow, -V["Wheelbase"]), "%.0f axle to caster" % V["Wheelbase"], ow + 18, True)
    dimline(ax, (ow, 0), (ow, V["LidarX"]), "%.0f LiDAR axis" % V["LidarX"], ow + 18, True)
    close(pdf, fig, "01_top_view")

    fig, ax, a = page(pdf, "Assembly, right side view", "Forward is right", hlr(allb, "side"))
    top = max(b.BoundingBox().zmax for b in allb)
    ax.axhline(0, color="0.5", lw=.5)
    ax.axhline(V["LidarScanZ"], color="r", lw=.5, ls="--"); ax.text(B - 30, V["LidarScanZ"] + 1, "LiDAR scan plane", color="r", fontsize=7)
    dimline(ax, (B, 0), (B, top), "%.0f overall height" % top, B - 34, True)
    dimline(ax, (B, 0), (B, V["DeckZ"]), "%.0f deck" % V["DeckZ"], B - 18, True)
    dimline(ax, (F, 0), (F, V["LidarScanZ"]), "%.1f scan plane" % V["LidarScanZ"], F + 38, True)
    dimline(ax, (F, 0), (F, V["CameraZ"]), "%.0f lens" % V["CameraZ"], F + 24, True)
    dimline(ax, (20, 0), (20, V["GroundClearance"]), "%.1f" % V["GroundClearance"], F + 10, True)
    dimline(ax, (-V["Wheelbase"], 0), (0, 0), "%.0f axle to caster" % V["Wheelbase"], -14)
    dimline(ax, (B, 0), (F, 0), "%.0f" % V["ChassisLength"], -26)
    close(pdf, fig, "02_side_view")

    fig, ax, a = page(pdf, "Assembly, front view", "", hlr(allb, "front"))
    dimline(ax, (-ow, 0), (ow, 0), "%.0f" % (2 * ow), -14)
    close(pdf, fig, "03_front_view")

    # exploded
    EX = {"Chassis": 0, "LeftMotorAssembly": -30, "RightMotorAssembly": -30, "CasterAssembly": -45, "BatteryAssembly": -45, "RaspberryPiAssembly": 45,
          "MotorDriverAssembly": 45, "ImuAssembly": 35, "CameraAssembly": 40, "LidarAssembly": 75}
    sh2, lab = [], []
    for n, bs in SH.items():
        g = P[n]["group"]
        if g == "Fasteners":
            continue
        dz, dy, dx = EX.get(g, 0), 0, 0
        if "Wheel" in g:
            dy = 45 if "Left" in g else -45
        if "MotorAssembly" in g and n.startswith("MotorBracket"):
            dy = 14 if "Left" in g else -14
        if n == "Chassis_Rear": dx = -25
        if n == "Chassis_JointPlate": dz = -22
        if n in ("BallCaster",): dz -= 20
        if n in ("BatteryEnvelope_MAX",): dy = 110
        if n in ("RaspberryPi4", "MotorDriver_MDD10A", "IMU_Board"): dz += 22
        if n == "Camera_Module3": dx = 25
        if n == "Lidar_Plate": dz += 18
        if n == "Lidar_Standoffs": dz += 32
        if n == "RPLIDAR_A1M8": dz += 60
        sh2.append((n, [b.translate(cq.Vector(dx, dy, dz)) for b in bs]))

    def render(items, title, name, labels=False, elev=24, azim=-52):
        fig = plt.figure(figsize=(16.54, 11.69)); ax = fig.add_axes([0, .05, 1, .92], projection="3d", computed_zorder=False)
        el, zz = math.radians(elev), math.radians(azim)
        view = np.array([math.cos(el) * math.cos(zz), math.cos(el) * math.sin(zz), math.sin(el)])
        F_, C = [], []
        for n, bs in items:
            T = tri(bs, 0.4); N = np.cross(T[:, 1] - T[:, 0], T[:, 2] - T[:, 0]); N /= np.maximum(np.linalg.norm(N, axis=1, keepdims=True), 1e-9)
            k = N @ view > 0
            sh = .45 + .55 * np.clip(N[k] @ np.array([.35, -.45, .82]), 0, 1)
            F_.append(T[k]); C.append(np.clip(np.array(P[n]["color"]) / 255 * sh[:, None] + .06, 0, 1))
        F_, C = np.concatenate(F_), np.concatenate(C)
        o = np.argsort(F_.mean(1) @ view)
        ax.add_collection3d(Poly3DCollection(F_[o], facecolors=C[o], edgecolors=C[o], linewidths=.1))
        lo, hi = F_.reshape(-1, 3).min(0), F_.reshape(-1, 3).max(0); c = (lo + hi) / 2; r = (hi - lo).max() / 2 * .72
        ax.set_xlim(c[0] - r, c[0] + r); ax.set_ylim(c[1] - r, c[1] + r); ax.set_zlim(c[2] - r, c[2] + r); ax.set_box_aspect((1, 1, 1)); ax.view_init(elev, azim); ax.axis("off")
        if labels:
            for n, bs in items:
                q = cq.Compound.makeCompound(bs).BoundingBox()
                ax.text(q.xmax, q.center.y, q.zmax, n, fontsize=7, zorder=9, bbox=dict(fc="w", ec="0.6", lw=.3, pad=1))
        fig.text(.03, .03, "TRIAURA  |  " + title, fontsize=10)
        close(pdf, fig, name)
    render(sh2, "Exploded assembly (fasteners hidden)", "04_exploded", True)
    render(list(SH.items()), "Assembly, isometric from front right", "05_isometric")

    # part drawings with hole tables
    face = {"MotorBracket_Left": "front_y", "Camera_Bracket": "front", "LidarFrame_Left": "front_y"}
    DIRS["front_y"] = ((0, 1, 0), (-1, 0, 0))
    for k, n in enumerate(QTY):
        v = face.get(n, "top")
        segs = hlr(SH[n], v)
        fig, ax, a = page(pdf, "%s  (qty %d)" % (n, QTY[n]), P[n]["settings"] + ("\nHOLD: " + HOLD[n] if n in HOLD else ""), segs, 30)
        (u0, v0), (u1, v1) = a.min(0), a.max(0)
        dimline(ax, (u0, v0), (u1, v0), "%.1f" % (u1 - u0), v0 - 10); dimline(ax, (u0, v0), (u0, v1), "%.1f" % (v1 - v0), u0 - 10, True)
        want = {"top": "z", "front": "x", "front_y": "y"}[v]
        rows, seen = [], set()
        for op in P[n]["ops"]:
            if op["mode"] != "cut" or op["shape"] not in ("cyl", "hex") or op["axis"] != want:
                continue
            for p in op["pts"]:
                A_, B_ = S.ev(p[0], V), S.ev(p[1], V)
                u, w_ = {"top": (-B_, A_), "front": (A_, B_), "front_y": (-A_, B_)}[v]
                t = ("dia %.2f%s" % (S.ev(op["d"], V), " underside, 3.4 deep" if "PegClear" in op["d"] else "")) if op["shape"] == "cyl" else ("nut AF %.2f x %.1f deep" % (S.ev(op["af"], V), S.ev(op["h"], V)))
                if (round(u, 2), round(w_, 2), t) in seen: continue
                seen.add((round(u, 2), round(w_, 2), t)); rows.append((u - u0, w_ - v0, t, u, w_))
        rows.sort(key=lambda r: (round(r[1], 1), r[0]))
        num = {}
        for r in rows:
            num.setdefault((round(r[0], 2), round(r[1], 2)), []).append(r[2])
        ax.set_xlim(u0 - 30, u1 + (u1 - u0) * .9 + 60)
        lines = ["Hole   X      Y      Size   (from lower-left corner)"]
        for i, ((hx, hy), t) in enumerate(num.items(), 1):
            ax.text(hx + u0 + 2, hy + v0 + 2, str(i), color="r", fontsize=7); lines.append("%3d  %6.2f %6.2f  %s" % (i, hx, hy, ", ".join(t)))
        fig.text(.62, .93, "\n".join(lines), family="monospace", fontsize=8, va="top")
        close(pdf, fig, "%02d_%s" % (6 + k, n))
print("exported", len(QTY), "print files; fasteners:", {n: q for n, (q, _) in tot.items()})
