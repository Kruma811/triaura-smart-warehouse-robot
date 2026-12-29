"""Fusion 360 script: proves the open TRIAURA design really is parametric.

Changes several user parameters, records every part's volume and centre, restores
the original values, records again, and saves screenshots. The design ends unchanged.
"""
import adsk.core as ac
import adsk.fusion as af
import json, os, traceback

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
OUT = os.path.join(ROOT, "exports", "fusion")
CHANGE = {"WheelDiameter": "100 mm", "ChassisThickness": "6 mm", "FrameHeight": "70 mm", "M3NutAF": "5.9 mm", "M3Clear": "3.6 mm",
          "M25NutAF": "5.4 mm", "BatteryMaxW": "36 mm", "PiY": "38 mm", "LidarX": "46 mm"}


def snapshot(d):
    out = {}
    for o in d.rootComponent.allOccurrences:
        b = o.component.bRepBodies
        if b.count:
            v = m = 0
            c = [0, 0, 0]
            for i in range(b.count):
                p = b.item(i).physicalProperties
                v += p.volume
                q = p.centerOfMass
                c = [c[0] + q.x * p.volume, c[1] + q.y * p.volume, c[2] + q.z * p.volume]
            out[o.component.name] = [v * 1000] + [k / v * 10 for k in c]
    return out


def unhealthy(d):
    t = d.timeline
    return [t.item(i).name for i in range(t.count) if t.item(i).healthState not in (af.FeatureHealthStates.HealthyFeatureHealthState, af.FeatureHealthStates.RolledBackFeatureHealthState, af.FeatureHealthStates.SuppressedFeatureHealthState)]


def run(context):
    app = ac.Application.get()
    log = {"change": CHANGE}
    try:
        d = af.Design.cast(app.activeProduct)
        d.activateRootComponent()
        U = d.userParameters
        old = {n: U.itemByName(n).expression for n in CHANGE}
        try:
            for n, e in CHANGE.items():
                U.itemByName(n).expression = e
            d.computeAll()
            log["changed"], log["unhealthy_changed"] = snapshot(d), unhealthy(d)
        finally:
            for n, e in old.items():
                U.itemByName(n).expression = e
            d.computeAll()
        log["restored"], log["unhealthy_restored"] = snapshot(d), unhealthy(d)
        r = d.rootComponent
        r.isJointsFolderLightBulbOn = False
        r.isOriginFolderLightBulbOn = False
        vp = app.activeViewport
        for name, eye in (("front", (60, -45, 38)), ("rear", (-60, 50, 45)), ("below", (45, -50, -35))):
            cam = vp.camera
            cam.isSmoothTransition = False
            cam.target = ac.Point3D.create(-4, 0, 7)
            cam.eye = ac.Point3D.create(*eye)
            cam.upVector = ac.Vector3D.create(0, 0, 1)
            cam.isFitView = True
            vp.camera = cam
            vp.refresh()
            vp.saveAsImageFile(os.path.join(OUT, "fusion_view_%s.png" % name), 1600, 1000)
        em = d.exportManager
        em.execute(em.createFusionArchiveExportOptions(os.path.join(OUT, "TRIAURA_Robot.f3d")))
    except Exception:
        log["error"] = traceback.format_exc()
    with open(os.path.join(OUT, "parameter_test.json"), "w") as f:
        json.dump(log, f, indent=1)
    app.userInterface.messageBox("Parameter test finished." + ("\n" + log["error"] if "error" in log else ""))
