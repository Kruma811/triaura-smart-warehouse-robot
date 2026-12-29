"""Fusion 360 script: builds the complete, editable TRIAURA robot assembly.

Every length becomes a user parameter; every feature is a dimensioned sketch plus
an extrude driven by those parameters. Geometry comes from triaura_spec.py.
Run: Utilities > Scripts and Add-Ins > + > pick this folder > Run.
"""
import adsk.core as ac
import adsk.fusion as af
import importlib, json, math, os, sys, time, traceback

HERE = os.path.dirname(os.path.abspath(__file__))
OUT = os.path.join(os.path.dirname(HERE), "exports", "fusion")
AX = {"x": 0, "y": 1, "z": 2}
V = ac.ValueInput.createByString
# Circles are drawn slightly off position so Fusion does not infer alignments between
# them; the driving dimensions then move them to the exact parametric location.
JU, JV = 0.0031, 0.0023     # cm per circle


class Builder:
    def __init__(self, design, spec):
        self.d, self.S, self.um = design, spec, design.unitsManager
        self.log = {"errors": [], "warnings": [], "volumes_mm3": {}, "joints": [], "unconstrained": []}

    def cm(self, expr):
        return self.um.evaluateExpression(expr, "mm")

    # --- sketch helpers
    def open_sketch(self, comp, axis):
        plane = {"z": comp.xYConstructionPlane, "y": comp.xZConstructionPlane, "x": comp.yZConstructionPlane}[axis]
        sk = comp.sketches.add(plane)
        inplane = [a for a in "xyz" if a != axis]
        o = sk.modelToSketchSpace(ac.Point3D.create(0, 0, 0))
        dirs = {}
        for a in inplane:
            c = [0, 0, 0]
            c[AX[a]] = 1
            p = sk.modelToSketchSpace(ac.Point3D.create(*c))
            dirs[a] = abs(p.x - o.x) > 0.5          # True: this model axis is horizontal in the sketch
        n = sk.xDirection.crossProduct(sk.yDirection)
        return sk, inplane, dirs, (n.x, n.y, n.z)[AX[axis]] > 0

    def pt(self, sk, inplane, u, v):
        c = [0, 0, 0]
        c[AX[inplane[0]]], c[AX[inplane[1]]] = u, v
        p = sk.modelToSketchSpace(ac.Point3D.create(*c))
        p.z = 0
        return p

    def dim(self, sk, p1, p2, horizontal, expr):
        O = af.DimensionOrientations
        a, b = p1.geometry, p2.geometry
        t = ac.Point3D.create((a.x + b.x) / 2 + 0.3, (a.y + b.y) / 2 + 0.3, 0)
        d = sk.sketchDimensions.addDistanceDimension(p1, p2, O.HorizontalDimensionOrientation if horizontal else O.VerticalDimensionOrientation, t)
        d.parameter.expression = expr

    def locate(self, sk, point, horizontal, expr):
        """Tie one coordinate of a sketch point to the origin with a parameter."""
        v = self.cm(expr)
        if abs(v) < 1e-7:
            g = sk.geometricConstraints
            (g.addVerticalPoints if horizontal else g.addHorizontalPoints)(sk.originPoint, point)
        else:
            self.dim(sk, sk.originPoint, point, horizontal, expr if v > 0 else "-(%s)" % expr)

    # --- features
    def extrude(self, comp, sk, positive, axis_start, h, mode, body):
        ex = comp.features.extrudeFeatures
        prof = ac.ObjectCollection.create()
        for i in range(sk.profiles.count):
            prof.add(sk.profiles.item(i))
        F = af.FeatureOperations
        inp = ex.createInput(prof, {"new": F.NewBodyFeatureOperation, "join": F.JoinFeatureOperation, "cut": F.CutFeatureOperation}[mode])
        inp.startExtent = af.OffsetStartDefinition.create(V(axis_start if positive else "-(%s)" % axis_start))
        inp.setOneSideExtent(af.DistanceExtentDefinition.create(V(h)),
                             af.ExtentDirections.PositiveExtentDirection if positive else af.ExtentDirections.NegativeExtentDirection)
        if mode == "cut":
            inp.participantBodies = [comp.bRepBodies.item(i) for i in range(comp.bRepBodies.count)]
        f = ex.add(inp)
        if not sk.isFullyConstrained:
            self.log["unconstrained"].append(comp.name)
        sk.isVisible = False
        return f

    def box(self, comp, op):
        sk, ip, dirs, pos = self.open_sketch(comp, "z")
        (cx, wx), (cy, wy), (z, h) = op["x"], op["y"], op["z"]
        lo = ["(%s) - (%s)/2" % (cx, wx), "(%s) - (%s)/2" % (cy, wy)]
        hi = ["(%s) + (%s)/2" % (cx, wx), "(%s) + (%s)/2" % (cy, wy)]
        a, b = self.pt(sk, ip, self.cm(lo[0]), self.cm(lo[1])), self.pt(sk, ip, self.cm(hi[0]), self.cm(hi[1]))
        r = sk.sketchCurves.sketchLines.addTwoPointRectangle(a, b)
        L = [r.item(i) for i in range(4)]
        for ln in L:
            s, e = ln.startSketchPoint.geometry, ln.endSketchPoint.geometry
            try:
                (sk.geometricConstraints.addHorizontal if abs(s.y - e.y) < 1e-6 else sk.geometricConstraints.addVertical)(ln)
            except Exception:
                pass                                    # already constrained
        p0, p2 = L[0].startSketchPoint, L[1].endSketchPoint
        self.dim(sk, p0, p2, True, wx)
        self.dim(sk, p0, p2, False, wy)
        self.locate(sk, p0, True, lo[0])
        self.locate(sk, p0, False, lo[1])
        f = self.extrude(comp, sk, pos, z, h, op["mode"], None)
        if op.get("r"):
            self.round(comp, f, op)

    def round(self, comp, f, op):
        edges = [e for e in f.bodies.item(0).edges
                 if e.geometry.curveType == ac.Curve3DTypes.Line3DCurveType and abs(e.startVertex.geometry.z - e.endVertex.geometry.z) > 1e-4]
        xs = [e.pointOnEdge.x for e in edges]
        if op.get("rside"):
            t = max(xs) if op["rside"] == "+x" else min(xs)
            edges = [e for e in edges if abs(e.pointOnEdge.x - t) < 1e-4]
        c = ac.ObjectCollection.create()
        for e in edges:
            c.add(e)
        inp = comp.features.filletFeatures.createInput()
        inp.edgeSetInputs.addConstantRadiusEdgeSet(c, V(op["r"]), False)
        comp.features.filletFeatures.add(inp)

    def cyl(self, comp, op):
        sk, ip, dirs, pos = self.open_sketch(comp, op["axis"])
        for k, (u, v) in enumerate(op["pts"], 1):
            c = self.pt(sk, ip, self.cm(u) + JU * k, self.cm(v) + JV * k)
            r = self.cm(op["d"]) / 2
            ci = sk.sketchCurves.sketchCircles.addByCenterRadius(c, r)
            dd = sk.sketchDimensions.addDiameterDimension(ci, ac.Point3D.create(c.x + r, c.y + r, 0))
            dd.parameter.expression = op["d"]
            self.locate(sk, ci.centerSketchPoint, dirs[ip[0]], u)
            self.locate(sk, ci.centerSketchPoint, dirs[ip[1]], v)
        self.extrude(comp, sk, pos, op["start"], op["h"], op["mode"], None)

    def hex(self, comp, op):
        """Regular hexagon, flats facing X, held by a construction circle."""
        sk, ip, dirs, pos = self.open_sketch(comp, "z")
        gc = sk.geometricConstraints
        for k0, (u, v) in enumerate(op["pts"], 1):
            cu, cv, R = self.cm(u) + JU * k0, self.cm(v) + JV * k0, self.cm(op["af"]) / math.sqrt(3)
            c = self.pt(sk, ip, cu, cv)
            ci = sk.sketchCurves.sketchCircles.addByCenterRadius(c, R)
            ci.isConstruction = True
            P = [self.pt(sk, ip, cu + R * math.cos(math.radians(30 + 60 * k)), cv + R * math.sin(math.radians(30 + 60 * k))) for k in range(6)]
            sl, L = sk.sketchCurves.sketchLines, []
            L.append(sl.addByTwoPoints(P[0], P[1]))
            for k in range(2, 6):
                L.append(sl.addByTwoPoints(L[-1].endSketchPoint, P[k]))
            L.append(sl.addByTwoPoints(L[-1].endSketchPoint, L[0].startSketchPoint))
            for ln in L:
                gc.addCoincident(ln.startSketchPoint, ci)
            for ln in L[1:]:
                gc.addEqual(L[0], ln)
            gc.addVertical(L[5])
            dd = sk.sketchDimensions.addDiameterDimension(ci, ac.Point3D.create(c.x + R, c.y + R, 0))
            dd.parameter.expression = "2*(%s)/sqrt(3)" % op["af"]
            self.locate(sk, ci.centerSketchPoint, True, u)
            self.locate(sk, ci.centerSketchPoint, False, v)
        self.extrude(comp, sk, pos, op["start"], op["h"], op["mode"], None)

    def ball(self, comp, op):
        """Sphere: half disc in the XZ plane revolved about its own vertical diameter."""
        sk, ip, dirs, pos = self.open_sketch(comp, "y")
        cx, cy, cz = op["c"]
        r = self.cm(op["d"]) / 2
        u, v = self.cm(cx), self.cm(cz)
        top, bot, mid = self.pt(sk, ip, u, v + r), self.pt(sk, ip, u, v - r), self.pt(sk, ip, u + r, v)
        ln = sk.sketchCurves.sketchLines.addByTwoPoints(top, bot)
        arc = sk.sketchCurves.sketchArcs.addByThreePoints(ln.startSketchPoint, mid, ln.endSketchPoint)
        gc = sk.geometricConstraints
        self.locate(sk, arc.centerSketchPoint, True, cx)
        self.locate(sk, arc.centerSketchPoint, False, cz)
        rd = sk.sketchDimensions.addRadialDimension(arc, ac.Point3D.create(mid.x + 0.3, mid.y, 0))
        rd.parameter.expression = "(%s)/2" % op["d"]
        for fn in (lambda: gc.addVertical(ln), lambda: gc.addCoincident(arc.centerSketchPoint, ln)):
            try:
                fn()
            except Exception:
                pass                                    # already inferred by Fusion
        rv = comp.features.revolveFeatures
        inp = rv.createInput(sk.profiles.item(0), ln, af.FeatureOperations.JoinFeatureOperation if op["mode"] == "join" else af.FeatureOperations.NewBodyFeatureOperation)
        inp.setAngleExtent(False, V("360 deg"))
        rv.add(inp)
        if not sk.isFullyConstrained:
            self.log["unconstrained"].append(comp.name)
        sk.isVisible = False

    # --- appearance
    def paint(self, comp, rgb):
        try:
            key = "TRIAURA %d-%d-%d" % rgb
            a = self.d.appearances.itemByName(key)
            if not a:
                base = None
                libs = ac.Application.get().materialLibraries
                for i in range(libs.count):
                    aps = libs.item(i).appearances
                    for j in range(aps.count):
                        if aps.item(j).name.startswith("Plastic - Matte"):
                            base = aps.item(j)
                            break
                    if base:
                        break
                a = self.d.appearances.addByCopy(base, key)
                for i in range(a.appearanceProperties.count):
                    cp = ac.ColorProperty.cast(a.appearanceProperties.item(i))
                    if cp:
                        cp.value = ac.Color.create(rgb[0], rgb[1], rgb[2], 255)
            for i in range(comp.bRepBodies.count):
                comp.bRepBodies.item(i).appearance = a
        except Exception as e:
            self.log["warnings"].append("appearance %s: %s" % (comp.name, e))

    # --- whole robot
    def run(self, progress):
        S, root = self.S, self.d.rootComponent
        for n, e, st, note in S.PARAMS:
            self.d.userParameters.add(n, V(e), "mm", "[%s] %s" % (st, note))
        groups, parts = {}, {}
        I = ac.Matrix3D.create
        for k, p in enumerate(S.PARTS):
            progress.progressValue = k
            progress.message = "Building " + p["name"]
            adsk_events()
            if p["group"] not in groups:
                g = root.occurrences.addNewComponent(I())
                g.component.name = p["group"]
                groups[p["group"]] = g
            if p["name"] == p["group"]:
                comp = groups[p["group"]].component
            else:
                occ = groups[p["group"]].component.occurrences.addNewComponent(I())
                occ.component.name = p["name"]
                comp = occ.component
                parts[p["name"]] = occ.createForAssemblyContext(groups[p["group"]])
            for n, op in enumerate(p["ops"]):
                try:
                    getattr(self, op["shape"])(comp, op)
                except Exception:
                    self.log["errors"].append("%s op %d %s/%s: %s" % (p["name"], n, op["mode"], op["shape"], traceback.format_exc(limit=-2)))
            self.log["volumes_mm3"][p["name"]] = sum(comp.bRepBodies.item(i).volume for i in range(comp.bRepBodies.count)) * 1000
            self.paint(comp, p["color"])
            for pl in (comp.sketches,):
                comp.isSketchFolderLightBulbOn = False
        self.joints(root, groups, parts)

    def joints(self, root, groups, parts):
        try:
            c = ac.ObjectCollection.create()
            for n, o in groups.items():
                if n not in ("LeftWheel", "RightWheel"):
                    c.add(o)
            root.rigidGroups.add(c, True).name = "base_link_rigid"
            for side, j in (("Left", "left_wheel_joint"), ("Right", "right_wheel_joint")):
                w = groups[side + "Wheel"]
                c = ac.ObjectCollection.create()
                c.add(parts["WheelHub_" + side])
                c.add(parts["Wheel_" + side])
                c.add(w)
                root.rigidGroups.add(c, True).name = side + "Wheel_rigid"
                body = parts["WheelHub_" + side].bRepBodies.item(0)
                face = max((f for f in body.faces if f.geometry.surfaceType == ac.SurfaceTypes.CylinderSurfaceType), key=lambda f: f.geometry.radius)
                geo = af.JointGeometry.createByNonPlanarFace(face, af.JointKeyPointTypes.MiddleKeyPoint)
                inp = root.asBuiltJoints.createInput(w, groups[side + "MotorAssembly"], geo)
                inp.setAsRevoluteJointMotion(af.JointDirections.ZAxisJointDirection)
                root.asBuiltJoints.add(inp).name = j
                self.log["joints"].append(j)
        except Exception:
            self.log["errors"].append("joints: " + traceback.format_exc(limit=-2))

    def interference(self):
        """Fusion's own clash check on the finished assembly."""
        try:
            c = ac.ObjectCollection.create()
            for o in self.d.rootComponent.allOccurrences:
                # screws and nuts are checked by tools/validate.py; here they take many minutes
                if o.component.bRepBodies.count and o.component.name != "Fasteners":
                    c.add(o)
            inp = self.d.createInterferenceInput(c)
            inp.areCoincidentFacesIncluded = False
            res = self.d.analyzeInterference(inp)
            out = []
            for i in range(res.count):
                r = res.item(i)
                if r.interferenceBody.volume * 1000 > 0.05:
                    out.append([r.entityOne.parentComponent.name if hasattr(r.entityOne, "parentComponent") else r.entityOne.name,
                                r.entityTwo.parentComponent.name if hasattr(r.entityTwo, "parentComponent") else r.entityTwo.name,
                                r.interferenceBody.volume * 1000])
            self.log["interference"] = out
        except Exception:
            self.log["warnings"].append("interference: " + traceback.format_exc(limit=-1))

    def save_log(self, t0):
        self.log["seconds"] = round(time.time() - t0, 1)
        os.makedirs(OUT, exist_ok=True)
        with open(os.path.join(OUT, "fusion_build_log.json"), "w") as f:
            json.dump(self.log, f, indent=1)

    def export(self):
        os.makedirs(os.path.join(OUT, "stl_in_place"), exist_ok=True)
        em = self.d.exportManager
        em.execute(em.createFusionArchiveExportOptions(os.path.join(OUT, "TRIAURA_Robot.f3d")))
        em.execute(em.createSTEPExportOptions(os.path.join(OUT, "TRIAURA_Robot_fusion.step"), self.d.rootComponent))
        kinds = {p["name"]: p["kind"] for p in self.S.PARTS}
        for o in self.d.rootComponent.allOccurrences:
            if kinds.get(o.component.name) == "printed":
                em.execute(em.createSTLExportOptions(o.component, os.path.join(OUT, "stl_in_place", o.component.name + ".stl")))


def adsk_events():
    import adsk
    adsk.doEvents()


def run(context):
    app = ac.Application.get()
    ui = app.userInterface
    t0 = time.time()
    b = None
    try:
        sys.path.insert(0, HERE)
        import triaura_spec
        importlib.reload(triaura_spec)
        app.documents.add(ac.DocumentTypes.FusionDesignDocumentType)
        design = af.Design.cast(app.activeProduct)
        design.designType = af.DesignTypes.ParametricDesignType
        try:
            design.designIntent = af.DesignIntentTypes.HybridDesignIntentType
        except Exception:
            pass
        design.fusionUnitsManager.distanceDisplayUnits = af.DistanceUnits.MillimeterDistanceUnits
        b = Builder(design, triaura_spec)
        pr = ui.createProgressDialog()
        pr.show("TRIAURA", "Building", 0, len(triaura_spec.PARTS))
        b.run(pr)
        pr.hide()
        design.activateRootComponent()          # the revolve leaves the caster active
        app.activeViewport.fit()
        b.export()
        b.save_log(t0)
        b.interference()
    except Exception:
        err = traceback.format_exc()
        if b:
            b.log["errors"].append(err)
        else:
            ui.messageBox("TRIAURA build failed:\n" + err)
    finally:
        if b:
            b.save_log(t0)
            e = b.log["errors"]
            ui.messageBox("TRIAURA assembly built in %.0f s with %d error(s).\nExports and log: %s\n\n%s" % (b.log["seconds"], len(e), OUT, "\n".join(e[:3])))
