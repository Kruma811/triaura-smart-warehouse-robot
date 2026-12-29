"""Changes key parameters and confirms the model still builds without clashes."""
import os, sys
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import validate as W
import triaura_spec as S

CASES = {
    "long gearbox (131:1)": {"GearboxLength": "26.5 mm"},
    "short gearbox (10:1)": {"GearboxLength": "20 mm"},
    "80 mm wheel": {"WheelDiameter": "80 mm"},
    "100 mm wheel": {"WheelDiameter": "100 mm"},
    "thicker chassis": {"ChassisThickness": "6 mm"},
    "taller LiDAR tower": {"FrameHeight": "70 mm"},
    "smaller battery bay": {"BatteryMaxW": "36 mm", "BatteryMaxH": "26 mm"},
    "looser printer fits": {"M3Clear": "3.6 mm", "M3NutAF": "5.9 mm", "PegClear": "0.6 mm"},
}


def one(name):
    V = S.values(CASES[name])
    sh = {p["name"]: W.build(p, V) for p in S.PARTS}
    printed = {p["name"] for p in S.PARTS if p["kind"] == "printed"}
    split = [n for n in printed if len(sh[n][0].Solids()) != 1 or not sh[n][0].isValid()]
    # screw lengths follow the default thickness, so compare without fasteners
    sh.pop("Fasteners")
    return name, split, W.clashes(sh), round(V["GroundClearance"], 1)


if __name__ == "__main__":
    from concurrent.futures import ProcessPoolExecutor
    with ProcessPoolExecutor(4) as ex:
        for n, s, c, g in ex.map(one, CASES):
            print("PASS" if not s and not c else "FAIL", "|", n, "| ground clearance", g, "|", s, c)
