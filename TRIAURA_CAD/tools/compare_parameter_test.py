"""Compares Fusion's parameter test with the independent kernel, part by part."""
import json, os, sys
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import validate as W
import cadquery as cq
import triaura_spec as S

L = json.load(open(os.path.join(W.ROOT, "exports", "fusion", "parameter_test.json")))
print("script error:", L.get("error"), "| unhealthy:", L.get("unhealthy_changed"), L.get("unhealthy_restored"))
for state, over in (("changed", L["change"]), ("restored", None)):
    V = S.values(over)
    bad, wv, wc = [], 0, 0
    for p in S.PARTS:
        bs = W.build(p, V)
        v = sum(b.Volume() for b in bs)
        c = [sum(getattr(b.Center(), a) * b.Volume() for b in bs) / v for a in "xyz"]
        f = L[state][p["name"]]
        dv, dc = abs(f[0] - v) / v * 100, max(abs(a - b) for a, b in zip(f[1:], c))
        wv, wc = max(wv, dv), max(wc, dc)
        if dv > 0.01 or dc > 0.01:
            bad.append((p["name"], round(dv, 3), round(dc, 3)))
    print("%-8s parts %d | worst volume diff %.4f%% | worst centre diff %.4f mm | mismatches %s" % (state, len(S.PARTS), wv, wc, bad))
