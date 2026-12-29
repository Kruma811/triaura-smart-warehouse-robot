#!/bin/bash
# Checks the generated robot description. Run inside Ubuntu 24.04.
cd "$(dirname "$0")/../triaura_description/urdf" || exit 1
ls /opt/ros 2>/dev/null
[ -f /opt/ros/jazzy/setup.bash ] && source /opt/ros/jazzy/setup.bash
python3 - <<'EOF'
import xml.etree.ElementTree as E, os
r = E.parse("triaura.urdf.xacro").getroot()
links = {l.get("name") for l in r.findall("link")}
joints = r.findall("joint")
kids = [j.find("child").get("link") for j in joints]
bad = [j.get("name") for j in joints if j.find("parent").get("link") not in links or j.find("child").get("link") not in links]
roots = links - set(kids)
miss = [m.get("filename") for m in r.iter("mesh") if not os.path.exists(m.get("filename").replace("package://triaura_description", ".."))]
print("links", len(links), "joints", len(joints), "roots", roots, "bad joints", bad, "duplicate children", len(kids) - len(set(kids)), "missing meshes", miss)
EOF
if command -v xacro >/dev/null; then
  xacro triaura.urdf.xacro > /tmp/triaura.urdf && echo XACRO_OK
  command -v check_urdf >/dev/null && check_urdf /tmp/triaura.urdf
else echo "xacro not installed here"; fi
