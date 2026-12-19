#!/usr/bin/env python3
"""Static consistency checker for the DrinkBot workspace (no ROS needed).

Verifies, without a ROS installation:
  * every Python file compiles;
  * every YAML / RViz file parses;
  * every XML-ish file (package.xml, xacro, SRDF, world) is well-formed;
  * rosidl interface files are structurally valid (primitives, 2 '---');
  * joint names agree across URDF, ros2_control, controllers.yaml,
    moveit_controllers.yaml and the SRDF;
  * the URDF xacro is YAML-scalar-safe (gazebo_ros2_control passes the
    expanded URDF to rcl as `--param robot_description:=<urdf>` and rcl
    re-parses the value with libyaml);
  * OMPL planning request adapters exist in ROS 2 Humble;
  * the RViz config uses ROS 2 display/tool/view class names;
  * controllers.yaml defines '<name>.type' under the controller_manager node
    for every controller the launch file spawns;
  * SRDF named states stay inside the URDF joint limits;
  * station.yaml collision arrays are consistent and mirror the Gazebo
    world models;
  * station poses match the grasp stack-up (surface + cup height +
    grasp offset) and the gripper geometry keeps tool0 flush with the
    gripper body with fingers hanging below it;
  * DS jar arrays are consistent and recipe ingredients reference
    configured DS jars;
  * setup.py entry points point at existing modules and CMakeLists
    reference existing interface files.

Usage:  python3 tools/check_workspace.py [workspace_dir]
Exit code 0 = all checks passed.
"""

import os
import re
import sys
import xml.etree.ElementTree as ET
from py_compile import compile as py_compile

import yaml

WS = sys.argv[1] if len(sys.argv) > 1 else os.path.join(os.path.dirname(__file__), "..")
SRC = os.path.join(WS, "src")

PASS, FAIL = [], []


def check(name, ok, detail=""):
    (PASS if ok else FAIL).append((name, detail))
    print(f"[{'PASS' if ok else 'FAIL'}] {name}" + (f" -- {detail}" if detail and not ok else ""))


def walk(suffix):
    for root, _dirs, files in os.walk(SRC):
        for f in sorted(files):
            if f.endswith(suffix):
                yield os.path.join(root, f)


# --------------------------------------------------------------------------
# 1) Python compiles
# --------------------------------------------------------------------------
py_files = list(walk(".py")) + [
    os.path.join(WS, "tools", "check_workspace.py")]
bad = []
for path in py_files:
    try:
        py_compile(path, doraise=True)
    except Exception as exc:  # noqa: BLE001
        bad.append(f"{os.path.relpath(path, WS)}: {exc}")
check(f"python compiles ({len(py_files)} files)", not bad, "; ".join(bad))

# --------------------------------------------------------------------------
# 2) YAML / RViz parse
# --------------------------------------------------------------------------
yamls = list(walk(".yaml")) + list(walk(".rviz"))
bad = []
for path in yamls:
    try:
        with open(path) as fh:
            yaml.safe_load(fh)
    except Exception as exc:  # noqa: BLE001
        bad.append(f"{os.path.relpath(path, WS)}: {exc}")
check(f"yaml parses ({len(yamls)} files)", not bad, "; ".join(bad))

# --------------------------------------------------------------------------
# 3) XML well-formedness
# --------------------------------------------------------------------------
xmlish = list(walk(".xml")) + list(walk(".xacro")) + list(walk(".srdf")) + list(walk(".world"))
bad = []
for path in xmlish:
    try:
        ET.parse(path)
    except Exception as exc:  # noqa: BLE001
        bad.append(f"{os.path.relpath(path, WS)}: {exc}")
check(f"xml well-formed ({len(xmlish)} files)", not bad, "; ".join(bad))

# --------------------------------------------------------------------------
# 3b) No xacro file shadows xacro built-in global symbols
#     (e.g. a property named "pi" makes xacro print a warning to stderr,
#      and launch's Command substitution treats any stderr as fatal)
# --------------------------------------------------------------------------
XACRO_BUILTINS = {"pi", "true", "false", "True", "False", "now", "arg", "optenv", "env"}
bad = []
for path in list(walk(".xacro")):
    try:
        root = ET.parse(path).getroot()
    except Exception:
        continue
    for node in root.iter():
        tag = node.tag.split("}")[-1]
        if tag == "property":
            name = node.get("name", "")
            if name in XACRO_BUILTINS:
                bad.append(f"{os.path.relpath(path, WS)}: "
                           f"property '{name}' shadows a xacro built-in")
check("no xacro built-in symbol shadowing", not bad, "; ".join(bad))

# --------------------------------------------------------------------------
# 3c) ROS parameter YAML files must use the ros__parameters structure.
#     rcl rejects files whose node keys lack a ros__parameters block
#     ("Couldn't parse parameters file") -- which crashes gazebo_ros2_control
#     inside gzserver with a segfault.
# --------------------------------------------------------------------------
PARAM_YAMLS = [
    "drinkbot_bringup/config/controllers.yaml",
    "drinkbot_bringup/config/station.yaml",
    "drinkbot_bringup/config/recipes.yaml",
    "drinkbot_bringup/config/ds_params.yaml",
]
bad = []
for rel in PARAM_YAMLS:
    path = os.path.join(SRC, rel)
    if not os.path.exists(path):
        bad.append(f"{rel}: missing")
        continue
    with open(path) as fh:
        data = yaml.safe_load(fh) or {}
    for key, val in data.items():
        if not isinstance(val, dict) or "ros__parameters" not in val:
            bad.append(f"{rel}: top-level key '{key}' has no ros__parameters block")
check("param yamls use ros__parameters structure", not bad, "; ".join(bad))

# --------------------------------------------------------------------------
# 3d) The description URDF xacro must be YAML-scalar-safe.
#     gazebo_ros2_control passes the whole expanded URDF to rcl as ONE
#     argument, `--param robot_description:=<urdf>`, and rcl re-parses the
#     value after ":=" with libyaml (rcl_parse_yaml_value ->
#     parse_value_events). The URDF text must therefore parse as a single
#     YAML plain scalar:
#       * `word: text` (colon + space) anywhere turns it into a MAPPING and
#         parse_value_events hits "Unknown YAML event" -> "Couldn't parse
#         parameter override rule" -> the plugin aborts and the
#         controller_manager never starts (spawners die after 60 s);
#       * ` #` (space + hash) is a YAML comment and silently truncates the
#         URDF mid-string.
#     xacro copies XML comments verbatim into the expanded URDF, so they are
#     scanned too. See src/drinkbot_description/README.md.
# --------------------------------------------------------------------------
def yaml_scalar_safe(text):
    """Mimic rcl's parse_value_events: the value must be ONE YAML scalar."""
    try:
        events = list(yaml.parse(text))
    except yaml.YAMLError as exc:
        return False, f"YAML parse error: {str(exc).splitlines()[0]}"
    collections = [e for e in events if isinstance(
        e, (yaml.MappingStartEvent, yaml.SequenceStartEvent, yaml.AliasEvent))]
    if collections:
        return False, "value parses as a YAML collection, not a single scalar"
    scalars = [e for e in events if isinstance(e, yaml.ScalarEvent)]
    if len(scalars) != 1:
        return False, f"expected exactly 1 scalar, got {len(scalars)}"
    return True, ""


bad = []
urdf_rel = "drinkbot_description/urdf/drinkbot.urdf.xacro"
urdf_path = os.path.join(SRC, urdf_rel)
urdf = open(urdf_path).read()
for i, line in enumerate(urdf.splitlines(), 1):
    m = re.search(r":\s", line)
    if m:
        bad.append(f"{urdf_rel}:{i}: colon+whitespace near "
                   f"{line[max(0, m.start() - 20):m.start() + 20].strip()!r}")
    m = re.search(r"\s#", line)
    if m:
        bad.append(f"{urdf_rel}:{i}: space+hash (YAML comment) near "
                   f"{line[max(0, m.start() - 20):m.start() + 20].strip()!r}")
    if line.rstrip().endswith(":"):
        bad.append(f"{urdf_rel}:{i}: line ends with a colon")
_ok, _detail = yaml_scalar_safe(urdf)
if not _ok:
    bad.append(_detail)
check("URDF xacro is YAML-scalar-safe (rcl --param rule)", not bad, "; ".join(bad))

# --------------------------------------------------------------------------
# 4) Interface files structural check
# --------------------------------------------------------------------------
ALLOWED = {"bool", "byte", "char", "int8", "uint8", "int16", "uint16",
           "int32", "uint32", "int64", "uint64", "float32", "float64",
           "string", "wstring"}
IFACE_FILES = {"msg": [], "srv": [], "action": []}
bad = []
for kind in IFACE_FILES:
    d = os.path.join(SRC, "drinkbot_msgs", kind)
    for path in sorted(os.listdir(d) if os.path.isdir(d) else []):
        full = os.path.join(d, path)
        IFACE_FILES[kind].append(path)
        with open(full) as fh:
            text = fh.read()
        if kind == "action" and text.count("---") != 2:
            bad.append(f"{path}: action needs exactly 2 '---'")
        if kind == "msg":
            sections = [text]
        elif kind == "srv":
            sections = text.split("---")
        else:
            sections = text.split("---")
        for section in sections:
            for line in section.splitlines():
                line = line.split("#", 1)[0].strip()  # trailing comments are legal
                if not line:
                    continue
                m = re.match(r"^([A-Za-z][A-Za-z0-9_/]*(?:\[\])?)\s+([a-z][a-z0-9_]*)$", line)
                if not m:
                    bad.append(f"{path}: bad field line {line!r}")
                    continue
                ftype = m.group(1).rstrip("[]")
                if ftype not in ALLOWED and "/" not in ftype and not ftype[0].isupper():
                    bad.append(f"{path}: unknown type {m.group(1)!r}")
check(f"rosidl interfaces structurally valid "
      f"({len(IFACE_FILES['msg'])} msg / {len(IFACE_FILES['srv'])} srv / "
      f"{len(IFACE_FILES['action'])} action)", not bad, "; ".join(bad))

# --------------------------------------------------------------------------
# 5) Joint name consistency
# --------------------------------------------------------------------------
urdf_joints = re.findall(r'<joint name="([^"]+)" type="(revolute|prismatic|continuous)"', urdf)
urdf_limits = {}
for m in re.finditer(
        r'<joint name="([^"]+)" type="(revolute|prismatic|continuous)".*?'
        r'<limit[^>]*lower="([^"]+)"[^>]*upper="([^"]+)"', urdf, re.S):
    name = m.group(1)
    lower = float(m.group(3).replace("${pi}", str(3.141592653589793)))
    upper = float(m.group(4).replace("${pi}", str(3.141592653589793)))
    urdf_limits[name] = (lower, upper)

ros2_control_joints = set(
    re.findall(r'<joint name="([^"]+)">\s*<command_interface', urdf))

controllers = yaml.safe_load(open(
    os.path.join(SRC, "drinkbot_bringup", "config", "controllers.yaml")))
cm_joints = set()
for cname in ("arm_controller", "gripper_controller"):
    cm_joints |= set(controllers[cname]["ros__parameters"]["joints"])

mv_controllers = yaml.safe_load(open(
    os.path.join(SRC, "drinkbot_moveit_config", "config", "moveit_controllers.yaml")))
mv_joints = set()
for cname in mv_controllers["moveit_simple_controller_manager"]["controller_names"]:
    mv_joints |= set(mv_controllers["moveit_simple_controller_manager"][cname]["joints"])

srdf = ET.parse(os.path.join(SRC, "drinkbot_moveit_config", "config", "drinkbot.srdf")).getroot()

# link graph from the URDF to expand <chain> groups
joint_graph = re.findall(
    r'<joint name="([^"]+)" type="(\w+)">\s*'
    r'<parent link="([^"]+)"/>\s*<child link="([^"]+)"/>', urdf)
parent_of = {child: parent for _n, _t, parent, child in joint_graph}
joint_of_link = {child: (name, jtype) for name, jtype, _p, child in joint_graph}


def chain_joints(base_link, tip_link):
    joints, cur = [], tip_link
    while cur != base_link:
        if cur not in parent_of:
            return None
        jname, jtype = joint_of_link[cur]
        if jtype in ("revolute", "prismatic", "continuous"):
            joints.append(jname)
        cur = parent_of[cur]
    return joints


srdf_group_joints = set()
bad = []
for group in srdf.findall("group"):
    for j in group.findall("joint"):
        srdf_group_joints.add(j.get("name"))
    for chain in group.findall("chain"):
        chain_set = chain_joints(chain.get("base_link"), chain.get("tip_link"))
        if chain_set is None:
            bad.append(f"group {group.get('name')}: chain {chain.get('base_link')}->"
                       f"{chain.get('tip_link')} not resolvable in URDF")
        else:
            srdf_group_joints |= set(chain_set)
check("SRDF chains resolve in URDF", not bad, "; ".join(bad))

actuated = {name for name, jtype in urdf_joints}
check("URDF actuated joints == ros2_control joints", actuated == ros2_control_joints,
      f"urdf={sorted(actuated)} ros2_control={sorted(ros2_control_joints)}")
check("ros2_control joints == controllers.yaml joints",
      ros2_control_joints == cm_joints, f"{sorted(ros2_control_joints)} vs {sorted(cm_joints)}")
check("controllers.yaml joints == moveit_controllers.yaml joints",
      cm_joints == mv_joints, f"{sorted(cm_joints)} vs {sorted(mv_joints)}")
check("SRDF group joints == actuated joints", srdf_group_joints == actuated,
      f"{sorted(srdf_group_joints)} vs {sorted(actuated)}")

# --------------------------------------------------------------------------
# 6) SRDF named states inside URDF limits
# --------------------------------------------------------------------------
bad = []
for state in srdf.findall("group_state"):
    for j in state.findall("joint"):
        name = j.get("name")
        value = float(j.get("value"))
        lo, hi = urdf_limits.get(name, (0.0, 0.0))
        if not (lo <= value <= hi):
            bad.append(f"{state.get('name')}/{name}={value} outside [{lo}, {hi}]")
check("SRDF named states inside URDF limits", not bad, "; ".join(bad))

# --------------------------------------------------------------------------
# 7) station.yaml collision arrays + pose params
# --------------------------------------------------------------------------
station = yaml.safe_load(open(
    os.path.join(SRC, "drinkbot_bringup", "config", "station.yaml")))["/**"]["ros__parameters"]
names = station["collision_object_names"]
types = station["collision_object_types"]
xyz = station["collision_object_xyz"]
radius = station["collision_object_radius"]
height = station["collision_object_height"]
size = station["collision_object_size"]
check("station.yaml: names/types aligned", len(names) == len(types))
check("station.yaml: xyz flat 3N", len(xyz) == 3 * len(names), f"{len(xyz)} vs {3*len(names)}")
check("station.yaml: radius/height N", len(radius) == len(names) == len(height))
check("station.yaml: size flat 3N", len(size) == 3 * len(names), f"{len(size)} vs {3*len(names)}")

for key in ("cup_pick", "dispense_bay", "serving_tray"):
    p = station["poses"][key]
    check(f"station.yaml: pose {key} has x/y/z_grasp/z_hover",
          set(p) == {"x", "y", "z_grasp", "z_hover"})
    check(f"station.yaml: {key} z_grasp above counter (0.72)",
          p["z_grasp"] > 0.72, str(p["z_grasp"]))

# grasp geometry (v8 gripper): tool0 sits cup_top + 0.025 (grasp_offset
# 0.075 above the cup centre) so the link6 flange clears the rim by 5 mm;
# bay and tray add a 3 mm float so the attached cup bottom does not
# exactly touch the rest surface inside the placement goal state.
go = station["grasp_offset_m"]
cup_h = station["cup_height_m"]
check("station.yaml: grasp_offset > link6 flange + clearance (0.070)",
      go > 0.070, str(go))
for key, surface, extra in (("cup_pick", 0.72, 0.0),
                            ("dispense_bay", 0.75, 0.003),
                            ("serving_tray", 0.74, 0.003)):
    p = station["poses"][key]
    expect = surface + cup_h / 2.0 + go + extra
    check(f"station.yaml: {key} z_grasp matches grasp stack-up ({expect:.3f})",
          abs(p["z_grasp"] - expect) < 1e-6, f"{p['z_grasp']} vs {expect:.3f}")

# 7b) Gripper stack-up: tool0 must sit flush with the gripper body's
#     bottom face and the fingers must hang BELOW that plane, so a
#     tool-down grasp never pushes the body box or wrist links into the
#     cup (the v7 geometry caused OMPL 'Unable to sample any valid
#     states for goal tree' on every descend-to-grasp).
bad = []
m = re.search(r'<joint name="tool0_joint" type="fixed">\s*'
              r'<parent link="gripper_base_link"/>\s*'
              r'<child link="tool0"/>\s*'
              r'<origin xyz="0 0 (-?[0-9.]+)"', urdf)
tool0_z = float(m.group(1)) if m else None
if tool0_z is None:
    bad.append("tool0_joint origin not found")
m = re.search(r'<joint name="left_finger_joint" type="prismatic">.*?'
              r'<origin xyz="0\.026 0 (-?[0-9.]+)"', urdf, re.S)
finger_pivot_z = float(m.group(1)) if m else None
if finger_pivot_z is None:
    bad.append("left_finger_joint origin not found")
m = re.search(r'<link name="left_finger_link">.*?<collision>\s*'
              r'<origin xyz="0 0 (-?[0-9.]+)".*?'
              r'<geometry><box size="0\.016 0\.014 ([0-9.]+)"/>', urdf, re.S)
if m:
    finger_box_z, finger_len = float(m.group(1)), float(m.group(2))
else:
    bad.append("left_finger_link collision not found")
    finger_box_z = finger_len = None
if tool0_z is not None and finger_pivot_z is not None and finger_box_z is not None:
    if abs(finger_pivot_z - tool0_z) > 1e-9:
        bad.append(f"finger pivot z {finger_pivot_z} != tool0 z {tool0_z}")
    finger_tip_z = finger_pivot_z + finger_box_z + finger_len / 2.0
    if finger_tip_z <= tool0_z:
        bad.append(f"finger tips (z {finger_tip_z}) do not hang below "
                   f"tool0 (z {tool0_z})")
check("URDF gripper stack-up (tool0 flush with body, fingers below)",
      not bad, "; ".join(bad))

# 7c) arm_system.py constants agree with the URDF and station.yaml.
arm_src = open(os.path.join(SRC, "drinkbot_arm", "drinkbot_arm", "arm_system.py")).read()
bad = []
m = re.search(r'^TOOL0_LOCAL_Z = ([0-9.]+)', arm_src, re.M)
if m:
    if tool0_z is not None and abs(float(m.group(1)) - tool0_z) > 1e-9:
        bad.append(f"TOOL0_LOCAL_Z {m.group(1)} != URDF tool0 z {tool0_z}")
else:
    bad.append("TOOL0_LOCAL_Z constant missing")
m = re.search(r'^GRASP_OFFSET_DEFAULT = ([0-9.]+)', arm_src, re.M)
if m:
    if abs(float(m.group(1)) - go) > 1e-9:
        bad.append(f"GRASP_OFFSET_DEFAULT {m.group(1)} != station.yaml "
                   f"grasp_offset_m {go}")
else:
    bad.append("GRASP_OFFSET_DEFAULT constant missing")
if "ATTACH_Z_REL_GRIPPER" in arm_src:
    bad.append("stale ATTACH_Z_REL_GRIPPER constant (attach offset is now "
               "computed from TOOL0_LOCAL_Z + grasp_offset)")
check("arm_system.py gripper constants match URDF/station.yaml",
      not bad, "; ".join(bad))

# --------------------------------------------------------------------------
# 8) Gazebo world mirrors station.yaml
# --------------------------------------------------------------------------
world = open(os.path.join(SRC, "drinkbot_bringup", "worlds", "drinkstation.world")).read()
world_models = set(re.findall(r'<model name="([^"]+)"', world))
expected_models = {"ground_plane", "counter", "splashback", "jar_rack_rail",
                   "cup_dispenser", "dispensing_bay", "ds_gantry", "serving_tray"}
jar_names = [n for n in names if n.startswith("jar_") and n != "jar_rack_rail"]
expected_models |= set(jar_names)
check("world has a model per station object", expected_models <= world_models,
      f"missing: {sorted(expected_models - world_models)}")

# jar positions agree
bad = []
for i, jar in enumerate(jar_names):
    wx, wy, _ = xyz[names.index(jar) * 3: names.index(jar) * 3 + 3]
    m = re.search(rf'<model name="{jar}">\s*<static>true</static>\s*<pose>([^<]+)</pose>', world)
    if not m:
        bad.append(f"{jar} pose not found")
        continue
    px, py, _ = (float(v) for v in m.group(1).split()[:3])
    if abs(px - wx) > 1e-6 or abs(py - wy) > 1e-6:
        bad.append(f"{jar}: world ({px},{py}) vs station ({wx},{wy})")
check("world jar positions == station.yaml", not bad, "; ".join(bad))

# --------------------------------------------------------------------------
# 9) DS jar arrays + recipe ingredients
# --------------------------------------------------------------------------
ds = yaml.safe_load(open(
    os.path.join(SRC, "drinkbot_bringup", "config", "ds_params.yaml")))["/**"]["ros__parameters"]
jar_ids = ds["jar_ids"]
ings = ds["jar_ingredient_ids"]
caps = ds["jar_capacities_g"]
lvls = ds["jar_levels_g"]
flows = ds["jar_flow_gps"]
check("ds_params: jar arrays aligned",
      len(jar_ids) == len(ings) == len(caps) == len(lvls) == len(flows))
check("ds_params: unique ingredient ids", len(set(ings)) == len(ings))
check("ds_params: levels <= capacities",
      all(l <= c for l, c in zip(lvls, caps)))
check("ds_params: unique jar ids", len(set(jar_ids)) == len(jar_ids))

recipes = yaml.safe_load(open(
    os.path.join(SRC, "drinkbot_bringup", "config", "recipes.yaml")))["/**"]["ros__parameters"]["recipes"]
bad = []
for rid, recipe in recipes.items():
    if "display_name" not in recipe or "steps" not in recipe:
        bad.append(f"{rid}: missing display_name/steps")
        continue
    for raw in recipe["steps"]:
        ing, sep, grams = raw.partition(":")
        if not sep or not ing or float(grams) <= 0:
            bad.append(f"{rid}: bad step {raw!r}")
        elif ing.strip() not in ings:
            bad.append(f"{rid}: ingredient {ing!r} has no DS jar")
        elif float(grams) > lvls[ings.index(ing.strip())]:
            bad.append(f"{rid}: {ing} needs {grams} g > jar level {lvls[ings.index(ing.strip())]} g")
check("recipes reference configured DS jars", not bad, "; ".join(bad))

# --------------------------------------------------------------------------
# 10) CMakeLists interface list vs files, setup.py entry points
# --------------------------------------------------------------------------
cm = open(os.path.join(SRC, "drinkbot_msgs", "CMakeLists.txt")).read()
refs = re.findall(r'"((?:msg|srv|action)/[^"]+)"', cm)
missing = [r for r in refs if not os.path.exists(os.path.join(SRC, "drinkbot_msgs", r))]
check("msgs CMakeLists references existing files", not missing, str(missing))

for pkg in ("drinkbot_arm", "drinkbot_ds", "drinkbot_menuos"):
    setup_txt = open(os.path.join(SRC, pkg, "setup.py")).read()
    eps = re.findall(r'"([\w.]+) = ([\w.]+):(\w+)"', setup_txt)
    bad = []
    for script, module, func in eps:
        py = os.path.join(SRC, pkg, module.replace(".", "/") + ".py")
        if not os.path.exists(py):
            bad.append(f"{script}: {py} missing")
        elif f"def {func}(" not in open(py).read():
            bad.append(f"{script}: def {func}() not found in {module}")
    check(f"{pkg}: setup.py entry points resolve", not bad, "; ".join(bad))

# launch files reference real files in the tree
bringup_share = os.path.join(SRC, "drinkbot_bringup")
launch_refs = {
    "worlds/drinkstation.world": os.path.join(bringup_share, "worlds", "drinkstation.world"),
    "config/ds_params.yaml": os.path.join(bringup_share, "config", "ds_params.yaml"),
    "config/station.yaml": os.path.join(bringup_share, "config", "station.yaml"),
    "config/recipes.yaml": os.path.join(bringup_share, "config", "recipes.yaml"),
    "urdf/drinkbot.urdf.xacro": urdf_path,
    "config/drinkbot.rviz": os.path.join(SRC, "drinkbot_moveit_config", "config", "drinkbot.rviz"),
    "launch/move_group.launch.py": os.path.join(SRC, "drinkbot_moveit_config", "launch", "move_group.launch.py"),
    "launch/moveit_rviz.launch.py": os.path.join(SRC, "drinkbot_moveit_config", "launch", "moveit_rviz.launch.py"),
}
missing = [k for k, v in launch_refs.items() if not os.path.exists(v)]
check("launch-referenced files exist", not missing, str(missing))

# --------------------------------------------------------------------------
# 11) OMPL planning request adapters must exist in ROS 2 Humble.
#     Iron/Jazzy names (ValidateWorkspaceBounds, CheckStartStateBounds,
#     CheckStartStateCollision) do not exist on Humble and move_group logs
#     "Exception while loading planning adapter plugin" for each of them.
# --------------------------------------------------------------------------
HUMBLE_ADAPTERS = {
    "default_planner_request_adapters/AddTimeOptimalParameterization",
    "default_planner_request_adapters/ResolveConstraintFrames",
    "default_planner_request_adapters/FixWorkspaceBounds",
    "default_planner_request_adapters/FixStartStateBounds",
    "default_planner_request_adapters/FixStartStateCollision",
    "default_planner_request_adapters/FixStartStatePathConstraints",
    "default_planner_request_adapters/AddRuckigTrajectorySmoothing",
    "default_planner_request_adapters/Empty",
}
ompl_cfg = yaml.safe_load(open(
    os.path.join(SRC, "drinkbot_moveit_config", "config", "ompl_planning.yaml")))
adapters = [a.strip() for a in str(ompl_cfg.get("request_adapters", "")).split() if a.strip()]
unknown = [a for a in adapters if a not in HUMBLE_ADAPTERS]
check(f"ompl request adapters valid on Humble ({len(adapters)} adapters)",
      not unknown, str(unknown))

# --------------------------------------------------------------------------
# 12) RViz config must use ROS 2 class names. `rviz/Grid`, `rviz/RobotModel`
#     etc. only exist in ROS 1 rviz; ROS 2 loads rviz_default_plugins/* for
#     displays/tools/views and rviz_common/* for panels. Unknown classes are
#     skipped at startup, leaving missing displays and an empty toolbar.
# --------------------------------------------------------------------------
rviz_cfg = yaml.safe_load(open(
    os.path.join(SRC, "drinkbot_moveit_config", "config", "drinkbot.rviz")))

def _collect_classes(node, out):
    if isinstance(node, dict):
        for k, v in node.items():
            if k == "Class" and isinstance(v, str):
                out.add(v)
            _collect_classes(v, out)
    elif isinstance(node, list):
        for v in node:
            _collect_classes(v, out)

rviz_classes = set()
_collect_classes(rviz_cfg, rviz_classes)
ros1_named = [c for c in rviz_classes if c.startswith("rviz/")]
check(f"rviz config uses ROS 2 class names ({len(rviz_classes)} classes)",
      not ros1_named, str(ros1_named))

# --------------------------------------------------------------------------
# 13) controllers.yaml must define '<name>.type' UNDER the controller_manager
#     node for every controller that a spawner loads. The controller_manager
#     reads '<name>.type' from its OWN parameters; a 'type' line placed under
#     the controller's own node key is invisible to it and every spawner
#     dies with "The 'type' param was not defined for '<name>'".
# --------------------------------------------------------------------------
launch_src = open(os.path.join(
    SRC, "drinkbot_bringup", "launch", "sim.launch.py")).read()
spawner_targets = re.findall(
    r'"--controller-manager-timeout",\s*"60",\s*"([^"]+)"', launch_src)

cm_params = controllers["controller_manager"]["ros__parameters"]
cm_types = {k: v["type"] for k, v in cm_params.items()
            if isinstance(v, dict) and "type" in v}
controller_sections = [k for k in controllers if k != "controller_manager"]
bad = []
for n in controller_sections:
    if n not in cm_types:
        bad.append(f"controller '{n}' has a params section but no "
                   f"'<name>.type' entry under controller_manager")
for n in spawner_targets:
    if n not in cm_types:
        bad.append(f"sim.launch.py spawner loads '{n}' but controllers.yaml "
                   f"has no '<n>.type' entry under controller_manager")
for n, t in cm_types.items():
    if not isinstance(t, str) or "/" not in t:
        bad.append(f"controller_manager.{n}.type = {t!r} is not a plugin name")
check(f"controller types defined for controller_manager "
      f"({len(cm_types)} controllers, {len(spawner_targets)} spawners)",
      not bad, "; ".join(bad))

# --------------------------------------------------------------------------
# summary
# --------------------------------------------------------------------------
print()
print(f"{len(PASS)} passed, {len(FAIL)} failed")
if FAIL:
    print("\nFailures:")
    for name, detail in FAIL:
        print(f"  - {name}" + (f": {detail}" if detail else ""))
sys.exit(1 if FAIL else 0)
