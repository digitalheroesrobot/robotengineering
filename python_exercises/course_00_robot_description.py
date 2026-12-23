"""Course 0: first-pass URDF/SRDF XML validator using Python stdlib."""
from dataclasses import dataclass, field
import xml.etree.ElementTree as ET


@dataclass
class ValidationReport:
    errors: list = field(default_factory=list)
    warnings: list = field(default_factory=list)

    @property
    def valid(self):
        return not self.errors


def _vector(text, size, context, report):
    if text is None:
        report.errors.append(f"{context}: missing vector")
        return None
    try:
        values = [float(v) for v in text.split()]
    except ValueError:
        report.errors.append(f"{context}: non-numeric vector")
        return None
    if len(values) != size or not all(v == v and abs(v) != float("inf") for v in values):
        report.errors.append(f"{context}: expected {size} finite values")
        return None
    return values


def _number(element, key, context, report):
    if element is None or element.get(key) is None:
        report.errors.append(f"{context}: missing {key}")
        return None
    try:
        value = float(element.get(key))
    except ValueError:
        report.errors.append(f"{context}: invalid {key}")
        return None
    if value != value or abs(value) == float("inf"):
        report.errors.append(f"{context}: {key} must be finite")
        return None
    return value


def _inertia_pd(v):
    a, b, c = v["ixx"], v["ixy"], v["ixz"]
    d, e, f = v["iyy"], v["iyz"], v["izz"]
    return a > 0 and a*d-b*b > 0 and a*(d*f-e*e)-b*(b*f-c*e)+c*(b*e-c*d) > 0


def validate_urdf_text(xml_text):
    report = ValidationReport()
    try:
        root = ET.fromstring(xml_text)
    except ET.ParseError as exc:
        report.errors.append(f"Invalid XML: {exc}")
        return report
    if root.tag != "robot":
        report.errors.append("Root element must be robot")
        return report

    links = {}
    for link in root.findall("link"):
        name = link.get("name")
        if not name:
            report.errors.append("Link without name")
        elif name in links:
            report.errors.append(f"Duplicate link: {name}")
        else:
            links[name] = link

    child_parent, graph = {}, {name: [] for name in links}
    joints = set()
    for joint in root.findall("joint"):
        name, kind = joint.get("name"), joint.get("type")
        if not name:
            report.errors.append("Joint without name")
            continue
        if name in joints:
            report.errors.append(f"Duplicate joint: {name}")
        joints.add(name)
        if kind not in {"fixed", "revolute", "continuous", "prismatic", "planar", "floating"}:
            report.errors.append(f"Joint {name}: invalid type {kind}")
        parent, child = joint.find("parent"), joint.find("child")
        pn = parent.get("link") if parent is not None else None
        cn = child.get("link") if child is not None else None
        if pn not in links:
            report.errors.append(f"Joint {name}: unknown parent link {pn}")
        if cn not in links:
            report.errors.append(f"Joint {name}: unknown child link {cn}")
        if cn:
            if cn in child_parent:
                report.errors.append(f"Link {cn} has multiple parent joints")
            child_parent[cn] = pn
        if pn in graph and cn in links:
            graph[pn].append(cn)
        origin = joint.find("origin")
        if origin is not None:
            for attr in ("xyz", "rpy"):
                if origin.get(attr) is not None:
                    _vector(origin.get(attr), 3, f"Joint {name} {attr}", report)
        if kind in {"revolute", "continuous", "prismatic"}:
            axis = joint.find("axis")
            vec = _vector(axis.get("xyz") if axis is not None else None, 3,
                          f"Joint {name} axis", report)
            if vec is not None and sum(x*x for x in vec) < 1e-16:
                report.errors.append(f"Joint {name}: zero axis")
            limit = joint.find("limit")
            if kind in {"revolute", "prismatic"} and limit is None:
                report.errors.append(f"Joint {name}: bounded joint missing limit")
            if limit is not None:
                effort = _number(limit, "effort", f"Joint {name} limit", report)
                velocity = _number(limit, "velocity", f"Joint {name} limit", report)
                if effort is not None and effort <= 0:
                    report.errors.append(f"Joint {name}: effort must be positive")
                if velocity is not None and velocity <= 0:
                    report.errors.append(f"Joint {name}: velocity must be positive")
                if kind in {"revolute", "prismatic"}:
                    lo = _number(limit, "lower", f"Joint {name} limit", report)
                    hi = _number(limit, "upper", f"Joint {name} limit", report)
                    if lo is not None and hi is not None and lo >= hi:
                        report.errors.append(f"Joint {name}: lower must be below upper")

    roots = set(links)-set(child_parent)
    if links and len(roots) != 1:
        report.errors.append(f"Expected one root link, found {len(roots)}")
    visited, active = set(), set()

    def visit(node):
        if node in active:
            report.errors.append(f"Kinematic cycle at {node}")
            return
        if node in visited:
            return
        active.add(node)
        for child in graph.get(node, []):
            visit(child)
        active.remove(node)
        visited.add(node)

    if len(roots) == 1:
        visit(next(iter(roots)))
        if visited != set(links):
            report.errors.append("Tree contains unreachable links or a cycle")

    for name, link in links.items():
        inertial = link.find("inertial")
        if inertial is None:
            report.warnings.append(f"Link {name}: no inertial element")
            continue
        mass = _number(inertial.find("mass"), "value", f"Link {name} mass", report)
        if mass is not None and mass <= 0:
            report.errors.append(f"Link {name}: mass must be positive")
        tensor = inertial.find("inertia")
        keys = ("ixx", "ixy", "ixz", "iyy", "iyz", "izz")
        values = {k: _number(tensor, k, f"Link {name} inertia", report) for k in keys}
        if all(v is not None for v in values.values()) and not _inertia_pd(values):
            report.errors.append(f"Link {name}: inertia tensor is not positive definite")
    if not links:
        report.errors.append("Robot contains no links")
    return report


def validate_robot_description(urdf_text, srdf_text=None):
    urdf_report = validate_urdf_text(urdf_text)
    if srdf_text is None:
        return {"urdf": urdf_report, "srdf": None}
    srdf_report = ValidationReport()
    try:
        srdf, urdf = ET.fromstring(srdf_text), ET.fromstring(urdf_text)
    except ET.ParseError as exc:
        srdf_report.errors.append(f"Could not parse description XML: {exc}")
        return {"urdf": urdf_report, "srdf": srdf_report}
    if srdf.tag != "robot":
        srdf_report.errors.append("SRDF root element must be robot")
        return {"urdf": urdf_report, "srdf": srdf_report}
    if not urdf_report.valid:
        srdf_report.errors.append("Fix URDF errors before validating SRDF")
        return {"urdf": urdf_report, "srdf": srdf_report}
    links = {x.get("name") for x in urdf.findall("link")}
    joints = {x.get("name") for x in urdf.findall("joint")}
    groups = {x.get("name") for x in srdf.findall("group")}
    for group in srdf.findall("group"):
        name = group.get("name")
        for item in group.findall("joint"):
            if item.get("name") not in joints:
                srdf_report.errors.append(f"Group {name}: unknown joint {item.get('name')}")
        for item in group.findall("link"):
            if item.get("name") not in links:
                srdf_report.errors.append(f"Group {name}: unknown link {item.get('name')}")
        for chain in group.findall("chain"):
            if chain.get("base_link") not in links or chain.get("tip_link") not in links:
                srdf_report.errors.append(f"Group {name}: chain references unknown link")
    for item in srdf.findall("end_effector"):
        if item.get("parent_link") not in links:
            srdf_report.errors.append("End effector references unknown parent link")
        if item.get("group") not in groups:
            srdf_report.errors.append("End effector references unknown group")
    for item in srdf.findall("virtual_joint"):
        if item.get("child_link") not in links:
            srdf_report.errors.append("Virtual joint references unknown child link")
    for item in srdf.findall("disable_collisions"):
        if item.get("link1") not in links or item.get("link2") not in links:
            srdf_report.errors.append("Disabled collision references unknown link")
    return {"urdf": urdf_report, "srdf": srdf_report}


SAMPLE_URDF = """<robot name="two_link">
<link name="base_link"/>
<link name="arm_link">
  <inertial><mass value="2.0"/>
    <inertia ixx="0.02" ixy="0" ixz="0" iyy="0.02" iyz="0" izz="0.01"/>
  </inertial>
</link>
<joint name="shoulder_joint" type="revolute">
  <parent link="base_link"/><child link="arm_link"/>
  <origin xyz="0 0 0.1" rpy="0 0 0"/><axis xyz="0 1 0"/>
  <limit lower="-2.5" upper="2.5" effort="50" velocity="1.0"/>
</joint>
</robot>"""
SAMPLE_SRDF = """<robot name="two_link">
<group name="arm"><chain base_link="base_link" tip_link="arm_link"/></group>
<end_effector name="tool" parent_link="arm_link" group="arm"/>
<virtual_joint name="world_joint" type="fixed" parent_frame="world" child_link="base_link"/>
</robot>"""


def demo():
    result = validate_robot_description(SAMPLE_URDF, SAMPLE_SRDF)
    print("URDF valid:", result["urdf"].valid)
    print("URDF errors:", result["urdf"].errors)
    print("URDF warnings:", result["urdf"].warnings)
    print("SRDF errors:", result["srdf"].errors)


if __name__ == "__main__":
    demo()
