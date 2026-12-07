"""sim_vehicle_interfaces: the vehicle side's ROS interfaces for simulation (scensim #198,
docs/design/sensor-faults-plan.md task S1). Fault.srv is the contract acb, aib and scensim's
vehicle agent share, so its fields are pinned here: a rename on one side must fail here first."""

import re
from pathlib import Path
from xml.etree import ElementTree

ROOT = Path(__file__).resolve().parent.parent
PKG = ROOT / "sim_vehicle_interfaces"

# scensim #196 (docs/design/actuator-faults.md): an actuator fault's parameter (remaining,
# rate) rides in `value`, NaN when a kind takes none; `sensor` names the target for actuator kinds
REQUEST = [("string", "id"), ("string", "kind"), ("string", "sensor"), ("float64", "duration_s"),
           ("float64", "value")]
RESPONSE = [("bool", "applied"), ("string", "reason"), ("int64", "onset_sim_ns"),
            ("int64", "end_sim_ns")]


def _fields(text):
    out = []
    for line in text.splitlines():
        line = line.split("#", 1)[0].strip()
        if line:
            out.append(tuple(line.split()[:2]))
    return out


def test_fault_srv_has_the_contracts_fields():
    request, _, response = (PKG / "srv" / "Fault.srv").read_text().partition("\n---\n")
    assert _fields(request) == REQUEST
    assert _fields(response) == RESPONSE


def test_it_is_an_interface_package():
    xml = ElementTree.parse(PKG / "package.xml").getroot()
    assert xml.findtext("name") == "sim_vehicle_interfaces"
    assert xml.findtext("member_of_group") == "rosidl_interface_packages"
    assert "rosidl_default_generators" in [e.text for e in xml.findall("buildtool_depend")]
    assert re.search(r"rosidl_generate_interfaces\([^)]*srv/Fault\.srv",
                     (PKG / "CMakeLists.txt").read_text())


def test_just_build_builds_it():
    build = (ROOT / "justfile").read_text().split("\nbuild:", 1)[1].split("\n\n", 1)[0]
    assert "sim_vehicle_interfaces" in build
