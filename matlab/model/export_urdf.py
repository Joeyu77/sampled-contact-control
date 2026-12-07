"""Generate the dynamics-only URDF from a checkout of the pinned UR description."""
import argparse
from pathlib import Path
import shutil
import subprocess
import tempfile
from xml.etree import ElementTree as ET

import xacro

REVISION = "024dc7653059ccc73c6bccab82c0890270040ac0"


def export(checkout, output, model):
    revision = subprocess.check_output(
        ["git", "-C", checkout, "rev-parse", "HEAD"], text=True
    ).strip()
    if revision != REVISION:
        raise ValueError(f"Expected upstream commit {REVISION}")
    with tempfile.TemporaryDirectory() as tmp:
        root = Path(tmp)
        shutil.copytree(checkout / "urdf", root / "urdf")
        shutil.copytree(checkout / "config", root / "config")
        for path in (root / "urdf").rglob("*.xacro"):
            xml = path.read_text(encoding="utf-8").replace("$(find ur_description)", root.as_posix())
            if path.name == "ur.urdf.xacro":
                xml = xml.replace("<xacro:ur_robot\n", '<xacro:ur_robot generate_ros2_control_tag="false"\n')
            path.write_text(xml, encoding="utf-8")
        expanded = xacro.process_file(str(root / "urdf/ur.urdf.xacro"),
                                      mappings={"ur_type": model, "name": model})
        robot = ET.fromstring(expanded.toxml())
    for child in list(robot):
        if child.tag not in {"link", "joint"}:
            robot.remove(child)
        elif child.tag == "link":
            for element in list(child):
                if element.tag in {"visual", "collision"}:
                    child.remove(element)
    ET.indent(robot)
    ET.ElementTree(robot).write(output / f"{model}.urdf", encoding="utf-8", xml_declaration=True)
    shutil.copyfile(checkout / "LICENSE", output / "LICENSE.upstream")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("checkout", type=Path)
    parser.add_argument("--models", nargs="+", choices=["ur5e", "ur10e", "ur16e"], default=["ur16e"])
    args = parser.parse_args()
    for model in args.models:
        export(args.checkout, Path(__file__).resolve().parent, model)
