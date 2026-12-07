"""
Houdini Digital Asset (HDA) Compiler for LEGO Plane.
Run using Houdini's Python interpreter (hython):
    & "C:\\Program Files\\Side Effects Software\\Houdini 20.5.584\\bin\\hython.exe" lego_plane/scripts/build_lego_plane_hda.py
"""

import os
import sys

try:
    import hou
except ImportError:
    print("[ERROR] Houdini Python module ('hou') not found.")
    print("Run this script with hython.exe:")
    print('    & "C:\\Program Files\\Side Effects Software\\Houdini 20.5.584\\bin\\hython.exe" lego_plane/scripts/build_lego_plane_hda.py')
    sys.exit(1)

script_dir = os.path.dirname(os.path.abspath(__file__))
project_root = os.path.dirname(script_dir)
if script_dir not in sys.path:
    sys.path.insert(0, script_dir)

from lego_plane_network import build_lego_plane_subnet, build_parm_template_group


def build_hda():
    print("==================================================================")
    print("         BUILDING HOUDINI DIGITAL ASSET: lego_plane.hda           ")
    print("==================================================================")

    otls_dir = os.path.join(project_root, "otls")
    os.makedirs(otls_dir, exist_ok=True)
    hda_path = os.path.join(otls_dir, "lego_plane.hda").replace("\\", "/")

    obj = hou.node("/obj")
    temp_geo = obj.createNode("geo", "temp_lego_plane_builder")

    print("[1/4] Constructing LEGO Plane SOP network...")
    subnet = build_lego_plane_subnet(temp_geo, "lego_plane")

    print(f"[2/4] Compiling into HDA: {hda_path} ...")
    node_type_name = "lego_plane"
    node_label = "LEGO Plane"

    # Remove any previously installed definition from the same file before rebuilding
    if os.path.exists(hda_path):
        try:
            existing_defs = hou.hda.definitionsInFile(hda_path)
            for d in existing_defs:
                try:
                    d.destroy()
                except Exception:
                    pass
        except Exception:
            pass
        try:
            os.remove(hda_path)
        except OSError:
            pass

    hda_node = subnet.createDigitalAsset(
        name=node_type_name,
        hda_file_name=hda_path,
        description=node_label,
        min_num_inputs=0,
        max_num_inputs=0,
        version="1.0",
    )

    print("[3/4] Applying parameter interface, icon, and metadata...")
    hda_def = hda_node.type().definition()
    if hda_def:
        ptg = build_parm_template_group()
        hda_def.setParmTemplateGroup(ptg)
        hda_def.setIcon("lego_plane.svg")
        hda_def.setExtraInfo(
            "Procedural LEGO Plane & Baseplate generator for Houdini. "
            "Creates a flat plane or 3D beveled LEGO plate covered with customizable LEGO studs "
            "(adjustable stud size/pitch, diameter, height, bevel, solid/hollow studs, colors, and orientation)."
        )
        opt = hda_def.options()
        opt.setSaveInitialParmsAndContents(True)
        hda_def.setOptions(opt)
        hda_def.save(hda_path)

    print("[4/4] Cleaning temporary staging nodes...")
    temp_geo.destroy()

    print("------------------------------------------------------------------")
    print("SUCCESS: LEGO Plane HDA built!")
    print(f"HDA File:      {hda_path}")
    print("Operator Type: Sop/lego_plane")
    print("------------------------------------------------------------------")
    return hda_path


if __name__ == "__main__":
    build_hda()
