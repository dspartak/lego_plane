"""
Shelf tool launcher for LEGO Plane HDA.

Creates a `lego_plane` SOP node in the current SOP network, or creates a new
`/obj/lego_plane_geo` Geometry container if invoked from `/obj`.
"""

import os
import hou


def _ensure_hda_installed():
    if hou.sopNodeTypeCategory().nodeType("lego_plane") is not None:
        return
    script_dir = os.path.dirname(os.path.abspath(__file__))
    project_root = os.path.dirname(script_dir)
    hda_path = os.path.join(project_root, "otls", "lego_plane.hda").replace("\\", "/")
    if os.path.exists(hda_path):
        hou.hda.installFile(hda_path)


def run_shelf_tool():
    _ensure_hda_installed()

    pane = hou.ui.paneTabOfType(hou.paneTabType.NetworkEditor)
    pwd = pane.pwd() if pane else hou.node("/obj")

    if pwd.childTypeCategory() == hou.sopNodeTypeCategory():
        node = pwd.createNode("lego_plane", "lego_plane1")
        node.moveToGoodPosition()
    else:
        geo = pwd.createNode("geo", "lego_plane_geo")
        geo.moveToGoodPosition()
        node = geo.createNode("lego_plane", "lego_plane1")
        geo.layoutChildren()
        if pane:
            pane.setPwd(geo)

    node.setDisplayFlag(True)
    node.setRenderFlag(True)
    node.setCurrent(True, clear_all_selected=True)
    return node


if __name__ == "__main__":
    run_shelf_tool()
