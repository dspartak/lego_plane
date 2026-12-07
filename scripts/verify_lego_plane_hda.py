"""
Automated verification tests for Sop/lego_plane HDA.
Run using Houdini's Python interpreter (hython):
    & "C:\\Program Files\\Side Effects Software\\Houdini 20.5.584\\bin\\hython.exe" lego_plane/scripts/verify_lego_plane_hda.py
"""

import math
import os
import sys
import hou


def _approx(a, b, tol=1e-3):
    return abs(a - b) <= tol


def _assert(cond, msg):
    if not cond:
        raise AssertionError(msg)


def _check_no_errors(node, label):
    errs = node.errors()
    warns = node.warnings()
    _assert(not errs, f"[{label}] Node cook errors: {errs}")
    if warns:
        print(f"  [WARN] {label}: {warns}")


def _check_outward_normals(geo, label, expect_flat_base=False):
    """Verify stud top caps face +Y and base top faces +Y (and bottom faces -Y for 3D plate)."""
    stud_grp = geo.findPrimGroup("lego_studs")
    base_grp = geo.findPrimGroup("plane_base")
    _assert(stud_grp is not None and len(stud_grp.prims()) > 0, f"[{label}] Missing lego_studs prim group")
    _assert(base_grp is not None and len(base_grp.prims()) > 0, f"[{label}] Missing plane_base prim group")

    # Find highest prim in lego_studs -> must be top cap facing +Y
    top_stud_prim = max(stud_grp.prims(), key=lambda p: p.boundingBox().center()[1])
    top_n = top_stud_prim.normal()
    _assert(top_n[1] > 0.9, f"[{label}] Stud top cap normal should face +Y, got {top_n}")

    # Find lowest prim in lego_studs -> must be bottom cap facing -Y
    bot_stud_prim = min(stud_grp.prims(), key=lambda p: p.boundingBox().center()[1])
    bot_n = bot_stud_prim.normal()
    _assert(bot_n[1] < -0.9, f"[{label}] Stud bottom cap normal should face -Y, got {bot_n}")

    # Check base top face normal
    top_base_prim = max(base_grp.prims(), key=lambda p: p.boundingBox().center()[1])
    base_top_n = top_base_prim.normal()
    _assert(base_top_n[1] > 0.9, f"[{label}] Base top face normal should face +Y, got {base_top_n}")

    if not expect_flat_base:
        bot_base_prim = min(base_grp.prims(), key=lambda p: p.boundingBox().center()[1])
        base_bot_n = bot_base_prim.normal()
        _assert(base_bot_n[1] < -0.9, f"[{label}] 3D Base bottom face normal should face -Y, got {base_bot_n}")

        right_prim = max(base_grp.prims(), key=lambda p: p.boundingBox().center()[0])
        _assert(right_prim.normal()[0] > 0.9, f"[{label}] 3D Base +X face normal should face +X, got {right_prim.normal()}")

        left_prim = min(base_grp.prims(), key=lambda p: p.boundingBox().center()[0])
        _assert(left_prim.normal()[0] < -0.9, f"[{label}] 3D Base -X face normal should face -X, got {left_prim.normal()}")

        front_prim = max(base_grp.prims(), key=lambda p: p.boundingBox().center()[2])
        _assert(front_prim.normal()[2] > 0.9, f"[{label}] 3D Base +Z face normal should face +Z, got {front_prim.normal()}")

        back_prim = min(base_grp.prims(), key=lambda p: p.boundingBox().center()[2])
        _assert(back_prim.normal()[2] < -0.9, f"[{label}] 3D Base -Z face normal should face -Z, got {back_prim.normal()}")


def _check_uv_orientation(prim, label):
    """Verify right-handed non-mirrored UV orientation: dot(cross(dP/du, dP/dv), N) > 0."""
    verts = list(prim.vertices())
    _assert(len(verts) >= 3, f"[{label}] Prim has fewer than 3 vertices")
    p0 = verts[0].point().position()
    uv0 = verts[0].attribValue("uv")
    n = prim.normal()
    # Find a non-degenerate triangle in the polygon
    for k in range(1, len(verts) - 1):
        p1 = verts[k].point().position()
        p2 = verts[k + 1].point().position()
        uv1 = verts[k].attribValue("uv")
        uv2 = verts[k + 1].attribValue("uv")
        e1 = p1 - p0
        e2 = p2 - p0
        du1 = uv1[0] - uv0[0]
        dv1 = uv1[1] - uv0[1]
        du2 = uv2[0] - uv0[0]
        dv2 = uv2[1] - uv0[1]
        det = du1 * dv2 - du2 * dv1
        if abs(det) > 1e-9:
            dp_du = (e1 * dv2 - e2 * dv1) / det
            dp_dv = (e2 * du1 - e1 * du2) / det
            cross = dp_du.cross(dp_dv)
            handed = cross.dot(n)
            _assert(
                handed > 0.0,
                f"[{label}] Mirrored UVs detected! dot(dP/du x dP/dv, N) = {handed:.6f} (dP/du={dp_du}, dP/dv={dp_dv}, N={n})",
            )
            return
    raise AssertionError(f"[{label}] Degenerate UVs on prim {prim.number()}")


def run_tests():
    script_dir = os.path.dirname(os.path.abspath(__file__))
    project_root = os.path.dirname(script_dir)
    hda_path = os.path.join(project_root, "otls", "lego_plane.hda").replace("\\", "/")

    _assert(os.path.exists(hda_path), f"HDA file not found: {hda_path}")
    hou.hda.installFile(hda_path)

    obj = hou.node("/obj")
    geo_obj = obj.createNode("geo", "verify_lego_plane_geo")
    node = geo_obj.createNode("lego_plane", "lego_plane1")

    # ------------------------------------------------------------------
    # TEST 1: Default 3D Plate (Fixed Plane 2.0x2.0, stud_size=0.1 -> 20x20=400 studs)
    # ------------------------------------------------------------------
    print("[TEST 1] Default 3D LEGO Plate (2.0x2.0, stud_size=0.1)...")
    geo = node.geometry()
    _check_no_errors(node, "Test 1 Default")
    bb = geo.boundingBox()
    expected_thick = 0.32 * 0.1
    expected_stud_h = 0.225 * 0.1
    _assert(_approx(bb.sizevec()[0], 2.0, 1e-3), f"Expected X size 2.0, got {bb.sizevec()[0]}")
    _assert(_approx(bb.sizevec()[2], 2.0, 1e-3), f"Expected Z size 2.0, got {bb.sizevec()[2]}")
    _assert(_approx(bb.minvec()[1], 0.0, 1e-4), f"Expected Y min 0.0, got {bb.minvec()[1]}")
    _assert(
        _approx(bb.maxvec()[1], expected_thick + expected_stud_h, 1e-4),
        f"Expected Y max {expected_thick + expected_stud_h}, got {bb.maxvec()[1]}",
    )
    _assert(geo.findPointAttrib("Cd") is not None, "Missing Cd attribute")
    _assert(geo.findVertexAttrib("uv") is not None, "Missing uv vertex attribute")
    _check_outward_normals(geo, "Test 1 Default", expect_flat_base=False)
    prims_default = len(geo.prims())
    print(f"  PASS: size={tuple(round(v, 4) for v in bb.sizevec())}, prims={prims_default}")

    # ------------------------------------------------------------------
    # TEST 2: Changing Stud Size on Fixed Plane (stud_size 0.1 -> 0.25 -> 0.5)
    # ------------------------------------------------------------------
    print("[TEST 2] Changing stud_size on Fixed Plane (2.0x2.0)...")
    node.parm("stud_size").set(0.25)
    geo_med = node.geometry()
    _check_no_errors(node, "Test 2 stud_size=0.25")
    bb_med = geo_med.boundingBox()
    prims_med = len(geo_med.prims())
    nx_med = geo_med.intAttribValue("nx")
    nz_med = geo_med.intAttribValue("nz")
    _assert(nx_med == 8 and nz_med == 8, f"Expected 8x8 studs at stud_size=0.25, got {nx_med}x{nz_med}")
    _assert(_approx(bb_med.sizevec()[0], 2.0, 1e-3), f"Plane X should stay 2.0, got {bb_med.sizevec()[0]}")
    _assert(_approx(bb_med.maxvec()[1], (0.32 + 0.225) * 0.25, 1e-4), f"Height should scale with stud_size, got {bb_med.maxvec()[1]}")
    _assert(prims_med < prims_default, "Larger studs on fixed plane should produce fewer studs")

    node.parm("stud_size").set(0.5)
    geo_big = node.geometry()
    _check_no_errors(node, "Test 2 stud_size=0.5")
    bb_big = geo_big.boundingBox()
    prims_big = len(geo_big.prims())
    nx_big = geo_big.intAttribValue("nx")
    nz_big = geo_big.intAttribValue("nz")
    _assert(nx_big == 4 and nz_big == 4, f"Expected 4x4 studs at stud_size=0.5, got {nx_big}x{nz_big}")
    _assert(_approx(bb_big.maxvec()[1], (0.32 + 0.225) * 0.5, 1e-4), f"Height should double at stud_size=0.5, got {bb_big.maxvec()[1]}")
    _assert(prims_big < prims_med, f"Even larger studs should produce even fewer studs: {prims_big} vs {prims_med}")
    print(f"  PASS: prims(0.1/20x20)={prims_default} -> prims(0.25/8x8)={prims_med} -> prims(0.5/4x4)={prims_big}")

    # ------------------------------------------------------------------
    # TEST 3: Snap Plane to Studs (fit_mode = 1)
    # ------------------------------------------------------------------
    print("[TEST 3] Snap Plane to Studs (2.15 x 1.75, stud_size=0.2 -> snaps to 2.0 x 1.6)...")
    node.parm("stud_size").set(0.2)
    node.parm("plane_sizex").set(2.15)
    node.parm("plane_sizey").set(1.75)
    node.parm("fit_mode").set(1)
    geo_snap = node.geometry()
    _check_no_errors(node, "Test 3 Snap")
    bb_snap = geo_snap.boundingBox()
    _assert(_approx(bb_snap.sizevec()[0], 2.0, 1e-3), f"Expected snapped X=2.0, got {bb_snap.sizevec()[0]}")
    _assert(_approx(bb_snap.sizevec()[2], 1.6, 1e-3), f"Expected snapped Z=1.6, got {bb_snap.sizevec()[2]}")
    print(f"  PASS: snapped size=({bb_snap.sizevec()[0]:.3f}, {bb_snap.sizevec()[2]:.3f})")

    # ------------------------------------------------------------------
    # TEST 4: By Stud Count Mode (8x4 studs, scaling stud_size 0.2 -> 0.4)
    # ------------------------------------------------------------------
    print("[TEST 4] By Stud Count Mode (8x4 studs, stud_size=0.2 -> 0.4)...")
    node.parm("size_mode").set(1)
    node.parm("stud_countx").set(8)
    node.parm("stud_county").set(4)
    node.parm("stud_size").set(0.2)
    geo_c1 = node.geometry()
    _check_no_errors(node, "Test 4 Count 0.2")
    bb_c1 = geo_c1.boundingBox()
    prims_c1 = len(geo_c1.prims())
    _assert(_approx(bb_c1.sizevec()[0], 1.6, 1e-3), f"Expected X=1.6, got {bb_c1.sizevec()[0]}")
    _assert(_approx(bb_c1.sizevec()[2], 0.8, 1e-3), f"Expected Z=0.8, got {bb_c1.sizevec()[2]}")

    node.parm("stud_size").set(0.4)
    geo_c2 = node.geometry()
    _check_no_errors(node, "Test 4 Count 0.4")
    bb_c2 = geo_c2.boundingBox()
    prims_c2 = len(geo_c2.prims())
    _assert(_approx(bb_c2.sizevec()[0], 3.2, 1e-3), f"Expected X=3.2, got {bb_c2.sizevec()[0]}")
    _assert(_approx(bb_c2.sizevec()[2], 1.6, 1e-3), f"Expected Z=1.6, got {bb_c2.sizevec()[2]}")
    _assert(prims_c1 == prims_c2, f"By Stud Count should keep identical topology count when scaling stud_size: {prims_c1} vs {prims_c2}")
    print(f"  PASS: scaled plate 1.6x0.8 -> 3.2x1.6 with identical prim count ({prims_c2})")

    # ------------------------------------------------------------------
    # TEST 5: Independent Stud Diameter & Height Proportions
    # ------------------------------------------------------------------
    print("[TEST 5] Custom stud diameter & height proportions...")
    node.parm("stud_size").set(0.2)
    node.parm("stud_diameter").set(0.85)
    node.parm("stud_height").set(0.80)
    geo_prop = node.geometry()
    _check_no_errors(node, "Test 5 Proportions")
    bb_prop = geo_prop.boundingBox()
    exp_h = (0.32 + 0.80) * 0.2
    _assert(_approx(bb_prop.maxvec()[1], exp_h, 1e-4), f"Expected total height {exp_h}, got {bb_prop.maxvec()[1]}")
    print(f"  PASS: custom stud height verified (Y_max={bb_prop.maxvec()[1]:.4f})")

    # ------------------------------------------------------------------
    # TEST 6: Flat Plane Mode (plate_type = 1)
    # ------------------------------------------------------------------
    print("[TEST 6] Flat Plane Mode (single-sided plane + studs sitting flush at Y=0)...")
    node.parm("stud_diameter").set(0.60)
    node.parm("stud_height").set(0.225)
    node.parm("plate_type").set(1)
    geo_flat = node.geometry()
    _check_no_errors(node, "Test 6 Flat Plane")
    bb_flat = geo_flat.boundingBox()
    _assert(_approx(bb_flat.minvec()[1], 0.0, 1e-5), f"Flat plane must not poke below Y=0, got {bb_flat.minvec()[1]}")
    _assert(_approx(bb_flat.maxvec()[1], 0.225 * 0.2, 1e-4), f"Expected Y_max={0.225*0.2}, got {bb_flat.maxvec()[1]}")
    _check_outward_normals(geo_flat, "Test 6 Flat Plane", expect_flat_base=True)
    print(f"  PASS: flat plane Y=[{bb_flat.minvec()[1]:.4f}, {bb_flat.maxvec()[1]:.4f}], outward normals OK")

    # ------------------------------------------------------------------
    # TEST 7: Hollow Studs Mode
    # ------------------------------------------------------------------
    print("[TEST 7] Hollow Technic Studs Mode...")
    node.parm("plate_type").set(0)
    solid_prims = len(node.geometry().prims())
    node.parm("hollow_studs").set(1)
    geo_hollow = node.geometry()
    _check_no_errors(node, "Test 7 Hollow Studs")
    _assert(len(geo_hollow.prims()) > solid_prims, "Hollow studs should have more polygons than solid studs")
    _check_outward_normals(geo_hollow, "Test 7 Hollow Studs", expect_flat_base=False)
    print(f"  PASS: solid prims={solid_prims} -> hollow prims={len(geo_hollow.prims())}")

    # ------------------------------------------------------------------
    # TEST 8: Packed Primitives Mode (pack_studs = 1)
    # ------------------------------------------------------------------
    print("[TEST 8] Packed Primitives Mode (8x4 = 32 packed studs)...")
    node.parm("hollow_studs").set(0)
    node.parm("pack_studs").set(1)
    geo_packed = node.geometry()
    _check_no_errors(node, "Test 8 Packed")
    packed_count = sum(1 for p in geo_packed.prims() if p.type() == hou.primType.PackedGeometry)
    _assert(packed_count == 32, f"Expected 32 packed studs for 8x4 grid, got {packed_count}")
    print(f"  PASS: packed stud count = {packed_count}")

    # ------------------------------------------------------------------
    # TEST 9: Orientation (XY / YZ) + Pivot Modes + Scale Jitter
    # ------------------------------------------------------------------
    print("[TEST 9] Orientation (XY / YZ), Pivot Modes, and Scale Jitter...")
    node.parm("pack_studs").set(0)
    node.parm("stud_scale_jitter").set(0.25)
    node.parm("pivot_mode").set(1)  # Top Surface at Y=0
    geo_piv = node.geometry()
    _check_no_errors(node, "Test 9 Pivot Top")
    bb_piv = geo_piv.boundingBox()
    _assert(_approx(bb_piv.minvec()[1], -0.32 * 0.2, 1e-4), f"Expected bottom at -thick, got {bb_piv.minvec()[1]}")

    node.parm("pivot_mode").set(0)
    node.parm("orient_plane").set(1)  # XY plane, studs pointing +Z
    geo_xy = node.geometry()
    _check_no_errors(node, "Test 9 Orient XY")
    bb_xy = geo_xy.boundingBox()
    _assert(bb_xy.maxvec()[2] > 0.05 and _approx(bb_xy.minvec()[2], 0.0, 1e-4), f"XY plane should protrude +Z, got Z={bb_xy.minvec()[2]}..{bb_xy.maxvec()[2]}")

    node.parm("orient_plane").set(2)  # YZ plane, studs pointing +X
    geo_yz = node.geometry()
    _check_no_errors(node, "Test 9 Orient YZ")
    bb_yz = geo_yz.boundingBox()
    _assert(bb_yz.maxvec()[0] > 0.05 and _approx(bb_yz.minvec()[0], 0.0, 1e-4), f"YZ plane should protrude +X, got X={bb_yz.minvec()[0]}..{bb_yz.maxvec()[0]}")
    print("  PASS: pivot modes, XY/YZ orientation, and scale jitter all verified!")

    # ------------------------------------------------------------------
    # TEST 10: UV Orientation (Non-Mirrored From Above + All Faces + Stud Alignment)
    # ------------------------------------------------------------------
    print("[TEST 10] UV Orientation (non-mirrored top-down UVs on plate, flat plane, studs, and XY wall)...")
    node.parm("orient_plane").set(0)
    node.parm("pivot_mode").set(0)
    node.parm("plate_type").set(0)
    node.parm("plate_bevel").set(0)
    node.parm("stud_scale_jitter").set(0.0)
    node.parm("pack_studs").set(0)
    geo_uv = node.geometry()
    _check_no_errors(node, "Test 10 UV 3D Plate")
    base_grp = geo_uv.findPrimGroup("plane_base")
    stud_grp = geo_uv.findPrimGroup("lego_studs")
    _check_uv_orientation(max(base_grp.prims(), key=lambda p: p.boundingBox().center()[1]), "3D Plate Top (+Y)")
    _check_uv_orientation(min(base_grp.prims(), key=lambda p: p.boundingBox().center()[1]), "3D Plate Bottom (-Y)")
    _check_uv_orientation(max(base_grp.prims(), key=lambda p: p.boundingBox().center()[2]), "3D Plate Front (+Z)")
    _check_uv_orientation(min(base_grp.prims(), key=lambda p: p.boundingBox().center()[2]), "3D Plate Back (-Z)")
    _check_uv_orientation(max(base_grp.prims(), key=lambda p: p.boundingBox().center()[0]), "3D Plate Right (+X)")
    _check_uv_orientation(min(base_grp.prims(), key=lambda p: p.boundingBox().center()[0]), "3D Plate Left (-X)")
    _check_uv_orientation(max(stud_grp.prims(), key=lambda p: p.boundingBox().center()[1]), "Stud Top Cap (+Y)")

    # Verify stud UV aligns seamlessly with plate UV (u increases with +X, v increases with -Z)
    plate_x = geo_uv.floatAttribValue("plate_x")
    plate_z = geo_uv.floatAttribValue("plate_z")
    top_stud = max(stud_grp.prims(), key=lambda p: p.boundingBox().center()[1])
    for vtx in top_stud.vertices():
        pos = vtx.point().position()
        uv = vtx.attribValue("uv")
        exp_u = (pos[0] + 0.5 * plate_x) / plate_x
        exp_v = (0.5 * plate_z - pos[2]) / plate_z
        _assert(_approx(uv[0], exp_u, 1e-4) and _approx(uv[1], exp_v, 1e-4), f"Stud UV mismatch: got {uv[:2]}, expected ({exp_u}, {exp_v})")

    # Flat Plane UV check
    node.parm("plate_type").set(1)
    geo_flat_uv = node.geometry()
    _check_uv_orientation(geo_flat_uv.findPrimGroup("plane_base").prims()[0], "Flat Plane (+Y)")

    # Vertical XY Plane (+Z normal) UV check
    node.parm("plate_type").set(0)
    node.parm("orient_plane").set(1)
    geo_xy_uv = node.geometry()
    xy_base = geo_xy_uv.findPrimGroup("plane_base")
    _check_uv_orientation(max(xy_base.prims(), key=lambda p: p.boundingBox().center()[2]), "XY Plane Front (+Z)")
    print("  PASS: All UV orientations verified non-mirrored (top, bottom, 4 sides, studs, flat plane, XY plane)!")

    geo_obj.destroy()
    print("==================================================================")
    print("ALL 10 VERIFICATION TESTS PASSED FOR Sop/lego_plane!")
    print("==================================================================")


if __name__ == "__main__":
    run_tests()
