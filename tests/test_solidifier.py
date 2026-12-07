"""Automated tests for 100% exterior-preserving exact B-Rep solidification."""

from __future__ import annotations

import math
import re
from pathlib import Path

from OCP.BRep import BRep_Builder
from OCP.BRepAlgoAPI import BRepAlgoAPI_Cut
from OCP.BRepBuilderAPI import BRepBuilderAPI_MakeSolid
from OCP.BRepClass3d import BRepClass3d_SolidClassifier
from OCP.BRepPrimAPI import BRepPrimAPI_MakeBox, BRepPrimAPI_MakeCylinder
from OCP.gp import gp_Ax2, gp_Dir, gp_Pnt
from OCP.TopAbs import TopAbs_FACE, TopAbs_IN, TopAbs_OUT
from OCP.TopExp import TopExp_Explorer
from OCP.TopoDS import TopoDS_Shell

from simple_3d_step.core.solidifier import (
    _audit_prs_closed_meshing,
    _batch_fuse_safe,
    _collapse_sub_precision_edges,
    _count_lacking_wires,
    _extract_solids,
    _heal_non_manifold_topology,
    _inspect_manifold_topology,
    _purge_final_closed_void_shells,
    _remove_closed_void_shells,
    _sanitize_for_step_compat,
    _split_tangent_pinch_wire_faces,
    simplify_assembly_to_single_solid,
)
from simple_3d_step.core.step_io import load_step_assembly, save_shape_to_step
from simple_3d_step.core.validator import validate_shape
from simple_3d_step.core.visibility import analyze_visibility
from simple_3d_step.models import SimplifyConfig, VisibilityConfig
from tests.generate_sample_step import (
    generate_closed_enclosure_step,
    generate_holed_box_step,
    generate_hollow_shaft_reducer_step,
    generate_open_cavity_box_step,
)


def test_closed_enclosure_brep_exact_fill(tmp_path: Path) -> None:
    """Multi-part closed enclosure -> fused into 1 exact B-Rep Solid with 1 Shell and filled cavity."""
    step_file = generate_closed_enclosure_step(tmp_path / "closed.step")
    asm = load_step_assembly(step_file)
    analyze_visibility(asm, VisibilityConfig(num_views=32, grid_resolution=96))

    cfg = SimplifyConfig(
        fill_internal_core=True,
        core_bridge_gap_mm=2.0,
        core_inset_mm=2.0,
        remove_small_holes=False,
        unify_same_domain=True,
    )
    res = simplify_assembly_to_single_solid(asm, cfg)

    assert res.validation.solid_count == 1
    assert res.validation.shell_count == 1
    assert res.validation.is_watertight is True
    assert res.validation.is_valid is True
    # Pure exact cylinder split cleanly into 2 180-deg halves + 2 end caps (zero seam defects)
    assert res.validation.face_count <= 8
    assert res.validation.face_types.get("Cylinder", 0) >= 1
    assert _count_lacking_wires(res.shape) == 0

    expected_vol = math.pi * (50.0 ** 2) * 100.0
    assert abs(res.validation.volume - expected_vol) / expected_vol < 0.005

    # Round-trip STEP export and cross-kernel compatibility validation (CAD Assistant / OCCT 7.x)
    out_step = save_shape_to_step(res.shape, tmp_path / "closed_simplified.step")
    step_txt = out_step.read_text(encoding="latin-1", errors="ignore")
    assert "MANIFOLD_SOLID_BREP" in step_txt
    assert "CLOSED_SHELL" in step_txt
    assert "PCURVE(" not in step_txt
    unc_match = re.search(r"UNCERTAINTY_MEASURE_WITH_UNIT\s*\(\s*LENGTH_MEASURE\s*\(\s*([0-9.eE+-]+)\s*\)", step_txt)
    assert unc_match is not None
    unc_val = float(unc_match.group(1))
    assert 1e-5 <= unc_val <= 1e-3

    reloaded = load_step_assembly(out_step)
    assert len(reloaded.parts) == 1
    rep2 = validate_shape(reloaded.parts[0].shape)
    assert rep2.solid_count == 1
    assert rep2.shell_count == 1
    assert rep2.is_valid is True
    assert _count_lacking_wires(reloaded.parts[0].shape) == 0
    failed_profiles, failing_faces = _audit_prs_closed_meshing(reloaded.parts[0].shape)
    assert failed_profiles == 0
    assert not failing_faces
    assert abs(rep2.volume - expected_vol) / expected_vol < 0.005


def test_holed_box_small_hole_removal_and_fill(tmp_path: Path) -> None:
    """Hollow box with 6mm hole + side boss -> exact B-Rep outer walls preserved & interior filled."""
    step_file = generate_holed_box_step(tmp_path / "holed.step")
    asm = load_step_assembly(step_file)
    analyze_visibility(asm, VisibilityConfig(num_views=42, grid_resolution=120, min_visible_ratio=0.01))

    cfg = SimplifyConfig(
        fill_internal_core=True,
        core_bridge_gap_mm=4.0,
        core_inset_mm=2.0,
        remove_small_holes=True,
        max_hole_diameter=10.0,
        unify_same_domain=True,
    )
    res = simplify_assembly_to_single_solid(asm, cfg)

    assert res.validation.solid_count == 1
    assert res.validation.shell_count == 1
    assert res.validation.is_watertight is True
    assert res.validation.is_valid is True

    # 100^3 box + 10^3 side boss = 1,001,000
    expected_vol = 1_000_000.0 + 1_000.0
    assert abs(res.validation.volume - expected_vol) / expected_vol < 0.01


def test_open_cavity_box_preserves_exact_outer_planes(tmp_path: Path) -> None:
    """Open hollow box -> analytic core fills interior while outer 100x100x100 faces stay exact planes."""
    step_file = generate_open_cavity_box_step(tmp_path / "open.step")
    asm = load_step_assembly(step_file)
    analyze_visibility(asm, VisibilityConfig(num_views=42, grid_resolution=120, min_visible_ratio=0.02))

    cfg = SimplifyConfig(
        fill_internal_core=True,
        core_bridge_gap_mm=18.0,
        core_inset_mm=3.0,
        unify_same_domain=True,
    )
    res = simplify_assembly_to_single_solid(asm, cfg)

    assert res.validation.solid_count == 1
    assert res.validation.shell_count == 1
    assert res.validation.is_watertight is True
    assert res.validation.is_valid is True
    # Exact 100x100x100 outer bounding box preserved (zero voxel shrinkage/distortion!)
    bx, by, bz = res.validation.bbox_size
    assert abs(bx - 100.0) < 0.01
    assert abs(by - 100.0) < 0.01
    assert abs(bz - 100.0) < 0.01
    # Interior filled dramatically above hollow volume (~479,000)
    assert res.validation.volume > 850_000.0


def test_purge_internal_closed_void_shells_multi_and_single_shell() -> None:
    """Post-processing removes both explicit multi-shell voids and hidden single-shell voids."""
    outer = BRepPrimAPI_MakeBox(gp_Pnt(0.0, 0.0, 0.0), 40.0, 40.0, 40.0).Solid()
    inner1 = BRepPrimAPI_MakeBox(gp_Pnt(5.0, 5.0, 5.0), 10.0, 10.0, 10.0).Solid()
    inner2 = BRepPrimAPI_MakeBox(gp_Pnt(22.0, 22.0, 22.0), 10.0, 10.0, 10.0).Solid()

    # Case 1: Explicit multi-shell solid with 2 internal closed cavities (3 shells total)
    hollow = BRepAlgoAPI_Cut(BRepAlgoAPI_Cut(outer, inner1).Shape(), inner2).Shape()
    hollow_solid = _extract_solids(hollow)[0]
    rep_before = validate_shape(hollow_solid)
    assert rep_before.shell_count == 3
    assert abs(rep_before.volume - (64_000.0 - 2_000.0)) < 1.0

    logs: list[str] = []
    purged = _purge_final_closed_void_shells(hollow_solid, logs)
    rep_after = validate_shape(purged)
    assert rep_after.solid_count == 1
    assert rep_after.shell_count == 1
    assert rep_after.is_valid is True
    assert abs(rep_after.volume - 64_000.0) < 1.0

    # Case 2: Hidden disconnected inward-facing void faces packed into a single TopoDS_Shell
    builder = BRep_Builder()
    merged_shell = TopoDS_Shell()
    builder.MakeShell(merged_shell)
    ef_out = TopExp_Explorer(outer, TopAbs_FACE)
    while ef_out.More():
        builder.Add(merged_shell, ef_out.Current())
        ef_out.Next()
    ef_in = TopExp_Explorer(inner1, TopAbs_FACE)
    while ef_in.More():
        builder.Add(merged_shell, ef_in.Current().Reversed())
        ef_in.Next()
    merged_shell.Closed(True)
    hidden_solid = BRepBuilderAPI_MakeSolid(merged_shell).Solid()

    cleaned_solid, n_removed, _ = _remove_closed_void_shells(hidden_solid)
    assert n_removed == 1
    rep_hidden = validate_shape(cleaned_solid)
    assert rep_hidden.solid_count == 1
    assert rep_hidden.shell_count == 1
    assert rep_hidden.face_count == 6
    assert abs(rep_hidden.volume - 64_000.0) < 1.0


def test_tangent_pinch_wire_hole_healed_for_cad_assistant() -> None:
    """Planar face with an internally-tangent circular hole splits cleanly with 0 unmeshed faces."""
    outer = BRepPrimAPI_MakeCylinder(gp_Ax2(gp_Pnt(0.0, 0.0, 0.0), gp_Dir(0, 0, 1)), 30.3, 10.0).Solid()
    # Hole of R=2.3 centered at X=28.0 -> 28.0 + 2.3 = 30.3 (exact internal tangency with outer rim)
    hole = BRepPrimAPI_MakeCylinder(gp_Ax2(gp_Pnt(28.0, 0.0, -1.0), gp_Dir(0, 0, 1)), 2.3, 12.0).Solid()
    cut_shape = BRepAlgoAPI_Cut(outer, hole).Shape()
    solid = _extract_solids(cut_shape)[0]
    rep_orig = validate_shape(solid)
    assert rep_orig.solid_count == 1

    # Pass all face indices to _split_tangent_pinch_wire_faces (non-pinched faces are skipped)
    all_indices = set(range(rep_orig.face_count))
    repaired, pinch_holes = _split_tangent_pinch_wire_faces(solid, all_indices)
    assert repaired is not None
    assert pinch_holes >= 2  # Top & bottom planar caps each have 1 tangent pinch-wire hole

    rep_new = validate_shape(repaired)
    assert rep_new.solid_count == 1
    assert rep_new.shell_count == 1
    assert rep_new.is_watertight is True
    assert rep_new.is_valid is True
    assert abs(rep_new.volume - rep_orig.volume) / rep_orig.volume < 1e-4

    failed_profiles, failing_faces = _audit_prs_closed_meshing(repaired, fast=False)
    assert failed_profiles == 0
    assert not failing_faces


def test_heal_non_manifold_edge_and_vertex_for_solidworks(tmp_path: Path) -> None:
    """Zero-thickness 4-face non-manifold edges and pinched vertices heal to strict 2-manifold."""
    from OCP.BRepAlgoAPI import BRepAlgoAPI_Fuse

    # Case 1: Two cubes touching strictly along edge (X=10, Z=10, Y in [0, 10]) -> 4-face NM edge
    b1 = BRepPrimAPI_MakeBox(gp_Pnt(0.0, 0.0, 0.0), 10.0, 10.0, 10.0).Solid()
    b2 = BRepPrimAPI_MakeBox(gp_Pnt(10.0, 0.0, 10.0), 10.0, 10.0, 10.0).Solid()
    # Add a rear connecting bridge at Y in [-4, 0] so they form a single solid with the NM edge
    bridge = BRepPrimAPI_MakeBox(gp_Pnt(0.0, -4.0, 0.0), 20.0, 4.0, 20.0).Solid()
    fused1 = BRepAlgoAPI_Fuse(b1, b2).Shape()
    fused2 = BRepAlgoAPI_Fuse(fused1, bridge).Shape()
    solid_nm = _extract_solids(fused2)[0]

    m_before = _inspect_manifold_topology(solid_nm)
    assert len(m_before.nm_edges) >= 1
    vol_before = validate_shape(solid_nm).volume

    logs: list[str] = []
    sanitized = _sanitize_for_step_compat(solid_nm, logs)
    out_step = save_shape_to_step(sanitized, tmp_path / "nm_healed.step")
    reloaded = load_step_assembly(out_step).parts[0].shape

    rep = validate_shape(reloaded)
    m_after = _inspect_manifold_topology(reloaded)
    assert rep.solid_count == 1
    assert rep.shell_count == 1
    assert rep.is_watertight is True
    assert rep.is_valid is True
    assert len(m_after.nm_edges) == 0
    assert len(m_after.nm_verts) == 0
    assert m_after.internal_edge_count == 0
    assert abs(rep.volume - vol_before) / vol_before < 0.005
    failed_profiles, failing_faces = _audit_prs_closed_meshing(reloaded, fast=False)
    assert failed_profiles == 0
    assert not failing_faces

    # Case 2: Pinched non-manifold vertex where two cubes meet strictly at corner (10, 10, 10)
    c1 = BRepPrimAPI_MakeBox(gp_Pnt(0.0, 0.0, 0.0), 10.0, 10.0, 10.0).Solid()
    c2 = BRepPrimAPI_MakeBox(gp_Pnt(10.0, 10.0, 10.0), 10.0, 10.0, 10.0).Solid()
    # Connect elsewhere via an exterior U-arm away from (10, 10, 10)
    arm1 = BRepPrimAPI_MakeBox(gp_Pnt(-4.0, 0.0, 0.0), 4.0, 20.0, 20.0).Solid()
    arm2 = BRepPrimAPI_MakeBox(gp_Pnt(-4.0, 12.0, 12.0), 16.0, 8.0, 8.0).Solid()
    v_shape = BRepAlgoAPI_Fuse(BRepAlgoAPI_Fuse(c1, c2).Shape(), BRepAlgoAPI_Fuse(arm1, arm2).Shape()).Shape()
    solid_v = _extract_solids(v_shape)[0]
    mv_before = _inspect_manifold_topology(solid_v)
    assert len(mv_before.nm_verts) >= 1

    logs_v: list[str] = []
    healed_v = _heal_non_manifold_topology(solid_v, logs_v)
    mv_after = _inspect_manifold_topology(healed_v)
    rep_v = validate_shape(healed_v)
    assert rep_v.solid_count == 1
    assert rep_v.is_valid is True
    assert len(mv_after.nm_edges) == 0
    assert len(mv_after.nm_verts) == 0


def test_sub_parasolid_precision_edge_eliminated_and_step_uncertainty_capped(tmp_path: Path) -> None:
    """Sub-1e-5 mm mating edges (below Parasolid precision) are eliminated without tolerance bloat."""
    # Two overlapping boxes misaligned by 5e-6 mm in Z -> fuzzy=0.0 creates 5e-6 mm vertical edges
    b1 = BRepPrimAPI_MakeBox(gp_Pnt(0.0, 0.0, 0.0), 20.0, 20.0, 10.0).Solid()
    b2 = BRepPrimAPI_MakeBox(gp_Pnt(10.0, 5.0, 0.0), 20.0, 10.0, 10.0 + 5e-6).Solid()

    logs: list[str] = []
    fused = _batch_fuse_safe([b1, b2], logs, label="Micro-offset test")
    sanitized = _sanitize_for_step_compat(fused, logs)
    out_step = save_shape_to_step(sanitized, tmp_path / "micro_edge_clean.step")

    step_txt = out_step.read_text(encoding="latin-1", errors="ignore")
    unc_match = re.search(
        r"UNCERTAINTY_MEASURE_WITH_UNIT\s*\(\s*LENGTH_MEASURE\s*\(\s*([0-9.eE+-]+)\s*\)",
        step_txt,
    )
    assert unc_match is not None
    unc_val = float(unc_match.group(1))

    reloaded = load_step_assembly(out_step).parts[0].shape
    rep = validate_shape(reloaded)
    m_fin = _inspect_manifold_topology(reloaded)
    assert rep.solid_count == 1
    assert rep.shell_count == 1
    assert rep.is_valid is True
    assert m_fin.sub_parasolid_count == 0
    assert m_fin.tiny_edge_count == 0
    assert m_fin.min_edge_len >= 5e-5
    assert unc_val <= 0.5 * m_fin.min_edge_len


def test_thin_valid_feature_not_bloated_by_fix_small_face() -> None:
    """Real 0.010 mm step features must NOT be collapsed into 5e-3 mm gaps by FixSmallFace."""
    base = BRepPrimAPI_MakeBox(gp_Pnt(0.0, 0.0, 0.0), 10.0, 10.0, 10.0).Solid()
    # Real 0.010 mm step (10 microns) on top — meshes cleanly and must stay intact
    step = BRepPrimAPI_MakeBox(gp_Pnt(0.0, 0.0, 10.0), 5.0, 10.0, 0.010).Solid()
    from OCP.BRepAlgoAPI import BRepAlgoAPI_Fuse

    solid = _extract_solids(BRepAlgoAPI_Fuse(base, step).Shape())[0]
    logs: list[str] = []
    sanitized = _sanitize_for_step_compat(solid, logs)
    rep = validate_shape(sanitized)
    m = _inspect_manifold_topology(sanitized)
    assert rep.solid_count == 1
    assert rep.is_valid is True
    assert m.max_edge_tol < 1e-3
    assert len(m.nm_edges) == 0
    assert m.sub_parasolid_count == 0


def test_hollow_shaft_reducer_preserves_screw_holes_recesses_and_hollow_bore(tmp_path: Path) -> None:
    """Axial & radial screw holes, shaft recesses, and central hollow shaft must NEVER be plugged."""
    step_file = generate_hollow_shaft_reducer_step(tmp_path / "hollow_reducer.step")
    asm = load_step_assembly(step_file)
    vres = analyze_visibility(asm, VisibilityConfig(num_views=64, grid_resolution=140))

    # Internal gear ring should be detected as internal and dropped; housing + 2 shafts kept
    kept_names = {p.name for p in asm.parts if p.keep}
    assert "EXT_HOUSING" in kept_names
    assert "EXT_UPPER_HOLLOW_SHAFT" in kept_names
    assert "EXT_LOWER_HOLLOW_SHAFT" in kept_names
    assert "INT_GEAR_RING" not in kept_names

    cfg = SimplifyConfig(
        fill_internal_core=True,
        core_bridge_gap_mm=3.5,
        core_inset_mm=2.0,
        remove_small_holes=False,
        unify_same_domain=True,
    )
    res = simplify_assembly_to_single_solid(asm, cfg, tessellated=vres.tessellated)

    assert res.validation.solid_count == 1
    assert res.validation.shell_count == 1
    assert res.validation.is_watertight is True
    assert res.validation.is_valid is True

    m_audit = _inspect_manifold_topology(res.shape)
    assert len(m_audit.nm_edges) == 0
    assert len(m_audit.nm_verts) == 0
    assert m_audit.internal_edge_count == 0
    assert m_audit.sub_parasolid_count == 0

    failed_profiles, failing_faces = _audit_prs_closed_meshing(res.shape, fast=False)
    assert failed_profiles == 0
    assert not failing_faces

    def _state(x: float, y: float, z: float):
        return BRepClass3d_SolidClassifier(res.shape, gp_Pnt(x, y, z), 1e-4).State()

    # 1. All 8 axial blind screw holes preserve full 10 mm depth (Z=30..40)
    for k in range(8):
        ang = math.radians(k * 45.0 + 22.5)
        hx, hy = 34.0 * math.cos(ang), 34.0 * math.sin(ang)
        assert _state(hx, hy, 35.0) == TopAbs_OUT
        assert _state(hx, hy, 30.5) == TopAbs_OUT

    # 2. All 8 circumferential radial screw holes preserve full 6 mm depth (R=34..40)
    for k in range(8):
        ang = math.radians(k * 45.0)
        dx, dy = math.cos(ang), math.sin(ang)
        assert _state(38.0 * dx, 38.0 * dy, 20.0) == TopAbs_OUT
        assert _state(34.5 * dx, 34.5 * dy, 20.0) == TopAbs_OUT

    # 3. Top & bottom exterior recesses around the central shaft remain completely open
    assert _state(8.5, 0.0, 37.0) == TopAbs_OUT
    assert _state(-8.5, 0.0, 3.0) == TopAbs_OUT

    # 4. Central hollow shaft through-bore remains open from top to bottom (including 0.8 mm gap)
    for z_probe in (2.0, 10.0, 19.0, 20.0, 21.0, 30.0, 38.0):
        assert _state(0.0, 0.0, z_probe) == TopAbs_OUT

    # 5. Meanwhile, the annular internal gearbox cavity IS filled solid!
    for z_probe in (12.0, 20.0, 28.0):
        assert _state(18.0, 0.0, z_probe) == TopAbs_IN
        assert _state(0.0, -18.0, z_probe) == TopAbs_IN


def test_spherical_bearing_balls_preserved_as_solid_after_step_roundtrip(tmp_path: Path) -> None:
    """Multi-patch spherical bearing balls must NOT merge into inverted/broken 360-deg surfaces on STEP export."""
    from OCP.BRepAdaptor import BRepAdaptor_Surface
    from OCP.BRepAlgoAPI import BRepAlgoAPI_Fuse
    from OCP.BRepPrimAPI import BRepPrimAPI_MakeSphere
    from OCP.GeomAbs import GeomAbs_Sphere
    from OCP.ShapeUpgrade import ShapeUpgrade_ShapeDivideClosed
    from OCP.TopAbs import TopAbs_REVERSED
    from simple_3d_step.core.occt_compat import to_face
    from tests.generate_sample_step import _write_named_assembly

    # Build a realistic ball bearing: inner race (R=5..6.85), outer race (R=9.15..11),
    # and 12 spherical balls (R=1.25 at pitch radius R=8.0, slightly overlapping both races)
    # split into quarter-sphere patches just like Parasolid/SolidWorks STEP exports.
    inner_race = BRepAlgoAPI_Cut(
        BRepPrimAPI_MakeCylinder(gp_Ax2(gp_Pnt(0, 0, 0), gp_Dir(0, 0, 1)), 6.85, 5.0).Shape(),
        BRepPrimAPI_MakeCylinder(gp_Ax2(gp_Pnt(0, 0, -1), gp_Dir(0, 0, 1)), 5.0, 7.0).Shape(),
    ).Shape()
    outer_race = BRepAlgoAPI_Cut(
        BRepPrimAPI_MakeCylinder(gp_Ax2(gp_Pnt(0, 0, 0), gp_Dir(0, 0, 1)), 11.0, 5.0).Shape(),
        BRepPrimAPI_MakeCylinder(gp_Ax2(gp_Pnt(0, 0, -1), gp_Dir(0, 0, 1)), 9.15, 7.0).Shape(),
    ).Shape()

    bearing = inner_race
    bearing = BRepAlgoAPI_Fuse(bearing, outer_race).Shape()
    ball_centers: list[tuple[float, float, float]] = []
    for k in range(12):
        ang = math.radians(k * 30.0)
        dx, dy = math.cos(ang), math.sin(ang)
        bx, by, bz = 8.0 * dx, 8.0 * dy, 2.5
        ball_centers.append((bx, by, bz))
        # Orient sphere axis radially so poles lie inside race seats (matching CAD bearing exports)
        raw_ball = BRepPrimAPI_MakeSphere(
            gp_Ax2(gp_Pnt(bx, by, bz), gp_Dir(dx, dy, 0.0)), 1.25
        ).Shape()
        # Split sphere into 4 meridian patches (as exported by Parasolid/SolidWorks)
        div = ShapeUpgrade_ShapeDivideClosed(raw_ball)
        div.SetNbSplitPoints(3)
        div.Perform()
        bearing = BRepAlgoAPI_Fuse(bearing, div.Result()).Shape()

    step_in = _write_named_assembly([("EXT_BEARING", bearing)], tmp_path / "bearing_in.step")
    asm = load_step_assembly(step_in)
    vres = analyze_visibility(asm, VisibilityConfig(num_views=42, grid_resolution=100))

    cfg = SimplifyConfig(
        fill_internal_core=True,
        core_bridge_gap_mm=3.5,
        core_inset_mm=2.0,
        unify_same_domain=True,
    )
    res = simplify_assembly_to_single_solid(asm, cfg, tessellated=vres.tessellated)
    out_step = save_shape_to_step(res.shape, tmp_path / "bearing_out.step")
    reloaded = load_step_assembly(out_step).parts[0].shape

    rep = validate_shape(reloaded)
    assert rep.solid_count == 1
    assert rep.shell_count == 1
    assert rep.is_watertight is True
    assert rep.is_valid is True
    assert _count_lacking_wires(reloaded) == 0

    m = _inspect_manifold_topology(reloaded)
    assert len(m.nm_edges) == 0
    assert len(m.nm_verts) == 0

    failed_profiles, failing_faces = _audit_prs_closed_meshing(reloaded, fast=False)
    assert failed_profiles == 0
    assert not failing_faces

    # Every single bearing ball center must remain strictly TopAbs_IN (solid) with 0 inverted sphere faces
    for bx, by, bz in ball_centers:
        assert BRepClass3d_SolidClassifier(reloaded, gp_Pnt(bx, by, bz), 1e-4).State() == TopAbs_IN

    rev_spheres = 0
    total_spheres = 0
    ef = TopExp_Explorer(reloaded, TopAbs_FACE)
    while ef.More():
        f = to_face(ef.Current())
        if BRepAdaptor_Surface(f, False).GetType() == GeomAbs_Sphere:
            total_spheres += 1
            if f.Orientation() == TopAbs_REVERSED:
                rev_spheres += 1
        ef.Next()
    assert total_spheres >= 24
    assert rev_spheres == 0


def test_radial_bolt_tangent_pinch_heals_cleanly_without_surface_break(tmp_path: Path) -> None:
    """A radial countersunk bolt rim tangent to a stepped flange cylinder rim at X=0 creates
    a non-manifold vertex at (0, 46.5, 14.2) whose tangent direction aligns with +/-X.
    Oblique planar micro-cube healing must eliminate the pinch without sphere-seam collisions,
    edge-tolerance bloat, or unmeshed (broken surface) bolt faces after STEP round-trip.
    """
    from OCP.BRepAlgoAPI import BRepAlgoAPI_Fuse
    from OCP.BRepPrimAPI import BRepPrimAPI_MakeCone, BRepPrimAPI_MakeCylinder
    from OCP.gp import gp_Ax2, gp_Dir

    # Stepped cylindrical housing: lower R=44.0 Z=[0, 14.2], upper flange R=46.5 Z=[14.2, 16.2]
    lower = BRepPrimAPI_MakeCylinder(gp_Ax2(gp_Pnt(0.0, 0.0, 0.0), gp_Dir(0.0, 0.0, 1.0)), 44.0, 14.2).Solid()
    upper = BRepPrimAPI_MakeCylinder(gp_Ax2(gp_Pnt(0.0, 0.0, 14.2), gp_Dir(0.0, 0.0, 1.0)), 46.5, 2.0).Solid()
    housing = BRepAlgoAPI_Fuse(lower, upper).Shape()

    # Radial countersunk screw along +Y at X=0, Z=12.5: conical head expands to R=1.7 strictly at Y=46.5,
    # kissing the upper flange rim at a single non-manifold vertex (0.0, 46.5, 14.2) with +/-X tangency.
    shank = BRepPrimAPI_MakeCylinder(gp_Ax2(gp_Pnt(0.0, 40.0, 12.5), gp_Dir(0.0, 1.0, 0.0)), 1.0, 5.5).Solid()
    head = BRepPrimAPI_MakeCone(gp_Ax2(gp_Pnt(0.0, 45.5, 12.5), gp_Dir(0.0, 1.0, 0.0)), 1.0, 1.7, 1.0).Solid()
    bolt = BRepAlgoAPI_Fuse(shank, head).Shape()

    fused = BRepAlgoAPI_Fuse(housing, bolt).Shape()
    solid_pinch = _extract_solids(fused)[0]

    m_before = _inspect_manifold_topology(solid_pinch)
    assert len(m_before.nm_edges) == 0
    assert len(m_before.nm_verts) == 1

    logs: list[str] = []
    sanitized = _sanitize_for_step_compat(solid_pinch, logs)
    out_step = save_shape_to_step(sanitized, tmp_path / "radial_bolt_healed.step")
    reloaded = load_step_assembly(out_step).parts[0].shape

    rep = validate_shape(reloaded)
    m_after = _inspect_manifold_topology(reloaded)
    assert rep.solid_count == 1
    assert rep.shell_count == 1
    assert rep.is_watertight is True
    assert rep.is_valid is True
    assert len(m_after.nm_edges) == 0
    assert len(m_after.nm_verts) == 0
    assert m_after.sub_parasolid_count == 0
    assert m_after.max_edge_tol < 5e-3
    assert _count_lacking_wires(reloaded) == 0

    from simple_3d_step.core.solidifier import _count_parasolid_micro_defects

    micro_f, close_v = _count_parasolid_micro_defects(reloaded)
    assert micro_f == 0
    assert close_v == 0

    failed_profiles, failing_faces = _audit_prs_closed_meshing(reloaded, fast=False)
    assert failed_profiles == 0
    assert not failing_faces


def test_floating_connector_bridged_behind_back_face_without_exposed_cylinders() -> None:
    """A floating back connector sitting inside a housing cutout must be bridged strictly
    behind its occluded back mounting face rather than shooting an exposed oblique cylinder
    from its outer corner to the closer exterior cutout lip (AA1000 regression).
    """
    from OCP.BRepAlgoAPI import BRepAlgoAPI_Cut
    from OCP.BRepClass3d import BRepClass3d_SolidClassifier
    from OCP.TopAbs import TopAbs_OUT

    from simple_3d_step.core.solidifier import _connect_floating_islands, _shape_bbox

    # Housing block: X in [22, 39], Y in [-54, -40], Z in [-12, 12]
    # Cutout window at X in [31.5, 40], Y in [-51.6, -44.0], Z in [-9.0, 9.0]
    # -> leaves solid backing wall at X <= 31.5 and an exposed outer lip at Y in [-54, -51.6]
    outer_blk = BRepPrimAPI_MakeBox(gp_Pnt(22.0, -54.0, -12.0), gp_Pnt(39.0, -40.0, 12.0)).Solid()
    cutout = BRepPrimAPI_MakeBox(gp_Pnt(31.5, -51.6, -9.0), gp_Pnt(40.0, -44.0, 9.0)).Solid()
    main_solid = _extract_solids(BRepAlgoAPI_Cut(outer_blk, cutout).Shape())[0]

    # Floating connector sitting inside cutout:
    # Back face at X=33.6 is 2.1 mm from backing wall (X=31.5),
    # while exposed bottom-outer face at Y=-50.5 is only 1.1 mm from the exposed lip (Y=-51.6)!
    connector = BRepPrimAPI_MakeBox(gp_Pnt(33.6, -50.5, -3.5), gp_Pnt(38.3, -44.6, 3.5)).Solid()

    vol_before = validate_shape(main_solid).volume + validate_shape(connector).volume
    logs: list[str] = []
    merged, remaining = _connect_floating_islands(main_solid, [connector], max_gap_mm=3.0, logs=logs)

    assert len(remaining) == 0
    rep = validate_shape(merged)
    assert rep.solid_count == 1
    assert rep.is_watertight is True
    assert rep.is_valid is True

    # 1. Zero protrusion outside the original housing envelope (X <= 39.0, Y >= -54.0)
    bmin, bmax = _shape_bbox(merged)
    assert bmax[0] <= 39.05
    assert bmin[1] >= -54.05

    # 2. The exposed exterior gap between connector outer corner and cutout lip stays completely OPEN
    for probe in (
        gp_Pnt(38.0, -51.05, 0.0),
        gp_Pnt(38.0, -51.05, -3.4),
        gp_Pnt(38.0, -51.05, 3.4),
        gp_Pnt(39.2, -51.0, 0.0),
    ):
        assert BRepClass3d_SolidClassifier(merged, probe, 1e-4).State() == TopAbs_OUT

    # 3. Added hidden mounting stud behind the connector is slender (< 5 mm^3)
    assert 0.0 < (rep.volume - vol_before) < 5.0


def test_degenerate_cone_apex_truncated_for_solidworks_section_cut(tmp_path: Path) -> None:
    """Singular zero-radius cone apexes centered on principal section planes (X=0, Y=0)
    are cleanly truncated into flat planar caps so SolidWorks section cuts succeed.
    """
    from OCP.BRep import BRep_Tool
    from OCP.BRepAdaptor import BRepAdaptor_Surface
    from OCP.BRepAlgoAPI import BRepAlgoAPI_Cut, BRepAlgoAPI_Fuse
    from OCP.BRepPrimAPI import BRepPrimAPI_MakeCone, BRepPrimAPI_MakeCylinder
    from OCP.GeomAbs import GeomAbs_Cone
    from OCP.gp import gp_Ax2, gp_Dir
    from OCP.TopAbs import TopAbs_EDGE

    from simple_3d_step.core.occt_compat import to_edge, to_face

    # Block with a centered blind conical drill-bottom recess (apex at (0, 0, 5.0))
    # AND a centered protruding convex cone tip on the top face (apex at (0, 0, 12.0))
    base = BRepPrimAPI_MakeBox(gp_Pnt(-10.0, -10.0, 0.0), gp_Pnt(10.0, 10.0, 10.0)).Solid()
    drill_cyl = BRepPrimAPI_MakeCylinder(gp_Ax2(gp_Pnt(0.0, 0.0, 0.0), gp_Dir(0.0, 0.0, 1.0)), 2.0, 4.0).Solid()
    drill_tip = BRepPrimAPI_MakeCone(gp_Ax2(gp_Pnt(0.0, 0.0, 4.0), gp_Dir(0.0, 0.0, 1.0)), 2.0, 0.0, 1.0).Solid()
    recess = BRepAlgoAPI_Fuse(drill_cyl, drill_tip).Shape()
    with_recess = BRepAlgoAPI_Cut(base, recess).Shape()

    protruding_cone = BRepPrimAPI_MakeCone(gp_Ax2(gp_Pnt(0.0, 0.0, 10.0), gp_Dir(0.0, 0.0, 1.0)), 2.0, 0.0, 2.0).Solid()
    combined = _extract_solids(BRepAlgoAPI_Fuse(with_recess, protruding_cone).Shape())[0]

    logs: list[str] = []
    sanitized = _sanitize_for_step_compat(combined, logs)
    out_step = save_shape_to_step(sanitized, tmp_path / "cone_apex_healed.step")
    reloaded = load_step_assembly(out_step).parts[0].shape

    rep = validate_shape(reloaded)
    assert rep.solid_count == 1
    assert rep.shell_count == 1
    assert rep.is_watertight is True
    assert rep.is_valid is True

    # Zero degenerate cone apex faces remain
    degen_cones = 0
    ef = TopExp_Explorer(reloaded, TopAbs_FACE)
    while ef.More():
        f = to_face(ef.Current())
        if BRepAdaptor_Surface(f, False).GetType() == GeomAbs_Cone:
            ee = TopExp_Explorer(f, TopAbs_EDGE)
            while ee.More():
                if BRep_Tool.Degenerated_s(to_edge(ee.Current())):
                    degen_cones += 1
                    break
                ee.Next()
        ef.Next()
    assert degen_cones == 0

    # Exact half-space section cuts along X=0 and Y=0 succeed cleanly
    for half_box in (
        BRepPrimAPI_MakeBox(gp_Pnt(0.0, -20.0, -5.0), gp_Pnt(20.0, 20.0, 20.0)).Solid(),
        BRepPrimAPI_MakeBox(gp_Pnt(-20.0, 0.0, -5.0), gp_Pnt(20.0, 20.0, 20.0)).Solid(),
    ):
        cut = BRepAlgoAPI_Cut(reloaded, half_box)
        cut.Build()
        assert cut.IsDone() and not cut.Shape().IsNull()
        rep_cut = validate_shape(cut.Shape())
        assert rep_cut.is_valid is True
        assert rep_cut.is_watertight is True
        assert rep_cut.solid_count == 1


def test_thin_two_edge_curved_lens_face_split_for_occt7_compat(tmp_path: Path):
    """Thin 2-edge curved lens faces must be midpoint-split so OCCT 7.x / CAD Assistant never drops them."""
    from OCP.BRep import BRep_Tool
    from OCP.BRepAdaptor import BRepAdaptor_Curve
    from OCP.BRepAlgoAPI import BRepAlgoAPI_Common
    from OCP.BRepGProp import BRepGProp
    from OCP.BRepTools import BRepTools
    from OCP.GeomAbs import GeomAbs_Line
    from OCP.gp import gp_Ax2, gp_Dir
    from OCP.GProp import GProp_GProps
    from OCP.TopAbs import TopAbs_EDGE

    from simple_3d_step.core.occt_compat import to_edge, to_face
    from simple_3d_step.core.solidifier import (
        _audit_prs_closed_meshing,
        _count_self_intersecting_wires,
    )

    # Intersection of two cylinders separated by 19.96 mm (R=10 each) forms a 0.04 mm thin
    # 2-edge circular-arc lens face on both top and bottom caps (width=0.04 mm, length~1.26 mm).
    c1 = BRepPrimAPI_MakeCylinder(gp_Ax2(gp_Pnt(0.0, 0.0, 0.0), gp_Dir(0.0, 0.0, 1.0)), 10.0, 5.0).Solid()
    c2 = BRepPrimAPI_MakeCylinder(gp_Ax2(gp_Pnt(19.96, 0.0, 0.0), gp_Dir(0.0, 0.0, 1.0)), 10.0, 5.0).Solid()
    lens_solid = _extract_solids(BRepAlgoAPI_Common(c1, c2).Shape())[0]

    logs: list[str] = []
    sanitized = _sanitize_for_step_compat(lens_solid, logs)
    out_step = save_shape_to_step(sanitized, tmp_path / "thin_lens_healed.step")
    reloaded = load_step_assembly(out_step).parts[0].shape

    rep = validate_shape(reloaded)
    assert rep.solid_count == 1
    assert rep.shell_count == 1
    assert rep.is_watertight is True
    assert rep.is_valid is True
    assert _count_self_intersecting_wires(reloaded) == 0
    fails, bad = _audit_prs_closed_meshing(reloaded, fast=False)
    assert fails == 0 and not bad

    # Verify zero thin 2-edge curved lens faces remain after STEP reload
    thin_two_edge = 0
    ef = TopExp_Explorer(reloaded, TopAbs_FACE)
    while ef.More():
        f = to_face(ef.Current())
        ow = BRepTools.OuterWire_s(f)
        non_degen = []
        ee = TopExp_Explorer(ow, TopAbs_EDGE)
        while ee.More():
            ed = to_edge(ee.Current())
            if not BRep_Tool.Degenerated_s(ed):
                non_degen.append(ed)
            ee.Next()
        if len(non_degen) == 2:
            sp = GProp_GProps()
            BRepGProp.SurfaceProperties_s(f, sp)
            lens = []
            has_curved = False
            for ed in non_degen:
                lp = GProp_GProps()
                BRepGProp.LinearProperties_s(ed, lp)
                lens.append(abs(float(lp.Mass())))
                if BRepAdaptor_Curve(ed).GetType() != GeomAbs_Line:
                    has_curved = True
            if has_curved and max(lens) > 0.05 and abs(float(sp.Mass())) / max(lens) < 0.05:
                thin_two_edge += 1
        ef.Next()
    assert thin_two_edge == 0


def test_self_intersecting_wire_healed_in_3d_across_step_roundtrip(tmp_path: Path):
    """Adjacent wire edges crossing at a tolerant vertex must be snapped in 3D so STEP reload has 0 SI wires."""
    from OCP.BRep import BRep_Builder, BRep_Tool
    from OCP.BRepBuilderAPI import BRepBuilderAPI_MakeEdge, BRepBuilderAPI_MakeVertex
    from OCP.gp import gp_Dir, gp_Lin
    from OCP.ShapeBuild import ShapeBuild_ReShape
    from OCP.TopAbs import TopAbs_EDGE, TopAbs_FORWARD, TopAbs_VERTEX
    from OCP.TopExp import TopExp

    from simple_3d_step.core.occt_compat import to_edge, to_vertex
    from simple_3d_step.core.solidifier import (
        _audit_prs_closed_meshing,
        _count_self_intersecting_wires,
        _heal_self_intersecting_wires,
        _normalize_via_step_3d_curves,
    )

    # Start with a clean 10x10x10 box and perturb the corner vertex (10, 0, 10) + one incident
    # top edge's 3D start parameter so the two top-face edges slightly overshoot and cross by 0.005 mm.
    box = BRepPrimAPI_MakeBox(gp_Pnt(0.0, 0.0, 0.0), gp_Pnt(10.0, 10.0, 10.0)).Solid()

    target_v = None
    ev = TopExp_Explorer(box, TopAbs_VERTEX)
    while ev.More():
        v = to_vertex(ev.Current())
        p = BRep_Tool.Pnt_s(v)
        if p.Distance(gp_Pnt(10.0, 0.0, 10.0)) < 1e-6:
            target_v = v
            break
        ev.Next()
    assert target_v is not None

    # Find the top edge from (10, 0, 10) -> (0, 0, 10) (along X at Y=0, Z=10)
    target_e = None
    ee = TopExp_Explorer(box, TopAbs_EDGE)
    while ee.More():
        ed = to_edge(ee.Current())
        p1 = BRep_Tool.Pnt_s(TopExp.FirstVertex_s(ed, False))
        p2 = BRep_Tool.Pnt_s(TopExp.LastVertex_s(ed, False))
        if (
            (p1.Distance(gp_Pnt(0.0, 0.0, 10.0)) < 1e-6 and p2.Distance(gp_Pnt(10.0, 0.0, 10.0)) < 1e-6)
            or (p2.Distance(gp_Pnt(0.0, 0.0, 10.0)) < 1e-6 and p1.Distance(gp_Pnt(10.0, 0.0, 10.0)) < 1e-6)
        ):
            target_e = to_edge(ed.Oriented(TopAbs_FORWARD))
            break
        ee.Next()
    assert target_e is not None

    # Create a tolerant vertex slightly past X=10 (at X=10.004, Y=0.004, Z=10) and extend the edge
    # slightly past X=10 so it crosses the vertical-in-UV edge X=10 on the top face (Z=10).
    b = BRep_Builder()
    v_off = BRepBuilderAPI_MakeVertex(gp_Pnt(10.004, 0.004, 10.0)).Vertex()
    b.UpdateVertex(v_off, 0.01)

    vf = TopExp.FirstVertex_s(target_e, False)
    vl = TopExp.LastVertex_s(target_e, False)
    v_zero = vf if BRep_Tool.Pnt_s(vf).Distance(gp_Pnt(0.0, 0.0, 10.0)) < 1e-6 else vl
    # Slightly tilted line passing through (0, 0, 10) -> (10.004, 0.004, 10) and crossing X=10 at Y=0.003998
    tilt_dir = gp_Dir(10.004, 0.004, 0.0)
    e_cross = BRepBuilderAPI_MakeEdge(gp_Lin(gp_Pnt(0.0, 0.0, 10.0), tilt_dir), v_zero, v_off).Edge()
    b.UpdateEdge(e_cross, 0.01)

    reshape = ShapeBuild_ReShape()
    reshape.Replace(target_v.Oriented(TopAbs_FORWARD), v_off)
    reshape.Replace(target_e, e_cross)
    broken = _normalize_via_step_3d_curves(reshape.Apply(box))
    assert _count_self_intersecting_wires(broken) >= 1

    logs: list[str] = []
    healed = _heal_self_intersecting_wires(broken, logs)
    out_step = save_shape_to_step(healed, tmp_path / "si_wire_healed.step")
    reloaded = load_step_assembly(out_step).parts[0].shape

    rep = validate_shape(reloaded)
    assert rep.solid_count == 1
    assert rep.shell_count == 1
    assert rep.is_watertight is True
    assert rep.is_valid is True
    assert _count_self_intersecting_wires(reloaded) == 0
    fails, bad = _audit_prs_closed_meshing(reloaded, fast=False)
    assert fails == 0 and not bad


def test_is_solid_inside_preserves_protruding_recessed_island():
    """An island whose CoM lies inside outer solid but whose boundary protrudes outside must NOT be dropped."""
    from OCP.BRepAlgoAPI import BRepAlgoAPI_Cut, BRepAlgoAPI_Fuse

    from simple_3d_step.core.solidifier import _is_solid_inside

    # Outer housing 60x60x40 with a front recess bay cut at Y in [0, 12], X in [20, 40], Z in [10, 30]
    outer_raw = BRepPrimAPI_MakeBox(gp_Pnt(0.0, 0.0, 0.0), gp_Pnt(60.0, 60.0, 40.0)).Solid()
    bay = BRepPrimAPI_MakeBox(gp_Pnt(20.0, -1.0, 10.0), gp_Pnt(40.0, 12.0, 30.0)).Solid()
    outer = _extract_solids(BRepAlgoAPI_Cut(outer_raw, bay).Shape())[0]

    # Island = large internal PCB body (Y in [14, 30]) fused with a smaller connector nose protruding
    # into the open front bay (Y in [2, 14]). Its CoM lies inside outer (Y > 14), but its front
    # connector vertices lie outside outer (TopAbs_OUT in the open bay).
    pcb_body = BRepPrimAPI_MakeBox(gp_Pnt(10.0, 14.0, 14.0), gp_Pnt(50.0, 30.0, 26.0)).Solid()
    conn_nose = BRepPrimAPI_MakeBox(gp_Pnt(26.0, 2.0, 16.0), gp_Pnt(34.0, 15.0, 24.0)).Solid()
    island = _extract_solids(BRepAlgoAPI_Fuse(pcb_body, conn_nose).Shape())[0]

    assert _is_solid_inside(island, outer) is False

    # Conversely, a truly buried internal block strictly inside outer MUST return True
    buried = BRepPrimAPI_MakeBox(gp_Pnt(20.0, 35.0, 15.0), gp_Pnt(40.0, 50.0, 25.0)).Solid()
    assert _is_solid_inside(buried, outer) is True


def test_straight_non_manifold_edge_healed_with_planar_weld_bar(tmp_path: Path):
    """Straight non-manifold edges should be healed via planar weld bars with tight tolerance and 0 unmeshed faces."""
    from OCP.BRepAlgoAPI import BRepAlgoAPI_Fuse

    from simple_3d_step.core.solidifier import (
        _audit_prs_closed_meshing,
        _heal_non_manifold_topology,
        _inspect_manifold_topology,
    )

    # Two boxes touching along a single straight line edge X=10, Y=10, Z in [0, 10]
    b1 = BRepPrimAPI_MakeBox(gp_Pnt(0.0, 0.0, 0.0), gp_Pnt(10.0, 10.0, 10.0)).Solid()
    b2 = BRepPrimAPI_MakeBox(gp_Pnt(10.0, 10.0, 0.0), gp_Pnt(20.0, 20.0, 10.0)).Solid()
    fuse = BRepAlgoAPI_Fuse(b1, b2)
    fuse.Build()
    raw = fuse.Shape()
    m_before = _inspect_manifold_topology(raw)
    assert len(m_before.nm_edges) >= 1

    logs: list[str] = []
    healed = _heal_non_manifold_topology(raw, logs)
    out_step = save_shape_to_step(healed, tmp_path / "straight_nm_healed.step")
    reloaded = load_step_assembly(out_step).parts[0].shape

    rep = validate_shape(reloaded)
    m_after = _inspect_manifold_topology(reloaded)
    assert rep.solid_count == 1
    assert rep.shell_count == 1
    assert rep.is_watertight is True
    assert rep.is_valid is True
    assert len(m_after.nm_edges) == 0
    assert len(m_after.nm_verts) == 0
    assert m_after.max_edge_tol <= 1e-3
    fails, bad = _audit_prs_closed_meshing(reloaded, fast=False)
    assert fails == 0 and not bad


def test_narrow_waist_planar_face_meshes_cleanly_after_sanitize(tmp_path: Path):
    """A planar face with two opposing circular notches pinching to a 0.015 mm waist must pass all CAD Assistant profiles."""
    from OCP.BRepAlgoAPI import BRepAlgoAPI_Cut
    from OCP.gp import gp_Ax2, gp_Dir

    from simple_3d_step.core.solidifier import _audit_prs_closed_meshing

    plate = BRepPrimAPI_MakeBox(gp_Pnt(-20.0, -20.0, 0.0), gp_Pnt(20.0, 20.0, 5.0)).Solid()
    # Two R=10 cylinders on opposite sides leaving a 0.015 mm narrow waist at X=0
    c_left = BRepPrimAPI_MakeCylinder(gp_Ax2(gp_Pnt(-10.0075, 0.0, -1.0), gp_Dir(0.0, 0.0, 1.0)), 10.0, 7.0).Solid()
    c_right = BRepPrimAPI_MakeCylinder(gp_Ax2(gp_Pnt(10.0075, 0.0, -1.0), gp_Dir(0.0, 0.0, 1.0)), 10.0, 7.0).Solid()
    pinched = _extract_solids(BRepAlgoAPI_Cut(BRepAlgoAPI_Cut(plate, c_left).Shape(), c_right).Shape())[0]

    logs: list[str] = []
    sanitized = _sanitize_for_step_compat(pinched, logs)
    out_step = save_shape_to_step(sanitized, tmp_path / "narrow_waist_healed.step")
    reloaded = load_step_assembly(out_step).parts[0].shape

    rep = validate_shape(reloaded)
    assert rep.solid_count == 1
    assert rep.shell_count == 1
    assert rep.is_watertight is True
    assert rep.is_valid is True
    fails, bad = _audit_prs_closed_meshing(reloaded, fast=False)
    assert fails == 0 and not bad


def test_cross_kernel_audit_and_repair_multi_tangent_holes_and_closed_cone(tmp_path: Path) -> None:
    """A solid combining a 3-hole tangent-pinch plate and a full-revolution cone must pass full cross-kernel audit."""
    from OCP.BRepAlgoAPI import BRepAlgoAPI_Cut, BRepAlgoAPI_Fuse
    from OCP.BRepPrimAPI import BRepPrimAPI_MakeCone
    from OCP.gp import gp_Ax2, gp_Dir

    from simple_3d_step.core.solidifier import _audit_cross_kernel_solid

    # Outer cylinder R=35, H=10 with 3 R=8 holes internally tangent at 120 deg intervals (models Face #7453)
    plate = BRepPrimAPI_MakeCylinder(gp_Ax2(gp_Pnt(0.0, 0.0, 0.0), gp_Dir(0, 0, 1)), 35.0, 10.0).Solid()
    cur: TopoDS_Shape = plate
    for deg in (0.0, 120.0, 240.0):
        rad = math.radians(deg)
        cx, cy = 27.0 * math.cos(rad), 27.0 * math.sin(rad)
        hole = BRepPrimAPI_MakeCylinder(gp_Ax2(gp_Pnt(cx, cy, -1.0), gp_Dir(0, 0, 1)), 8.0, 12.0).Solid()
        cur = BRepAlgoAPI_Cut(cur, hole).Shape()
    # Add a central hole + full-revolution countersunk cone
    center_hole = BRepPrimAPI_MakeCylinder(gp_Ax2(gp_Pnt(0.0, 0.0, -1.0), gp_Dir(0, 0, 1)), 10.0, 12.0).Solid()
    cur = BRepAlgoAPI_Cut(cur, center_hole).Shape()
    cone_boss = BRepPrimAPI_MakeCone(gp_Ax2(gp_Pnt(0.0, 0.0, 10.0), gp_Dir(0, 0, 1)), 14.0, 11.0, 3.0).Solid()
    cur = BRepAlgoAPI_Fuse(cur, cone_boss).Shape()
    solid = _extract_solids(cur)[0]

    logs: list[str] = []
    sanitized = _sanitize_for_step_compat(solid, logs)
    out_step = save_shape_to_step(sanitized, tmp_path / "multi_tangent_cone.step")
    reloaded = load_step_assembly(out_step).parts[0].shape

    audit = _audit_cross_kernel_solid(reloaded)
    assert audit.solid_count == 1
    assert audit.shell_count == 1
    assert audit.is_watertight is True
    assert audit.brep_valid is True
    assert audit.invalid_face_count == 0
    assert audit.mismatched_ori_edges == 0
    assert audit.nm_edge_count == 0
    assert audit.nm_vert_count == 0
    assert audit.lacking_wire_count == 0
    assert audit.si_wire_count == 0
    assert audit.mesh_fail_profiles == 0
    assert not audit.mesh_bad_faces
    assert audit.sub_parasolid_edge_count == 0
    assert audit.micro_face_count == 0
    assert audit.outer_touching_hole_faces == 0
    assert audit.is_clean is True


def test_count_orientation_mismatched_edges_detects_inverted_face() -> None:
    """_count_orientation_mismatched_edges must return 0 on a valid solid and >0 if a face is flipped."""
    from OCP.BRep import BRep_Builder
    from OCP.TopAbs import TopAbs_FACE
    from OCP.TopoDS import TopoDS_Compound

    from simple_3d_step.core.solidifier import _count_orientation_mismatched_edges

    box = BRepPrimAPI_MakeBox(gp_Pnt(0.0, 0.0, 0.0), 10.0, 10.0, 10.0).Solid()
    assert _count_orientation_mismatched_edges(box) == 0

    # Build a shell-like compound with one face deliberately inverted -> 4 edges get identical orientation
    builder = BRep_Builder()
    comp = TopoDS_Compound()
    builder.MakeCompound(comp)
    exp = TopExp_Explorer(box, TopAbs_FACE)
    idx = 0
    while exp.More():
        f = exp.Current()
        builder.Add(comp, f.Reversed() if idx == 0 else f)
        idx += 1
        exp.Next()
    assert _count_orientation_mismatched_edges(comp) == 4


def test_periodic_face_outer_touching_hole_split_survives_step_roundtrip(tmp_path: Path) -> None:
    """A conical face with an inner hole touching the outer V-rim splits cleanly and survives 3D-curve STEP export."""
    from OCP.BRepAlgoAPI import BRepAlgoAPI_Cut
    from OCP.BRepPrimAPI import BRepPrimAPI_MakeCone
    from OCP.gp import gp_Ax2, gp_Dir

    from simple_3d_step.core.solidifier import (
        _audit_cross_kernel_solid,
        _split_outer_touching_holes,
    )

    # Thick hollow frustum with a radial through-slot touching the bottom rim
    outer = BRepPrimAPI_MakeCone(gp_Ax2(gp_Pnt(0.0, 0.0, 0.0), gp_Dir(0, 0, 1)), 40.0, 30.0, 10.0).Solid()
    inner = BRepPrimAPI_MakeCone(gp_Ax2(gp_Pnt(0.0, 0.0, -1.0), gp_Dir(0, 0, 1)), 25.0, 20.0, 12.0).Solid()
    frustum = _extract_solids(BRepAlgoAPI_Cut(outer, inner).Shape())[0]
    # Drill a circular hole tangent to Z=0 bottom rim on the outer conical face (center at Z=3, R=3)
    hole = BRepPrimAPI_MakeCylinder(gp_Ax2(gp_Pnt(0.0, 0.0, 3.0), gp_Dir(1, 0, 0)), 3.0, 50.0).Solid()
    slotted = _extract_solids(BRepAlgoAPI_Cut(frustum, hole).Shape())[0]

    logs: list[str] = []
    healed = _split_outer_touching_holes(slotted, logs)
    sanitized = _sanitize_for_step_compat(healed, logs)
    out_step = save_shape_to_step(sanitized, tmp_path / "conical_pinch_hole.step")
    reloaded = load_step_assembly(out_step).parts[0].shape

    audit = _audit_cross_kernel_solid(reloaded)
    assert audit.solid_count == 1
    assert audit.shell_count == 1
    assert audit.is_watertight is True
    assert audit.brep_valid is True
    assert audit.mismatched_ori_edges == 0
    assert audit.nm_edge_count == 0
    assert audit.mesh_fail_profiles == 0
    assert audit.lacking_wire_count == 0


def test_surgical_micro_sliver_cleanup_preserves_valid_thin_strip(tmp_path: Path) -> None:
    """Surgical micro-sliver cleanup must not collapse valid >1e-4 mm^2 thin strips."""
    from OCP.BRepAlgoAPI import BRepAlgoAPI_Fuse

    from simple_3d_step.core.solidifier import (
        _audit_cross_kernel_solid,
        _clean_micro_sliver_faces,
    )

    base = BRepPrimAPI_MakeBox(gp_Pnt(0.0, 0.0, 0.0), 20.0, 20.0, 10.0).Solid()
    # A valid 0.002 mm x 10 mm (= 0.02 mm^2) step strip
    step = BRepPrimAPI_MakeBox(gp_Pnt(0.0, 0.0, 10.0), 10.0, 10.0, 0.002).Solid()
    solid = _extract_solids(BRepAlgoAPI_Fuse(base, step).Shape())[0]

    logs: list[str] = []
    cleaned = _clean_micro_sliver_faces(solid, logs)
    sanitized = _sanitize_for_step_compat(cleaned, logs)
    out_step = save_shape_to_step(sanitized, tmp_path / "thin_strip_preserved.step")
    reloaded = load_step_assembly(out_step).parts[0].shape

    audit = _audit_cross_kernel_solid(reloaded)
    assert audit.is_clean is True
    assert audit.micro_face_count == 0
    assert audit.sub_parasolid_edge_count == 0


def test_connect_floating_islands_multi_wave_and_ignores_inverted_debris() -> None:
    """Multi-wave batched bridging connects chained islands (Wave 1 -> Wave 2) while skipping
    inverted negative-volume shells and sub-0.001 mm^3 boolean sliver debris.
    """
    from simple_3d_step.core.solidifier import _connect_floating_islands

    # Main block: X in [0, 20], Y in [0, 20], Z in [0, 20]
    main_blk = BRepPrimAPI_MakeBox(gp_Pnt(0.0, 0.0, 0.0), 20.0, 20.0, 20.0).Solid()
    # Wave 1 sub-assembly: 1.5 mm gap from main_blk (X in [21.5, 31.5])
    sub_asm = BRepPrimAPI_MakeBox(gp_Pnt(21.5, 2.0, 2.0), 10.0, 16.0, 16.0).Solid()
    # Wave 2 satellite: 1.5 mm gap from sub_asm (X in [33.0, 39.0], > 3 mm from main_blk)
    satellite = BRepPrimAPI_MakeBox(gp_Pnt(33.0, 5.0, 5.0), 6.0, 10.0, 10.0).Solid()
    # Independent Wave 1 part on opposite side (-X): 1.5 mm gap from main_blk
    side_part = BRepPrimAPI_MakeBox(gp_Pnt(-7.5, 4.0, 4.0), 6.0, 12.0, 12.0).Solid()
    # Inverted negative-volume shell (boolean void pocket artifact)
    inv_box = BRepPrimAPI_MakeBox(gp_Pnt(20.1, 8.0, 8.0), 0.3, 0.3, 0.3).Solid()
    inv_box.Reverse()
    # Microscopic < 1e-3 mm^3 boolean sliver debris
    sliver = BRepPrimAPI_MakeBox(gp_Pnt(20.05, 1.0, 1.0), 0.05, 0.05, 0.05).Solid()

    logs: list[str] = []
    merged, remaining = _connect_floating_islands(
        main_blk,
        [sub_asm, side_part, satellite, inv_box, sliver],
        max_gap_mm=3.0,
        logs=logs,
    )

    rep = validate_shape(merged)
    assert rep.solid_count == 1
    assert rep.shell_count == 1
    assert rep.is_watertight is True
    assert rep.is_valid is True
    # Only inv_box and sliver remain unbridged; all 3 real parts bridged across Waves 1 & 2
    assert len(remaining) == 2
    expected_min_vol = (20 * 20 * 20) + (10 * 16 * 16) + (6 * 10 * 10) + (6 * 12 * 12)
    assert rep.volume > expected_min_vol


def test_min_edge_length_chord_bound_handles_closed_circle_edge() -> None:
    """Chord-distance lower-bound pruning must still integrate closed periodic circle edges
    (whose endpoint chord distance is 0.0) and report the exact shortest positive length.
    """
    from OCP.BRepPrimAPI import BRepPrimAPI_MakeCylinder
    from OCP.gp import gp_Ax2, gp_Dir

    from simple_3d_step.core.shape_ops import min_non_degenerated_edge_length

    # Small cylinder radius=0.05 -> closed circle circumference = 2*pi*0.05 ~= 0.314159 mm,
    # while height (open seam edge) = 10.0 mm.
    cyl = BRepPrimAPI_MakeCylinder(
        gp_Ax2(gp_Pnt(0.0, 0.0, 0.0), gp_Dir(0.0, 0.0, 1.0)), 0.05, 10.0
    ).Solid()
    expected = 2.0 * math.pi * 0.05
    assert abs(min_non_degenerated_edge_length(cyl) - expected) < 1e-6

    m = _inspect_manifold_topology(cyl, tiny_threshold=0.5)
    assert abs(m.min_edge_len - expected) < 1e-6
    assert m.tiny_edge_count == 2  # top and bottom closed circle edges


def test_find_outer_touching_hole_faces_bbox_culling_exactness() -> None:
    """Bbox-culled _find_outer_touching_hole_faces detects tangent & near-tangent holes while
    ignoring well-separated interior holes.
    """
    from OCP.BRepAlgoAPI import BRepAlgoAPI_Cut
    from OCP.BRepPrimAPI import BRepPrimAPI_MakeCylinder
    from OCP.gp import gp_Ax2, gp_Dir

    from simple_3d_step.core.solidifier import _find_outer_touching_hole_faces

    # 1. Well-separated interior hole -> 0 touching faces
    blk = BRepPrimAPI_MakeBox(gp_Pnt(0.0, 0.0, 0.0), 20.0, 20.0, 5.0).Solid()
    hole_center = BRepPrimAPI_MakeCylinder(
        gp_Ax2(gp_Pnt(10.0, 10.0, -1.0), gp_Dir(0.0, 0.0, 1.0)), 3.0, 7.0
    ).Solid()
    clean_plate = _extract_solids(BRepAlgoAPI_Cut(blk, hole_center).Shape())[0]
    assert _find_outer_touching_hole_faces(clean_plate, dist_tol=1e-3) == []

    # 2. Near-tangent hole (5e-4 mm clearance from X=0 outer edge, no shared vertex) -> detected!
    hole_near = BRepPrimAPI_MakeCylinder(
        gp_Ax2(gp_Pnt(3.0 + 5e-4, 10.0, -1.0), gp_Dir(0.0, 0.0, 1.0)), 3.0, 7.0
    ).Solid()
    near_plate = _extract_solids(BRepAlgoAPI_Cut(blk, hole_near).Shape())[0]
    assert len(_find_outer_touching_hole_faces(near_plate, dist_tol=1e-3)) == 2


