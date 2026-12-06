"""Regression and correctness tests for refactored modules and performance fast paths."""

from __future__ import annotations

import math
from pathlib import Path

import numpy as np
import pytest
from OCP.BRepBuilderAPI import BRepBuilderAPI_MakeFace
from OCP.BRepCheck import BRepCheck_Analyzer
from OCP.BRepPrimAPI import BRepPrimAPI_MakeBox, BRepPrimAPI_MakeCylinder
from OCP.BRepTools import BRepTools
from OCP.gp import gp_Ax1, gp_Ax2, gp_Dir, gp_Pnt, gp_Trsf, gp_Vec
from OCP.Message import Message, Message_Gravity
from OCP.TopAbs import TopAbs_FACE
from OCP.TopExp import TopExp_Explorer
from OCP.TopLoc import TopLoc_Location

from simple_3d_step.config import AppConfig
from simple_3d_step.core.occt_compat import silence_occt_info_console, to_face
from simple_3d_step.core.pcb_analyzers import _cluster_flat_components
from simple_3d_step.core.pcb_simplifier import simplify_pcb_assembly
from simple_3d_step.core.shape_ops import (
    cached_centered_box_proto,
    cached_vertical_cylinder_proto,
    face_outer_wire_fast,
    min_non_degenerated_edge_length,
    shape_bbox,
)
from simple_3d_step.core.step_io import load_pcb_assembly, load_step_assembly, save_colored_assembly_to_step
from simple_3d_step.core.tessellation import build_subset_trimesh, tessellate_assembly
from simple_3d_step.models import PcbAssemblyModel, PcbComponentGroup, PcbSimplifyConfig, PcbSubBody
from tests.generate_sample_step import generate_open_cavity_box_step


def test_shape_ops_helpers_and_cache() -> None:
    box = BRepPrimAPI_MakeBox(gp_Pnt(0.0, 0.0, 0.0), 10.0, 4.0, 2.5).Shape()
    assert min_non_degenerated_edge_length(box) == pytest.approx(2.5, abs=1e-6)

    exp = TopExp_Explorer(box, TopAbs_FACE)
    while exp.More():
        face = to_face(exp.Current())
        fast_w = face_outer_wire_fast(face)
        std_w = BRepTools.OuterWire_s(face)
        assert fast_w is not None
        assert fast_w.IsSame(std_w)
        exp.Next()

    # Holed planar face (2 wires)
    outer = BRepPrimAPI_MakeBox(gp_Pnt(0.0, 0.0, 0.0), 10.0, 10.0, 1.0).Shape()
    hole = BRepPrimAPI_MakeCylinder(gp_Ax2(gp_Pnt(5.0, 5.0, -0.5), gp_Dir(0.0, 0.0, 1.0)), 1.5, 2.0).Shape()
    from OCP.BRepAlgoAPI import BRepAlgoAPI_Cut

    cut_shape = BRepAlgoAPI_Cut(outer, hole).Shape()
    exp2 = TopExp_Explorer(cut_shape, TopAbs_FACE)
    checked_multiwire = False
    while exp2.More():
        face = to_face(exp2.Current())
        fast_w = face_outer_wire_fast(face)
        std_w = BRepTools.OuterWire_s(face)
        assert fast_w is not None and fast_w.IsSame(std_w)
        checked_multiwire = True
        exp2.Next()
    assert checked_multiwire

    # Primitive prototype cache returns identical TShape for equal dimensions
    b1 = cached_centered_box_proto(2.0, 1.0, 0.8)
    b2 = cached_centered_box_proto(2.0, 1.0, 0.8)
    assert b1.IsSame(b2)
    c1 = cached_vertical_cylinder_proto(1.5, 4.0)
    c2 = cached_vertical_cylinder_proto(1.5, 4.0)
    assert c1.IsSame(c2)

    silence_occt_info_console()
    printers = Message.DefaultMessenger_s().Printers()
    for i in range(1, printers.Length() + 1):
        assert int(printers.Value(i).GetTraceLevel()) >= int(Message_Gravity.Message_Alarm)


def test_app_config_canonical_conversions() -> None:
    cfg = AppConfig(
        num_views=64,
        grid_resolution=160,
        min_visible_ratio_pct=1.25,
        enable_pass2_verify=False,
        core_bridge_gap_mm=4.0,
        pcb_min_board_hole_mm=1.2,
        pcb_min_color_brightness=0.18,
        step_schema="AP242",
    )
    vis = cfg.to_visibility_config(min_part_volume_mm3=5.0)
    assert vis.num_views == 64
    assert vis.grid_resolution == 160
    assert vis.min_visible_ratio == pytest.approx(0.0125)
    assert vis.enable_pass2_verify is False
    assert vis.min_part_volume_mm3 == pytest.approx(5.0)

    simp = cfg.to_simplify_config()
    assert simp.core_bridge_gap_mm == pytest.approx(4.0)
    assert simp.step_schema == "AP242"

    pcb = cfg.to_pcb_simplify_config()
    assert pcb.min_board_hole_mm == pytest.approx(1.2)
    assert pcb.min_color_brightness == pytest.approx(0.18)
    assert pcb.step_schema == "AP242"


def test_tessellation_subset_fast_paths(tmp_path: Path) -> None:
    step_path = generate_open_cavity_box_step(tmp_path / "open_box.step")
    asm = load_step_assembly(step_path)
    tess = tessellate_assembly(asm)

    # Full subset fast-path returns the shared assembly mesh object
    full_ids = [p.part_id for p in asm.parts]
    m_full = build_subset_trimesh(tess, full_ids)
    assert m_full is tess.mesh

    # Single-part O(1) slice path vs multi-part boolean mask path
    p0 = asm.parts[0].part_id
    m_single = build_subset_trimesh(tess, [p0])
    assert m_single is not None
    p0_start, p0_end = tess.part_tri_slices[p0]
    assert len(m_single.faces) == p0_end - p0_start

    if len(asm.parts) >= 2:
        p1 = asm.parts[1].part_id
        m_two = build_subset_trimesh(tess, [p0, p1])
        assert m_two is not None
        p1_start, p1_end = tess.part_tri_slices[p1]
        expected_faces = (p0_end - p0_start) + (p1_end - p1_start)
        assert len(m_two.faces) == expected_faces


def test_pcb_prototype_instance_reuse_preserves_rotation_and_names(tmp_path: Path) -> None:
    board_proto = BRepPrimAPI_MakeBox(gp_Pnt(-30.0, -20.0, 0.0), 60.0, 40.0, 1.6).Shape()
    smd_proto = BRepPrimAPI_MakeBox(gp_Pnt(-1.5, -0.75, 0.0), 3.0, 1.5, 0.8).Shape()

    board_body = PcbSubBody(
        name="Board",
        shape=board_proto,
        is_solid=True,
        face_count=6,
        volume=60.0 * 40.0 * 1.6,
        surface_area=2.0 * (60 * 40 + 60 * 1.6 + 40 * 1.6),
        bbox_min=np.array([-30.0, -20.0, 0.0]),
        bbox_max=np.array([30.0, 20.0, 1.6]),
        color=(0.0, 0.35, 0.12),
    )
    comps: list[PcbComponentGroup] = [
        PcbComponentGroup(
            comp_id=0,
            name="PCB_Board",
            assembly_path="TestPCB / PCB_Board",
            bodies=[board_body],
            ref_des="Board",
            leaf_name="",
        )
    ]

    placements = [
        ("C1", "C0603", -15.0, -5.0, 0.0),
        ("C2", "C0603", -5.0, -5.0, 90.0),
        ("C3", "C0603", 5.0, -5.0, 180.0),
        ("C4", "C0603", 15.0, -5.0, 270.0),
    ]
    for cid, (ref, leaf, x, y, ang_deg) in enumerate(placements, start=1):
        trsf = gp_Trsf()
        t_rot = gp_Trsf()
        if abs(ang_deg) > 1e-6:
            t_rot.SetRotation(gp_Ax1(gp_Pnt(0.0, 0.0, 0.0), gp_Dir(0.0, 0.0, 1.0)), math.radians(ang_deg))
        trsf.SetTranslation(gp_Vec(x, y, 1.6))
        trsf.Multiply(t_rot)
        placed = smd_proto.Located(TopLoc_Location(trsf))
        bmin, bmax = shape_bbox(placed)
        body = PcbSubBody(
            name=f"{ref}_{leaf}",
            shape=placed,
            is_solid=True,
            face_count=6,
            volume=3.0 * 1.5 * 0.8,
            surface_area=2.0 * (3.0 * 1.5 + 3.0 * 0.8 + 1.5 * 0.8),
            bbox_min=bmin,
            bbox_max=bmax,
            color=(0.65, 0.45, 0.25),
        )
        comps.append(
            PcbComponentGroup(
                comp_id=cid,
                name=f"{ref}_{leaf}",
                assembly_path=f"TestPCB / {ref}_{leaf}",
                bodies=[body],
                ref_des=ref,
                leaf_name=leaf,
                rotation_xy_deg=ang_deg,
            )
        )

    asm = PcbAssemblyModel(
        source_path=tmp_path / "rot_array.step",
        root_name="TestPCB",
        components=comps,
        unit="MM",
        bbox_min=np.array([-30.0, -20.0, 0.0]),
        bbox_max=np.array([30.0, 20.0, 2.4]),
    )
    res = simplify_pcb_assembly(asm, PcbSimplifyConfig(preserve_simple_max_faces=0))
    assert len(res.parts) == 5

    out_step = save_colored_assembly_to_step(res.parts, tmp_path / "rot_array_out.step", root_name="TestPCB")
    reloaded = load_pcb_assembly(out_step)
    names = {c.name for c in reloaded.components}
    assert names == {"PCB_Board", "C1_C0603", "C2_C0603", "C3_C0603", "C4_C0603"}

    by_name = {c.name: c for c in reloaded.components}
    for ref, _leaf, x, y, ang_deg in placements:
        comp = by_name[f"{ref}_C0603"]
        assert BRepCheck_Analyzer(comp.bodies[0].shape).IsValid()
        bmin, bmax = comp.bbox_min, comp.bbox_max
        sz = bmax - bmin
        expected_w, expected_d = (1.5, 3.0) if int(round(ang_deg)) in (90, 270) else (3.0, 1.5)
        assert sz[0] == pytest.approx(expected_w, abs=1e-2)
        assert sz[1] == pytest.approx(expected_d, abs=1e-2)
        assert 0.5 * (bmin[0] + bmax[0]) == pytest.approx(x, abs=1e-2)
        assert 0.5 * (bmin[1] + bmax[1]) == pytest.approx(y, abs=1e-2)


def test_cluster_flat_components_sweep_and_prune() -> None:
    def _make_comp(cid: int, x0: float, y0: float, x1: float, y1: float) -> PcbComponentGroup:
        sh = BRepPrimAPI_MakeBox(gp_Pnt(x0, y0, 1.6), x1 - x0, y1 - y0, 1.0).Shape()
        b = PcbSubBody(
            name=f"B{cid}",
            shape=sh,
            is_solid=True,
            face_count=6,
            volume=(x1 - x0) * (y1 - y0),
            surface_area=1.0,
            bbox_min=np.array([x0, y0, 1.6]),
            bbox_max=np.array([x1, y1, 2.6]),
        )
        return PcbComponentGroup(comp_id=cid, name=f"C{cid}", assembly_path=f"C{cid}", bodies=[b])

    # Cluster 1: C1 and C2 overlap within 0.25 mm gap, C3 bridges to C2
    # Cluster 2: C4 isolated
    comps = [
        _make_comp(0, 0.0, 0.0, 2.0, 2.0),
        _make_comp(1, 2.1, 0.0, 4.0, 2.0),
        _make_comp(2, 4.2, 0.5, 6.0, 2.5),
        _make_comp(3, 20.0, 20.0, 22.0, 22.0),
    ]
    clustered = _cluster_flat_components(comps, board_indices=set(), gap_mm=0.25)
    body_counts = sorted(len(c.bodies) for c in clustered)
    assert body_counts == [1, 3]
