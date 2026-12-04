"""Automated tests for 2-Pass Embree visibility-based internal part detection."""

from __future__ import annotations

from pathlib import Path

from simple_3d_step.core.step_io import load_step_assembly
from simple_3d_step.core.visibility import analyze_visibility
from simple_3d_step.models import PartStatus, VisibilityConfig
from tests.generate_sample_step import (
    generate_closed_enclosure_step,
    generate_holed_box_step,
)


def test_closed_enclosure_visibility(tmp_path: Path) -> None:
    step_file = generate_closed_enclosure_step(tmp_path / "closed_enclosure.step")
    asm = load_step_assembly(step_file)
    assert len(asm.parts) == 6

    cfg = VisibilityConfig(num_views=42, grid_resolution=120, min_visible_ratio=0.005)
    vis = analyze_visibility(asm, cfg)

    assert vis.external_count == 3
    assert vis.internal_count == 3

    by_name = {p.name: p for p in asm.parts}
    for ext_name in ("EXT_HOUSING", "EXT_BOTTOM_CAP", "EXT_TOP_CAP"):
        assert by_name[ext_name].auto_status == PartStatus.EXTERNAL
        assert by_name[ext_name].keep is True

    for int_name in ("INT_ROTOR_SHAFT", "INT_GEAR", "INT_PCB"):
        assert by_name[int_name].auto_status == PartStatus.INTERNAL
        assert by_name[int_name].keep is False
        assert by_name[int_name].visibility_score == 0.0


def test_holed_box_visibility_filters_peeking_internal_part(tmp_path: Path) -> None:
    step_file = generate_holed_box_step(tmp_path / "holed_box.step")
    asm = load_step_assembly(step_file)
    assert len(asm.parts) == 3

    cfg = VisibilityConfig(num_views=42, grid_resolution=128, min_visible_ratio=0.01)
    vis = analyze_visibility(asm, cfg)

    by_name = {p.name: p for p in asm.parts}
    assert by_name["EXT_HOLED_HOUSING"].keep is True
    assert by_name["EXT_SIDE_BOSS"].keep is True
    assert by_name["INT_CORE"].keep is False
    assert vis.external_count == 2
    assert vis.internal_count == 1


def test_strong_direct_exposure_preserves_recessed_carrier_pcb(tmp_path: Path) -> None:
    """Large carrier PCB with directly exposed edge (>=12 mm^2 & >=500 Pass-1 hits) stays kept even when ratio < min_visible_ratio."""
    from OCP.BRepAlgoAPI import BRepAlgoAPI_Cut
    from OCP.BRepPrimAPI import BRepPrimAPI_MakeBox
    from OCP.gp import gp_Pnt

    from tests.generate_sample_step import _write_named_assembly

    # Outer hollow enclosure 100x100x60 with a wide front connector window on Y=0 (X in [25, 75], Z in [22, 38])
    outer = BRepPrimAPI_MakeBox(gp_Pnt(0.0, 0.0, 0.0), gp_Pnt(100.0, 100.0, 60.0)).Solid()
    cavity = BRepPrimAPI_MakeBox(gp_Pnt(4.0, 4.0, 4.0), gp_Pnt(96.0, 96.0, 56.0)).Solid()
    window = BRepPrimAPI_MakeBox(gp_Pnt(25.0, -2.0, 22.0), gp_Pnt(75.0, 10.0, 38.0)).Solid()
    housing = BRepAlgoAPI_Cut(BRepAlgoAPI_Cut(outer, cavity).Shape(), window).Shape()

    # Large recessed carrier PCB (80x80x2 mm -> total surface ~13,440 mm^2) whose front edge (50x2 = 100 mm^2)
    # is directly visible through the front window (~0.74% area ratio, below min_visible_ratio=0.02,
    # yet strongly exposed directly from outside -> must be preserved!).
    pcb = BRepPrimAPI_MakeBox(gp_Pnt(10.0, 5.0, 29.0), gp_Pnt(90.0, 85.0, 31.0)).Solid()

    # Truly buried internal block behind the PCB far from the window -> must remain dropped
    buried = BRepPrimAPI_MakeBox(gp_Pnt(30.0, 50.0, 8.0), gp_Pnt(70.0, 85.0, 20.0)).Solid()

    step_file = _write_named_assembly(
        [
            ("EXT_HOUSING", housing),
            ("CARRIER_PCB", pcb),
            ("INT_BURIED", buried),
        ],
        tmp_path / "recessed_pcb.step",
    )

    asm = load_step_assembly(step_file)
    cfg = VisibilityConfig(num_views=42, grid_resolution=160, min_visible_ratio=0.02)
    analyze_visibility(asm, cfg)

    by_name = {p.name: p for p in asm.parts}
    assert by_name["EXT_HOUSING"].keep is True
    assert by_name["CARRIER_PCB"].keep is True
    assert by_name["INT_BURIED"].keep is False

