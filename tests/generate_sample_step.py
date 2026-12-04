"""Synthetic STEP assembly generator for automated testing of visibility & solidification."""

from __future__ import annotations

from pathlib import Path

from OCP.BRepAlgoAPI import BRepAlgoAPI_Cut
from OCP.BRepBuilderAPI import BRepBuilderAPI_Transform
from OCP.BRepPrimAPI import BRepPrimAPI_MakeBox, BRepPrimAPI_MakeCylinder
from OCP.gp import gp_Ax2, gp_Dir, gp_Pnt, gp_Trsf, gp_Vec
from OCP.IFSelect import IFSelect_RetDone
from OCP.STEPCAFControl import STEPCAFControl_Writer
from OCP.STEPControl import STEPControl_AsIs
from OCP.TCollection import TCollection_ExtendedString
from OCP.TDataStd import TDataStd_Name
from OCP.TDocStd import TDocStd_Document
from OCP.TopoDS import TopoDS_Shape
from OCP.XCAFApp import XCAFApp_Application
from OCP.XCAFDoc import XCAFDoc_DocumentTool


def _translate(shape: TopoDS_Shape, dx: float, dy: float, dz: float) -> TopoDS_Shape:
    trsf = gp_Trsf()
    trsf.SetTranslation(gp_Vec(dx, dy, dz))
    return BRepBuilderAPI_Transform(shape, trsf, True).Shape()


def _write_named_assembly(named_shapes: list[tuple[str, TopoDS_Shape]], out_path: Path) -> Path:
    """Write a multi-part STEP assembly with preserved XCAF part names."""
    app = XCAFApp_Application.GetApplication_s()
    doc = TDocStd_Document(TCollection_ExtendedString("MDTV-XCAF"))
    app.InitDocument(doc)

    shape_tool = XCAFDoc_DocumentTool.ShapeTool_s(doc.Main())
    root = shape_tool.NewShape()
    TDataStd_Name.Set_s(root, TCollection_ExtendedString(out_path.stem))

    for name, shape in named_shapes:
        part_label = shape_tool.AddShape(shape, False)
        TDataStd_Name.Set_s(part_label, TCollection_ExtendedString(name))
        comp_label = shape_tool.AddComponent(root, part_label, shape.Location())
        TDataStd_Name.Set_s(comp_label, TCollection_ExtendedString(name))

    shape_tool.UpdateAssemblies()

    writer = STEPCAFControl_Writer()
    writer.SetNameMode(True)
    writer.Transfer(doc, STEPControl_AsIs)
    out_path.parent.mkdir(parents=True, exist_ok=True)
    status = writer.Write(str(out_path))
    if status != IFSelect_RetDone:
        raise RuntimeError(f"Failed to write synthetic STEP: {out_path}")
    return out_path


def generate_closed_enclosure_step(out_path: Path) -> Path:
    """Scenario A: Multi-part closed cylindrical housing (3 external + 3 internal parts).

    Outer envelope: Cylinder R=50, H=100 (Z=0..100). Expected filled volume = pi * 50^2 * 100 ≈ 785,398.16
    """
    # Hollow cylinder wall (Z=10..90, R_out=50, R_in=40)
    outer_wall = BRepPrimAPI_MakeCylinder(gp_Ax2(gp_Pnt(0, 0, 10), gp_Dir(0, 0, 1)), 50.0, 80.0).Shape()
    inner_bore = BRepPrimAPI_MakeCylinder(gp_Ax2(gp_Pnt(0, 0, 10), gp_Dir(0, 0, 1)), 40.0, 80.0).Shape()
    housing = BRepAlgoAPI_Cut(outer_wall, inner_bore).Shape()

    # Bottom cap (Z=0..10, R=50) & Top cap (Z=90..100, R=50)
    bottom_cap = BRepPrimAPI_MakeCylinder(gp_Ax2(gp_Pnt(0, 0, 0), gp_Dir(0, 0, 1)), 50.0, 10.0).Shape()
    top_cap = BRepPrimAPI_MakeCylinder(gp_Ax2(gp_Pnt(0, 0, 90), gp_Dir(0, 0, 1)), 50.0, 10.0).Shape()

    # 3 completely hidden internal parts inside Z=15..85, R<35
    rotor_shaft = BRepPrimAPI_MakeCylinder(gp_Ax2(gp_Pnt(0, 0, 20), gp_Dir(0, 0, 1)), 10.0, 60.0).Shape()
    inner_gear = BRepPrimAPI_MakeCylinder(gp_Ax2(gp_Pnt(0, 0, 35), gp_Dir(0, 0, 1)), 28.0, 20.0).Shape()
    inner_pcb = _translate(BRepPrimAPI_MakeBox(24.0, 24.0, 5.0).Shape(), -12.0, -12.0, 70.0)

    return _write_named_assembly(
        [
            ("EXT_HOUSING", housing),
            ("EXT_BOTTOM_CAP", bottom_cap),
            ("EXT_TOP_CAP", top_cap),
            ("INT_ROTOR_SHAFT", rotor_shaft),
            ("INT_GEAR", inner_gear),
            ("INT_PCB", inner_pcb),
        ],
        out_path,
    )


def generate_holed_box_step(out_path: Path) -> Path:
    """Scenario B: Hollow box 100x100x100 with a 6mm top hole + hidden internal block.

    Expected outer filled volume = 100 * 100 * 100 = 1,000,000.
    """
    outer_box = BRepPrimAPI_MakeBox(100.0, 100.0, 100.0).Shape()
    inner_void = _translate(BRepPrimAPI_MakeBox(80.0, 80.0, 80.0).Shape(), 10.0, 10.0, 10.0)
    hollow = BRepAlgoAPI_Cut(outer_box, inner_void).Shape()

    # 6mm diameter through-hole on top face connecting to internal cavity
    hole_cyl = BRepPrimAPI_MakeCylinder(gp_Ax2(gp_Pnt(50, 50, 85), gp_Dir(0, 0, 1)), 3.0, 20.0).Shape()
    holed_housing = BRepAlgoAPI_Cut(hollow, hole_cyl).Shape()

    # Small external boss on the side (must NOT be deleted!)
    ext_boss = _translate(BRepPrimAPI_MakeBox(10.0, 10.0, 10.0).Shape(), 100.0, 45.0, 45.0)

    # Internal hidden core
    int_core = _translate(BRepPrimAPI_MakeBox(40.0, 40.0, 40.0).Shape(), 30.0, 30.0, 20.0)

    return _write_named_assembly(
        [
            ("EXT_HOLED_HOUSING", holed_housing),
            ("EXT_SIDE_BOSS", ext_boss),
            ("INT_CORE", int_core),
        ],
        out_path,
    )


def generate_open_cavity_box_step(out_path: Path) -> Path:
    """Scenario C: Hollow box 100x100x100 with a 30x30 open window + internal block."""
    outer_box = BRepPrimAPI_MakeBox(100.0, 100.0, 100.0).Shape()
    inner_void = _translate(BRepPrimAPI_MakeBox(80.0, 80.0, 80.0).Shape(), 10.0, 10.0, 10.0)
    hollow = BRepAlgoAPI_Cut(outer_box, inner_void).Shape()
    # 30x30 window on +Z top face
    window = _translate(BRepPrimAPI_MakeBox(30.0, 30.0, 20.0).Shape(), 35.0, 35.0, 85.0)
    open_housing = BRepAlgoAPI_Cut(hollow, window).Shape()

    # Internal block tucked off to the side inside the cavity
    int_block = _translate(BRepPrimAPI_MakeBox(20.0, 20.0, 20.0).Shape(), 12.0, 12.0, 12.0)

    return _write_named_assembly(
        [
            ("EXT_OPEN_HOUSING", open_housing),
            ("INT_SIDE_BLOCK", int_block),
        ],
        out_path,
    )


def generate_hollow_shaft_reducer_step(out_path: Path) -> Path:
    """Scenario D: Compact hollow-shaft reducer assembly testing all exterior-preservation invariants.

    Features:
      - Outer cylindrical housing (R=40, Z=0..40) with internal annular gearbox cavity (R=28, Z=8..32).
      - 8x axial blind screw holes (D=3.4 mm, depth=10 mm) on top face Z=40 at bolt radius R=34.
      - 8x circumferential radial screw holes (D=2.6 mm, depth=6 mm) around perimeter at Z=20.
      - Top & bottom annular recesses around the central shaft (R=6..11, Z=0..6 and Z=34..40).
      - Two-piece central hollow shaft (R_out=6.0) with a 0.8 mm internal running clearance at Z=19.6..20.4:
        upper sleeve (Z=20.4..42, inner bore D=6.0 mm) + lower sleeve (Z=-2..19.6, inner bore D=3.6 mm).
      - Hidden internal gear ring inside the annular chamber (R=10..24, Z=14..26).
    """
    import math

    # Outer cylindrical housing (R=40, Z=0..40) with internal chamber (R=28, Z=8..32)
    outer = BRepPrimAPI_MakeCylinder(gp_Ax2(gp_Pnt(0, 0, 0), gp_Dir(0, 0, 1)), 40.0, 40.0).Shape()
    chamber = BRepPrimAPI_MakeCylinder(gp_Ax2(gp_Pnt(0, 0, 8.0), gp_Dir(0, 0, 1)), 28.0, 24.0).Shape()
    housing = BRepAlgoAPI_Cut(outer, chamber).Shape()

    # Central through opening in top & bottom walls for the shaft + exterior bearing recesses
    shaft_open = BRepPrimAPI_MakeCylinder(gp_Ax2(gp_Pnt(0, 0, -1.0), gp_Dir(0, 0, 1)), 6.0, 42.0).Shape()
    housing = BRepAlgoAPI_Cut(housing, shaft_open).Shape()
    top_recess = BRepPrimAPI_MakeCylinder(gp_Ax2(gp_Pnt(0, 0, 34.0), gp_Dir(0, 0, 1)), 11.0, 7.0).Shape()
    bot_recess = BRepPrimAPI_MakeCylinder(gp_Ax2(gp_Pnt(0, 0, -1.0), gp_Dir(0, 0, 1)), 11.0, 7.0).Shape()
    housing = BRepAlgoAPI_Cut(BRepAlgoAPI_Cut(housing, top_recess).Shape(), bot_recess).Shape()

    # 8x axial blind screw holes on top face (D=3.4 mm, depth=10 mm: Z=30..40) at R=34
    for k in range(8):
        ang = math.radians(k * 45.0 + 22.5)
        hx, hy = 34.0 * math.cos(ang), 34.0 * math.sin(ang)
        h_cyl = BRepPrimAPI_MakeCylinder(gp_Ax2(gp_Pnt(hx, hy, 30.0), gp_Dir(0, 0, 1)), 1.7, 11.0).Shape()
        housing = BRepAlgoAPI_Cut(housing, h_cyl).Shape()

    # 8x circumferential radial screw holes at Z=20 (D=2.6 mm, depth=6 mm: R=34..40)
    for k in range(8):
        ang = math.radians(k * 45.0)
        dx, dy = math.cos(ang), math.sin(ang)
        r_cyl = BRepPrimAPI_MakeCylinder(
            gp_Ax2(gp_Pnt(34.0 * dx, 34.0 * dy, 20.0), gp_Dir(dx, dy, 0.0)),
            1.3,
            8.0,
        ).Shape()
        housing = BRepAlgoAPI_Cut(housing, r_cyl).Shape()

    # Upper hollow shaft sleeve (R_out=6.0, R_in=3.0, Z=20.4..42.0)
    up_out = BRepPrimAPI_MakeCylinder(gp_Ax2(gp_Pnt(0, 0, 20.4), gp_Dir(0, 0, 1)), 6.0, 21.6).Shape()
    up_in = BRepPrimAPI_MakeCylinder(gp_Ax2(gp_Pnt(0, 0, 20.0), gp_Dir(0, 0, 1)), 3.0, 22.5).Shape()
    upper_shaft = BRepAlgoAPI_Cut(up_out, up_in).Shape()

    # Lower hollow shaft sleeve (R_out=6.0, R_in=1.8, Z=-2.0..19.6) — 0.8 mm running gap at Z=19.6..20.4
    lo_out = BRepPrimAPI_MakeCylinder(gp_Ax2(gp_Pnt(0, 0, -2.0), gp_Dir(0, 0, 1)), 6.0, 21.6).Shape()
    lo_in = BRepPrimAPI_MakeCylinder(gp_Ax2(gp_Pnt(0, 0, -2.5), gp_Dir(0, 0, 1)), 1.8, 22.5).Shape()
    lower_shaft = BRepAlgoAPI_Cut(lo_out, lo_in).Shape()

    # Hidden internal gear ring inside chamber (should be dropped by visibility analysis)
    g_out = BRepPrimAPI_MakeCylinder(gp_Ax2(gp_Pnt(0, 0, 14.0), gp_Dir(0, 0, 1)), 24.0, 12.0).Shape()
    g_in = BRepPrimAPI_MakeCylinder(gp_Ax2(gp_Pnt(0, 0, 13.5), gp_Dir(0, 0, 1)), 10.0, 13.0).Shape()
    inner_gear = BRepAlgoAPI_Cut(g_out, g_in).Shape()

    return _write_named_assembly(
        [
            ("EXT_HOUSING", housing),
            ("EXT_UPPER_HOLLOW_SHAFT", upper_shaft),
            ("EXT_LOWER_HOLLOW_SHAFT", lower_shaft),
            ("INT_GEAR_RING", inner_gear),
        ],
        out_path,
    )
