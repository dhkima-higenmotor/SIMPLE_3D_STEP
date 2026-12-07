"""B-Rep geometric and topological validation for simplified STEP shapes."""

from __future__ import annotations

from typing import Optional

from OCP.BRepAdaptor import BRepAdaptor_Surface
from OCP.BRepCheck import BRepCheck_Analyzer
from OCP.GeomAbs import (
    GeomAbs_BSplineSurface,
    GeomAbs_Cone,
    GeomAbs_Cylinder,
    GeomAbs_Plane,
    GeomAbs_Sphere,
    GeomAbs_Torus,
)
from OCP.ShapeAnalysis import ShapeAnalysis_FreeBounds
from OCP.TopAbs import TopAbs_EDGE, TopAbs_FACE, TopAbs_SHELL, TopAbs_SOLID
from OCP.TopExp import TopExp_Explorer
from OCP.TopoDS import TopoDS_Shape

from simple_3d_step.core.occt_compat import make_brep_check_analyzer, to_face
from simple_3d_step.core.shape_ops import (
    count_subshapes,
    shape_bbox,
    shape_signed_volume,
    shape_surface_area,
)
from simple_3d_step.models import ValidationReport


_SURFACE_NAMES = {
    GeomAbs_Plane: "Plane",
    GeomAbs_Cylinder: "Cylinder",
    GeomAbs_Cone: "Cone",
    GeomAbs_Sphere: "Sphere",
    GeomAbs_Torus: "Torus",
    GeomAbs_BSplineSurface: "BSpline",
}


def validate_shape_with_analyzer(
    shape: TopoDS_Shape,
    *,
    compute_surface_area: bool = True,
) -> tuple[ValidationReport, Optional[BRepCheck_Analyzer]]:
    """Inspect a TopoDS_Shape and also return its ``BRepCheck_Analyzer`` for reuse."""
    warnings: list[str] = []

    if shape is None or shape.IsNull():
        return (
            ValidationReport(
                is_valid=False,
                solid_count=0,
                shell_count=0,
                face_count=0,
                free_edge_count=0,
                is_watertight=False,
                volume=0.0,
                surface_area=0.0,
                bbox_size=(0.0, 0.0, 0.0),
                warnings=["Resulting shape is empty."],
            ),
            None,
        )

    solid_count = count_subshapes(shape, TopAbs_SOLID)
    shell_count = count_subshapes(shape, TopAbs_SHELL)

    face_count = 0
    face_types: dict[str, int] = {}
    exp_f = TopExp_Explorer(shape, TopAbs_FACE)
    while exp_f.More():
        face_count += 1
        try:
            stype = BRepAdaptor_Surface(to_face(exp_f.Current()), False).GetType()
            label = _SURFACE_NAMES.get(stype, "Other")
            face_types[label] = face_types.get(label, 0) + 1
        except Exception:
            pass
        exp_f.Next()

    # Free edges check (0 free edges => watertight closed boundary)
    free_edge_count = 0
    try:
        fb = ShapeAnalysis_FreeBounds(shape)
        for compound in (fb.GetClosedWires(), fb.GetOpenWires()):
            if not compound.IsNull():
                free_edge_count += count_subshapes(compound, TopAbs_EDGE)
    except Exception as exc:
        warnings.append(f"Free-edge check warning: {exc}")

    volume = shape_signed_volume(shape)
    surface_area = shape_surface_area(shape) if compute_surface_area else 0.0
    bmin, bmax = shape_bbox(shape)
    sz = bmax - bmin
    bbox_size = (float(sz[0]), float(sz[1]), float(sz[2]))

    analyzer = make_brep_check_analyzer(shape, geom_controls=True, parallel=True)
    brep_valid = bool(analyzer.IsValid())

    if solid_count == 0:
        warnings.append("No solid created (shape is a shell/surface).")
    elif solid_count > 1:
        warnings.append(f"Found {solid_count} separate solids instead of a single body.")

    if solid_count == 1 and shell_count > 1:
        warnings.append(
            f"{shell_count - 1} unremoved internal void shell(s) remain inside the solid."
        )

    if free_edge_count > 0:
        warnings.append(f"Detected {free_edge_count} open free edge(s) (non-watertight).")

    if volume <= 0.0:
        warnings.append(f"Volume is non-positive ({volume:.3f}); orientation may be inverted.")

    if not brep_valid:
        warnings.append("BRepCheck_Analyzer reported topological validity warnings.")

    is_watertight = solid_count >= 1 and free_edge_count == 0 and volume > 0.0

    report = ValidationReport(
        is_valid=brep_valid and solid_count == 1 and shell_count == 1 and is_watertight,
        solid_count=solid_count,
        shell_count=shell_count,
        face_count=face_count,
        free_edge_count=free_edge_count,
        is_watertight=is_watertight,
        volume=abs(volume),
        surface_area=surface_area,
        bbox_size=bbox_size,
        face_types=face_types,
        warnings=warnings,
    )
    return report, analyzer


def validate_shape(shape: TopoDS_Shape) -> ValidationReport:
    """Inspect a TopoDS_Shape and report single-solid / watertight / surface-type metrics."""
    report, _ = validate_shape_with_analyzer(shape)
    return report
