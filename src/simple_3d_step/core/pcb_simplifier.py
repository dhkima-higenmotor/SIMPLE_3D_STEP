"""Altium PCB STEP Simplification Engine — Per-Component Single-Solid Reduction.

Unlike the mechanical enclosure pipeline (which drops internal parts and fuses everything
into one body), PCB Mode skips internal-part visibility culling and simplifies every
mounted PCB component into its own lightweight, watertight single solid while preserving:
  - PCB board substrate outline and mounting holes (>= min_board_hole_mm)
  - Cylindrical geometry (electrolytic capacitors, radial cans, round inductors) as cylinders
    (fusing a simple square base box when an SMD can sits on a noticeably wider base flange)
  - IC chips & connectors: main body + heatsink/tab + grouped lead/pin bank boxes fused into 1 solid
  - Removal of tiny engraved/embossed text & logo features
  - Original main-body representative RGB color per component
  - Optional Altium IDF (.bdf/.ldf) supplementation of STEP-missing components as boxes
"""

from __future__ import annotations

import math
import time
from typing import Any, Optional

import numpy as np
from OCP.BRepAdaptor import BRepAdaptor_Surface
from OCP.BRepAlgoAPI import BRepAlgoAPI_Cut, BRepAlgoAPI_Defeaturing
from OCP.BRepBuilderAPI import BRepBuilderAPI_MakeFace, BRepBuilderAPI_MakePolygon
from OCP.BRepCheck import BRepCheck_Analyzer
from OCP.BRepPrimAPI import BRepPrimAPI_MakeCylinder, BRepPrimAPI_MakePrism
from OCP.GeomAbs import GeomAbs_Cylinder
from OCP.gp import gp_Ax1, gp_Ax2, gp_Dir, gp_Pnt, gp_Trsf, gp_Vec
from OCP.ShapeUpgrade import ShapeUpgrade_UnifySameDomain
from OCP.TopAbs import TopAbs_FACE, TopAbs_SOLID
from OCP.TopExp import TopExp_Explorer
from OCP.TopLoc import TopLoc_Location
from OCP.TopoDS import TopoDS_Shape

from simple_3d_step.core.idf_parser import (
    IdfAlignment,
    IdfBoardData,
    StepComponentFootprint,
    build_idf_board_shape,
    build_idf_components,
    supplement_missing_idf_parts,
)
from simple_3d_step.core.occt_compat import (
    ShapeIndexedMap,
    ensure_occt_parallelism_enabled,
    to_face,
)
from simple_3d_step.core.pcb_analyzers import (
    _DEFAULT_BOARD_COLOR,
    _DEFAULT_BODY_COLOR,
    _analyze_cylinder_candidate,
    _bodies_have_significant_hole,
    _cluster_flat_components,
    _collect_coaxial_cylinders,
    _collect_shape_points,
    _count_freeform_faces,
    _detect_board_artwork_indices,
    _detect_board_indices,
    _detect_heatsink_indices,
    _detect_hex_prism,
    _dominant_vertical_wall_angle_rad,
    _ensure_min_brightness,
    _extract_representative_color,
    _filter_text_bodies,
    _fuse_primitives_to_single_solid,
    _is_cylinder_face_concave,
    _make_local_box,
    _min_area_rect_2d,
    _split_1d_clusters,
    _world_to_local_bbox,
)
from simple_3d_step.core.shape_ops import (
    cached_centered_box_proto,
    cached_vertical_cylinder_proto,
    count_subshapes as _count_subshapes,
    shape_bbox as _shape_bbox,
    shape_volume as _shape_volume,
)
from simple_3d_step.models import (
    CancelCheck,
    PcbAssemblyModel,
    PcbComponentGroup,
    PcbSimplifiedPart,
    PcbSimplifyConfig,
    PcbSimplifyResult,
    PcbSubBody,
    ProgressCallback,
    RGBColor,
)

__all__ = [
    "_ensure_min_brightness",
    "_is_cylinder_face_concave",
    "_shape_volume",
    "simplify_pcb_component",
    "simplify_pcb_assembly",
    "simplify_pcb_from_idf",
]


# ---------------------------------------------------------------------------
# PCB Board & Heatsink Cleanup
# ---------------------------------------------------------------------------

def _simplify_board_component(
    comp: PcbComponentGroup,
    cfg: PcbSimplifyConfig,
) -> PcbSimplifiedPart:
    """Clean PCB board substrate: only apply hole deletion (< min_board_hole_mm), preserve all other geometry."""
    main_body = max(comp.bodies, key=lambda b: (b.volume, b.surface_area))
    board_color = _extract_representative_color(
        [main_body],
        default_color=_DEFAULT_BOARD_COLOR,
        min_brightness=cfg.min_color_brightness,
    )
    shape = main_body.shape
    orig_faces = comp.total_faces
    orig_vol = max(main_body.volume, 1e-6)

    thin_axis = int(np.argmin(main_body.bbox_size))
    u_axis, v_axis = ((1, 2), (2, 0), (0, 1))[thin_axis]

    if cfg.keep_board_holes and cfg.min_board_hole_mm > 0.0:
        min_dia = float(cfg.min_board_hole_mm)
        small_hole_faces: list[TopoDS_Shape] = []
        exp = TopExp_Explorer(shape, TopAbs_FACE)
        while exp.More():
            face = to_face(exp.Current())
            try:
                surf = BRepAdaptor_Surface(face, False)
                if surf.GetType() == GeomAbs_Cylinder:
                    cyl = surf.Cylinder()
                    axis_dir = cyl.Axis().Direction()
                    dir_comp = abs((float(axis_dir.X()), float(axis_dir.Y()), float(axis_dir.Z()))[thin_axis])
                    if dir_comp > 0.95:
                        dia = 2.0 * float(cyl.Radius())
                        if 0.0 < dia < min_dia:
                            fmin, fmax = _shape_bbox(face)
                            margin = 0.2
                            if (
                                fmin[u_axis] > main_body.bbox_min[u_axis] + margin
                                and fmax[u_axis] < main_body.bbox_max[u_axis] - margin
                                and fmin[v_axis] > main_body.bbox_min[v_axis] + margin
                                and fmax[v_axis] < main_body.bbox_max[v_axis] - margin
                            ):
                                small_hole_faces.append(face)
            except Exception:
                pass
            exp.Next()

        if small_hole_faces:
            try:
                defeat = BRepAlgoAPI_Defeaturing()
                defeat.SetRunParallel(True)
                defeat.SetShape(shape)
                for f in small_hole_faces:
                    defeat.AddFaceToRemove(f)
                defeat.Build()
                if defeat.IsDone():
                    cand = defeat.Shape()
                    if (
                        not cand.IsNull()
                        and _count_subshapes(cand, TopAbs_SOLID) == 1
                        and _shape_volume(cand) >= orig_vol * 0.98
                    ):
                        shape = cand
            except Exception:
                pass

    try:
        unify = ShapeUpgrade_UnifySameDomain(shape, True, True, False)
        unify.Build()
        unified = unify.Shape()
        if (
            not unified.IsNull()
            and _count_subshapes(unified, TopAbs_SOLID) == 1
            and _shape_volume(unified) >= orig_vol * 0.98
        ):
            shape = unified
    except Exception:
        pass

    return PcbSimplifiedPart(
        name=comp.name or "PCB_Board",
        shape=shape,
        color=board_color,
        category="board",
        ref_des=comp.ref_des or "Board",
        leaf_name=comp.leaf_name or "",
        original_bodies=len(comp.bodies),
        original_faces=orig_faces,
        simplified_faces=_count_subshapes(shape, TopAbs_FACE),
        solid_count=max(1, _count_subshapes(shape, TopAbs_SOLID)),
    )


def _simplify_heatsink_component(
    comp: PcbComponentGroup,
    cfg: PcbSimplifyConfig,
) -> PcbSimplifiedPart:
    """Preserve heatsink / thermal spreader original geometry intact (no hole deletion or boxing)."""
    bodies = list(comp.bodies)
    main_body = max(bodies, key=lambda b: (b.volume, b.surface_area))
    hs_color = (
        _extract_representative_color(
            bodies,
            default_color=(0.60, 0.62, 0.65),
            min_brightness=cfg.min_color_brightness,
        )
        if cfg.preserve_colors
        else None
    )
    orig_vol = max(main_body.volume, 1e-6)

    if len(bodies) == 1:
        shape = main_body.shape
        try:
            unify = ShapeUpgrade_UnifySameDomain(shape, True, True, False)
            unify.Build()
            unified = unify.Shape()
            if (
                not unified.IsNull()
                and _count_subshapes(unified, TopAbs_SOLID) == 1
                and BRepCheck_Analyzer(unified).IsValid()
            ):
                u_vol = _shape_volume(unified)
                if 0.99 * orig_vol <= u_vol <= 1.01 * orig_vol:
                    shape = unified
        except Exception:
            pass
    else:
        fused = _fuse_primitives_to_single_solid(
            [b.shape for b in bodies],
            fuzzy_values=(0.0, 1e-3, 5e-3, 2e-2),
        )
        if fused is not None and BRepCheck_Analyzer(fused).IsValid():
            shape = fused
        else:
            shape = main_body.shape

    return PcbSimplifiedPart(
        name=comp.name or "Heatsink",
        shape=shape,
        color=hs_color,
        category="heatsink",
        ref_des=comp.ref_des,
        leaf_name=comp.leaf_name,
        original_bodies=len(comp.bodies),
        original_faces=comp.total_faces,
        simplified_faces=_count_subshapes(shape, TopAbs_FACE),
        solid_count=max(1, _count_subshapes(shape, TopAbs_SOLID)),
    )


# ---------------------------------------------------------------------------
# Per-Component Simplifiers (Preserved, Hex Post, Cylinder, Multi-Body IC, Box)
# ---------------------------------------------------------------------------

def _try_preserve_simple_component(
    comp: PcbComponentGroup,
    bodies: list[PcbSubBody],
    obb_size: tuple[float, float, float],
    cfg: PcbSimplifyConfig,
    color: Optional[RGBColor],
) -> Optional[PcbSimplifiedPart]:
    """Preserve & unify/fuse low-complexity non-box components without coarse box/cylinder loss."""
    max_faces = int(cfg.preserve_simple_max_faces)
    if max_faces <= 0 or not bodies:
        return None

    total_faces = sum(b.face_count for b in bodies)
    if total_faces > max_faces or len(bodies) > 6:
        return None

    if _count_freeform_faces(bodies) > 6:
        return None

    obb_w, obb_d, obb_h = obb_size
    max_dim = max(obb_w, obb_d, obb_h)
    obb_vol = max(1e-6, obb_w * obb_d * obb_h)
    total_vol = sum(max(0.0, b.volume) for b in bodies)
    obb_fill = total_vol / obb_vol

    has_hole: Optional[bool] = None

    def _get_has_hole() -> bool:
        nonlocal has_hole
        if has_hole is None:
            has_hole = _bodies_have_significant_hole(bodies)
        return has_hole

    if max_dim <= cfg.small_part_box_mm and obb_fill >= 0.82 and not _get_has_hole():
        return None

    if cfg.detect_cylinders:
        if len(bodies) == 1 and total_faces <= 6 and not _get_has_hole():
            if _analyze_cylinder_candidate(bodies[0], cfg.cylinder_circularity_min) is not None:
                return None
        elif len(bodies) == 2 and total_faces <= 12 and not _get_has_hole():
            f_sorted = sorted(bodies, key=lambda b: b.face_count)
            if (
                f_sorted[0].face_count <= 6
                and f_sorted[1].face_count == 6
                and _analyze_cylinder_candidate(f_sorted[0], cfg.cylinder_circularity_min) is not None
            ):
                return None

    if len(bodies) == 1:
        orig_shape = bodies[0].shape
        if _count_subshapes(orig_shape, TopAbs_SOLID) != 1:
            return None
        orig_vol = max(bodies[0].volume, 1e-6)
        final_shape = orig_shape
        try:
            unify = ShapeUpgrade_UnifySameDomain(orig_shape, True, True, False)
            unify.Build()
            unified = unify.Shape()
            if (
                not unified.IsNull()
                and _count_subshapes(unified, TopAbs_SOLID) == 1
                and BRepCheck_Analyzer(unified).IsValid()
            ):
                u_vol = _shape_volume(unified)
                if 0.98 * orig_vol <= u_vol <= 1.02 * orig_vol:
                    final_shape = unified
        except Exception:
            pass
    else:
        fused = _fuse_primitives_to_single_solid(
            [b.shape for b in bodies],
            fuzzy_values=(0.0, 1e-3, 5e-3, 2e-2),
        )
        if fused is None or _count_subshapes(fused, TopAbs_SOLID) != 1:
            return None
        if not BRepCheck_Analyzer(fused).IsValid():
            return None
        main_vol = max(b.volume for b in bodies)
        fused_vol = _shape_volume(fused)
        if fused_vol < 0.90 * main_vol or fused_vol > max(1.10 * total_vol, main_vol * 1.10):
            return None
        final_shape = fused

    return PcbSimplifiedPart(
        name=comp.name,
        shape=final_shape,
        color=color if cfg.preserve_colors else None,
        category="preserved",
        ref_des=comp.ref_des,
        leaf_name=comp.leaf_name,
        original_bodies=len(comp.bodies),
        original_faces=comp.total_faces,
        simplified_faces=_count_subshapes(final_shape, TopAbs_FACE),
        solid_count=1,
    )


def _try_simplify_as_hex_post(
    comp: PcbComponentGroup,
    bodies: list[PcbSubBody],
    cfg: PcbSimplifyConfig,
    color: RGBColor,
) -> Optional[PcbSimplifiedPart]:
    """Simplify hexagonal standoffs/posts into a clean hex prism (+ coaxial pilot & center hole)."""
    if not cfg.detect_hex_posts or not bodies:
        return None

    main_body = max(bodies, key=lambda b: (b.volume, b.surface_area))
    best_hex = _detect_hex_prism(main_body)
    if best_hex is None:
        return None

    axis_idx: int = best_hex["axis_idx"]
    axis_vec: np.ndarray = best_hex["axis_vec"]
    u_idx: int = best_hex["u_idx"]
    v_idx: int = best_hex["v_idx"]
    uc: float = best_hex["uc"]
    vc: float = best_hex["vc"]
    r_in: float = best_hex["r_in"]
    r_hex: float = best_hex["r_hex"]
    phi0: float = best_hex["phi0"]
    t_hex0: float = best_hex["t_hex0"]
    t_hex1: float = best_hex["t_hex1"]

    part_t0 = float(min(b.bbox_min[axis_idx] for b in bodies))
    part_t1 = float(max(b.bbox_max[axis_idx] for b in bodies))
    total_h = max(0.2, part_t1 - part_t0)

    axis_pt = np.zeros(3, dtype=np.float64)
    axis_pt[u_idx] = uc
    axis_pt[v_idx] = vc
    axis_pt[axis_idx] = 0.0

    outer_cyls, inner_holes = _collect_coaxial_cylinders(
        [b.shape for b in bodies],
        axis_pt,
        axis_vec,
        axis_tol=max(0.15, 0.12 * r_in),
    )

    def _local_pt(u: float, v: float, t_rel: float) -> gp_Pnt:
        if axis_idx == 2:
            return gp_Pnt(u, v, t_rel)
        coords = [0.0, 0.0, 0.0]
        coords[u_idx] = uc + u
        coords[v_idx] = vc + v
        coords[axis_idx] = part_t0 + t_rel
        return gp_Pnt(coords[0], coords[1], coords[2])

    def _local_dir() -> gp_Dir:
        return gp_Dir(float(axis_vec[0]), float(axis_vec[1]), float(axis_vec[2]))

    poly = BRepBuilderAPI_MakePolygon()
    hex_base_rel = t_hex0 - part_t0
    for k in range(6):
        th = phi0 + k * (math.pi / 3.0)
        poly.Add(_local_pt(r_hex * math.cos(th), r_hex * math.sin(th), hex_base_rel))
    poly.Close()
    hex_face = BRepBuilderAPI_MakeFace(poly.Wire()).Face()
    hex_vec = gp_Vec(
        float(axis_vec[0] * (t_hex1 - t_hex0)),
        float(axis_vec[1] * (t_hex1 - t_hex0)),
        float(axis_vec[2] * (t_hex1 - t_hex0)),
    )
    solid = BRepPrimAPI_MakePrism(hex_face, hex_vec).Shape()

    pilot_sig: list[tuple[float, float, float]] = []
    for pr, _parea, pt0, pt1 in outer_cyls:
        if pr < 0.25 or pr > r_hex * 1.60:
            continue
        if pt0 < t_hex0 - 0.10:
            p_bot = part_t0 if (pt0 - part_t0) <= max(0.45, 0.55 * pr) else pt0
            p_top = t_hex0 + 0.05
            if p_top - p_bot >= 0.15:
                cyl = BRepPrimAPI_MakeCylinder(
                    gp_Ax2(_local_pt(0.0, 0.0, p_bot - part_t0), _local_dir()),
                    float(pr),
                    float(p_top - p_bot),
                ).Shape()
                fused = _fuse_primitives_to_single_solid([solid, cyl])
                if fused is not None:
                    solid = fused
                    pilot_sig.append((round(pr, 2), round(p_bot - part_t0, 2), round(p_top - part_t0, 2)))
        elif pt1 > t_hex1 + 0.10:
            p_bot = t_hex1 - 0.05
            p_top = part_t1 if (part_t1 - pt1) <= max(0.45, 0.55 * pr) else pt1
            if p_top - p_bot >= 0.15:
                cyl = BRepPrimAPI_MakeCylinder(
                    gp_Ax2(_local_pt(0.0, 0.0, p_bot - part_t0), _local_dir()),
                    float(pr),
                    float(p_top - p_bot),
                ).Shape()
                fused = _fuse_primitives_to_single_solid([solid, cyl])
                if fused is not None:
                    solid = fused
                    pilot_sig.append((round(pr, 2), round(p_bot - part_t0, 2), round(p_top - part_t0, 2)))

    hole_sig: Optional[tuple[float, float, float]] = None
    if inner_holes:
        hr, _harea, hz0, hz1 = inner_holes[0]
        if 0.20 <= hr < r_in * 0.92 and (hz1 - hz0) >= 0.25 * total_h:
            cut_t0 = (part_t0 - 0.20) if (hz0 - part_t0) <= max(0.45, 0.85 * hr) else hz0
            cut_t1 = (part_t1 + 0.20) if (part_t1 - hz1) <= max(0.45, 0.85 * hr) else hz1
            hole_cyl = BRepPrimAPI_MakeCylinder(
                gp_Ax2(_local_pt(0.0, 0.0, cut_t0 - part_t0), _local_dir()),
                float(hr),
                float(cut_t1 - cut_t0),
            ).Shape()
            try:
                cut = BRepAlgoAPI_Cut(solid, hole_cyl)
                cut.SetRunParallel(True)
                cut.Build()
                if cut.IsDone():
                    cand = cut.Shape()
                    if not cand.IsNull() and _count_subshapes(cand, TopAbs_SOLID) == 1:
                        solid = cand
                        hole_sig = (round(hr, 2), round(cut_t0 - part_t0, 2), round(cut_t1 - part_t0, 2))
            except Exception:
                pass

    try:
        unify = ShapeUpgrade_UnifySameDomain(solid, True, True, False)
        unify.Build()
        unified = unify.Shape()
        if not unified.IsNull() and _count_subshapes(unified, TopAbs_SOLID) == 1:
            solid = unified
    except Exception:
        pass

    if _count_subshapes(solid, TopAbs_SOLID) != 1 or not BRepCheck_Analyzer(solid).IsValid():
        return None

    proto_key: Optional[tuple] = None
    proto_shape: Any = None
    placement_trsf: Any = None
    if axis_idx == 2:
        proto_shape = solid
        placement_trsf = gp_Trsf()
        placement_trsf.SetTranslation(gp_Vec(uc, vc, part_t0))
        final_shape = proto_shape.Located(TopLoc_Location(placement_trsf))
        col_key = tuple(int(round(c * 255)) for c in color) if cfg.preserve_colors else None
        phi_mod60 = round(math.degrees(phi0) % 60.0, 1)
        proto_key = (
            "hex",
            comp.leaf_name or "",
            round(r_in, 2),
            phi_mod60,
            round(t_hex0 - part_t0, 2),
            round(t_hex1 - part_t0, 2),
            tuple(pilot_sig),
            hole_sig,
            col_key,
        )
    else:
        final_shape = solid

    return PcbSimplifiedPart(
        name=comp.name,
        shape=final_shape,
        color=color if cfg.preserve_colors else None,
        category="hex_post",
        ref_des=comp.ref_des,
        leaf_name=comp.leaf_name,
        original_bodies=len(comp.bodies),
        original_faces=comp.total_faces,
        simplified_faces=_count_subshapes(final_shape, TopAbs_FACE),
        solid_count=1,
        proto_key=proto_key,
        proto_shape=proto_shape,
        placement_trsf=placement_trsf,
    )


def _try_simplify_as_cylinder(
    comp: PcbComponentGroup,
    bodies: list[PcbSubBody],
    cfg: PcbSimplifyConfig,
    color: RGBColor,
) -> Optional[PcbSimplifiedPart]:
    """Attempt to simplify a cylindrical component (electrolytic cap, can, radial inductor, turned post)."""
    if not cfg.detect_cylinders or not bodies:
        return None

    candidates = sorted(bodies, key=lambda b: (b.volume, b.bbox_size[2]), reverse=True)[:2]
    cyl_info = None
    cyl_body = None
    for cand in candidates:
        info = _analyze_cylinder_candidate(cand, cfg.cylinder_circularity_min)
        if info is not None:
            cyl_info = info
            cyl_body = cand
            break

    if cyl_info is None or cyl_body is None:
        return None

    axis_pt, axis_dir, radius, t_min, t_max = cyl_info
    cyl_h = max(0.1, t_max - t_min)

    outer_cyls, inner_holes = _collect_coaxial_cylinders(
        [cyl_body.shape],
        axis_pt,
        axis_dir,
        axis_tol=max(0.15, 0.12 * radius),
    )
    extra_steps = [
        (sr, sarea, st0, st1)
        for (sr, sarea, st0, st1) in outer_cyls
        if abs(sr - radius) > max(0.20, 0.12 * radius) and sr >= 0.30 and (st1 - st0) >= 0.25
    ]
    main_hole: Optional[tuple[float, float, float]] = None
    if inner_holes:
        hr, _harea, ht0, ht1 = inner_holes[0]
        if 0.25 <= hr < radius * 0.90 and (ht1 - ht0) >= 0.25 * cyl_h:
            main_hole = (hr, ht0, ht1)

    base_bodies: list[PcbSubBody] = []
    if abs(float(axis_dir[2])) > 0.95 and len(bodies) > 1:
        comp_z_span = float(comp.bbox_max[2] - comp.bbox_min[2])
        can_area = math.pi * radius * radius
        for b in bodies:
            if b is cyl_body:
                continue
            bsz = b.bbox_size
            is_flat_base = float(bsz[2]) <= max(2.5, 0.40 * comp_z_span)
            near_bottom = float(b.bbox_min[2]) <= float(cyl_body.bbox_min[2]) + 0.5
            if not (is_flat_base and near_bottom):
                continue
            b_pts = _collect_shape_points(b.shape)
            max_rad = float(np.max(np.hypot(b_pts[:, 0] - axis_pt[0], b_pts[:, 1] - axis_pt[1])))
            base_xy_area = float(bsz[0]) * float(bsz[1])
            is_wider = max(float(bsz[0]), float(bsz[1])) > (2.0 * radius * 1.08)
            is_square_base = (max_rad > radius * 1.04) and (base_xy_area >= 0.50 * can_area)
            if is_wider or is_square_base:
                base_bodies.append(b)

    start_pt = axis_pt + axis_dir * t_min
    cyl_height = cyl_h
    proto_key: Optional[tuple] = None
    proto_shape: Any = None
    placement_trsf: Any = None

    has_extra_features = bool(base_bodies or extra_steps or main_hole)

    if not has_extra_features and abs(float(axis_dir[2])) > 0.995:
        proto_shape = cached_vertical_cylinder_proto(float(radius), float(cyl_height))
        placement_trsf = gp_Trsf()
        placement_trsf.SetTranslation(gp_Vec(float(start_pt[0]), float(start_pt[1]), float(start_pt[2])))
        final_shape = proto_shape.Located(TopLoc_Location(placement_trsf))
        col_key = tuple(int(round(c * 255)) for c in color) if cfg.preserve_colors else None
        proto_key = ("cyl", comp.leaf_name or "", round(float(radius), 2), round(float(cyl_height), 2), col_key)
    else:
        primitives: list[TopoDS_Shape] = []
        if base_bodies:
            base_pts = np.vstack([_collect_shape_points(b.shape) for b in base_bodies])
            bcx, bcy, bw, bd, bang = _min_area_rect_2d(base_pts[:, :2])
            bz0 = float(np.min([b.bbox_min[2] for b in base_bodies]))
            bz1 = float(np.max([b.bbox_max[2] for b in base_bodies]))
            base_box = _make_local_box(
                -0.5 * bw, 0.5 * bw, -0.5 * bd, 0.5 * bd, bz0, bz1, (bcx, bcy), bang
            )
            primitives.append(base_box)
            cyl_z_bot = min(float(start_pt[2]), bz1 - 0.05)
            cyl_z_top = max(float(start_pt[2]) + cyl_h, bz1 + 0.1)
            start_pt = np.array([axis_pt[0], axis_pt[1], cyl_z_bot], dtype=np.float64)
            cyl_height = cyl_z_top - cyl_z_bot

        main_t0, main_t1 = t_min, t_max
        if extra_steps and outer_cyls:
            dom_outer = [
                (sr, st0, st1)
                for (sr, _sa, st0, st1) in outer_cyls
                if abs(sr - radius) <= max(0.20, 0.12 * radius)
            ]
            if dom_outer:
                main_t0 = min(x[1] for x in dom_outer)
                main_t1 = max(x[2] for x in dom_outer)
                if (main_t0 - t_min) <= max(0.35, 0.25 * radius):
                    main_t0 = t_min
                if (t_max - main_t1) <= max(0.35, 0.25 * radius):
                    main_t1 = t_max
                start_pt = axis_pt + axis_dir * main_t0
                cyl_height = max(0.1, main_t1 - main_t0)

        ax2 = gp_Ax2(
            gp_Pnt(float(start_pt[0]), float(start_pt[1]), float(start_pt[2])),
            gp_Dir(float(axis_dir[0]), float(axis_dir[1]), float(axis_dir[2])),
        )
        cyl_shape = BRepPrimAPI_MakeCylinder(ax2, float(radius), float(cyl_height)).Shape()
        primitives.append(cyl_shape)

        for sr, _sarea, st0, st1 in extra_steps:
            s_bot = t_min if (st0 - t_min) <= max(0.35, 0.25 * sr) else st0
            s_top = t_max if (t_max - st1) <= max(0.35, 0.25 * sr) else st1
            if s_top <= main_t0 + 0.05:
                s_top = min(main_t1, main_t0 + 0.08)
            elif s_bot >= main_t1 - 0.05:
                s_bot = max(main_t0, main_t1 - 0.08)
            if s_top - s_bot >= 0.15:
                sp = axis_pt + axis_dir * s_bot
                step_cyl = BRepPrimAPI_MakeCylinder(
                    gp_Ax2(
                        gp_Pnt(float(sp[0]), float(sp[1]), float(sp[2])),
                        gp_Dir(float(axis_dir[0]), float(axis_dir[1]), float(axis_dir[2])),
                    ),
                    float(sr),
                    float(s_top - s_bot),
                ).Shape()
                primitives.append(step_cyl)

        fused = _fuse_primitives_to_single_solid(primitives) if len(primitives) > 1 else primitives[0]
        final_shape = fused if fused is not None else cyl_shape

        if main_hole is not None:
            hr, ht0, ht1 = main_hole
            cut_t0 = (t_min - 0.20) if (ht0 - t_min) <= max(0.45, 0.85 * hr) else ht0
            cut_t1 = (t_max + 0.20) if (t_max - ht1) <= max(0.45, 0.85 * hr) else ht1
            hp = axis_pt + axis_dir * cut_t0
            hole_cyl = BRepPrimAPI_MakeCylinder(
                gp_Ax2(
                    gp_Pnt(float(hp[0]), float(hp[1]), float(hp[2])),
                    gp_Dir(float(axis_dir[0]), float(axis_dir[1]), float(axis_dir[2])),
                ),
                float(hr),
                float(cut_t1 - cut_t0),
            ).Shape()
            try:
                cut = BRepAlgoAPI_Cut(final_shape, hole_cyl)
                cut.SetRunParallel(True)
                cut.Build()
                if cut.IsDone():
                    cand = cut.Shape()
                    if not cand.IsNull() and _count_subshapes(cand, TopAbs_SOLID) == 1:
                        final_shape = cand
            except Exception:
                pass

    return PcbSimplifiedPart(
        name=comp.name,
        shape=final_shape,
        color=color,
        category="cylinder",
        ref_des=comp.ref_des,
        leaf_name=comp.leaf_name,
        original_bodies=len(comp.bodies),
        original_faces=comp.total_faces,
        simplified_faces=_count_subshapes(final_shape, TopAbs_FACE),
        solid_count=max(1, _count_subshapes(final_shape, TopAbs_SOLID)),
        proto_key=proto_key,
        proto_shape=proto_shape,
        placement_trsf=placement_trsf,
    )


def _simplify_multi_body_ic_or_connector(
    comp: PcbComponentGroup,
    bodies: list[PcbSubBody],
    origin_xy: tuple[float, float],
    angle_rad: float,
    cfg: PcbSimplifyConfig,
    color: RGBColor,
) -> Optional[PcbSimplifiedPart]:
    """Merge body + heatsink/tab + grouped lead/pin bank boxes into 1 watertight solid."""
    if len(bodies) < 2 or not cfg.simplify_leads:
        return None

    main = max(bodies, key=lambda b: (b.volume, b.surface_area))
    main_vol = max(main.volume, 1e-9)
    mu0, mu1, mv0, mv1, mz0, mz1 = _world_to_local_bbox(main.shape, origin_xy, angle_rad)
    mw = max(0.1, mu1 - mu0)
    md = max(0.1, mv1 - mv0)

    major_boxes: list[tuple[float, float, float, float, float, float]] = []
    sector_leads: dict[str, list[tuple[float, tuple[float, float, float, float, float, float]]]] = {
        "left": [],
        "right": [],
        "front": [],
        "back": [],
        "bottom": [],
        "top": [],
    }

    overlap_eps = 0.06

    for b in bodies:
        if b is main:
            continue
        bu0, bu1, bv0, bv1, bz0, bz1 = _world_to_local_bbox(b.shape, origin_xy, angle_rad)
        if (
            bu0 >= mu0 - 0.03
            and bu1 <= mu1 + 0.03
            and bv0 >= mv0 - 0.03
            and bv1 <= mv1 + 0.03
            and bz0 >= mz0 - 0.03
            and bz1 <= mz1 + 0.03
        ):
            continue

        bw, bd, bh = bu1 - bu0, bv1 - bv0, bz1 - bz0
        is_major = (b.volume >= main_vol * 0.12) and (max(bw, bd, bh) >= 0.45 * min(mw, md))
        if is_major:
            major_boxes.append((bu0, bu1, bv0, bv1, bz0, bz1))
            continue

        bc_u = 0.5 * (bu0 + bu1)
        bc_v = 0.5 * (bv0 + bv1)
        box_tuple = (bu0, bu1, bv0, bv1, bz0, bz1)

        best_side = max(
            ("left", mu0 - bu0),
            ("right", bu1 - mu1),
            ("front", mv0 - bv0),
            ("back", bv1 - mv1),
            ("bottom", mz0 - bz0),
            ("top", bz1 - mz1),
            key=lambda x: x[1],
        )
        side_name, protrusion = best_side
        if protrusion <= 0.02:
            continue
        axis_coord = bc_v if side_name in ("left", "right") else bc_u
        sector_leads[side_name].append((axis_coord, box_tuple))

    primitive_boxes: list[tuple[float, float, float, float, float, float]] = [
        (mu0, mu1, mv0, mv1, mz0, mz1)
    ]

    for (u0, u1, v0, v1, z0, z1) in major_boxes:
        if u1 <= mu0 + overlap_eps and mu0 - u1 <= 0.5:
            u1 = mu0 + overlap_eps
        elif u0 >= mu1 - overlap_eps and u0 - mu1 <= 0.5:
            u0 = mu1 - overlap_eps
        if v1 <= mv0 + overlap_eps and mv0 - v1 <= 0.5:
            v1 = mv0 + overlap_eps
        elif v0 >= mv1 - overlap_eps and v0 - mv1 <= 0.5:
            v0 = mv1 - overlap_eps
        if z1 <= mz0 + overlap_eps and mz0 - z1 <= 0.5:
            z1 = mz0 + overlap_eps
        elif z0 >= mz1 - overlap_eps and z0 - mz1 <= 0.5:
            z0 = mz1 - overlap_eps
        primitive_boxes.append((u0, u1, v0, v1, z0, z1))

    lead_bank_count = 0
    for side_name, items in sector_leads.items():
        if not items:
            continue
        span = md if side_name in ("left", "right") else mw
        gap_thr = max(1.5, 0.45 * span)
        clusters = _split_1d_clusters(items, gap_thr)
        for cl in clusters:
            cu0 = min(x[0] for x in cl)
            cu1 = max(x[1] for x in cl)
            cv0 = min(x[2] for x in cl)
            cv1 = max(x[3] for x in cl)
            cz0 = min(x[4] for x in cl)
            cz1 = max(x[5] for x in cl)

            if side_name == "left":
                cu1 = max(cu1, mu0 + overlap_eps)
            elif side_name == "right":
                cu0 = min(cu0, mu1 - overlap_eps)
            elif side_name == "front":
                cv1 = max(cv1, mv0 + overlap_eps)
            elif side_name == "back":
                cv0 = min(cv0, mv1 - overlap_eps)
            elif side_name == "bottom":
                cz1 = max(cz1, mz0 + overlap_eps)
            elif side_name == "top":
                cz0 = min(cz0, mz1 - overlap_eps)

            if side_name in ("left", "right", "front", "back"):
                if cz1 < mz0 + overlap_eps:
                    cz1 = mz0 + overlap_eps
                elif cz0 > mz1 - overlap_eps:
                    cz0 = mz1 - overlap_eps

            primitive_boxes.append((cu0, cu1, cv0, cv1, cz0, cz1))
            lead_bank_count += 1

    if len(primitive_boxes) <= 1:
        return None

    shapes = [
        _make_local_box(u0, u1, v0, v1, z0, z1, origin_xy, angle_rad)
        for (u0, u1, v0, v1, z0, z1) in primitive_boxes
    ]
    fused = _fuse_primitives_to_single_solid(shapes)
    if fused is None:
        return None

    # Guard against scattered multi-body groups bloating beyond the component's own OBB
    all_u0 = min(b[0] for b in primitive_boxes)
    all_u1 = max(b[1] for b in primitive_boxes)
    all_v0 = min(b[2] for b in primitive_boxes)
    all_v1 = max(b[3] for b in primitive_boxes)
    all_z0 = min(b[4] for b in primitive_boxes)
    all_z1 = max(b[5] for b in primitive_boxes)
    obb_cap_vol = max(1e-6, (all_u1 - all_u0) * (all_v1 - all_v0) * (all_z1 - all_z0))
    if _shape_volume(fused) > obb_cap_vol * 1.15:
        return None

    return PcbSimplifiedPart(
        name=comp.name,
        shape=fused,
        color=color,
        category="ic_fused" if lead_bank_count > 0 else "connector_fused",
        ref_des=comp.ref_des,
        leaf_name=comp.leaf_name,
        original_bodies=len(comp.bodies),
        original_faces=comp.total_faces,
        simplified_faces=_count_subshapes(fused, TopAbs_FACE),
        solid_count=1,
    )


def _try_simplify_stepped_single_body(
    comp: PcbComponentGroup,
    body: PcbSubBody,
    origin_xy: tuple[float, float],
    obb_size: tuple[float, float, float],
    angle_rad: float,
    cfg: PcbSimplifyConfig,
    color: Optional[RGBColor],
) -> Optional[PcbSimplifiedPart]:
    """Simplify complex stepped single-body connectors (e.g. THT XT60, pin headers) into 2-4 Z-tiers.

    PADS/KiCad STEP exports often merge connector housings and protruding THT pins into a single
    high-face solid. Slicing its local-frame face footprints along Z separates wide housings from
    narrower protruding pin tails so the housing does not punch through the PCB substrate.
    """
    if not cfg.simplify_leads:
        return None
    w, d, h = obb_size
    if max(w, d, h) < 5.0 or h < 3.0:
        return None
    obb_vol = max(1e-6, w * d * h)
    if (body.volume / obb_vol) >= 0.48:
        return None

    z_min = float(body.bbox_min[2])
    z_max = float(body.bbox_max[2])
    z_span = z_max - z_min
    if z_span < 3.0:
        return None

    n_bins = max(8, min(18, int(round(z_span / 0.55))))
    bin_dz = z_span / n_bins
    # Accumulate local (u0, u1, v0, v1) bounds per Z-bin from every face's local bbox
    bin_u0 = [float("inf")] * n_bins
    bin_u1 = [float("-inf")] * n_bins
    bin_v0 = [float("inf")] * n_bins
    bin_v1 = [float("-inf")] * n_bins

    exp = TopExp_Explorer(body.shape, TopAbs_FACE)
    while exp.More():
        face = to_face(exp.Current())
        try:
            fu0, fu1, fv0, fv1, fz0, fz1 = _world_to_local_bbox(face, origin_xy, angle_rad)
            b_lo = max(0, min(n_bins - 1, int((fz0 - z_min) / bin_dz)))
            b_hi = max(0, min(n_bins - 1, int((fz1 - z_min - 1e-6) / bin_dz)))
            for bi in range(b_lo, b_hi + 1):
                if fu0 < bin_u0[bi]:
                    bin_u0[bi] = fu0
                if fu1 > bin_u1[bi]:
                    bin_u1[bi] = fu1
                if fv0 < bin_v0[bi]:
                    bin_v0[bi] = fv0
                if fv1 > bin_v1[bi]:
                    bin_v1[bi] = fv1
        except Exception:
            pass
        exp.Next()

    valid_bins: list[tuple[float, float, float, float, float, float]] = []
    for bi in range(n_bins):
        if bin_u0[bi] < bin_u1[bi] and bin_v0[bi] < bin_v1[bi]:
            bz0 = z_min + bi * bin_dz
            bz1 = z_min + (bi + 1) * bin_dz
            valid_bins.append((bin_u0[bi], bin_u1[bi], bin_v0[bi], bin_v1[bi], bz0, bz1))

    if len(valid_bins) < 2:
        return None

    # Merge adjacent Z-bins with similar XY footprints into clean stepped tiers
    tol_u = max(0.65, 0.14 * w)
    tol_v = max(0.65, 0.14 * d)
    tiers: list[list[float]] = [list(valid_bins[0])]
    for cur in valid_bins[1:]:
        prev = tiers[-1]
        if (
            abs(cur[0] - prev[0]) <= tol_u
            and abs(cur[1] - prev[1]) <= tol_u
            and abs(cur[2] - prev[2]) <= tol_v
            and abs(cur[3] - prev[3]) <= tol_v
        ):
            prev[0] = min(prev[0], cur[0])
            prev[1] = max(prev[1], cur[1])
            prev[2] = min(prev[2], cur[2])
            prev[3] = max(prev[3], cur[3])
            prev[5] = cur[5]
        else:
            tiers.append(list(cur))

    # Collapse overly fine tiers by absorbing narrowest-height tiers until <= 4 tiers remain
    while len(tiers) > 4:
        min_i = min(range(len(tiers)), key=lambda i: tiers[i][5] - tiers[i][4])
        if min_i == 0:
            nbr = 1
        elif min_i == len(tiers) - 1:
            nbr = len(tiers) - 2
        else:
            # Merge with neighbor having closer XY area
            a_cur = (tiers[min_i][1] - tiers[min_i][0]) * (tiers[min_i][3] - tiers[min_i][2])
            a_lo = (tiers[min_i - 1][1] - tiers[min_i - 1][0]) * (tiers[min_i - 1][3] - tiers[min_i - 1][2])
            a_hi = (tiers[min_i + 1][1] - tiers[min_i + 1][0]) * (tiers[min_i + 1][3] - tiers[min_i + 1][2])
            nbr = (min_i - 1) if abs(a_lo - a_cur) <= abs(a_hi - a_cur) else (min_i + 1)
        lo_i, hi_i = min(min_i, nbr), max(min_i, nbr)
        tiers[lo_i] = [
            min(tiers[lo_i][0], tiers[hi_i][0]),
            max(tiers[lo_i][1], tiers[hi_i][1]),
            min(tiers[lo_i][2], tiers[hi_i][2]),
            max(tiers[lo_i][3], tiers[hi_i][3]),
            tiers[lo_i][4],
            tiers[hi_i][5],
        ]
        tiers.pop(hi_i)

    if len(tiers) < 2:
        return None

    # Only accept stepped tiers when they meaningfully reduce volume vs 1-box OBB
    tier_vol_sum = sum(
        max(0.05, t[1] - t[0]) * max(0.05, t[3] - t[2]) * max(0.05, t[5] - t[4])
        for t in tiers
    )
    if tier_vol_sum >= 0.88 * obb_vol:
        return None

    # Build slightly overlapping Z-tier boxes and fuse into 1 watertight solid
    z_overlap = 0.04
    tier_shapes: list[TopoDS_Shape] = []
    for idx, t in enumerate(tiers):
        tz0 = t[4] if idx == 0 else (t[4] - z_overlap)
        tz1 = t[5] if idx == len(tiers) - 1 else (t[5] + z_overlap)
        tier_shapes.append(_make_local_box(t[0], t[1], t[2], t[3], tz0, tz1, origin_xy, angle_rad))

    fused = _fuse_primitives_to_single_solid(tier_shapes)
    if (
        fused is None
        or _count_subshapes(fused, TopAbs_SOLID) != 1
        or not BRepCheck_Analyzer(fused).IsValid()
    ):
        return None
    if _shape_volume(fused) >= 0.90 * obb_vol:
        return None

    return PcbSimplifiedPart(
        name=comp.name,
        shape=fused,
        color=color if cfg.preserve_colors else None,
        category="connector_fused",
        ref_des=comp.ref_des,
        leaf_name=comp.leaf_name,
        original_bodies=len(comp.bodies),
        original_faces=comp.total_faces,
        simplified_faces=_count_subshapes(fused, TopAbs_FACE),
        solid_count=1,
    )


# ---------------------------------------------------------------------------
# Per-Component Dispatcher & Rigid Prototype-Instance Reuse
# ---------------------------------------------------------------------------

def simplify_pcb_component(
    comp: PcbComponentGroup,
    cfg: PcbSimplifyConfig,
    *,
    precomputed_obb: Optional[tuple[float, float, float, float, float]] = None,
) -> tuple[PcbSimplifiedPart, int]:
    """Simplify one mounted PCB component into a single watertight solid with preserved color.

    Returns ``(simplified_part, removed_text_body_count)``.
    """
    bodies = list(comp.bodies)
    removed_text = 0
    if cfg.remove_text_features and len(bodies) > 1:
        bodies, removed_text = _filter_text_bodies(bodies)

    color = (
        _extract_representative_color(
            bodies,
            default_color=_DEFAULT_BODY_COLOR,
            min_brightness=cfg.min_color_brightness,
        )
        if cfg.preserve_colors
        else None
    )

    if precomputed_obb is not None and removed_text == 0:
        cx, cy, w, d, angle_rad = precomputed_obb
    else:
        all_pts = np.vstack([_collect_shape_points(b.shape) for b in bodies])
        pref_ang = _dominant_vertical_wall_angle_rad(bodies) if max(comp.bbox_size) >= 4.0 else None
        cx, cy, w, d, angle_rad = _min_area_rect_2d(all_pts[:, :2], preferred_angle_rad=pref_ang)
    z_min = float(np.min([b.bbox_min[2] for b in bodies]))
    z_max = float(np.max([b.bbox_max[2] for b in bodies]))
    h_obb = max(0.05, z_max - z_min)
    max_dim = max(w, d, h_obb)

    preserved_part = _try_preserve_simple_component(
        comp, bodies, (w, d, h_obb), cfg, color
    )
    if preserved_part is not None:
        return preserved_part, removed_text

    hex_part = _try_simplify_as_hex_post(comp, bodies, cfg, color or _DEFAULT_BODY_COLOR)
    if hex_part is not None:
        if not cfg.preserve_colors:
            hex_part.color = None
        return hex_part, removed_text

    cyl_part = _try_simplify_as_cylinder(comp, bodies, cfg, color or _DEFAULT_BODY_COLOR)
    if cyl_part is not None:
        if not cfg.preserve_colors:
            cyl_part.color = None
        return cyl_part, removed_text

    is_multi_pin_candidate = (
        len(bodies) >= 2
        and (max_dim > cfg.small_part_box_mm or (len(bodies) >= 5 and max_dim >= 2.4))
    )
    if is_multi_pin_candidate:
        fused_part = _simplify_multi_body_ic_or_connector(
            comp, bodies, (cx, cy), angle_rad, cfg, color or _DEFAULT_BODY_COLOR
        )
        if fused_part is not None:
            if not cfg.preserve_colors:
                fused_part.color = None
            return fused_part, removed_text

    if len(bodies) == 1:
        stepped_part = _try_simplify_stepped_single_body(
            comp, bodies[0], (cx, cy), (w, d, h_obb), angle_rad, cfg, color
        )
        if stepped_part is not None:
            return stepped_part, removed_text

    pw, pd, pang = max(0.05, w), max(0.05, d), angle_rad
    if pd > pw:
        pw, pd = pd, pw
        pang = pang + 0.5 * math.pi
    ph = max(0.05, z_max - z_min)
    proto_box = cached_centered_box_proto(pw, pd, ph)
    trsf_rot = gp_Trsf()
    if abs(pang) > 1e-6:
        trsf_rot.SetRotation(gp_Ax1(gp_Pnt(0.0, 0.0, 0.0), gp_Dir(0.0, 0.0, 1.0)), pang)
    trsf = gp_Trsf()
    trsf.SetTranslation(gp_Vec(cx, cy, z_min))
    trsf.Multiply(trsf_rot)
    box_shape = proto_box.Located(TopLoc_Location(trsf))
    col_key = tuple(int(round(c * 255)) for c in color) if color is not None else None
    proto_key = ("box", comp.leaf_name or "", round(pw, 2), round(pd, 2), round(ph, 2), col_key)
    return (
        PcbSimplifiedPart(
            name=comp.name,
            shape=box_shape,
            color=color,
            category="box",
            ref_des=comp.ref_des,
            leaf_name=comp.leaf_name,
            original_bodies=len(comp.bodies),
            original_faces=comp.total_faces,
            simplified_faces=6,
            solid_count=1,
            proto_key=proto_key,
            proto_shape=proto_box,
            placement_trsf=trsf,
        ),
        removed_text,
    )


def _component_instance_signature(
    comp: PcbComponentGroup,
    cfg: PcbSimplifyConfig,
    tshape_map: ShapeIndexedMap,
    identity_loc: TopLoc_Location,
) -> Optional[tuple[tuple[Any, ...], gp_Trsf]]:
    """Compute a rigid-motion-invariant prototype signature for XCAF-instanced PCB components.

    Matches components sharing identical underlying OCCT ``TopoDS_TShape`` sub-bodies, relative
    sub-body transforms, representative color, mounting side (+Z or -Z), and 90-degree-quadrant
    XY orientation bucket so repeated SMD chips/ICs/standoffs simplify once and instance in O(1).
    """
    bodies = comp.bodies
    if not bodies:
        return None
    try:
        t0 = bodies[0].shape.Location().Transformation()
        sf = abs(float(t0.ScaleFactor()))
        if abs(sf - 1.0) > 1e-6 or t0.IsNegative():
            return None
        r33 = float(t0.Value(3, 3))
        if abs(r33) < 0.99999:
            return None
        z_sign = 1 if r33 > 0.0 else -1
        xy_deg = math.degrees(math.atan2(float(t0.Value(2, 1)), float(t0.Value(1, 1)))) % 90.0
        ang_mod90 = round(xy_deg, 2)
        if ang_mod90 >= 89.99:
            ang_mod90 = 0.0

        tids: list[int] = []
        rel_xforms: list[tuple[float, ...]] = []
        inv_t0: Optional[gp_Trsf] = None
        if len(bodies) > 1:
            inv_t0 = t0.Inverted()
        for idx, b in enumerate(bodies):
            base = b.shape if b.shape.Location().IsIdentity() else b.shape.Located(identity_loc)
            tid = tshape_map.FindIndex(base)
            if tid == 0:
                tid = tshape_map.Add(base)
            tids.append(tid)
            if idx > 0 and inv_t0 is not None:
                tb = b.shape.Location().Transformation()
                if abs(abs(float(tb.ScaleFactor())) - 1.0) > 1e-6 or tb.IsNegative():
                    return None
                rel = inv_t0.Multiplied(tb)
                rel_xforms.append(
                    tuple(round(float(rel.Value(r, c)), 4) for r in (1, 2, 3) for c in (1, 2, 3, 4))
                )

        if cfg.preserve_colors:
            rep = _extract_representative_color(
                bodies,
                default_color=_DEFAULT_BODY_COLOR,
                min_brightness=cfg.min_color_brightness,
            )
            col_key: Optional[tuple[int, int, int]] = (
                int(round(rep[0] * 255)),
                int(round(rep[1] * 255)),
                int(round(rep[2] * 255)),
            )
        else:
            col_key = None

        sig = (tuple(tids), tuple(rel_xforms), z_sign, ang_mod90, col_key)
        return sig, t0
    except Exception:
        return None


def _clone_simplified_part_for_instance(
    comp: PcbComponentGroup,
    ref_part: PcbSimplifiedPart,
    delta_trsf: gp_Trsf,
) -> Optional[PcbSimplifiedPart]:
    """Derive a rigidly placed ``PcbSimplifiedPart`` for ``comp`` from a cached prototype result."""
    if float(delta_trsf.Value(3, 3)) < 0.99999:
        return None

    new_proto_key = ref_part.proto_key
    if new_proto_key is not None and len(new_proto_key) >= 2 and comp.leaf_name != ref_part.leaf_name:
        new_proto_key = (new_proto_key[0], comp.leaf_name or "", *new_proto_key[2:])

    if ref_part.proto_shape is not None and ref_part.placement_trsf is not None:
        new_placement = delta_trsf.Multiplied(ref_part.placement_trsf)
        new_shape = ref_part.proto_shape.Located(TopLoc_Location(new_placement))
        return PcbSimplifiedPart(
            name=comp.name,
            shape=new_shape,
            color=ref_part.color,
            category=ref_part.category,
            ref_des=comp.ref_des,
            leaf_name=comp.leaf_name,
            original_bodies=len(comp.bodies),
            original_faces=comp.total_faces,
            simplified_faces=ref_part.simplified_faces,
            solid_count=ref_part.solid_count,
            proto_key=new_proto_key,
            proto_shape=ref_part.proto_shape,
            placement_trsf=new_placement,
        )

    new_shape = ref_part.shape.Moved(TopLoc_Location(delta_trsf))
    return PcbSimplifiedPart(
        name=comp.name,
        shape=new_shape,
        color=ref_part.color,
        category=ref_part.category,
        ref_des=comp.ref_des,
        leaf_name=comp.leaf_name,
        original_bodies=len(comp.bodies),
        original_faces=comp.total_faces,
        simplified_faces=ref_part.simplified_faces,
        solid_count=ref_part.solid_count,
    )


# ---------------------------------------------------------------------------
# Full PCB Assembly Pipeline
# ---------------------------------------------------------------------------

def simplify_pcb_assembly(
    assembly: PcbAssemblyModel,
    cfg: PcbSimplifyConfig,
    *,
    idf_data: Optional[IdfBoardData] = None,
    progress_cb: Optional[ProgressCallback] = None,
    cancel_check: Optional[CancelCheck] = None,
) -> PcbSimplifyResult:
    """Simplify an entire Altium PCB STEP assembly (plus optional IDF supplementation)."""
    ensure_occt_parallelism_enabled()
    t0 = time.perf_counter()
    logs: list[str] = []

    components = list(assembly.components)
    orig_bodies = assembly.total_bodies
    orig_faces = assembly.total_faces

    if not components:
        raise ValueError("No valid 3D bodies found in PCB STEP assembly.")

    if progress_cb:
        progress_cb(0.05, "Detecting PCB board substrate and component groups...")

    board_indices = _detect_board_indices(components)
    if assembly.was_flat and len(components) > len(board_indices) + 1:
        components = _cluster_flat_components(components, board_indices)
        board_indices = _detect_board_indices(components)
        logs.append(
            f"Flat STEP detected: clustered into {len(components)} logical component group(s)."
        )

    artwork_indices = _detect_board_artwork_indices(components, board_indices)
    heatsink_indices = _detect_heatsink_indices(components, board_indices | artwork_indices)

    for idx in board_indices:
        components[idx].is_board = True
    for idx in heatsink_indices:
        components[idx].is_heatsink = True

    board_comps = [c for c in components if c.is_board]
    heatsink_comps = [c for c in components if c.is_heatsink]
    artwork_comps = [c for idx, c in enumerate(components) if idx in artwork_indices]
    part_comps = [
        c for idx, c in enumerate(components)
        if not c.is_board and not c.is_heatsink and idx not in artwork_indices
    ]
    artwork_bodies_dropped = sum(len(c.bodies) for c in artwork_comps)
    logs.append(
        f"Detected {len(board_comps)} PCB board(s)"
        + (f", {len(heatsink_comps)} heatsink(s)" if heatsink_comps else "")
        + f", and {len(part_comps)} mounted component(s) "
        f"({orig_bodies} bodies, {orig_faces:,} faces)."
    )
    if artwork_comps:
        logs.append(
            f"Filtered {len(artwork_comps)} non-component PCB artwork/copper/pad/via layer group(s) "
            f"({artwork_bodies_dropped} bodies)."
        )

    output_parts: list[PcbSimplifiedPart] = []
    board_count = 0
    heatsink_count = 0
    preserved_count = 0
    hex_post_count = 0
    cylinder_count = 0
    fused_count = 0
    box_count = 0
    excluded_small_count = 0
    removed_text_total = 0

    for b_comp in board_comps:
        if cancel_check and cancel_check():
            raise InterruptedError("Operation cancelled by user.")
        if progress_cb:
            progress_cb(0.10, f"Cleaning PCB board: {b_comp.name}")
        b_part = _simplify_board_component(b_comp, cfg)
        if not cfg.preserve_colors:
            b_part.color = None
        output_parts.append(b_part)
        board_count += 1

    step_footprints: list[StepComponentFootprint] = []
    step_idx_to_part: dict[int, PcbSimplifiedPart] = {}

    for h_comp in heatsink_comps:
        if cancel_check and cancel_check():
            raise InterruptedError("Operation cancelled by user.")
        if progress_cb:
            progress_cb(0.11, f"Preserving heatsink: {h_comp.name}")
        h_part = _simplify_heatsink_component(h_comp, cfg)
        if not cfg.preserve_colors:
            h_part.color = None
        fp_idx = len(step_footprints)
        step_footprints.append(
            StepComponentFootprint(
                name=h_comp.name,
                bbox_min=h_comp.bbox_min.copy(),
                bbox_max=h_comp.bbox_max.copy(),
                ref_des=h_comp.ref_des,
            )
        )
        step_idx_to_part[fp_idx] = h_part
        output_parts.append(h_part)
        heatsink_count += 1

    total_parts = max(1, len(part_comps))
    exclude_thr = max(0.0, float(cfg.exclude_small_part_mm))
    tshape_map = ShapeIndexedMap()
    identity_loc = TopLoc_Location()
    # Maps rigid prototype signature -> (ref_inv_trsf, excluded_flag, ref_part, removed_text)
    instance_cache: dict[
        tuple[Any, ...],
        tuple[gp_Trsf, bool, Optional[PcbSimplifiedPart], int],
    ] = {}

    for i, comp in enumerate(part_comps):
        if cancel_check and cancel_check():
            raise InterruptedError("Operation cancelled by user.")
        if progress_cb and (i % 5 == 0 or i == total_parts - 1):
            frac = 0.12 + 0.78 * ((i + 1) / total_parts)
            progress_cb(frac, f"Simplifying component {i + 1}/{len(part_comps)}: {comp.name}")

        fp_idx = len(step_footprints)
        step_footprints.append(
            StepComponentFootprint(
                name=comp.name,
                bbox_min=comp.bbox_min.copy(),
                bbox_max=comp.bbox_max.copy(),
                ref_des=comp.ref_des,
            )
        )

        # Fast path: reuse simplification for identical rigid XCAF prototype instances
        sig_info = _component_instance_signature(comp, cfg, tshape_map, identity_loc)
        simp_part: Optional[PcbSimplifiedPart] = None
        rm_txt = 0

        if sig_info is not None:
            sig, curr_t0 = sig_info
            cached_entry = instance_cache.get(sig)
            if cached_entry is not None:
                ref_inv_t0, was_excluded, ref_part, ref_rm_txt = cached_entry
                if was_excluded:
                    excluded_small_count += 1
                    continue
                if ref_part is not None:
                    delta_trsf = curr_t0.Multiplied(ref_inv_t0)
                    cloned = _clone_simplified_part_for_instance(comp, ref_part, delta_trsf)
                    if cloned is not None:
                        simp_part = cloned
                        rm_txt = ref_rm_txt

        if simp_part is None:
            pre_obb: Optional[tuple[float, float, float, float, float]] = None
            if exclude_thr > 0.0 and float(np.max(comp.bbox_size)) <= exclude_thr * 1.45:
                pts_chk = np.vstack([_collect_shape_points(b.shape) for b in comp.bodies])
                pre_obb = _min_area_rect_2d(pts_chk[:, :2])
                obb_h = float(comp.bbox_size[2])
                if max(pre_obb[2], pre_obb[3], obb_h) <= exclude_thr + 1e-6:
                    excluded_small_count += 1
                    if sig_info is not None:
                        sig, curr_t0 = sig_info
                        instance_cache[sig] = (curr_t0.Inverted(), True, None, 0)
                    continue

            simp_part, rm_txt = simplify_pcb_component(comp, cfg, precomputed_obb=pre_obb)
            if sig_info is not None:
                sig, curr_t0 = sig_info
                instance_cache[sig] = (curr_t0.Inverted(), False, simp_part, rm_txt)

        removed_text_total += rm_txt
        if simp_part.category == "preserved":
            preserved_count += 1
        elif simp_part.category == "hex_post":
            hex_post_count += 1
        elif simp_part.category == "cylinder":
            cylinder_count += 1
        elif simp_part.category in ("ic_fused", "connector_fused"):
            fused_count += 1
        else:
            box_count += 1

        step_idx_to_part[fp_idx] = simp_part
        output_parts.append(simp_part)

    idf_matched = 0
    idf_added = 0
    idf_renamed = 0
    if cfg.use_idf_supplement and idf_data is not None:
        if cancel_check and cancel_check():
            raise InterruptedError("Operation cancelled by user.")
        if progress_cb:
            progress_cb(0.92, "Matching IDF/ASC and supplementing missing components...")

        if board_comps:
            bmin = np.min(np.vstack([b.bbox_min for b in board_comps]), axis=0)
            bmax = np.max(np.vstack([b.bbox_max for b in board_comps]), axis=0)
        else:
            bmin, bmax = assembly.bbox_min, assembly.bbox_max

        raw_idf_color: RGBColor = (
            tuple(float(x) for x in cfg.idf_default_color[:3])  # type: ignore[assignment]
            if len(cfg.idf_default_color) >= 3
            else (0.35, 0.35, 0.38)
        )
        idf_color = _ensure_min_brightness(raw_idf_color, cfg.min_color_brightness)
        added_parts, idf_matched, idf_added, matched_names = supplement_missing_idf_parts(
            idf_data,
            bmin,
            bmax,
            step_footprints,
            default_color=idf_color,
            exclude_small_part_mm=exclude_thr,
        )
        for fp_idx, idf_name in matched_names.items():
            part_obj = step_idx_to_part.get(fp_idx)
            if part_obj is not None and idf_name:
                part_obj.name = idf_name
                part_obj.leaf_name = ""
                idf_renamed += 1
        if not cfg.preserve_colors:
            for ap in added_parts:
                ap.color = None
        output_parts.extend(added_parts)
        logs.append(
            f"IDF ({idf_data.bdf_path.name if idf_data.bdf_path else 'IDF'}): "
            f"{idf_matched} matched in STEP ({idf_renamed} named from IDF), "
            f"{idf_added} missing component(s) added as boxes."
        )

    simp_faces = sum(p.simplified_faces for p in output_parts)
    elapsed = time.perf_counter() - t0
    face_pct = (1.0 - simp_faces / max(1, orig_faces)) * 100.0
    kept_step_comps = len(part_comps) - excluded_small_count
    cat_bits: list[str] = []
    if heatsink_count:
        cat_bits.append(f"{heatsink_count} heatsink(s)")
    if preserved_count:
        cat_bits.append(f"{preserved_count} preserved")
    if hex_post_count:
        cat_bits.append(f"{hex_post_count} hex post(s)")
    cat_bits.append(f"{cylinder_count} cylinder(s)")
    cat_bits.append(f"{fused_count} fused IC/connector(s)")
    cat_bits.append(f"{box_count} box(es)")
    logs.append(
        f"Simplified {kept_step_comps}/{len(part_comps)} STEP component(s) -> "
        + ", ".join(cat_bits)
        + (f", excluded {excluded_small_count} small part(s) <= {exclude_thr:g} mm" if excluded_small_count else "")
        + (f", +{idf_added} IDF box(es)" if idf_added else "")
        + (f", dropped {removed_text_total} text/marking body(ies)" if removed_text_total else "")
        + f" | Faces: {orig_faces:,} -> {simp_faces:,} (-{face_pct:.1f}%) in {elapsed:.2f}s"
    )

    if progress_cb:
        progress_cb(1.0, f"PCB simplification complete ({len(output_parts)} solids)")

    return PcbSimplifyResult(
        parts=output_parts,
        root_name=assembly.root_name or assembly.source_path.stem,
        unit=assembly.unit,
        board_count=board_count,
        heatsink_count=heatsink_count,
        component_count=kept_step_comps,
        preserved_count=preserved_count,
        hex_post_count=hex_post_count,
        cylinder_count=cylinder_count,
        fused_count=fused_count,
        box_count=box_count,
        idf_matched_count=idf_matched,
        idf_added_count=idf_added,
        excluded_small_count=excluded_small_count,
        removed_text_bodies=removed_text_total,
        original_bodies=orig_bodies,
        original_faces=orig_faces,
        simplified_faces=simp_faces,
        elapsed_seconds=elapsed,
        logs=logs,
    )


def simplify_pcb_from_idf(
    idf_data: IdfBoardData,
    cfg: PcbSimplifyConfig,
    *,
    progress_cb: Optional[ProgressCallback] = None,
    cancel_check: Optional[CancelCheck] = None,
) -> PcbSimplifyResult:
    """Generate a simplified colored PCB STEP assembly purely from IDF (.bdf/.ldf) without a STEP file."""
    ensure_occt_parallelism_enabled()
    t0 = time.perf_counter()
    logs: list[str] = []

    if idf_data is None:
        raise ValueError("IDF board data is required to generate an IDF-only PCB model.")

    if cancel_check and cancel_check():
        raise InterruptedError("Operation cancelled by user.")

    if progress_cb:
        progress_cb(0.10, "Building PCB board solid from IDF outline...")

    output_parts: list[PcbSimplifiedPart] = []
    board_count = 0

    board_shape, z_bot, z_top, kept_holes, skipped_holes = build_idf_board_shape(
        idf_data,
        z_bottom=0.0,
        keep_board_holes=cfg.keep_board_holes,
        min_board_hole_mm=cfg.min_board_hole_mm,
    )
    if board_shape is not None:
        board_color: Optional[RGBColor] = (
            _ensure_min_brightness(_DEFAULT_BOARD_COLOR, cfg.min_color_brightness)
            if cfg.preserve_colors
            else None
        )
        board_faces = _count_subshapes(board_shape, TopAbs_FACE)
        board_solids = max(1, _count_subshapes(board_shape, TopAbs_SOLID))
        output_parts.append(
            PcbSimplifiedPart(
                name="PCB_Board",
                shape=board_shape,
                color=board_color,
                category="board",
                ref_des="PCB_Board",
                leaf_name="",
                original_bodies=0,
                original_faces=0,
                simplified_faces=board_faces,
                solid_count=board_solids,
            )
        )
        board_count = 1
        hole_note = ""
        if kept_holes or skipped_holes:
            hole_note = f", {kept_holes} hole(s)/cutout(s) kept"
            if skipped_holes:
                hole_note += f", {skipped_holes} skipped"
        logs.append(
            f"Built PCB board from IDF ({idf_data.bdf_path.name if idf_data.bdf_path else 'IDF'}): "
            f"thickness={z_top - z_bot:.2f} mm{hole_note}."
        )

    if cancel_check and cancel_check():
        raise InterruptedError("Operation cancelled by user.")

    if progress_cb:
        progress_cb(0.45, "Generating PCB components from IDF placements...")

    raw_idf_color: RGBColor = (
        tuple(float(x) for x in cfg.idf_default_color[:3])  # type: ignore[assignment]
        if len(cfg.idf_default_color) >= 3
        else (0.35, 0.35, 0.38)
    )
    comp_color: Optional[RGBColor] = (
        _ensure_min_brightness(raw_idf_color, cfg.min_color_brightness)
        if cfg.preserve_colors
        else None
    )

    alignment = IdfAlignment(
        dx=0.0,
        dy=0.0,
        rot_deg=0.0,
        board_z_bottom=z_bot,
        board_z_top=z_top,
    )
    exclude_thr = max(0.0, float(cfg.exclude_small_part_mm))
    comp_parts, cyl_count, excluded_small = build_idf_components(
        idf_data,
        alignment,
        default_color=comp_color,
        exclude_small_part_mm=exclude_thr,
        detect_cylinders=cfg.detect_cylinders,
    )
    output_parts.extend(comp_parts)

    if not output_parts:
        raise ValueError("IDF file contains neither a valid board outline nor placed components.")

    idf_box_count = len(comp_parts) - cyl_count
    simp_faces = sum(p.simplified_faces for p in output_parts)
    elapsed = time.perf_counter() - t0
    if idf_data.ldf_path is None and not idf_data.footprints:
        logs.append("Note: No IDF library file (.ldf/.pro/.lib/.emp) linked — using default component box sizes.")
    logs.append(
        f"Generated PCB from IDF-only: {board_count} board(s), "
        f"{len(comp_parts)} component(s) ({cyl_count} cylinder(s), {idf_box_count} box(es))"
        + (f", excluded {excluded_small} small part(s) <= {exclude_thr:g} mm" if excluded_small else "")
        + f" | Total faces: {simp_faces:,} in {elapsed:.2f}s"
    )

    if progress_cb:
        progress_cb(1.0, f"IDF-only PCB generation complete ({len(output_parts)} solids)")

    root_name = (
        (idf_data.board_name or "").strip()
        or (idf_data.bdf_path.stem if idf_data.bdf_path else "PCB_IDF")
    )
    return PcbSimplifyResult(
        parts=output_parts,
        root_name=root_name,
        unit="MM",
        board_count=board_count,
        heatsink_count=0,
        component_count=0,
        preserved_count=0,
        hex_post_count=0,
        cylinder_count=cyl_count,
        fused_count=0,
        box_count=0,
        idf_matched_count=0,
        idf_added_count=len(comp_parts),
        excluded_small_count=excluded_small,
        removed_text_bodies=0,
        original_bodies=0,
        original_faces=0,
        simplified_faces=simp_faces,
        elapsed_seconds=elapsed,
        logs=logs,
    )
