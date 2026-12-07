"""100% Exterior-Preserving Pure Exact B-Rep Solidification Engine.

Keeps ALL original exterior B-Rep surfaces (Planes, Cylinders, Cones, Toruses, NURBS)
completely intact without any voxel/triangle surface approximation.
Internal cavities and hidden internal features are eliminated by:
  1. Constructing a strictly-interior analytic B-Rep core (``interior_core``)
  2. Performing precision-first exact B-Rep Boolean Fuse (starting at fuzzy=0.0)
  3. Stripping all closed internal void shells
  4. Connecting any remaining clearance-separated external parts via hidden internal pins
  5. Optimizing coplanar/co-cylindrical faces via ``ShapeUpgrade_UnifySameDomain``
  6. Cross-kernel Parasolid/SolidWorks & OCCT 7.x closed-mesh sanitization (``step_healing``)
"""

from __future__ import annotations

import math
import time
from typing import Optional

import numpy as np
from OCP.BRep import BRep_Builder, BRep_Tool
from OCP.BRepAdaptor import BRepAdaptor_Surface
from OCP.BRepAlgoAPI import BRepAlgoAPI_Defeaturing, BRepAlgoAPI_Fuse
from OCP.BRepBuilderAPI import BRepBuilderAPI_MakeSolid
from OCP.BRepClass3d import BRepClass3d_SolidClassifier
from OCP.BRepGProp import BRepGProp
from OCP.BRepLProp import BRepLProp_SLProps
from OCP.BRepPrimAPI import BRepPrimAPI_MakeCylinder
from OCP.BRepTools import BRepTools
from OCP.GeomAbs import GeomAbs_Cone, GeomAbs_Cylinder, GeomAbs_Sphere, GeomAbs_Torus
from OCP.gp import gp_Ax2, gp_Dir, gp_Pnt, gp_Vec
from OCP.GProp import GProp_GProps
from OCP.ShapeFix import ShapeFix_Shape, ShapeFix_Solid
from OCP.ShapeUpgrade import ShapeUpgrade_RemoveInternalWires, ShapeUpgrade_UnifySameDomain
from OCP.TopAbs import (
    TopAbs_EDGE,
    TopAbs_FACE,
    TopAbs_IN,
    TopAbs_OUT,
    TopAbs_REVERSED,
    TopAbs_SHELL,
    TopAbs_SOLID,
    TopAbs_VERTEX,
)
from OCP.TopExp import TopExp, TopExp_Explorer
from OCP.TopoDS import TopoDS_Compound, TopoDS_Face, TopoDS_Shape, TopoDS_Solid
from scipy.spatial import cKDTree
import trimesh

from simple_3d_step.core.interior_core import (
    _26_unit_directions,
    _build_analytic_interior_core,
)
from simple_3d_step.core.occt_compat import (
    ShapeIndexedMap,
    ShapeList,
    ensure_occt_parallelism_enabled,
    make_brep_check_analyzer,
    to_face,
    to_shell,
    to_solid,
    to_vertex,
)
from simple_3d_step.core.shape_ops import (
    extract_solids as _extract_solids,
    orthonormal_basis as _make_orthonormal_basis,
    shape_bbox as _shape_bbox,
    shape_signed_volume as _shape_volume,
)
from simple_3d_step.core.step_healing import (
    _CrossKernelAudit,
    _ManifoldAudit,
    _audit_cross_kernel_solid,
    _audit_prs_closed_meshing,
    _clean_micro_sliver_faces,
    _collapse_sub_precision_edges,
    _count_internal_edges,
    _count_lacking_wires,
    _count_orientation_mismatched_edges,
    _count_parasolid_micro_defects,
    _count_self_intersecting_wires,
    _find_outer_touching_hole_faces,
    _heal_mesh_blocking_faces,
    _heal_non_manifold_topology,
    _heal_self_intersecting_wires,
    _inspect_manifold_topology,
    _normalize_via_step_3d_curves,
    _purge_final_closed_void_shells,
    _remove_closed_void_shells,
    _repair_bad_face_orientations,
    _repair_wrapping_face_grid,
    _reproject_insane_face_pcurves,
    _sanitize_for_step_compat,
    _split_lacking_periodic_faces,
    _split_outer_touching_holes,
    _split_tangent_pinch_wire_faces,
    _split_thin_two_edge_lenses,
    _truncate_degenerate_cone_apexes,
    _verify_and_repair_cross_kernel_solid,
)
from simple_3d_step.core.tessellation import (
    TessellatedAssembly,
    extract_shape_triangles,
    mesh_shapes_in_parallel_buckets,
)
from simple_3d_step.core.validator import validate_shape
from simple_3d_step.models import (
    AssemblyModel,
    CancelCheck,
    PartNode,
    ProgressCallback,
    SimplifyConfig,
    SimplifyResult,
)


def _heal_solid(
    shape: TopoDS_Shape,
    logs: Optional[list[str]] = None,
    part_name: str = "",
) -> Optional[TopoDS_Solid]:
    """Ensure a TopoDS_Shape is a valid TopoDS_Solid."""
    if shape is None or shape.IsNull():
        return None
    if shape.ShapeType() == TopAbs_SOLID:
        if make_brep_check_analyzer(shape, geom_controls=False, parallel=True).IsValid():
            return to_solid(shape)
        fixer = ShapeFix_Shape(shape)
        fixer.Perform()
        solids = _extract_solids(fixer.Shape())
        cand = solids[0] if solids else to_solid(shape)
        if make_brep_check_analyzer(cand, geom_controls=False, parallel=True).IsValid():
            return cand
        # Escalation: corrupt 2D trimming curves (insane UVs) defeat ShapeFix but are
        # exactly regenerable from the intact 3D curves (zero geometry change).
        # Each stage applies its own strict gates and returns the input object
        # unchanged when they fail, so a changed object means gated success.
        # (Absolute solid-level validity may stay out of reach from pre-existing
        # defects elsewhere, which must not veto a strictly improving repair.)
        try:
            repaired = _reproject_insane_face_pcurves(cand, logs if logs is not None else [])
            if repaired is not None and not repaired.IsNull() and repaired is not cand:
                cand = to_solid(repaired)
        except Exception:
            pass
        # Escalation: self-touching wrapping faces (unrepresentable as one patch)
        # are split into valid subfaces sharing the original edges (zero geometry change).
        try:
            repaired2 = _repair_wrapping_face_grid(cand, logs if logs is not None else [])
            if repaired2 is not None and not repaired2.IsNull() and repaired2 is not cand:
                cand = to_solid(repaired2)
        except Exception:
            pass
        if logs is not None and not make_brep_check_analyzer(
            cand, geom_controls=False, parallel=True
        ).IsValid():
            logs.append(
                f"Part '{part_name}' remains BRep-invalid after healing "
                f"(best-effort result kept; may show defects in strict STEP viewers)"
            )
        return cand

    if shape.ShapeType() == TopAbs_SHELL:
        mk = BRepBuilderAPI_MakeSolid(to_shell(shape))
        if mk.IsDone():
            sfix = ShapeFix_Solid(mk.Solid())
            sfix.Perform()
            return sfix.Solid()
    return None


def _is_concave_small_cylindrical_hole(face: TopoDS_Face, max_radius: float) -> bool:
    """Return True if `face` is an internal (concave) cylindrical hole with radius <= max_radius."""
    try:
        surf = BRepAdaptor_Surface(face, True)
        if surf.GetType() != GeomAbs_Cylinder:
            return False
        cyl = surf.Cylinder()
        radius = cyl.Radius()
        if radius <= 1e-6 or radius > max_radius:
            return False

        u_mid = 0.5 * (surf.FirstUParameter() + surf.LastUParameter())
        v_mid = 0.5 * (surf.FirstVParameter() + surf.LastVParameter())
        props = BRepLProp_SLProps(surf, u_mid, v_mid, 1, 1e-6)
        if not props.IsNormalDefined():
            return False

        pt = props.Value()
        normal = props.Normal()
        if face.Orientation() == TopAbs_REVERSED:
            normal.Reverse()

        axis = cyl.Axis()
        axis_loc = axis.Location()
        axis_dir = axis.Direction()
        to_pt = gp_Vec(axis_loc, pt)
        proj = to_pt.Dot(gp_Vec(axis_dir))
        axis_closest = gp_Pnt(
            axis_loc.X() + proj * axis_dir.X(),
            axis_loc.Y() + proj * axis_dir.Y(),
            axis_loc.Z() + proj * axis_dir.Z(),
        )
        to_axis = gp_Vec(pt, axis_closest)
        return to_axis.Dot(gp_Vec(normal)) > 0.0
    except Exception:
        return False


def _remove_small_holes_from_solid(
    solid: TopoDS_Solid,
    max_hole_diameter: float,
    max_faces_per_solid: int = 250,
    max_hole_faces: int = 16,
) -> tuple[TopoDS_Solid, int]:
    """Optionally plug small concave cylindrical holes on simple/moderate solids."""
    if max_hole_diameter <= 0.0:
        return solid, 0

    max_radius = 0.5 * max_hole_diameter
    hole_faces: list[TopoDS_Face] = []
    total_faces = 0
    exp = TopExp_Explorer(solid, TopAbs_FACE)
    while exp.More():
        total_faces += 1
        face = to_face(exp.Current())
        if len(hole_faces) <= max_hole_faces and _is_concave_small_cylindrical_hole(
            face, max_radius
        ):
            hole_faces.append(face)
        exp.Next()

    current = solid
    removed = 0

    if hole_faces and total_faces <= max_faces_per_solid and len(hole_faces) <= max_hole_faces:
        try:
            defeat = BRepAlgoAPI_Defeaturing()
            defeat.SetShape(current)
            defeat.SetRunParallel(True)
            for f in hole_faces:
                defeat.AddFaceToRemove(f)
            defeat.Build()
            if defeat.IsDone():
                res_solids = _extract_solids(defeat.Shape())
                if (
                    len(res_solids) == 1
                    and make_brep_check_analyzer(
                        res_solids[0], geom_controls=False, parallel=True
                    ).IsValid()
                    and _shape_volume(res_solids[0]) >= _shape_volume(current) * 0.98
                ):
                    current = res_solids[0]
                    removed = len(hole_faces)
        except Exception:
            pass

    if total_faces <= max_faces_per_solid:
        try:
            max_area = math.pi * (max_radius ** 2) * 1.1
            rem_wires = ShapeUpgrade_RemoveInternalWires(current)
            rem_wires.SetMinArea(max_area)
            rem_wires.Perform()
            solids_w = _extract_solids(rem_wires.GetResult())
            if (
                len(solids_w) == 1
                and make_brep_check_analyzer(
                    solids_w[0], geom_controls=False, parallel=True
                ).IsValid()
                and _shape_volume(solids_w[0]) >= _shape_volume(current) * 0.98
            ):
                current = solids_w[0]
        except Exception:
            pass

    return current, removed


# ---------------------------------------------------------------------------
# Precision-First Exact B-Rep Boolean Fusion
# ---------------------------------------------------------------------------

def _fuse_two_safe(
    s1: TopoDS_Shape,
    s2: TopoDS_Shape,
    fuzzy_schedule: tuple[float, ...] = (0.0, 5e-5, 1e-4, 1e-3, 5e-3),
    *,
    base_int_hint: Optional[int] = None,
) -> Optional[TopoDS_Shape]:
    """Precision-first B-Rep Fuse with strict volume-preservation and internal-edge guards."""
    v1 = abs(_shape_volume(s1))
    v2 = abs(_shape_volume(s2))
    min_expected = max(v1, v2) - max(0.5, min(v1, v2) * 0.01)
    max_expected = (v1 + v2) * 1.01 + 1.0

    best_res: Optional[TopoDS_Shape] = None
    best_int = 0
    best_valid = False
    base_int: Optional[int] = base_int_hint

    for fz in fuzzy_schedule:
        try:
            fuse = BRepAlgoAPI_Fuse(s1, s2)
            fuse.SetRunParallel(True)
            if fz > 0.0:
                fuse.SetFuzzyValue(float(fz))
            fuse.SetNonDestructive(True)
            fuse.Build()
            if fuse.IsDone() and not fuse.Shape().IsNull():
                res = fuse.Shape()
                if not _extract_solids(res):
                    continue
                vr = abs(_shape_volume(res))
                if min_expected <= vr <= max_expected:
                    if fz == 0.0:
                        int_cnt = _count_internal_edges(res, outer_only=True)
                        if int_cnt == 0:
                            return res
                        if base_int is None:
                            base_int = (
                                _count_internal_edges(s1, outer_only=True)
                                + _count_internal_edges(s2, outer_only=True)
                            )
                        if int_cnt <= base_int:
                            return res
                        best_res = res
                        best_int = int_cnt
                        best_valid = bool(
                            make_brep_check_analyzer(res, geom_controls=False, parallel=True).IsValid()
                        )
                        continue
                    if best_res is not None:
                        if fz > 1e-4:
                            return best_res
                        int_cnt = _count_internal_edges(res, outer_only=True)
                        cand_valid = bool(
                            make_brep_check_analyzer(res, geom_controls=False, parallel=True).IsValid()
                        )
                        if int_cnt < best_int and not (best_valid and not cand_valid):
                            best_res = res
                            best_int = int_cnt
                            best_valid = cand_valid
                            if base_int is not None and best_int <= base_int:
                                return best_res
                        continue
                    return res
        except Exception:
            continue
    return best_res


def _batch_fuse_safe(
    shapes: list[TopoDS_Shape],
    logs: list[str],
    label: str = "Boolean Fuse",
    progress_cb: Optional[ProgressCallback] = None,
    prog_range: tuple[float, float] = (0.35, 0.70),
    cancel_check: Optional[CancelCheck] = None,
) -> TopoDS_Shape:
    """Fast multi-tool exact B-Rep Fuse with safe progressive fallback."""
    if len(shapes) == 1:
        return shapes[0]

    vols = [abs(_shape_volume(s)) for s in shapes]
    max_v = max(vols)
    sum_v = sum(vols)

    def _run_batch(fz: float) -> Optional[TopoDS_Shape]:
        args = ShapeList()
        args.Append(shapes[0])
        tools = ShapeList()
        for s in shapes[1:]:
            tools.Append(s)
        fuse = BRepAlgoAPI_Fuse()
        fuse.SetArguments(args)
        fuse.SetTools(tools)
        fuse.SetRunParallel(True)
        fuse.SetNonDestructive(True)
        if fz > 0.0:
            fuse.SetFuzzyValue(float(fz))
        fuse.Build()
        if fuse.IsDone() and not fuse.Shape().IsNull():
            res = fuse.Shape()
            sols = _extract_solids(res)
            vr = abs(_shape_volume(res))
            if sols and vr >= max_v * 0.99 and vr <= sum_v * 1.01 + 1.0:
                return res
        return None

    if cancel_check and cancel_check():
        raise InterruptedError("Operation cancelled by user.")
    try:
        res0 = _run_batch(0.0)
        if res0 is not None:
            sols0 = _extract_solids(res0)
            debris_vol_tol = min(1e-3, max_v * 1e-6)

            def _audit_meaningful(sh: TopoDS_Shape, sols: list[TopoDS_Solid]) -> _ManifoldAudit:
                if len(sols) <= 1:
                    return _inspect_manifold_topology(sh, outer_only=True)
                meaningful = [s for s in sols if _shape_volume(s) >= debris_vol_tol]
                if not meaningful or len(meaningful) == len(sols):
                    return _inspect_manifold_topology(sh, outer_only=True)
                if len(meaningful) == 1:
                    return _inspect_manifold_topology(meaningful[0], outer_only=True)
                b_m = BRep_Builder()
                comp_m = TopoDS_Compound()
                b_m.MakeCompound(comp_m)
                for s_m in meaningful:
                    b_m.Add(comp_m, s_m)
                return _inspect_manifold_topology(comp_m, outer_only=True)

            m0 = _audit_meaningful(res0, sols0)
            base_int = (
                sum(_count_internal_edges(s, outer_only=True) for s in shapes)
                if m0.internal_edge_count > 0
                else 0
            )
            best_res = res0
            best_fz = 0.0
            best_score = (m0.internal_edge_count, m0.sub_parasolid_count, len(m0.nm_edges))

            if m0.internal_edge_count > base_int or m0.sub_parasolid_count > 0:
                brep_ok0 = bool(
                    make_brep_check_analyzer(res0, geom_controls=False, parallel=True).IsValid()
                )
                for fz in (5e-5, 1e-4):
                    if cancel_check and cancel_check():
                        raise InterruptedError("Operation cancelled by user.")
                    cand = _run_batch(fz)
                    if cand is None:
                        continue
                    brep_ok_c = bool(
                        make_brep_check_analyzer(cand, geom_controls=False, parallel=True).IsValid()
                    )
                    if brep_ok0 and not brep_ok_c:
                        continue
                    mc = _audit_meaningful(cand, _extract_solids(cand))
                    cand_score = (mc.internal_edge_count, mc.sub_parasolid_count, len(mc.nm_edges))
                    if cand_score < best_score:
                        best_res = cand
                        best_fz = fz
                        best_score = cand_score
                        if best_score[0] <= base_int and best_score[1] == 0:
                            break

            best_sols = _extract_solids(best_res)
            if best_fz > 0.0:
                logs.append(
                    f"{label} batch fuse succeeded ({len(shapes)} -> {len(best_sols)} solid(s), "
                    f"fuzzy={best_fz:g}; cleared internal/sub-precision edges "
                    f"{m0.internal_edge_count}/{m0.sub_parasolid_count} -> {best_score[0]}/{best_score[1]})"
                )
            else:
                logs.append(
                    f"{label} batch fuse succeeded ({len(shapes)} -> {len(sols0)} solid(s), fuzzy=0.0)"
                )
            return best_res
    except InterruptedError:
        raise
    except Exception:
        pass

    # Spatial-proximity balanced binary-tree fallback
    def _pair_by_proximity(
        layer: list[TopoDS_Shape],
    ) -> list[tuple[TopoDS_Shape, Optional[TopoDS_Shape]]]:
        n = len(layer)
        if n <= 2:
            return [(layer[0], layer[1] if n == 2 else None)]
        pts = np.vstack([0.5 * (bmin_s + bmax_s) for bmin_s, bmax_s in (_shape_bbox(s) for s in layer)])
        used = [False] * n
        pairs: list[tuple[TopoDS_Shape, Optional[TopoDS_Shape]]] = []
        for i in range(n):
            if used[i]:
                continue
            used[i] = True
            best_j = -1
            best_d2 = float("inf")
            for j in range(i + 1, n):
                if used[j]:
                    continue
                diff = pts[j] - pts[i]
                d2 = float(diff[0] * diff[0] + diff[1] * diff[1] + diff[2] * diff[2])
                if d2 < best_d2:
                    best_d2 = d2
                    best_j = j
            if best_j >= 0:
                used[best_j] = True
                pairs.append((layer[i], layer[best_j]))
            else:
                pairs.append((layer[i], None))
        return pairs

    layer = list(shapes)
    total_merges = len(shapes) - 1
    merges_done = 0
    failed = 0
    p0, p1 = prog_range

    while len(layer) > 1:
        if cancel_check and cancel_check():
            raise InterruptedError("Operation cancelled by user.")
        pairs = _pair_by_proximity(layer)
        next_layer: list[TopoDS_Shape] = []
        round_merged = 0
        for s_a, s_b in pairs:
            if cancel_check and cancel_check():
                raise InterruptedError("Operation cancelled by user.")
            if s_b is None:
                next_layer.append(s_a)
                continue
            merged = _fuse_two_safe(s_a, s_b)
            if merged is not None:
                next_layer.append(merged)
                round_merged += 1
                merges_done += 1
                if progress_cb:
                    progress_cb(
                        p0 + (p1 - p0) * min(1.0, merges_done / max(total_merges, 1)),
                        f"{label} tree fuse ({merges_done}/{total_merges})...",
                    )
            else:
                next_layer.append(s_a)
                next_layer.append(s_b)

        if round_merged == 0:
            acc = next_layer[0]
            for nxt in next_layer[1:]:
                if cancel_check and cancel_check():
                    raise InterruptedError("Operation cancelled by user.")
                merged = _fuse_two_safe(acc, nxt)
                if merged is not None:
                    acc = merged
                    merges_done += 1
                else:
                    failed += 1
            layer = [acc]
            break
        layer = next_layer

    acc = layer[0]
    if failed > 0:
        logs.append(
            f"{label} tree fuse completed ({total_merges + 1 - failed}/{total_merges + 1} succeeded, {failed} skipped)"
        )
    else:
        logs.append(f"{label} tree fuse completed ({total_merges + 1}/{total_merges + 1} succeeded)")
    return acc


# ---------------------------------------------------------------------------
# Containment & Hidden Internal Pin Bridging
# ---------------------------------------------------------------------------

def _is_solid_inside(
    inner: TopoDS_Solid,
    outer: TopoDS_Solid,
    *,
    outer_classifier: Optional[BRepClass3d_SolidClassifier] = None,
    outer_bbox: Optional[tuple[np.ndarray, np.ndarray]] = None,
) -> bool:
    """Return True ONLY if `inner` solid is completely enclosed inside `outer` solid."""
    in_min, in_max = _shape_bbox(inner)
    out_min, out_max = outer_bbox if outer_bbox is not None else _shape_bbox(outer)
    if np.any(in_min < out_min - 1e-2) or np.any(in_max > out_max + 1e-2):
        return False

    classifier = (
        outer_classifier if outer_classifier is not None else BRepClass3d_SolidClassifier(outer)
    )

    vmap = ShapeIndexedMap()
    TopExp.MapShapes_s(inner, TopAbs_VERTEX, vmap)
    n_v = vmap.Extent()
    if n_v > 0:
        pts: list[gp_Pnt] = [BRep_Tool.Pnt_s(to_vertex(vmap.FindKey(i))) for i in range(1, n_v + 1)]
        coords = np.array([[p.X(), p.Y(), p.Z()] for p in pts], dtype=np.float64)
        sample_ids: list[int] = []
        for axis in range(3):
            sample_ids.append(int(np.argmin(coords[:, axis])))
            sample_ids.append(int(np.argmax(coords[:, axis])))
        if n_v <= 64:
            sample_ids.extend(range(n_v))
        else:
            sample_ids.extend(np.linspace(0, n_v - 1, 64, dtype=int).tolist())
        seen_ids: set[int] = set()
        for vid in sample_ids:
            if vid in seen_ids:
                continue
            seen_ids.add(vid)
            classifier.Perform(pts[vid], 1e-2)
            if classifier.State() == TopAbs_OUT:
                return False

    props = GProp_GProps()
    BRepGProp.VolumeProperties_s(inner, props)
    cog = props.CentreOfMass()
    classifier.Perform(cog, 1e-3)
    return classifier.State() == TopAbs_IN


def _ray_exit_depth(
    mesh: trimesh.Trimesh,
    surface_pt: np.ndarray,
    inward_dir: np.ndarray,
    fallback: float = 1.0,
) -> float:
    """Measure local solid wall thickness along ``inward_dir`` starting just inside ``surface_pt``."""
    try:
        origin = (surface_pt + 1e-3 * inward_dir).reshape(1, 3).astype(np.float64)
        direction = inward_dir.reshape(1, 3).astype(np.float64)
        locs, _, _ = mesh.ray.intersects_location(origin, direction, multiple_hits=True)
        if len(locs) > 0:
            ts = np.dot(locs - origin[0], inward_dir)
            pos = ts[ts > 1e-3]
            if len(pos) > 0:
                return float(np.min(pos))
    except Exception:
        pass
    return fallback


def _connect_floating_islands(
    main_solid: TopoDS_Solid,
    islands: list[TopoDS_Solid],
    max_gap_mm: float,
    logs: list[str],
    cancel_check: Optional[CancelCheck] = None,
) -> tuple[TopoDS_Solid, list[TopoDS_Solid]]:
    """Connect nearby clearance-separated external solids to main_solid via hidden B-Rep pins."""
    if not islands or max_gap_mm <= 0.0:
        return main_solid, islands

    main_vol_init = abs(_shape_volume(main_solid))
    debris_vol_tol = min(1e-3, main_vol_init * 1e-6)

    # Pre-filter degenerate zero-thickness slivers and inverted negative-volume void pockets
    unbridgeable: list[TopoDS_Solid] = []
    island_records: list[dict] = []
    shapes_to_mesh: list[TopoDS_Shape] = []
    for isl in islands:
        vol_i = _shape_volume(isl)
        bmin_i, bmax_i = _shape_bbox(isl)
        min_dim_i = float(np.min(bmax_i - bmin_i))
        if vol_i < debris_vol_tol or min_dim_i < 1e-4:
            unbridgeable.append(isl)
            continue
        BRepTools.Clean_s(isl)
        shapes_to_mesh.append(isl)
        island_records.append(
            {
                "solid": isl,
                "vol": vol_i,
                "bmin": bmin_i,
                "bmax": bmax_i,
                "min_dim": min_dim_i,
                "int_edges": _count_internal_edges(isl, outer_only=True),
            }
        )

    if not island_records:
        return main_solid, unbridgeable

    # Clean stale mixed-deflection triangulations before meshing (prevents OCCT 8 200s+ mesh blowup)
    BRepTools.Clean_s(main_solid)
    all_init_shapes: list[TopoDS_Shape] = [main_solid] + shapes_to_mesh
    mesh_shapes_in_parallel_buckets(
        all_init_shapes, [0.25] * len(all_init_shapes), cancel_check=cancel_check
    )

    pending: list[dict] = []
    for rec in island_records:
        iv, ifaces, _, _ = extract_shape_triangles(rec["solid"])
        if len(iv) == 0 or len(ifaces) == 0:
            continue
        rec["iv"] = iv
        rec["mesh"] = trimesh.Trimesh(vertices=iv, faces=ifaces, process=False)
        rec["classifier"] = BRepClass3d_SolidClassifier(rec["solid"])
        pending.append(rec)

    if not pending:
        return main_solid, unbridgeable

    dirs_26 = _26_unit_directions()
    rim_angles = np.linspace(0.0, 2.0 * math.pi, 8, endpoint=False)
    rim_cos = np.cos(rim_angles)
    rim_sin = np.sin(rim_angles)

    connected = 0

    def _find_ranked_pin_candidates(
        rec: dict,
        main_mesh: trimesh.Trimesh,
        main_tree: cKDTree,
        mv: np.ndarray,
        main_bmin: np.ndarray,
        main_bmax: np.ndarray,
    ) -> tuple[bool, list[tuple[np.ndarray, np.ndarray, np.ndarray, float, float]]]:
        """Return (is_touching, ranked_pin_candidates) for one island against current main_solid."""
        bmin_i = rec["bmin"]
        bmax_i = rec["bmax"]
        bbox_gap = float(
            np.linalg.norm(
                np.maximum(0.0, np.maximum(bmin_i - main_bmax, main_bmin - bmax_i))
            )
        )
        if bbox_gap > max_gap_mm + 0.1:
            return False, []

        iv = rec["iv"]
        isl_mesh = rec["mesh"]
        dists, idxs = main_tree.query(iv, k=1, workers=-1)
        best_i = int(np.argmin(dists))
        min_dist = float(dists[best_i])
        if min_dist < 1e-4:
            return True, []

        raw_cands: list[tuple[np.ndarray, np.ndarray, np.ndarray, float, float]] = []
        try:
            icents = isl_mesh.triangles_center
            inorms = isl_mesh.face_normals
            iareas = isl_mesh.area_faces
            n_tri = len(icents)
            if n_tri > 0:
                valid_mask = (np.linalg.norm(inorms, axis=1) > 0.5) & (iareas > 1e-4)
                valid_idx = np.flatnonzero(valid_mask)
                if len(valid_idx) > 400:
                    top_big = valid_idx[np.argsort(iareas[valid_idx])[-200:]]
                    stride_idx = valid_idx[np.linspace(0, len(valid_idx) - 1, 200, dtype=int)]
                    sample_idx = np.unique(np.concatenate([top_big, stride_idx]))
                else:
                    sample_idx = valid_idx

                if len(sample_idx) > 0:
                    q_pts = icents[sample_idx]
                    q_nrm = inorms[sample_idx]
                    ray_origs = q_pts + 1e-3 * q_nrm
                    locs, r_idx, tri_idx = main_mesh.ray.intersects_location(
                        ray_origs, q_nrm, multiple_hits=False
                    )
                    if len(locs) > 0:
                        m_norms = main_mesh.face_normals
                        for loc, ri, ti in zip(locs, r_idx, tri_idx):
                            p0 = q_pts[int(ri)]
                            n0 = q_nrm[int(ri)]
                            gap = float(np.linalg.norm(loc - p0))
                            if 1e-4 < gap <= max_gap_mm:
                                dot_opp = float(-np.dot(n0, m_norms[int(ti)]))
                                raw_cands.append((p0, loc, n0, gap, max(0.0, dot_opp)))
        except Exception:
            pass

        order_k = np.argsort(dists)
        seen_cells: set[tuple[int, int, int]] = set()
        kd_added = 0
        for vi in order_k:
            d_val = float(dists[vi])
            if d_val > max_gap_mm or kd_added >= 24:
                break
            if d_val <= 1e-4:
                continue
            p0 = iv[int(vi)]
            cell = (
                int(math.floor(p0[0] * 2.0)),
                int(math.floor(p0[1] * 2.0)),
                int(math.floor(p0[2] * 2.0)),
            )
            if cell in seen_cells:
                continue
            seen_cells.add(cell)
            p1 = mv[int(idxs[int(vi)])]
            v = p1 - p0
            vlen = float(np.linalg.norm(v))
            if vlen > 1e-4:
                raw_cands.append((p0, p1, v / vlen, vlen, 0.0))
                kd_added += 1

        if not raw_cands:
            return False, []

        raw_cands.sort(key=lambda c: (-1 if c[4] >= 0.5 else 0, c[3]))
        dedup_cands: list[tuple[np.ndarray, np.ndarray, np.ndarray, float, float]] = []
        cand_cells: set[tuple[int, int, int]] = set()
        for c in raw_cands:
            mid = 0.5 * (c[0] + c[1])
            cell = (
                int(math.floor(mid[0] / 0.6)),
                int(math.floor(mid[1] / 0.6)),
                int(math.floor(mid[2] / 0.6)),
            )
            if cell in cand_cells:
                continue
            cand_cells.add(cell)
            dedup_cands.append(c)
            if len(dedup_cands) >= 48:
                break

        n_c = len(dedup_cands)
        mids = np.vstack([0.5 * (c[0] + c[1]) for c in dedup_cands])
        batch_origs = np.repeat(mids, len(dirs_26), axis=0)
        batch_dirs = np.tile(dirs_26, (n_c, 1))
        hit_any = np.zeros(len(batch_origs), dtype=bool)
        try:
            hit_any |= main_mesh.ray.intersects_any(batch_origs, batch_dirs)
            hit_any |= isl_mesh.ray.intersects_any(batch_origs, batch_dirs)
        except Exception:
            pass
        sky_fracs = 1.0 - hit_any.reshape(n_c, len(dirs_26)).mean(axis=1)

        ranked_indices = sorted(
            range(n_c),
            key=lambda ci: (
                round(float(sky_fracs[ci]), 2),
                0 if dedup_cands[ci][4] >= 0.5 else 1,
                dedup_cands[ci][3],
            ),
        )
        return False, [dedup_cands[ci] for ci in ranked_indices[:24]]

    def _build_pin_for_candidate(
        rec: dict,
        cand: tuple[np.ndarray, np.ndarray, np.ndarray, float, float],
        main_mesh: trimesh.Trimesh,
        cl_main: BRepClass3d_SolidClassifier,
        comb_bmin: np.ndarray,
        comb_bmax: np.ndarray,
        r_schedule: list[float],
    ) -> Optional[TopoDS_Solid]:
        p_isl, p_main, unit_v, _dist_len, _align = cand
        isl_mesh = rec["mesh"]
        cl_isl = rec["classifier"]
        min_dim = rec["min_dim"]

        depth_isl = _ray_exit_depth(isl_mesh, p_isl, -unit_v, fallback=min(1.0, min_dim))
        depth_main = _ray_exit_depth(main_mesh, p_main, unit_v, fallback=1.0)
        pen_isl = min(0.80, max(0.12, 0.45 * depth_isl))
        pen_main = min(0.80, max(0.12, 0.45 * depth_main))

        start = p_isl - unit_v * pen_isl
        end = p_main + unit_v * pen_main

        cl_isl.Perform(gp_Pnt(float(start[0]), float(start[1]), float(start[2])), 1e-4)
        if cl_isl.State() != TopAbs_IN:
            pen_isl = min(0.15, 0.35 * depth_isl)
            start = p_isl - unit_v * pen_isl
            cl_isl.Perform(gp_Pnt(float(start[0]), float(start[1]), float(start[2])), 1e-4)
            if cl_isl.State() != TopAbs_IN:
                return None

        cl_main.Perform(gp_Pnt(float(end[0]), float(end[1]), float(end[2])), 1e-4)
        if cl_main.State() != TopAbs_IN:
            pen_main = min(0.15, 0.35 * depth_main)
            end = p_main + unit_v * pen_main
            cl_main.Perform(gp_Pnt(float(end[0]), float(end[1]), float(end[2])), 1e-4)
            if cl_main.State() != TopAbs_IN:
                return None

        u_vec, w_vec = _make_orthonormal_basis(unit_v)
        chosen_r: Optional[float] = None
        for cand_r in r_schedule:
            ps_list: list[np.ndarray] = []
            pe_list: list[np.ndarray] = []
            cap_ok = True
            for c_ang, s_ang in zip(rim_cos, rim_sin):
                off = cand_r * (c_ang * u_vec + s_ang * w_vec)
                ps = start + off
                pe = end + off
                if (
                    np.any(ps < comb_bmin)
                    or np.any(ps > comb_bmax)
                    or np.any(pe < comb_bmin)
                    or np.any(pe > comb_bmax)
                ):
                    cap_ok = False
                    break
                ps_list.append(ps)
                pe_list.append(pe)
            if not cap_ok:
                continue
            # Check cheap island classifier on all 8 rim points before expensive main_solid classifier
            for ps in ps_list:
                cl_isl.Perform(gp_Pnt(float(ps[0]), float(ps[1]), float(ps[2])), 1e-4)
                if cl_isl.State() != TopAbs_IN:
                    cap_ok = False
                    break
            if not cap_ok:
                continue
            for pe in pe_list:
                cl_main.Perform(gp_Pnt(float(pe[0]), float(pe[1]), float(pe[2])), 1e-4)
                if cl_main.State() != TopAbs_IN:
                    cap_ok = False
                    break
            if cap_ok:
                chosen_r = cand_r
                break

        if chosen_r is None:
            return None

        total_len = float(np.linalg.norm(end - start))
        if total_len <= 1e-4:
            return None
        return BRepPrimAPI_MakeCylinder(
            gp_Ax2(
                gp_Pnt(float(start[0]), float(start[1]), float(start[2])),
                gp_Dir(float(unit_v[0]), float(unit_v[1]), float(unit_v[2])),
            ),
            chosen_r,
            total_len,
        ).Solid()

    max_waves = 8
    for wave in range(max_waves):
        if not pending:
            break
        if cancel_check and cancel_check():
            raise InterruptedError("Operation cancelled by user.")

        if wave > 0:
            BRepTools.Clean_s(main_solid)
            mesh_shapes_in_parallel_buckets([main_solid], [0.25], cancel_check=cancel_check)

        mv, mf, _, _ = extract_shape_triangles(main_solid)
        if len(mv) == 0 or len(mf) == 0:
            break
        main_mesh = trimesh.Trimesh(vertices=mv, faces=mf, process=False)
        main_tree = cKDTree(mv)
        cl_main = BRepClass3d_SolidClassifier(main_solid)
        main_bmin, main_bmax = _shape_bbox(main_solid)

        wave_items: list[
            tuple[dict, Optional[TopoDS_Solid], Optional[TopoDS_Solid], list, list[float], np.ndarray, np.ndarray]
        ] = []
        wave_bboxes: list[tuple[np.ndarray, np.ndarray]] = []
        deferred: list[dict] = []

        for rec in pending:
            if cancel_check and cancel_check():
                raise InterruptedError("Operation cancelled by user.")
            isl = rec["solid"]
            if _is_solid_inside(
                isl, main_solid, outer_classifier=cl_main, outer_bbox=(main_bmin, main_bmax)
            ):
                continue

            # If a larger sub-assembly island already queued in this wave sits within max_gap_mm
            # of this island's bbox, defer this island to the next wave so it can bridge cleanly
            # onto that adjacent sub-assembly instead of shooting a long pin through/grazing it.
            bmin_i, bmax_i = rec["bmin"], rec["bmax"]
            if any(
                float(
                    np.linalg.norm(
                        np.maximum(0.0, np.maximum(bmin_i - wb_max, wb_min - bmax_i))
                    )
                )
                <= max_gap_mm
                for wb_min, wb_max in wave_bboxes
            ):
                deferred.append(rec)
                continue

            is_touching, ranked_cands = _find_ranked_pin_candidates(
                rec, main_mesh, main_tree, mv, main_bmin, main_bmax
            )
            if is_touching:
                wave_items.append((rec, None, None, [], [], main_bmin, main_bmax))
                wave_bboxes.append((bmin_i, bmax_i))
                continue
            if not ranked_cands:
                deferred.append(rec)
                continue

            min_dim = rec["min_dim"]
            comb_bmin = np.minimum(main_bmin, rec["bmin"]) - 0.05
            comb_bmax = np.maximum(main_bmax, rec["bmax"]) + 0.05
            r_schedule = sorted(
                {
                    round(r, 3)
                    for r in (min(0.60, max(0.20, min_dim * 0.18)), 0.45, 0.30, 0.20)
                    if r >= 0.18
                },
                reverse=True,
            )

            pin_solid: Optional[TopoDS_Solid] = None
            pin_isl_solid: Optional[TopoDS_Solid] = None
            used_idx = -1
            for ci, cand in enumerate(ranked_cands):
                cand_pin = _build_pin_for_candidate(
                    rec, cand, main_mesh, cl_main, comb_bmin, comb_bmax, r_schedule
                )
                if cand_pin is None:
                    continue
                # Validate cheap tiny (isl, pin) fusion first (~0.02s) so broken pins/slivers
                # never poison the full main_solid batch boolean or trigger slow retries.
                fused_pi = _fuse_two_safe(
                    isl, cand_pin, fuzzy_schedule=(0.0, 1e-4), base_int_hint=rec["int_edges"]
                )
                if fused_pi is not None:
                    pi_sols = _extract_solids(fused_pi)
                    if len(pi_sols) == 1:
                        pin_solid = cand_pin
                        pin_isl_solid = pi_sols[0]
                        used_idx = ci
                        break

            if pin_isl_solid is not None:
                wave_items.append(
                    (
                        rec,
                        pin_solid,
                        pin_isl_solid,
                        ranked_cands[used_idx + 1 :],
                        r_schedule,
                        comb_bmin,
                        comb_bmax,
                    )
                )
                wave_bboxes.append((bmin_i, bmax_i))
            else:
                deferred.append(rec)

        if not wave_items:
            pending = deferred
            break

        wave_connected = 0

        # Fast path: fuse all pre-validated wave (isl+pin) combos into main_solid in ONE parallel batch
        batch_ok = False
        if len(wave_items) >= 2:
            try:
                v_main = abs(_shape_volume(main_solid))
                v_tools = sum(
                    abs(_shape_volume(combo)) if combo is not None else rec["vol"]
                    for rec, _pin, combo, *_ in wave_items
                )
                min_exp = v_main - max(0.5, v_tools * 0.01)
                max_exp = (v_main + v_tools) * 1.01 + 1.0
                base_int_wave = _count_internal_edges(main_solid, outer_only=True) + sum(
                    _count_internal_edges(combo, outer_only=True)
                    if combo is not None
                    else rec["int_edges"]
                    for rec, _pin, combo, *_ in wave_items
                )
                main_valid_before = bool(
                    make_brep_check_analyzer(main_solid, geom_controls=False, parallel=True).IsValid()
                )

                args = ShapeList()
                args.Append(main_solid)
                tools = ShapeList()
                for rec, _pin, combo, *_ in wave_items:
                    tools.Append(combo if combo is not None else rec["solid"])

                fuse = BRepAlgoAPI_Fuse()
                fuse.SetArguments(args)
                fuse.SetTools(tools)
                fuse.SetRunParallel(True)
                fuse.SetNonDestructive(True)
                fuse.Build()
                if fuse.IsDone() and not fuse.Shape().IsNull():
                    res = fuse.Shape()
                    sols = _extract_solids(res)
                    vr = abs(_shape_volume(res))
                    if len(sols) == 1 and min_exp <= vr <= max_exp:
                        int_cnt = _count_internal_edges(res, outer_only=True)
                        res_valid = bool(
                            make_brep_check_analyzer(res, geom_controls=False, parallel=True).IsValid()
                        )
                        if (
                            int_cnt <= base_int_wave + len(wave_items)
                            and not (main_valid_before and not res_valid)
                        ):
                            main_solid, _, _ = _remove_closed_void_shells(sols[0])
                            connected += len(wave_items)
                            wave_connected = len(wave_items)
                            batch_ok = True
            except Exception:
                batch_ok = False

        if not batch_ok:
            # Sequential fallback using pre-fused (isl+pin) combos (halves full main_solid booleans)
            main_int = _count_internal_edges(main_solid, outer_only=True)
            for rec, pin, combo, rest_cands, r_schedule, comb_bmin, comb_bmax in wave_items:
                if cancel_check and cancel_check():
                    raise InterruptedError("Operation cancelled by user.")
                isl = rec["solid"]
                isl_int = rec["int_edges"]
                bridged_ok = False

                if combo is None:
                    fused = _fuse_two_safe(
                        main_solid,
                        isl,
                        fuzzy_schedule=(0.0, 1e-4),
                        base_int_hint=main_int + isl_int,
                    )
                    if fused is not None:
                        sols = _extract_solids(fused)
                        if len(sols) == 1:
                            main_solid, _, _ = _remove_closed_void_shells(sols[0])
                            main_int = _count_internal_edges(main_solid, outer_only=True)
                            connected += 1
                            wave_connected += 1
                            bridged_ok = True
                else:
                    combos_to_try: list[tuple[Optional[TopoDS_Solid], TopoDS_Solid]] = [(pin, combo)]
                    cand_iter = iter(rest_cands)
                    main_attempts = 0
                    while not bridged_ok and main_attempts < 3:
                        if combos_to_try:
                            cur_pin, cur_combo = combos_to_try.pop(0)
                        else:
                            cur_pin = None
                            cur_combo = None
                            for cand in cand_iter:
                                cand_pin = _build_pin_for_candidate(
                                    rec, cand, main_mesh, cl_main, comb_bmin, comb_bmax, r_schedule
                                )
                                if cand_pin is None:
                                    continue
                                fused_pi = _fuse_two_safe(
                                    isl,
                                    cand_pin,
                                    fuzzy_schedule=(0.0, 1e-4),
                                    base_int_hint=isl_int,
                                )
                                if fused_pi is not None:
                                    pi_sols = _extract_solids(fused_pi)
                                    if len(pi_sols) == 1:
                                        cur_pin = cand_pin
                                        cur_combo = pi_sols[0]
                                        break
                            if cur_combo is None:
                                break

                        main_attempts += 1
                        step_res = _fuse_two_safe(
                            main_solid,
                            cur_combo,
                            fuzzy_schedule=(0.0, 1e-4),
                            base_int_hint=main_int + _count_internal_edges(cur_combo, outer_only=True),
                        )
                        if (step_res is None or len(_extract_solids(step_res)) != 1) and cur_pin is not None:
                            step1 = _fuse_two_safe(
                                main_solid, cur_pin, fuzzy_schedule=(0.0, 1e-4), base_int_hint=main_int
                            )
                            if step1 is not None:
                                step_res = _fuse_two_safe(
                                    step1,
                                    isl,
                                    fuzzy_schedule=(0.0, 1e-4),
                                    base_int_hint=_count_internal_edges(step1, outer_only=True) + isl_int,
                                )
                        if step_res is not None:
                            sols = _extract_solids(step_res)
                            if len(sols) == 1:
                                main_solid, _, _ = _remove_closed_void_shells(sols[0])
                                main_int = _count_internal_edges(main_solid, outer_only=True)
                                connected += 1
                                wave_connected += 1
                                bridged_ok = True
                                break

                if not bridged_ok:
                    deferred.append(rec)

        pending = deferred
        if wave_connected == 0:
            break

    remaining: list[TopoDS_Solid] = [rec["solid"] for rec in pending] + unbridgeable
    if connected > 0:
        logs.append(f"Bridged {connected} clearance-separated outer part(s) via hidden internal B-Rep pins")

    return main_solid, remaining


# ---------------------------------------------------------------------------
# Full Exact B-Rep Solidification Pipeline
# ---------------------------------------------------------------------------

def simplify_assembly_to_single_solid(
    assembly: AssemblyModel,
    config: SimplifyConfig,
    progress_cb: Optional[ProgressCallback] = None,
    cancel_check: Optional[CancelCheck] = None,
    tessellated: Optional[TessellatedAssembly] = None,
    max_workers: Optional[int] = None,
) -> SimplifyResult:
    """Remove internal parts and build a 100% exterior-preserving single exact B-Rep Solid."""
    ensure_occt_parallelism_enabled()
    t0 = time.perf_counter()
    logs: list[str] = []

    kept_parts = [p for p in assembly.parts if p.keep]
    removed_count = len(assembly.parts) - len(kept_parts)
    if not kept_parts:
        raise ValueError("No outer parts selected to keep.")

    kept_parts_sorted = sorted(kept_parts, key=lambda p: -max(p.volume, 0.0))
    orig_vol = sum(max(p.volume, 0.0) for p in kept_parts_sorted)
    logs.append(
        f"Starting exact B-Rep simplification: keep {len(kept_parts_sorted)} / drop {removed_count} parts "
        f"(kept total volume: {orig_vol:,.1f} mm³)"
    )

    # --- Stage 1: Heal kept B-Rep shapes ---
    if progress_cb:
        progress_cb(0.06, f"Validating & healing outer B-Rep parts ({len(kept_parts_sorted)})...")

    solids: list[TopoDS_Solid] = []
    valid_parts: list[PartNode] = []
    for p in kept_parts_sorted:
        if cancel_check and cancel_check():
            raise InterruptedError("Operation cancelled by user.")
        healed = _heal_solid(p.shape, logs=logs, part_name=p.name)
        if healed is not None:
            solids.append(healed)
            valid_parts.append(p)

    if not solids:
        raise RuntimeError("Failed to extract any valid outer B-Rep solids.")

    # --- Stage 2: Optional Small Hole Defeaturing ---
    if config.remove_small_holes and config.max_hole_diameter > 0.0:
        if progress_cb:
            progress_cb(
                0.12,
                f"Plugging small outer through-holes (diameter <= {config.max_hole_diameter:.1f} mm)...",
            )
        total_holes = 0
        cleaned: list[TopoDS_Solid] = []
        for s in solids:
            if cancel_check and cancel_check():
                raise InterruptedError("Operation cancelled by user.")
            cs, cnt = _remove_small_holes_from_solid(s, config.max_hole_diameter)
            cleaned.append(cs)
            total_holes += cnt
        solids = cleaned
        logs.append(f"Small hole plugging complete: removed {total_holes} cylindrical hole face(s)")

    # --- Stage 3: Strictly-Interior Analytic B-Rep Core Generation ---
    core_shape: Optional[TopoDS_Shape] = None
    if config.fill_internal_core:
        if progress_cb:
            progress_cb(0.20, "Computing strictly-interior analytic B-Rep core (exterior untouched)...")
        core_primitives = _build_analytic_interior_core(
            valid_parts,
            bridge_gap_mm=config.core_bridge_gap_mm,
            inset_mm=config.core_inset_mm,
            grid_res=config.core_grid_resolution,
            logs=logs,
            cancel_check=cancel_check,
            tessellated=tessellated,
            max_workers=max_workers,
        )
        if core_primitives:
            if progress_cb:
                progress_cb(0.32, f"Fusing interior core primitives ({len(core_primitives)})...")
            core_shape = _batch_fuse_safe(
                core_primitives,
                logs=logs,
                label="Interior core",
                cancel_check=cancel_check,
            )

    # --- Stage 4: Two-Tier Exact B-Rep Boolean Fuse (fuzzy=0.0 first!) ---
    vol_thresh = orig_vol * 0.015
    major_solids = [s for s, p in zip(solids, valid_parts) if p.volume >= vol_thresh]
    minor_solids = [s for s, p in zip(solids, valid_parts) if p.volume < vol_thresh]
    if not major_solids:
        major_solids = solids[: min(6, len(solids))]
        minor_solids = solids[min(6, len(solids)) :]

    if progress_cb:
        progress_cb(0.40, f"Fusing major outer housings + interior core ({len(major_solids)})...")

    tier1_inputs: list[TopoDS_Shape] = (
        ([core_shape] if core_shape is not None else []) + list(major_solids)
    )
    tier1_fused = _batch_fuse_safe(
        tier1_inputs,
        logs=logs,
        label="Tier-1 major housings + core",
        progress_cb=progress_cb,
        prog_range=(0.40, 0.62),
        cancel_check=cancel_check,
    )

    # Immediately purge closed void shells inside Tier-1 result
    if progress_cb:
        progress_cb(0.64, "Pass 1: removing enclosed internal void shells...")
    tier1_solids = _extract_solids(tier1_fused)
    tier1_cleaned: list[TopoDS_Solid] = []
    total_voids = 0
    total_void_vol = 0.0
    for s in tier1_solids:
        sf, nv, dv = _remove_closed_void_shells(s)
        total_voids += nv
        total_void_vol += dv
        tier1_cleaned.append(sf)

    # Tier 2: Fuse remaining smaller external parts (connectors, screws, brackets)
    if minor_solids:
        if progress_cb:
            progress_cb(0.68, f"Fusing detail outer parts (connectors, fasteners: {len(minor_solids)})...")
        tier2_inputs: list[TopoDS_Shape] = list(tier1_cleaned) + list(minor_solids)
        combined = _batch_fuse_safe(
            tier2_inputs,
            logs=logs,
            label="Tier-2 detail outer parts",
            progress_cb=progress_cb,
            prog_range=(0.68, 0.80),
            cancel_check=cancel_check,
        )
        final_solids: list[TopoDS_Solid] = []
        if progress_cb:
            progress_cb(0.82, "Eliminating enclosed internal void shells...")
        for s in _extract_solids(combined):
            sf, nv, dv = _remove_closed_void_shells(s)
            total_voids += nv
            total_void_vol += dv
            final_solids.append(sf)
    else:
        final_solids = list(tier1_cleaned)

    if total_voids > 0:
        logs.append(
            f"Removed {total_voids} enclosed internal void shell(s) (+{total_void_vol:,.1f} mm³ solid fill)"
        )

    final_solids.sort(key=lambda s: -abs(_shape_volume(s)))

    # Prune any solids strictly swallowed inside a larger filled solid (cache classifiers)
    surviving: list[TopoDS_Solid] = []
    surviving_cache: list[tuple[TopoDS_Solid, tuple[np.ndarray, np.ndarray], Optional[BRepClass3d_SolidClassifier]]] = []
    swallowed = 0
    for s in final_solids:
        s_box = _shape_bbox(s)
        is_swallowed = False
        for idx_b, (big, big_box, big_cl) in enumerate(surviving_cache):
            if np.any(s_box[0] < big_box[0] - 1e-2) or np.any(s_box[1] > big_box[1] + 1e-2):
                continue
            if big_cl is None:
                big_cl = BRepClass3d_SolidClassifier(big)
                surviving_cache[idx_b] = (big, big_box, big_cl)
            if _is_solid_inside(s, big, outer_classifier=big_cl, outer_bbox=big_box):
                is_swallowed = True
                break
        if is_swallowed:
            swallowed += 1
        else:
            surviving.append(s)
            surviving_cache.append((s, s_box, None))
    if swallowed > 0:
        logs.append(f"Removed {swallowed} residual solid(s) fully enclosed inside the filled body")

    # --- Stage 5: Bridge remaining floating external islands via hidden internal B-Rep pins ---
    if len(surviving) > 1 and config.connect_floating_parts and config.max_island_gap_mm > 0.0:
        if progress_cb:
            progress_cb(0.86, f"Bridging {len(surviving) - 1} clearance-separated outer part(s) internally...")
        main_s, leftovers = _connect_floating_islands(
            surviving[0],
            surviving[1:],
            max_gap_mm=config.max_island_gap_mm,
            logs=logs,
            cancel_check=cancel_check,
        )
        surviving = [main_s] + leftovers

    if not surviving:
        raise RuntimeError("Failed to generate final exact B-Rep solid.")

    if len(surviving) == 1 or config.keep_largest_only:
        final_shape: TopoDS_Shape = surviving[0]
        if len(surviving) > 1:
            logs.append(
                f"Kept largest single body per single-body option (excluded {len(surviving) - 1} unbridgeable island(s))"
            )
    else:
        builder = BRep_Builder()
        comp = TopoDS_Compound()
        builder.MakeCompound(comp)
        for s in surviving:
            builder.Add(comp, s)
        final_shape = comp

    # --- Stage 6: UnifySameDomain for Clean, Compact Exact B-Rep ---
    if config.unify_same_domain:
        if progress_cb:
            progress_cb(0.91, "Merging coplanar/co-cylindrical faces (UnifySameDomain)...")
        try:
            rep_before = validate_shape(final_shape)
            m_before = _inspect_manifold_topology(final_shape)
            mism_before = m_before.mismatched_ori_edges
            touch_before: Optional[int] = None

            # Protect spheres, tori, and cones so UnifySameDomain merges coplanar planes and
            # coaxial cylinders cleanly without fusing periodic cones that Stage 7 immediately
            # re-splits or creating outer-touching pinch holes on conical transitions.
            protect_types = (GeomAbs_Sphere, GeomAbs_Torus, GeomAbs_Cone)
            unifier = ShapeUpgrade_UnifySameDomain(final_shape, True, True, False)
            protected_edges = ShapeIndexedMap()
            ef_prot = TopExp_Explorer(final_shape, TopAbs_FACE)
            while ef_prot.More():
                f_prot = to_face(ef_prot.Current())
                try:
                    stype = BRepAdaptor_Surface(f_prot, False).GetType()
                except Exception:
                    stype = None
                if stype in protect_types:
                    ee_prot = TopExp_Explorer(f_prot, TopAbs_EDGE)
                    while ee_prot.More():
                        protected_edges.Add(ee_prot.Current())
                        ee_prot.Next()
                ef_prot.Next()
            for e_idx in range(1, protected_edges.Extent() + 1):
                unifier.KeepShape(protected_edges.FindKey(e_idx))

            unifier.Build()
            unified = unifier.Shape()
            if not unified.IsNull():
                rep_u = validate_shape(unified)
                if (
                    rep_u.solid_count == rep_before.solid_count
                    and rep_u.shell_count <= rep_before.shell_count
                    and rep_u.is_watertight
                    and not (rep_before.is_valid and not rep_u.is_valid)
                    and abs(rep_u.volume - rep_before.volume) / max(rep_before.volume, 1.0) < 0.01
                    and abs(rep_u.surface_area - rep_before.surface_area) / max(rep_before.surface_area, 1.0) < 0.02
                ):
                    m_u = _inspect_manifold_topology(unified)
                    if (
                        len(m_u.nm_edges) <= len(m_before.nm_edges)
                        and len(m_u.nm_verts) <= len(m_before.nm_verts)
                        and m_u.mismatched_ori_edges <= mism_before
                        and m_u.sub_parasolid_count <= m_before.sub_parasolid_count
                    ):
                        touch_before = len(_find_outer_touching_hole_faces(final_shape, dist_tol=1e-3))
                        touch_u = len(_find_outer_touching_hole_faces(unified, dist_tol=1e-3))
                        if touch_u <= touch_before:
                            final_shape = unified
                            logs.append(
                                f"Unified same-domain faces: {rep_before.face_count:,} -> {rep_u.face_count:,} faces"
                            )
        except Exception as exc:
            logs.append(f"UnifySameDomain warning (kept original): {exc}")

    # --- Stage 7: Cross-Kernel / OCCT 7.x STEP Compatibility & Closed-Mesh Sanitization ---
    if progress_cb:
        progress_cb(0.94, "Healing STEP viewer compatibility (periodic seams, slivers & closed mesh)...")
    final_shape = _sanitize_for_step_compat(final_shape, logs)

    # --- Stage 8: Mandatory Final Closed Void Shell Post-Processing Purge ---
    if progress_cb:
        progress_cb(0.97, "Final post-processing: purging any remaining internal closed shells...")
    purged_shape = _purge_final_closed_void_shells(final_shape, logs)
    if not purged_shape.IsSame(final_shape):
        final_shape = _verify_and_repair_cross_kernel_solid(purged_shape, logs)
    else:
        final_shape = purged_shape

    if progress_cb:
        progress_cb(0.99, "Validating final single B-Rep solid...")

    report = validate_shape(final_shape)
    if report.face_types:
        ft_summary = ", ".join(
            f"{k}:{v}" for k, v in sorted(report.face_types.items(), key=lambda kv: -kv[1])
        )
        logs.append(f"Final B-Rep surface breakdown (exact CAD, no voxels): {ft_summary}")

    if progress_cb:
        progress_cb(1.0, "Exact B-Rep single solid conversion complete")

    return SimplifyResult(
        shape=final_shape,
        mode_used="Exact B-Rep (Exterior Preserved + Analytic Interior Core)",
        validation=report,
        kept_part_count=len(kept_parts_sorted),
        removed_part_count=removed_count,
        original_volume=orig_vol,
        filled_volume_delta=max(0.0, report.volume - orig_vol),
        elapsed_seconds=time.perf_counter() - t0,
        logs=logs,
    )


__all__ = [
    "_CrossKernelAudit",
    "_ManifoldAudit",
    "_audit_cross_kernel_solid",
    "_audit_prs_closed_meshing",
    "_batch_fuse_safe",
    "_clean_micro_sliver_faces",
    "_collapse_sub_precision_edges",
    "_connect_floating_islands",
    "_count_internal_edges",
    "_count_lacking_wires",
    "_count_orientation_mismatched_edges",
    "_count_parasolid_micro_defects",
    "_count_self_intersecting_wires",
    "_extract_solids",
    "_find_outer_touching_hole_faces",
    "_fuse_two_safe",
    "_heal_mesh_blocking_faces",
    "_heal_non_manifold_topology",
    "_heal_self_intersecting_wires",
    "_inspect_manifold_topology",
    "_is_solid_inside",
    "_normalize_via_step_3d_curves",
    "_purge_final_closed_void_shells",
    "_remove_closed_void_shells",
    "_repair_bad_face_orientations",
    "_sanitize_for_step_compat",
    "_shape_bbox",
    "_shape_volume",
    "_split_lacking_periodic_faces",
    "_split_outer_touching_holes",
    "_split_tangent_pinch_wire_faces",
    "_split_thin_two_edge_lenses",
    "_truncate_degenerate_cone_apexes",
    "_verify_and_repair_cross_kernel_solid",
    "simplify_assembly_to_single_solid",
]
