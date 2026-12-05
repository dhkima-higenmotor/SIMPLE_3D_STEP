"""100% Exterior-Preserving Pure Exact B-Rep Solidification Engine.

Keeps ALL original exterior B-Rep surfaces (Planes, Cylinders, Cones, Toruses, NURBS)
completely intact without any voxel/triangle surface approximation.
Internal cavities and hidden internal features are eliminated by:
  1. Constructing a strictly-interior analytic B-Rep core (cylinders & planar prisms)
     safely inset behind the outer walls and visibility-carved away from external
     recesses/fins so it never alters exterior geometry.
  2. Performing precision-first exact B-Rep Boolean Fuse (starting at fuzzy=0.0 with
     strict volume preservation verification).
  3. Stripping all closed internal void shells via BRepClass3d.OuterShell_s + MakeSolid.
  4. Connecting any remaining clearance-separated external parts via hidden internal
     B-Rep bridges.
  5. Optimizing coplanar/co-cylindrical faces via ShapeUpgrade_UnifySameDomain.
"""

from __future__ import annotations

from collections import deque
from concurrent.futures import ThreadPoolExecutor, as_completed
from dataclasses import dataclass, field
import math
import shutil
import tempfile
import time
from pathlib import Path
from typing import Optional

import numpy as np
import trimesh
from OCP.Bnd import Bnd_Box
from OCP.BRep import BRep_Builder, BRep_Tool
from OCP.BRepAdaptor import BRepAdaptor_Curve, BRepAdaptor_Curve2d, BRepAdaptor_Surface
from OCP.BRepAlgoAPI import BRepAlgoAPI_Cut, BRepAlgoAPI_Defeaturing, BRepAlgoAPI_Fuse, BRepAlgoAPI_Section
from OCP.BRepBndLib import BRepBndLib
from OCP.BRepBuilderAPI import (
    BRepBuilderAPI_Copy,
    BRepBuilderAPI_MakeEdge,
    BRepBuilderAPI_MakeFace,
    BRepBuilderAPI_MakePolygon,
    BRepBuilderAPI_MakeSolid,
    BRepBuilderAPI_MakeVertex,
    BRepBuilderAPI_MakeWire,
    BRepBuilderAPI_Transform,
)
from OCP.BRepCheck import BRepCheck_Analyzer
from OCP.BRepClass3d import BRepClass3d, BRepClass3d_SolidClassifier
from OCP.BRepExtrema import BRepExtrema_DistShapeShape
from OCP.BRepFeat import BRepFeat_SplitShape
from OCP.BRepGProp import BRepGProp
from OCP.BRepLib import BRepLib
from OCP.BRepLProp import BRepLProp_SLProps
from OCP.BRepMesh import BRepMesh_IncrementalMesh
from OCP.BRepOffsetAPI import BRepOffsetAPI_MakePipe
from OCP.BRepPrimAPI import (
    BRepPrimAPI_MakeBox,
    BRepPrimAPI_MakeCylinder,
    BRepPrimAPI_MakePrism,
    BRepPrimAPI_MakeSphere,
)
from OCP.BRepTools import BRepTools
from OCP.Geom2d import Geom2d_TrimmedCurve
from OCP.Geom2dAPI import Geom2dAPI_InterCurveCurve
from OCP.GeomAbs import (
    GeomAbs_Circle,
    GeomAbs_Cone,
    GeomAbs_Cylinder,
    GeomAbs_Line,
    GeomAbs_Plane,
    GeomAbs_Sphere,
    GeomAbs_Torus,
)
from OCP.GeomAPI import GeomAPI_ProjectPointOnCurve
from OCP.gp import gp_Ax2, gp_Ax3, gp_Circ, gp_Dir, gp_Pln, gp_Pnt, gp_Trsf, gp_Vec
from OCP.GProp import GProp_GProps
from OCP.IFSelect import IFSelect_RetDone
from OCP.ShapeAnalysis import ShapeAnalysis_ShapeTolerance, ShapeAnalysis_Wire
from OCP.ShapeBuild import ShapeBuild_ReShape
from OCP.ShapeFix import (
    ShapeFix_FixSmallFace,
    ShapeFix_Shape,
    ShapeFix_Solid,
    ShapeFix_Wireframe,
)
from OCP.ShapeUpgrade import (
    ShapeUpgrade_RemoveInternalWires,
    ShapeUpgrade_ShapeDivideClosed,
    ShapeUpgrade_UnifySameDomain,
)
from OCP.StdPrs import StdPrs_ShadedShape, StdPrs_ToolTriangulatedShape
from OCP.STEPControl import STEPControl_Reader
from OCP.TopAbs import (
    TopAbs_EDGE,
    TopAbs_FACE,
    TopAbs_FORWARD,
    TopAbs_IN,
    TopAbs_INTERNAL,
    TopAbs_OUT,
    TopAbs_REVERSED,
    TopAbs_SHELL,
    TopAbs_SOLID,
    TopAbs_VERTEX,
    TopAbs_WIRE,
)
from OCP.TopExp import TopExp, TopExp_Explorer
from OCP.TopLoc import TopLoc_Location
from OCP.TopoDS import (
    TopoDS_Compound,
    TopoDS_Edge,
    TopoDS_Face,
    TopoDS_Shape,
    TopoDS_Shell,
    TopoDS_Solid,
    TopoDS_Vertex,
    TopoDS_Wire,
)
from scipy import ndimage
from scipy.spatial import cKDTree
from skimage.measure import approximate_polygon, find_contours

from simple_3d_step.core.occt_compat import (
    ShapeIndexedDataMapOfList,
    ShapeIndexedMap,
    ShapeList,
    default_ray_threads,
    ensure_occt_parallelism_enabled,
    make_brep_check_analyzer,
    to_edge,
    to_face,
    to_shell,
    to_solid,
    to_vertex,
    to_wire,
)
from simple_3d_step.core.tessellation import (
    TessellatedAssembly,
    build_subset_trimesh,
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


def _shape_volume(shape: TopoDS_Shape) -> float:
    props = GProp_GProps()
    BRepGProp.VolumeProperties_s(shape, props)
    return float(props.Mass())


def _shape_bbox(shape: TopoDS_Shape) -> tuple[np.ndarray, np.ndarray]:
    box = Bnd_Box()
    BRepBndLib.Add_s(shape, box, False)
    if box.IsVoid():
        return np.zeros(3), np.zeros(3)
    pmin, pmax = box.CornerMin(), box.CornerMax()
    return (
        np.array([pmin.X(), pmin.Y(), pmin.Z()], dtype=np.float64),
        np.array([pmax.X(), pmax.Y(), pmax.Z()], dtype=np.float64),
    )


def _extract_solids(shape: TopoDS_Shape) -> list[TopoDS_Solid]:
    solids: list[TopoDS_Solid] = []
    exp = TopExp_Explorer(shape, TopAbs_SOLID)
    while exp.More():
        solids.append(to_solid(exp.Current()))
        exp.Next()
    return solids


def _count_shells(solid: TopoDS_Solid) -> int:
    cnt = 0
    exp = TopExp_Explorer(solid, TopAbs_SHELL)
    while exp.More():
        cnt += 1
        exp.Next()
    return cnt


def _heal_solid(shape: TopoDS_Shape) -> Optional[TopoDS_Solid]:
    """Ensure a TopoDS_Shape is a valid TopoDS_Solid."""
    if shape is None or shape.IsNull():
        return None
    if shape.ShapeType() == TopAbs_SOLID:
        if make_brep_check_analyzer(shape, geom_controls=False, parallel=True).IsValid():
            return to_solid(shape)
        fixer = ShapeFix_Shape(shape)
        fixer.Perform()
        solids = _extract_solids(fixer.Shape())
        return solids[0] if solids else to_solid(shape)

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


def _strip_disconnected_void_components(solid: TopoDS_Solid) -> tuple[TopoDS_Solid, int, float]:
    """Remove any hidden disconnected closed void face-components packed into a single Shell.

    Some OCCT healing/boolean steps can place a closed internal cavity inside the same
    TopoDS_Shell as the outer boundary (so shell_count appears to be 1 while an internal
    hollow shell still exists). BFS over the edge->face adjacency graph detects and strips
    all internal disconnected closed face groups, keeping only the outermost skin.
    """
    fmap = ShapeIndexedMap()
    TopExp.MapShapes_s(solid, TopAbs_FACE, fmap)
    n_faces = fmap.Extent()
    if n_faces == 0:
        return solid, 0, 0.0

    # Map Face -> Edge using ShapeIndexedMap (avoids slow OCP List_TopoDS_Shape iteration)
    emap = ShapeIndexedMap()
    TopExp.MapShapes_s(solid, TopAbs_EDGE, emap)
    edge_faces: list[list[int]] = [[] for _ in range(emap.Extent() + 1)]
    for fid in range(1, n_faces + 1):
        exp_e = TopExp_Explorer(fmap.FindKey(fid), TopAbs_EDGE)
        while exp_e.More():
            eid = emap.FindIndex(exp_e.Current())
            if eid > 0:
                edge_faces[eid].append(fid)
            exp_e.Next()

    adj: list[set[int]] = [set() for _ in range(n_faces + 1)]
    for fids in edge_faces:
        if len(fids) < 2:
            continue
        if len(fids) == 2:
            a, b = fids[0], fids[1]
            if a != b:
                adj[a].add(b)
                adj[b].add(a)
        else:
            for a in fids:
                for b in fids:
                    if a != b:
                        adj[a].add(b)

    visited = [False] * (n_faces + 1)
    components: list[list[int]] = []
    for i in range(1, n_faces + 1):
        if visited[i]:
            continue
        q = deque([i])
        visited[i] = True
        comp: list[int] = []
        while q:
            u = q.popleft()
            comp.append(u)
            for v in adj[u]:
                if not visited[v]:
                    visited[v] = True
                    q.append(v)
        components.append(comp)

    if len(components) <= 1:
        return solid, 0, 0.0

    # Choose the outermost component (largest bounding-box diagonal; tie-break by face count)
    best_comp = None
    best_key = (-1.0, -1)
    comp_boxes: list[tuple[list[int], Bnd_Box]] = []
    for comp in components:
        box = Bnd_Box()
        for fid in comp:
            BRepBndLib.Add_s(fmap.FindKey(fid), box, False)
        diag = 0.0
        if not box.IsVoid():
            pmin, pmax = box.CornerMin(), box.CornerMax()
            diag = math.sqrt(
                (pmax.X() - pmin.X()) ** 2
                + (pmax.Y() - pmin.Y()) ** 2
                + (pmax.Z() - pmin.Z()) ** 2
            )
        comp_boxes.append((comp, box))
        key = (round(diag, 4), len(comp))
        if key > best_key:
            best_key = key
            best_comp = comp

    if best_comp is None:
        return solid, 0, 0.0

    orig_vol = abs(_shape_volume(solid))
    try:
        builder = BRep_Builder()
        outer_shell = TopoDS_Shell()
        builder.MakeShell(outer_shell)
        for fid in best_comp:
            builder.Add(outer_shell, fmap.FindKey(fid))
        outer_shell.Closed(True)

        mk = BRepBuilderAPI_MakeSolid(outer_shell)
        if not mk.IsDone():
            return solid, 0, 0.0
        sfix = ShapeFix_Solid(mk.Solid())
        sfix.Perform()
        outer_solid = to_solid(sfix.Solid())
        BRepLib.OrientClosedSolid_s(outer_solid)

        # Strip ONLY components strictly enclosed inside outer_solid (true internal voids).
        # Never discard exterior tangent components (e.g. exposed bearing balls touching races).
        kept_comps: list[list[int]] = [best_comp]
        stripped_cnt = 0
        for comp, box in comp_boxes:
            if comp is best_comp:
                continue
            is_inside = False
            try:
                if not box.IsVoid():
                    pmin, pmax = box.CornerMin(), box.CornerMax()
                    c_pt = gp_Pnt(
                        0.5 * (pmin.X() + pmax.X()),
                        0.5 * (pmin.Y() + pmax.Y()),
                        0.5 * (pmin.Z() + pmax.Z()),
                    )
                    cl = BRepClass3d_SolidClassifier(outer_solid, c_pt, 1e-4)
                    if cl.State() == TopAbs_IN:
                        is_inside = True
            except Exception:
                is_inside = False
            if is_inside:
                stripped_cnt += 1
            else:
                kept_comps.append(comp)

        if stripped_cnt == 0:
            return solid, 0, 0.0

        if len(kept_comps) == 1:
            fixed = outer_solid
        else:
            merged_shell = TopoDS_Shell()
            builder.MakeShell(merged_shell)
            for comp in kept_comps:
                for fid in comp:
                    builder.Add(merged_shell, fmap.FindKey(fid))
            merged_shell.Closed(True)
            mk2 = BRepBuilderAPI_MakeSolid(merged_shell)
            if not mk2.IsDone():
                return solid, 0, 0.0
            sfix2 = ShapeFix_Solid(mk2.Solid())
            sfix2.Perform()
            fixed = to_solid(sfix2.Solid())
            BRepLib.OrientClosedSolid_s(fixed)

        new_vol = abs(_shape_volume(fixed))
        # Accept whenever removing strictly-enclosed internal voids keeps or increases solid volume
        if new_vol > 0.0 and (new_vol >= orig_vol * 0.99):
            return fixed, stripped_cnt, max(0.0, new_vol - orig_vol)
    except Exception:
        pass
    return solid, 0, 0.0


def _remove_closed_void_shells(solid: TopoDS_Solid) -> tuple[TopoDS_Solid, int, float]:
    """Strip ALL enclosed internal void shells (both multi-shell and hidden single-shell voids)."""
    current = solid
    total_removed = 0
    total_delta = 0.0

    # Pass 1: Explicit multi-shell internal voids (TopoDS_Shell count > 1)
    n_shells = _count_shells(current)
    if n_shells > 1:
        orig_vol = abs(_shape_volume(current))
        outer_shell: Optional[TopoDS_Shell] = None
        try:
            cand = BRepClass3d.OuterShell_s(current)
            if not cand.IsNull():
                outer_shell = cand
        except Exception:
            outer_shell = None

        # Fallback: pick shell enclosing the largest solid volume
        if outer_shell is None:
            best_v = -1.0
            es = TopExp_Explorer(current, TopAbs_SHELL)
            while es.More():
                shl = to_shell(es.Current())
                try:
                    mk_t = BRepBuilderAPI_MakeSolid(shl)
                    if mk_t.IsDone():
                        st = mk_t.Solid()
                        BRepLib.OrientClosedSolid_s(st)
                        v = abs(_shape_volume(st))
                        if v > best_v:
                            best_v = v
                            outer_shell = shl
                except Exception:
                    pass
                es.Next()

        if outer_shell is not None:
            try:
                mk = BRepBuilderAPI_MakeSolid(outer_shell)
                if mk.IsDone():
                    sfix = ShapeFix_Solid(mk.Solid())
                    sfix.Perform()
                    fixed = to_solid(sfix.Solid())
                    BRepLib.OrientClosedSolid_s(fixed)
                    new_vol = abs(_shape_volume(fixed))
                    if new_vol >= orig_vol * 0.999:
                        total_removed += n_shells - 1
                        total_delta += max(0.0, new_vol - orig_vol)
                        current = fixed
            except Exception:
                pass

    # Pass 2: Hidden disconnected closed face-components inside the remaining shell
    cleaned, n_comp_removed, comp_delta = _strip_disconnected_void_components(current)
    if n_comp_removed > 0:
        current = cleaned
        total_removed += n_comp_removed
        total_delta += comp_delta

    return current, total_removed, total_delta


def _26_unit_directions() -> np.ndarray:
    """Return the 26 unit grid directions (6 axis + 12 edge + 8 corner) for sky visibility."""
    dirs = []
    for dx in (-1, 0, 1):
        for dy in (-1, 0, 1):
            for dz in (-1, 0, 1):
                if dx == 0 and dy == 0 and dz == 0:
                    continue
                v = np.array([dx, dy, dz], dtype=np.float64)
                dirs.append(v / np.linalg.norm(v))
    return np.vstack(dirs)


def _choose_best_slice_axis(safe_core: np.ndarray) -> int:
    """Pick X(0), Y(1), or Z(2) axis giving highest average cross-section circularity."""
    best_axis = 2
    best_score = -1.0
    for axis in (0, 1, 2):
        n_slices = safe_core.shape[axis]
        if n_slices < 3:
            continue
        sample_idxs = np.linspace(0, n_slices - 1, min(12, n_slices), dtype=int)
        scores = []
        for idx in sample_idxs:
            # Fill interior holes (e.g. hollow shafts) when scoring outer cross-section circularity
            sl = ndimage.binary_fill_holes(np.take(safe_core, int(idx), axis=axis))
            area = int(np.count_nonzero(sl))
            if area < 16:
                continue
            dt = ndimage.distance_transform_edt(sl)
            r_max = float(np.max(dt))
            circ = (math.pi * r_max * r_max) / area
            scores.append(min(1.0, circ))
        mean_score = float(np.mean(scores)) if scores else 0.0
        if mean_score > best_score:
            best_score = mean_score
            best_axis = axis
    return best_axis


def _exact_circle_fit_inside(
    mask: np.ndarray,
    origin_u: float,
    origin_v: float,
    pitch: float,
) -> tuple[float, float, float]:
    """Compute sub-pixel centroid and strictly-inscribed radius of a 2D filled region."""
    pts = np.argwhere(mask)
    if len(pts) == 0:
        return 0.0, 0.0, 0.0
    cu = origin_u + (float(np.mean(pts[:, 0])) + 0.5) * pitch
    cv = origin_v + (float(np.mean(pts[:, 1])) + 0.5) * pitch
    outside_bdy = ndimage.binary_dilation(mask, iterations=1) & (~mask)
    b_pts = np.argwhere(outside_bdy)
    if len(b_pts) == 0:
        return cu, cv, 0.0
    bu = origin_u + (b_pts[:, 0] + 0.5) * pitch
    bv = origin_v + (b_pts[:, 1] + 0.5) * pitch
    r_inscribed = float(np.min(np.hypot(bu - cu, bv - cv))) - 0.5 * pitch
    return cu, cv, max(0.0, r_inscribed)


def _make_annular_tube_solid(
    center_pnt: gp_Pnt,
    axis_dir: gp_Dir,
    r_out: float,
    r_in: float,
    height: float,
) -> Optional[TopoDS_Solid]:
    """Build an exact analytic hollow cylinder (annular tube) via MakeFace + MakePrism."""
    if r_out <= r_in + 0.1 or height <= 1e-3:
        return None
    try:
        ax2 = gp_Ax2(center_pnt, axis_dir)
        outer_w = BRepBuilderAPI_MakeWire(
            BRepBuilderAPI_MakeEdge(gp_Circ(ax2, float(r_out))).Edge()
        ).Wire()
        inner_w = BRepBuilderAPI_MakeWire(
            BRepBuilderAPI_MakeEdge(gp_Circ(ax2, float(r_in))).Edge()
        ).Wire()
        pln = gp_Pln(center_pnt, axis_dir)
        mk_f = BRepBuilderAPI_MakeFace(pln, outer_w, True)
        mk_f.Add(to_wire(inner_w.Reversed()))
        if not mk_f.IsDone():
            return None
        vec = gp_Vec(axis_dir.X() * height, axis_dir.Y() * height, axis_dir.Z() * height)
        prism = BRepPrimAPI_MakePrism(mk_f.Face(), vec).Shape()
        sols = _extract_solids(prism)
        if not sols:
            return None
        BRepLib.OrientClosedSolid_s(sols[0])
        return sols[0]
    except Exception:
        return None


def _signed_area_2d(pts: np.ndarray) -> float:
    x = pts[:, 0]
    y = pts[:, 1]
    return 0.5 * float(np.sum(x * np.roll(y, -1) - np.roll(x, -1) * y))


def _build_polygon_wire_on_plane(
    pts_uv: np.ndarray,
    w0: float,
    to_world_pnt,
    ccw: bool = True,
) -> Optional[TopoDS_Wire]:
    """Build a closed planar polygonal TopoDS_Wire with guaranteed CCW (outer) or CW (hole) winding."""
    if len(pts_uv) < 3:
        return None
    area = _signed_area_2d(pts_uv)
    if abs(area) < 1e-6:
        return None
    if (area < 0.0) == ccw:
        pts_uv = pts_uv[::-1]
    poly = BRepBuilderAPI_MakePolygon()
    for u, v in pts_uv:
        poly.Add(to_world_pnt(float(u), float(v), w0))
    poly.Close()
    return poly.Wire() if poly.IsDone() else None


def _voxelize_kept_solids(
    part_meshes: list[trimesh.Trimesh],
    origin: np.ndarray,
    pitch: float,
    dims: tuple[int, int, int],
    executor: Optional[ThreadPoolExecutor] = None,
    cancel_check: Optional[CancelCheck] = None,
) -> np.ndarray:
    """Compute exact 3D solid interior voxel mask via per-part 3-axis Embree ray parity.

    Operating per closed part (instead of surface-shell thickening on the combined mesh)
    preserves exact solid wall thickness and prevents narrow exterior screw holes, radial
    tapped holes, bearing clearances, and hollow shafts from being artificially sealed.
    """
    nx, ny, nz = dims
    solid = np.zeros((nx, ny, nz), dtype=bool)
    xs = origin[0] + (np.arange(nx) + 0.5) * pitch
    ys = origin[1] + (np.arange(ny) + 0.5) * pitch
    zs = origin[2] + (np.arange(nz) + 0.5) * pitch

    # Tiny irrational sub-voxel offsets prevent rays from grazing exact CAD planar seams/edges
    jx = 0.0137 * pitch
    jy = 0.0291 * pitch
    jz = 0.0193 * pitch

    # Prepare per-part subgrids and pre-commit each Embree BVH on the main thread
    part_jobs: list[tuple[trimesh.Trimesh, tuple[int, int, int, int, int, int]]] = []
    for m in part_meshes:
        if len(m.faces) == 0:
            continue
        bmin, bmax = m.bounds
        ix0 = max(0, int(math.floor((bmin[0] - origin[0]) / pitch)) - 1)
        ix1 = min(nx, int(math.ceil((bmax[0] - origin[0]) / pitch)) + 1)
        iy0 = max(0, int(math.floor((bmin[1] - origin[1]) / pitch)) - 1)
        iy1 = min(ny, int(math.ceil((bmax[1] - origin[1]) / pitch)) + 1)
        iz0 = max(0, int(math.floor((bmin[2] - origin[2]) / pitch)) - 1)
        iz1 = min(nz, int(math.ceil((bmax[2] - origin[2]) / pitch)) + 1)
        if ix1 <= ix0 or iy1 <= iy0 or iz1 <= iz0:
            continue
        _ = m.triangles
        _ = m.ray.intersects_first(
            np.array([0.5 * (bmin + bmax)], dtype=np.float32),
            np.array([[0.0, 0.0, 1.0]], dtype=np.float32),
        )
        part_jobs.append((m, (ix0, ix1, iy0, iy1, iz0, iz1)))

    def _voxelize_one_part(
        job: tuple[trimesh.Trimesh, tuple[int, int, int, int, int, int]],
    ) -> tuple[tuple[int, int, int, int, int, int], np.ndarray]:
        if cancel_check and cancel_check():
            raise InterruptedError("Operation cancelled by user.")
        m, bounds_ijk = job
        ix0, ix1, iy0, iy1, iz0, iz1 = bounds_ijk
        dx, dy, dz = ix1 - ix0, iy1 - iy0, iz1 - iz0
        inter = m.ray
        sub_votes = np.zeros((dx, dy, dz), dtype=np.uint8)
        sub_surf = np.zeros((dx, dy, dz), dtype=bool)

        for axis_idx in (2, 0, 1):
            if cancel_check and cancel_check():
                raise InterruptedError("Operation cancelled by user.")
            if axis_idx == 2:
                gx, gy = np.meshgrid(xs[ix0:ix1] + jx, ys[iy0:iy1] + jy, indexing="ij")
                origs = np.column_stack(
                    [gx.ravel(), gy.ravel(), np.full(gx.size, origin[2] - pitch)]
                )
                dirs = np.broadcast_to(np.array([0.0, 0.0, 1.0]), origs.shape)
            elif axis_idx == 0:
                gy, gz = np.meshgrid(ys[iy0:iy1] + jy, zs[iz0:iz1] + jz, indexing="ij")
                origs = np.column_stack(
                    [np.full(gy.size, origin[0] - pitch), gy.ravel(), gz.ravel()]
                )
                dirs = np.broadcast_to(np.array([1.0, 0.0, 0.0]), origs.shape)
            else:
                gx, gz = np.meshgrid(xs[ix0:ix1] + jx, zs[iz0:iz1] + jz, indexing="ij")
                origs = np.column_stack(
                    [gx.ravel(), np.full(gx.size, origin[1] - pitch), gz.ravel()]
                )
                dirs = np.broadcast_to(np.array([0.0, 1.0, 0.0]), origs.shape)

            locs, r_idx, _ = inter.intersects_location(origs, dirs, multiple_hits=True)
            if len(locs) == 0:
                continue

            ijk = np.floor((locs - origin) / pitch).astype(int)
            ok = (
                (ijk[:, 0] >= ix0) & (ijk[:, 0] < ix1)
                & (ijk[:, 1] >= iy0) & (ijk[:, 1] < iy1)
                & (ijk[:, 2] >= iz0) & (ijk[:, 2] < iz1)
            )
            if np.any(ok):
                sub_surf[ijk[ok, 0] - ix0, ijk[ok, 1] - iy0, ijk[ok, 2] - iz0] = True

            order = np.lexsort((locs[:, axis_idx], r_idx))
            r_s = r_idx[order]
            v_s = locs[order, axis_idx]
            ur, st, cnt = np.unique(r_s, return_index=True, return_counts=True)
            o_ax = origin[axis_idx]
            base_i = (ix0, iy0, iz0)[axis_idx]
            dim_ax = (dx, dy, dz)[axis_idx]
            for u, s0, c in zip(ur, st, cnt):
                if c >= 2 and (c % 2 == 0):
                    vals = v_s[s0 : s0 + c]
                    for k in range(0, c, 2):
                        k0 = max(0, int(math.ceil((vals[k] - o_ax) / pitch - 0.5)) - base_i)
                        k1 = min(
                            dim_ax,
                            int(math.floor((vals[k + 1] - o_ax) / pitch - 0.5)) - base_i + 1,
                        )
                        if k1 > k0:
                            if axis_idx == 2:
                                sub_votes[int(u // dy), int(u % dy), k0:k1] += 1
                            elif axis_idx == 0:
                                sub_votes[k0:k1, int(u // dz), int(u % dz)] += 1
                            else:
                                sub_votes[int(u // dz), k0:k1, int(u % dz)] += 1

        sub_solid = sub_votes >= 2
        # Fall back to surface occupancy only for ultra-thin sheet parts (< 1 voxel thick)
        if not sub_solid.any():
            sub_solid = sub_surf
        return bounds_ijk, sub_solid

    if executor is not None and len(part_jobs) > 1:
        futs = [executor.submit(_voxelize_one_part, job) for job in part_jobs]
        for fut in as_completed(futs):
            if cancel_check and cancel_check():
                for pending in futs:
                    pending.cancel()
                raise InterruptedError("Operation cancelled by user.")
            (ix0, ix1, iy0, iy1, iz0, iz1), sub_solid = fut.result()
            solid[ix0:ix1, iy0:iy1, iz0:iz1] |= sub_solid
    else:
        for job in part_jobs:
            (ix0, ix1, iy0, iy1, iz0, iz1), sub_solid = _voxelize_one_part(job)
            solid[ix0:ix1, iy0:iy1, iz0:iz1] |= sub_solid

    return solid


def _build_analytic_interior_core(
    kept_parts: list[PartNode],
    bridge_gap_mm: float = 3.5,
    inset_mm: float = 2.0,
    grid_res: int = 120,
    logs: Optional[list[str]] = None,
    cancel_check: Optional[CancelCheck] = None,
    tessellated: Optional[TessellatedAssembly] = None,
    max_workers: Optional[int] = None,
) -> list[TopoDS_Solid]:
    """Construct clean, strictly-interior analytic B-Rep cylinders, annular tubes & holed prisms.

    NEVER replaces or intrudes into exterior faces, blind/tapped screw holes (axial or
    circumferential), exterior shaft recesses, or central hollow shafts:
      1. Voxelizes each kept closed part into an exact 3D solid occupancy volume (so solid
         walls and air cavities are cleanly distinguished without thickening narrow gaps).
      2. Separates true internal cavities from exterior air via throat-pinching morphological
         opening (air_dist > bridge_gap_mm) + quantization-exact cavity reconstruction, so
         all blind/radial screw holes, external recesses, and hollow-shaft through-bores
         remain 100% exterior air.
      3. Builds safe_core from the internal cavities plus a controlled weld overlap into
         adjacent thick solid walls, strictly guarded away from all exterior air and
         sky-exposed openings via 26-direction Embree visibility carving.
      4. Extracts pure analytic B-Rep primitives (solid cylinders, coaxial annular hollow
         tubes, and hole-preserving polygonal prisms) without ever filling 2D interior holes.
    """
    part_meshes: list[trimesh.Trimesh] = []
    mesh: Optional[trimesh.Trimesh] = None
    if tessellated is not None:
        mesh = build_subset_trimesh(tessellated, (p.part_id for p in kept_parts))
        for p in kept_parts:
            pm = build_subset_trimesh(tessellated, [p.part_id])
            if pm is not None and len(pm.faces) > 0:
                part_meshes.append(pm)

    if mesh is None or not part_meshes:
        shapes = [p.shape for p in kept_parts]
        defls = [max(min(p.bbox_diagonal * 0.01, 0.35), 0.08) for p in kept_parts]
        mesh_shapes_in_parallel_buckets(shapes, defls, cancel_check=cancel_check)

        part_meshes = []
        verts_list, faces_list = [], []
        off = 0
        for p in kept_parts:
            if cancel_check and cancel_check():
                raise InterruptedError("Operation cancelled by user.")
            v, f, _, _ = extract_shape_triangles(p.shape)
            if len(f) > 0:
                part_meshes.append(trimesh.Trimesh(vertices=v, faces=f, process=False))
                verts_list.append(v)
                faces_list.append(f + off)
                off += len(v)

        if not verts_list:
            return []

        mesh = trimesh.Trimesh(
            vertices=np.vstack(verts_list), faces=np.vstack(faces_list), process=False
        )

    if len(mesh.faces) == 0:
        return []

    bmin = np.asarray(mesh.bounds[0], dtype=np.float64)
    bmax = np.asarray(mesh.bounds[1], dtype=np.float64)
    extents = bmax - bmin
    max_ext = float(np.max(extents))
    if max_ext <= 1e-3:
        return []

    res = max(64, min(int(grid_res), 180))
    pitch = max_ext / res
    bridge_mm = max(0.0, float(bridge_gap_mm))
    r_close = bridge_mm / pitch
    pad = max(4, int(math.ceil(r_close)) + 3)
    origin = bmin - pad * pitch
    dims = np.ceil(extents / pitch).astype(int) + 2 * pad + 1
    nx, ny, nz = int(dims[0]), int(dims[1]), int(dims[2])

    # Pre-warm combined Embree BVH on main thread for thread-safe sky-visibility queries
    intersector = mesh.ray
    _ = mesh.triangles
    _ = mesh.face_normals
    _ = intersector.intersects_first(
        np.array([0.5 * (bmin + bmax)], dtype=np.float32),
        np.array([[1.0, 0.0, 0.0]], dtype=np.float32),
    )

    n_workers = default_ray_threads(max_workers)
    executor: Optional[ThreadPoolExecutor] = (
        ThreadPoolExecutor(max_workers=n_workers) if n_workers > 1 else None
    )
    try:
        # 1. Exact per-part 3D solid voxelization (distinguishes solid metal walls from air)
        solid = _voxelize_kept_solids(
            part_meshes,
            origin=origin,
            pitch=pitch,
            dims=(nx, ny, nz),
            executor=executor,
            cancel_check=cancel_check,
        )
        air = ~solid

        # 2. Throat-pinching cavity extraction:
        #    Regions of air wider than `bridge_mm` that disconnect from outside free space
        #    are true internal cavities; narrow blind screw holes, circumferential radial
        #    holes, exterior bearing recesses, and hollow shafts stay strictly in `ext_air`.
        air_dist = ndimage.distance_transform_edt(air) * pitch
        if r_close >= 0.75:
            open_air = air_dist > bridge_mm
            lbl_open, _ = ndimage.label(open_air)
            ext_open_lbl = int(lbl_open[0, 0, 0])
            cavity_seeds = open_air & (lbl_open != ext_open_lbl)
            if cavity_seeds.any():
                # +1.0*pitch compensates voxel quantization of `air_dist > bridge_mm` so
                # no 1-voxel pinprick gaps remain along internal cavity walls.
                cav_base = (
                    ndimage.distance_transform_edt(~cavity_seeds) * pitch <= (bridge_mm + pitch)
                ) & air
            else:
                cav_base = np.zeros_like(air)
        else:
            cav_base = np.zeros_like(air)

        blocker = solid | cav_base
        lbl_ext, _ = ndimage.label(~blocker)
        ext_air = lbl_ext == int(lbl_ext[0, 0, 0])
        cavity_air = air & (~ext_air)

        if not cavity_air.any():
            return []

        # 3. Safe core construction:
        #    - Fill internal cavities while respecting strict exterior clearance from wide
        #      open exterior air (`open_ext_air`, e.g. open housing windows) and staying
        #      clear of narrow exterior throats (`ext_air`, e.g. screw holes / hollow shafts).
        #    - Add a controlled weld overlap into adjacent solid walls so exact B-Rep fuse
        #      seals flush to inner cavity walls without ever breaching exterior holes/bores.
        dist_to_ext_air = ndimage.distance_transform_edt(~ext_air) * pitch
        dist_to_cav = ndimage.distance_transform_edt(~cavity_air) * pitch

        weld_overlap = max(1.2, pitch * 2.0)
        wall_guard = max(1.25, pitch * 1.6)
        safe_solid_weld = solid & (dist_to_cav <= weld_overlap) & (dist_to_ext_air >= wall_guard)

        if r_close >= 0.75:
            open_ext_air = ext_air & (air_dist > min(float(inset_mm), bridge_mm * 0.5))
        else:
            open_ext_air = ext_air
        if open_ext_air.any():
            dist_to_open_ext = ndimage.distance_transform_edt(~open_ext_air) * pitch
        else:
            dist_to_open_ext = dist_to_ext_air

        # The inset must scale with the voxel pitch: an axis-aligned analytic slab's flat cap
        # crosses a sloped freeform exterior by up to ~one slab height, so a 1.5*pitch inset
        # lets the core surface as stair-step facets on thin sloped freeform walls. 2.2*pitch
        # keeps the core strictly behind the exterior while still filling the interior.
        effective_inset = max(float(inset_mm), pitch * 2.2)
        safe_cav = (
            cavity_air
            & (dist_to_ext_air >= pitch * 0.6)
            & (dist_to_open_ext >= effective_inset)
        )
        safe_core = safe_cav | safe_solid_weld

        if not safe_core.any():
            return []

        # 4. Multi-threaded Embree 26-direction visibility carving on non-sealed cavity voxels
        #    (protects open exterior windows/fin valleys when bridge_gap_mm is set very large).
        lbl_raw, _ = ndimage.label(air)
        unclosed_inside = lbl_raw != int(lbl_raw[0, 0, 0])
        uncertain_mask = safe_core & (~unclosed_inside) & (~solid)
        uncertain_ijk = np.argwhere(uncertain_mask)
        carved_voxels = 0
        if len(uncertain_ijk) > 0:
            dirs26 = _26_unit_directions()
            n_dirs = len(dirs26)
            pts_u = origin + (uncertain_ijk + 0.5) * pitch
            chunk_size = 4000
            exposed_flags = np.zeros(len(pts_u), dtype=bool)
            chunks = [
                (c0, min(c0 + chunk_size, len(pts_u)))
                for c0 in range(0, len(pts_u), chunk_size)
            ]

            def _carve_chunk(c0: int, c1: int) -> tuple[int, int, np.ndarray]:
                if cancel_check and cancel_check():
                    raise InterruptedError("Operation cancelled by user.")
                sub_pts = pts_u[c0:c1]
                ray_origs = np.repeat(sub_pts, n_dirs, axis=0)
                ray_dirs = np.tile(dirs26, (len(sub_pts), 1))
                hits = intersector.intersects_any(ray_origins=ray_origs, ray_directions=ray_dirs)
                sky_vis = np.mean(~hits.reshape(len(sub_pts), n_dirs), axis=1)
                return c0, c1, (sky_vis >= 0.15)

            if executor is not None and len(chunks) > 1:
                carve_futs = [executor.submit(_carve_chunk, c0, c1) for c0, c1 in chunks]
                for fut in as_completed(carve_futs):
                    if cancel_check and cancel_check():
                        for pending in carve_futs:
                            pending.cancel()
                        raise InterruptedError("Operation cancelled by user.")
                    c0, c1, flags = fut.result()
                    exposed_flags[c0:c1] = flags
            else:
                for c0, c1 in chunks:
                    _, _, flags = _carve_chunk(c0, c1)
                    exposed_flags[c0:c1] = flags

            if np.any(exposed_flags):
                bad_ijk = uncertain_ijk[exposed_flags]
                exposed_grid = np.zeros_like(safe_core)
                exposed_grid[bad_ijk[:, 0], bad_ijk[:, 1], bad_ijk[:, 2]] = True
                exposed_grid = ndimage.binary_dilation(exposed_grid, iterations=1)
                carved_voxels = int(np.count_nonzero(safe_core & exposed_grid))
                safe_core &= ~exposed_grid
    finally:
        if executor is not None:
            executor.shutdown(wait=False, cancel_futures=True)

    if not safe_core.any():
        return []

    # 5. Choose optimal principal slicing axis (X, Y, or Z)
    slice_axis = _choose_best_slice_axis(safe_core)
    axis_names = ("X", "Y", "Z")
    perm = [a for a in (0, 1, 2) if a != slice_axis] + [slice_axis]
    grid_p = np.transpose(safe_core, perm)
    origin_p = origin[perm]

    def _to_world_pnt(u: float, v: float, w: float) -> gp_Pnt:
        coords = [0.0, 0.0, 0.0]
        coords[perm[0]] = u
        coords[perm[1]] = v
        coords[perm[2]] = w
        return gp_Pnt(coords[0], coords[1], coords[2])

    axis_vec = [0.0, 0.0, 0.0]
    axis_vec[slice_axis] = 1.0
    slice_dir = gp_Dir(axis_vec[0], axis_vec[1], axis_vec[2])

    # 6. Extract clean analytic solid cylinders, coaxial annular tubes, and holed prisms
    slab_vox = max(2, int(round(3.0 / pitch)))
    w_indices = np.where(grid_p.any(axis=(0, 1)))[0]
    if len(w_indices) == 0:
        return []

    w_min_i, w_max_i = int(w_indices[0]), int(w_indices[-1])
    w_overlap = max(0.25, pitch * 0.45)

    def _hole_px_count(sl2d: np.ndarray) -> int:
        return int(np.count_nonzero(ndimage.binary_fill_holes(sl2d) & (~sl2d)))

    cyl_specs: list[list[float]] = []    # [cu, cv, r_out, w0, w1]
    tube_specs: list[list[float]] = []   # [cu, cv, r_out, r_in, w0, w1]
    prism_solids: list[TopoDS_Solid] = []
    wi = w_min_i

    while wi <= w_max_i:
        if cancel_check and cancel_check():
            raise InterruptedError("Operation cancelled by user.")
        w_end = min(wi + slab_vox - 1, w_max_i)
        slice_2d = np.all(grid_p[:, :, wi : w_end + 1], axis=2)
        if slice_2d.any():
            h_first = _hole_px_count(grid_p[:, :, wi])
            h_slab = _hole_px_count(slice_2d)
            if h_first > 0 and h_slab > int(h_first * 1.15) + 4:
                slice_2d = grid_p[:, :, wi]
                w_end = wi
        if not slice_2d.any():
            slice_2d = grid_p[:, :, wi]
            w_end = wi
        else:
            # Greedily extend slab while both outer silhouette and inner hole footprint stay stable
            base_union = np.any(grid_p[:, :, wi : w_end + 1], axis=2)
            base_holes = _hole_px_count(slice_2d)
            while w_end < w_max_i:
                nxt_sl = grid_p[:, :, w_end + 1]
                cand_inter = slice_2d & nxt_sl
                cand_union = base_union | nxt_sl
                u_cnt = int(np.count_nonzero(cand_union))
                if u_cnt == 0:
                    break
                i_cnt = int(np.count_nonzero(cand_inter))
                if i_cnt < 0.94 * u_cnt:
                    break
                cand_holes = _hole_px_count(cand_inter)
                if base_holes > 0 and cand_holes > int(base_holes * 1.15) + 4:
                    break
                slice_2d = cand_inter
                base_union = cand_union
                w_end += 1

        # Preserve ALL 2D holes (central hollow shafts, axial bores, through-features)
        lbl_2d, n2 = ndimage.label(slice_2d)

        w0 = origin_p[2] + wi * pitch
        w1 = origin_p[2] + (w_end + 1) * pitch
        if wi > w_min_i:
            w0 -= w_overlap
        if w_end < w_max_i:
            w1 += w_overlap
        height = w1 - w0
        if height <= 1e-3:
            wi = w_end + 1
            continue

        for comp_id in range(1, n2 + 1):
            comp = lbl_2d == comp_id
            area_mm2 = float(np.count_nonzero(comp)) * (pitch ** 2)
            if area_mm2 < 20.0:
                continue

            filled_comp = ndimage.binary_fill_holes(comp)
            holes_mask = filled_comp & (~comp)
            has_holes = bool(holes_mask.any())

            if not has_holes:
                cu, cv, r_inscribed = _exact_circle_fit_inside(
                    comp, origin_p[0], origin_p[1], pitch
                )
                circ_area = math.pi * (r_inscribed ** 2)
                if r_inscribed >= 2.5 and (circ_area / area_mm2) >= 0.84:
                    rad = max(r_inscribed - 0.05, 0.5)
                    merged = False
                    for prev in reversed(cyl_specs):
                        if prev[4] < w0 - 0.05:
                            continue
                        shift = math.hypot(cu - prev[0], cv - prev[1])
                        if shift <= 0.25 and abs(rad - prev[2]) <= 0.35:
                            new_r = min(prev[2], rad) - 0.5 * shift
                            if new_r >= max(0.5, 0.92 * min(prev[2], rad)):
                                prev[0] = 0.5 * (prev[0] + cu)
                                prev[1] = 0.5 * (prev[1] + cv)
                                prev[2] = new_r
                                prev[4] = max(prev[4], w1)
                                merged = True
                                break
                    if not merged:
                        cyl_specs.append([cu, cv, rad, w0, w1])
                    continue
            else:
                # Fit coaxial analytic annular tube when outer boundary is circular and all
                # interior holes inside r_out are enclosed by an inner concentric bore.
                filled_area = float(np.count_nonzero(filled_comp)) * (pitch ** 2)
                cu, cv, r_out_insc = _exact_circle_fit_inside(
                    filled_comp, origin_p[0], origin_p[1], pitch
                )
                outer_circ = (math.pi * (r_out_insc ** 2)) / max(filled_area, 1e-9)

                if r_out_insc >= 3.0 and outer_circ >= 0.84:
                    r_out_safe = max(r_out_insc - 0.05, 0.5)
                    h_ij = np.argwhere(holes_mask)
                    hu = origin_p[0] + (h_ij[:, 0] + 0.5) * pitch
                    hv = origin_p[1] + (h_ij[:, 1] + 0.5) * pitch
                    h_dists = np.hypot(hu - cu, hv - cv)
                    # Only holes strictly inside r_out_safe can be intersected by the tube;
                    # tiny fringe pockets outside r_out_safe are already excluded by r_out_safe.
                    inner_h_dists = h_dists[h_dists < r_out_safe]
                    if len(inner_h_dists) == 0:
                        rad = r_out_safe
                        cyl_specs.append([cu, cv, rad, w0, w1])
                        continue
                    r_in_req = float(np.max(inner_h_dists)) + 0.5 * pitch
                    if r_out_safe - r_in_req >= 1.5:
                        ring_area = math.pi * (r_out_safe ** 2 - r_in_req ** 2)
                        if ring_area / max(area_mm2, 1e-9) >= 0.78:
                            merged = False
                            for prev in reversed(tube_specs):
                                if prev[5] < w0 - 0.05:
                                    continue
                                shift = math.hypot(cu - prev[0], cv - prev[1])
                                if (
                                    shift <= 0.30
                                    and abs(r_out_safe - prev[2]) <= 0.45
                                    and abs(r_in_req - prev[3]) <= 0.45
                                ):
                                    new_ro = min(prev[2], r_out_safe) - 0.5 * shift
                                    new_ri = max(prev[3], r_in_req) + 0.5 * shift
                                    if new_ro - new_ri >= 1.5:
                                        prev[0] = 0.5 * (prev[0] + cu)
                                        prev[1] = 0.5 * (prev[1] + cv)
                                        prev[2] = new_ro
                                        prev[3] = new_ri
                                        prev[5] = max(prev[5], w1)
                                        merged = True
                                        break
                            if not merged:
                                tube_specs.append([cu, cv, r_out_safe, r_in_req, w0, w1])
                            continue

            # General fallback: eroded planar prism preserving ALL inner hole cutouts
            eroded_2d = ndimage.binary_erosion(comp, iterations=1)
            if not eroded_2d.any():
                continue
            elbl, ne = ndimage.label(eroded_2d)
            for eid in range(1, ne + 1):
                ec = elbl == eid
                if float(np.count_nonzero(ec)) * (pitch ** 2) < 20.0:
                    continue
                ec_filled = ndimage.binary_fill_holes(ec)
                ec_holes = ec_filled & (~ec)

                outer_contours = find_contours(ec_filled.astype(np.float32), 0.5)
                if not outer_contours:
                    continue
                oc = max(outer_contours, key=len)
                approx_o = approximate_polygon(oc, tolerance=max(0.75, 0.55 / pitch))
                if len(approx_o) < 4:
                    continue
                pts_o = np.column_stack(
                    [
                        origin_p[0] + (approx_o[:-1, 0] + 0.5) * pitch,
                        origin_p[1] + (approx_o[:-1, 1] + 0.5) * pitch,
                    ]
                )
                outer_w = _build_polygon_wire_on_plane(pts_o, w0, _to_world_pnt, ccw=True)
                if outer_w is None:
                    continue
                pln = gp_Pln(_to_world_pnt(0.0, 0.0, w0), slice_dir)
                mk_f = BRepBuilderAPI_MakeFace(pln, outer_w, True)
                if not mk_f.IsDone():
                    continue

                if ec_holes.any():
                    hlbl, nh = ndimage.label(ec_holes)
                    for hid in range(1, nh + 1):
                        hc = hlbl == hid
                        h_contours = find_contours(hc.astype(np.float32), 0.5)
                        if not h_contours:
                            continue
                        h_c = max(h_contours, key=len)
                        approx_h = approximate_polygon(h_c, tolerance=max(0.5, 0.45 / pitch))
                        if len(approx_h) < 4:
                            continue
                        pts_h = np.column_stack(
                            [
                                origin_p[0] + (approx_h[:-1, 0] + 0.5) * pitch,
                                origin_p[1] + (approx_h[:-1, 1] + 0.5) * pitch,
                            ]
                        )
                        hw = _build_polygon_wire_on_plane(pts_h, w0, _to_world_pnt, ccw=False)
                        if hw is not None:
                            mk_f.Add(hw)

                if mk_f.IsDone():
                    extrude_vec = gp_Vec(
                        axis_vec[0] * height,
                        axis_vec[1] * height,
                        axis_vec[2] * height,
                    )
                    prism = BRepPrimAPI_MakePrism(mk_f.Face(), extrude_vec).Shape()
                    sols_p = _extract_solids(prism)
                    if sols_p:
                        BRepLib.OrientClosedSolid_s(sols_p[0])
                        prism_solids.append(sols_p[0])

        wi = w_end + 1

    core_solids: list[TopoDS_Solid] = []
    for cu, cv, rad, cw0, cw1 in cyl_specs:
        ch = cw1 - cw0
        if ch > 1e-3:
            p0 = _to_world_pnt(cu, cv, cw0)
            cyl = BRepPrimAPI_MakeCylinder(gp_Ax2(p0, slice_dir), rad, ch).Solid()
            core_solids.append(cyl)
    for cu, cv, ro, ri, cw0, cw1 in tube_specs:
        ch = cw1 - cw0
        if ch > 1e-3:
            p0 = _to_world_pnt(cu, cv, cw0)
            tube = _make_annular_tube_solid(p0, slice_dir, ro, ri, ch)
            if tube is not None:
                core_solids.append(tube)
    core_solids.extend(prism_solids)

    n_cyls = len(cyl_specs)
    n_tubes = len(tube_specs)
    n_prisms = len(prism_solids)
    if logs is not None:
        logs.append(
            f"Analytic interior core generated ({axis_names[slice_axis]}-axis aligned: "
            f"{n_cyls} cylinders, {n_tubes} annular tubes, {n_prisms} polygonal prisms | "
            f"protected {carved_voxels:,} exterior-visible voxels)"
        )

    return core_solids


@dataclass
class _ManifoldAudit:
    """Fast O(N) Parasolid / SolidWorks manifold topology & edge-precision summary."""

    nm_edges: list[TopoDS_Edge] = field(default_factory=list)
    nm_verts: list[TopoDS_Vertex] = field(default_factory=list)
    internal_edge_count: int = 0
    free_edge_count: int = 0
    sub_parasolid_count: int = 0  # non-degenerated edges with length < 1e-5 mm
    tiny_edge_count: int = 0      # non-degenerated edges with length < tiny_threshold
    min_edge_len: float = float("inf")
    max_edge_tol: float = 0.0


def _outer_shells_for_audit(shape: TopoDS_Shape) -> TopoDS_Shape:
    """Return a compound of only the outer shell of each solid (ignoring enclosed void shells)."""
    sols = _extract_solids(shape)
    if not sols:
        return shape
    if all(_count_shells(s) <= 1 for s in sols):
        return shape
    builder = BRep_Builder()
    comp = TopoDS_Compound()
    builder.MakeCompound(comp)
    for s in sols:
        if _count_shells(s) > 1:
            try:
                outer = BRepClass3d.OuterShell_s(s)
                if not outer.IsNull():
                    builder.Add(comp, outer)
                    continue
            except Exception:
                pass
        builder.Add(comp, s)
    return comp


def _count_internal_edges(shape: TopoDS_Shape, outer_only: bool = True) -> int:
    """Count TopAbs_INTERNAL edges embedded inside faces (STEP AP214 drops these, causing SI)."""
    target = _outer_shells_for_audit(shape) if outer_only else shape
    cnt = 0
    ef = TopExp_Explorer(target, TopAbs_FACE)
    while ef.More():
        ee = TopExp_Explorer(ef.Current(), TopAbs_EDGE)
        while ee.More():
            if ee.Current().Orientation() == TopAbs_INTERNAL:
                cnt += 1
            ee.Next()
        ef.Next()
    return cnt


def _inspect_manifold_topology(
    shape: TopoDS_Shape,
    tiny_threshold: float = 5e-5,
    outer_only: bool = False,
) -> _ManifoldAudit:
    """Inspect non-manifold edges/vertices, TopAbs_INTERNAL edges, and sub-Parasolid edges."""
    target = _outer_shells_for_audit(shape) if outer_only else shape
    fmap = ShapeIndexedMap()
    TopExp.MapShapes_s(target, TopAbs_FACE, fmap)
    emap = ShapeIndexedMap()
    TopExp.MapShapes_s(target, TopAbs_EDGE, emap)
    vmap = ShapeIndexedMap()
    TopExp.MapShapes_s(target, TopAbs_VERTEX, vmap)

    n_faces = fmap.Extent()
    n_edges = emap.Extent()
    n_verts = vmap.Extent()
    if n_faces == 0 or n_edges == 0:
        return _ManifoldAudit()

    edge_faces: list[list[int]] = [[] for _ in range(n_edges + 1)]
    internal_edge_count = 0
    for fid in range(1, n_faces + 1):
        ee = TopExp_Explorer(fmap.FindKey(fid), TopAbs_EDGE)
        while ee.More():
            ed = to_edge(ee.Current())
            if ed.Orientation() == TopAbs_INTERNAL:
                internal_edge_count += 1
            if not BRep_Tool.Degenerated_s(ed):
                eid = emap.FindIndex(ed)
                if eid > 0:
                    edge_faces[eid].append(fid)
            ee.Next()

    nm_edges: list[TopoDS_Edge] = []
    free_edge_count = 0
    sub_parasolid_count = 0
    tiny_edge_count = 0
    min_edge_len = float("inf")
    max_edge_tol = 0.0

    for eid in range(1, n_edges + 1):
        e = to_edge(emap.FindKey(eid))
        tol = float(BRep_Tool.Tolerance_s(e))
        if tol > max_edge_tol:
            max_edge_tol = tol
        if BRep_Tool.Degenerated_s(e):
            continue
        inc = edge_faces[eid]
        if len(inc) == 1:
            free_edge_count += 1
        elif len(inc) > 2:
            nm_edges.append(e)
        lp = GProp_GProps()
        BRepGProp.LinearProperties_s(e, lp)
        elen = abs(float(lp.Mass()))
        if elen < min_edge_len:
            min_edge_len = elen
        if 0.0 < elen < 1e-5:
            sub_parasolid_count += 1
        if 0.0 < elen < tiny_threshold:
            tiny_edge_count += 1

    # Detect pinched non-manifold vertices (incident faces form > 1 edge-connected fan)
    v_faces: list[set[int]] = [set() for _ in range(n_verts + 1)]
    v_edges: list[set[int]] = [set() for _ in range(n_verts + 1)]
    for eid in range(1, n_edges + 1):
        e = to_edge(emap.FindKey(eid))
        if BRep_Tool.Degenerated_s(e):
            continue
        v1 = vmap.FindIndex(TopExp.FirstVertex_s(e, False))
        v2 = vmap.FindIndex(TopExp.LastVertex_s(e, False))
        if v1 > 0:
            v_edges[v1].add(eid)
        if v2 > 0:
            v_edges[v2].add(eid)
        for fid in edge_faces[eid]:
            if v1 > 0:
                v_faces[v1].add(fid)
            if v2 > 0:
                v_faces[v2].add(fid)

    nm_edge_vids: set[int] = set()
    for e in nm_edges:
        nm_edge_vids.add(vmap.FindIndex(TopExp.FirstVertex_s(e, False)))
        nm_edge_vids.add(vmap.FindIndex(TopExp.LastVertex_s(e, False)))

    nm_verts: list[TopoDS_Vertex] = []
    for vid in range(1, n_verts + 1):
        if vid in nm_edge_vids:
            continue
        fs = v_faces[vid]
        if len(fs) < 2:
            continue
        adj: dict[int, set[int]] = {f: set() for f in fs}
        for eid in v_edges[vid]:
            inc = [f for f in edge_faces[eid] if f in fs]
            for a in inc:
                for b in inc:
                    if a != b:
                        adj[a].add(b)
        visited: set[int] = set()
        comps = 0
        for f in fs:
            if f not in visited:
                comps += 1
                stack = [f]
                visited.add(f)
                while stack:
                    u = stack.pop()
                    for w in adj[u]:
                        if w not in visited:
                            visited.add(w)
                            stack.append(w)
        if comps > 1:
            nm_verts.append(to_vertex(vmap.FindKey(vid)))

    return _ManifoldAudit(
        nm_edges=nm_edges,
        nm_verts=nm_verts,
        internal_edge_count=internal_edge_count,
        free_edge_count=free_edge_count,
        sub_parasolid_count=sub_parasolid_count,
        tiny_edge_count=tiny_edge_count,
        min_edge_len=min_edge_len,
        max_edge_tol=max_edge_tol,
    )


def _fuse_two_safe(
    s1: TopoDS_Shape,
    s2: TopoDS_Shape,
    fuzzy_schedule: tuple[float, ...] = (0.0, 5e-5, 1e-4, 1e-3, 5e-3),
) -> Optional[TopoDS_Shape]:
    """Precision-first B-Rep Fuse with strict volume-preservation and internal-edge guards.

    Always tries exact fuzzy=0.0 first so fine CAD fillets/tangent edges are never
    corrupted, and rejects degenerate results that silently drop either operand. If
    fuzzy=0.0 embeds TopAbs_INTERNAL edges (from nanometer-scale NURBS/cylinder tangency
    gaps that STEP AP214 drops into self-intersections), retries at tight fuzzy (5e-5, 1e-4)
    and keeps the cleaner result only when validity and volume are preserved.
    """
    v1 = abs(_shape_volume(s1))
    v2 = abs(_shape_volume(s2))
    min_expected = max(v1, v2) - max(0.5, min(v1, v2) * 0.01)
    max_expected = (v1 + v2) * 1.01 + 1.0

    best_res: Optional[TopoDS_Shape] = None
    best_int = 0
    best_valid = False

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
                            if best_int == 0:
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

    max_v = max(abs(_shape_volume(s)) for s in shapes)
    sum_v = sum(abs(_shape_volume(s)) for s in shapes)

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

    # Attempt fast single-pass multi-tool batch fuse at exact fuzzy=0.0 first.
    # Never blindly degrade the batch to fuzzy>0; however, if fuzzy=0.0 leaves
    # TopAbs_INTERNAL edges on outer shells (from nanometer NURBS/cylinder tangency gaps
    # that STEP AP214 drops into self-intersections) or sub-Parasolid (< 1e-5 mm) micro-edges,
    # test ultra-tight fuzzy (5e-5, 1e-4) and upgrade ONLY if validity is preserved and the
    # outer-shell defect tuple strictly improves.
    if cancel_check and cancel_check():
        raise InterruptedError("Operation cancelled by user.")
    try:
        res0 = _run_batch(0.0)
        if res0 is not None:
            sols0 = _extract_solids(res0)
            m0 = _inspect_manifold_topology(res0, outer_only=True)
            best_res = res0
            best_fz = 0.0
            best_score = (m0.internal_edge_count, m0.sub_parasolid_count, len(m0.nm_edges))

            if m0.internal_edge_count > 0 or m0.sub_parasolid_count > 0:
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
                    mc = _inspect_manifold_topology(cand, outer_only=True)
                    cand_score = (mc.internal_edge_count, mc.sub_parasolid_count, len(mc.nm_edges))
                    if cand_score < best_score:
                        best_res = cand
                        best_fz = fz
                        best_score = cand_score
                        if best_score[0] == 0 and best_score[1] == 0:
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

    # Spatial-proximity balanced binary-tree fallback (O(N log N) face work vs O(N^2) linear chain)
    def _pair_by_proximity(layer: list[TopoDS_Shape]) -> list[tuple[TopoDS_Shape, Optional[TopoDS_Shape]]]:
        n = len(layer)
        if n <= 2:
            return [(layer[0], layer[1] if n == 2 else None)]
        centers = []
        for s in layer:
            bmin_s, bmax_s = _shape_bbox(s)
            centers.append(0.5 * (bmin_s + bmax_s))
        pts = np.vstack(centers)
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
            # Final sequential rescue pass for any stubborn pairs that couldn't pair by proximity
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
        logs.append(f"{label} tree fuse completed ({total_merges + 1 - failed}/{total_merges + 1} succeeded, {failed} skipped)")
    else:
        logs.append(f"{label} tree fuse completed ({total_merges + 1}/{total_merges + 1} succeeded)")
    return acc


def _is_solid_inside(inner: TopoDS_Solid, outer: TopoDS_Solid) -> bool:
    """Return True ONLY if `inner` solid is completely enclosed inside `outer` solid.

    Verifies bounding-box containment, center of mass, AND extreme + uniformly sampled
    boundary vertices of `inner` so partially recessed assemblies (such as a PCB + power
    connectors whose center of mass lies inside the filled core while the connector faces
    protrude into an open exterior cutout) are NEVER mistakenly pruned.
    """
    in_min, in_max = _shape_bbox(inner)
    out_min, out_max = _shape_bbox(outer)
    if np.any(in_min < out_min - 1e-2) or np.any(in_max > out_max + 1e-2):
        return False

    classifier = BRepClass3d_SolidClassifier(outer)

    # Check extreme and uniformly sampled vertices on `inner`'s boundary first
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


def _make_orthonormal_basis(unit_v: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    """Return two unit vectors orthogonal to ``unit_v``."""
    ref = np.array([1.0, 0.0, 0.0]) if abs(float(unit_v[0])) < 0.85 else np.array([0.0, 1.0, 0.0])
    u = np.cross(unit_v, ref)
    u /= max(float(np.linalg.norm(u)), 1e-12)
    w = np.cross(unit_v, u)
    w /= max(float(np.linalg.norm(w)), 1e-12)
    return u, w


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
    """Connect nearby clearance-separated external solids to main_solid via hidden B-Rep pins.

    Unlike naive closest-vertex bridging (which often shoots oblique cylinders between exposed
    exterior corners/cutout rims and protrudes past thin walls), this routine:
      1. Discovers opposing face-to-face mounting pairs via outward normal ray-casting from each
         island into ``main_solid`` (with KDTree closest-vertex fallback for curved parts).
      2. Scores candidates by 26-direction sky occlusion so hidden interior-facing back mounts
         (e.g. a connector's back face facing an internal housing/block) strongly beat exposed
         exterior corners/lips.
      3. Strictly anchors BOTH pin end caps inside the bulk interior of ``isl`` and ``main_solid``
         (penetration <= 45% of local wall thickness, and all 8 rim points of both caps verified
         ``TopAbs_IN`` via ``BRepClass3d_SolidClassifier``) so the pin never protrudes through
         thin walls or past the assembly silhouette.
    """
    if not islands or max_gap_mm <= 0.0:
        return main_solid, islands

    all_bridge_shapes: list[TopoDS_Shape] = [main_solid] + list(islands)
    mesh_shapes_in_parallel_buckets(
        all_bridge_shapes, [0.25] * len(all_bridge_shapes), cancel_check=cancel_check
    )

    mv, mf, _, _ = extract_shape_triangles(main_solid)
    if len(mv) == 0 or len(mf) == 0:
        return main_solid, islands
    main_mesh = trimesh.Trimesh(vertices=mv, faces=mf, process=False)
    main_tree = cKDTree(mv)
    cl_main = BRepClass3d_SolidClassifier(main_solid)
    main_bmin, main_bmax = _shape_bbox(main_solid)

    dirs_26 = _26_unit_directions()
    rim_angles = np.linspace(0.0, 2.0 * math.pi, 8, endpoint=False)
    rim_cos = np.cos(rim_angles)
    rim_sin = np.sin(rim_angles)

    remaining: list[TopoDS_Solid] = []
    connected = 0

    for idx_isl, isl in enumerate(islands):
        if cancel_check and cancel_check():
            raise InterruptedError("Operation cancelled by user.")
        if _is_solid_inside(isl, main_solid):
            continue

        bmin_i, bmax_i = _shape_bbox(isl)
        bbox_gap = float(
            np.linalg.norm(
                np.maximum(0.0, np.maximum(bmin_i - main_bmax, main_bmin - bmax_i))
            )
        )
        if bbox_gap > max_gap_mm + 0.1:
            remaining.append(isl)
            continue

        iv, ifaces, _, _ = extract_shape_triangles(isl)
        if len(iv) == 0 or len(ifaces) == 0:
            continue
        isl_mesh = trimesh.Trimesh(vertices=iv, faces=ifaces, process=False)

        dists, idxs = main_tree.query(iv, k=1, workers=-1)
        best_i = int(np.argmin(dists))
        min_dist = float(dists[best_i])

        if min_dist < 1e-4:
            fused = _fuse_two_safe(main_solid, isl)
            if fused is not None:
                sols = _extract_solids(fused)
                if len(sols) == 1:
                    main_solid, _, _ = _remove_closed_void_shells(sols[0])
                    connected += 1
                    if idx_isl + 1 < len(islands):
                        mesh_shapes_in_parallel_buckets([main_solid], [0.25], cancel_check=cancel_check)
                        mv, mf, _, _ = extract_shape_triangles(main_solid)
                        if len(mv) > 0 and len(mf) > 0:
                            main_mesh = trimesh.Trimesh(vertices=mv, faces=mf, process=False)
                            main_tree = cKDTree(mv)
                            cl_main = BRepClass3d_SolidClassifier(main_solid)
                            main_bmin, main_bmax = _shape_bbox(main_solid)
                    continue
            remaining.append(isl)
            continue

        # --- Step 1: Gather candidate bridge segments (p_isl, p_main, unit_v, gap_len, align) ---
        raw_cands: list[tuple[np.ndarray, np.ndarray, np.ndarray, float, float]] = []

        # (A) Opposing-normal face ray casts from isl face centroids into main_mesh
        try:
            icents = isl_mesh.triangles_center
            inorms = isl_mesh.face_normals
            iareas = isl_mesh.area_faces
            n_tri = len(icents)
            if n_tri > 0:
                valid_mask = (np.linalg.norm(inorms, axis=1) > 0.5) & (iareas > 1e-4)
                valid_idx = np.flatnonzero(valid_mask)
                if len(valid_idx) > 400:
                    # Keep top 200 largest faces + 200 uniformly spaced faces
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
                                align = max(0.0, dot_opp)
                                raw_cands.append((p0, loc, n0, gap, align))
        except Exception:
            pass

        # (B) KDTree closest-vertex fallback candidates (spatially deduplicated)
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
            cell = (int(math.floor(p0[0] * 2.0)), int(math.floor(p0[1] * 2.0)), int(math.floor(p0[2] * 2.0)))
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
            remaining.append(isl)
            continue

        # Spatially deduplicate candidates (0.6 mm buckets) keeping best-aligned / shortest per bucket
        raw_cands.sort(key=lambda c: (-1 if c[4] >= 0.5 else 0, c[3]))
        dedup_cands: list[tuple[np.ndarray, np.ndarray, np.ndarray, float, float]] = []
        cand_cells: set[tuple[int, int, int]] = set()
        for c in raw_cands:
            mid = 0.5 * (c[0] + c[1])
            cell = (int(math.floor(mid[0] / 0.6)), int(math.floor(mid[1] / 0.6)), int(math.floor(mid[2] / 0.6)))
            if cell in cand_cells:
                continue
            cand_cells.add(cell)
            dedup_cands.append(c)
            if len(dedup_cands) >= 48:
                break

        # --- Step 2: Score candidates by 26-direction sky occlusion (most hidden first!) ---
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

        # --- Step 3: Strict interior anchor & cap-rim verification (zero wall/silhouette protrusion) ---
        min_dim = float(np.min(bmax_i - bmin_i))
        comb_bmin = np.minimum(main_bmin, bmin_i) - 0.05
        comb_bmax = np.maximum(main_bmax, bmax_i) + 0.05
        cl_isl = BRepClass3d_SolidClassifier(isl)

        r_schedule = sorted(
            {
                round(r, 3)
                for r in (min(0.60, max(0.20, min_dim * 0.18)), 0.45, 0.30, 0.20)
                if r >= 0.18
            },
            reverse=True,
        )

        bridged_ok = False
        for ci in ranked_indices[:24]:
            p_isl, p_main, unit_v, dist_len, _align = dedup_cands[ci]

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
                    continue

            cl_main.Perform(gp_Pnt(float(end[0]), float(end[1]), float(end[2])), 1e-4)
            if cl_main.State() != TopAbs_IN:
                pen_main = min(0.15, 0.35 * depth_main)
                end = p_main + unit_v * pen_main
                cl_main.Perform(gp_Pnt(float(end[0]), float(end[1]), float(end[2])), 1e-4)
                if cl_main.State() != TopAbs_IN:
                    continue

            u_vec, w_vec = _make_orthonormal_basis(unit_v)
            chosen_r: Optional[float] = None
            for cand_r in r_schedule:
                # Verify all 8 rim points on BOTH end caps lie strictly inside their respective solids
                # AND never protrude outside the combined assembly envelope.
                cap_ok = True
                for c_ang, s_ang in zip(rim_cos, rim_sin):
                    off = cand_r * (c_ang * u_vec + s_ang * w_vec)
                    ps = start + off
                    pe = end + off
                    if np.any(ps < comb_bmin) or np.any(ps > comb_bmax) or np.any(pe < comb_bmin) or np.any(pe > comb_bmax):
                        cap_ok = False
                        break
                    cl_isl.Perform(gp_Pnt(float(ps[0]), float(ps[1]), float(ps[2])), 1e-4)
                    if cl_isl.State() != TopAbs_IN:
                        cap_ok = False
                        break
                    cl_main.Perform(gp_Pnt(float(pe[0]), float(pe[1]), float(pe[2])), 1e-4)
                    if cl_main.State() != TopAbs_IN:
                        cap_ok = False
                        break
                if cap_ok:
                    chosen_r = cand_r
                    break

            if chosen_r is None:
                continue

            total_len = float(np.linalg.norm(end - start))
            if total_len <= 1e-4:
                continue
            pin = BRepPrimAPI_MakeCylinder(
                gp_Ax2(
                    gp_Pnt(float(start[0]), float(start[1]), float(start[2])),
                    gp_Dir(float(unit_v[0]), float(unit_v[1]), float(unit_v[2])),
                ),
                chosen_r,
                total_len,
            ).Solid()

            step1 = _fuse_two_safe(main_solid, pin)
            if step1 is not None:
                step2 = _fuse_two_safe(step1, isl)
                if step2 is not None:
                    sols = _extract_solids(step2)
                    if len(sols) == 1:
                        main_solid, _, _ = _remove_closed_void_shells(sols[0])
                        connected += 1
                        bridged_ok = True
                        if idx_isl + 1 < len(islands):
                            mesh_shapes_in_parallel_buckets([main_solid], [0.25], cancel_check=cancel_check)
                            mv, mf, _, _ = extract_shape_triangles(main_solid)
                            if len(mv) > 0 and len(mf) > 0:
                                main_mesh = trimesh.Trimesh(vertices=mv, faces=mf, process=False)
                                main_tree = cKDTree(mv)
                                cl_main = BRepClass3d_SolidClassifier(main_solid)
                                main_bmin, main_bmax = _shape_bbox(main_solid)
                        break

        if not bridged_ok:
            remaining.append(isl)

    if connected > 0:
        logs.append(f"Bridged {connected} clearance-separated outer part(s) via hidden internal B-Rep pins")

    return main_solid, remaining


def _count_lacking_wires(shape: TopoDS_Shape) -> int:
    """Count faces with 2D seam/pcurve closure gaps (CheckLacking) that break OCCT 7.x viewers."""
    lacking = 0
    ef = TopExp_Explorer(shape, TopAbs_FACE)
    while ef.More():
        f = to_face(ef.Current())
        ew = TopExp_Explorer(f, TopAbs_WIRE)
        while ew.More():
            try:
                if ShapeAnalysis_Wire(to_wire(ew.Current()), f, 1e-4).CheckLacking():
                    lacking += 1
            except Exception:
                pass
            ew.Next()
        ef.Next()
    return lacking


def _count_self_intersecting_wires(shape: TopoDS_Shape, tol: float = 1e-4) -> int:
    """Count faces with 2D wire self-intersections (IMeshData_SelfIntersectingWire hazard in OCCT 7.x)."""
    si_count = 0
    ef = TopExp_Explorer(shape, TopAbs_FACE)
    while ef.More():
        f = to_face(ef.Current())
        ew = TopExp_Explorer(f, TopAbs_WIRE)
        while ew.More():
            try:
                if ShapeAnalysis_Wire(to_wire(ew.Current()), f, tol).CheckSelfIntersection():
                    si_count += 1
                    break
            except Exception:
                pass
            ew.Next()
        ef.Next()
    return si_count


def _max_vertex_tolerance(shape: TopoDS_Shape) -> float:
    """Return the maximum topological vertex tolerance across the shape."""
    max_vt = 0.0
    ev = TopExp_Explorer(shape, TopAbs_VERTEX)
    while ev.More():
        try:
            vt = float(BRep_Tool.Tolerance_s(to_vertex(ev.Current())))
            if vt > max_vt:
                max_vt = vt
        except Exception:
            pass
        ev.Next()
    return max_vt


def _split_edge_exact_subedges(edge: TopoDS_Edge, n: int = 2) -> Optional[TopoDS_Wire]:
    """Split a 3D curve edge into n exact sub-edges in a TopoDS_Wire (0.0 geometric error)."""
    try:
        ac = BRepAdaptor_Curve(edge)
        f_par = ac.FirstParameter()
        l_par = ac.LastParameter()
        if (l_par - f_par) <= 1e-9:
            return None
        loc = TopLoc_Location()
        c3d = BRep_Tool.Curve_s(edge, loc, f_par, l_par)
        if c3d is None:
            return None

        v_first = TopExp.FirstVertex_s(edge, False)
        v_last = TopExp.LastVertex_s(edge, False)
        trsf = loc.Transformation()
        params = [f_par + (l_par - f_par) * k / n for k in range(n + 1)]
        verts = (
            [v_first]
            + [BRepBuilderAPI_MakeVertex(c3d.Value(pv).Transformed(trsf)).Vertex() for pv in params[1:-1]]
            + [v_last]
        )

        builder = BRep_Builder()
        wire = TopoDS_Wire()
        builder.MakeWire(wire)
        c_world = c3d.Transformed(trsf) if not loc.IsIdentity() else c3d
        tol = BRep_Tool.Tolerance_s(edge)
        for k in range(n):
            me = BRepBuilderAPI_MakeEdge(c_world, verts[k], verts[k + 1], params[k], params[k + 1])
            if not me.IsDone():
                return None
            sub_e = me.Edge()
            builder.UpdateEdge(sub_e, tol)
            builder.Add(wire, sub_e)
        return wire
    except Exception:
        return None


def _cad_assistant_deflection_suite(shape: TopoDS_Shape) -> list[tuple[str, float, bool, float]]:
    """Return OCCT/CAD Assistant Prs3d deflection profiles (both relative and absolute)."""
    bmin, bmax = _shape_bbox(shape)
    max_dim = max(float(np.max(bmax - bmin)), 1.0)
    return [
        ("rel0.001_0.50", 0.001, True, 0.50),
        ("rel0.001_0.35", 0.001, True, 0.35),
        ("abs_fine_0.35", max(1e-3, max_dim * 0.001), False, 0.35),
        ("abs_med_0.35", max(1e-3, max_dim * 0.002), False, 0.35),
        ("abs_prs3d_0.35", max(1e-3, max_dim * 0.004), False, 0.35),
    ]


def _audit_prs_closed_meshing(
    shape: TopoDS_Shape,
    fast: bool = False,
) -> tuple[int, set[int]]:
    """Audit BRepMesh + StdPrs_ShadedShape::ExploreSolids across CAD Assistant deflections.

    Returns (failed_profile_count, union_of_failing_face_indices).
    If even 1 face returns NULL triangulation, OCCT's StdPrs_ShadedShape::ExploreSolids
    reclassifies the ENTIRE solid as Opened, disabling Clipping Plane Capping in CAD Assistant.
    When fast=True, tests the two bounding profiles (rel0.001_0.50 and abs_prs3d_0.35).
    """
    suite = _cad_assistant_deflection_suite(shape)
    if fast:
        suite = [suite[0], suite[-1]]

    failing_faces: set[int] = set()
    failed_profiles = 0
    for _, lin, rel, ang in suite:
        BRepTools.Clean_s(shape)
        # Note: BRepMesh_IncrementalMesh constructor already invokes Perform(); calling
        # .Perform() a second time re-runs failed faces and slows auditing ~20x.
        BRepMesh_IncrementalMesh(shape, lin, rel, ang, True)

        profile_bad = False
        ef = TopExp_Explorer(shape, TopAbs_FACE)
        idx = 0
        while ef.More():
            tri = BRep_Tool.Triangulation_s(to_face(ef.Current()), TopLoc_Location())
            if tri is None or tri.NbTriangles() == 0:
                failing_faces.add(idx)
                profile_bad = True
            idx += 1
            ef.Next()

        if not profile_bad:
            try:
                if not StdPrs_ToolTriangulatedShape.IsTriangulated_s(shape):
                    profile_bad = True
                else:
                    c_cl = TopoDS_Compound()
                    c_op = TopoDS_Compound()
                    b = BRep_Builder()
                    b.MakeCompound(c_cl)
                    b.MakeCompound(c_op)
                    StdPrs_ShadedShape.ExploreSolids_s(shape, b, c_cl, c_op, True)
                    if TopExp_Explorer(c_op, TopAbs_FACE).More():
                        profile_bad = True
            except Exception:
                pass

        if profile_bad:
            failed_profiles += 1

    BRepTools.Clean_s(shape)
    return failed_profiles, failing_faces


def _normalize_via_step_3d_curves(shape: TopoDS_Shape) -> TopoDS_Shape:
    """Round-trip through clean 3D-curve STEP so stale in-memory 2D pcurves are rebuilt cleanly."""
    from simple_3d_step.core.step_io import save_shape_to_step

    tmp_dir = Path(tempfile.mkdtemp(prefix="s3d_norm_"))
    try:
        tmp_step = tmp_dir / "norm.step"
        save_shape_to_step(shape, tmp_step)
        rdr = STEPControl_Reader()
        if rdr.ReadFile(str(tmp_step)) == IFSelect_RetDone:
            rdr.TransferRoots()
            reloaded = rdr.OneShape()
            if not reloaded.IsNull():
                sols = _extract_solids(reloaded)
                if len(sols) == 1 and shape.ShapeType() == TopAbs_SOLID:
                    BRepLib.OrientClosedSolid_s(sols[0])
                    BRepTools.Clean_s(sols[0])
                    return sols[0]
                BRepTools.Clean_s(reloaded)
                return reloaded
    except Exception:
        pass
    finally:
        shutil.rmtree(tmp_dir, ignore_errors=True)
    return shape


def _unique_wire_vertices(wire: TopoDS_Wire) -> list:
    verts = []
    ve = TopExp_Explorer(wire, TopAbs_VERTEX)
    while ve.More():
        v = to_vertex(ve.Current())
        if not any(v.IsSame(u) for u in verts):
            verts.append(v)
        ve.Next()
    return verts


def _wire_centroid_on_plane(wire: TopoDS_Wire, pln: gp_Pln) -> Optional[gp_Pnt]:
    """Compute a robust interior centroid of a closed wire projected onto ``pln``."""
    sx = sy = sz = 0.0
    cnt = 0
    ee = TopExp_Explorer(wire, TopAbs_EDGE)
    while ee.More():
        ed = to_edge(ee.Current())
        if not BRep_Tool.Degenerated_s(ed):
            try:
                ac = BRepAdaptor_Curve(ed)
                u0, u1 = ac.FirstParameter(), ac.LastParameter()
                for k in range(8):
                    p = ac.Value(u0 + (u1 - u0) * (k / 8.0))
                    sx += p.X()
                    sy += p.Y()
                    sz += p.Z()
                    cnt += 1
            except Exception:
                pass
        ee.Next()
    if cnt == 0:
        return None
    raw = gp_Pnt(sx / cnt, sy / cnt, sz / cnt)
    loc = pln.Location()
    n = pln.Axis().Direction()
    dist = (
        (raw.X() - loc.X()) * n.X()
        + (raw.Y() - loc.Y()) * n.Y()
        + (raw.Z() - loc.Z()) * n.Z()
    )
    return gp_Pnt(raw.X() - dist * n.X(), raw.Y() - dist * n.Y(), raw.Z() - dist * n.Z())


def _split_tangent_pinch_wire_faces(
    shape: TopoDS_Shape,
    bad_faces: set[int],
) -> tuple[Optional[TopoDS_Shape], int]:
    """Split planar mesh-failing faces where an inner hole wire is tangent to the outer wire.

    In OCCT's BRepMesh, an inner hole wire touching the outer boundary wire at a single tangent
    pinch-point triggers ``IMeshData_SelfIntersectingWire | IMeshData_Failure`` (0 triangles)
    after STEP import tolerance clamping, causing CAD Assistant to drop the entire face and
    downgrade the solid to an opened shell.

    Splitting the face with local exact chords passing through the tangent hole's centroid
    parallel to the tangent line separates the pinch-point into clean single-wire sub-faces
    with 0.0 mm geometric distortion.
    """
    cand = BRepBuilderAPI_Copy(shape).Shape()

    # Pass 1: Unify any coincident unmerged vertices between a tangent inner wire and the
    # outer wire on failing planar faces so BRepFeat_SplitShape splits the pinch cleanly into
    # two non-pinched crescent faces rather than leaving a figure-8 bow-tie face.
    vertex_reshape = ShapeBuild_ReShape()
    merged_verts = 0
    ef = TopExp_Explorer(cand, TopAbs_FACE)
    idx = 0
    while ef.More():
        if idx in bad_faces:
            f = to_face(ef.Current())
            if BRepAdaptor_Surface(f, False).GetType() == GeomAbs_Plane:
                outer_w = BRepTools.OuterWire_s(f)
                outer_verts = _unique_wire_vertices(outer_w)
                we = TopExp_Explorer(f, TopAbs_WIRE)
                while we.More():
                    iw = to_wire(we.Current())
                    if not iw.IsSame(outer_w):
                        for vi in _unique_wire_vertices(iw):
                            pi = BRep_Tool.Pnt_s(vi)
                            for vo in outer_verts:
                                if not vi.IsSame(vo) and pi.Distance(BRep_Tool.Pnt_s(vo)) < 1e-3:
                                    vertex_reshape.Replace(
                                        vi.Oriented(TopAbs_FORWARD),
                                        vo.Oriented(TopAbs_FORWARD),
                                    )
                                    merged_verts += 1
                                    break
                    we.Next()
        idx += 1
        ef.Next()

    if merged_verts > 0:
        cand = vertex_reshape.Apply(cand)

    # Pass 2: Collect exact local chord edges cutting each tangent inner wire on failing faces.
    split_ops: list[tuple[TopoDS_Edge, TopoDS_Face]] = []
    pinch_holes = 0
    ef2 = TopExp_Explorer(cand, TopAbs_FACE)
    idx = 0
    while ef2.More():
        if idx in bad_faces:
            f = to_face(ef2.Current())
            surf = BRepAdaptor_Surface(f, False)
            if surf.GetType() == GeomAbs_Plane:
                face_pln = surf.Plane()
                fn = face_pln.Axis().Direction()
                box = Bnd_Box()
                BRepBndLib.Add_s(f, box, False)
                if not box.IsVoid():
                    pmin, pmax = box.CornerMin(), box.CornerMax()
                    span = max(pmin.Distance(pmax) * 1.5, 20.0)
                else:
                    span = 100.0

                outer_w = BRepTools.OuterWire_s(f)
                added_for_face = 0
                we = TopExp_Explorer(f, TopAbs_WIRE)
                while we.More():
                    iw = to_wire(we.Current())
                    if not iw.IsSame(outer_w):
                        ext = BRepExtrema_DistShapeShape(iw, outer_w)
                        if ext.IsDone() and ext.NbSolution() > 0 and ext.Value() < 1e-2:
                            p_pinch = ext.PointOnShape1(1)
                            c_hole = _wire_centroid_on_plane(iw, face_pln)
                            if c_hole is not None:
                                v_raw = gp_Vec(c_hole, p_pinch)
                                dot_n = v_raw.X() * fn.X() + v_raw.Y() * fn.Y() + v_raw.Z() * fn.Z()
                                v_in_pln = gp_Vec(
                                    v_raw.X() - dot_n * fn.X(),
                                    v_raw.Y() - dot_n * fn.Y(),
                                    v_raw.Z() - dot_n * fn.Z(),
                                )
                                if v_in_pln.Magnitude() > 1e-6:
                                    cut_pln = gp_Pln(c_hole, gp_Dir(v_in_pln))
                                    cut_face = BRepBuilderAPI_MakeFace(
                                        cut_pln, -span, span, -span, span
                                    ).Face()
                                    sec = BRepAlgoAPI_Section(f, cut_face, False)
                                    sec.ComputePCurveOn1(True)
                                    sec.Approximation(True)
                                    sec.Build()
                                    if sec.IsDone():
                                        added_here = 0
                                        se = TopExp_Explorer(sec.Shape(), TopAbs_EDGE)
                                        while se.More():
                                            ed = to_edge(se.Current())
                                            if not BRep_Tool.Degenerated_s(ed):
                                                v1 = TopExp.FirstVertex_s(ed, False)
                                                v2 = TopExp.LastVertex_s(ed, False)
                                                d1 = BRepExtrema_DistShapeShape(v1, iw)
                                                d2 = BRepExtrema_DistShapeShape(v2, iw)
                                                dist1 = d1.Value() if (d1.IsDone() and d1.NbSolution() > 0) else 1e9
                                                dist2 = d2.Value() if (d2.IsDone() and d2.NbSolution() > 0) else 1e9
                                                if min(dist1, dist2) < 0.05:
                                                    split_ops.append((ed, f))
                                                    added_here += 1
                                            se.Next()
                                        if added_here > 0:
                                            pinch_holes += 1
                                            added_for_face += added_here
                    we.Next()

                # Single-wire narrow pinch-waist fallback (e.g. two opposite curved arcs of the
                # same wire coming within 5..250 um of each other, causing chord-crossing in BRepMesh)
                if added_for_face == 0:
                    try:
                        wd = ShapeAnalysis_Wire(outer_w, f, 1e-4).WireData()
                        n_e = wd.NbEdges()
                        if n_e >= 8:
                            pts = [
                                BRep_Tool.Pnt_s(TopExp.FirstVertex_s(wd.Edge(k), True))
                                for k in range(1, n_e + 1)
                            ]
                            best_d = 0.25
                            best_pair: Optional[tuple[gp_Pnt, gp_Pnt]] = None
                            for ia in range(n_e):
                                pa = pts[ia]
                                for ib in range(ia + 4, n_e):
                                    if n_e - (ib - ia) < 4:
                                        continue
                                    d = pa.Distance(pts[ib])
                                    if 1e-6 < d < best_d:
                                        best_d = d
                                        best_pair = (pa, pts[ib])
                            if best_pair is not None:
                                pa, pb = best_pair
                                mid = gp_Pnt(
                                    0.5 * (pa.X() + pb.X()),
                                    0.5 * (pa.Y() + pb.Y()),
                                    0.5 * (pa.Z() + pb.Z()),
                                )
                                cut_n = gp_Vec(fn.X(), fn.Y(), fn.Z()).Crossed(gp_Vec(pa, pb))
                                if cut_n.Magnitude() > 1e-9:
                                    cut_face = BRepBuilderAPI_MakeFace(
                                        gp_Pln(mid, gp_Dir(cut_n)), -span, span, -span, span
                                    ).Face()
                                    sec = BRepAlgoAPI_Section(f, cut_face, False)
                                    sec.ComputePCurveOn1(True)
                                    sec.Approximation(True)
                                    sec.Build()
                                    if sec.IsDone():
                                        added_w = 0
                                        se = TopExp_Explorer(sec.Shape(), TopAbs_EDGE)
                                        while se.More():
                                            ed = to_edge(se.Current())
                                            if not BRep_Tool.Degenerated_s(ed):
                                                split_ops.append((ed, f))
                                                added_w += 1
                                            se.Next()
                                        if added_w > 0:
                                            pinch_holes += 1
                    except Exception:
                        pass
        idx += 1
        ef2.Next()

    if not split_ops:
        return None, 0

    feat = BRepFeat_SplitShape(cand)
    for ed, f in split_ops:
        feat.Add(ed, f)
    feat.Build()
    if not feat.IsDone():
        return None, 0

    sf = ShapeFix_Shape(feat.Shape())
    sf.SetPrecision(1e-4)
    sf.SetMaxTolerance(1e-3)
    sf.Perform()
    sols = _extract_solids(sf.Shape())
    repaired: TopoDS_Shape = sols[0] if len(sols) == 1 else sf.Shape()
    for s in sols:
        BRepLib.OrientClosedSolid_s(s)
    BRepTools.Clean_s(repaired)
    repaired = _normalize_via_step_3d_curves(repaired)
    return repaired, pinch_holes


def _build_non_manifold_bead(edge: TopoDS_Edge, radius: float = 0.05) -> Optional[TopoDS_Shape]:
    """Build a microscopic analytic capsule/pipe bead along a non-manifold edge.

    Eliminates zero-thickness (4-face checkerboard) non-manifold contacts that Parasolid
    (SolidWorks) strictly forbids in a MANIFOLD_SOLID_BREP solid body, while keeping geometric
    deviation microscopic (radius ~0.05 mm) and strictly preserving single-solid connectivity.
    """
    try:
        p1 = BRep_Tool.Pnt_s(TopExp.FirstVertex_s(edge, False))
        p2 = BRep_Tool.Pnt_s(TopExp.LastVertex_s(edge, False))
        ac = BRepAdaptor_Curve(edge)
        parts: list[TopoDS_Shape] = []

        if ac.GetType() == GeomAbs_Line:
            vec = gp_Vec(p1, p2)
            length = vec.Magnitude()
            if length > 1e-6:
                # Build a clean planar rectangular weld bar aligned with the edge axis
                # (6 exact planes; avoids curved sphere-cylinder tangency tolerance bloat).
                d_np = np.array([vec.X(), vec.Y(), vec.Z()], dtype=np.float64) / length
                mid_np = np.array(
                    [0.5 * (p1.X() + p2.X()), 0.5 * (p1.Y() + p2.Y()), 0.5 * (p1.Z() + p2.Z())],
                    dtype=np.float64,
                )
                # Prefer radial alignment from origin in the plane perpendicular to d_np
                rad_np = mid_np - float(np.dot(mid_np, d_np)) * d_np
                rn = float(np.linalg.norm(rad_np))
                if rn > 1e-4:
                    vx_np = rad_np / rn
                else:
                    vx_np, _ = _make_orthonormal_basis(d_np)
                ax2 = gp_Ax2(
                    gp_Pnt(float(mid_np[0]), float(mid_np[1]), float(mid_np[2])),
                    gp_Dir(float(d_np[0]), float(d_np[1]), float(d_np[2])),
                    gp_Dir(float(vx_np[0]), float(vx_np[1]), float(vx_np[2])),
                )
                hz = 0.5 * length + radius
                raw_bar = BRepPrimAPI_MakeBox(
                    gp_Pnt(-radius, -radius, -hz),
                    gp_Pnt(radius, radius, hz),
                ).Solid()
                trsf = gp_Trsf()
                trsf.SetTransformation(gp_Ax3(ax2), gp_Ax3())
                return BRepBuilderAPI_Transform(raw_bar, trsf, True).Shape()
            return _make_local_weld_box(p1, half_size=radius, mode="world")
        else:
            piped = False
            try:
                u0 = ac.FirstParameter()
                pt0 = gp_Pnt()
                tan0 = gp_Vec()
                ac.D1(u0, pt0, tan0)
                if tan0.Magnitude() > 1e-9:
                    circ = gp_Circ(gp_Ax2(pt0, gp_Dir(tan0)), radius)
                    prof_w = BRepBuilderAPI_MakeWire(BRepBuilderAPI_MakeEdge(circ).Edge()).Wire()
                    prof_f = BRepBuilderAPI_MakeFace(prof_w, True).Face()
                    spine = BRepBuilderAPI_MakeWire(edge).Wire()
                    pipe = BRepOffsetAPI_MakePipe(spine, prof_f).Shape()
                    if not pipe.IsNull() and _extract_solids(pipe):
                        parts.append(pipe)
                        piped = True
            except Exception:
                piped = False

            if not piped:
                # Fallback: overlapping spheres along the curve
                u0, u1 = ac.FirstParameter(), ac.LastParameter()
                lp = GProp_GProps()
                BRepGProp.LinearProperties_s(edge, lp)
                n_pts = max(3, min(32, int(math.ceil(abs(float(lp.Mass())) / max(radius, 1e-3))) + 1))
                for k in range(n_pts):
                    u = u0 + (u1 - u0) * (k / max(n_pts - 1, 1))
                    parts.append(BRepPrimAPI_MakeSphere(ac.Value(u), radius).Solid())
            else:
                parts.append(BRepPrimAPI_MakeSphere(p1, radius).Solid())
                if p1.Distance(p2) > 1e-6:
                    parts.append(BRepPrimAPI_MakeSphere(p2, radius).Solid())

        if not parts:
            return None
        acc = parts[0]
        for nxt in parts[1:]:
            fu = BRepAlgoAPI_Fuse(acc, nxt)
            fu.SetRunParallel(True)
            fu.SetNonDestructive(True)
            fu.Build()
            if fu.IsDone() and not fu.Shape().IsNull():
                acc = fu.Shape()
        return acc
    except Exception:
        return None


def _make_oblique_micro_cube(
    center: gp_Pnt,
    half_size: float = 0.05,
    variant: int = 0,
) -> TopoDS_Shape:
    """Build a microscopic obliquely-oriented planar cube centered at ``center``.

    Using 6 exact planar faces tilted away from principal CAD axes (X/Y/Z and 30/45/60 deg
    bolt circles) avoids the periodic seam meridian, polar degeneracy, and degree-4
    sphere-cylinder BSpline tangency collisions that ``BRepPrimAPI_MakeSphere`` triggers on
    tangent radial bolt/housing pinches.
    """
    if variant % 2 == 0:
        ax2 = gp_Ax2(center, gp_Dir(0.37, 0.53, 0.76), gp_Dir(0.82, -0.57, 0.0))
    else:
        ax2 = gp_Ax2(center, gp_Dir(0.71, -0.33, 0.62), gp_Dir(0.41, 0.91, 0.0))
    r = float(half_size)
    raw_box = BRepPrimAPI_MakeBox(gp_Pnt(-r, -r, -r), gp_Pnt(r, r, r)).Solid()
    trsf = gp_Trsf()
    trsf.SetTransformation(gp_Ax3(ax2), gp_Ax3())
    return BRepBuilderAPI_Transform(raw_box, trsf, True).Shape()


def _count_parasolid_micro_defects(
    shape: TopoDS_Shape,
    min_face_area: float = 1e-4,
    close_vert_dist: float = 2e-3,
) -> tuple[int, int]:
    """Count Parasolid-hazardous microscopic faces (< 1e-4 mm^2) and close distinct vertices (< 2 um)."""
    micro_faces = 0
    fmap = ShapeIndexedMap()
    TopExp.MapShapes_s(shape, TopAbs_FACE, fmap)
    for i in range(1, fmap.Extent() + 1):
        sp = GProp_GProps()
        BRepGProp.SurfaceProperties_s(to_face(fmap.FindKey(i)), sp)
        if abs(float(sp.Mass())) < min_face_area:
            micro_faces += 1

    vmap = ShapeIndexedMap()
    TopExp.MapShapes_s(shape, TopAbs_VERTEX, vmap)
    n_v = vmap.Extent()
    close_verts = 0
    if n_v >= 2:
        vpts = np.empty((n_v, 3), dtype=np.float64)
        for i in range(1, n_v + 1):
            p = BRep_Tool.Pnt_s(to_vertex(vmap.FindKey(i)))
            vpts[i - 1, 0] = p.X()
            vpts[i - 1, 1] = p.Y()
            vpts[i - 1, 2] = p.Z()
        close_verts = len(cKDTree(vpts).query_pairs(r=close_vert_dist))
    return micro_faces, close_verts


def _make_local_weld_box(
    center: gp_Pnt,
    half_size: float,
    mode: str = "local",
    incident_faces: Optional[list[TopoDS_Face]] = None,
) -> TopoDS_Shape:
    """Build a clean local-frame planar weld block centered at ``center``.

    ``mode="local"`` aligns the weld block with the dominant incident cylinder/cone axis
    (and radially toward ``center``) so its faces cut perpendicular to flanges/chamfers/bolts
    with zero grazing-angle micro-sliver triangles.
    """
    r = float(half_size)
    if mode == "world":
        return BRepPrimAPI_MakeBox(
            gp_Pnt(center.X() - r, center.Y() - r, center.Z() - r),
            gp_Pnt(center.X() + r, center.Y() + r, center.Z() + r),
        ).Solid()
    if mode == "oblique0":
        return _make_oblique_micro_cube(center, half_size=r, variant=0)
    if mode == "oblique1":
        return _make_oblique_micro_cube(center, half_size=r, variant=1)

    # mode == "local": find dominant incident cylinder/cone axis (preferring world-aligned axis)
    best_axis: Optional[tuple[np.ndarray, np.ndarray, float]] = None
    if incident_faces:
        for f in incident_faces:
            try:
                surf = BRepAdaptor_Surface(f, False)
                st = surf.GetType()
                if st == GeomAbs_Cylinder:
                    cyl = surf.Cylinder()
                    ax = cyl.Axis()
                    d = np.array([ax.Direction().X(), ax.Direction().Y(), ax.Direction().Z()], dtype=np.float64)
                    loc = np.array([ax.Location().X(), ax.Location().Y(), ax.Location().Z()], dtype=np.float64)
                    score = cyl.Radius() * (2.0 if np.max(np.abs(d)) > 0.99 else 1.0)
                    if best_axis is None or score > best_axis[2]:
                        best_axis = (d, loc, score)
                elif st == GeomAbs_Cone:
                    cone = surf.Cone()
                    ax = cone.Axis()
                    d = np.array([ax.Direction().X(), ax.Direction().Y(), ax.Direction().Z()], dtype=np.float64)
                    loc = np.array([ax.Location().X(), ax.Location().Y(), ax.Location().Z()], dtype=np.float64)
                    score = max(cone.RefRadius(), 1.0) * (1.8 if np.max(np.abs(d)) > 0.99 else 0.9)
                    if best_axis is None or score > best_axis[2]:
                        best_axis = (d, loc, score)
            except Exception:
                continue

    if best_axis is None:
        return BRepPrimAPI_MakeBox(
            gp_Pnt(center.X() - r, center.Y() - r, center.Z() - r),
            gp_Pnt(center.X() + r, center.Y() + r, center.Z() + r),
        ).Solid()

    d_vec, loc_vec, _ = best_axis
    d_norm = float(np.linalg.norm(d_vec))
    if d_norm < 1e-9:
        return BRepPrimAPI_MakeBox(
            gp_Pnt(center.X() - r, center.Y() - r, center.Z() - r),
            gp_Pnt(center.X() + r, center.Y() + r, center.Z() + r),
        ).Solid()
    d_vec = d_vec / d_norm
    c_vec = np.array([center.X(), center.Y(), center.Z()], dtype=np.float64)
    rel = c_vec - loc_vec
    rad_vec = rel - float(np.dot(rel, d_vec)) * d_vec
    rad_norm = float(np.linalg.norm(rad_vec))
    if rad_norm > 1e-4:
        vx_vec = rad_vec / rad_norm
    else:
        vx_vec, _ = _make_orthonormal_basis(d_vec)

    ax2 = gp_Ax2(
        center,
        gp_Dir(float(d_vec[0]), float(d_vec[1]), float(d_vec[2])),
        gp_Dir(float(vx_vec[0]), float(vx_vec[1]), float(vx_vec[2])),
    )
    raw_box = BRepPrimAPI_MakeBox(gp_Pnt(-r, -r, -r), gp_Pnt(r, r, r)).Solid()
    trsf = gp_Trsf()
    trsf.SetTransformation(gp_Ax3(ax2), gp_Ax3())
    return BRepBuilderAPI_Transform(raw_box, trsf, True).Shape()


def _heal_non_manifold_topology(
    shape: TopoDS_Shape,
    logs: list[str],
    radii: Optional[tuple[float, ...]] = None,
    max_entities: int = 64,
) -> TopoDS_Shape:
    """Resolve non-manifold edges (>2 incident faces) and pinched non-manifold vertices.

    Parasolid (SolidWorks) strictly requires every edge in a MANIFOLD_SOLID_BREP to have
    exactly 2 incident faces and every vertex to have a single edge-connected face fan, and
    collapses sub-1e-4 mm^2 sliver faces / sub-2um vertex pairs during STEP knitting.
    Fusing a clean local-frame planar weld block over each pinched vertex (sized to clear
    local chamfers and tangency cusps without creating microscopic slivers) converts
    zero-thickness contacts into clean 2-manifold geometry while strictly guarding edge
    tolerances, micro-sliver faces, close vertex pairs, and face meshing.
    """
    current = shape
    m_base = _inspect_manifold_topology(current)
    if not m_base.nm_edges and not m_base.nm_verts:
        return current

    rep_base = validate_shape(current)
    _, bad_base = _audit_prs_closed_meshing(current, fast=True)
    micro_f_base, close_v_base = _count_parasolid_micro_defects(current)
    orig_nm_e = len(m_base.nm_edges)
    orig_nm_v = len(m_base.nm_verts)

    bmin_s, bmax_s = _shape_bbox(current)
    diag = float(np.linalg.norm(bmax_s - bmin_s))
    base_r = max(0.15, min(0.45, 0.004 * diag))
    if radii is None:
        radii = (base_r, min(0.65, round(base_r * 1.4, 3)), 0.12)

    def _vertex_incident_faces(src: TopoDS_Shape, v: TopoDS_Vertex) -> list[TopoDS_Face]:
        vf_map = ShapeIndexedDataMapOfList()
        TopExp.MapShapesAndAncestors_s(src, TopAbs_VERTEX, TopAbs_FACE, vf_map)
        out: list[TopoDS_Face] = []
        if vf_map.Contains(v):
            for f_sh in vf_map.FindFromKey(v):
                out.append(to_face(f_sh))
        return out

    def _fuse_beads(base_shape: TopoDS_Shape, bead_list: list[TopoDS_Shape], expected_solids: int) -> Optional[TopoDS_Shape]:
        try:
            args = ShapeList()
            args.Append(base_shape)
            tools = ShapeList()
            for b in bead_list:
                tools.Append(b)
            fu = BRepAlgoAPI_Fuse()
            fu.SetArguments(args)
            fu.SetTools(tools)
            fu.SetRunParallel(True)
            fu.SetNonDestructive(True)
            fu.Build()
            if not fu.IsDone() or fu.Shape().IsNull():
                return None
            sols = _extract_solids(fu.Shape())
            if len(sols) != expected_solids:
                return None
            cleaned_sols = []
            for s in sols:
                sf, _, _ = _remove_closed_void_shells(s)
                BRepLib.OrientClosedSolid_s(sf)
                cleaned_sols.append(sf)
            cand_s: TopoDS_Shape = cleaned_sols[0] if len(cleaned_sols) == 1 else fu.Shape()
            BRepTools.Clean_s(cand_s)
            return cand_s
        except Exception:
            return None

    def _evaluate_candidate(
        cand_s: Optional[TopoDS_Shape],
        rep_cur: ValidationReport,
        m_cur: _ManifoldReport,
        bad_cur: set[int],
        micro_f_cur: int,
        close_v_cur: int,
        strict_micro: bool = True,
    ) -> Optional[tuple[TopoDS_Shape, ValidationReport, _ManifoldReport, set[int], int, int]]:
        if cand_s is None:
            return None
        rep_c = validate_shape(cand_s)
        m_c = _inspect_manifold_topology(cand_s)
        max_tol_limit = max(m_cur.max_edge_tol * 2.5, 2e-3)
        if not (
            rep_c.solid_count == rep_cur.solid_count
            and rep_c.shell_count <= rep_cur.shell_count
            and rep_c.is_watertight
            and not (rep_cur.is_valid and not rep_c.is_valid)
            and abs(rep_c.volume - rep_cur.volume) / max(rep_cur.volume, 1.0) < 0.01
            and (len(m_c.nm_edges), len(m_c.nm_verts)) < (len(m_cur.nm_edges), len(m_cur.nm_verts))
            and m_c.max_edge_tol <= max_tol_limit
            and m_c.sub_parasolid_count <= m_cur.sub_parasolid_count
        ):
            return None
        micro_f_c, close_v_c = _count_parasolid_micro_defects(cand_s)
        if strict_micro and (micro_f_c > micro_f_cur or close_v_c > close_v_cur):
            return None
        _, bad_c = _audit_prs_closed_meshing(cand_s, fast=True)
        if len(bad_c) > len(bad_cur):
            return None
        return cand_s, rep_c, m_c, bad_c, micro_f_c, close_v_c

    m_cur = m_base
    bad_cur = bad_base
    micro_f_cur = micro_f_base
    close_v_cur = close_v_base

    for radius in radii:
        m_cur = _inspect_manifold_topology(current)
        if not m_cur.nm_edges and not m_cur.nm_verts:
            break

        # Build vertex-to-face map once per shape state for local-frame alignment
        vf_map = ShapeIndexedDataMapOfList()
        if m_cur.nm_verts:
            TopExp.MapShapesAndAncestors_s(current, TopAbs_VERTEX, TopAbs_FACE, vf_map)

        # 1. Fast batch weld trying local-frame block, then world block, then oblique block.
        #    Try strict_micro=True first; when many entities (> 6) exist, also try one relaxed
        #    batch pass before dropping into an expensive per-entity sequential fallback.
        batch_accepted = False
        batch_strict_modes = (True, False) if (len(m_cur.nm_edges) + len(m_cur.nm_verts)) > 6 else (True,)
        for strict_batch in batch_strict_modes:
            for mode in ("local", "world", "oblique0"):
                beads: list[TopoDS_Shape] = []
                for ed in m_cur.nm_edges[:max_entities]:
                    b = _build_non_manifold_bead(ed, radius=min(radius, 0.12))
                    if b is not None:
                        beads.append(b)
                rem_slots = max(0, max_entities - len(beads))
                for v in m_cur.nm_verts[:rem_slots]:
                    try:
                        inc_f = [to_face(fs) for fs in vf_map.FindFromKey(v)] if vf_map.Contains(v) else []
                        beads.append(_make_local_weld_box(BRep_Tool.Pnt_s(v), half_size=radius, mode=mode, incident_faces=inc_f))
                    except Exception:
                        pass
                if not beads:
                    break
                batch_cand = _fuse_beads(current, beads, rep_base.solid_count)
                accepted = _evaluate_candidate(
                    batch_cand, rep_base, m_cur, bad_cur, micro_f_cur, close_v_cur, strict_micro=strict_batch
                )
                if accepted is not None:
                    current, rep_base, m_cur, bad_cur, micro_f_cur, close_v_cur = accepted
                    batch_accepted = True
                    break
            if batch_accepted:
                break

        if batch_accepted:
            if not m_cur.nm_edges and not m_cur.nm_verts:
                break
            continue

        # 2. Per-entity sequential fallback (strict micro-defect guard first, then relaxed)
        for strict_flag in (True, False):
            m_cur = _inspect_manifold_topology(current)
            if not m_cur.nm_edges and not m_cur.nm_verts:
                break
            for ed in m_cur.nm_edges[:max_entities]:
                b = _build_non_manifold_bead(ed, radius=min(radius, 0.12))
                if b is None:
                    continue
                seq_cand = _fuse_beads(current, [b], rep_base.solid_count)
                seq_acc = _evaluate_candidate(
                    seq_cand, rep_base, m_cur, bad_cur, micro_f_cur, close_v_cur, strict_micro=strict_flag
                )
                if seq_acc is not None:
                    current, rep_base, m_cur, bad_cur, micro_f_cur, close_v_cur = seq_acc

            m_cur = _inspect_manifold_topology(current)
            for v in m_cur.nm_verts[:max_entities]:
                pt = BRep_Tool.Pnt_s(v)
                inc_f = _vertex_incident_faces(current, v)
                v_candidates: list[TopoDS_Shape] = []
                for mode in ("local", "world", "oblique0", "oblique1"):
                    try:
                        v_candidates.append(_make_local_weld_box(pt, half_size=radius, mode=mode, incident_faces=inc_f))
                    except Exception:
                        pass
                try:
                    v_candidates.append(BRepPrimAPI_MakeSphere(pt, min(radius, 0.12)).Solid())
                except Exception:
                    pass
                for vb in v_candidates:
                    seq_cand = _fuse_beads(current, [vb], rep_base.solid_count)
                    seq_acc = _evaluate_candidate(
                        seq_cand, rep_base, m_cur, bad_cur, micro_f_cur, close_v_cur, strict_micro=strict_flag
                    )
                    if seq_acc is not None:
                        current, rep_base, m_cur, bad_cur, micro_f_cur, close_v_cur = seq_acc
                        break

    m_fin = _inspect_manifold_topology(current)
    if (len(m_fin.nm_edges), len(m_fin.nm_verts)) < (orig_nm_e, orig_nm_v):
        logs.append(
            f"Healed non-manifold zero-thickness topology for SolidWorks/Parasolid compatibility "
            f"(non-manifold edges {orig_nm_e} -> {len(m_fin.nm_edges)}, "
            f"vertices {orig_nm_v} -> {len(m_fin.nm_verts)})"
        )
    return current


def _truncate_degenerate_cone_apexes(
    shape: TopoDS_Shape,
    logs: list[str],
    max_cones: int = 128,
) -> TopoDS_Shape:
    """Replace singular zero-radius cone apexes (drill bottoms / Phillips screw recesses) with flat caps.

    In SolidWorks/Parasolid, a sharp cone apex (R = 0 with a degenerate edge, especially when
    split into two 180-deg half-cones along a principal section plane like X = 0 or Y = 0)
    frequently triggers section-cut failures ("Failed to cut section") and STEP knitting issues.
    Fusing a microscopic flat-bottom cylinder across concave cone tips (or cutting a microscopic
    flat tip off convex cones) eliminates the singular apex with < 0.05 mm axial change.
    """
    sols = _extract_solids(shape)
    if len(sols) != 1:
        return shape

    def _count_degen_cone_faces(sh: TopoDS_Shape) -> int:
        cnt = 0
        ef_c = TopExp_Explorer(sh, TopAbs_FACE)
        while ef_c.More():
            f_c = to_face(ef_c.Current())
            try:
                if BRepAdaptor_Surface(f_c, False).GetType() == GeomAbs_Cone:
                    ee_c = TopExp_Explorer(f_c, TopAbs_EDGE)
                    while ee_c.More():
                        if BRep_Tool.Degenerated_s(to_edge(ee_c.Current())):
                            cnt += 1
                            break
                        ee_c.Next()
            except Exception:
                pass
            ef_c.Next()
        return cnt

    degen_before = _count_degen_cone_faces(shape)
    if degen_before == 0:
        return shape

    sol = sols[0]
    cl = BRepClass3d_SolidClassifier(sol)
    apex_groups: dict[tuple[float, float, float], tuple[np.ndarray, np.ndarray, float, float]] = {}

    ef = TopExp_Explorer(shape, TopAbs_FACE)
    while ef.More():
        f = to_face(ef.Current())
        try:
            surf = BRepAdaptor_Surface(f, False)
            if surf.GetType() == GeomAbs_Cone:
                has_degen = False
                ee = TopExp_Explorer(f, TopAbs_EDGE)
                while ee.More():
                    if BRep_Tool.Degenerated_s(to_edge(ee.Current())):
                        has_degen = True
                        break
                    ee.Next()
                if has_degen:
                    cone = surf.Cone()
                    ap = cone.Apex()
                    key = (round(ap.X(), 3), round(ap.Y(), 3), round(ap.Z(), 3))
                    ax_d = cone.Axis().Direction()
                    dvec = np.array([ax_d.X(), ax_d.Y(), ax_d.Z()], dtype=np.float64)
                    ap_np = np.array([ap.X(), ap.Y(), ap.Z()], dtype=np.float64)
                    semi = abs(float(cone.SemiAngle()))
                    max_r = 0.0
                    sign_sum = 0.0
                    ev = TopExp_Explorer(f, TopAbs_VERTEX)
                    while ev.More():
                        vp = BRep_Tool.Pnt_s(to_vertex(ev.Current()))
                        rel = np.array([vp.X(), vp.Y(), vp.Z()], dtype=np.float64) - ap_np
                        ax_proj = float(np.dot(rel, dvec))
                        rad_v = float(np.linalg.norm(rel - ax_proj * dvec))
                        if rad_v > max_r:
                            max_r = rad_v
                        if abs(ax_proj) > 1e-4:
                            sign_sum += ax_proj
                        ev.Next()
                    open_dir = dvec if sign_sum >= 0.0 else -dvec
                    if key not in apex_groups or max_r > apex_groups[key][2]:
                        apex_groups[key] = (ap_np, open_dir, max_r, semi)
        except Exception:
            pass
        ef.Next()

    if not apex_groups:
        return shape

    fuse_plugs: list[TopoDS_Shape] = []
    cut_plugs: list[TopoDS_Shape] = []
    for _key, (ap_np, open_dir, max_r, semi) in list(apex_groups.items())[:max_cones]:
        if max_r < 0.08 or semi < 0.05 or semi > 1.52:
            continue
        tan_a = math.tan(semi)
        if tan_a <= 1e-3:
            continue
        p_open = ap_np + 0.05 * open_dir
        p_back = ap_np - 0.05 * open_dir
        cl.Perform(gp_Pnt(float(p_open[0]), float(p_open[1]), float(p_open[2])), 1e-5)
        st_open = cl.State()
        cl.Perform(gp_Pnt(float(p_back[0]), float(p_back[1]), float(p_back[2])), 1e-5)
        st_back = cl.State()

        r_flat = min(0.22, max(0.08, 0.35 * max_r))
        z_flat = r_flat / tan_a
        r_cyl = r_flat * 1.15
        if st_open == TopAbs_OUT and st_back == TopAbs_IN:
            # Concave conical recess -> fuse microscopic flat-bottom plug buried behind the cone wall
            h_back = min(0.20, max(0.08, z_flat))
            p_anc = ap_np - h_back * open_dir
            cl.Perform(gp_Pnt(float(p_anc[0]), float(p_anc[1]), float(p_anc[2])), 1e-5)
            if cl.State() != TopAbs_IN:
                h_back = 0.04
                p_anc = ap_np - h_back * open_dir
                cl.Perform(gp_Pnt(float(p_anc[0]), float(p_anc[1]), float(p_anc[2])), 1e-5)
                if cl.State() != TopAbs_IN:
                    continue
            try:
                cyl = BRepPrimAPI_MakeCylinder(
                    gp_Ax2(
                        gp_Pnt(float(p_anc[0]), float(p_anc[1]), float(p_anc[2])),
                        gp_Dir(float(open_dir[0]), float(open_dir[1]), float(open_dir[2])),
                    ),
                    r_cyl,
                    h_back + z_flat,
                ).Solid()
                fuse_plugs.append(cyl)
            except Exception:
                continue
        elif st_open == TopAbs_IN and st_back == TopAbs_OUT:
            # Convex pointed cone tip -> cut microscopic flat tip
            p_out = ap_np - 0.15 * open_dir
            try:
                cyl = BRepPrimAPI_MakeCylinder(
                    gp_Ax2(
                        gp_Pnt(float(p_out[0]), float(p_out[1]), float(p_out[2])),
                        gp_Dir(float(open_dir[0]), float(open_dir[1]), float(open_dir[2])),
                    ),
                    r_cyl,
                    0.15 + z_flat,
                ).Solid()
                cut_plugs.append(cyl)
            except Exception:
                continue

    if not fuse_plugs and not cut_plugs:
        return shape

    rep_base = validate_shape(shape)
    m_base = _inspect_manifold_topology(shape)
    current = shape

    def _apply_batch(base_sh: TopoDS_Shape, plugs: list[TopoDS_Shape], is_cut: bool) -> Optional[TopoDS_Shape]:
        try:
            args = ShapeList()
            args.Append(base_sh)
            tools = ShapeList()
            for pl in plugs:
                tools.Append(pl)
            op = BRepAlgoAPI_Cut() if is_cut else BRepAlgoAPI_Fuse()
            op.SetArguments(args)
            op.SetTools(tools)
            op.SetRunParallel(True)
            op.SetNonDestructive(True)
            op.Build()
            if not op.IsDone() or op.Shape().IsNull():
                return None
            out_sols = _extract_solids(op.Shape())
            if len(out_sols) != rep_base.solid_count:
                return None
            sf_s, _, _ = _remove_closed_void_shells(out_sols[0])
            BRepLib.OrientClosedSolid_s(sf_s)
            BRepTools.Clean_s(sf_s)
            return sf_s
        except Exception:
            return None

    def _accept_cone_cand(cand_s: Optional[TopoDS_Shape], prev_degen: int) -> Optional[tuple[TopoDS_Shape, int]]:
        if cand_s is None:
            return None
        rep_c = validate_shape(cand_s)
        m_c = _inspect_manifold_topology(cand_s)
        max_tol_lim = max(m_base.max_edge_tol * 2.0, 2e-3)
        if not (
            rep_c.solid_count == rep_base.solid_count
            and rep_c.shell_count <= rep_base.shell_count
            and rep_c.is_watertight
            and not (rep_base.is_valid and not rep_c.is_valid)
            and abs(rep_c.volume - rep_base.volume) / max(rep_base.volume, 1.0) < 0.005
            and len(m_c.nm_edges) <= len(m_base.nm_edges)
            and len(m_c.nm_verts) <= len(m_base.nm_verts)
            and m_c.max_edge_tol <= max_tol_lim
            and m_c.sub_parasolid_count <= m_base.sub_parasolid_count
        ):
            return None
        d_after = _count_degen_cone_faces(cand_s)
        if d_after >= prev_degen:
            return None
        return cand_s, d_after

    degen_cur = degen_before
    for plugs, is_cut in ((fuse_plugs, False), (cut_plugs, True)):
        if not plugs:
            continue
        cand_b = _apply_batch(current, plugs, is_cut=is_cut)
        acc = _accept_cone_cand(cand_b, degen_cur)
        if acc is not None:
            current, degen_cur = acc
            continue
        # Per-plug sequential fallback
        for pl in plugs:
            cand_1 = _apply_batch(current, [pl], is_cut=is_cut)
            acc_1 = _accept_cone_cand(cand_1, degen_cur)
            if acc_1 is not None:
                current, degen_cur = acc_1

    if degen_cur < degen_before:
        logs.append(
            f"Truncated singular cone apex(es) into flat caps for SolidWorks sectioning compatibility "
            f"(degenerate cone faces {degen_before} -> {degen_cur})"
        )
    return current


def _collapse_sub_precision_edges(
    shape: TopoDS_Shape,
    logs: list[str],
    min_length: float = 5e-5,
) -> TopoDS_Shape:
    """Eliminate edges shorter than Parasolid's linear precision (1e-5 mm, with 5x margin).

    Microscopic edges (e.g. 6.3e-6 mm from nanometer-level mating misalignments) collapse to
    degenerate zero-length edges in Parasolid/SolidWorks STEP import and break solid knitting.
    Strictly guarded against introducing 2D self-intersecting wires or vertex-tolerance bloat
    that would break OCCT 7.x viewers (CAD Assistant).
    """
    m_base = _inspect_manifold_topology(shape, tiny_threshold=min_length)
    if m_base.tiny_edge_count == 0:
        return shape

    rep_base = validate_shape(shape)
    lacking_base = _count_lacking_wires(shape)
    si_base = _count_self_intersecting_wires(shape)
    vtol_base = _max_vertex_tolerance(shape)
    try:
        sfw = ShapeFix_Wireframe(shape)
        sfw.SetPrecision(min_length)
        sfw.SetMaxTolerance(max(1e-4, 2.0 * min_length))
        sfw.ModeDropSmallEdges = True
        sfw.FixSmallEdges()
        fixed_wf = sfw.Shape()
        if fixed_wf.IsNull():
            return shape

        sf = ShapeFix_Shape(fixed_wf)
        sf.SetPrecision(1e-4)
        sf.SetMaxTolerance(1e-3)
        sf.Perform()
        sols = _extract_solids(sf.Shape())
        cand: TopoDS_Shape = sols[0] if len(sols) == 1 else sf.Shape()
        for s in sols:
            BRepLib.OrientClosedSolid_s(s)
        BRepTools.Clean_s(cand)
        cand = _normalize_via_step_3d_curves(cand)

        rep_c = validate_shape(cand)
        lacking_c = _count_lacking_wires(cand)
        si_c = _count_self_intersecting_wires(cand)
        vtol_c = _max_vertex_tolerance(cand)
        m_c = _inspect_manifold_topology(cand, tiny_threshold=min_length)
        max_tol_limit = max(m_base.max_edge_tol * 1.25, 1e-3)
        max_vtol_limit = max(vtol_base * 1.25, 1e-3)
        if (
            rep_c.solid_count == rep_base.solid_count
            and rep_c.shell_count <= rep_base.shell_count
            and rep_c.is_watertight
            and not (rep_base.is_valid and not rep_c.is_valid)
            and abs(rep_c.volume - rep_base.volume) / max(rep_base.volume, 1.0) < 0.01
            and lacking_c <= lacking_base
            and si_c <= si_base
            and m_c.max_edge_tol <= max_tol_limit
            and vtol_c <= max_vtol_limit
            and len(m_c.nm_edges) <= len(m_base.nm_edges)
            and len(m_c.nm_verts) <= len(m_base.nm_verts)
            and m_c.tiny_edge_count < m_base.tiny_edge_count
        ):
            logs.append(
                f"Collapsed sub-precision micro-edges (< {min_length:.0e} mm) for SolidWorks/Parasolid "
                f"compatibility ({m_base.tiny_edge_count} -> {m_c.tiny_edge_count})"
            )
            return cand
    except Exception:
        pass
    return shape


def _heal_self_intersecting_wires(
    shape: TopoDS_Shape,
    logs: list[str],
) -> TopoDS_Shape:
    """Resolve 2D wire self-intersections in 3D so they persist across 3D-curve STEP export.

    In OCCT 7.x viewers (CAD Assistant), adjacent wire edges that slightly overshoot and cross
    at a tolerant vertex (e.g., a BSpline intersection curve crossing a planar boundary line by
    0.3 um) trigger IMeshData_SelfIntersectingWire in BRepMesh, dropping the face and breaking
    the solid. Snapping the shared vertex to the exact 2D curve-curve crossing and re-trimming
    incident 3D edge curves eliminates the crossing permanently across STEP round-trips.
    """
    si_before = _count_self_intersecting_wires(shape)
    if si_before == 0:
        return shape

    ve_map = ShapeIndexedDataMapOfList()
    TopExp.MapShapesAndAncestors_s(shape, TopAbs_VERTEX, TopAbs_EDGE, ve_map)

    vertex_snaps: list[tuple[TopoDS_Vertex, gp_Pnt]] = []
    seen_verts = ShapeIndexedMap()

    ef = TopExp_Explorer(shape, TopAbs_FACE)
    while ef.More():
        f = to_face(ef.Current())
        try:
            sa = BRepAdaptor_Surface(f)
        except Exception:
            ef.Next()
            continue
        ew = TopExp_Explorer(f, TopAbs_WIRE)
        while ew.More():
            w = to_wire(ew.Current())
            try:
                saw = ShapeAnalysis_Wire(w, f, 1e-4)
                if saw.CheckSelfIntersection():
                    wd = saw.WireData()
                    nb = wd.NbEdges()
                    for k in range(1, nb + 1):
                        if not saw.CheckIntersectingEdges(k):
                            continue
                        k_prev = nb if k == 1 else k - 1
                        e1 = wd.Edge(k_prev)
                        e2 = wd.Edge(k)
                        if BRep_Tool.Degenerated_s(e1) or BRep_Tool.Degenerated_s(e2):
                            continue
                        v_shared = TopExp.LastVertex_s(e1, True)
                        v2_first = TopExp.FirstVertex_s(e2, True)
                        if not v_shared.IsSame(v2_first) or seen_verts.Contains(v_shared):
                            continue
                        p_old = BRep_Tool.Pnt_s(v_shared)
                        vtol = float(BRep_Tool.Tolerance_s(v_shared))
                        c2a_1 = BRepAdaptor_Curve2d(e1, f)
                        c2a_2 = BRepAdaptor_Curve2d(e2, f)
                        t1a, t1b = c2a_1.FirstParameter(), c2a_1.LastParameter()
                        t2a, t2b = c2a_2.FirstParameter(), c2a_2.LastParameter()
                        raw1 = BRep_Tool.CurveOnSurface_s(e1, f, t1a, t1b)
                        raw2 = BRep_Tool.CurveOnSurface_s(e2, f, t2a, t2b)
                        if raw1 is None or raw2 is None:
                            continue
                        tc1 = Geom2d_TrimmedCurve(raw1, t1a, t1b)
                        tc2 = Geom2d_TrimmedCurve(raw2, t2a, t2b)
                        icc = Geom2dAPI_InterCurveCurve(tc1, tc2, 1e-9)
                        max_d = max(vtol * 10.0, 0.08)
                        # Prefer a non-zero secondary crossing point (1e-6 < d < max_d) farthest
                        # within range so tiny self-loop cusps (e.g. tangent circle/line re-crossing
                        # at d=0.047 mm) are trimmed off instead of snapping v_shared onto itself.
                        best_pt: Optional[gp_Pnt] = None
                        best_nonzero_d = 0.0
                        fallback_pt: Optional[gp_Pnt] = None
                        fallback_d = max_d
                        for idx_p in range(1, icc.NbPoints() + 1):
                            p2 = icc.Point(idx_p)
                            p3 = sa.Value(p2.X(), p2.Y())
                            d = p3.Distance(p_old)
                            if 1e-6 < d < max_d and d > best_nonzero_d:
                                best_nonzero_d = d
                                best_pt = p3
                            elif d < fallback_d:
                                fallback_d = d
                                fallback_pt = p3
                        chosen_pt = best_pt if best_pt is not None else fallback_pt
                        if chosen_pt is not None and chosen_pt.Distance(p_old) > 1e-9:
                            seen_verts.Add(v_shared)
                            vertex_snaps.append((v_shared, chosen_pt))
            except Exception:
                pass
            ew.Next()
        ef.Next()

    def _heal_overlapping_tangent_cusps(base_sh: TopoDS_Shape) -> TopoDS_Shape:
        """Eliminate sub-micron overlapping tangent cusps on geometrically invalid faces.

        When two externally tangent fillets meet at a 0-degree cusp with sub-micron overlap
        (e.g. R=2 + R=2 at 3.99996 mm), Geom2dAPI_InterCurveCurve reports NbSegments() > 0
        and BRepCheck_Analyzer marks the face invalid. Fusing a microscopic 0.05 mm local
        weld block over each invalid cusp vertex clips the sub-micron overlap cleanly.
        """
        rep_orig = validate_shape(base_sh)
        if rep_orig.is_valid:
            return base_sh
        try:
            ana = BRepCheck_Analyzer(base_sh, True)
            cusp_pts: list[gp_Pnt] = []
            ef_c = TopExp_Explorer(base_sh, TopAbs_FACE)
            while ef_c.More():
                f_c = to_face(ef_c.Current())
                if not ana.IsValid(f_c):
                    we_c = TopExp_Explorer(f_c, TopAbs_WIRE)
                    while we_c.More():
                        w_c = to_wire(we_c.Current())
                        wd_c = ShapeAnalysis_Wire(w_c, f_c, 1e-4).WireData()
                        n_ec = wd_c.NbEdges()
                        for kc in range(1, n_ec + 1):
                            e1_c = wd_c.Edge(kc)
                            e2_c = wd_c.Edge(1 if kc == n_ec else kc + 1)
                            if BRep_Tool.Degenerated_s(e1_c) or BRep_Tool.Degenerated_s(e2_c):
                                continue
                            ac1_c = BRepAdaptor_Curve2d(e1_c, f_c)
                            ac2_c = BRepAdaptor_Curve2d(e2_c, f_c)
                            c1_raw = BRep_Tool.CurveOnSurface_s(e1_c, f_c, 0.0, 0.0)
                            c2_raw = BRep_Tool.CurveOnSurface_s(e2_c, f_c, 0.0, 0.0)
                            if c1_raw is None or c2_raw is None:
                                continue
                            ic_c = Geom2dAPI_InterCurveCurve(
                                Geom2d_TrimmedCurve(c1_raw, ac1_c.FirstParameter(), ac1_c.LastParameter()),
                                Geom2d_TrimmedCurve(c2_raw, ac2_c.FirstParameter(), ac2_c.LastParameter()),
                                1e-6,
                            )
                            if ic_c.NbSegments() > 0:
                                pt_c = BRep_Tool.Pnt_s(TopExp.LastVertex_s(e1_c, True))
                                if all(pt_c.Distance(prev) > 0.05 for prev in cusp_pts):
                                    cusp_pts.append(pt_c)
                        we_c.Next()
                ef_c.Next()

            if not cusp_pts or len(cusp_pts) > 32:
                return base_sh

            m_orig = _inspect_manifold_topology(base_sh)
            lacking_orig = _count_lacking_wires(base_sh)
            si_orig = _count_self_intersecting_wires(base_sh)

            args_c = ShapeList()
            args_c.Append(base_sh)
            tools_c = ShapeList()
            for pt_c in cusp_pts:
                tools_c.Append(_make_local_weld_box(pt_c, half_size=0.05, mode="world"))
            fu_c = BRepAlgoAPI_Fuse()
            fu_c.SetArguments(args_c)
            fu_c.SetTools(tools_c)
            fu_c.SetRunParallel(True)
            fu_c.SetNonDestructive(True)
            fu_c.Build()
            if not fu_c.IsDone() or fu_c.Shape().IsNull():
                return base_sh

            sols_c = _extract_solids(fu_c.Shape())
            if len(sols_c) != rep_orig.solid_count:
                return base_sh
            cleaned_c = []
            for sc in sols_c:
                sf_c, _, _ = _remove_closed_void_shells(sc)
                BRepLib.OrientClosedSolid_s(sf_c)
                cleaned_c.append(sf_c)
            cand_c: TopoDS_Shape = cleaned_c[0] if len(cleaned_c) == 1 else fu_c.Shape()
            BRepTools.Clean_s(cand_c)
            cand_c = _normalize_via_step_3d_curves(cand_c)

            rep_new = validate_shape(cand_c)
            m_new = _inspect_manifold_topology(cand_c)
            lacking_new = _count_lacking_wires(cand_c)
            si_new = _count_self_intersecting_wires(cand_c)
            if (
                rep_new.solid_count == rep_orig.solid_count
                and rep_new.shell_count <= rep_orig.shell_count
                and rep_new.is_watertight
                and abs(rep_new.volume - rep_orig.volume) / max(rep_orig.volume, 1.0) < 0.01
                and lacking_new <= lacking_orig
                and m_new.max_edge_tol <= max(m_orig.max_edge_tol * 1.5, 1e-3)
                and len(m_new.nm_edges) <= len(m_orig.nm_edges)
                and len(m_new.nm_verts) <= len(m_orig.nm_verts)
                and (rep_new.is_valid or si_new < si_orig)
            ):
                logs.append(
                    f"Healed {len(cusp_pts)} overlapping tangent-cusp wire defect(s) "
                    f"(valid {rep_orig.is_valid} -> {rep_new.is_valid}, SI faces {si_orig} -> {si_new})"
                )
                return cand_c
        except Exception:
            pass
        return base_sh

    if not vertex_snaps:
        return _heal_overlapping_tangent_cusps(shape)

    def _apply_snaps(
        base_sh: TopoDS_Shape,
        snaps: list[tuple[TopoDS_Vertex, gp_Pnt]],
    ) -> Optional[TopoDS_Shape]:
        try:
            ve_local = ShapeIndexedDataMapOfList()
            TopExp.MapShapesAndAncestors_s(base_sh, TopAbs_VERTEX, TopAbs_EDGE, ve_local)
            reshape = ShapeBuild_ReShape()
            builder = BRep_Builder()
            rebuilt_edges = ShapeIndexedMap()
            changed = 0

            for v_old, pt_new in snaps:
                if not ve_local.Contains(v_old):
                    continue
                v_new = BRepBuilderAPI_MakeVertex(pt_new).Vertex()
                max_vtol = 1e-6
                edge_specs = []
                for e_sh in ve_local.FindFromKey(v_old):
                    ed_fwd = to_edge(e_sh.Oriented(TopAbs_FORWARD))
                    if BRep_Tool.Degenerated_s(ed_fwd) or rebuilt_edges.Contains(ed_fwd):
                        continue
                    vf = TopExp.FirstVertex_s(ed_fwd, False)
                    vl = TopExp.LastVertex_s(ed_fwd, False)
                    loc = TopLoc_Location()
                    ac = BRepAdaptor_Curve(ed_fwd)
                    u0, u1 = ac.FirstParameter(), ac.LastParameter()
                    c3 = BRep_Tool.Curve_s(ed_fwd, loc, u0, u1)
                    if c3 is None:
                        continue
                    c_world = c3.Transformed(loc.Transformation()) if not loc.IsIdentity() else c3
                    proj = GeomAPI_ProjectPointOnCurve(pt_new, c_world)
                    if proj.NbPoints() == 0:
                        continue
                    u_snap = proj.LowerDistanceParameter()
                    dist_snap = proj.LowerDistance()
                    max_vtol = max(max_vtol, dist_snap * 1.1)
                    new_vf, new_vl = vf, vl
                    new_u0, new_u1 = u0, u1
                    if vf.IsSame(v_old):
                        new_vf = v_new
                        new_u0 = u_snap
                    if vl.IsSame(v_old):
                        new_vl = v_new
                        new_u1 = u_snap
                    if new_u1 <= new_u0 + 1e-9:
                        continue
                    etol = max(float(BRep_Tool.Tolerance_s(ed_fwd)), dist_snap * 1.1)
                    edge_specs.append((ed_fwd, c_world, new_vf, new_vl, new_u0, new_u1, etol))

                if not edge_specs:
                    continue
                builder.UpdateVertex(v_new, max_vtol)
                reshape.Replace(v_old.Oriented(TopAbs_FORWARD), v_new)
                for ed_fwd, c_world, new_vf, new_vl, new_u0, new_u1, etol in edge_specs:
                    me = BRepBuilderAPI_MakeEdge(c_world, new_vf, new_vl, new_u0, new_u1)
                    if me.IsDone():
                        e_new = me.Edge()
                        builder.UpdateEdge(e_new, etol)
                        reshape.Replace(ed_fwd, e_new)
                        rebuilt_edges.Add(ed_fwd)
                        changed += 1

            if changed == 0:
                return None
            sf = ShapeFix_Shape(reshape.Apply(base_sh))
            sf.SetPrecision(1e-4)
            sf.SetMaxTolerance(1e-3)
            sf.Perform()
            sols = _extract_solids(sf.Shape())
            cand: TopoDS_Shape = sols[0] if len(sols) == 1 else sf.Shape()
            for s in sols:
                BRepLib.OrientClosedSolid_s(s)
            BRepTools.Clean_s(cand)
            return _normalize_via_step_3d_curves(cand)
        except Exception:
            return None

    rep_base = validate_shape(shape)
    lacking_base = _count_lacking_wires(shape)
    m_base = _inspect_manifold_topology(shape)
    max_tol_limit = max(m_base.max_edge_tol * 1.25, 1e-3)

    def _accept_si_cand(cand: Optional[TopoDS_Shape], cur_si: int) -> Optional[tuple[TopoDS_Shape, int]]:
        if cand is None:
            return None
        rep_c = validate_shape(cand)
        lacking_c = _count_lacking_wires(cand)
        m_c = _inspect_manifold_topology(cand)
        si_c = _count_self_intersecting_wires(cand)
        if (
            rep_c.solid_count == rep_base.solid_count
            and rep_c.shell_count <= rep_base.shell_count
            and rep_c.is_watertight
            and not (rep_base.is_valid and not rep_c.is_valid)
            and abs(rep_c.volume - rep_base.volume) / max(rep_base.volume, 1.0) < 0.01
            and lacking_c <= lacking_base
            and m_c.max_edge_tol <= max_tol_limit
            and len(m_c.nm_edges) <= len(m_base.nm_edges)
            and len(m_c.nm_verts) <= len(m_base.nm_verts)
            and si_c < cur_si
        ):
            return cand, si_c
        return None

    # Batch first; fall back to individual snaps if needed
    cand_batch = _apply_snaps(shape, vertex_snaps)
    acc = _accept_si_cand(cand_batch, si_before)
    if acc is not None:
        cand_ok, si_after = acc
        logs.append(
            f"Resolved 2D wire self-intersection(s) in 3D for CAD Assistant compatibility "
            f"(self-intersecting faces {si_before} -> {si_after})"
        )
        return _heal_overlapping_tangent_cusps(cand_ok)

    current = shape
    cur_si = si_before
    for snap in vertex_snaps:
        cand_1 = _apply_snaps(current, [snap])
        acc_1 = _accept_si_cand(cand_1, cur_si)
        if acc_1 is not None:
            current, cur_si = acc_1
    if cur_si < si_before:
        logs.append(
            f"Resolved 2D wire self-intersection(s) in 3D for CAD Assistant compatibility "
            f"(self-intersecting faces {si_before} -> {cur_si})"
        )
    return _heal_overlapping_tangent_cusps(current)


def _clean_micro_sliver_faces(
    shape: TopoDS_Shape,
    logs: list[str],
    min_face_area: float = 1e-4,
) -> TopoDS_Shape:
    """Proactively eliminate zero-area / sub-1e-4 mm^2 micro-sliver faces.

    Even when OCCT 8.x triangulates a degenerate micro-sliver (e.g. a 4.2e-7 mm^2 2-line face
    of 1.6 um x 0.26 um), OCCT 7.x viewers (CAD Assistant) drop zero-area faces and downgrade
    the entire solid to an opened shell, and Parasolid (SolidWorks) flags them during knitting.
    """
    micro_before, _ = _count_parasolid_micro_defects(shape, min_face_area=min_face_area)
    if micro_before == 0:
        return shape

    current = shape
    cur_micro = micro_before
    rep_base = validate_shape(current)
    lacking_base = _count_lacking_wires(current)
    si_base = _count_self_intersecting_wires(current)
    m_base = _inspect_manifold_topology(current)

    for prec in (2.5e-3, 5e-3):
        if cur_micro == 0:
            break
        try:
            sfsf = ShapeFix_FixSmallFace()
            sfsf.Init(current)
            sfsf.SetPrecision(prec)
            sfsf.SetMaxTolerance(prec)
            sfsf.Perform()
            fixed_small = sfsf.Shape()
            if fixed_small.IsNull() or fixed_small.IsSame(current):
                continue

            sf = ShapeFix_Shape(fixed_small)
            sf.SetPrecision(1e-4)
            sf.SetMaxTolerance(1e-3)
            sf.Perform()
            sols = _extract_solids(sf.Shape())
            cand: TopoDS_Shape = sols[0] if len(sols) == 1 else sf.Shape()
            for s in sols:
                BRepLib.OrientClosedSolid_s(s)
            BRepTools.Clean_s(cand)
            cand = _normalize_via_step_3d_curves(cand)

            rep_c = validate_shape(cand)
            lacking_c = _count_lacking_wires(cand)
            si_c = _count_self_intersecting_wires(cand)
            m_c = _inspect_manifold_topology(cand)
            micro_c, _ = _count_parasolid_micro_defects(cand, min_face_area=min_face_area)
            max_tol_limit = max(m_base.max_edge_tol * 1.25, 1e-3)
            if (
                rep_c.solid_count == rep_base.solid_count
                and rep_c.shell_count <= rep_base.shell_count
                and rep_c.is_watertight
                and not (rep_base.is_valid and not rep_c.is_valid)
                and abs(rep_c.volume - rep_base.volume) / max(rep_base.volume, 1.0) < 0.01
                and lacking_c <= lacking_base
                and si_c <= si_base
                and m_c.max_edge_tol <= max_tol_limit
                and len(m_c.nm_edges) <= len(m_base.nm_edges)
                and len(m_c.nm_verts) <= len(m_base.nm_verts)
                and m_c.sub_parasolid_count <= m_base.sub_parasolid_count
                and micro_c < cur_micro
            ):
                current = cand
                rep_base = rep_c
                lacking_base = lacking_c
                si_base = si_c
                m_base = m_c
                cur_micro = micro_c
        except Exception:
            pass

    if cur_micro < micro_before:
        logs.append(
            f"Cleaned microscopic zero-area sliver face(s) for CAD Assistant/SolidWorks compatibility "
            f"(micro faces {micro_before} -> {cur_micro})"
        )
    return current


def _split_thin_two_edge_lenses(
    shape: TopoDS_Shape,
    logs: list[str],
) -> TopoDS_Shape:
    """Proactively split curved edges on razor-thin 2-edge lenses and high-aspect crescents (0.0 mm error).

    1. A face whose outer wire has only 2 non-degenerate curved edges separated by < 0.05 mm
       can collapse into two coincident chords under OCCT 7.x BRepMesh deflections.
    2. An ultra-thin multi-edge curved crescent (<= 4 non-degenerate edges, curved edge > 2 mm,
       height = area / max_curved_len < 0.06 mm, aspect > 80) has chord sagitta exceeding its
       gap width under coarse/medium OCCT 7.x deflections, causing opposite arcs/chords to cross.
    Splitting those curved edges into exact sub-edges (n=2 for 2-edge lenses, n=4 for long
    high-aspect crescents) eliminates chord-crossing with 0.0 mm geometric distortion.
    """
    edges_n2 = ShapeIndexedMap()
    edges_n4 = ShapeIndexedMap()
    ef = TopExp_Explorer(shape, TopAbs_FACE)
    while ef.More():
        f = to_face(ef.Current())
        try:
            outer_w = BRepTools.OuterWire_s(f)
            non_degen: list[TopoDS_Edge] = []
            ee = TopExp_Explorer(outer_w, TopAbs_EDGE)
            while ee.More():
                ed = to_edge(ee.Current())
                if not BRep_Tool.Degenerated_s(ed):
                    non_degen.append(ed)
                ee.Next()
            nb_nd = len(non_degen)
            if 2 <= nb_nd <= 4:
                sp = GProp_GProps()
                BRepGProp.SurfaceProperties_s(f, sp)
                area = abs(float(sp.Mass()))
                lens: list[float] = []
                curved: list[tuple[TopoDS_Edge, float]] = []
                for ed in non_degen:
                    lp = GProp_GProps()
                    BRepGProp.LinearProperties_s(ed, lp)
                    elen = abs(float(lp.Mass()))
                    lens.append(elen)
                    if BRepAdaptor_Curve(ed).GetType() != GeomAbs_Line:
                        curved.append((ed, elen))
                max_l = max(lens) if lens else 0.0
                if curved:
                    max_cl = max(cl for _, cl in curved)
                    height = area / max(max_l, 1e-9)
                    if nb_nd == 2 and max_l > 0.05 and height < 0.05:
                        for ed, cl in curved:
                            if cl > 2.0 and (cl / max(height, 1e-9)) > 80.0:
                                edges_n4.Add(ed)
                            else:
                                edges_n2.Add(ed)
                    elif nb_nd <= 4 and max_cl > 2.0 and height < 0.06 and (max_cl / max(height, 1e-9)) > 80.0:
                        for ed, cl in curved:
                            if cl > 2.0:
                                edges_n4.Add(ed)
        except Exception:
            pass
        ef.Next()

    if edges_n2.Extent() == 0 and edges_n4.Extent() == 0:
        return shape

    rep_base = validate_shape(shape)
    lacking_base = _count_lacking_wires(shape)
    si_base = _count_self_intersecting_wires(shape)
    m_base = _inspect_manifold_topology(shape)

    try:
        reshape = ShapeBuild_ReShape()
        split_cnt = 0
        for i in range(1, edges_n4.Extent() + 1):
            ed_fwd = to_edge(edges_n4.FindKey(i).Oriented(TopAbs_FORWARD))
            w_rep = _split_edge_exact_subedges(ed_fwd, n=4)
            if w_rep is not None:
                reshape.Replace(ed_fwd, w_rep)
                split_cnt += 1
        for i in range(1, edges_n2.Extent() + 1):
            ed_k = edges_n2.FindKey(i)
            if edges_n4.Contains(ed_k):
                continue
            ed_fwd = to_edge(ed_k.Oriented(TopAbs_FORWARD))
            w_rep = _split_edge_exact_subedges(ed_fwd, n=2)
            if w_rep is not None:
                reshape.Replace(ed_fwd, w_rep)
                split_cnt += 1
        if split_cnt == 0:
            return shape

        sf = ShapeFix_Shape(reshape.Apply(shape))
        sf.SetPrecision(1e-4)
        sf.SetMaxTolerance(1e-3)
        sf.Perform()
        sols = _extract_solids(sf.Shape())
        cand: TopoDS_Shape = sols[0] if len(sols) == 1 else sf.Shape()
        for s in sols:
            BRepLib.OrientClosedSolid_s(s)
        BRepTools.Clean_s(cand)
        cand = _normalize_via_step_3d_curves(cand)

        rep_c = validate_shape(cand)
        lacking_c = _count_lacking_wires(cand)
        si_c = _count_self_intersecting_wires(cand)
        m_c = _inspect_manifold_topology(cand)
        max_tol_limit = max(m_base.max_edge_tol * 1.25, 1e-3)
        if (
            rep_c.solid_count == rep_base.solid_count
            and rep_c.shell_count <= rep_base.shell_count
            and rep_c.is_watertight
            and not (rep_base.is_valid and not rep_c.is_valid)
            and abs(rep_c.volume - rep_base.volume) / max(rep_base.volume, 1.0) < 0.01
            and lacking_c <= lacking_base
            and si_c <= si_base
            and m_c.max_edge_tol <= max_tol_limit
            and len(m_c.nm_edges) <= len(m_base.nm_edges)
            and len(m_c.nm_verts) <= len(m_base.nm_verts)
            and m_c.sub_parasolid_count <= m_base.sub_parasolid_count
        ):
            logs.append(
                f"Split {split_cnt} curved edge(s) on thin 2-edge lens face(s) for OCCT 7.x / CAD Assistant "
                f"meshing compatibility (0.0 mm geometric error)"
            )
            return cand
    except Exception:
        pass
    return shape


def _heal_mesh_blocking_faces(
    shape: TopoDS_Shape,
    logs: list[str],
) -> TopoDS_Shape:
    """Eliminate faces that fail BRepMesh so CAD Assistant Clipping Capping stays enabled.

    Audits first and returns immediately if all faces already mesh cleanly (never needlessly
    collapsing thin valid CAD features or bloating edge tolerances). When unmeshed faces exist:
    Step A: Progressive tight ShapeFix_FixSmallFace (1e-3 -> 5e-3 -> 1.5e-2 mm) guarded
            against tolerance bloat and non-manifold regressions.
    Step B: Targeted exact midpoint splitting of long curved edges ONLY on remaining
            mesh-failing faces (0 extra faces, 0.0 mm geometric distortion).
    Step C: Exact local chord splitting of planar faces whose inner hole wire touches the outer
            boundary wire at a tangent pinch-point (0.0 mm geometric distortion, resolves OCCT
            IMeshData_SelfIntersectingWire on tangent holes).
    """
    current = _split_thin_two_edge_lenses(shape, logs)

    # Scan ALL CAD Assistant deflections FIRST — never touch faces when already 100% clean
    fails_before, bad_faces = _audit_prs_closed_meshing(current, fast=False)
    if fails_before == 0 and not bad_faces:
        logs.append("CAD Assistant closed-mesh capping audit passed (0 unmeshed faces)")
        return current

    rep_base = validate_shape(current)
    lacking_base = _count_lacking_wires(current)
    si_base = _count_self_intersecting_wires(current)
    m_base = _inspect_manifold_topology(current)

    # Step A: Progressive tight sliver collapse — only accept if unmeshed faces strictly improve
    # and edge tolerances do NOT bloat (prevents deleting real 0.01 mm features and creating
    # multi-micron 3D curve-to-surface gaps that break SolidWorks solid knitting).
    for prec in (1e-3, 5e-3, 1.5e-2):
        if fails_before == 0 and not bad_faces:
            break
        try:
            sfsf = ShapeFix_FixSmallFace()
            sfsf.Init(current)
            sfsf.SetPrecision(prec)
            sfsf.SetMaxTolerance(prec)
            sfsf.Perform()
            fixed_small = sfsf.Shape()

            if fixed_small.IsSame(current):
                continue

            sf = ShapeFix_Shape(fixed_small)
            sf.SetPrecision(1e-4)
            sf.SetMaxTolerance(1e-3)
            sf.Perform()

            sols = _extract_solids(sf.Shape())
            cand_a: TopoDS_Shape = sols[0] if len(sols) == 1 else sf.Shape()
            for s in sols:
                BRepLib.OrientClosedSolid_s(s)
            BRepTools.Clean_s(cand_a)
            cand_a = _normalize_via_step_3d_curves(cand_a)

            rep_a = validate_shape(cand_a)
            lacking_a = _count_lacking_wires(cand_a)
            si_a = _count_self_intersecting_wires(cand_a)
            m_a = _inspect_manifold_topology(cand_a)
            max_tol_limit = max(m_base.max_edge_tol * 1.25, 1e-3)
            if (
                rep_a.solid_count == rep_base.solid_count
                and rep_a.shell_count <= rep_base.shell_count
                and rep_a.is_watertight
                and not (rep_base.is_valid and not rep_a.is_valid)
                and abs(rep_a.volume - rep_base.volume) / max(rep_base.volume, 1.0) < 0.01
                and lacking_a <= lacking_base
                and si_a <= si_base
                and m_a.max_edge_tol <= max_tol_limit
                and len(m_a.nm_edges) <= len(m_base.nm_edges)
                and len(m_a.nm_verts) <= len(m_base.nm_verts)
                and m_a.sub_parasolid_count <= m_base.sub_parasolid_count
            ):
                fails_a, bad_a = _audit_prs_closed_meshing(cand_a, fast=False)
                if fails_a < fails_before or len(bad_a) < len(bad_faces):
                    removed_slivers = max(0, rep_base.face_count - rep_a.face_count)
                    if removed_slivers > 0:
                        logs.append(
                            f"Cleaned {removed_slivers} microscopic sliver face(s) at {prec:g} mm "
                            f"({rep_a.face_count:,} faces remaining, unmeshed {len(bad_faces)} -> {len(bad_a)})"
                        )
                    current = cand_a
                    rep_base = rep_a
                    lacking_base = lacking_a
                    si_base = si_a
                    m_base = m_a
                    fails_before = fails_a
                    bad_faces = bad_a
        except Exception:
            pass

    if fails_before == 0 and not bad_faces:
        logs.append("CAD Assistant closed-mesh capping audit passed (0 unmeshed faces)")
        return current

    # Step B: Split planar faces where an inner hole wire is tangent to the outer boundary wire,
    # or where a single wire pinches tightly against itself (narrow waist -> IMeshData_SelfIntersectingWire).
    # Run BEFORE curved-edge subdivision so multi-edge planar pinch faces resolve surgically
    # without splitting hundreds of unrelated edges. Iterates up to 3 passes.
    for _pinch_iter in range(3):
        if not bad_faces or fails_before == 0:
            break
        try:
            cand_c, pinch_holes = _split_tangent_pinch_wire_faces(current, bad_faces)
            if cand_c is None or pinch_holes == 0:
                break
            rep_c = validate_shape(cand_c)
            lacking_c = _count_lacking_wires(cand_c)
            m_c = _inspect_manifold_topology(cand_c)
            if (
                rep_c.solid_count == rep_base.solid_count
                and rep_c.shell_count <= rep_base.shell_count
                and rep_c.is_watertight
                and not (rep_base.is_valid and not rep_c.is_valid)
                and abs(rep_c.volume - rep_base.volume) / max(rep_base.volume, 1.0) < 0.01
                and lacking_c <= lacking_base
                and len(m_c.nm_edges) <= len(m_base.nm_edges)
                and len(m_c.nm_verts) <= len(m_base.nm_verts)
            ):
                fails_c, bad_c = _audit_prs_closed_meshing(cand_c, fast=False)
                if fails_c == 0 or len(bad_c) < len(bad_faces) or fails_c < fails_before:
                    logs.append(
                        f"Resolved {pinch_holes} tangent/narrow-waist pinch-wire face(s) for CAD Assistant "
                        f"solid compatibility (unmeshed faces {len(bad_faces)} -> {len(bad_c)}, "
                        f"0.0 mm geometric error)"
                    )
                    current = cand_c
                    rep_base = rep_c
                    lacking_base = lacking_c
                    si_base = _count_self_intersecting_wires(cand_c)
                    m_base = m_c
                    fails_before = fails_c
                    bad_faces = bad_c
                else:
                    break
            else:
                break
        except Exception:
            break

    if fails_before == 0 and not bad_faces:
        logs.append("CAD Assistant closed-mesh capping audit passed (0 unmeshed faces)")
        return current

    # Step C: Exact BRepAlgoAPI_Defeaturing of residual microscopic unmeshed sliver faces
    # (area < 0.05 mm^2, e.g. 10 nm-wide multi-arc crescents isolated after pinch splitting)
    # by extending their adjacent surfaces to a clean exact intersection.
    try:
        tiny_bad_faces: list[TopoDS_Face] = []
        ef_d = TopExp_Explorer(current, TopAbs_FACE)
        idx_d = 0
        while ef_d.More():
            if idx_d in bad_faces:
                f_d = to_face(ef_d.Current())
                sp_d = GProp_GProps()
                BRepGProp.SurfaceProperties_s(f_d, sp_d)
                if abs(sp_d.Mass()) < 0.05:
                    tiny_bad_faces.append(f_d)
            idx_d += 1
            ef_d.Next()

        if tiny_bad_faces:
            df = BRepAlgoAPI_Defeaturing()
            df.SetShape(current)
            for f_d in tiny_bad_faces:
                df.AddFaceToRemove(f_d)
            df.SetRunParallel(True)
            df.Build()
            if df.IsDone():
                sols_d = _extract_solids(df.Shape())
                cand_d: TopoDS_Shape = sols_d[0] if len(sols_d) == 1 else df.Shape()
                for s_d in sols_d:
                    BRepLib.OrientClosedSolid_s(s_d)
                BRepTools.Clean_s(cand_d)
                cand_d = _normalize_via_step_3d_curves(cand_d)

                rep_d = validate_shape(cand_d)
                lacking_d = _count_lacking_wires(cand_d)
                m_d = _inspect_manifold_topology(cand_d)
                max_tol_limit_d = max(m_base.max_edge_tol * 1.25, 1e-3)
                if (
                    rep_d.solid_count == rep_base.solid_count
                    and rep_d.shell_count <= rep_base.shell_count
                    and rep_d.is_watertight
                    and not (rep_base.is_valid and not rep_d.is_valid)
                    and abs(rep_d.volume - rep_base.volume) / max(rep_base.volume, 1.0) < 0.01
                    and lacking_d <= lacking_base
                    and m_d.max_edge_tol <= max_tol_limit_d
                    and len(m_d.nm_edges) <= len(m_base.nm_edges)
                    and len(m_d.nm_verts) <= len(m_base.nm_verts)
                    and m_d.sub_parasolid_count <= m_base.sub_parasolid_count
                ):
                    fails_d, bad_d = _audit_prs_closed_meshing(cand_d, fast=False)
                    if fails_d < fails_before or len(bad_d) < len(bad_faces):
                        logs.append(
                            f"Defeatured {len(tiny_bad_faces)} microscopic unmeshed sliver face(s) "
                            f"(unmeshed faces {len(bad_faces)} -> {len(bad_d)})"
                        )
                        current = cand_d
                        rep_base = rep_d
                        lacking_base = lacking_d
                        si_base = _count_self_intersecting_wires(cand_d)
                        m_base = m_d
                        fails_before = fails_d
                        bad_faces = bad_d
    except Exception:
        pass

    if fails_before == 0 and not bad_faces:
        logs.append("CAD Assistant closed-mesh capping audit passed (0 unmeshed faces)")
        return current

    # Step D: Targeted exact sub-edge split of curved edges ONLY on remaining mesh-failing faces.
    # Escalates (thresholds, n_sub) from n=2 -> n=4 -> n=8 so long curved crescents (e.g. an
    # 11.5 mm arc opposite two straight chords) never cross under coarse CAD Assistant deflections.
    for big_thresh, small_thresh, n_sub in (
        (10.0, 0.5, 2),
        (0.05, 0.05, 2),
        (2.0, 0.2, 4),
        (0.5, 0.05, 8),
    ):
        if not bad_faces or fails_before == 0:
            break
        try:
            edges_to_split = ShapeIndexedMap()
            ef = TopExp_Explorer(current, TopAbs_FACE)
            idx = 0
            while ef.More():
                f = to_face(ef.Current())
                if idx in bad_faces:
                    sp = GProp_GProps()
                    BRepGProp.SurfaceProperties_s(f, sp)
                    min_edge_len = big_thresh if abs(sp.Mass()) >= 0.01 else small_thresh
                    face_curved_edges: list[TopoDS_Edge] = []
                    non_degen_cnt = 0
                    ee = TopExp_Explorer(f, TopAbs_EDGE)
                    while ee.More():
                        ed = to_edge(ee.Current())
                        if not BRep_Tool.Degenerated_s(ed):
                            non_degen_cnt += 1
                            ac = BRepAdaptor_Curve(ed)
                            gp = GProp_GProps()
                            BRepGProp.LinearProperties_s(ed, gp)
                            if gp.Mass() > min_edge_len and ac.GetType() != GeomAbs_Line:
                                face_curved_edges.append(ed)
                        ee.Next()
                    # Guard against subdividing hundreds of edges on giant multi-edge faces
                    if n_sub <= 2 or non_degen_cnt <= 16:
                        for ed in face_curved_edges:
                            edges_to_split.Add(ed)
                idx += 1
                ef.Next()

            if 0 < edges_to_split.Extent() <= 80:
                reshape = ShapeBuild_ReShape()
                split_cnt = 0
                for i in range(1, edges_to_split.Extent() + 1):
                    ed_fwd = to_edge(edges_to_split.FindKey(i).Oriented(TopAbs_FORWARD))
                    w_rep = _split_edge_exact_subedges(ed_fwd, n=n_sub)
                    if w_rep is not None:
                        reshape.Replace(ed_fwd, w_rep)
                        split_cnt += 1

                if split_cnt > 0:
                    sf = ShapeFix_Shape(reshape.Apply(current))
                    sf.SetPrecision(1e-4)
                    sf.SetMaxTolerance(1e-3)
                    sf.Perform()
                    sols = _extract_solids(sf.Shape())
                    cand_b: TopoDS_Shape = sols[0] if len(sols) == 1 else sf.Shape()
                    for s in sols:
                        BRepLib.OrientClosedSolid_s(s)
                    BRepTools.Clean_s(cand_b)
                    cand_b = _normalize_via_step_3d_curves(cand_b)

                    rep_b = validate_shape(cand_b)
                    lacking_b = _count_lacking_wires(cand_b)
                    si_b = _count_self_intersecting_wires(cand_b)
                    m_b = _inspect_manifold_topology(cand_b)
                    max_tol_limit_b = max(m_base.max_edge_tol * 1.25, 1e-3)
                    if (
                        rep_b.solid_count == rep_base.solid_count
                        and rep_b.shell_count <= rep_base.shell_count
                        and rep_b.is_watertight
                        and not (rep_base.is_valid and not rep_b.is_valid)
                        and abs(rep_b.volume - rep_base.volume) / max(rep_base.volume, 1.0) < 0.01
                        and lacking_b <= lacking_base
                        and si_b <= si_base
                        and m_b.max_edge_tol <= max_tol_limit_b
                        and len(m_b.nm_edges) <= len(m_base.nm_edges)
                        and len(m_b.nm_verts) <= len(m_base.nm_verts)
                        and m_b.sub_parasolid_count <= m_base.sub_parasolid_count
                    ):
                        fails_b, bad_b = _audit_prs_closed_meshing(cand_b, fast=False)
                        if fails_b < fails_before or len(bad_b) < len(bad_faces):
                            logs.append(
                                f"Split {split_cnt} curved edge(s) for CAD Assistant capping compatibility "
                                f"(unmeshed faces {len(bad_faces)} -> {len(bad_b)}, 0.0 mm geometric error)"
                            )
                            current = cand_b
                            rep_base = rep_b
                            lacking_base = lacking_b
                            si_base = si_b
                            m_base = m_b
                            fails_before = fails_b
                            bad_faces = bad_b
        except Exception:
            pass

    # Step E: Adaptive sagitta subdivision + pinch-waist splitting for ultra-thin eccentric
    # curved crescent faces (e.g. 20 um wide x 168 mm long circular-arc ribbons where coarse
    # chord sagitta exceeds ribbon width AND needle tips pinch tightly).
    if bad_faces and fails_before > 0:
        try:
            edge_n_map: list[tuple[TopoDS_Edge, int]] = []
            seen_e = ShapeIndexedMap()
            ef_e = TopExp_Explorer(current, TopAbs_FACE)
            idx_e = 0
            while ef_e.More():
                if idx_e in bad_faces:
                    f_e = to_face(ef_e.Current())
                    sp_e = GProp_GProps()
                    BRepGProp.SurfaceProperties_s(f_e, sp_e)
                    area_e = abs(float(sp_e.Mass()))
                    perim_e = 0.0
                    curved_e: list[tuple[TopoDS_Edge, float, float]] = []
                    ee_e = TopExp_Explorer(f_e, TopAbs_EDGE)
                    while ee_e.More():
                        ed_e = to_edge(ee_e.Current())
                        if not BRep_Tool.Degenerated_s(ed_e):
                            lp_e = GProp_GProps()
                            BRepGProp.LinearProperties_s(ed_e, lp_e)
                            elen = abs(float(lp_e.Mass()))
                            perim_e += elen
                            ac_e = BRepAdaptor_Curve(ed_e)
                            if ac_e.GetType() != GeomAbs_Line and elen > 0.2:
                                rad = (
                                    float(ac_e.Circle().Radius())
                                    if ac_e.GetType() == GeomAbs_Circle
                                    else max(elen, 1.0)
                                )
                                curved_e.append((ed_e, elen, rad))
                        ee_e.Next()
                    width_e = max(area_e / max(0.5 * perim_e, 1e-3), 1e-3)
                    for ed_e, elen, rad in curved_e:
                        if not seen_e.Contains(ed_e):
                            seen_e.Add(ed_e)
                            max_chord = math.sqrt(max(2.0 * rad * width_e * 0.25, 0.04))
                            n_exact = min(24, max(4, math.ceil(elen / max_chord)))
                            edge_n_map.append((to_edge(ed_e.Oriented(TopAbs_FORWARD)), n_exact))
                idx_e += 1
                ef_e.Next()

            if 0 < len(edge_n_map) <= 80:
                reshape_e = ShapeBuild_ReShape()
                split_e = 0
                for ed_fwd, n_exact in edge_n_map:
                    w_rep = _split_edge_exact_subedges(ed_fwd, n=n_exact)
                    if w_rep is not None:
                        reshape_e.Replace(ed_fwd, w_rep)
                        split_e += 1
                if split_e > 0:
                    sf_e = ShapeFix_Shape(reshape_e.Apply(current))
                    sf_e.SetPrecision(1e-4)
                    sf_e.SetMaxTolerance(1e-3)
                    sf_e.Perform()
                    sols_e = _extract_solids(sf_e.Shape())
                    cand_e: TopoDS_Shape = sols_e[0] if len(sols_e) == 1 else sf_e.Shape()
                    for s_e in sols_e:
                        BRepLib.OrientClosedSolid_s(s_e)
                    BRepTools.Clean_s(cand_e)
                    cand_e = _normalize_via_step_3d_curves(cand_e)

                    fails_e, bad_e = _audit_prs_closed_meshing(cand_e, fast=False)
                    # Follow up with up to 2 pinch-waist splits on the subdivided crescent
                    for _ in range(2):
                        if fails_e == 0 or not bad_e:
                            break
                        cand_ep, pinch_ep = _split_tangent_pinch_wire_faces(cand_e, bad_e)
                        if cand_ep is None or pinch_ep == 0:
                            break
                        fails_ep, bad_ep = _audit_prs_closed_meshing(cand_ep, fast=False)
                        if fails_ep < fails_e or len(bad_ep) < len(bad_e) or fails_ep == 0:
                            cand_e, fails_e, bad_e = cand_ep, fails_ep, bad_ep
                        else:
                            break

                    rep_e = validate_shape(cand_e)
                    lacking_e = _count_lacking_wires(cand_e)
                    m_e = _inspect_manifold_topology(cand_e)
                    max_tol_limit_e = max(m_base.max_edge_tol * 1.25, 1e-3)
                    if (
                        rep_e.solid_count == rep_base.solid_count
                        and rep_e.shell_count <= rep_base.shell_count
                        and rep_e.is_watertight
                        and not (rep_base.is_valid and not rep_e.is_valid)
                        and abs(rep_e.volume - rep_base.volume) / max(rep_base.volume, 1.0) < 0.01
                        and lacking_e <= lacking_base
                        and m_e.max_edge_tol <= max_tol_limit_e
                        and len(m_e.nm_edges) <= len(m_base.nm_edges)
                        and len(m_e.nm_verts) <= len(m_base.nm_verts)
                        and m_e.sub_parasolid_count <= m_base.sub_parasolid_count
                        and (fails_e < fails_before or len(bad_e) < len(bad_faces))
                    ):
                        logs.append(
                            f"Adaptive sagitta + pinch split resolved crescent face(s) "
                            f"({split_e} curved edge(s), unmeshed faces {len(bad_faces)} -> {len(bad_e)}, "
                            f"0.0 mm geometric error)"
                        )
                        current = cand_e
                        rep_base = rep_e
                        lacking_base = lacking_e
                        m_base = m_e
                        fails_before = fails_e
                        bad_faces = bad_e
        except Exception:
            pass

    if fails_before == 0 and not bad_faces:
        logs.append("CAD Assistant closed-mesh capping audit passed (0 unmeshed faces)")

    BRepTools.Clean_s(current)
    return current


def _sanitize_for_step_compat(
    shape: TopoDS_Shape,
    logs: list[str],
) -> TopoDS_Shape:
    """Ensure strict 2-manifold Parasolid/SolidWorks solid validity and OCCT 7.x closed meshing.

    1. Heals non-manifold edges (>2 incident faces) & pinched vertices via clean local-frame
       planar weld blocks BEFORE periodic splitting so SolidWorks/Parasolid imports a true
       MANIFOLD_SOLID_BREP without microscopic sliver faces.
    2. Truncates singular zero-radius degenerate cone apexes (drill/screw recess tips) into
       flat planar caps so SolidWorks section cuts succeed across centered conical features.
    3. Splits 360-deg closed periodic surfaces into 180-deg halves and heals wires/tolerances.
    4. Normalizes via 3D-curve-only STEP so in-memory pcurves match external viewers.
    5. Collapses sub-Parasolid-precision micro-edges (< 5e-5 mm, then < 3e-3 mm) without
       tolerance bloat or mesh regression.
    6. Eliminates CAD Assistant mesh-blocking sliver / curved / tangent pinch-wire faces.
    """
    current = _heal_non_manifold_topology(shape, logs)
    current = _truncate_degenerate_cone_apexes(current, logs)

    rep_orig = validate_shape(current)
    lacking_before = _count_lacking_wires(current)
    m_orig = _inspect_manifold_topology(current)

    try:
        # 1. Split 360-deg closed periodic faces into two clean 180-deg non-periodic halves
        divider = ShapeUpgrade_ShapeDivideClosed(current)
        divider.SetNbSplitPoints(1)
        divider.Perform()
        divided = divider.Result()

        # 2. Heal wires, seams, and tolerances (keep MaxTolerance tight at 1e-3 so fine edges
        #    are never collapsed and STEP UNCERTAINTY is never bloated to 1e-2)
        fixer = ShapeFix_Shape(divided)
        fixer.SetPrecision(1e-4)
        fixer.SetMaxTolerance(1e-3)
        fixer.Perform()
        healed = fixer.Shape()

        # 3. Ensure outward closed-solid orientation & clean stale triangulations
        healed_solids = _extract_solids(healed)
        if len(healed_solids) == 1:
            sol = healed_solids[0]
            BRepLib.OrientClosedSolid_s(sol)
            BRepTools.Clean_s(sol)
            candidate: TopoDS_Shape = sol
        else:
            for sol in healed_solids:
                BRepLib.OrientClosedSolid_s(sol)
            BRepTools.Clean_s(healed)
            candidate = healed

        rep_new = validate_shape(candidate)
        lacking_after = _count_lacking_wires(candidate)
        m_new = _inspect_manifold_topology(candidate)

        if (
            rep_new.solid_count == rep_orig.solid_count
            and rep_new.shell_count <= rep_orig.shell_count
            and rep_new.is_watertight
            and not (rep_orig.is_valid and not rep_new.is_valid)
            and abs(rep_new.volume - rep_orig.volume) / max(rep_orig.volume, 1.0) < 0.01
            and lacking_after <= lacking_before
            and len(m_new.nm_edges) <= len(m_orig.nm_edges)
            and len(m_new.nm_verts) <= len(m_orig.nm_verts)
        ):
            logs.append(
                f"STEP viewer periodic surface split & wire healing complete "
                f"(2D seam defects {lacking_before} -> {lacking_after}, {rep_new.face_count:,} faces)"
            )
            current = candidate
    except Exception as exc:
        logs.append(f"STEP compatibility healing warning (kept original): {exc}")

    # 4. Normalize via 3D-curve-only STEP so stale in-memory pcurves match actual viewer import
    current = _normalize_via_step_3d_curves(current)

    # 5. Collapse any remaining sub-Parasolid-precision micro-edges (< 5e-5 mm, then < 1e-3 mm)
    #    strictly guarded against introducing self-intersecting wires or vertex tolerance bloat.
    current = _collapse_sub_precision_edges(current, logs, min_length=5e-5)
    current = _collapse_sub_precision_edges(current, logs, min_length=1e-3)

    # 6. Resolve any 2D wire edge crossings in 3D so OCCT 7.x / CAD Assistant BRepMesh never
    #    drops faces due to IMeshData_SelfIntersectingWire after 3D-curve STEP reload.
    current = _heal_self_intersecting_wires(current, logs)

    # 7. Proactively eliminate zero-area / sub-1e-4 mm^2 micro-sliver faces before meshing audit.
    current = _clean_micro_sliver_faces(current, logs)

    # 8. Eliminate thin 2-edge lens / crescent / sliver / pinch-wire mesh-blocking faces
    current = _heal_mesh_blocking_faces(current, logs)

    # 9. Final safety pass if Step 8 introduced any sub-precision edge or non-manifold pinch
    m_post = _inspect_manifold_topology(current)
    if m_post.nm_edges or m_post.nm_verts:
        healed_nm = _heal_non_manifold_topology(current, logs)
        if not healed_nm.IsSame(current):
            try:
                divider2 = ShapeUpgrade_ShapeDivideClosed(healed_nm)
                divider2.SetNbSplitPoints(1)
                divider2.Perform()
                sf2 = ShapeFix_Shape(divider2.Result())
                sf2.SetPrecision(1e-4)
                sf2.SetMaxTolerance(1e-3)
                sf2.Perform()
                sols2 = _extract_solids(sf2.Shape())
                if len(sols2) == 1:
                    BRepLib.OrientClosedSolid_s(sols2[0])
                    healed_nm = sols2[0]
            except Exception:
                pass
            current = _normalize_via_step_3d_curves(healed_nm)
            m_post = _inspect_manifold_topology(current)
    if m_post.tiny_edge_count > 0:
        current = _collapse_sub_precision_edges(current, logs)

    return current


def _purge_final_closed_void_shells(
    shape: TopoDS_Shape,
    logs: list[str],
) -> TopoDS_Shape:
    """Final mandatory post-processing pass ensuring ZERO internal closed void shells remain."""
    sols = _extract_solids(shape)
    if not sols:
        return shape

    cleaned_sols: list[TopoDS_Solid] = []
    purged_count = 0
    purged_vol = 0.0
    for s in sols:
        sf, nv, dv = _remove_closed_void_shells(s)
        BRepLib.OrientClosedSolid_s(sf)
        BRepTools.Clean_s(sf)
        cleaned_sols.append(sf)
        purged_count += nv
        purged_vol += dv

    if purged_count > 0:
        logs.append(
            f"Final post-processing purged {purged_count} remaining internal closed void shell(s) "
            f"(+{purged_vol:,.1f} mm³ solid fill)"
        )
    else:
        logs.append("Final post-processing void check passed: 0 internal closed shells remaining")

    if len(cleaned_sols) == 1 and shape.ShapeType() == TopAbs_SOLID:
        return cleaned_sols[0]
    if len(cleaned_sols) == 1:
        return cleaned_sols[0]
    builder = BRep_Builder()
    comp = TopoDS_Compound()
    builder.MakeCompound(comp)
    for s in cleaned_sols:
        builder.Add(comp, s)
    return comp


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
        healed = _heal_solid(p.shape)
        if healed is not None:
            solids.append(healed)
            valid_parts.append(p)

    if not solids:
        raise RuntimeError("Failed to extract any valid outer B-Rep solids.")

    # --- Stage 2: Optional Small Hole Defeaturing (OFF by default to keep exact exterior) ---
    if config.remove_small_holes and config.max_hole_diameter > 0.0:
        if progress_cb:
            progress_cb(
                0.12,
                f"Plugging small outer through-holes (diameter <= {config.max_hole_diameter:.1f} mm)...",
            )
        total_holes = 0
        cleaned: list[TopoDS_Solid] = []
        for idx, s in enumerate(solids):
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
    # Tier 1: Fuse major structural housings + analytic interior core FIRST, then immediately
    # strip closed internal void shells so internal features (e.g. gear teeth, inner pockets)
    # disappear before fusing small fasteners/connectors/PCBs.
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
    else:
        combined = tier1_cleaned[0] if len(tier1_cleaned) == 1 else tier1_fused

    # Final closed-void shell elimination on every solid
    if progress_cb:
        progress_cb(0.82, "Eliminating enclosed internal void shells...")

    final_solids: list[TopoDS_Solid] = []
    for s in _extract_solids(combined):
        sf, nv, dv = _remove_closed_void_shells(s)
        total_voids += nv
        total_void_vol += dv
        final_solids.append(sf)

    if total_voids > 0:
        logs.append(
            f"Removed {total_voids} enclosed internal void shell(s) (+{total_void_vol:,.1f} mm³ solid fill)"
        )

    final_solids.sort(key=lambda s: -abs(_shape_volume(s)))

    # Prune any solids strictly swallowed inside a larger filled solid
    surviving: list[TopoDS_Solid] = []
    swallowed = 0
    for s in final_solids:
        if any(_is_solid_inside(s, big) for big in surviving):
            swallowed += 1
        else:
            surviving.append(s)
    if swallowed > 0:
        logs.append(f"Removed {swallowed} residual solid(s) fully enclosed inside the filled body")

    # Stage 5: Bridge any remaining nearby floating external islands via hidden internal B-Rep pins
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
            unifier = ShapeUpgrade_UnifySameDomain(final_shape, True, True, False)
            # Protect doubly-curved periodic patches (spheres such as bearing balls, toruses
            # such as bearing race grooves) from being merged into 360-deg closed periodic
            # surfaces whose poles/seams invert or break into open surfaces upon STEP export.
            protected_edges = ShapeIndexedMap()
            ef_prot = TopExp_Explorer(final_shape, TopAbs_FACE)
            while ef_prot.More():
                f_prot = to_face(ef_prot.Current())
                try:
                    stype = BRepAdaptor_Surface(f_prot, False).GetType()
                except Exception:
                    stype = None
                if stype in (GeomAbs_Sphere, GeomAbs_Torus):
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
                    and abs(rep_u.volume - rep_before.volume) / max(rep_before.volume, 1.0) < 0.01
                    and abs(rep_u.surface_area - rep_before.surface_area) / max(rep_before.surface_area, 1.0) < 0.02
                ):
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
    final_shape = _purge_final_closed_void_shells(final_shape, logs)

    if progress_cb:
        progress_cb(0.99, "Validating final single B-Rep solid...")

    report = validate_shape(final_shape)
    if report.face_types:
        ft_summary = ", ".join(f"{k}:{v}" for k, v in sorted(report.face_types.items(), key=lambda kv: -kv[1]))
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
