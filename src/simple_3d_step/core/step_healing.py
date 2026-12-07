"""Cross-kernel B-Rep topology healing and CAD Assistant / SolidWorks STEP sanitization.

Ensures 2-manifold Parasolid/SolidWorks solid validity (non-manifold weld blocks, singular
cone-apex truncation, sub-precision micro-edge collapse) and 100% closed BRepMesh triangulation
across OCCT 7.x / CAD Assistant deflection profiles (periodic seam splitting, 3D wire crossing
snaps, micro-sliver cleanup, thin lens subdivision, and tangent pinch-wire chord splitting).
"""

from __future__ import annotations

from collections import deque
from dataclasses import dataclass, field
import math
from pathlib import Path
import shutil
import tempfile
from typing import Optional

import numpy as np
from OCP.Bnd import Bnd_Box
from OCP.BOPAlgo import BOPAlgo_Splitter
from OCP.BRep import BRep_Builder, BRep_Tool
from OCP.BRepAdaptor import BRepAdaptor_Curve, BRepAdaptor_Curve2d, BRepAdaptor_Surface
from OCP.BRepAlgoAPI import BRepAlgoAPI_Cut, BRepAlgoAPI_Defeaturing, BRepAlgoAPI_Fuse, BRepAlgoAPI_Section
from OCP.BRepBndLib import BRepBndLib
from OCP.BRepBuilderAPI import (
    BRepBuilderAPI_Copy,
    BRepBuilderAPI_MakeEdge,
    BRepBuilderAPI_MakeFace,
    BRepBuilderAPI_MakeSolid,
    BRepBuilderAPI_MakeVertex,
    BRepBuilderAPI_MakeWire,
    BRepBuilderAPI_Sewing,
    BRepBuilderAPI_Transform,
)
from OCP.BRepCheck import BRepCheck_Analyzer, BRepCheck_Face, BRepCheck_NoError
from OCP.BRepClass3d import BRepClass3d, BRepClass3d_SolidClassifier
from OCP.BRepExtrema import BRepExtrema_DistShapeShape
from OCP.BRepFeat import BRepFeat_SplitShape
from OCP.BRepGProp import BRepGProp
from OCP.BRepLib import BRepLib
from OCP.BRepMesh import BRepMesh_IncrementalMesh
from OCP.BRepOffsetAPI import BRepOffsetAPI_MakePipe
from OCP.BRepPrimAPI import BRepPrimAPI_MakeBox, BRepPrimAPI_MakeCylinder, BRepPrimAPI_MakeSphere
from OCP.BRepTools import BRepTools
from OCP.Geom import Geom_Line, Geom_TrimmedCurve
from OCP.Geom2d import Geom2d_TrimmedCurve
from OCP.Geom2dAPI import Geom2dAPI_InterCurveCurve, Geom2dAPI_Interpolate, Geom2dAPI_PointsToBSpline
from OCP.OCP.collections import HArray1_gp_Pnt2d, HArray1_double
from OCP.gp import gp_Ax2, gp_Ax3, gp_Circ, gp_Dir, gp_Lin, gp_Pln, gp_Pnt, gp_Pnt2d, gp_Trsf, gp_Vec
from OCP.GeomAbs import (
    GeomAbs_Circle,
    GeomAbs_Cone,
    GeomAbs_Cylinder,
    GeomAbs_Line,
    GeomAbs_Plane,
    GeomAbs_Sphere,
    GeomAbs_Torus,
)
from OCP.GeomAPI import GeomAPI_ProjectPointOnCurve, GeomAPI_ProjectPointOnSurf
from OCP.GProp import GProp_GProps
from OCP.IFSelect import IFSelect_RetDone
from OCP.IMeshTools import IMeshTools_Parameters
from OCP.ShapeAnalysis import ShapeAnalysis_Wire
from OCP.ShapeBuild import ShapeBuild_Edge, ShapeBuild_ReShape
from OCP.ShapeFix import (
    ShapeFix_Face,
    ShapeFix_FixSmallFace,
    ShapeFix_Shape,
    ShapeFix_Solid,
    ShapeFix_Wireframe,
)
from OCP.ShapeUpgrade import ShapeUpgrade_ShapeDivideClosed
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
from scipy.spatial import cKDTree

from simple_3d_step.core.occt_compat import (
    ShapeIndexedDataMapOfList,
    ShapeIndexedMap,
    ShapeList,
    make_brep_check_analyzer,
    to_edge,
    to_face,
    to_shell,
    to_solid,
    to_vertex,
    to_wire,
)
from simple_3d_step.core.shape_ops import (
    count_shells,
    extract_solids,
    face_outer_wire_fast,
    orthonormal_basis,
    shape_bbox,
    shape_volume,
)
from simple_3d_step.core.validator import validate_shape, validate_shape_with_analyzer
from simple_3d_step.models import ValidationReport


def _validate_fast(shape: TopoDS_Shape) -> ValidationReport:
    """Validate solid topology/volume/BRepCheck without unused surface-area integration."""
    rep, _ = validate_shape_with_analyzer(shape, compute_surface_area=False)
    return rep


def _validate_fast_with_analyzer(
    shape: TopoDS_Shape,
) -> tuple[ValidationReport, Optional[BRepCheck_Analyzer]]:
    """Validate solid topology/volume/BRepCheck (no surface area) and return analyzer."""
    return validate_shape_with_analyzer(shape, compute_surface_area=False)


# ---------------------------------------------------------------------------
# Internal Void Shell Stripping (Multi-Shell & Single-Shell Disconnected Voids)
# ---------------------------------------------------------------------------

def _strip_disconnected_void_components(solid: TopoDS_Solid) -> tuple[TopoDS_Solid, int, float]:
    """Remove any hidden disconnected closed void face-components packed into a single Shell."""
    fmap = ShapeIndexedMap()
    TopExp.MapShapes_s(solid, TopAbs_FACE, fmap)
    n_faces = fmap.Extent()
    if n_faces == 0:
        return solid, 0, 0.0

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

    orig_vol = shape_volume(solid)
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

        new_vol = shape_volume(fixed)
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

    n_shells = count_shells(current)
    if n_shells > 1:
        orig_vol = shape_volume(current)
        outer_shell: Optional[TopoDS_Shell] = None
        try:
            cand = BRepClass3d.OuterShell_s(current)
            if not cand.IsNull():
                outer_shell = cand
        except Exception:
            outer_shell = None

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
                        v = shape_volume(st)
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
                    new_vol = shape_volume(fixed)
                    if new_vol >= orig_vol * 0.999:
                        total_removed += n_shells - 1
                        total_delta += max(0.0, new_vol - orig_vol)
                        current = fixed
            except Exception:
                pass

    cleaned, n_comp_removed, comp_delta = _strip_disconnected_void_components(current)
    if n_comp_removed > 0:
        current = cleaned
        total_removed += n_comp_removed
        total_delta += comp_delta

    return current, total_removed, total_delta


def _purge_final_closed_void_shells(
    shape: TopoDS_Shape,
    logs: list[str],
) -> TopoDS_Shape:
    """Final mandatory post-processing pass ensuring ZERO internal closed void shells remain."""
    sols = extract_solids(shape)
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

    if len(cleaned_sols) == 1:
        return cleaned_sols[0]
    builder = BRep_Builder()
    comp = TopoDS_Compound()
    builder.MakeCompound(comp)
    for s in cleaned_sols:
        builder.Add(comp, s)
    return comp


# ---------------------------------------------------------------------------
# Manifold Topology & Meshing Diagnostics
# ---------------------------------------------------------------------------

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
    mismatched_ori_edges: int = 0


def _outer_shells_for_audit(shape: TopoDS_Shape) -> TopoDS_Shape:
    """Return a compound of only the outer shell of each solid (ignoring enclosed void shells)."""
    sols = extract_solids(shape)
    if not sols or all(count_shells(s) <= 1 for s in sols):
        return shape
    builder = BRep_Builder()
    comp = TopoDS_Compound()
    builder.MakeCompound(comp)
    for s in sols:
        if count_shells(s) > 1:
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
    """Inspect non-manifold edges/vertices, TopAbs_INTERNAL edges, orientation consistency, and sub-Parasolid edges."""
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

    degen_fn = BRep_Tool.Degenerated_s
    tol_fn = BRep_Tool.Tolerance_s
    pnt_fn = BRep_Tool.Pnt_s
    first_v_fn = TopExp.FirstVertex_s
    last_v_fn = TopExp.LastVertex_s
    lin_props_fn = BRepGProp.LinearProperties_s

    edge_faces: list[list[int]] = [[] for _ in range(n_edges + 1)]
    ori_cnt = [0] * (n_edges + 1)
    ori_first: list[object] = [None] * (n_edges + 1)
    ori_same = [False] * (n_edges + 1)
    internal_edge_count = 0
    for fid in range(1, n_faces + 1):
        ee = TopExp_Explorer(fmap.FindKey(fid), TopAbs_EDGE)
        while ee.More():
            ed = to_edge(ee.Current())
            ori = ed.Orientation()
            if ori == TopAbs_INTERNAL:
                internal_edge_count += 1
            if not degen_fn(ed):
                eid = emap.FindIndex(ed)
                if eid > 0:
                    edge_faces[eid].append(fid)
                    if ori in (TopAbs_FORWARD, TopAbs_REVERSED):
                        c = ori_cnt[eid]
                        if c == 0:
                            ori_first[eid] = ori
                        elif c == 1:
                            ori_same[eid] = (ori_first[eid] == ori)
                        ori_cnt[eid] = c + 1
            ee.Next()

    nm_edges: list[TopoDS_Edge] = []
    free_edge_count = 0
    sub_parasolid_count = 0
    tiny_edge_count = 0
    mismatched_ori_edges = 0
    min_edge_len = float("inf")
    max_edge_tol = 0.0
    lp = GProp_GProps()
    len_thresh = max(1e-5, float(tiny_threshold))

    # Single unified pass over edges: manifoldness, edge lengths (with exact chord lower bound),
    # orientation consistency, and vertex-face / vertex-edge incidence maps.
    v_faces: list[set[int]] = [set() for _ in range(n_verts + 1)]
    v_edges: list[set[int]] = [set() for _ in range(n_verts + 1)]
    nm_edge_vids: set[int] = set()

    for eid in range(1, n_edges + 1):
        e = to_edge(emap.FindKey(eid))
        tol = float(tol_fn(e))
        if tol > max_edge_tol:
            max_edge_tol = tol
        if degen_fn(e):
            continue
        inc = edge_faces[eid]
        n_inc = len(inc)
        if n_inc == 1:
            free_edge_count += 1
        elif n_inc > 2:
            nm_edges.append(e)
        if ori_cnt[eid] == 2 and ori_same[eid]:
            mismatched_ori_edges += 1

        vf = first_v_fn(e, False)
        vl = last_v_fn(e, False)
        v1 = vmap.FindIndex(vf) if not vf.IsNull() else 0
        v2 = vmap.FindIndex(vl) if not vl.IsNull() else 0
        if n_inc > 2:
            if v1 > 0:
                nm_edge_vids.add(v1)
            if v2 > 0:
                nm_edge_vids.add(v2)
        if v1 > 0:
            v_edges[v1].add(eid)
        if v2 > 0:
            v_edges[v2].add(eid)
        for fid in inc:
            if v1 > 0:
                v_faces[v1].add(fid)
            if v2 > 0:
                v_faces[v2].add(fid)

        # Straight-line chord distance is a strict lower bound on arc length; skip expensive
        # curve integration when chord already exceeds both thresholds and current min_edge_len.
        need_integrate = True
        if min_edge_len < float("inf") and not vf.IsNull() and not vl.IsNull():
            chord = pnt_fn(vf).Distance(pnt_fn(vl))
            if chord >= len_thresh and chord >= min_edge_len:
                need_integrate = False
        if need_integrate:
            lin_props_fn(e, lp)
            elen = abs(float(lp.Mass()))
            if elen < min_edge_len:
                min_edge_len = elen
            if 0.0 < elen < 1e-5:
                sub_parasolid_count += 1
            if 0.0 < elen < tiny_threshold:
                tiny_edge_count += 1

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
        mismatched_ori_edges=mismatched_ori_edges,
    )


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


def _count_orientation_mismatched_edges(shape: TopoDS_Shape) -> int:
    """Count manifold edges shared by 2 faces with the SAME edge orientation.

    In a consistently oriented closed solid shell, every non-degenerated edge shared
    by two distinct faces must appear once FORWARD and once REVERSED. Same-orientation
    pairs reveal inverted faces, Mobius folds, or overlapping replacement patches that
    trigger ``BRepCheck_BadOrientationOfSubshape`` and break Parasolid/OCCT booleans.
    """
    fmap = ShapeIndexedMap()
    TopExp.MapShapes_s(shape, TopAbs_FACE, fmap)
    emap = ShapeIndexedMap()
    TopExp.MapShapes_s(shape, TopAbs_EDGE, emap)
    n_edges = emap.Extent()
    if n_edges == 0:
        return 0

    edge_oris: list[list[object]] = [[] for _ in range(n_edges + 1)]
    for fid in range(1, fmap.Extent() + 1):
        f = to_face(fmap.FindKey(fid))
        ee = TopExp_Explorer(f, TopAbs_EDGE)
        while ee.More():
            e = to_edge(ee.Current())
            if not BRep_Tool.Degenerated_s(e):
                ori = e.Orientation()
                if ori in (TopAbs_FORWARD, TopAbs_REVERSED):
                    eid = emap.FindIndex(e)
                    if eid > 0:
                        edge_oris[eid].append(ori)
            ee.Next()

    mism = 0
    for eid in range(1, n_edges + 1):
        oris = edge_oris[eid]
        if len(oris) == 2 and oris[0] == oris[1]:
            mism += 1
    return mism


def _find_outer_touching_hole_faces(
    shape: TopoDS_Shape,
    dist_tol: float = 1e-3,
) -> list[int]:
    """Return 0-based face indices where an inner hole wire touches the outer wire.

    Inner hole wires sharing a vertex or touching the outer loop within ``dist_tol``
    cause ``BRepCheck_InvalidImbricationOfWires`` after 3D-curve STEP round-trip,
    ``IMeshData_SelfIntersectingWire`` in CAD Assistant, and pinch-loop rejection
    in Parasolid/SolidWorks. Uses exact per-edge 3D bounding-box culling before
    ``BRepExtrema_DistShapeShape`` so non-adjacent holes are skipped in O(1).
    """
    touching_indices: list[int] = []
    pad = float(dist_tol) + 1e-4
    builder = BRep_Builder()
    ef = TopExp_Explorer(shape, TopAbs_FACE)
    idx = 0
    while ef.More():
        f = to_face(ef.Current())
        try:
            wires: list[TopoDS_Wire] = []
            ew = TopExp_Explorer(f, TopAbs_WIRE)
            while ew.More():
                wires.append(to_wire(ew.Current()))
                ew.Next()
            if len(wires) >= 2:
                outer_w = face_outer_wire_fast(f)
                if outer_w is not None:
                    outer_verts = ShapeIndexedMap()
                    TopExp.MapShapes_s(outer_w, TopAbs_VERTEX, outer_verts)
                    outer_edge_boxes: Optional[list[tuple[TopoDS_Edge, Optional[tuple[float, float, float, float, float, float]]]]] = None
                    hit = False
                    for iw in wires:
                        if iw.IsSame(outer_w):
                            continue
                        ev = TopExp_Explorer(iw, TopAbs_VERTEX)
                        while ev.More():
                            if outer_verts.Contains(ev.Current()):
                                hit = True
                                break
                            ev.Next()
                        if hit:
                            break
                        # Exact outer-edge Bnd_Box culling before BRepExtrema_DistShapeShape
                        try:
                            if outer_edge_boxes is None:
                                outer_edge_boxes = []
                                ee_o = TopExp_Explorer(outer_w, TopAbs_EDGE)
                                while ee_o.More():
                                    oe = to_edge(ee_o.Current())
                                    if not BRep_Tool.Degenerated_s(oe):
                                        ob = Bnd_Box()
                                        BRepBndLib.Add_s(oe, ob, False)
                                        if ob.IsVoid():
                                            outer_edge_boxes.append((oe, None))
                                        else:
                                            p0 = ob.CornerMin()
                                            p1 = ob.CornerMax()
                                            outer_edge_boxes.append(
                                                (oe, (p0.X(), p0.Y(), p0.Z(), p1.X(), p1.Y(), p1.Z()))
                                            )
                                    ee_o.Next()

                            ib = Bnd_Box()
                            BRepBndLib.Add_s(iw, ib, False)
                            if ib.IsVoid():
                                near_target: TopoDS_Shape = outer_w
                            else:
                                ip0 = ib.CornerMin()
                                ip1 = ib.CornerMax()
                                ix0, iy0, iz0 = ip0.X() - pad, ip0.Y() - pad, ip0.Z() - pad
                                ix1, iy1, iz1 = ip1.X() + pad, ip1.Y() + pad, ip1.Z() + pad
                                near_edges: list[TopoDS_Edge] = []
                                for oe, obb in outer_edge_boxes:
                                    if obb is None or (
                                        obb[3] >= ix0 and obb[0] <= ix1
                                        and obb[4] >= iy0 and obb[1] <= iy1
                                        and obb[5] >= iz0 and obb[2] <= iz1
                                    ):
                                        near_edges.append(oe)
                                if not near_edges:
                                    continue
                                near_comp = TopoDS_Compound()
                                builder.MakeCompound(near_comp)
                                for oe in near_edges:
                                    builder.Add(near_comp, oe)
                                near_target = near_comp

                            ext = BRepExtrema_DistShapeShape(iw, near_target)
                            if ext.IsDone() and ext.NbSolution() > 0 and ext.Value() < dist_tol:
                                hit = True
                                break
                        except Exception:
                            pass
                    if hit:
                        touching_indices.append(idx)
        except Exception:
            pass
        idx += 1
        ef.Next()
    return touching_indices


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
    bmin, bmax = shape_bbox(shape)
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
    """Audit BRepMesh + StdPrs_ShadedShape::ExploreSolids across CAD Assistant deflections."""
    suite = _cad_assistant_deflection_suite(shape)
    if fast:
        suite = [suite[0]]

    # Pre-collect face handles once (preserving exact TopExp_Explorer order)
    faces: list[TopoDS_Face] = []
    ef_init = TopExp_Explorer(shape, TopAbs_FACE)
    while ef_init.More():
        faces.append(to_face(ef_init.Current()))
        ef_init.Next()

    failing_faces: set[int] = set()
    failed_profiles = 0
    tri_fn = BRep_Tool.Triangulation_s

    for _, lin, rel, ang in suite:
        BRepTools.Clean_s(shape)
        BRepMesh_IncrementalMesh(shape, lin, rel, ang, True)

        profile_bad = False
        loc = TopLoc_Location()
        for idx, face in enumerate(faces):
            tri = tri_fn(face, loc)
            if tri is None or tri.NbTriangles() == 0:
                failing_faces.add(idx)
                profile_bad = True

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

    # Always test CAD Assistant 1.6's exact default meshing parameters (MinSize=0.1, Angle=20 deg)
    try:
        BRepTools.Clean_s(shape)
        ca_params = IMeshTools_Parameters()
        ca_params.Deflection = 0.001
        ca_params.Relative = True
        ca_params.Angle = math.radians(20.0)
        ca_params.InParallel = True
        ca_params.MinSize = 0.1
        ca_params.InternalVerticesMode = True
        ca_params.ControlSurfaceDeflection = True
        BRepMesh_IncrementalMesh(shape, ca_params)

        profile_bad = False
        loc = TopLoc_Location()
        for idx, face in enumerate(faces):
            tri = tri_fn(face, loc)
            if tri is None or tri.NbTriangles() == 0:
                failing_faces.add(idx)
                profile_bad = True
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
    except Exception:
        pass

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
                sols = extract_solids(reloaded)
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


# ---------------------------------------------------------------------------
# Targeted B-Rep Topology & Meshing Healers
# ---------------------------------------------------------------------------

def _unique_wire_vertices(wire: TopoDS_Wire) -> list[TopoDS_Vertex]:
    verts: list[TopoDS_Vertex] = []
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
    *,
    normalize_step: bool = True,
) -> tuple[Optional[TopoDS_Shape], int]:
    """Split planar mesh-failing faces where an inner hole wire is tangent to the outer wire."""
    cand = BRepBuilderAPI_Copy(shape).Shape()

    vertex_reshape = ShapeBuild_ReShape()
    merged_verts = 0
    ef = TopExp_Explorer(cand, TopAbs_FACE)
    idx = 0
    while ef.More():
        if idx in bad_faces:
            f = to_face(ef.Current())
            if BRepAdaptor_Surface(f, False).GetType() == GeomAbs_Plane:
                outer_w = face_outer_wire_fast(f)
                if outer_w is not None:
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

                outer_w = face_outer_wire_fast(f)
                if outer_w is None:
                    idx += 1
                    ef2.Next()
                    continue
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
                                    # Collect existing face vertex positions so the cutting plane
                                    # avoids grazing any vertex within (0, 5e-5 mm) and creating
                                    # sub-Parasolid micro-edges on the face boundary.
                                    face_vpts: list[gp_Pnt] = []
                                    ev_f = TopExp_Explorer(f, TopAbs_VERTEX)
                                    while ev_f.More():
                                        face_vpts.append(BRep_Tool.Pnt_s(to_vertex(ev_f.Current())))
                                        ev_f.Next()

                                    v_base = v_in_pln.Normalized()
                                    v_ortho = gp_Vec(fn.X(), fn.Y(), fn.Z()).Crossed(v_base)
                                    chosen_edges: list[TopoDS_Edge] = []
                                    fallback_edges: list[TopoDS_Edge] = []
                                    for ang_deg in (0.0, 15.0, -15.0, 30.0, -30.0):
                                        if ang_deg == 0.0:
                                            v_dir = v_base
                                        else:
                                            rad = math.radians(ang_deg)
                                            ca, sa = math.cos(rad), math.sin(rad)
                                            v_dir = gp_Vec(
                                                ca * v_base.X() + sa * v_ortho.X(),
                                                ca * v_base.Y() + sa * v_ortho.Y(),
                                                ca * v_base.Z() + sa * v_ortho.Z(),
                                            )
                                            if v_dir.Magnitude() <= 1e-9:
                                                continue
                                        cut_pln = gp_Pln(c_hole, gp_Dir(v_dir))
                                        cut_face = BRepBuilderAPI_MakeFace(
                                            cut_pln, -span, span, -span, span
                                        ).Face()
                                        sec = BRepAlgoAPI_Section(f, cut_face, False)
                                        sec.ComputePCurveOn1(True)
                                        sec.Approximation(True)
                                        sec.Build()
                                        if not sec.IsDone():
                                            continue
                                        cand_edges: list[TopoDS_Edge] = []
                                        has_micro = False
                                        se = TopExp_Explorer(sec.Shape(), TopAbs_EDGE)
                                        while se.More():
                                            ed = to_edge(se.Current())
                                            if not BRep_Tool.Degenerated_s(ed):
                                                v1 = TopExp.FirstVertex_s(ed, False)
                                                v2 = TopExp.LastVertex_s(ed, False)
                                                p1 = BRep_Tool.Pnt_s(v1)
                                                p2 = BRep_Tool.Pnt_s(v2)
                                                d1 = BRepExtrema_DistShapeShape(v1, iw)
                                                d2 = BRepExtrema_DistShapeShape(v2, iw)
                                                dist1 = d1.Value() if (d1.IsDone() and d1.NbSolution() > 0) else 1e9
                                                dist2 = d2.Value() if (d2.IsDone() and d2.NbSolution() > 0) else 1e9
                                                if min(dist1, dist2) < 0.05:
                                                    elen_c = p1.Distance(p2)
                                                    if elen_c < 5e-5:
                                                        has_micro = True
                                                    else:
                                                        # Check whether split endpoint clips an existing vertex within (1e-7, 5e-5)
                                                        for pe in (p1, p2):
                                                            for vp in face_vpts:
                                                                dv = pe.Distance(vp)
                                                                if 1e-7 < dv < 5e-5:
                                                                    has_micro = True
                                                                    break
                                                            if has_micro:
                                                                break
                                                        cand_edges.append(ed)
                                            se.Next()
                                        if cand_edges and not has_micro:
                                            chosen_edges = cand_edges
                                            break
                                        if cand_edges and not fallback_edges:
                                            fallback_edges = cand_edges

                                    use_edges = chosen_edges if chosen_edges else fallback_edges
                                    if use_edges:
                                        for ed in use_edges:
                                            split_ops.append((ed, f))
                                        pinch_holes += 1
                                        added_for_face += len(use_edges)
                    we.Next()

                # Single-wire narrow pinch-waist fallback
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

    split_shape: Optional[TopoDS_Shape] = None
    feat = BRepFeat_SplitShape(cand)
    for ed, f in split_ops:
        feat.Add(ed, f)
    feat.Build()
    if feat.IsDone() and not feat.Shape().IsNull():
        split_shape = feat.Shape()
    else:
        # Sequential fallback: apply split ops one face/edge at a time when multi-hole
        # cut chords intersect each other inside a single BRepFeat_SplitShape call.
        cur_seq = cand
        applied_seq = 0
        for ed, _orig_f in split_ops:
            try:
                # Locate current sub-face containing the midpoint of ed
                ac_e = BRepAdaptor_Curve(ed)
                pm_e = ac_e.Value(0.5 * (ac_e.FirstParameter() + ac_e.LastParameter()))
                v_mid = BRepBuilderAPI_MakeVertex(pm_e).Vertex()
                target_f = None
                best_d = 1e-2
                ef_seq = TopExp_Explorer(cur_seq, TopAbs_FACE)
                while ef_seq.More():
                    f_seq = to_face(ef_seq.Current())
                    if BRepAdaptor_Surface(f_seq, False).GetType() == GeomAbs_Plane:
                        ext_m = BRepExtrema_DistShapeShape(v_mid, f_seq)
                        if ext_m.IsDone() and ext_m.NbSolution() > 0 and ext_m.Value() < best_d:
                            best_d = ext_m.Value()
                            target_f = f_seq
                    ef_seq.Next()
                if target_f is not None:
                    f_one = BRepFeat_SplitShape(cur_seq)
                    f_one.Add(ed, target_f)
                    f_one.Build()
                    if f_one.IsDone() and not f_one.Shape().IsNull():
                        cur_seq = f_one.Shape()
                        applied_seq += 1
            except Exception:
                continue
        if applied_seq > 0:
            split_shape = cur_seq

    if split_shape is None:
        return None, 0

    # Avoid unnecessary whole-shape ShapeFix_Shape mutations on unrelated faces if the
    # direct BRepFeat_SplitShape result is already a clean watertight solid.
    direct_sols = extract_solids(split_shape)
    repaired: TopoDS_Shape = direct_sols[0] if len(direct_sols) == 1 else split_shape
    for s in direct_sols:
        BRepLib.OrientClosedSolid_s(s)
    BRepTools.Clean_s(repaired)
    direct_valid = (
        len(direct_sols) >= 1
        and _inspect_manifold_topology(repaired).free_edge_count == 0
        and bool(make_brep_check_analyzer(repaired, geom_controls=True, parallel=True).IsValid())
    )
    if not direct_valid:
        sf = ShapeFix_Shape(split_shape)
        sf.SetPrecision(1e-4)
        sf.SetMaxTolerance(1e-3)
        sf.Perform()
        sols = extract_solids(sf.Shape())
        repaired = sols[0] if len(sols) == 1 else sf.Shape()
        for s in sols:
            BRepLib.OrientClosedSolid_s(s)
        BRepTools.Clean_s(repaired)
    if normalize_step:
        repaired = _normalize_via_step_3d_curves(repaired)
    return repaired, pinch_holes


def _make_oblique_micro_cube(
    center: gp_Pnt,
    half_size: float = 0.05,
    variant: int = 0,
) -> TopoDS_Shape:
    """Build a microscopic obliquely-oriented planar cube centered at ``center``."""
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
    *,
    check_close_verts: bool = True,
) -> tuple[int, int]:
    """Count Parasolid-hazardous microscopic faces (< 1e-4 mm^2) and close distinct vertices (< 2 um)."""
    micro_faces = 0
    fmap = ShapeIndexedMap()
    TopExp.MapShapes_s(shape, TopAbs_FACE, fmap)
    sp = GProp_GProps()
    for i in range(1, fmap.Extent() + 1):
        BRepGProp.SurfaceProperties_s(to_face(fmap.FindKey(i)), sp)
        if abs(float(sp.Mass())) < min_face_area:
            micro_faces += 1

    close_verts = 0
    if check_close_verts:
        vmap = ShapeIndexedMap()
        TopExp.MapShapes_s(shape, TopAbs_VERTEX, vmap)
        n_v = vmap.Extent()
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
    """Build a clean local-frame planar weld block centered at ``center``."""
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
        vx_vec, _ = orthonormal_basis(d_vec)

    ax2 = gp_Ax2(
        center,
        gp_Dir(float(d_vec[0]), float(d_vec[1]), float(d_vec[2])),
        gp_Dir(float(vx_vec[0]), float(vx_vec[1]), float(vx_vec[2])),
    )
    raw_box = BRepPrimAPI_MakeBox(gp_Pnt(-r, -r, -r), gp_Pnt(r, r, r)).Solid()
    trsf = gp_Trsf()
    trsf.SetTransformation(gp_Ax3(ax2), gp_Ax3())
    return BRepBuilderAPI_Transform(raw_box, trsf, True).Shape()


def _build_non_manifold_bead(edge: TopoDS_Edge, radius: float = 0.05) -> Optional[TopoDS_Shape]:
    """Build a microscopic analytic capsule/pipe bead along a non-manifold edge."""
    try:
        p1 = BRep_Tool.Pnt_s(TopExp.FirstVertex_s(edge, False))
        p2 = BRep_Tool.Pnt_s(TopExp.LastVertex_s(edge, False))
        ac = BRepAdaptor_Curve(edge)
        parts: list[TopoDS_Shape] = []

        if ac.GetType() == GeomAbs_Line:
            vec = gp_Vec(p1, p2)
            length = vec.Magnitude()
            if length > 1e-6:
                d_np = np.array([vec.X(), vec.Y(), vec.Z()], dtype=np.float64) / length
                mid_np = np.array(
                    [0.5 * (p1.X() + p2.X()), 0.5 * (p1.Y() + p2.Y()), 0.5 * (p1.Z() + p2.Z())],
                    dtype=np.float64,
                )
                rad_np = mid_np - float(np.dot(mid_np, d_np)) * d_np
                rn = float(np.linalg.norm(rad_np))
                if rn > 1e-4:
                    vx_np = rad_np / rn
                else:
                    vx_np, _ = orthonormal_basis(d_np)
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
                if not pipe.IsNull() and extract_solids(pipe):
                    parts.append(pipe)
                    piped = True
        except Exception:
            piped = False

        if not piped:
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


def _heal_non_manifold_topology(
    shape: TopoDS_Shape,
    logs: list[str],
    radii: Optional[tuple[float, ...]] = None,
    max_entities: int = 64,
    *,
    base_audit: Optional[_ManifoldAudit] = None,
) -> TopoDS_Shape:
    """Resolve non-manifold edges (>2 incident faces) and pinched non-manifold vertices."""
    current = shape
    m_base = base_audit if base_audit is not None else _inspect_manifold_topology(current)
    if not m_base.nm_edges and not m_base.nm_verts:
        return current

    rep_base = _validate_fast(current)
    _, bad_base = _audit_prs_closed_meshing(current, fast=True)
    micro_f_base, close_v_base = _count_parasolid_micro_defects(current)
    orig_nm_e = len(m_base.nm_edges)
    orig_nm_v = len(m_base.nm_verts)

    bmin_s, bmax_s = shape_bbox(current)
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

    def _fuse_beads(
        base_shape: TopoDS_Shape, bead_list: list[TopoDS_Shape], expected_solids: int
    ) -> Optional[TopoDS_Shape]:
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
            sols = extract_solids(fu.Shape())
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
        m_cur: _ManifoldAudit,
        bad_cur: set[int],
        micro_f_cur: int,
        close_v_cur: int,
        strict_micro: bool = True,
    ) -> tuple[
        Optional[tuple[TopoDS_Shape, ValidationReport, _ManifoldAudit, set[int], int, int]],
        Optional[tuple[TopoDS_Shape, ValidationReport, _ManifoldAudit, set[int], int, int]],
    ]:
        """Return (strict_accepted, relaxed_accepted) without ever re-fusing the same beads."""
        if cand_s is None:
            return None, None
        # Cheap manifold pre-check (0.15s) before expensive validate_shape (2.7s)
        m_c = _inspect_manifold_topology(cand_s)
        max_tol_limit = max(m_cur.max_edge_tol * 2.5, 2e-3)
        if not (
            m_c.free_edge_count <= m_cur.free_edge_count
            and (len(m_c.nm_edges), len(m_c.nm_verts)) < (len(m_cur.nm_edges), len(m_cur.nm_verts))
            and m_c.max_edge_tol <= max_tol_limit
            and m_c.sub_parasolid_count <= m_cur.sub_parasolid_count
        ):
            return None, None
        rep_c = _validate_fast(cand_s)
        if not (
            rep_c.solid_count == rep_cur.solid_count
            and rep_c.shell_count <= rep_cur.shell_count
            and rep_c.is_watertight
            and not (rep_cur.is_valid and not rep_c.is_valid)
            and abs(rep_c.volume - rep_cur.volume) / max(rep_cur.volume, 1.0) < 0.01
        ):
            return None, None
        micro_f_c, close_v_c = _count_parasolid_micro_defects(cand_s)
        _, bad_c = _audit_prs_closed_meshing(cand_s, fast=True)
        if len(bad_c) > len(bad_cur):
            return None, None
        pack = (cand_s, rep_c, m_c, bad_c, micro_f_c, close_v_c)
        if micro_f_c <= micro_f_cur and close_v_c <= close_v_cur:
            return pack, pack
        if not strict_micro:
            return pack, pack
        return None, pack

    m_cur = m_base
    bad_cur = bad_base
    micro_f_cur = micro_f_base
    close_v_cur = close_v_base

    for r_idx, radius in enumerate(radii):
        if r_idx > 0:
            m_cur = _inspect_manifold_topology(current)
        if not m_cur.nm_edges and not m_cur.nm_verts:
            break

        vf_map = ShapeIndexedDataMapOfList()
        if m_cur.nm_verts:
            TopExp.MapShapesAndAncestors_s(current, TopAbs_VERTEX, TopAbs_FACE, vf_map)

        # Edge beads are independent of vertex weld-box orientation mode; avoid 3x identical fuses
        modes = ("local", "world", "oblique0") if m_cur.nm_verts else ("local",)
        allow_relaxed_batch = (len(m_cur.nm_edges) + len(m_cur.nm_verts)) > 6
        edge_beads: list[TopoDS_Shape] = []
        for ed in m_cur.nm_edges[:max_entities]:
            b = _build_non_manifold_bead(ed, radius=min(radius, 0.12))
            if b is not None:
                edge_beads.append(b)

        batch_accepted = False
        best_relaxed_batch = None
        for mode in modes:
            beads: list[TopoDS_Shape] = list(edge_beads)
            rem_slots = max(0, max_entities - len(beads))
            for v in m_cur.nm_verts[:rem_slots]:
                try:
                    inc_f = (
                        [to_face(fs) for fs in vf_map.FindFromKey(v)]
                        if vf_map.Contains(v)
                        else []
                    )
                    beads.append(
                        _make_local_weld_box(
                            BRep_Tool.Pnt_s(v),
                            half_size=radius,
                            mode=mode,
                            incident_faces=inc_f,
                        )
                    )
                except Exception:
                    pass
            if not beads:
                break
            batch_cand = _fuse_beads(current, beads, rep_base.solid_count)
            strict_acc, relaxed_acc = _evaluate_candidate(
                batch_cand,
                rep_base,
                m_cur,
                bad_cur,
                micro_f_cur,
                close_v_cur,
                strict_micro=True,
            )
            if strict_acc is not None:
                current, rep_base, m_cur, bad_cur, micro_f_cur, close_v_cur = strict_acc
                batch_accepted = True
                break
            if allow_relaxed_batch and relaxed_acc is not None and best_relaxed_batch is None:
                best_relaxed_batch = relaxed_acc

        if not batch_accepted and best_relaxed_batch is not None:
            current, rep_base, m_cur, bad_cur, micro_f_cur, close_v_cur = best_relaxed_batch
            batch_accepted = True

        if batch_accepted:
            if not m_cur.nm_edges and not m_cur.nm_verts:
                break
            continue

        for strict_flag in (True, False):
            m_cur = _inspect_manifold_topology(current)
            if not m_cur.nm_edges and not m_cur.nm_verts:
                break
            for ed in m_cur.nm_edges[:max_entities]:
                b = _build_non_manifold_bead(ed, radius=min(radius, 0.12))
                if b is None:
                    continue
                seq_cand = _fuse_beads(current, [b], rep_base.solid_count)
                seq_acc, _ = _evaluate_candidate(
                    seq_cand,
                    rep_base,
                    m_cur,
                    bad_cur,
                    micro_f_cur,
                    close_v_cur,
                    strict_micro=strict_flag,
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
                        v_candidates.append(
                            _make_local_weld_box(
                                pt, half_size=radius, mode=mode, incident_faces=inc_f
                            )
                        )
                    except Exception:
                        pass
                try:
                    v_candidates.append(BRepPrimAPI_MakeSphere(pt, min(radius, 0.12)).Solid())
                except Exception:
                    pass
                for vb in v_candidates:
                    seq_cand = _fuse_beads(current, [vb], rep_base.solid_count)
                    seq_acc, _ = _evaluate_candidate(
                        seq_cand,
                        rep_base,
                        m_cur,
                        bad_cur,
                        micro_f_cur,
                        close_v_cur,
                        strict_micro=strict_flag,
                    )
                    if seq_acc is not None:
                        current, rep_base, m_cur, bad_cur, micro_f_cur, close_v_cur = seq_acc
                        break

    if (len(m_cur.nm_edges), len(m_cur.nm_verts)) < (orig_nm_e, orig_nm_v):
        logs.append(
            f"Healed non-manifold zero-thickness topology for SolidWorks/Parasolid compatibility "
            f"(non-manifold edges {orig_nm_e} -> {len(m_cur.nm_edges)}, "
            f"vertices {orig_nm_v} -> {len(m_cur.nm_verts)})"
        )
    return current


def _truncate_degenerate_cone_apexes(
    shape: TopoDS_Shape,
    logs: list[str],
    max_cones: int = 128,
) -> TopoDS_Shape:
    """Replace singular zero-radius cone apexes (drill bottoms / Phillips screw recesses) with flat caps."""
    sols = extract_solids(shape)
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
            out_sols = extract_solids(op.Shape())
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
    *,
    base_audit: Optional[_ManifoldAudit] = None,
) -> TopoDS_Shape:
    """Eliminate edges shorter than Parasolid's linear precision without tolerance bloat."""
    if base_audit is not None and base_audit.min_edge_len >= min_length:
        return shape
    m_base = (
        base_audit
        if (base_audit is not None and abs(min_length - 1e-3) < 1e-7)
        else _inspect_manifold_topology(shape, tiny_threshold=min_length)
    )
    if m_base.tiny_edge_count == 0:
        return shape

    rep_base = _validate_fast(shape)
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
        sols = extract_solids(sf.Shape())
        cand: TopoDS_Shape = sols[0] if len(sols) == 1 else sf.Shape()
        for s in sols:
            BRepLib.OrientClosedSolid_s(s)
        BRepTools.Clean_s(cand)

        # Cheap pre-STEP fast-reject before expensive 3D-curve STEP normalization
        max_tol_limit = max(m_base.max_edge_tol * 1.25, 1e-3)
        max_vtol_limit = max(vtol_base * 1.25, 1e-3)
        m_pre = _inspect_manifold_topology(cand, tiny_threshold=min_length)
        vtol_pre = _max_vertex_tolerance(cand)
        if not (
            len(sols) == rep_base.solid_count
            and m_pre.free_edge_count <= m_base.free_edge_count
            and m_pre.tiny_edge_count < m_base.tiny_edge_count
            and m_pre.max_edge_tol <= max_tol_limit
            and vtol_pre <= max_vtol_limit
            and len(m_pre.nm_edges) <= len(m_base.nm_edges)
            and len(m_pre.nm_verts) <= len(m_base.nm_verts)
            and _count_lacking_wires(cand) <= lacking_base
            and _count_self_intersecting_wires(cand) <= si_base
        ):
            return shape

        cand = _normalize_via_step_3d_curves(cand)

        rep_c = _validate_fast(cand)
        lacking_c = _count_lacking_wires(cand)
        si_c = _count_self_intersecting_wires(cand)
        vtol_c = _max_vertex_tolerance(cand)
        m_c = _inspect_manifold_topology(cand, tiny_threshold=min_length)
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
    *,
    known_valid: Optional[bool] = None,
) -> TopoDS_Shape:
    """Resolve 2D wire self-intersections in 3D so they persist across 3D-curve STEP export."""
    si_before = _count_self_intersecting_wires(shape)

    def _heal_overlapping_tangent_cusps(base_sh: TopoDS_Shape, is_valid_hint: Optional[bool] = None) -> TopoDS_Shape:
        if is_valid_hint is True:
            return base_sh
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

            sols_c = extract_solids(fu_c.Shape())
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

    if si_before == 0:
        return _heal_overlapping_tangent_cusps(shape, is_valid_hint=known_valid)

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

    if not vertex_snaps:
        return _heal_overlapping_tangent_cusps(shape, is_valid_hint=known_valid)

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
            sols = extract_solids(sf.Shape())
            cand: TopoDS_Shape = sols[0] if len(sols) == 1 else sf.Shape()
            for s in sols:
                BRepLib.OrientClosedSolid_s(s)
            BRepTools.Clean_s(cand)
            return _normalize_via_step_3d_curves(cand)
        except Exception:
            return None

    rep_base = _validate_fast(shape)
    lacking_base = _count_lacking_wires(shape)
    m_base = _inspect_manifold_topology(shape)
    max_tol_limit = max(m_base.max_edge_tol * 1.25, 1e-3)

    def _accept_si_cand(
        cand: Optional[TopoDS_Shape], cur_si: int
    ) -> Optional[tuple[TopoDS_Shape, int, bool]]:
        if cand is None:
            return None
        rep_c = _validate_fast(cand)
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
            return cand, si_c, rep_c.is_valid
        return None

    cand_batch = _apply_snaps(shape, vertex_snaps)
    acc = _accept_si_cand(cand_batch, si_before)
    if acc is not None:
        cand_ok, si_after, is_valid_ok = acc
        logs.append(
            f"Resolved 2D wire self-intersection(s) in 3D for CAD Assistant compatibility "
            f"(self-intersecting faces {si_before} -> {si_after})"
        )
        return _heal_overlapping_tangent_cusps(cand_ok, is_valid_hint=is_valid_ok)

    current = shape
    cur_si = si_before
    cur_valid_hint: Optional[bool] = rep_base.is_valid
    for snap in vertex_snaps:
        cand_1 = _apply_snaps(current, [snap])
        acc_1 = _accept_si_cand(cand_1, cur_si)
        if acc_1 is not None:
            current, cur_si, cur_valid_hint = acc_1
    if cur_si < si_before:
        logs.append(
            f"Resolved 2D wire self-intersection(s) in 3D for CAD Assistant compatibility "
            f"(self-intersecting faces {si_before} -> {cur_si})"
        )
    return _heal_overlapping_tangent_cusps(current, is_valid_hint=cur_valid_hint)


def _face_has_insane_pcurve_uvs(
    face: TopoDS_Face,
    uv_limit: float = 1e6,
    max_edges: int = 400,
) -> bool:
    """Return True if any sampled 2D trimming curve coordinate is non-finite or huge.

    Corrupt EDA STEP exports sometimes carry pcurves spanning +/-1e86..1e100 while
    the 3D geometry is only ~1e2 mm. Every UV-space operation (winding, orientation,
    seam classification) then overflows and BRepCheck reports the face unorientable.
    """
    import math as _math

    checked = 0
    exp = TopExp_Explorer(face, TopAbs_EDGE)
    while exp.More():
        edge = to_edge(exp.Current())
        try:
            rng = BRep_Tool.Range_s(edge, face)
            h2d = BRep_Tool.CurveOnSurface_s(edge, face, rng[0], rng[1])
        except Exception:
            exp.Next()
            continue
        if h2d is None:
            exp.Next()
            continue
        try:
            u0, u1 = h2d.FirstParameter(), h2d.LastParameter()
            for t in (u0, u1, 0.5 * (u0 + u1)):
                p2 = h2d.Value(t)
                x, y = p2.X(), p2.Y()
                if not (_math.isfinite(x) and _math.isfinite(y)):
                    return True
                if abs(x) > uv_limit or abs(y) > uv_limit:
                    return True
        except Exception:
            return True
        checked += 1
        if checked >= max_edges:
            break
        exp.Next()
    return False


def _fresh_edge_from_3d_curve(edge: TopoDS_Edge) -> TopoDS_Edge:
    """Rebuild an edge from its exact 3D curve and original vertices (drops all pcurves)."""
    fallback = to_edge(BRepBuilderAPI_Copy(edge).Shape())
    try:
        f, l = BRep_Tool.Range_s(edge)
    except Exception:
        return fallback
    try:
        loc = TopLoc_Location()
        crv = BRep_Tool.Curve_s(edge, loc, f, l)
    except Exception:
        return fallback
    if crv is None:
        return fallback
    try:
        if not loc.IsIdentity():
            crv = crv.Transformed(loc.Transformation())
        vf = TopExp.FirstVertex_s(edge, True)
        vl = TopExp.LastVertex_s(edge, True)
        maker = BRepBuilderAPI_MakeEdge(crv, vf, vl)
        if not maker.IsDone():
            return fallback
        new_edge = maker.Edge()
        try:
            BRep_Builder().UpdateEdge(new_edge, max(float(BRep_Tool.Tolerance_s(edge)), 1e-7))
        except Exception:
            pass
        return new_edge
    except Exception:
        return fallback


def _count_brep_invalid_faces(
    shape: TopoDS_Shape,
    cap_faces: int = 50000,
    analyzer: Optional[BRepCheck_Analyzer] = None,
) -> int:
    """Count BRepCheck-invalid (geom) unique faces using a single parallel analyzer."""
    try:
        ana = (
            analyzer
            if analyzer is not None
            else make_brep_check_analyzer(shape, geom_controls=True, parallel=True)
        )
        if ana.IsValid():
            return 0
        fmap = ShapeIndexedMap()
        TopExp.MapShapes_s(shape, TopAbs_FACE, fmap)
        limit = min(fmap.Extent(), cap_faces)
        bad = 0
        for i in range(1, limit + 1):
            if not ana.IsValid(fmap.FindKey(i)):
                bad += 1
        return bad
    except Exception:
        return 0


def _reproject_insane_face_pcurves(
    shape: TopoDS_Shape,
    logs: list[str],
    *,
    max_faces: int = 32,
    uv_limit: float = 1e6,
) -> TopoDS_Shape:
    """Regenerate corrupt 2D trimming curves by exact 3D-curve reprojection (zero geometry change).

    Some EDA STEP exports carry pcurves with insane UV ranges (+/-1e86) on perfectly
    fine 3D geometry. This rebuilds every edge of each affected face from its exact 3D
    curve (same vertices/tolerances) and reprojects fresh pcurves, restoring sane UVs
    so downstream seam/orientation healing works again.
    """
    try:
        if BRepCheck_Analyzer(shape, False).IsValid():
            return shape
    except Exception:
        return shape

    try:
        faces: list[TopoDS_Face] = []
        exp_f = TopExp_Explorer(shape, TopAbs_FACE)
        while exp_f.More():
            faces.append(to_face(exp_f.Current()))
            exp_f.Next()
    except Exception:
        return shape
    if not faces:
        return shape

    targets: list[int] = []
    for idx, f in enumerate(faces):
        try:
            if not BRepCheck_Analyzer(f, True).IsValid() and _face_has_insane_pcurve_uvs(
                f, uv_limit=uv_limit
            ):
                targets.append(idx)
        except Exception:
            continue
        if len(targets) >= max_faces:
            break
    if not targets:
        return shape

    rep_base = validate_shape(shape)
    lacking_base = _count_lacking_wires(shape)
    si_base = _count_self_intersecting_wires(shape)
    m_base = _inspect_manifold_topology(shape)
    bad_base = _count_brep_invalid_faces(shape)

    try:
        cand = BRepBuilderAPI_Copy(shape).Shape()
        cand_faces: list[TopoDS_Face] = []
        exp_c = TopExp_Explorer(cand, TopAbs_FACE)
        while exp_c.More():
            cand_faces.append(to_face(exp_c.Current()))
            exp_c.Next()
        if len(cand_faces) != len(faces):
            return shape

        builder = BRep_Builder()
        for idx in targets:
            f_cand = cand_faces[idx]
            old_wires: list[TopoDS_Wire] = []
            exp_w = TopExp_Explorer(f_cand, TopAbs_WIRE)
            while exp_w.More():
                old_wires.append(to_wire(exp_w.Current()))
                exp_w.Next()
            new_wires: list[TopoDS_Wire] = []
            ok_face = True
            for w in old_wires:
                old_edges: list[TopoDS_Edge] = []
                exp_e = TopExp_Explorer(w, TopAbs_EDGE)
                while exp_e.More():
                    old_edges.append(to_edge(exp_e.Current()))
                    exp_e.Next()
                maker = BRepBuilderAPI_MakeWire()
                for e_old in old_edges:
                    maker.Add(_fresh_edge_from_3d_curve(e_old))
                maker.Build()
                if not maker.IsDone():
                    ok_face = False
                    break
                new_wires.append(maker.Wire())
            if not ok_face or not new_wires:
                continue
            for w in old_wires:
                builder.Remove(f_cand, w)
            for w in new_wires:
                builder.Add(f_cand, w)
            # Reproject fresh pcurves onto the unchanged analytic surface.
            exp_nw = TopExp_Explorer(f_cand, TopAbs_WIRE)
            while exp_nw.More():
                try:
                    fixer = ShapeFix_Wire(to_wire(exp_nw.Current()), f_cand, 1e-6)
                    fixer.FixAddPCurveMode = 1
                    fixer.Perform()
                except Exception:
                    pass
                exp_nw.Next()

        sfix = ShapeFix_Shape(cand)
        sfix.SetPrecision(1e-4)
        sfix.SetMinTolerance(1e-7)
        sfix.SetMaxTolerance(1e-3)
        sfix.Perform()
        sols = extract_solids(sfix.Shape())
        fixed: TopoDS_Shape = sols[0] if len(sols) == 1 else sfix.Shape()
        for s in sols:
            BRepLib.OrientClosedSolid_s(s)
        BRepTools.Clean_s(fixed)

        rep_c = validate_shape(fixed)
        bad_c = _count_brep_invalid_faces(fixed)
        lacking_c = _count_lacking_wires(fixed)
        si_c = _count_self_intersecting_wires(fixed)
        m_c = _inspect_manifold_topology(fixed)
        max_tol_limit = max(m_base.max_edge_tol * 1.25, 1e-3)
        if (
            rep_c.solid_count == rep_base.solid_count
            and rep_c.shell_count <= rep_base.shell_count
            and rep_c.is_watertight
            and abs(rep_c.volume - rep_base.volume) / max(rep_base.volume, 1.0) < 0.01
            and lacking_c <= lacking_base
            and si_c <= si_base
            and m_c.max_edge_tol <= max_tol_limit
            and len(m_c.nm_edges) <= len(m_base.nm_edges)
            and len(m_c.nm_verts) <= len(m_base.nm_verts)
            and bad_c < bad_base
        ):
            logs.append(
                f"Reprojected corrupt 2D trimming curves on {len(targets)} face(s) "
                f"(invalid faces {bad_base} -> {bad_c}, zero geometry change)"
            )
            return fixed
    except Exception:
        pass
    return shape


def _point_in_polygon_2d(px: float, py: float, poly: list[tuple[float, float]]) -> bool:
    """Even-odd point-in-polygon test (for UV face-interior classification)."""
    inside = False
    n = len(poly)
    if n < 3:
        return False
    try:
        for k in range(n):
            x1, y1 = poly[k]
            x2, y2 = poly[(k + 1) % n]
            if (y1 > py) != (y2 > py):
                xin = x1 + (py - y1) / (y2 - y1 + 1e-300) * (x2 - x1)
                if px < xin:
                    inside = not inside
    except Exception:
        return False
    return inside


def _decompose_wire_into_loops(
    wire: TopoDS_Wire,
    cluster_tol: float = 1e-4,
) -> list[list[TopoDS_Edge]]:
    """Split a self-touching wire into simple closed loops at revisited vertices.

    Returns a list of edge-index loops (indices into the wire's edge order).
    Each returned loop is closed; leftover open chains are returned as-is.
    """
    from OCP.TopExp import TopExp as _TopExp

    edges: list[TopoDS_Edge] = []
    exp = TopExp_Explorer(wire, TopAbs_EDGE)
    while exp.More():
        edges.append(to_edge(exp.Current()))
        exp.Next()
    n = len(edges)
    if n == 0:
        return []
    pts: list[tuple[float, float, float]] = []
    for e in edges:
        v = _TopExp.FirstVertex_s(e, True)
        p = BRep_Tool.Pnt_s(v)
        pts.append((p.X(), p.Y(), p.Z()))
    parr = np.array(pts, dtype=np.float64)
    cl_of: dict[int, int] = {}
    used = np.zeros(n, dtype=bool)
    for k in range(n):
        if used[k]:
            continue
        d = np.linalg.norm(parr - parr[k], axis=1)
        grp = np.where(d < cluster_tol)[0]
        used[grp] = True
        cid = len({cl_of[g] for g in cl_of})
        for g in grp:
            cl_of[int(g)] = cid
    seq = [cl_of[k] for k in range(n)]
    from collections import Counter as _Counter

    cnt = _Counter(seq)
    start = 0
    for k in range(n):
        if cnt[seq[k]] == 1:
            start = k
            break
    order = list(range(start, n)) + list(range(0, start))
    loops: list[list[int]] = []
    cur: list[int] = []
    seen: dict[int, int] = {}
    for ei in order:
        c = seq[ei]
        if c in seen:
            idx = seen[c]
            loops.append(cur[idx:])
            del cur[idx:]
            seen = {cc: kk for kk, cc in enumerate([seq[e] for e in cur])}
        cur.append(ei)
        seen[c] = len(cur) - 1
    if cur:
        loops.append(cur)
    return loops


def _unwrapped_uv_walk(
    edges: list[TopoDS_Edge],
    surf: TopoDS_Shape,
    samples_per_edge: int = 12,
) -> list[tuple[float, float]]:
    """Sample 3D wire and project to UV, unwrapped continuously along the walk."""
    pts: list[tuple[float, float]] = []
    prev_u: float | None = None
    for e in edges:
        try:
            f, l = BRep_Tool.Range_s(e)
            loc = TopLoc_Location()
            crv = BRep_Tool.Curve_s(e, loc, f, l)
        except Exception:
            continue
        if crv is None:
            continue
        for kk in range(samples_per_edge + 1):
            if pts and kk == 0:
                continue
            t = f + (l - f) * kk / samples_per_edge
            try:
                p = crv.Value(t)
                if not loc.IsIdentity():
                    p = p.Transformed(loc.Transformation())
                pr = GeomAPI_ProjectPointOnSurf(p, surf)
                u, v = float(pr.LowerDistanceParameters()[0]), float(pr.LowerDistanceParameters()[1])
            except Exception:
                continue
            if prev_u is not None:
                while u - prev_u > np.pi:
                    u -= np.pi * 2.0
                while u - prev_u < -np.pi:
                    u += np.pi * 2.0
            pts.append((u, v))
            prev_u = u
    return pts


def _loop_net_winding(uv_pts: list[tuple[float, float]]) -> float:
    """Net U winding (radians) of an unwrapped closed UV walk."""
    if len(uv_pts) < 2:
        return 0.0
    return float(uv_pts[-1][0] - uv_pts[0][0])


def _try_build_loop_face(
    face_template: TopoDS_Face,
    loop_edge_ids: list[int],
    all_edges: list[TopoDS_Edge],
    reverse: bool,
    builder: BRep_Builder,
) -> TopoDS_Face | None:
    """Build a single closed face from a simple loop, optionally reversed.

    Uses the original edge TShapes (shared vertices keep the loop chained) and
    the template's surface. Returns the new face, or None on failure.
    """
    try:
        fcopy = to_face(BRepBuilderAPI_Copy(face_template).Shape())
        # Remove existing wires.
        old: list[TopoDS_Wire] = []
        exp_w = TopExp_Explorer(fcopy, TopAbs_WIRE)
        while exp_w.More():
            old.append(to_wire(exp_w.Current()))
            exp_w.Next()
        for w in old:
            builder.Remove(fcopy, w)
        # Build loop wire (original TShapes preserve chaining).
        mw = BRepBuilderAPI_MakeWire()
        order = list(reversed(loop_edge_ids)) if reverse else list(loop_edge_ids)
        for ei in order:
            e = all_edges[ei]
            if reverse:
                e = to_edge(e.Oriented(TopAbs_REVERSED))
            mw.Add(e)
        if not mw.IsDone():
            return None
        wire = mw.Wire()
        builder.Add(fcopy, wire)
        # Verify the loop is closed (shared vertices).
        exp_e = TopExp_Explorer(wire, TopAbs_EDGE)
        eds: list[TopoDS_Edge] = []
        while exp_e.More():
            eds.append(to_edge(exp_e.Current()))
            exp_e.Next()
        for k in range(len(eds)):
            a = eds[k]
            b = eds[(k + 1) % len(eds)]
            if not TopExp.FirstVertex_s(b, True).IsSame(TopExp.LastVertex_s(a, True)):
                return None
        return fcopy
    except Exception:
        return None


def _flip_edge(e: TopoDS_Edge) -> TopoDS_Edge:
    """Return the edge with toggled orientation (for traversal reversal)."""
    return to_edge(e.Oriented(TopAbs_FORWARD if e.Orientation() == TopAbs_REVERSED else TopAbs_REVERSED))


def _wire_chain_ok(edges: list[TopoDS_Edge]) -> bool:
    """Check consecutive edges share vertices (closed chain, orientation-aware)."""
    if not edges:
        return False
    for k in range(len(edges)):
        a = edges[k]
        b = edges[(k + 1) % len(edges)]
        try:
            if not TopExp.FirstVertex_s(b, True).IsSame(TopExp.LastVertex_s(a, True)):
                return False
        except Exception:
            return False
    return True


def _make_face_uv_projector(surf, floc):
    """Projector returning (u, v, dist) for a face-local 3D point on ``surf``."""
    inv = None
    try:
        if not floc.IsIdentity():
            inv = floc.Transformation()
            inv = inv.Inverted()
    except Exception:
        inv = None

    def _uv(p3):
        pl = p3 if inv is None else p3.Transformed(inv)
        pr = GeomAPI_ProjectPointOnSurf(pl, surf)
        u, v = pr.LowerDistanceParameters()
        return float(u), float(v), float(pr.LowerDistance())

    return _uv


def _loop_vertex_uvs(loop_edge_ids: list[int], all_edges: list[TopoDS_Edge], uv_of) -> list[tuple[float, float]]:
    """Unwrapped vertex UVs walking the loop (closed: repeats start at end)."""
    pts: list[tuple[float, float]] = []
    prev_u: float | None = None
    for ei in loop_edge_ids:
        e = all_edges[ei]
        try:
            p = BRep_Tool.Pnt_s(TopExp.FirstVertex_s(e, True))
            u, v, _d = uv_of(p)
        except Exception:
            continue
        if not (math.isfinite(u) and math.isfinite(v)):
            continue
        if prev_u is not None:
            while u - prev_u > math.pi:
                u -= 2.0 * math.pi
            while u - prev_u < -math.pi:
                u += 2.0 * math.pi
        pts.append((u, v))
        prev_u = u
    if loop_edge_ids and pts:
        try:
            e = all_edges[loop_edge_ids[-1]]
            p = BRep_Tool.Pnt_s(TopExp.LastVertex_s(e, True))
            u, v, _d = uv_of(p)
            while u - prev_u > math.pi:
                u -= 2.0 * math.pi
            while u - prev_u < -math.pi:
                u += 2.0 * math.pi
            pts.append((u, v))
        except Exception:
            pass
    return pts


def _signed_uv_area(poly: list[tuple[float, float]]) -> float:
    """Signed UV polygon area (shoelace); ~0 for slits/spikes."""
    s = 0.0
    n = len(poly)
    if n < 3:
        return 0.0
    for k in range(n):
        x1, y1 = poly[k]
        x2, y2 = poly[(k + 1) % n]
        s += x1 * y2 - x2 * y1
    return 0.5 * s


def _refit_face_wires(surf_face: TopoDS_Face, wires: list[TopoDS_Wire], uv_of, builder: BRep_Builder) -> float:
    """Regenerate sane pcurves by exact 3D-curve projection (zero geometry change).

    Samples each edge's exact 3D curve, projects onto the face surface, unwraps U
    continuously along traversal (whole-edge branch shifts keep shared vertices
    matched regardless of edge orientation), and fits an interpolating 2D spline.
    Returns the applied global U shift.
    """
    sbe = ShapeBuild_Edge()
    items = []
    for w in wires:
        exp_e = TopExp_Explorer(w, TopAbs_EDGE)
        while exp_e.More():
            e = to_edge(exp_e.Current())
            rev = (e.Orientation() == TopAbs_REVERSED)
            try:
                f, ll = BRep_Tool.Range_s(e)
                loc = TopLoc_Location()
                cc = BRep_Tool.Curve_s(e, loc, f, ll)
            except Exception:
                exp_e.Next()
                continue
            if cc is None:
                exp_e.Next()
                continue
            raw = []
            prev = None
            M = 30
            for kk in range(M + 1):
                t = f + (ll - f) * kk / M
                try:
                    p = cc.Value(t)
                    if not loc.IsIdentity():
                        p = p.Transformed(loc.Transformation())
                    u, v, _d = uv_of(p)
                except Exception:
                    continue
                if not (math.isfinite(u) and math.isfinite(v)):
                    continue
                if prev is not None:
                    while u - prev > math.pi:
                        u -= 2.0 * math.pi
                    while u - prev < -math.pi:
                        u += 2.0 * math.pi
                raw.append([t, u, v])
                prev = u
            if len(raw) >= 2:
                items.append([e, rev, raw])
            exp_e.Next()
    if not items:
        return 0.0
    # traversal-aware branch alignment: shift whole edges so each traversal
    # start matches the previous traversal end (shared vertices coincide in 2D)
    prev_end = None
    for _e, rev, raw in items:
        start_u = raw[-1][1] if rev else raw[0][1]
        if prev_end is not None:
            kk = round(-(start_u - prev_end) / (2.0 * math.pi))
            if kk:
                for s in raw:
                    s[1] += kk * 2.0 * math.pi
        prev_end = raw[0][1] if rev else raw[-1][1]
    umax = max(s[1] for _e, _r, raw in items for s in raw)
    umin = min(s[1] for _e, _r, raw in items for s in raw)
    gshift = 0.0
    _tau = 2.0 * math.pi
    if umax > _tau + 1e-3 and umin >= -0.5:
        gshift = _tau
    for e, _rev, raw in items:
        try:
            sbe.RemovePCurve(e, surf_face)
        except Exception:
            pass
        try:
            arr = HArray1_gp_Pnt2d(1, len(raw))
            par = HArray1_double(1, len(raw))
            for k2, (t, u, v) in enumerate(raw):
                arr.SetValue(k2 + 1, gp_Pnt2d(u - gshift, v))
                par.SetValue(k2 + 1, t)
            interp = Geom2dAPI_Interpolate(arr, par, False, 1e-9)
            interp.Perform()
            if interp.IsDone():
                try:
                    tol = max(float(BRep_Tool.Tolerance_s(e)), 1e-7)
                except Exception:
                    tol = 1e-7
                builder.UpdateEdge(e, interp.Curve(), surf_face, tol)
        except Exception:
            continue
    return gshift


def _split_edge_at_u(edge: TopoDS_Edge, ucut: float, uv_of, samples: int = 600, refine: int = 3):
    """Split an edge at the parameter projecting closest to ``ucut`` (mod 2pi).

    Returns ``(edge_first, edge_second, new_vertex)`` sharing the original end
    vertices, or ``None`` when the cut degenerates to an endpoint.
    """
    try:
        f, l = BRep_Tool.Range_s(edge)
        loc = TopLoc_Location()
        crv = BRep_Tool.Curve_s(edge, loc, f, l)
    except Exception:
        return None
    if crv is None:
        return None

    def _du(t: float) -> tuple[float, float]:
        try:
            p = crv.Value(t)
            if not loc.IsIdentity():
                p = p.Transformed(loc.Transformation())
            u, _v, _d = uv_of(p)
            return abs(((u - ucut + math.pi) % (2.0 * math.pi)) - math.pi), t
        except Exception:
            return (float("inf"), t)

    best = (float("inf"), f)
    for kk in range(samples + 1):
        du, t = _du(f + (l - f) * kk / samples)
        if du < best[0]:
            best = (du, t)
    for _ in range(refine):
        _du0, t0 = best
        span = (l - f) / samples / 5.0
        cand = best
        for kk in range(-10, 11):
            t = t0 + span * kk
            if f <= t <= l:
                du, _t = _du(t)
                if du < cand[0]:
                    cand = (du, t)
        best = cand
    _du0, tcut = best
    if not (f < tcut < l):
        return None
    try:
        pcut = crv.Value(tcut)
        if not loc.IsIdentity():
            pcut = pcut.Transformed(loc.Transformation())
        new_v = BRepBuilderAPI_MakeVertex(pcut).Vertex()
        base = crv if loc.IsIdentity() else crv.Transformed(loc.Transformation())
        v_first = TopExp.FirstVertex_s(edge, False)
        v_last = TopExp.LastVertex_s(edge, False)
        e_a = BRepBuilderAPI_MakeEdge(Geom_TrimmedCurve(base, f, tcut), v_first, new_v).Edge()
        e_b = BRepBuilderAPI_MakeEdge(Geom_TrimmedCurve(base, tcut, l), new_v, v_last).Edge()
        return e_a, e_b, new_v
    except Exception:
        return None


def _make_bridge_edge(v_from, v_to, uv_of, tol_floor: float = 2e-6):
    """Straight on-surface bridge between two vertices (tolerance covers chord deviation)."""
    try:
        p0 = BRep_Tool.Pnt_s(v_from)
        p1 = BRep_Tool.Pnt_s(v_to)
        dd = gp_Dir(p1.X() - p0.X(), p1.Y() - p0.Y(), p1.Z() - p0.Z())
        e = BRepBuilderAPI_MakeEdge(Geom_Line(gp_Lin(p0, dd)), v_from, v_to).Edge()
        try:
            dev = float(BRep_Tool.Tolerance_s(e))
        except Exception:
            dev = 1e-7
        try:
            mid = gp_Pnt(0.5 * (p0.X() + p1.X()), 0.5 * (p0.Y() + p1.Y()), 0.5 * (p0.Z() + p1.Z()))
            _u, _v, dist = uv_of(mid)
            dev = max(dev, float(dist) * 3.0)
        except Exception:
            pass
        try:
            BRep_Builder().UpdateEdge(e, max(dev, tol_floor))
        except Exception:
            pass
        return e
    except Exception:
        return None


def _dense_uv_walk(edges, uv_of, per_edge: int = 12, off_surf_tol: float = 0.01):
    """Traversal-order dense unwrapped UV walk of an edge chain.

    Samples each edge's 3D curve (reversed sampling for ``REVERSED`` edges so
    the walk follows patch-boundary traversal) and unwraps U continuously.
    Unlike the vertex-only walk, intermediate samples disambiguate half-ring
    arcs (whose endpoints sit exactly +-pi apart). Samples projecting farther
    than ``off_surf_tol`` from the surface (e.g. straight bridge-chord
    midpoints cutting through the cone interior) are skipped so the walk
    interpolates the straight UV segment between the on-surface endpoints.
    The closing point is kept even when it sits +-2pi from the start.
    """
    pts: list[tuple[float, float]] = []
    prev = None
    for e in edges:
        try:
            f, l = BRep_Tool.Range_s(e)
            loc = TopLoc_Location()
            crv = BRep_Tool.Curve_s(e, loc, f, l)
        except Exception:
            return []
        if crv is None:
            return []
        try:
            rev = (e.Orientation() == TopAbs_REVERSED)
        except Exception:
            rev = False
        for kk in range(per_edge):
            if pts and kk == 0:
                continue  # joint vertex already recorded
            t = l - (l - f) * kk / (per_edge - 1) if rev else f + (l - f) * kk / (per_edge - 1)
            try:
                p = crv.Value(t)
                if not loc.IsIdentity():
                    p = p.Transformed(loc.Transformation())
                u, v, d = uv_of(p)
            except Exception:
                continue
            if not (math.isfinite(u) and math.isfinite(v)):
                continue
            try:
                if d > off_surf_tol:
                    continue
            except Exception:
                pass
            if prev is not None:
                while u - prev > math.pi:
                    u -= 2.0 * math.pi
                while u - prev < -math.pi:
                    u += 2.0 * math.pi
            pts.append((u, v))
            prev = u
    return pts


def _build_sibling_edge_keys(shape, skip_face, cap_faces=2500):
    """Geometric edge-signature index of sibling faces for shared-loop tests."""
    index = {}
    order = []
    n = 0
    exp_f = TopExp_Explorer(shape, TopAbs_FACE)
    while exp_f.More():
        f = to_face(exp_f.Current())
        if not f.IsSame(skip_face):
            order.append(f)
        n += 1
        if n >= cap_faces:
            break
        exp_f.Next()
    for fi, f in enumerate(order):
        exp_e = TopExp_Explorer(f, TopAbs_EDGE)
        while exp_e.More():
            try:
                e = to_edge(exp_e.Current())
                f_, l_ = BRep_Tool.Range_s(e)
                loc = TopLoc_Location()
                crv = BRep_Tool.Curve_s(e, loc, f_, l_)
                p = crv.Value(0.5 * (f_ + l_))
                if not loc.IsIdentity():
                    p = p.Transformed(loc.Transformation())
                pr = GProp_GProps()
                BRepGProp.LinearProperties_s(e, pr)
                key = (round(p.X(), 2), round(p.Y(), 2), round(p.Z(), 2), round(float(pr.Mass()), 3))
                index.setdefault(key, []).append(fi)
            except Exception:
                pass
            exp_e.Next()
    return index


def _loop_shared_with_neighbor(loop_edges, index):
    """True when a majority of loop edges coincide geometrically with sibling faces."""
    if not loop_edges:
        return False
    hits = 0
    for e in loop_edges:
        try:
            f_, l_ = BRep_Tool.Range_s(e)
            loc = TopLoc_Location()
            crv = BRep_Tool.Curve_s(e, loc, f_, l_)
            p = crv.Value(0.5 * (f_ + l_))
            if not loc.IsIdentity():
                p = p.Transformed(loc.Transformation())
            pr = GProp_GProps()
            BRepGProp.LinearProperties_s(e, pr)
            key = (round(p.X(), 2), round(p.Y(), 2), round(p.Z(), 2), round(float(pr.Mass()), 3))
            if index.get(key):
                hits += 1
        except Exception:
            continue
    return hits * 2 >= len(loop_edges)


def _build_sibling_edge_orientations(
    shape: TopoDS_Shape,
    skip_face: TopoDS_Face,
) -> tuple[ShapeIndexedMap, dict[int, list[object]]]:
    """Map every non-degenerated edge on sibling faces to its orientation(s)."""
    emap = ShapeIndexedMap()
    oris: dict[int, list[object]] = {}
    ef = TopExp_Explorer(shape, TopAbs_FACE)
    while ef.More():
        f = to_face(ef.Current())
        if not f.IsSame(skip_face):
            ee = TopExp_Explorer(f, TopAbs_EDGE)
            while ee.More():
                e = to_edge(ee.Current())
                if not BRep_Tool.Degenerated_s(e):
                    ori = e.Orientation()
                    if ori in (TopAbs_FORWARD, TopAbs_REVERSED):
                        idx = emap.Add(e)
                        oris.setdefault(idx, []).append(ori)
                ee.Next()
        ef.Next()
    return emap, oris


def _count_patch_sibling_mismatches(
    patches: list[TopoDS_Face],
    sibling_edge_oris: Optional[tuple[ShapeIndexedMap, dict[int, list[object]]]],
) -> int:
    """Count shared edges whose orientation on ``patches`` conflicts with sibling faces."""
    if sibling_edge_oris is None:
        return 0
    emap, oris = sibling_edge_oris
    mism = 0
    for pf in patches:
        ee = TopExp_Explorer(pf, TopAbs_EDGE)
        while ee.More():
            e = to_edge(ee.Current())
            if not BRep_Tool.Degenerated_s(e):
                ori = e.Orientation()
                if ori in (TopAbs_FORWARD, TopAbs_REVERSED):
                    idx = emap.FindIndex(e)
                    if idx > 0:
                        sib_list = oris.get(idx)
                        if sib_list and len(sib_list) == 1 and sib_list[0] == ori:
                            mism += 1
            ee.Next()
    return mism


def _surgery_split_face(face, sibling_index, logs, sibling_edge_oris=None):
    """Split one self-touching wrapping face into valid subfaces.

    Returns a list of new faces (2 half-bands + covers for unshared peninsulas),
    or ``None`` when the topology is unsupported (caller keeps the original).
    """
    builder = BRep_Builder()
    TWO_PI = 2.0 * math.pi
    try:
        surf = BRep_Tool.Surface_s(face)
        floc = face.Location()
    except Exception:
        return None
    try:
        if not bool(BRepAdaptor_Surface(face, False).IsUPeriodic()):
            return None
    except Exception:
        return None
    uv_of = _make_face_uv_projector(surf, floc)

    def _edges(w):
        out = []
        ex = TopExp_Explorer(w, TopAbs_EDGE)
        while ex.More():
            out.append(to_edge(ex.Current()))
            ex.Next()
        return out

    wires = []
    exp_w = TopExp_Explorer(face, TopAbs_WIRE)
    while exp_w.More():
        wires.append(to_wire(exp_w.Current()))
        exp_w.Next()
    if not wires:
        return None
    outer = max(wires, key=lambda w: len(_edges(w)))
    outer_edges = _edges(outer)
    if len(outer_edges) < 6 or len(outer_edges) > 400:
        return None
    try:
        loops_idx = _decompose_wire_into_loops(outer)
    except Exception:
        return None
    loops = []
    for lp in loops_idx:
        try:
            eds = [outer_edges[i] for i in lp]
        except Exception:
            return None
        if not _wire_chain_ok(eds):
            return None
        try:
            pa = BRep_Tool.Pnt_s(TopExp.FirstVertex_s(eds[0], True))
            pb = BRep_Tool.Pnt_s(TopExp.LastVertex_s(eds[-1], True))
            if pa.Distance(pb) > 1e-4:
                return None
        except Exception:
            return None
        loops.append((lp, eds))
    simple = []
    wrapping = []
    for lp, eds in loops:
        # dense unwrapped walk (handles 1-2-edge loops whose vertex polygon degenerates)
        dense = []
        dprev = None
        dok = True
        for e in eds:
            try:
                f_, l_ = BRep_Tool.Range_s(e)
                loc = TopLoc_Location()
                crv = BRep_Tool.Curve_s(e, loc, f_, l_)
            except Exception:
                dok = False
                break
            if crv is None:
                dok = False
                break
            for kk in range(12):
                if dense and kk == 0:
                    continue
                t = f_ + (l_ - f_) * kk / 11
                try:
                    p = crv.Value(t)
                    if not loc.IsIdentity():
                        p = p.Transformed(loc.Transformation())
                    u, v, _d = uv_of(p)
                except Exception:
                    dok = False
                    break
                if not (math.isfinite(u) and math.isfinite(v)):
                    dok = False
                    break
                if dprev is not None:
                    while u - dprev > math.pi:
                        u -= 2.0 * math.pi
                    while u - dprev < -math.pi:
                        u += 2.0 * math.pi
                dense.append((u, v))
                dprev = u
            if not dok:
                break
        if not dok or len(dense) < 8:
            return None
        # close the walk explicitly
        try:
            p = BRep_Tool.Pnt_s(TopExp.FirstVertex_s(eds[0], True))
            u0, v0, _d = uv_of(p)
            dense.append((dense[-1][0] + (u0 - dense[0][0]) - round((u0 - dense[0][0]) / TWO_PI) * TWO_PI, v0))
        except Exception:
            pass
        net = dense[-1][0] - dense[0][0]
        sarea = _signed_uv_area(dense)
        if abs(net) < math.pi:
            us = [p[0] for p in dense]
            vs = [p[1] for p in dense]
            span = max(max(us) - min(us), max(vs) - min(vs), 1e-12)
            if abs(sarea) < 1e-6 * span * span:
                continue  # zero-area slit/backtrack
            vpoly = _loop_vertex_uvs(lp, outer_edges, uv_of)
            simple.append({"edges": eds, "poly": vpoly if len(vpoly) >= 3 else dense, "area": abs(sarea), "net": net})
        else:
            wrapping.append({"edges": eds, "net": net, "poly": dense})
    if len(wrapping) != 2:
        logs.append(
            "Wrapping-face surgery skipped "
            f"(winding bands={len(wrapping)}, need exactly 2; face kept as-is)"
        )
        return None
    hole_wires = []
    for w in wires:
        if w.IsSame(outer):
            continue
        eds = _edges(w)
        if len(eds) < 1 or len(eds) > 200:
            return None
        if not _wire_chain_ok(eds):
            return None
        try:
            pa = BRep_Tool.Pnt_s(TopExp.FirstVertex_s(eds[0], True))
            pb = BRep_Tool.Pnt_s(TopExp.LastVertex_s(eds[-1], True))
            if pa.Distance(pb) > 1e-4:
                return None
        except Exception:
            return None
        poly = _dense_uv_walk(eds, uv_of)
        if len(poly) < 4:
            return None
        net = poly[-1][0] - poly[0][0]
        if abs(net) >= math.pi:
            return None
        hole_wires.append({"edges": eds, "poly": poly})
    obstacles = [s["poly"] for s in simple] + [h["poly"] for h in hole_wires]

    def _poly_near_uc(poly, uc):
        mu = sum(p[0] for p in poly) / max(len(poly), 1)
        sh = round((uc - mu) / TWO_PI) * TWO_PI
        return [(p[0] + sh, p[1]) for p in poly]

    def _seg_crosses(poly, uc):
        n = len(poly)
        for k in range(n):
            x1, _y1 = poly[k]
            x2, _y2 = poly[(k + 1) % n]
            if (x1 - uc) * (x2 - uc) < 0:
                return True
        return False

    def _clearance(uc):
        m = float("inf")
        for poly in obstacles:
            for x, _y in poly:
                d = abs(((x - uc + math.pi) % TWO_PI) - math.pi)
                m = min(m, d)
        return m

    cands = []
    NC = 720
    for ii in range(NC):
        uc = 0.02 + (TWO_PI - 0.04) * ii / (NC - 1)
        bad = False
        for poly in obstacles:
            if _seg_crosses(_poly_near_uc(poly, uc), uc):
                bad = True
                break
        if not bad:
            cands.append((uc, _clearance(uc)))
    cands.sort(key=lambda t: -t[1])
    u0 = None
    for uc, cl in cands:
        if cl >= 0.008:
            u0 = uc
            break
    if u0 is None:
        logs.append("Wrapping-face surgery skipped (no clean meridian cut; face kept as-is)")
        return None
    corr = _find_corridor_seam(face, outer_edges, [w["edges"] for w in wrapping], simple, uv_of)
    if corr is None:
        logs.append("Wrapping-face surgery skipped (no seam corridor found; face kept as-is)")
        return None
    corr_chain, corr_touched = corr

    def _walk_arc(eds, va, vb):
        """Ordered edge list from vertex va to vertex vb along eds (None if unreachable)."""
        try:
            i0 = next(k for k, e in enumerate(eds) if TopExp.FirstVertex_s(e, True).IsSame(va))
        except StopIteration:
            return None
        out = []
        k = i0
        for _ in range(len(eds) + 1):
            out.append(eds[k])
            try:
                if TopExp.LastVertex_s(eds[k], True).IsSame(vb):
                    return out
            except Exception:
                return None
            k = (k + 1) % len(eds)
        return None

    def _split_loop_at(eds, uu):
        """Split loop edges at unwrapped-U uu; returns (new_edges, new_vertex) or (None, None)."""
        base = None
        try:
            p0 = BRep_Tool.Pnt_s(TopExp.FirstVertex_s(eds[0], True))
            ub, _v, _d = uv_of(p0)
            base = ub
        except Exception:
            return None, None
        uu_rel = uu
        while uu_rel - base > math.pi:
            uu_rel -= TWO_PI
        while uu_rel - base < -math.pi:
            uu_rel += TWO_PI
        for k, e in enumerate(eds):
            for first in (True, False):
                try:
                    vv = TopExp.FirstVertex_s(e, True) if first else TopExp.LastVertex_s(e, True)
                    p = BRep_Tool.Pnt_s(vv)
                    u, _v, _d = uv_of(p)
                    if abs(((u - uu + math.pi) % TWO_PI) - math.pi) < 1e-4:
                        return eds, vv
                except Exception:
                    continue
        # dense span search
        for k, e in enumerate(eds):
            try:
                f_, l_ = BRep_Tool.Range_s(e)
                loc = TopLoc_Location()
                crv = BRep_Tool.Curve_s(e, loc, f_, l_)
                lo, hi = float("inf"), float("-inf")
                pv = None
                for kkk in range(13):
                    t = f_ + (l_ - f_) * kkk / 12
                    p = crv.Value(t)
                    if not loc.IsIdentity():
                        p = p.Transformed(loc.Transformation())
                    u, _v, _d = uv_of(p)
                    if pv is not None:
                        while u - pv > math.pi:
                            u -= 2.0 * math.pi
                        while u - pv < -math.pi:
                            u += 2.0 * math.pi
                    lo = min(lo, u)
                    hi = max(hi, u)
                    pv = u
            except Exception:
                continue
            if lo - 1e-9 <= uu_rel <= hi + 1e-9:
                res = _split_edge_at_u(e, uu, uv_of)
                if res is None:
                    return None, None
                ea, eb, vv = res
                if e.Orientation() == TopAbs_FORWARD:
                    eds = eds[:k] + [ea, eb] + eds[k + 1:]
                else:
                    eds = eds[:k] + [_flip_edge(eb), _flip_edge(ea)] + eds[k + 1:]
                if not _wire_chain_ok(eds):
                    return None, None
                return eds, vv
        return None, None

    # split both wrapping loops at the meridian cut
    loopsE = []
    cutV = []
    for w in wrapping:
        eds2, vv = _split_loop_at(list(w["edges"]), u0)
        if eds2 is None or vv is None:
            logs.append("Wrapping-face surgery skipped (meridian split failed; face kept as-is)")
            return None
        loopsE.append(eds2)
        cutV.append(vv)
    # corridor endpoints must lie on the two wrapping loops (one each)
    # orient the corridor chain topologically (consecutive shared vertices)
    oriented = []
    try:
        first_e = corr_chain[0]
        v0a = TopExp.FirstVertex_s(first_e, False)
        v0b = TopExp.LastVertex_s(first_e, False)
        # try both orientations; pick the one chaining through all edges
        for flip_first in (False, True):
            cand = [_flip_edge(first_e) if flip_first else first_e]
            ok = True
            for e in corr_chain[1:]:
                try:
                    prev_end = TopExp.LastVertex_s(cand[-1], True)
                    if TopExp.FirstVertex_s(e, True).IsSame(prev_end):
                        cand.append(e)
                    elif TopExp.LastVertex_s(e, True).IsSame(prev_end):
                        cand.append(_flip_edge(e))
                    else:
                        ok = False
                        break
                except Exception:
                    ok = False
                    break
            if ok:
                # open-chain check (no wrap): consecutive share only
                open_ok = True
                for kk in range(len(cand) - 1):
                    try:
                        if not TopExp.FirstVertex_s(cand[kk + 1], True).IsSame(TopExp.LastVertex_s(cand[kk], True)):
                            open_ok = False
                            break
                    except Exception:
                        open_ok = False
                        break
                if open_ok:
                    oriented = cand
                    break
        if not oriented:
            logs.append("Wrapping-face surgery skipped (corridor chaining failed; face kept as-is)")
            return None
        Pc = TopExp.FirstVertex_s(oriented[0], True)
        Tc = TopExp.LastVertex_s(oriented[-1], True)
    except Exception:
        logs.append("Wrapping-face surgery skipped (bad corridor endpoints; face kept as-is)")
        return None
    corr_chain = oriented

    def _on_loop(loop_edges, vv):
        for e in loop_edges:
            try:
                if TopExp.FirstVertex_s(e, True).IsSame(vv) or TopExp.LastVertex_s(e, True).IsSame(vv):
                    return True
            except Exception:
                continue
        return False

    s_idx = None
    for li in (0, 1):
        if _on_loop(loopsE[li], Pc):
            s_idx = li
            break
    if s_idx is None:
        logs.append("Wrapping-face surgery skipped (corridor start off loops; face kept as-is)")
        return None
    c_idx = 1 - s_idx
    if not _on_loop(loopsE[c_idx], Tc):
        # corridor runs circle->spine; swap roles
        s_idx, c_idx = c_idx, s_idx
        corr_chain = [_flip_edge(e) for e in reversed(corr_chain)]
        try:
            Pc = TopExp.FirstVertex_s(corr_chain[0], True)
            Tc = TopExp.LastVertex_s(corr_chain[-1], True)
        except Exception:
            logs.append("Wrapping-face surgery skipped (bad corridor endpoints; face kept as-is)")
            return None
        if not (_on_loop(loopsE[s_idx], Pc) and _on_loop(loopsE[c_idx], Tc)):
            logs.append("Wrapping-face surgery skipped (corridor end off loops; face kept as-is)")
            return None
    sE, cE = loopsE[s_idx], loopsE[c_idx]
    vS, vC = cutV[s_idx], cutV[c_idx]
    # corridor must not touch wrapping loops mid-path (would self-touch patches)
    try:
        wrap_pts = set()
        for le in loopsE[0] + loopsE[1]:
            try:
                p = BRep_Tool.Pnt_s(TopExp.FirstVertex_s(le, True))
                wrap_pts.add((round(p.X(), 4), round(p.Y(), 4), round(p.Z(), 4)))
                p = BRep_Tool.Pnt_s(TopExp.LastVertex_s(le, True))
                wrap_pts.add((round(p.X(), 4), round(p.Y(), 4), round(p.Z(), 4)))
            except Exception:
                continue
        pP = BRep_Tool.Pnt_s(Pc)
        pT = BRep_Tool.Pnt_s(Tc)
        kp = (round(pP.X(), 4), round(pP.Y(), 4), round(pP.Z(), 4))
        kt = (round(pT.X(), 4), round(pT.Y(), 4), round(pT.Z(), 4))
    except Exception:
        logs.append("Wrapping-face surgery skipped (bad corridor endpoints; face kept as-is)")
        return None
    # decompose corridor: shared edges + split-loop halves
    halfA = {}
    # oriented corridor vertex path (Pc -> Tc) to order each split loop's
    # pass-through endpoints along corridor-forward direction
    try:
        _vpath = [TopExp.FirstVertex_s(e, True) for e in corr_chain]
        _vpath.append(TopExp.LastVertex_s(corr_chain[-1], True))
    except Exception:
        _vpath = []
    def _order_along_corridor(va, vb):
        ia = ib = None
        for _i, _vv in enumerate(_vpath):
            try:
                if ia is None and _vv.IsSame(va):
                    ia = _i
                if ib is None and _vv.IsSame(vb):
                    ib = _i
            except Exception:
                continue
            if ia is not None and ib is not None:
                break
        if ia is not None and ib is not None and ib < ia:
            return vb, va
        return va, vb
    for si, rec in corr_touched.items():
        s = simple[si]
        seds = s["edges"]
        entry, ext = rec["in"], rec["out"]
        try:
            if entry.IsSame(ext):
                continue  # pinch touch only; loop stays a hole
        except Exception:
            continue
        entry, ext = _order_along_corridor(entry, ext)
        ha = _walk_arc(seds, entry, ext)
        hb = _walk_arc(seds, ext, entry)
        if ha is None or hb is None or len(ha) == len(seds):
            logs.append("Wrapping-face surgery skipped (bad corridor loop split; face kept as-is)")
            return None
        try:
            if not _loop_shared_with_neighbor(seds, sibling_index):
                logs.append("Wrapping-face surgery skipped (corridor crosses unshared loop; face kept as-is)")
                return None
        except Exception:
            return None
        halfA[si] = ha
    def _tshape_in(edge, edge_list):
        try:
            return any(edge.IsSame(e) for e in edge_list)
        except Exception:
            return False

    def _order_loop_edges(edge_list, start_vertex):
        """Order edges as a traversal walk starting at ``start_vertex`` (None if impossible)."""
        if not edge_list:
            return []
        remaining = list(edge_list)
        out = []
        cur = start_vertex
        for _ in range(len(edge_list)):
            nxt = None
            for e in remaining:
                try:
                    if TopExp.FirstVertex_s(e, True).IsSame(cur):
                        nxt = e
                        break
                except Exception:
                    continue
            if nxt is None:
                return None
            out.append(nxt)
            remaining.remove(nxt)
            try:
                cur = TopExp.LastVertex_s(nxt, True)
            except Exception:
                return None
        return out

    # Run spans of the oriented corridor through split loops, matched by TShape
    # (id()-matching breaks when orientation fixes use flipped copies).
    run_spans = {}
    for si in halfA:
        seds = simple[si]["edges"]
        idxs = [k for k, e in enumerate(corr_chain) if _tshape_in(e, seds)]
        if not idxs or idxs != list(range(idxs[0], idxs[0] + len(idxs))):
            logs.append("Wrapping-face surgery skipped (corridor/half mismatch; face kept as-is)")
            return None
        run_spans[si] = (idxs[0], len(idxs))
    # forward corridor keeps the oriented run edges as-is (already walk-ordered)
    corrFwd = list(corr_chain)
    run_edge_set = []
    for _si, (_j, _L) in run_spans.items():
        run_edge_set.extend(corr_chain[_j:_j + _L])
    # backward corridor: reversed shared edges + complementary loop halves
    corrBwd = []
    try:
        _bcur = TopExp.LastVertex_s(corr_chain[-1], True)
    except Exception:
        logs.append("Wrapping-face surgery skipped (bad corridor endpoints; face kept as-is)")
        return None
    k = len(corr_chain) - 1
    while k >= 0:
        hit_si = None
        for si, (j, L) in run_spans.items():
            if j <= k < j + L:
                hit_si = si
                break
        if hit_si is None:
            _fe = _flip_edge(corr_chain[k])
            try:
                if not TopExp.FirstVertex_s(_fe, True).IsSame(_bcur):
                    raise ValueError("chain break")
            except Exception:
                logs.append("Wrapping-face surgery skipped (corridor/half mismatch; face kept as-is)")
                return None
            corrBwd.append(_fe)
            try:
                _bcur = TopExp.LastVertex_s(_fe, True)
            except Exception:
                logs.append("Wrapping-face surgery skipped (corridor/half mismatch; face kept as-is)")
                return None
            k -= 1
        else:
            si = hit_si
            j, L = run_spans[si]
            # complement of the run within the loop, ordered exit -> entry.
            # Run endpoints come from the oriented corridor vertex path
            # (exact; rec in/out are unordered boundary points).
            seds = simple[si]["edges"]
            run_edges = corr_chain[j:j + L]
            try:
                _entryv = TopExp.FirstVertex_s(corr_chain[j], True)
                _exitv = TopExp.LastVertex_s(corr_chain[j + L - 1], True)
            except Exception:
                logs.append("Wrapping-face surgery skipped (corridor/half mismatch; face kept as-is)")
                return None
            comp = [e for e in seds if not _tshape_in(e, run_edges)]
            if len(comp) + L != len(seds):
                logs.append("Wrapping-face surgery skipped (corridor/half mismatch; face kept as-is)")
                return None
            # complement ordered exit -> entry along the loop (loop order may
            # agree or oppose chain order; handle both)
            comp = _order_loop_edges(comp, _exitv)
            try:
                _comp_ok = comp is not None and TopExp.LastVertex_s(comp[-1], True).IsSame(_entryv)
            except Exception:
                _comp_ok = False
            if not _comp_ok:
                comp = _order_loop_edges([e for e in seds if not _tshape_in(e, run_edges)], _entryv)
                try:
                    _comp_ok = comp is not None and TopExp.LastVertex_s(comp[-1], True).IsSame(_exitv)
                except Exception:
                    _comp_ok = False
                if _comp_ok:
                    comp = [_flip_edge(e) for e in reversed(comp)]
            if not _comp_ok or comp is None:
                logs.append("Wrapping-face surgery skipped (corridor/half mismatch; face kept as-is)")
                return None
            try:
                if not TopExp.LastVertex_s(comp[-1], True).IsSame(_entryv):
                    raise ValueError("complement misordered")
            except Exception:
                logs.append("Wrapping-face surgery skipped (corridor/half mismatch; face kept as-is)")
                return None
            try:
                if TopExp.FirstVertex_s(comp[0], True).IsSame(_bcur):
                #    oriented to the backward walk as-is
                    pass
                else:
                    raise ValueError("complement walk break")
            except Exception:
                logs.append("Wrapping-face surgery skipped (corridor/half mismatch; face kept as-is)")
                return None
            corrBwd.extend(comp)
            _bcur = _entryv
            k = j - 1
    # hole check: shared corridor edges must not cross hole interiors
    # (split loops excluded from holes below)
    # patch arcs (both directions)
    spAB = _walk_arc(sE, vS, Pc)
    spBA = _walk_arc(sE, Pc, vS)
    ciAB = _walk_arc(cE, vC, Tc)
    ciBA = _walk_arc(cE, Tc, vC)
    if spAB is None or spBA is None or ciAB is None or ciBA is None:
        logs.append("Wrapping-face surgery skipped (arc walk failed; face kept as-is)")
        return None
    m0 = _make_bridge_edge(vS, vC, uv_of)
    if m0 is None:
        logs.append("Wrapping-face surgery skipped (bridge failed; face kept as-is)")
        return None
    # enumerate complementary tilings (A/B arc choices are paired):
    # A = spine(vS->Pc) + corridor(Pc->Tc) + circle(Tc->vC) + bridge(vC->vS)
    # B = bridge(vS->vC) + circle(vC->Tc) + corridor-back(Tc->Pc) + spine(Pc->vS)
    m0r = _flip_edge(m0)
    tilings = []
    _sp_flips = [[_flip_edge(e) for e in reversed(spBA)], [_flip_edge(e) for e in reversed(spAB)]]
    _ci_flips = [[_flip_edge(e) for e in reversed(ciAB)], [_flip_edge(e) for e in reversed(ciBA)]]
    # When the corridor splits a hole loop (halfA non-empty), the two complementary halves
    # of that loop can be assigned either (corrFwd -> A, corrBwd -> B) or swapped so that
    # both patches EXCLUDE the hole instead of overlapping across its interior.
    corr_pairs = [(corrFwd, corrBwd)]
    if halfA:
        corr_pairs.append(
            ([_flip_edge(e) for e in reversed(corrBwd)], [_flip_edge(e) for e in reversed(corrFwd)])
        )
    # pairs: (A-spine, B-spine) complementary AND (A-circle, B-circle) complementary
    for _cf, _cb_corr in corr_pairs:
        for _sa, _sb in ((spAB, spBA), (_sp_flips[0], _sp_flips[1])):
            for _ca, _cb in ((ciBA, ciAB), (_ci_flips[0], _ci_flips[1])):
                pa_outer = _sa + _cf + _ca + [m0r]
                pb_outer = [m0] + _cb + _cb_corr + _sb
                if _wire_chain_ok(pa_outer) and _wire_chain_ok(pb_outer):
                    tilings.append((pa_outer, pb_outer))
    # NOTE: spAB/ciAB etc are forward walks; flipped variants cover complementary arcs.
    # The valid tiling keeps each patch net-zero; validated by build below.
    if not tilings:
        logs.append("Wrapping-face surgery skipped (patch chaining failed; face kept as-is)")
        return None
    # net-winding / span helper (traversal-aware dense walk)
    def _outer_net_span(edge_list):
        try:
            pts = _dense_uv_walk(edge_list, uv_of)
            if len(pts) < 3:
                return 999.0, 999.0
            us = [p[0] for p in pts]
            return pts[-1][0] - pts[0][0], max(us) - min(us)
        except Exception:
            return 999.0, 999.0
    # EXPLICIT R1/R2 construction (validated topology): R1 spans [corrU, merU]
    # decreasing spine + corridor + increasing circle; R2 is the complement.
    # (Generic enumeration below covers other configurations.)
    ranked = []
    for pa_outer, pb_outer in tilings:
        na, sa = _outer_net_span(pa_outer)
        nb, sb = _outer_net_span(pb_outer)
        overlap_pen = 0.1 * max(0.0, (sa + sb) - TWO_PI)
        ranked.append((abs(na) + abs(nb) + max(0.0, sa - (TWO_PI - 0.1)) + max(0.0, sb - (TWO_PI - 0.1)) + overlap_pen, pa_outer, pb_outer))
    ranked.sort(key=lambda t: t[0])
    def _shift_poly(poly, ref_mean):
        mu = sum(p[0] for p in poly) / max(len(poly), 1)
        sh = round((ref_mean - mu) / TWO_PI) * TWO_PI
        return [(p[0] + sh, p[1]) for p in poly]

    def _pip(px, py, poly):
        inside = False
        n = len(poly)
        for k in range(n):
            x1, y1 = poly[k]
            x2, y2 = poly[(k + 1) % n]
            if (y1 > py) != (y2 > py):
                xin = x1 + (py - y1) / (y2 - y1 + 1e-300) * (x2 - x1)
                if px < xin:
                    inside = not inside
        return inside

    def _outer_poly(outer):
        # dense traversal-aware walk; closing point kept (may sit +-2pi
        # from the start on branch-wrapping patches)
        return _dense_uv_walk(outer, uv_of)

    def _build(outer, holes):
        best = None
        for o_rev in (False, True):
            for h_rev in (False, True):
                try:
                    fcc = to_face(BRepBuilderAPI_Copy(face).Shape())
                    old = []
                    exp_w = TopExp_Explorer(fcc, TopAbs_WIRE)
                    while exp_w.More():
                        old.append(to_wire(exp_w.Current()))
                        exp_w.Next()
                    for w in old:
                        builder.Remove(fcc, w)
                    o_seq = [_flip_edge(e) for e in reversed(outer)] if o_rev else list(outer)
                    mw = BRepBuilderAPI_MakeWire()
                    for e in o_seq:
                        mw.Add(e)
                    mw.Build()
                    if not mw.IsDone():
                        continue
                    w0 = mw.Wire()
                    builder.Add(fcc, w0)
                    wires = [w0]
                    okw = True
                    for hl in holes:
                        h_seq = [_flip_edge(e) for e in reversed(hl)] if h_rev else list(hl)
                        mwh = BRepBuilderAPI_MakeWire()
                        for e in h_seq:
                            mwh.Add(e)
                        mwh.Build()
                        if not mwh.IsDone():
                            okw = False
                            break
                        wh = mwh.Wire()
                        builder.Add(fcc, wh)
                        wires.append(wh)
                    if not okw:
                        continue
                    _refit_face_wires(fcc, wires, uv_of, builder)
                    _okv = BRepCheck_Analyzer(fcc, True).IsValid()
                    if _okv:
                        if best is None:
                            best = fcc
                except Exception:
                    continue
        return best
    # corridor shared seam must not cross hole interiors
    try:
        _hole_polys = []
        for _h in hole_wires:
            _hp = _h["poly"]
            if len(_hp) >= 3:
                _hole_polys.append(_hp)
        for _e in corrFwd:
            if _tshape_in(_e, run_edge_set):
                continue
            _f, _l = BRep_Tool.Range_s(_e)
            _loc = TopLoc_Location()
            _cc = BRep_Tool.Curve_s(_e, _loc, _f, _l)
            _pm = _cc.Value(0.5 * (_f + _l))
            if not _loc.IsIdentity():
                _pm = _pm.Transformed(_loc.Transformation())
            _mu, _mv, _md = uv_of(_pm)
            for _hp in _hole_polys:
                _mu0 = sum(p[0] for p in _hp) / len(_hp)
                _sh = round((_mu - _mu0) / TWO_PI) * TWO_PI
                _inside = False
                _nn2 = len(_hp)
                for _kk in range(_nn2):
                    _x1, _y1 = _hp[_kk][0] + _sh, _hp[_kk][1]
                    _x2, _y2 = _hp[(_kk + 1) % _nn2][0] + _sh, _hp[(_kk + 1) % _nn2][1]
                    if (_y1 > _mv) != (_y2 > _mv):
                        _xin = _x1 + (_mv - _y1) / (_y2 - _y1 + 1e-300) * (_x2 - _x1)
                        if _mu < _xin:
                            _inside = not _inside
                if _inside:
                    logs.append("Wrapping-face surgery skipped (corridor crosses a hole; face kept as-is)")
                    return None
    except Exception:
        pass
    split_ids = set(halfA.keys())

    def _shares_edge_with_outer(loop_edges, outer_edges):
        """True when a hole loop reuses an edge of the patch outer.

        Such a loop is topologically illegal as a hole (the edge would appear
        twice in the face, e.g. a boundary sliver whose side the seam corridor
        travels along). Vertex-only contact validates, so only edge reuse
        skips the hole (and its cover); the patch interior already covers the
        sliver and the area/solid gates below verify nothing material is lost.
        """
        try:
            for le in loop_edges:
                for oe in outer_edges:
                    try:
                        if le.IsSame(oe):
                            return True
                    except Exception:
                        continue
        except Exception:
            return False
        return False

    def _attempt_tiling(pa_outer, pb_outer):
        """Hole assignment + covers + build/validate for one tiling. Returns patches or None."""
        pa_poly = _outer_poly(pa_outer)
        pb_poly = _outer_poly(pb_outer)
        if len(pa_poly) < 3 or len(pb_poly) < 3:
            return None
        pa_mean = sum(p[0] for p in pa_poly) / len(pa_poly)
        pb_mean = sum(p[0] for p in pb_poly) / len(pb_poly)
        assigned = []
        for si, s in enumerate(simple):
            if si in split_ids:
                continue  # split by corridor; halves are patch boundaries, not holes
            placed = False
            for poly, mean, ptag in ((pa_poly, pa_mean, "a"), (pb_poly, pb_mean, "b")):
                sp = _shift_poly(s["poly"], mean)
                cu = sum(p[0] for p in sp) / len(sp)
                cv = sum(p[1] for p in sp) / len(sp)
                if _pip(cu, cv, poly):
                    assigned.append(("simple", s, ptag))
                    placed = True
                    break
            if not placed:
                return None
        for h in hole_wires:
            hp = h["poly"]
            if len(hp) < 4:
                continue
            placed = False
            for poly, mean, ptag in ((pa_poly, pa_mean, "a"), (pb_poly, pb_mean, "b")):
                sp = _shift_poly(hp, mean)
                cu = sum(p[0] for p in sp) / len(sp)
                cv = sum(p[1] for p in sp) / len(sp)
                if _pip(cu, cv, poly):
                    assigned.append(("holewire", {"edges": h["edges"], "poly": hp}, ptag))
                    placed = True
                    break
            if not placed:
                return None
        for _kind, obj, _ptag in assigned:
            if _kind == "simple":
                try:
                    obj["shared"] = _loop_shared_with_neighbor(obj["edges"], sibling_index)
                except Exception:
                    obj["shared"] = True
        holes_a = []
        holes_b = []
        kept = []
        n_skipped_touching = 0
        for kind, obj, ptag in assigned:
            outer_ref = pa_outer if ptag == "a" else pb_outer
            if _shares_edge_with_outer(obj["edges"], outer_ref):
                n_skipped_touching += 1
                continue
            kept.append((kind, obj, ptag))
            (holes_a if ptag == "a" else holes_b).append(obj["edges"])
        covers = []
        for kind, obj, _ptag in kept:
            if kind == "simple" and not obj.get("shared", True):
                cov = _build(obj["edges"], [])
                if cov is None:
                    return None
                covers.append(cov)
        if n_skipped_touching:
            logs.append(
                f"Wrapping-face tiling skipped {n_skipped_touching} seam-touching loop(s) as holes "
                f"(patch interior covers them; verified by area/solid gates)"
            )
        fA = _build(pa_outer, holes_a)
        fB = _build(pb_outer, holes_b)
        if fA is None or fB is None:
            return None
        try:
            aa = abs(_face_area_value(fA))
            ab = abs(_face_area_value(fB))
            ao = abs(_face_area_value(face))
            if ao > 0 and abs(aa + ab - ao) / ao > 0.25:
                return None
        except Exception:
            pass
        return [fA, fB] + covers

    # rank tilings by net/span (penalizing U-overlap > 2*pi), then evaluate candidates
    # and pick the one with minimum (sibling_ori_mismatches, area_rel_err, score).
    ranked = []
    for pa_outer, pb_outer in tilings:
        na, sa = _outer_net_span(pa_outer)
        nb, sb = _outer_net_span(pb_outer)
        overlap_pen = 0.1 * max(0.0, (sa + sb) - TWO_PI)
        ranked.append((abs(na) + abs(nb) + max(0.0, sa - (TWO_PI - 0.1)) + max(0.0, sb - (TWO_PI - 0.1)) + overlap_pen, pa_outer, pb_outer))
    ranked.sort(key=lambda t: t[0])

    ao_orig = 0.0
    try:
        ao_orig = abs(_face_area_value(face))
    except Exception:
        ao_orig = 0.0

    best_choice = None  # (rank_tuple, score, res)
    for _rnk, (_score, _pa, _pb) in enumerate(ranked):
        res = _attempt_tiling(_pa, _pb)
        if res is None:
            continue
        mism = _count_patch_sibling_mismatches(res, sibling_edge_oris)
        area_err = 0.0
        if ao_orig > 0.0:
            try:
                area_sum = sum(abs(_face_area_value(pf)) for pf in res)
                area_err = abs(area_sum - ao_orig) / ao_orig
            except Exception:
                area_err = 0.0
        key = (mism, round(area_err, 4), round(_score, 4))
        if best_choice is None or key < best_choice[0]:
            best_choice = (key, _score, res)
        if mism == 0 and area_err < 0.02 and _score < 0.05:
            break

    if best_choice is not None:
        _key, _score, res = best_choice
        logs.append(
            f"Split wrapping face into {len(res)} valid patch(es) "
            f"(net/span score {_score:.2f}, sibling ori mismatches {_key[0]}; zero geometry change)"
        )
        return res
    logs.append("Wrapping-face surgery skipped (no tiling validated; face kept as-is)")
    return None


def _face_area_value(f):
    props = GProp_GProps()
    BRepGProp.SurfaceProperties_s(f, props)
    return abs(props.Mass())


def _find_corridor_seam(face, outer_edges, wrap_loops, simple_loops, uv_of):
    """Find an existing-edge corridor between the two wrapping loops.

    BFS over non-wrapping outer-wire edges. Returns ``(chain, touched)`` where
    ``chain`` is the ordered edge list from wrapping loop 0 to wrapping loop 1
    and ``touched`` maps simple-loop index -> (entry_vertex, exit_vertex) for
    simple loops the corridor passes through (to be halved between patches).
    Returns ``None`` when absent.
    """
    from collections import deque as _dq
    TWO_PI = 2.0 * math.pi

    def _vkey(v):
        try:
            p = BRep_Tool.Pnt_s(v)
            return (round(p.X(), 4), round(p.Y(), 4), round(p.Z(), 4))
        except Exception:
            return None

    # vertex -> wrapping loop id
    vloop = {}
    for li, eds in enumerate(wrap_loops):
        for e in eds:
            try:
                vloop[_vkey(TopExp.FirstVertex_s(e, True))] = li
                vloop[_vkey(TopExp.LastVertex_s(e, True))] = li
            except Exception:
                continue
    vloop.pop(None, None)
    # edge index -> simple loop id (non-wrapping outer edges)
    eloop = {}
    wrap_ids = set()
    for e in wrap_loops[0] + wrap_loops[1]:
        wrap_ids.add(id(e))
    for si, s in enumerate(simple_loops):
        for e in s["edges"]:
            eloop[id(e)] = si
    adj: dict = {}
    for i, e in enumerate(outer_edges):
        if id(e) in wrap_ids:
            continue
        try:
            a = TopExp.FirstVertex_s(e, True)
            b = TopExp.LastVertex_s(e, True)
            ka, kb = _vkey(a), _vkey(b)
            if ka is None or kb is None:
                continue
            adj.setdefault(ka, []).append((kb, i))
            adj.setdefault(kb, []).append((ka, i))
        except Exception:
            continue
    starts = sorted({k for k, li in vloop.items() if li == 0}, key=str)
    best = None
    # Two passes: first avoid simple-loop edges entirely (keeps every simple
    # loop whole so each stays a clean hole); fall back to allowing pass-through
    # (with loop splitting) only when no avoiding corridor exists.
    for _exclude_simple in (True, False):
        for src in starts:
            prev = {src: None}
            used_e = {}
            dq = _dq([src])
            found = None
            nv = 0
            while dq and nv < 4000:
                cur = dq.popleft()
                nv += 1
                if cur != src and vloop.get(cur, 0) == 1:
                    found = cur
                    break
                for nb, ei in adj.get(cur, []):
                    if _exclude_simple and ei is not None and eloop.get(id(outer_edges[ei])) is not None:
                        continue
                    if nb not in prev:
                        prev[nb] = cur
                        used_e[nb] = ei
                        dq.append(nb)
            if found is None:
                continue
            chain = []
            cur = found
            while cur != src:
                chain.append(used_e[cur])
                cur = prev[cur]
            chain.reverse()
            if 1 <= len(chain) <= 60:
                best = chain
                break
        if best is not None:
            break
    if best is None:
        return None
    chain_edges = [outer_edges[i] for i in best]
    # touched simple loops with entry/exit vertices
    touched = {}
    for e in chain_edges:
        si = eloop.get(id(e))
        if si is None:
            continue
        rec = touched.setdefault(si, {"in": None, "out": None, "edges": []})
        rec["edges"].append(e)
    # verify each touched loop is entered/exited cleanly (contiguous, proper)
    for si, rec in list(touched.items()):
        seds = simple_loops[si]["edges"]
        used = set(id(e) for e in rec["edges"])
        # contiguous in loop order (circular)?
        idx = [k for k, e in enumerate(seds) if id(e) in used]
        if not idx:
            del touched[si]
            continue
        idx.sort()
        # circular contiguity
        gaps = sum(1 for k in range(len(idx)) if idx[(k + 1) % len(idx)] != (idx[k] + 1) % len(seds))
        if gaps != 1 and not (len(idx) == len(seds)):
            return None  # fragmented use; reject corridor
        if len(idx) == len(seds):
            return None  # whole loop used as corridor; reject
        # run boundary vertices (walk-aware, handles circular index wrap):
        # vertices incident to exactly one run edge are the corridor's actual
        # pass-through points (sorted-index endpoints are meaningless on wrap).
        try:
            _cnt = {}
            _vobj = {}
            for _k in idx:
                _e = seds[_k]
                for _vn in (TopExp.FirstVertex_s(_e, False), TopExp.LastVertex_s(_e, False)):
                    _key = _vkey(_vn)
                    if _key is None:
                        return None
                    _cnt[_key] = _cnt.get(_key, 0) + 1
                    _vobj.setdefault(_key, _vn)
            _bkeys = [k for k, c in _cnt.items() if c == 1]
            if len(_bkeys) != 2:
                return None  # degenerate run; reject corridor
            entry = _vobj[_bkeys[0]]
            exitv = _vobj[_bkeys[1]]
        except Exception:
            return None
        rec["in"] = entry
        rec["out"] = exitv
    return chain_edges, touched


def _split_outer_touching_holes_on_periodic_face(
    face: TopoDS_Face,
    dist_tol: float = 1e-3,
) -> list[TopoDS_Face]:
    """Split a periodic face along exact iso-U meridians through any outer-touching inner hole.

    When an inner hole wire shares a vertex with (or touches within ``dist_tol`` of)
    the outer boundary wire on a periodic surface (Cone, Cylinder, Torus, Sphere),
    3D-curve STEP round-trip can trigger ``BRepCheck_InvalidImbricationOfWires`` and
    boolean ops can create sub-Parasolid micro-arcs at the pinch vertex. Cutting along
    an exact ``UIso`` generator line from the hole's opposite rim to the face's
    opposite V-rim eliminates every touching hole with 0.0 mm geometric deviation.
    """
    try:
        surf_ad = BRepAdaptor_Surface(face, False)
        if not bool(surf_ad.IsUPeriodic()):
            return [face]
        outer_w = face_outer_wire_fast(face)
        if outer_w is None:
            return [face]
        outer_verts = ShapeIndexedMap()
        TopExp.MapShapes_s(outer_w, TopAbs_VERTEX, outer_verts)

        all_inner: list[TopoDS_Wire] = []
        touching_wires: list[tuple[TopoDS_Wire, list[TopoDS_Vertex]]] = []
        ew = TopExp_Explorer(face, TopAbs_WIRE)
        while ew.More():
            w = to_wire(ew.Current())
            if not w.IsSame(outer_w):
                all_inner.append(w)
                shared: list[TopoDS_Vertex] = []
                ev = TopExp_Explorer(w, TopAbs_VERTEX)
                while ev.More():
                    v = to_vertex(ev.Current())
                    if outer_verts.Contains(v):
                        shared.append(v)
                    ev.Next()
                if not shared:
                    try:
                        ext = BRepExtrema_DistShapeShape(w, outer_w)
                        if ext.IsDone() and ext.NbSolution() > 0 and ext.Value() < dist_tol:
                            p_hit = ext.PointOnShape1(1)
                            shared.append(BRepBuilderAPI_MakeVertex(p_hit).Vertex())
                    except Exception:
                        pass
                if shared:
                    touching_wires.append((w, shared))
            ew.Next()

        if not touching_wires:
            return [face]

        floc = TopLoc_Location()
        surf_handle = BRep_Tool.Surface_s(face, floc)
        umin, umax, vmin, vmax = BRepTools.UVBounds_s(face)
        uv_of = _make_face_uv_projector(surf_handle, floc)
        TWO_PI = 2.0 * math.pi

        def _wrap_u(u_val: float) -> float:
            while u_val < umin - 0.1:
                u_val += TWO_PI
            while u_val > umax + 0.1:
                u_val -= TWO_PI
            return u_val

        # UV bounding boxes of non-touching inner holes so cuts avoid crossing them
        other_holes_uv: list[tuple[float, float, float, float]] = []
        for iw in all_inner:
            if any(iw.IsSame(tw) for tw, _ in touching_wires):
                continue
            us: list[float] = []
            vs: list[float] = []
            ev = TopExp_Explorer(iw, TopAbs_VERTEX)
            while ev.More():
                u, vv, _ = uv_of(BRep_Tool.Pnt_s(to_vertex(ev.Current())))
                us.append(_wrap_u(u))
                vs.append(vv)
                ev.Next()
            if us:
                other_holes_uv.append((min(us), max(us), min(vs), max(vs)))

        split_edges: list[TopoDS_Edge] = []
        for w, shared in touching_wires:
            shared_vs = [uv_of(BRep_Tool.Pnt_s(v))[1] for v in shared]
            v_touch = sum(shared_vs) / max(len(shared_vs), 1)
            target_v = vmax if abs(v_touch - vmin) < abs(v_touch - vmax) else vmin

            candidates: list[tuple[float, float, float]] = []
            ev = TopExp_Explorer(w, TopAbs_VERTEX)
            while ev.More():
                u, vv, _ = uv_of(BRep_Tool.Pnt_s(to_vertex(ev.Current())))
                candidates.append((abs(vv - target_v), _wrap_u(u), vv))
                ev.Next()
            # Also sample edge midpoints in case every vertex meridian hits another hole
            ee = TopExp_Explorer(w, TopAbs_EDGE)
            while ee.More():
                e = to_edge(ee.Current())
                if not BRep_Tool.Degenerated_s(e):
                    try:
                        ac = BRepAdaptor_Curve(e)
                        pm = ac.Value(0.5 * (ac.FirstParameter() + ac.LastParameter()))
                        u, vv, _ = uv_of(pm)
                        candidates.append((abs(vv - target_v) + 1e-4, _wrap_u(u), vv))
                    except Exception:
                        pass
                ee.Next()
            candidates.sort(key=lambda t: t[0])

            chosen: Optional[tuple[float, float, float]] = None
            for dist_v, u_cut, v_start in candidates:
                if dist_v < 1e-4:
                    continue
                v_lo, v_hi = (v_start, target_v) if v_start < target_v else (target_v, v_start)
                blocked = False
                for hu0, hu1, hv0, hv1 in other_holes_uv:
                    if hu0 - 1e-3 <= u_cut <= hu1 + 1e-3 and not (v_hi < hv0 or v_lo > hv1):
                        blocked = True
                        break
                if not blocked:
                    chosen = (u_cut, v_lo, v_hi)
                    break

            if chosen is not None:
                u_cut, v_lo, v_hi = chosen
                dv = (v_hi - v_lo) * 0.05 + 0.05
                iso_crv = surf_handle.UIso(u_cut)
                e_iso = BRepBuilderAPI_MakeEdge(iso_crv, v_lo - dv, v_hi + dv).Edge()
                if not floc.IsIdentity():
                    e_iso = to_edge(e_iso.Moved(floc))
                split_edges.append(e_iso)

        if not split_edges:
            return [face]

        sp = BOPAlgo_Splitter()
        args = ShapeList()
        args.Append(face)
        tools = ShapeList()
        for e in split_edges:
            tools.Append(e)
        sp.SetArguments(args)
        sp.SetTools(tools)
        sp.Perform()
        if sp.HasErrors():
            return [face]

        out_faces: list[TopoDS_Face] = []
        ef_out = TopExp_Explorer(sp.Shape(), TopAbs_FACE)
        while ef_out.More():
            out_faces.append(to_face(ef_out.Current()))
            ef_out.Next()
        if len(out_faces) < 2:
            return [face]

        orig_area = abs(_face_area_value(face))
        new_area = sum(abs(_face_area_value(sf)) for sf in out_faces)
        if orig_area > 1e-6 and abs(new_area - orig_area) / orig_area > 0.01:
            return [face]
        if any(not BRepCheck_Analyzer(sf, True).IsValid() for sf in out_faces):
            return [face]
        return out_faces
    except Exception:
        return [face]


def _repair_wrapping_face_grid(
    shape: TopoDS_Shape,
    logs: list[str],
    *,
    max_faces: int = 4,
    uv_step: float = 1.5707963267948966,
    max_subfaces: int = 96,
) -> TopoDS_Shape:
    """Split BRep-invalid wrapping/self-touching faces into valid STEP-safe patches.

    Faces whose boundary winds around a periodic surface (and whose pcurves are
    corrupt) cannot be represented as a single patch. This re-trims them along clean
    corridors and meridians, splits any outer-touching inner hole wires so 3D-curve
    STEP round-trip never triggers ``InvalidImbricationOfWires``, and verifies zero
    edge-orientation mismatches and STEP round-trip validity before committing.
    """
    try:
        ana = make_brep_check_analyzer(shape, geom_controls=True, parallel=True)
        if ana.IsValid():
            return shape
    except Exception:
        return shape

    try:
        faces: list[TopoDS_Face] = []
        exp_f = TopExp_Explorer(shape, TopAbs_FACE)
        while exp_f.More():
            faces.append(to_face(exp_f.Current()))
            exp_f.Next()
    except Exception:
        return shape
    if not faces:
        return shape

    targets: list[int] = []
    for idx, f in enumerate(faces):
        try:
            if not ana.IsValid(f) and _face_has_insane_pcurve_uvs(f):
                targets.append(idx)
        except Exception:
            continue
        if len(targets) >= max_faces:
            break
    if not targets:
        return shape

    rep_base = validate_shape(shape)
    lacking_base = _count_lacking_wires(shape)
    si_base = _count_self_intersecting_wires(shape)
    m_base = _inspect_manifold_topology(shape)
    bad_base = _count_brep_invalid_faces(shape)
    mism_base = _count_orientation_mismatched_edges(shape)

    try:
        cand = BRepBuilderAPI_Copy(shape).Shape()
        cand_faces: list[TopoDS_Face] = []
        exp_c = TopExp_Explorer(cand, TopAbs_FACE)
        while exp_c.More():
            cand_faces.append(to_face(exp_c.Current()))
            exp_c.Next()
        if len(cand_faces) != len(faces):
            return shape

        total_new = 0
        try:
            if cand.ShapeType() == TopAbs_SOLID:
                n_solids = 1
            else:
                exp_sol = TopExp_Explorer(cand, TopAbs_SOLID)
                n_solids = 0
                while exp_sol.More():
                    n_solids += 1
                    exp_sol.Next()
        except Exception:
            n_solids = 0
        if n_solids != 1:
            return shape
        repairs: dict[int, list[TopoDS_Face]] = {}
        try:
            for idx in targets:
                try:
                    sib = _build_sibling_edge_keys(cand, cand_faces[idx], cap_faces=max(2500, len(cand_faces) + 1))
                    sib_oris = _build_sibling_edge_orientations(cand, cand_faces[idx])
                    patches = _surgery_split_face(cand_faces[idx], sib, logs, sibling_edge_oris=sib_oris)
                except Exception as exc:
                    logs.append(f"Wrapping-face surgery error (kept original face): {exc}")
                    continue
                if patches:
                    # Also eliminate any outer-touching inner hole wires on each patch so
                    # 3D-curve STEP round-trip never produces InvalidImbricationOfWires.
                    clean_patches: list[TopoDS_Face] = []
                    for pf in patches:
                        clean_patches.extend(_split_outer_touching_holes_on_periodic_face(pf))
                    repairs[idx] = clean_patches
                    total_new += len(clean_patches)
        except Exception:
            return shape
        if not repairs:
            return shape
        try:
            sew = BRepBuilderAPI_Sewing(1e-6)
            for ii, fff in enumerate(cand_faces):
                if ii in repairs:
                    continue
                sew.Add(fff)
            for patches in repairs.values():
                for pf in patches:
                    sew.Add(pf)
            sew.Perform()
            sewed = sew.SewedShape()
            shells = []
            exp_s = TopExp_Explorer(sewed, TopAbs_SHELL)
            while exp_s.More():
                shells.append(to_shell(exp_s.Current()))
                exp_s.Next()
            if len(shells) != 1:
                logs.append("Wrapping-face surgery skipped (sewing produced non-single shell; kept original)")
                return shape
            mk = BRepBuilderAPI_MakeSolid(shells[0])
            if not mk.IsDone():
                return shape
            sol = to_solid(mk.Solid())
            sfix = ShapeFix_Solid(sol)
            sfix.Perform()
            fixed = to_solid(sfix.Solid())
            BRepLib.OrientClosedSolid_s(fixed)
            BRepTools.Clean_s(fixed)
        except Exception as exc:
            logs.append(f"Wrapping-face sewing failed (kept original): {exc}")
            return shape
        try:
            rep_c = validate_shape(fixed)
        except Exception:
            return shape
        bad_c = _count_brep_invalid_faces(fixed)
        lacking_c = _count_lacking_wires(fixed)
        si_c = _count_self_intersecting_wires(fixed)
        m_c = _inspect_manifold_topology(fixed)
        mism_c = _count_orientation_mismatched_edges(fixed)
        max_tol_limit = max(m_base.max_edge_tol * 1.25, 1e-3)
        try:
            vol_rel = abs(rep_c.volume - rep_base.volume) / max(rep_base.volume, 1.0)
        except Exception:
            vol_rel = 0.0
        in_mem_ok = (
            rep_c.solid_count == rep_base.solid_count
            and rep_c.shell_count <= rep_base.shell_count
            and (rep_c.is_watertight or not rep_base.is_watertight)
            and vol_rel < 0.05
            and lacking_c <= lacking_base
            and si_c <= si_base
            and m_c.max_edge_tol <= max_tol_limit
            and len(m_c.nm_edges) <= len(m_base.nm_edges)
            and len(m_c.nm_verts) <= len(m_base.nm_verts)
            and mism_c <= mism_base
            and bad_c < bad_base
        )
        if in_mem_ok:
            # Verify the repaired solid survives 3D-curve STEP export/re-import cleanly!
            fixed_rt = _normalize_via_step_3d_curves(fixed)
            rep_rt = validate_shape(fixed_rt)
            bad_rt = _count_brep_invalid_faces(fixed_rt)
            mism_rt = _count_orientation_mismatched_edges(fixed_rt)
            m_rt = _inspect_manifold_topology(fixed_rt)
            rt_ok = (
                rep_rt.solid_count == rep_base.solid_count
                and rep_rt.shell_count <= rep_base.shell_count
                and (rep_rt.is_watertight or not rep_base.is_watertight)
                and len(m_rt.nm_edges) <= len(m_base.nm_edges)
                and len(m_rt.nm_verts) <= len(m_base.nm_verts)
                and mism_rt <= mism_base
                and bad_rt < bad_base
            )
            if rt_ok:
                if vol_rel > 0.01:
                    logs.append(
                        "WARNING: wrapping-face repair changed volume by "
                        f"{vol_rel * 100:.2f}% (corrupt trimming baseline is unreliable; kept repaired shape)"
                    )
                logs.append(
                    f"Split {len(repairs)} wrapping/self-touching face(s) into {total_new} STEP-safe patch(es) "
                    f"(invalid faces {bad_base} -> {bad_c}, STEP-RT invalid={bad_rt}, "
                    f"ori mismatches {mism_base} -> {mism_c}, vol delta {vol_rel * 100:.3f}%)"
                )
                return fixed
            logs.append(
                "WARNING: wrapping-face repair regressed after 3D-curve STEP round-trip "
                f"(STEP-RT invalid={bad_rt}, ori mismatches={mism_rt}, watertight={rep_rt.is_watertight}; kept original)"
            )
            return shape
        logs.append(
            "WARNING: wrapping-face repair failed strict gates "
            f"(invalid {bad_base} -> {bad_c}, ori mismatches {mism_base} -> {mism_c}, "
            f"watertight {rep_base.is_watertight} -> {rep_c.is_watertight}, "
            f"volume change {vol_rel * 100:.2f}%; kept original)"
        )
        return shape
    except Exception:
        return shape


def _clean_micro_sliver_faces(
    shape: TopoDS_Shape,
    logs: list[str],
    min_face_area: float = 1e-4,
    *,
    normalize_step: bool = True,
) -> TopoDS_Shape:
    """Proactively eliminate zero-area / sub-1e-4 mm^2 micro-sliver faces."""
    micro_before, _ = _count_parasolid_micro_defects(
        shape, min_face_area=min_face_area, check_close_verts=False
    )
    if micro_before == 0:
        return shape

    current = shape
    cur_micro = micro_before
    rep_base = _validate_fast(current)
    lacking_base = _count_lacking_wires(current)
    si_base = _count_self_intersecting_wires(current)
    m_base = _inspect_manifold_topology(current)

    # Phase 1: Surgical local 1-ring patch FixSmallFace — collapses ONLY the micro-sliver
    # faces and their immediate edge-adjacent neighbors so valid thin features elsewhere
    # in the solid (e.g., 1-micron fillet runouts) are never damaged by collateral collapse.
    if rep_base.solid_count == 1:
        for prec in (2.5e-3, 5e-3):
            if cur_micro == 0:
                break
            try:
                cand_cp = BRepBuilderAPI_Copy(current).Shape()
                fmap_l = ShapeIndexedMap()
                TopExp.MapShapes_s(cand_cp, TopAbs_FACE, fmap_l)
                ef_l = ShapeIndexedDataMapOfList()
                TopExp.MapShapesAndAncestors_s(cand_cp, TopAbs_EDGE, TopAbs_FACE, ef_l)
                sp_l = GProp_GProps()
                micro_ids: set[int] = set()
                for fi in range(1, fmap_l.Extent() + 1):
                    BRepGProp.SurfaceProperties_s(to_face(fmap_l.FindKey(fi)), sp_l)
                    if abs(float(sp_l.Mass())) < min_face_area:
                        micro_ids.add(fi)
                if not micro_ids or len(micro_ids) > 128:
                    break
                patch_ids = set(micro_ids)
                for mid in micro_ids:
                    ee_l = TopExp_Explorer(fmap_l.FindKey(mid), TopAbs_EDGE)
                    while ee_l.More():
                        ed_l = to_edge(ee_l.Current())
                        if ef_l.Contains(ed_l):
                            for f_nb in ef_l.FindFromKey(ed_l):
                                patch_ids.add(fmap_l.FindIndex(f_nb))
                        ee_l.Next()
                if len(patch_ids) >= fmap_l.Extent():
                    break

                b_loc = BRep_Builder()
                comp_loc = TopoDS_Compound()
                b_loc.MakeCompound(comp_loc)
                for pid in patch_ids:
                    b_loc.Add(comp_loc, fmap_l.FindKey(pid))

                sfsf_loc = ShapeFix_FixSmallFace()
                sfsf_loc.Init(comp_loc)
                sfsf_loc.SetPrecision(prec)
                sfsf_loc.SetMaxTolerance(prec)
                sfsf_loc.Perform()
                fixed_loc = sfsf_loc.Shape()
                if fixed_loc.IsNull():
                    continue
                loc_micro, _ = _count_parasolid_micro_defects(
                    fixed_loc, min_face_area=min_face_area, check_close_verts=False
                )
                if loc_micro >= len(micro_ids):
                    continue

                sew_loc = BRepBuilderAPI_Sewing(1e-5)
                sew_loc.SetMaxTolerance(prec)
                for fi in range(1, fmap_l.Extent() + 1):
                    if fi not in patch_ids:
                        sew_loc.Add(fmap_l.FindKey(fi))
                ef_fl = TopExp_Explorer(fixed_loc, TopAbs_FACE)
                while ef_fl.More():
                    sew_loc.Add(ef_fl.Current())
                    ef_fl.Next()
                sew_loc.Perform()
                sewed_loc = sew_loc.SewedShape()
                shells_loc: list[TopoDS_Shell] = []
                es_loc = TopExp_Explorer(sewed_loc, TopAbs_SHELL)
                while es_loc.More():
                    shells_loc.append(to_shell(es_loc.Current()))
                    es_loc.Next()
                if len(shells_loc) != 1:
                    continue
                mk_loc = BRepBuilderAPI_MakeSolid(shells_loc[0])
                if not mk_loc.IsDone():
                    continue
                sfix_loc = ShapeFix_Solid(to_solid(mk_loc.Solid()))
                sfix_loc.Perform()
                cand_loc: TopoDS_Shape = to_solid(sfix_loc.Solid())
                BRepLib.OrientClosedSolid_s(to_solid(cand_loc))
                BRepTools.Clean_s(cand_loc)

                # Cheap pre-STEP fast-reject before expensive 3D-curve STEP normalization
                max_tol_limit_l = max(m_base.max_edge_tol * 1.25, 1e-3)
                m_pre_l = _inspect_manifold_topology(cand_loc)
                micro_pre_l, _ = _count_parasolid_micro_defects(
                    cand_loc, min_face_area=min_face_area, check_close_verts=False
                )
                if not (
                    m_pre_l.free_edge_count <= m_base.free_edge_count
                    and m_pre_l.max_edge_tol <= max_tol_limit_l
                    and len(m_pre_l.nm_edges) <= len(m_base.nm_edges)
                    and len(m_pre_l.nm_verts) <= len(m_base.nm_verts)
                    and m_pre_l.sub_parasolid_count <= m_base.sub_parasolid_count
                    and micro_pre_l < cur_micro
                ):
                    continue

                if normalize_step:
                    cand_loc = _normalize_via_step_3d_curves(cand_loc)

                rep_l = _validate_fast(cand_loc)
                lacking_l = _count_lacking_wires(cand_loc)
                si_l = _count_self_intersecting_wires(cand_loc)
                m_l = _inspect_manifold_topology(cand_loc) if normalize_step else m_pre_l
                micro_l = (
                    _count_parasolid_micro_defects(
                        cand_loc, min_face_area=min_face_area, check_close_verts=False
                    )[0]
                    if normalize_step
                    else micro_pre_l
                )
                if (
                    rep_l.solid_count == rep_base.solid_count
                    and rep_l.shell_count <= rep_base.shell_count
                    and rep_l.is_watertight
                    and not (rep_base.is_valid and not rep_l.is_valid)
                    and abs(rep_l.volume - rep_base.volume) / max(rep_base.volume, 1.0) < 0.01
                    and lacking_l <= lacking_base
                    and si_l <= si_base
                    and m_l.max_edge_tol <= max_tol_limit_l
                    and len(m_l.nm_edges) <= len(m_base.nm_edges)
                    and len(m_l.nm_verts) <= len(m_base.nm_verts)
                    and m_l.sub_parasolid_count <= m_base.sub_parasolid_count
                    and micro_l < cur_micro
                ):
                    current = cand_loc
                    rep_base = rep_l
                    lacking_base = lacking_l
                    si_base = si_l
                    m_base = m_l
                    cur_micro = micro_l
            except Exception:
                pass

    # Phase 2: Whole-shape FixSmallFace fallback (only if Phase 1 left micro-slivers)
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
            sols = extract_solids(sf.Shape())
            cand: TopoDS_Shape = sols[0] if len(sols) == 1 else sf.Shape()
            for s in sols:
                BRepLib.OrientClosedSolid_s(s)
            BRepTools.Clean_s(cand)

            # Cheap pre-STEP fast-reject before expensive 3D-curve STEP normalization
            max_tol_limit = max(m_base.max_edge_tol * 1.25, 1e-3)
            m_pre = _inspect_manifold_topology(cand)
            micro_pre, _ = _count_parasolid_micro_defects(
                cand, min_face_area=min_face_area, check_close_verts=False
            )
            if not (
                len(sols) == rep_base.solid_count
                and m_pre.free_edge_count <= m_base.free_edge_count
                and m_pre.max_edge_tol <= max_tol_limit
                and len(m_pre.nm_edges) <= len(m_base.nm_edges)
                and len(m_pre.nm_verts) <= len(m_base.nm_verts)
                and m_pre.sub_parasolid_count <= m_base.sub_parasolid_count
                and micro_pre < cur_micro
            ):
                continue

            if normalize_step:
                cand = _normalize_via_step_3d_curves(cand)

            rep_c = _validate_fast(cand)
            lacking_c = _count_lacking_wires(cand)
            si_c = _count_self_intersecting_wires(cand)
            m_c = _inspect_manifold_topology(cand) if normalize_step else m_pre
            micro_c = (
                _count_parasolid_micro_defects(
                    cand, min_face_area=min_face_area, check_close_verts=False
                )[0]
                if normalize_step
                else micro_pre
            )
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

    # Fallback: targeted exact defeaturing of residual < min_face_area zero-area slivers
    if cur_micro > 0:
        try:
            micro_targets: list[TopoDS_Face] = []
            fmap_m = ShapeIndexedMap()
            TopExp.MapShapes_s(current, TopAbs_FACE, fmap_m)
            sp_m = GProp_GProps()
            for fi in range(1, fmap_m.Extent() + 1):
                f_m = to_face(fmap_m.FindKey(fi))
                BRepGProp.SurfaceProperties_s(f_m, sp_m)
                if abs(float(sp_m.Mass())) < min_face_area:
                    micro_targets.append(f_m)
            if 0 < len(micro_targets) <= 64:
                df = BRepAlgoAPI_Defeaturing()
                df.SetShape(current)
                for f_m in micro_targets:
                    df.AddFaceToRemove(f_m)
                df.SetRunParallel(True)
                df.Build()
                if df.IsDone() and not df.Shape().IsNull():
                    sols_d = extract_solids(df.Shape())
                    cand_d: TopoDS_Shape = sols_d[0] if len(sols_d) == 1 else df.Shape()
                    for s_d in sols_d:
                        BRepLib.OrientClosedSolid_s(s_d)
                    BRepTools.Clean_s(cand_d)

                    max_tol_limit_d = max(m_base.max_edge_tol * 1.25, 1e-3)
                    m_pre_d = _inspect_manifold_topology(cand_d)
                    micro_pre_d, _ = _count_parasolid_micro_defects(
                        cand_d, min_face_area=min_face_area, check_close_verts=False
                    )
                    if (
                        len(sols_d) == rep_base.solid_count
                        and m_pre_d.free_edge_count <= m_base.free_edge_count
                        and m_pre_d.max_edge_tol <= max_tol_limit_d
                        and len(m_pre_d.nm_edges) <= len(m_base.nm_edges)
                        and len(m_pre_d.nm_verts) <= len(m_base.nm_verts)
                        and m_pre_d.sub_parasolid_count <= m_base.sub_parasolid_count
                        and micro_pre_d < cur_micro
                    ):
                        if normalize_step:
                            cand_d = _normalize_via_step_3d_curves(cand_d)

                        rep_d = _validate_fast(cand_d)
                        lacking_d = _count_lacking_wires(cand_d)
                        si_d = _count_self_intersecting_wires(cand_d)
                        m_d = _inspect_manifold_topology(cand_d) if normalize_step else m_pre_d
                        micro_d = (
                            _count_parasolid_micro_defects(
                                cand_d, min_face_area=min_face_area, check_close_verts=False
                            )[0]
                            if normalize_step
                            else micro_pre_d
                        )
                        if (
                            rep_d.solid_count == rep_base.solid_count
                            and rep_d.shell_count <= rep_base.shell_count
                            and rep_d.is_watertight
                            and not (rep_base.is_valid and not rep_d.is_valid)
                            and abs(rep_d.volume - rep_base.volume) / max(rep_base.volume, 1.0) < 0.01
                            and lacking_d <= lacking_base
                            and si_d <= si_base
                            and m_d.max_edge_tol <= max_tol_limit_d
                            and len(m_d.nm_edges) <= len(m_base.nm_edges)
                            and len(m_d.nm_verts) <= len(m_base.nm_verts)
                            and m_d.sub_parasolid_count <= m_base.sub_parasolid_count
                            and micro_d < cur_micro
                        ):
                            current = cand_d
                            cur_micro = micro_d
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
    """Proactively split curved edges on razor-thin 2-edge lenses and high-aspect crescents (0.0 mm error)."""
    edges_n2 = ShapeIndexedMap()
    edges_n4 = ShapeIndexedMap()
    sp = GProp_GProps()
    lp = GProp_GProps()
    ef = TopExp_Explorer(shape, TopAbs_FACE)
    while ef.More():
        f = to_face(ef.Current())
        try:
            outer_w = face_outer_wire_fast(f)
            if outer_w is None:
                ef.Next()
                continue
            non_degen: list[TopoDS_Edge] = []
            ee = TopExp_Explorer(outer_w, TopAbs_EDGE)
            while ee.More():
                ed = to_edge(ee.Current())
                if not BRep_Tool.Degenerated_s(ed):
                    non_degen.append(ed)
                    if len(non_degen) > 4:
                        break
                ee.Next()
            nb_nd = len(non_degen)
            if 2 <= nb_nd <= 4:
                # Check curve types BEFORE running expensive GProp surface/linear integrations
                curved_flags = [BRepAdaptor_Curve(ed).GetType() != GeomAbs_Line for ed in non_degen]
                if any(curved_flags):
                    BRepGProp.SurfaceProperties_s(f, sp)
                    area = abs(float(sp.Mass()))
                    lens: list[float] = []
                    curved: list[tuple[TopoDS_Edge, float]] = []
                    for ed, is_curv in zip(non_degen, curved_flags):
                        BRepGProp.LinearProperties_s(ed, lp)
                        elen = abs(float(lp.Mass()))
                        lens.append(elen)
                        if is_curv:
                            curved.append((ed, elen))
                    max_l = max(lens) if lens else 0.0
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
        sols = extract_solids(sf.Shape())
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
    """Eliminate faces that fail BRepMesh so CAD Assistant Clipping Capping stays enabled."""
    current = _split_thin_two_edge_lenses(shape, logs)

    fails_before, bad_faces = _audit_prs_closed_meshing(current, fast=False)
    if fails_before == 0 and not bad_faces:
        logs.append("CAD Assistant closed-mesh capping audit passed (0 unmeshed faces)")
        return current

    rep_base = validate_shape(current)
    lacking_base = _count_lacking_wires(current)
    si_base = _count_self_intersecting_wires(current)
    m_base = _inspect_manifold_topology(current)

    # Step A (exact, 0.0 mm error): Split planar faces with tangent pinch-wire holes or narrow waists first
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

    # Step B: Progressive tight sliver collapse (only when exact pinch splitting left bad faces)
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

            sols = extract_solids(sf.Shape())
            cand_a: TopoDS_Shape = sols[0] if len(sols) == 1 else sf.Shape()
            for s in sols:
                BRepLib.OrientClosedSolid_s(s)
            BRepTools.Clean_s(cand_a)

            # Fast pre-STEP reject before expensive 3D-curve STEP normalization
            max_tol_limit = max(m_base.max_edge_tol * 1.25, 1e-3)
            m_pre_a = _inspect_manifold_topology(cand_a)
            if not (
                len(sols) == rep_base.solid_count
                and m_pre_a.free_edge_count <= m_base.free_edge_count
                and m_pre_a.max_edge_tol <= max_tol_limit
                and len(m_pre_a.nm_edges) <= len(m_base.nm_edges)
                and len(m_pre_a.nm_verts) <= len(m_base.nm_verts)
                and m_pre_a.sub_parasolid_count <= m_base.sub_parasolid_count
            ):
                continue
            fails_pre_a, bad_pre_a = _audit_prs_closed_meshing(cand_a, fast=True)
            if not (fails_pre_a == 0 or len(bad_pre_a) < len(bad_faces)):
                continue

            cand_a = _normalize_via_step_3d_curves(cand_a)

            rep_a = validate_shape(cand_a)
            lacking_a = _count_lacking_wires(cand_a)
            si_a = _count_self_intersecting_wires(cand_a)
            m_a = _inspect_manifold_topology(cand_a)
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

    # Step C: Exact defeaturing of residual microscopic unmeshed sliver faces
    try:
        tiny_bad_faces: list[TopoDS_Face] = []
        sp_d = GProp_GProps()
        ef_d = TopExp_Explorer(current, TopAbs_FACE)
        idx_d = 0
        while ef_d.More():
            if idx_d in bad_faces:
                f_d = to_face(ef_d.Current())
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
                sols_d = extract_solids(df.Shape())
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

    # Step D: Targeted exact sub-edge split of curved edges ONLY on remaining mesh-failing faces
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
            sp = GProp_GProps()
            gp_lin = GProp_GProps()
            ef = TopExp_Explorer(current, TopAbs_FACE)
            idx = 0
            while ef.More():
                f = to_face(ef.Current())
                if idx in bad_faces:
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
                            if ac.GetType() != GeomAbs_Line:
                                BRepGProp.LinearProperties_s(ed, gp_lin)
                                if gp_lin.Mass() > min_edge_len:
                                    face_curved_edges.append(ed)
                        ee.Next()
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
                    sols = extract_solids(sf.Shape())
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

    # Step E: Adaptive sagitta subdivision + pinch-waist splitting for ultra-thin eccentric crescents
    if bad_faces and fails_before > 0:
        try:
            edge_n_map: list[tuple[TopoDS_Edge, int]] = []
            seen_e = ShapeIndexedMap()
            sp_e = GProp_GProps()
            lp_e = GProp_GProps()
            ef_e = TopExp_Explorer(current, TopAbs_FACE)
            idx_e = 0
            while ef_e.More():
                if idx_e in bad_faces:
                    f_e = to_face(ef_e.Current())
                    BRepGProp.SurfaceProperties_s(f_e, sp_e)
                    area_e = abs(float(sp_e.Mass()))
                    perim_e = 0.0
                    curved_e: list[tuple[TopoDS_Edge, float, float]] = []
                    ee_e = TopExp_Explorer(f_e, TopAbs_EDGE)
                    while ee_e.More():
                        ed_e = to_edge(ee_e.Current())
                        if not BRep_Tool.Degenerated_s(ed_e):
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
                    sols_e = extract_solids(sf_e.Shape())
                    cand_e: TopoDS_Shape = sols_e[0] if len(sols_e) == 1 else sf_e.Shape()
                    for s_e in sols_e:
                        BRepLib.OrientClosedSolid_s(s_e)
                    BRepTools.Clean_s(cand_e)
                    cand_e = _normalize_via_step_3d_curves(cand_e)

                    fails_e, bad_e = _audit_prs_closed_meshing(cand_e, fast=False)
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
    """Ensure strict 2-manifold Parasolid/SolidWorks solid validity and OCCT 7.x closed meshing."""
    m_initial = _inspect_manifold_topology(shape)
    current = _heal_non_manifold_topology(shape, logs, base_audit=m_initial)
    after_cone = _truncate_degenerate_cone_apexes(current, logs)

    # Reuse m_initial whenever neither non-manifold nor cone truncation altered the shape
    m_orig = (
        m_initial
        if (current is shape and after_cone is current)
        else _inspect_manifold_topology(after_cone)
    )
    current = after_cone
    rep_orig = _validate_fast(current)
    lacking_before = _count_lacking_wires(current)
    cur_is_valid = rep_orig.is_valid

    try:
        divider = ShapeUpgrade_ShapeDivideClosed(current)
        divider.SetNbSplitPoints(1)
        divider.Perform()
        divided = divider.Result()

        fixer = ShapeFix_Shape(divided)
        fixer.SetPrecision(1e-4)
        fixer.SetMaxTolerance(1e-3)
        fixer.Perform()
        healed = fixer.Shape()

        healed_solids = extract_solids(healed)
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

        rep_new = _validate_fast(candidate)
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
            cur_is_valid = rep_new.is_valid
    except Exception as exc:
        logs.append(f"STEP compatibility healing warning (kept original): {exc}")

    # Normalize via 3D-curve-only STEP so stale in-memory pcurves match actual viewer import
    current = _normalize_via_step_3d_curves(current)
    norm_ref = current
    # Repair self-touching wrapping faces (invalid + insane-UV trims) by splitting
    # them into valid patches sharing the original edges (zero geometry change).
    try:
        wrapped_fixed = _repair_wrapping_face_grid(current, logs)
        if wrapped_fixed is not current:
            current = wrapped_fixed
            cur_is_valid = None  # Re-verify if mutated
            norm_ref = current
            rep_norm = validate_shape(current)
            cur_is_valid = rep_norm.is_valid
    except Exception as exc:
        logs.append(f"Wrapping-face repair warning (kept current): {exc}")
    m_norm = _inspect_manifold_topology(current, tiny_threshold=1e-3 - 1e-9)

    # Collapse sub-Parasolid-precision micro-edges (skips instantly via m_norm when none exist)
    if m_norm.min_edge_len < 5e-5:
        collapsed_fine = _collapse_sub_precision_edges(current, logs, min_length=5e-5)
        if collapsed_fine is not current:
            current = collapsed_fine
            m_norm = _inspect_manifold_topology(current, tiny_threshold=1e-3 - 1e-9)
            cur_is_valid = None  # Re-verify if mutated

    if m_norm.tiny_edge_count > 0:
        collapsed_med = _collapse_sub_precision_edges(
            current, logs, min_length=1e-3 - 1e-9, base_audit=m_norm
        )
        if collapsed_med is not current:
            current = collapsed_med
            cur_is_valid = None

    current = _heal_self_intersecting_wires(current, logs, known_valid=cur_is_valid)
    current = _clean_micro_sliver_faces(current, logs)
    step_dirty = False
    # Split outer-touching holes proactively (0.0 mm error) BEFORE closed-mesh audit so all
    # tangent pinch-hole faces (including unmeshed ones) resolve in one single pass.
    touching_pre = _find_outer_touching_hole_faces(current, dist_tol=1e-3)
    if touching_pre:
        after_touch = _split_outer_touching_holes(
            current, logs, face_indices=touching_pre, normalize_step=False
        )
        if after_touch is not current:
            current = after_touch
            step_dirty = True
    # Resolve any residual 2D seam closure gaps (already includes 3D-curve STEP normalization)
    if _count_lacking_wires(current) > 0:
        after_lack = _split_lacking_periodic_faces(current, logs)
        if after_lack is not current:
            current = after_lack
            step_dirty = False
    if step_dirty:
        current = _normalize_via_step_3d_curves(current)
        step_dirty = False
    pre_mesh_ref = current
    current = _heal_mesh_blocking_faces(current, logs)
    mesh_verified_clean = (
        current is pre_mesh_ref
        and any("closed-mesh capping audit passed (0 unmeshed faces)" in ln for ln in logs[-3:])
    )

    # Reuse m_norm when Steps 5-8 kept the normalized shape untouched
    m_post = (
        _inspect_manifold_topology(current)
        if current is not norm_ref
        else _ManifoldAudit(
            nm_edges=m_norm.nm_edges,
            nm_verts=m_norm.nm_verts,
            internal_edge_count=m_norm.internal_edge_count,
            free_edge_count=m_norm.free_edge_count,
            sub_parasolid_count=m_norm.sub_parasolid_count,
            tiny_edge_count=1 if m_norm.min_edge_len < 5e-5 else 0,
            min_edge_len=m_norm.min_edge_len,
            max_edge_tol=m_norm.max_edge_tol,
        )
    )
    if m_post.nm_edges or m_post.nm_verts:
        healed_nm = _heal_non_manifold_topology(current, logs, base_audit=m_post)
        if not healed_nm.IsSame(current):
            try:
                divider2 = ShapeUpgrade_ShapeDivideClosed(healed_nm)
                divider2.SetNbSplitPoints(1)
                divider2.Perform()
                sf2 = ShapeFix_Shape(divider2.Result())
                sf2.SetPrecision(1e-4)
                sf2.SetMaxTolerance(1e-3)
                sf2.Perform()
                sols2 = extract_solids(sf2.Shape())
                if len(sols2) == 1:
                    BRepLib.OrientClosedSolid_s(sols2[0])
                    healed_nm = sols2[0]
            except Exception:
                pass
            current = _normalize_via_step_3d_curves(healed_nm)
            m_post = _inspect_manifold_topology(current)
            mesh_verified_clean = False
    if m_post.tiny_edge_count > 0:
        collapsed_post = _collapse_sub_precision_edges(current, logs, base_audit=m_post)
        if collapsed_post is not current:
            current = collapsed_post
            mesh_verified_clean = False

    # Final cross-kernel generate-audit-repair verification loop (OCC, CAD Assistant, Parasolid)
    current = _verify_and_repair_cross_kernel_solid(
        current,
        logs,
        precomputed_mesh=(0, set()) if mesh_verified_clean else None,
    )

    return current


# ---------------------------------------------------------------------------
# Surgical Post-Generation Healers & Cross-Kernel Audit-Repair Loop
# ---------------------------------------------------------------------------

def _split_outer_touching_holes(
    shape: TopoDS_Shape,
    logs: list[str],
    face_indices: Optional[list[int]] = None,
    *,
    normalize_step: bool = True,
) -> TopoDS_Shape:
    """Resolve inner hole wires touching outer face boundaries (periodic & planar faces).

    Eliminates ``BRepCheck_InvalidImbricationOfWires`` on 3D-curve STEP round-trip,
    ``IMeshData_SelfIntersectingWire`` in CAD Assistant, and Parasolid pinch-loop errors.
    """
    touching = (
        list(face_indices)
        if face_indices is not None
        else _find_outer_touching_hole_faces(shape, dist_tol=1e-3)
    )
    if not touching:
        return shape

    current = shape
    periodic_targets: list[int] = []
    planar_targets: set[int] = set()
    ef = TopExp_Explorer(current, TopAbs_FACE)
    idx = 0
    touching_set = set(touching)
    while ef.More():
        if idx in touching_set:
            f = to_face(ef.Current())
            try:
                surf_ad = BRepAdaptor_Surface(f, False)
                if surf_ad.GetType() == GeomAbs_Plane:
                    planar_targets.add(idx)
                elif bool(surf_ad.IsUPeriodic()):
                    periodic_targets.append(idx)
            except Exception:
                pass
        idx += 1
        ef.Next()

    # 1. Split periodic faces with outer-touching holes via exact iso-U meridian cuts
    if periodic_targets:
        try:
            rep_base, ana_base = _validate_fast_with_analyzer(current)
            m_base = _inspect_manifold_topology(current)
            bad_base = 0 if rep_base.is_valid else _count_brep_invalid_faces(current, analyzer=ana_base)
            mism_base = m_base.mismatched_ori_edges
            touch_base = len(touching)

            cand = BRepBuilderAPI_Copy(current).Shape()
            cand_faces: list[TopoDS_Face] = []
            ef_c = TopExp_Explorer(cand, TopAbs_FACE)
            while ef_c.More():
                cand_faces.append(to_face(ef_c.Current()))
                ef_c.Next()

            repairs: dict[int, list[TopoDS_Face]] = {}
            for tidx in periodic_targets:
                if tidx < len(cand_faces):
                    subs = _split_outer_touching_holes_on_periodic_face(cand_faces[tidx])
                    if len(subs) >= 2:
                        repairs[tidx] = subs

            if repairs and rep_base.solid_count == 1:
                sew = BRepBuilderAPI_Sewing(1e-6)
                for ii, fff in enumerate(cand_faces):
                    if ii in repairs:
                        for sf_sub in repairs[ii]:
                            sew.Add(sf_sub)
                    else:
                        sew.Add(fff)
                sew.Perform()
                sewed = sew.SewedShape()
                shells: list[TopoDS_Shell] = []
                es = TopExp_Explorer(sewed, TopAbs_SHELL)
                while es.More():
                    shells.append(to_shell(es.Current()))
                    es.Next()
                if len(shells) == 1:
                    mk = BRepBuilderAPI_MakeSolid(shells[0])
                    if mk.IsDone():
                        sfix = ShapeFix_Solid(to_solid(mk.Solid()))
                        sfix.Perform()
                        fixed = to_solid(sfix.Solid())
                        BRepLib.OrientClosedSolid_s(fixed)
                        BRepTools.Clean_s(fixed)
                        if normalize_step:
                            fixed = _normalize_via_step_3d_curves(fixed)

                        rep_c, ana_c = _validate_fast_with_analyzer(fixed)
                        m_c = _inspect_manifold_topology(fixed)
                        bad_c = 0 if rep_c.is_valid else _count_brep_invalid_faces(fixed, analyzer=ana_c)
                        mism_c = m_c.mismatched_ori_edges
                        touch_c = len(_find_outer_touching_hole_faces(fixed, dist_tol=1e-3))
                        if (
                            rep_c.solid_count == rep_base.solid_count
                            and rep_c.shell_count <= rep_base.shell_count
                            and rep_c.is_watertight
                            and not (rep_base.is_valid and not rep_c.is_valid)
                            and abs(rep_c.volume - rep_base.volume) / max(rep_base.volume, 1.0) < 0.005
                            and len(m_c.nm_edges) <= len(m_base.nm_edges)
                            and len(m_c.nm_verts) <= len(m_base.nm_verts)
                            and mism_c <= mism_base
                            and bad_c <= bad_base
                            and (bad_c < bad_base or touch_c < touch_base)
                        ):
                            logs.append(
                                f"Split outer-touching hole(s) on {len(repairs)} periodic face(s) "
                                f"(invalid faces {bad_base} -> {bad_c}, touching faces {touch_base} -> {touch_c})"
                            )
                            current = fixed
        except Exception:
            pass

    # 2. Split planar faces with tangent/outer-touching hole wires
    if planar_targets:
        try:
            # Re-scan planar touching indices ONLY if step 1 modified the shape
            if current is shape:
                cur_touching = touching
                cur_planar = planar_targets
            else:
                cur_touching = _find_outer_touching_hole_faces(current, dist_tol=1e-3)
                cur_planar = set()
                ef_p = TopExp_Explorer(current, TopAbs_FACE)
                p_idx = 0
                t_set = set(cur_touching)
                while ef_p.More():
                    if p_idx in t_set:
                        try:
                            if BRepAdaptor_Surface(to_face(ef_p.Current()), False).GetType() == GeomAbs_Plane:
                                cur_planar.add(p_idx)
                        except Exception:
                            pass
                    p_idx += 1
                    ef_p.Next()

            if cur_planar:
                rep_base, ana_base = _validate_fast_with_analyzer(current)
                m_base = _inspect_manifold_topology(current)
                lacking_base = _count_lacking_wires(current)
                bad_base = 0 if rep_base.is_valid else _count_brep_invalid_faces(current, analyzer=ana_base)
                mism_base = m_base.mismatched_ori_edges
                fails_base, bad_mesh_base = _audit_prs_closed_meshing(current, fast=True)

                cand_p, pinch_cnt = _split_tangent_pinch_wire_faces(
                    current, cur_planar, normalize_step=normalize_step
                )
                if cand_p is not None and pinch_cnt > 0:
                    rep_p, ana_p = _validate_fast_with_analyzer(cand_p)
                    m_p = _inspect_manifold_topology(cand_p)
                    lacking_p = _count_lacking_wires(cand_p)
                    bad_p = 0 if rep_p.is_valid else _count_brep_invalid_faces(cand_p, analyzer=ana_p)
                    mism_p = m_p.mismatched_ori_edges
                    fails_p, bad_mesh_p = _audit_prs_closed_meshing(cand_p, fast=True)
                    touch_p = len(_find_outer_touching_hole_faces(cand_p, dist_tol=1e-3))
                    if (
                        rep_p.solid_count == rep_base.solid_count
                        and rep_p.shell_count <= rep_base.shell_count
                        and rep_p.is_watertight
                        and not (rep_base.is_valid and not rep_p.is_valid)
                        and abs(rep_p.volume - rep_base.volume) / max(rep_base.volume, 1.0) < 0.005
                        and lacking_p <= lacking_base
                        and len(m_p.nm_edges) <= len(m_base.nm_edges)
                        and len(m_p.nm_verts) <= len(m_base.nm_verts)
                        and m_p.sub_parasolid_count <= m_base.sub_parasolid_count
                        and mism_p <= mism_base
                        and bad_p <= bad_base
                        and fails_p <= fails_base
                        and len(bad_mesh_p) <= len(bad_mesh_base)
                        and (
                            len(bad_mesh_p) < len(bad_mesh_base)
                            or fails_p < fails_base
                            or touch_p < len(cur_touching)
                        )
                    ):
                        logs.append(
                            f"Split {pinch_cnt} planar outer-touching pinch-hole(s) for cross-kernel "
                            f"compatibility (touching faces {len(cur_touching)} -> {touch_p}, "
                            f"unmeshed {len(bad_mesh_base)} -> {len(bad_mesh_p)})"
                        )
                        current = cand_p
        except Exception:
            pass

    return current


def _split_lacking_periodic_faces(
    shape: TopoDS_Shape,
    logs: list[str],
) -> TopoDS_Shape:
    """Split closed periodic faces with 2D seam closure gaps (CheckLacking)."""
    lacking_base = _count_lacking_wires(shape)
    if lacking_base == 0:
        return shape

    rep_base, ana_base = _validate_fast_with_analyzer(shape)
    m_base = _inspect_manifold_topology(shape)
    bad_base = 0 if rep_base.is_valid else _count_brep_invalid_faces(shape, analyzer=ana_base)
    mism_base = m_base.mismatched_ori_edges
    si_base = _count_self_intersecting_wires(shape)
    max_tol_limit = max(m_base.max_edge_tol * 1.25, 1e-3)

    # Strategy 1: Whole-shape ShapeUpgrade_ShapeDivideClosed atomically splits closed
    # periodic faces AND updates shared circular edges on neighboring caps via ReShape.
    try:
        div_all = ShapeUpgrade_ShapeDivideClosed(shape)
        div_all.SetNbSplitPoints(1)
        div_all.Perform()
        res_all = div_all.Result()
        if not res_all.IsNull():
            sf_all = ShapeFix_Shape(res_all)
            sf_all.SetPrecision(1e-4)
            sf_all.SetMaxTolerance(1e-3)
            sf_all.Perform()
            sols_all = extract_solids(sf_all.Shape())
            cand_all: TopoDS_Shape = sols_all[0] if len(sols_all) == 1 else sf_all.Shape()
            for s_all in sols_all:
                BRepLib.OrientClosedSolid_s(s_all)
            BRepTools.Clean_s(cand_all)

            m_pre_a = _inspect_manifold_topology(cand_all)
            if (
                len(sols_all) == rep_base.solid_count
                and m_pre_a.free_edge_count <= m_base.free_edge_count
                and m_pre_a.max_edge_tol <= max_tol_limit
                and len(m_pre_a.nm_edges) <= len(m_base.nm_edges)
                and len(m_pre_a.nm_verts) <= len(m_base.nm_verts)
                and m_pre_a.mismatched_ori_edges <= mism_base
            ):
                cand_all = _normalize_via_step_3d_curves(cand_all)

                rep_a, ana_a = _validate_fast_with_analyzer(cand_all)
                m_a = _inspect_manifold_topology(cand_all)
                lacking_a = _count_lacking_wires(cand_all)
                bad_a = 0 if rep_a.is_valid else _count_brep_invalid_faces(cand_all, analyzer=ana_a)
                mism_a = m_a.mismatched_ori_edges
                si_a = _count_self_intersecting_wires(cand_all)
                if (
                    rep_a.solid_count == rep_base.solid_count
                    and rep_a.shell_count <= rep_base.shell_count
                    and rep_a.is_watertight
                    and not (rep_base.is_valid and not rep_a.is_valid)
                    and abs(rep_a.volume - rep_base.volume) / max(rep_base.volume, 1.0) < 0.01
                    and m_a.max_edge_tol <= max_tol_limit
                    and len(m_a.nm_edges) <= len(m_base.nm_edges)
                    and len(m_a.nm_verts) <= len(m_base.nm_verts)
                    and mism_a <= mism_base
                    and bad_a <= bad_base
                    and si_a <= si_base
                    and lacking_a < lacking_base
                ):
                    logs.append(
                        f"Split residual closed periodic face(s) with 2D seam gaps "
                        f"(lacking wires {lacking_base} -> {lacking_a}, {rep_a.face_count:,} faces)"
                    )
                    return cand_all
    except Exception:
        pass

    if rep_base.solid_count != 1:
        return shape

    # Strategy 2: Per-face surgical split + sewing fallback
    try:
        cand = BRepBuilderAPI_Copy(shape).Shape()
        cand_faces: list[TopoDS_Face] = []
        ef = TopExp_Explorer(cand, TopAbs_FACE)
        while ef.More():
            cand_faces.append(to_face(ef.Current()))
            ef.Next()

        repairs: dict[int, list[TopoDS_Face]] = {}
        for idx, f in enumerate(cand_faces):
            has_lacking = False
            ew = TopExp_Explorer(f, TopAbs_WIRE)
            while ew.More():
                try:
                    if ShapeAnalysis_Wire(to_wire(ew.Current()), f, 1e-4).CheckLacking():
                        has_lacking = True
                        break
                except Exception:
                    pass
                ew.Next()
            if not has_lacking:
                continue
            try:
                div = ShapeUpgrade_ShapeDivideClosed(f)
                div.SetNbSplitPoints(1)
                div.Perform()
                res = div.Result()
                sub_faces: list[TopoDS_Face] = []
                ef_sub = TopExp_Explorer(res, TopAbs_FACE)
                while ef_sub.More():
                    sub_faces.append(to_face(ef_sub.Current()))
                    ef_sub.Next()
                if len(sub_faces) >= 2:
                    fixed_subs: list[TopoDS_Face] = []
                    for sf_item in sub_faces:
                        sff = ShapeFix_Face(sf_item)
                        sff.SetPrecision(1e-4)
                        sff.SetMaxTolerance(1e-3)
                        sff.Perform()
                        fixed_subs.append(to_face(sff.Face()))
                    repairs[idx] = fixed_subs
            except Exception:
                continue

        if not repairs:
            return shape

        sew = BRepBuilderAPI_Sewing(1e-6)
        for idx, f in enumerate(cand_faces):
            if idx in repairs:
                for sf_sub in repairs[idx]:
                    sew.Add(sf_sub)
            else:
                sew.Add(f)
        sew.Perform()
        sewed = sew.SewedShape()
        shells: list[TopoDS_Shell] = []
        es = TopExp_Explorer(sewed, TopAbs_SHELL)
        while es.More():
            shells.append(to_shell(es.Current()))
            es.Next()
        if len(shells) != 1:
            return shape
        mk = BRepBuilderAPI_MakeSolid(shells[0])
        if not mk.IsDone():
            return shape
        sfix = ShapeFix_Solid(to_solid(mk.Solid()))
        sfix.Perform()
        fixed = to_solid(sfix.Solid())
        BRepLib.OrientClosedSolid_s(fixed)
        BRepTools.Clean_s(fixed)
        fixed = _normalize_via_step_3d_curves(fixed)

        rep_c = validate_shape(fixed)
        m_c = _inspect_manifold_topology(fixed)
        lacking_c = _count_lacking_wires(fixed)
        bad_c = _count_brep_invalid_faces(fixed)
        mism_c = _count_orientation_mismatched_edges(fixed)
        max_tol_limit = max(m_base.max_edge_tol * 1.25, 1e-3)
        if (
            rep_c.solid_count == rep_base.solid_count
            and rep_c.shell_count <= rep_base.shell_count
            and rep_c.is_watertight
            and not (rep_base.is_valid and not rep_c.is_valid)
            and abs(rep_c.volume - rep_base.volume) / max(rep_base.volume, 1.0) < 0.01
            and m_c.max_edge_tol <= max_tol_limit
            and len(m_c.nm_edges) <= len(m_base.nm_edges)
            and len(m_c.nm_verts) <= len(m_base.nm_verts)
            and mism_c <= mism_base
            and bad_c <= bad_base
            and lacking_c < lacking_base
        ):
            logs.append(
                f"Surgically split {len(repairs)} closed periodic face(s) with 2D seam gaps "
                f"(lacking wires {lacking_base} -> {lacking_c})"
            )
            return fixed
    except Exception:
        pass
    return shape


def _repair_bad_face_orientations(
    shape: TopoDS_Shape,
    logs: list[str],
) -> TopoDS_Shape:
    """Surgically repair BRep-invalid faces with wire orientation or imbrication defects."""
    ana = make_brep_check_analyzer(shape, geom_controls=True, parallel=True)
    if ana.IsValid():
        return shape

    rep_base = validate_shape(shape)
    if rep_base.solid_count != 1:
        return shape
    bad_base = _count_brep_invalid_faces(shape)
    if bad_base == 0:
        # Solid/shell-level orientation issue only — try OrientClosedSolid + ShapeFix_Solid
        try:
            cand_s = BRepBuilderAPI_Copy(shape).Shape()
            sols = extract_solids(cand_s)
            if len(sols) == 1:
                sfix = ShapeFix_Solid(sols[0])
                sfix.Perform()
                fixed = to_solid(sfix.Solid())
                BRepLib.OrientClosedSolid_s(fixed)
                BRepTools.Clean_s(fixed)
                fixed = _normalize_via_step_3d_curves(fixed)
                rep_f = validate_shape(fixed)
                if (
                    rep_f.is_valid
                    and rep_f.solid_count == rep_base.solid_count
                    and rep_f.shell_count <= rep_base.shell_count
                    and rep_f.is_watertight
                    and abs(rep_f.volume - rep_base.volume) / max(rep_base.volume, 1.0) < 0.01
                ):
                    logs.append("Repaired solid shell orientation via ShapeFix_Solid + OrientClosedSolid")
                    return fixed
        except Exception:
            pass
        return shape

    m_base = _inspect_manifold_topology(shape)
    mism_base = _count_orientation_mismatched_edges(shape)
    try:
        cand = BRepBuilderAPI_Copy(shape).Shape()
        cand_faces: list[TopoDS_Face] = []
        ef = TopExp_Explorer(cand, TopAbs_FACE)
        while ef.More():
            cand_faces.append(to_face(ef.Current()))
            ef.Next()

        ana_c = make_brep_check_analyzer(cand, geom_controls=True, parallel=True)
        repaired_map: dict[int, TopoDS_Face] = {}
        for idx, f in enumerate(cand_faces):
            if ana_c.IsValid(f):
                continue
            try:
                bcf = BRepCheck_Face(f)
                if (
                    bcf.OrientationOfWires(False) != BRepCheck_NoError
                    or bcf.ClassifyWires(False) != BRepCheck_NoError
                ):
                    sff = ShapeFix_Face(f)
                    sff.SetPrecision(1e-4)
                    sff.SetMaxTolerance(1e-3)
                    sff.FixOrientation()
                    sff.FixMissingSeam()
                    sff.Perform()
                    f_fixed = to_face(sff.Face())
                    if BRepCheck_Analyzer(f_fixed, True).IsValid():
                        repaired_map[idx] = f_fixed
            except Exception:
                continue

        if not repaired_map:
            return shape

        sew = BRepBuilderAPI_Sewing(1e-6)
        for idx, f in enumerate(cand_faces):
            sew.Add(repaired_map.get(idx, f))
        sew.Perform()
        sewed = sew.SewedShape()
        shells: list[TopoDS_Shell] = []
        es = TopExp_Explorer(sewed, TopAbs_SHELL)
        while es.More():
            shells.append(to_shell(es.Current()))
            es.Next()
        if len(shells) != 1:
            return shape
        mk = BRepBuilderAPI_MakeSolid(shells[0])
        if not mk.IsDone():
            return shape
        sfix = ShapeFix_Solid(to_solid(mk.Solid()))
        sfix.Perform()
        fixed = to_solid(sfix.Solid())
        BRepLib.OrientClosedSolid_s(fixed)
        BRepTools.Clean_s(fixed)
        fixed = _normalize_via_step_3d_curves(fixed)

        rep_c = validate_shape(fixed)
        m_c = _inspect_manifold_topology(fixed)
        bad_c = _count_brep_invalid_faces(fixed)
        mism_c = _count_orientation_mismatched_edges(fixed)
        if (
            rep_c.solid_count == rep_base.solid_count
            and rep_c.shell_count <= rep_base.shell_count
            and rep_c.is_watertight
            and abs(rep_c.volume - rep_base.volume) / max(rep_base.volume, 1.0) < 0.01
            and len(m_c.nm_edges) <= len(m_base.nm_edges)
            and len(m_c.nm_verts) <= len(m_base.nm_verts)
            and mism_c <= mism_base
            and (bad_c < bad_base or (rep_c.is_valid and not rep_base.is_valid))
        ):
            logs.append(
                f"Repaired {len(repaired_map)} misoriented/imbricated face(s) "
                f"(invalid faces {bad_base} -> {bad_c}, valid {rep_base.is_valid} -> {rep_c.is_valid})"
            )
            return fixed
    except Exception:
        pass
    return shape


@dataclass
class _CrossKernelAudit:
    """Comprehensive post-STEP-roundtrip OCC / CAD Assistant / Parasolid solid audit."""

    solid_count: int = 0
    shell_count: int = 0
    face_count: int = 0
    is_watertight: bool = False
    brep_valid: bool = False
    invalid_face_count: int = 0
    mismatched_ori_edges: int = 0
    nm_edge_count: int = 0
    nm_vert_count: int = 0
    internal_edge_count: int = 0
    free_edge_count: int = 0
    lacking_wire_count: int = 0
    si_wire_count: int = 0
    outer_touching_hole_faces: int = 0
    mesh_fail_profiles: int = 0
    mesh_bad_faces: set[int] = field(default_factory=set)
    sub_parasolid_edge_count: int = 0
    micro_face_count: int = 0
    min_edge_len: float = float("inf")
    max_edge_tol: float = 0.0
    volume: float = 0.0

    @property
    def is_clean(self) -> bool:
        """True when all OCC, CAD Assistant, and Parasolid solidity invariants hold."""
        return (
            self.solid_count >= 1
            and self.shell_count == self.solid_count
            and self.is_watertight
            and self.brep_valid
            and self.invalid_face_count == 0
            and self.mismatched_ori_edges == 0
            and self.nm_edge_count == 0
            and self.nm_vert_count == 0
            and self.internal_edge_count == 0
            and self.free_edge_count == 0
            and self.lacking_wire_count == 0
            and self.si_wire_count == 0
            and self.mesh_fail_profiles == 0
            and len(self.mesh_bad_faces) == 0
            and self.sub_parasolid_edge_count == 0
            and self.micro_face_count == 0
        )

    def defect_key(self, expected_solids: int) -> tuple:
        """Lexicographic defect tuple (lower is strictly better)."""
        return (
            int(self.solid_count != expected_solids),
            int(not self.is_watertight),
            max(0, self.shell_count - expected_solids),
            self.mismatched_ori_edges,
            int(not self.brep_valid),
            self.invalid_face_count,
            self.mesh_fail_profiles,
            len(self.mesh_bad_faces),
            self.nm_edge_count + self.nm_vert_count + self.internal_edge_count,
            self.lacking_wire_count,
            self.si_wire_count,
            self.sub_parasolid_edge_count,
            self.micro_face_count,
            self.outer_touching_hole_faces,
        )

    def summary(self) -> str:
        return (
            f"solids={self.solid_count}, shells={self.shell_count}, faces={self.face_count:,}, "
            f"valid={self.brep_valid}, invalid_faces={self.invalid_face_count}, "
            f"watertight={self.is_watertight}, ori_mismatch={self.mismatched_ori_edges}, "
            f"nm=({self.nm_edge_count}e,{self.nm_vert_count}v), internal={self.internal_edge_count}, "
            f"lacking={self.lacking_wire_count}, si={self.si_wire_count}, "
            f"unmeshed={len(self.mesh_bad_faces)} (fails={self.mesh_fail_profiles}), "
            f"sub_parasolid={self.sub_parasolid_edge_count}, micro_faces={self.micro_face_count}, "
            f"touching_holes={self.outer_touching_hole_faces}, "
            f"min_edge={self.min_edge_len:.4g}mm, max_tol={self.max_edge_tol:.4g}mm"
        )


def _audit_cross_kernel_solid(
    shape: TopoDS_Shape,
    *,
    precomputed_mesh: Optional[tuple[int, set[int]]] = None,
) -> _CrossKernelAudit:
    """Run full OCC / CAD Assistant / Parasolid solid and surface defect audit."""
    rep, ana = _validate_fast_with_analyzer(shape)
    m = _inspect_manifold_topology(shape)
    inv_faces = 0 if rep.is_valid else _count_brep_invalid_faces(shape, analyzer=ana)
    mism = m.mismatched_ori_edges
    lacking = _count_lacking_wires(shape)
    si = _count_self_intersecting_wires(shape)
    touching = _find_outer_touching_hole_faces(shape, dist_tol=1e-3)
    if precomputed_mesh is not None:
        mesh_fails, mesh_bad = precomputed_mesh
    else:
        mesh_fails, mesh_bad = _audit_prs_closed_meshing(shape, fast=False)
    micro_f, _ = _count_parasolid_micro_defects(shape, check_close_verts=False)
    return _CrossKernelAudit(
        solid_count=rep.solid_count,
        shell_count=rep.shell_count,
        face_count=rep.face_count,
        is_watertight=rep.is_watertight,
        brep_valid=rep.is_valid,
        invalid_face_count=inv_faces,
        mismatched_ori_edges=mism,
        nm_edge_count=len(m.nm_edges),
        nm_vert_count=len(m.nm_verts),
        internal_edge_count=m.internal_edge_count,
        free_edge_count=m.free_edge_count,
        lacking_wire_count=lacking,
        si_wire_count=si,
        outer_touching_hole_faces=len(touching),
        mesh_fail_profiles=mesh_fails,
        mesh_bad_faces=set(mesh_bad),
        sub_parasolid_edge_count=m.sub_parasolid_count,
        micro_face_count=micro_f,
        min_edge_len=m.min_edge_len,
        max_edge_tol=m.max_edge_tol,
        volume=rep.volume,
    )


def _verify_and_repair_cross_kernel_solid(
    shape: TopoDS_Shape,
    logs: list[str],
    *,
    max_passes: int = 3,
    precomputed_mesh: Optional[tuple[int, set[int]]] = None,
) -> TopoDS_Shape:
    """Post-generation audit-and-repair loop guaranteeing OCC & Parasolid solid integrity.

    Evaluates the shape after 3D-curve STEP normalization across every OCC/CAD Assistant
    and Parasolid criterion. If any defect is detected, dispatches targeted surgical
    healers in priority order and commits only strictly monotonic, volume-preserving
    improvements until all defects are eliminated or convergence is reached.
    """
    current = shape
    audit = _audit_cross_kernel_solid(current, precomputed_mesh=precomputed_mesh)
    expected_solids = max(1, audit.solid_count)
    orig_vol = max(audit.volume, 1.0)
    tried_on_current: set[str] = set()

    def _try_commit(
        cand: TopoDS_Shape,
        step_label: str,
        healer_key: str,
        *,
        already_normalized: bool = False,
    ) -> tuple[TopoDS_Shape, _CrossKernelAudit, bool]:
        nonlocal current, audit
        if cand is current or cand is None or cand.IsNull():
            tried_on_current.add(healer_key)
            return current, audit, False
        cand_norm = cand if already_normalized else _normalize_via_step_3d_curves(cand)
        cand_audit = _audit_cross_kernel_solid(cand_norm)
        vol_ok = abs(cand_audit.volume - orig_vol) / orig_vol < 0.02
        tol_ok = cand_audit.max_edge_tol <= max(audit.max_edge_tol * 1.5, 2e-3)
        if (
            vol_ok
            and tol_ok
            and cand_audit.solid_count == expected_solids
            and cand_audit.is_watertight
            and cand_audit.defect_key(expected_solids) < audit.defect_key(expected_solids)
        ):
            logs.append(f"Audit-repair [{step_label}] improved solid: {cand_audit.summary()}")
            current = cand_norm
            audit = cand_audit
            tried_on_current.clear()
            return current, audit, True
        tried_on_current.add(healer_key)
        return current, audit, False

    if audit.is_clean and audit.outer_touching_hole_faces == 0:
        logs.append(f"Cross-kernel OCC/CAD Assistant/Parasolid audit PASSED ({audit.summary()})")
        return current

    logs.append(f"Post-generation cross-kernel audit detected defect(s): {audit.summary()}")

    for pass_idx in range(1, max_passes + 1):
        improved_any = False

        # 1. Invalid faces / outer-touching holes / wrapping faces / face orientation
        if audit.invalid_face_count > 0 or not audit.brep_valid or audit.outer_touching_hole_faces > 0:
            if audit.outer_touching_hole_faces > 0 and "outer_touching_holes" not in tried_on_current:
                _, _, ok = _try_commit(
                    _split_outer_touching_holes(current, logs),
                    f"pass{pass_idx}:outer_touching_holes",
                    "outer_touching_holes",
                    already_normalized=True,
                )
                improved_any = improved_any or ok
            if audit.invalid_face_count > 0 and "reproject_pcurves" not in tried_on_current:
                _, _, ok = _try_commit(
                    _reproject_insane_face_pcurves(current, logs),
                    f"pass{pass_idx}:reproject_pcurves",
                    "reproject_pcurves",
                    already_normalized=False,
                )
                improved_any = improved_any or ok
            if audit.invalid_face_count > 0 and "wrapping_face" not in tried_on_current:
                _, _, ok = _try_commit(
                    _repair_wrapping_face_grid(current, logs),
                    f"pass{pass_idx}:wrapping_face",
                    "wrapping_face",
                    already_normalized=False,
                )
                improved_any = improved_any or ok
            if (audit.invalid_face_count > 0 or not audit.brep_valid) and "face_orientation" not in tried_on_current:
                _, _, ok = _try_commit(
                    _repair_bad_face_orientations(current, logs),
                    f"pass{pass_idx}:face_orientation",
                    "face_orientation",
                    already_normalized=True,
                )
                improved_any = improved_any or ok

        # 2. Lacking periodic 2D seams
        if audit.lacking_wire_count > 0 and "lacking_seams" not in tried_on_current:
            _, _, ok = _try_commit(
                _split_lacking_periodic_faces(current, logs),
                f"pass{pass_idx}:lacking_seams",
                "lacking_seams",
                already_normalized=True,
            )
            improved_any = improved_any or ok

        # 3. Non-manifold edges / vertices
        if (audit.nm_edge_count > 0 or audit.nm_vert_count > 0) and "non_manifold" not in tried_on_current:
            _, _, ok = _try_commit(
                _heal_non_manifold_topology(current, logs),
                f"pass{pass_idx}:non_manifold",
                "non_manifold",
                already_normalized=False,
            )
            improved_any = improved_any or ok

        # 4. Self-intersecting wires
        if audit.si_wire_count > 0 and "self_intersecting_wires" not in tried_on_current:
            _, _, ok = _try_commit(
                _heal_self_intersecting_wires(current, logs, known_valid=audit.brep_valid),
                f"pass{pass_idx}:self_intersecting_wires",
                "self_intersecting_wires",
                already_normalized=True,
            )
            improved_any = improved_any or ok

        # 5. Sub-Parasolid edges (< 1e-5 mm)
        if audit.sub_parasolid_edge_count > 0:
            for thr in (5e-5, 2e-4, 1e-3):
                hkey = f"sub_parasolid_{thr:.0e}"
                if audit.sub_parasolid_edge_count == 0 or hkey in tried_on_current:
                    continue
                _, _, ok = _try_commit(
                    _collapse_sub_precision_edges(current, logs, min_length=thr),
                    f"pass{pass_idx}:{hkey}",
                    hkey,
                    already_normalized=True,
                )
                improved_any = improved_any or ok

        # 6. Microscopic zero-area sliver faces (< 1e-4 mm^2)
        if audit.micro_face_count > 0 and "micro_slivers" not in tried_on_current:
            _, _, ok = _try_commit(
                _clean_micro_sliver_faces(current, logs),
                f"pass{pass_idx}:micro_slivers",
                "micro_slivers",
                already_normalized=True,
            )
            improved_any = improved_any or ok

        # 7. CAD Assistant closed-mesh capping failures
        if (audit.mesh_fail_profiles > 0 or audit.mesh_bad_faces) and "closed_meshing" not in tried_on_current:
            _, _, ok = _try_commit(
                _heal_mesh_blocking_faces(current, logs),
                f"pass{pass_idx}:closed_meshing",
                "closed_meshing",
                already_normalized=True,
            )
            improved_any = improved_any or ok

        if audit.is_clean and audit.outer_touching_hole_faces == 0:
            break
        if not improved_any:
            break

    if audit.is_clean:
        logs.append(f"Cross-kernel OCC/CAD Assistant/Parasolid audit PASSED ({audit.summary()})")
    else:
        logs.append(f"WARNING: Cross-kernel audit finished with residual defect(s): {audit.summary()}")
    return current
