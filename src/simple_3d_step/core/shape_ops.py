"""Shared OpenCASCADE B-Rep geometric queries, topology counting, and vector helpers.

Centralizes low-level OCCT operations previously duplicated across ``step_io``,
``validator``, ``solidifier``, ``pcb_simplifier``, ``idf_parser``, and ``visibility``.
"""

from __future__ import annotations

from typing import Optional

import numpy as np
from OCP.Bnd import Bnd_Box
from OCP.BRep import BRep_Tool
from OCP.BRepBndLib import BRepBndLib
from OCP.BRepGProp import BRepGProp
from OCP.BRepPrimAPI import BRepPrimAPI_MakeBox, BRepPrimAPI_MakeCylinder
from OCP.BRepTools import BRepTools
from OCP.gp import gp_Ax2, gp_Dir, gp_Pnt
from OCP.GProp import GProp_GProps
from OCP.TopAbs import (
    TopAbs_EDGE,
    TopAbs_FACE,
    TopAbs_SHELL,
    TopAbs_SOLID,
    TopAbs_WIRE,
)
from OCP.TopExp import TopExp, TopExp_Explorer
from OCP.TopoDS import TopoDS_Face, TopoDS_Shape, TopoDS_Solid, TopoDS_Wire

from simple_3d_step.core.occt_compat import (
    ShapeIndexedMap,
    to_edge,
    to_shell,
    to_solid,
    to_wire,
)


def shape_bbox(shape: TopoDS_Shape) -> tuple[np.ndarray, np.ndarray]:
    """Compute axis-aligned bounding box ``(bbox_min, bbox_max)`` of a ``TopoDS_Shape``."""
    box = Bnd_Box()
    BRepBndLib.Add_s(shape, box, False)
    if box.IsVoid():
        return np.zeros(3, dtype=np.float64), np.zeros(3, dtype=np.float64)
    pmin = box.CornerMin()
    pmax = box.CornerMax()
    return (
        np.array([pmin.X(), pmin.Y(), pmin.Z()], dtype=np.float64),
        np.array([pmax.X(), pmax.Y(), pmax.Z()], dtype=np.float64),
    )


def shape_signed_volume(shape: TopoDS_Shape) -> float:
    """Return signed volume of ``shape`` via ``BRepGProp``."""
    props = GProp_GProps()
    BRepGProp.VolumeProperties_s(shape, props)
    return float(props.Mass())


def shape_volume(shape: TopoDS_Shape) -> float:
    """Return non-negative volume magnitude of ``shape``."""
    return abs(shape_signed_volume(shape))


def shape_surface_area(shape: TopoDS_Shape) -> float:
    """Return non-negative surface area of ``shape`` via ``BRepGProp``."""
    props = GProp_GProps()
    BRepGProp.SurfaceProperties_s(shape, props)
    return abs(float(props.Mass()))


def count_subshapes(shape: TopoDS_Shape, shape_type) -> int:
    """Count topological sub-shapes of ``shape_type`` inside ``shape``."""
    cnt = 0
    exp = TopExp_Explorer(shape, shape_type)
    while exp.More():
        cnt += 1
        exp.Next()
    return cnt


def count_unique_subshapes(shape: TopoDS_Shape, shape_type) -> int:
    """Count unique topological sub-shapes of ``shape_type`` via ``TopExp.MapShapes_s``."""
    smap = ShapeIndexedMap()
    TopExp.MapShapes_s(shape, shape_type, smap)
    return smap.Extent()


def compute_shape_props(shape: TopoDS_Shape) -> tuple[float, float, int]:
    """Return ``(volume, surface_area, face_count)`` for ``shape``."""
    return (
        shape_volume(shape),
        shape_surface_area(shape),
        count_subshapes(shape, TopAbs_FACE),
    )


def extract_solids(shape: TopoDS_Shape) -> list[TopoDS_Solid]:
    """Extract all ``TopoDS_Solid`` sub-shapes from ``shape``."""
    solids: list[TopoDS_Solid] = []
    exp = TopExp_Explorer(shape, TopAbs_SOLID)
    while exp.More():
        solids.append(to_solid(exp.Current()))
        exp.Next()
    return solids


def extract_solids_and_free_shells(shape: TopoDS_Shape) -> list[TopoDS_Shape]:
    """Extract individual solids and any free shells not belonging to a solid."""
    items: list[TopoDS_Shape] = []
    exp_solid = TopExp_Explorer(shape, TopAbs_SOLID)
    while exp_solid.More():
        items.append(to_solid(exp_solid.Current()))
        exp_solid.Next()

    exp_shell = TopExp_Explorer(shape, TopAbs_SHELL, TopAbs_SOLID)
    while exp_shell.More():
        items.append(to_shell(exp_shell.Current()))
        exp_shell.Next()
    return items


def count_shells(shape: TopoDS_Shape) -> int:
    """Return total ``TopoDS_Shell`` count inside ``shape``."""
    return count_subshapes(shape, TopAbs_SHELL)


def min_non_degenerated_edge_length(shape: TopoDS_Shape) -> float:
    """Return the shortest positive non-degenerated edge length in ``shape`` (deduplicated).

    Uses ``TopExp.MapShapes_s`` so shared manifold edges are integrated once instead of twice,
    and skips exact curve integration whenever the straight-line chord distance between edge
    endpoints (a strict mathematical lower bound on arc length) is already ``>= min_len``.
    Returns ``float('inf')`` when no positive-length non-degenerated edge exists.
    """
    emap = ShapeIndexedMap()
    TopExp.MapShapes_s(shape, TopAbs_EDGE, emap)
    min_len = float("inf")
    lp = GProp_GProps()
    pnt_fn = BRep_Tool.Pnt_s
    degen_fn = BRep_Tool.Degenerated_s
    first_v = TopExp.FirstVertex_s
    last_v = TopExp.LastVertex_s
    lin_props = BRepGProp.LinearProperties_s
    for idx in range(1, emap.Extent() + 1):
        ed = to_edge(emap.FindKey(idx))
        if degen_fn(ed):
            continue
        if min_len < float("inf"):
            v1 = first_v(ed, False)
            v2 = last_v(ed, False)
            if not v1.IsNull() and not v2.IsNull():
                chord = pnt_fn(v1).Distance(pnt_fn(v2))
                if chord >= min_len:
                    continue
        lin_props(ed, lp)
        elen = abs(float(lp.Mass()))
        if 0.0 < elen < min_len:
            min_len = elen
    return min_len


def face_outer_wire_fast(face: TopoDS_Face) -> Optional[TopoDS_Wire]:
    """Return a face's outer wire, avoiding expensive UV-bounds checks on single-wire faces."""
    ew = TopExp_Explorer(face, TopAbs_WIRE)
    if not ew.More():
        return None
    first = to_wire(ew.Current())
    ew.Next()
    if not ew.More():
        return first
    return BRepTools.OuterWire_s(face)


def orthonormal_basis(axis: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    """Return two unit vectors ``(u, v)`` forming a right-handed basis with unit ``axis``."""
    up = np.array([0.0, 0.0, 1.0]) if abs(float(axis[2])) < 0.9 else np.array([1.0, 0.0, 0.0])
    u = np.cross(up, axis)
    u /= max(float(np.linalg.norm(u)), 1e-12)
    v = np.cross(axis, u)
    v /= max(float(np.linalg.norm(v)), 1e-12)
    return u, v


_BOX_PROTO_CACHE: dict[tuple[float, float, float], TopoDS_Shape] = {}
_CYL_PROTO_CACHE: dict[tuple[float, float], TopoDS_Shape] = {}
_MAX_PRIM_PROTO_CACHE = 4096


def cached_centered_box_proto(w: float, d: float, h: float) -> TopoDS_Shape:
    """Return a canonical box solid spanning ``[-w/2, w/2] x [-d/2, d/2] x [0, h]`` (cached)."""
    key = (round(float(w), 5), round(float(d), 5), round(float(h), 5))
    proto = _BOX_PROTO_CACHE.get(key)
    if proto is None:
        if len(_BOX_PROTO_CACHE) >= _MAX_PRIM_PROTO_CACHE:
            _BOX_PROTO_CACHE.clear()
        pw, pd, ph = key
        proto = BRepPrimAPI_MakeBox(gp_Pnt(-0.5 * pw, -0.5 * pd, 0.0), pw, pd, ph).Shape()
        _BOX_PROTO_CACHE[key] = proto
    return proto


def cached_vertical_cylinder_proto(radius: float, height: float) -> TopoDS_Shape:
    """Return a canonical vertical cylinder solid at origin along ``+Z`` (cached)."""
    key = (round(float(radius), 5), round(float(height), 5))
    proto = _CYL_PROTO_CACHE.get(key)
    if proto is None:
        if len(_CYL_PROTO_CACHE) >= _MAX_PRIM_PROTO_CACHE:
            _CYL_PROTO_CACHE.clear()
        pr, ph = key
        proto = BRepPrimAPI_MakeCylinder(
            gp_Ax2(gp_Pnt(0.0, 0.0, 0.0), gp_Dir(0.0, 0.0, 1.0)),
            pr,
            ph,
        ).Shape()
        _CYL_PROTO_CACHE[key] = proto
    return proto
