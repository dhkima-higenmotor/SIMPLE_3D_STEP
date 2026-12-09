"""Geometric analyzers, board/heatsink classifiers, color helpers, and spatial clustering for PCB Mode."""

from __future__ import annotations

import math
import re
from typing import Any, Optional

import numpy as np
from OCP.BRep import BRep_Tool
from OCP.BRepAdaptor import BRepAdaptor_Curve, BRepAdaptor_Surface
from OCP.BRepAlgoAPI import BRepAlgoAPI_Fuse
from OCP.BRepBuilderAPI import BRepBuilderAPI_Transform
from OCP.BRepGProp import BRepGProp, BRepGProp_Face
from OCP.BRepPrimAPI import BRepPrimAPI_MakeBox
from OCP.GeomAbs import (
    GeomAbs_BSplineSurface,
    GeomAbs_Cone,
    GeomAbs_Cylinder,
    GeomAbs_Plane,
    GeomAbs_Sphere,
)
from OCP.gp import gp_Ax1, gp_Dir, gp_Pnt, gp_Trsf, gp_Vec
from OCP.GProp import GProp_GProps
from OCP.ShapeUpgrade import ShapeUpgrade_UnifySameDomain
from OCP.TopAbs import TopAbs_EDGE, TopAbs_FACE, TopAbs_SOLID, TopAbs_VERTEX
from OCP.TopExp import TopExp, TopExp_Explorer
from OCP.TopoDS import TopoDS_Shape
from scipy.spatial import ConvexHull

from simple_3d_step.core.occt_compat import (
    ShapeIndexedMap,
    ShapeList,
    to_edge,
    to_face,
    to_vertex,
)
from simple_3d_step.core.shape_ops import (
    count_subshapes as _count_subshapes,
    shape_bbox as _shape_bbox,
    shape_volume as _shape_volume,
)
from simple_3d_step.models import PcbComponentGroup, PcbSubBody, RGBColor


_BOARD_NAME_RE = re.compile(
    r"(?:^|[^A-Za-z])(PCB\w*|BOARD\w*|SUBSTRATE|FR4|MAINBOARD\w*|SUBBOARD\w*|DAUGHTER\w*|PWB\w*)",
    re.IGNORECASE,
)
_HEATSINK_NAME_RE = re.compile(
    r"(?:^|[^A-Za-z])(HEAT[\s_-]?SINK|HEATSINK|COOLER|RADIATOR|THERMAL[\s_-]?(?:PAD|PLATE|BLOCK|SPREADER)?|"
    r"HEAT[\s_-]?(?:SPREADER|PLATE)|COLD[\s_-]?PLATE|FIN[\s_-]?BLOCK|BRK[\s_-])"
    r"|(?:^|[^A-Za-z0-9])(HS|HT)\d+(?:[^A-Za-z0-9]|$)",
    re.IGNORECASE,
)
_BOARD_ARTWORK_NAME_RE = re.compile(
    r"(?:^|[^A-Za-z0-9])(PAD|PADS|VIA|VIAS|COPPER|TRACE|TRACES|TRACK|TRACKS|"
    r"SILK|SILKSCREEN|SOLDER|SOLDERMASK|MASK|PASTE|PASTEMASK|POUR|PLANE|"
    r"ARTWORK|LEGEND|ETCH|FOIL|PLATING)(?:$|[^A-Za-z0-9])",
    re.IGNORECASE,
)
_ELECTRONIC_REFDES_RE = re.compile(
    r"^(U|IC|Q|J|CN|CON|P|R|C|L|D|Y|X|SW|K|T|F|FB|TP|LED|JP|BH|RT|RV|ZD|TVS|FL)\d+",
    re.IGNORECASE,
)
_DEFAULT_BODY_COLOR: RGBColor = (0.18, 0.18, 0.20)
_DEFAULT_BOARD_COLOR: RGBColor = (0.0, 0.30, 0.10)


# ---------------------------------------------------------------------------
# Point Collection, 2D OBB, Local Box & Boolean Fuse Helpers
# ---------------------------------------------------------------------------

def _collect_shape_points(shape: TopoDS_Shape, max_points: int = 0) -> np.ndarray:
    """Collect ALL unique 3D vertex coordinates (plus curved edge samples) without early truncation.

    Truncating vertices early in topology order causes catastrophic OBB shrinkage on complex
    components such as BGA packages (hundreds of solder balls) or multi-pin connectors.
    """
    vmap = ShapeIndexedMap()
    TopExp.MapShapes_s(shape, TopAbs_VERTEX, vmap)
    n_verts = vmap.Extent()
    pts: list[tuple[float, float, float]] = []
    step = max(1, n_verts // max_points) if (max_points > 0 and n_verts > max_points) else 1
    for i in range(1, n_verts + 1, step):
        p = BRep_Tool.Pnt_s(to_vertex(vmap.FindKey(i)))
        pts.append((float(p.X()), float(p.Y()), float(p.Z())))

    # Also sample curved edges (important for pure cylinders / circles with only 2 seam vertices)
    if len(pts) < 32:
        emap = ShapeIndexedMap()
        TopExp.MapShapes_s(shape, TopAbs_EDGE, emap)
        for i in range(1, emap.Extent() + 1):
            ed = to_edge(emap.FindKey(i))
            if not BRep_Tool.Degenerated_s(ed):
                try:
                    c = BRepAdaptor_Curve(ed)
                    u0, u1 = c.FirstParameter(), c.LastParameter()
                    if math.isfinite(u0) and math.isfinite(u1) and abs(u1 - u0) > 1e-7:
                        for t in (0.25, 0.5, 0.75):
                            p = c.Value(u0 + (u1 - u0) * t)
                            pts.append((float(p.X()), float(p.Y()), float(p.Z())))
                except Exception:
                    pass

    if not pts:
        bmin, bmax = _shape_bbox(shape)
        pts = [
            (bmin[0], bmin[1], bmin[2]),
            (bmax[0], bmin[1], bmin[2]),
            (bmax[0], bmax[1], bmin[2]),
            (bmin[0], bmax[1], bmin[2]),
            (bmin[0], bmin[1], bmax[2]),
            (bmax[0], bmin[1], bmax[2]),
            (bmax[0], bmax[1], bmax[2]),
            (bmin[0], bmax[1], bmax[2]),
        ]
    return np.asarray(pts, dtype=np.float64)


def _dominant_vertical_wall_angle_rad(bodies: list[PcbSubBody]) -> Optional[float]:
    """Return the dominant vertical planar wall orientation (radians in [0, pi/2)) if well-defined."""
    bins: dict[int, float] = {}
    total_area = 0.0
    for b in bodies:
        exp = TopExp_Explorer(b.shape, TopAbs_FACE)
        while exp.More():
            face = to_face(exp.Current())
            try:
                surf = BRepAdaptor_Surface(face, False)
                if surf.GetType() == GeomAbs_Plane:
                    d = surf.Plane().Axis().Direction()
                    if abs(float(d.Z())) < 0.05:
                        props = GProp_GProps()
                        BRepGProp.SurfaceProperties_s(face, props)
                        area = abs(float(props.Mass()))
                        if area > 1e-4:
                            deg = math.degrees(math.atan2(float(d.Y()), float(d.X()))) % 90.0
                            if deg >= 89.5:
                                deg = 0.0
                            key = int(round(deg * 2.0))  # 0.5-deg bins
                            bins[key] = bins.get(key, 0.0) + area
                            total_area += area
            except Exception:
                pass
            exp.Next()

    if total_area < 2.0 or not bins:
        return None
    best_key, best_area = max(bins.items(), key=lambda kv: kv[1])
    # Merge adjacent +-1.0 deg bins around best_key
    cluster_area = 0.0
    weighted_deg = 0.0
    for k, a in bins.items():
        diff = abs(k - best_key)
        diff = min(diff, 180 - diff)
        if diff <= 2:
            # Handle wrap-around near 0 / 90 deg cleanly
            d_deg = k * 0.5
            if best_key <= 2 and k >= 178:
                d_deg -= 90.0
            elif best_key >= 178 and k <= 2:
                d_deg += 90.0
            cluster_area += a
            weighted_deg += d_deg * a
    if cluster_area < 0.50 * total_area or cluster_area < 2.0:
        return None
    ang_deg = (weighted_deg / cluster_area) % 90.0
    if ang_deg < 0.5 or ang_deg > 89.5:
        ang_deg = 0.0
    return math.radians(ang_deg)


def _min_area_rect_2d(
    points_xy: np.ndarray,
    preferred_angle_rad: Optional[float] = None,
) -> tuple[float, float, float, float, float]:
    """Compute exact 2D minimum-area oriented bounding box (cx, cy, w, d, angle_rad)."""
    if len(points_xy) < 3:
        xmin, ymin = float(np.min(points_xy[:, 0])), float(np.min(points_xy[:, 1]))
        xmax, ymax = float(np.max(points_xy[:, 0])), float(np.max(points_xy[:, 1]))
        return (0.5 * (xmin + xmax), 0.5 * (ymin + ymax), max(0.05, xmax - xmin), max(0.05, ymax - ymin), 0.0)

    unique_pts = np.unique(np.round(points_xy, 4), axis=0)
    if len(unique_pts) < 3:
        xmin, ymin = float(np.min(points_xy[:, 0])), float(np.min(points_xy[:, 1]))
        xmax, ymax = float(np.max(points_xy[:, 0])), float(np.max(points_xy[:, 1]))
        return (0.5 * (xmin + xmax), 0.5 * (ymin + ymax), max(0.05, xmax - xmin), max(0.05, ymax - ymin), 0.0)

    try:
        hull = ConvexHull(unique_pts)
        hull_pts = unique_pts[hull.vertices]
    except Exception:
        xmin, ymin = float(np.min(points_xy[:, 0])), float(np.min(points_xy[:, 1]))
        xmax, ymax = float(np.max(points_xy[:, 0])), float(np.max(points_xy[:, 1]))
        return (0.5 * (xmin + xmax), 0.5 * (ymin + ymax), max(0.05, xmax - xmin), max(0.05, ymax - ymin), 0.0)

    edges = np.roll(hull_pts, -1, axis=0) - hull_pts
    angles = list(np.arctan2(edges[:, 1], edges[:, 0]))
    angles.append(0.0)

    def _eval_angle(ang_rad: float) -> tuple[float, tuple[float, float, float, float, float]]:
        a = float(ang_rad) % (0.5 * math.pi)
        c, s = math.cos(a), math.sin(a)
        u = hull_pts[:, 0] * c + hull_pts[:, 1] * s
        v = -hull_pts[:, 0] * s + hull_pts[:, 1] * c
        umin, umax = float(np.min(u)), float(np.max(u))
        vmin, vmax = float(np.min(v)), float(np.max(v))
        w = max(0.05, umax - umin)
        d = max(0.05, vmax - vmin)
        uc, vc = 0.5 * (umin + umax), 0.5 * (vmin + vmax)
        cx = uc * c - vc * s
        cy = uc * s + vc * c
        return w * d, (cx, cy, w, d, a)

    best_area = float("inf")
    best_params = (0.0, 0.0, 1.0, 1.0, 0.0)
    aabb_area = float(
        (np.max(hull_pts[:, 0]) - np.min(hull_pts[:, 0]))
        * (np.max(hull_pts[:, 1]) - np.min(hull_pts[:, 1]))
    )

    for ang in angles:
        area, params = _eval_angle(ang)
        if area < best_area - 1e-7:
            best_area = area
            best_params = params

    if preferred_angle_rad is not None:
        pref_area, pref_params = _eval_angle(preferred_angle_rad)
        if pref_area <= best_area * 1.06:
            best_area = pref_area
            best_params = pref_params

    if aabb_area <= best_area * 1.015:
        xmin, ymin = float(np.min(points_xy[:, 0])), float(np.min(points_xy[:, 1]))
        xmax, ymax = float(np.max(points_xy[:, 0])), float(np.max(points_xy[:, 1]))
        return (0.5 * (xmin + xmax), 0.5 * (ymin + ymax), max(0.05, xmax - xmin), max(0.05, ymax - ymin), 0.0)

    cx, cy, w, d, a = best_params
    deg = math.degrees(a)
    if deg < 1.0 or deg > 89.0:
        xmin, ymin = float(np.min(points_xy[:, 0])), float(np.min(points_xy[:, 1]))
        xmax, ymax = float(np.max(points_xy[:, 0])), float(np.max(points_xy[:, 1]))
        return (0.5 * (xmin + xmax), 0.5 * (ymin + ymax), max(0.05, xmax - xmin), max(0.05, ymax - ymin), 0.0)

    return best_params


def _make_local_box(
    u0: float,
    u1: float,
    v0: float,
    v1: float,
    z0: float,
    z1: float,
    origin_xy: tuple[float, float],
    angle_rad: float,
) -> TopoDS_Shape:
    """Create a watertight OCCT box defined in local (u, v, z) frame and transformed to world."""
    w = max(0.05, u1 - u0)
    d = max(0.05, v1 - v0)
    h = max(0.05, z1 - z0)
    box = BRepPrimAPI_MakeBox(gp_Pnt(u0, v0, z0), w, d, h).Shape()

    trsf_rot = gp_Trsf()
    if abs(angle_rad) > 1e-6:
        trsf_rot.SetRotation(gp_Ax1(gp_Pnt(0.0, 0.0, 0.0), gp_Dir(0.0, 0.0, 1.0)), angle_rad)
    trsf_t = gp_Trsf()
    trsf_t.SetTranslation(gp_Vec(origin_xy[0], origin_xy[1], 0.0))
    trsf_t.Multiply(trsf_rot)
    return BRepBuilderAPI_Transform(box, trsf_t, True).Shape()


def _world_to_local_bbox(
    shape: TopoDS_Shape,
    origin_xy: tuple[float, float],
    angle_rad: float,
) -> tuple[float, float, float, float, float, float]:
    """Compute tight (u0, u1, v0, v1, z0, z1) bounds of a shape in a local XY-rotated frame."""
    if abs(angle_rad) < 1e-6:
        bmin, bmax = _shape_bbox(shape)
        return (
            float(bmin[0]) - origin_xy[0],
            float(bmax[0]) - origin_xy[0],
            float(bmin[1]) - origin_xy[1],
            float(bmax[1]) - origin_xy[1],
            float(bmin[2]),
            float(bmax[2]),
        )
    pts = _collect_shape_points(shape)
    dx = pts[:, 0] - origin_xy[0]
    dy = pts[:, 1] - origin_xy[1]
    c, s = math.cos(angle_rad), math.sin(angle_rad)
    u = dx * c + dy * s
    v = -dx * s + dy * c
    z = pts[:, 2]
    return (
        float(np.min(u)),
        float(np.max(u)),
        float(np.min(v)),
        float(np.max(v)),
        float(np.min(z)),
        float(np.max(z)),
    )


def _fuse_primitives_to_single_solid(
    shapes: list[TopoDS_Shape],
    fuzzy_values: tuple[float, ...] = (0.0, 1e-3, 5e-3),
) -> Optional[TopoDS_Shape]:
    """Fuse a list of touching/overlapping solids into 1 clean unified solid."""
    if not shapes:
        return None
    if len(shapes) == 1:
        return shapes[0]

    for fuzzy in fuzzy_values:
        try:
            fuse = BRepAlgoAPI_Fuse()
            fuse.SetRunParallel(True)
            fuse.SetNonDestructive(True)
            if fuzzy > 0.0:
                fuse.SetFuzzyValue(fuzzy)
            arg_list = ShapeList()
            arg_list.Append(shapes[0])
            tool_list = ShapeList()
            for sh in shapes[1:]:
                tool_list.Append(sh)
            fuse.SetArguments(arg_list)
            fuse.SetTools(tool_list)
            fuse.Build()
            if not fuse.IsDone():
                continue
            res = fuse.Shape()
            if res.IsNull():
                continue
            if _count_subshapes(res, TopAbs_SOLID) == 1:
                try:
                    unify = ShapeUpgrade_UnifySameDomain(res, True, True, False)
                    unify.Build()
                    unified = unify.Shape()
                    if not unified.IsNull() and _count_subshapes(unified, TopAbs_SOLID) == 1:
                        res = unified
                except Exception:
                    pass
                return res
        except Exception:
            continue
    return None


# ---------------------------------------------------------------------------
# Color Extraction & Brightness Normalization
# ---------------------------------------------------------------------------

def _ensure_min_brightness(rgb: RGBColor, min_brightness: float) -> RGBColor:
    """Automatically brighten overly dark component colors so shading and edges remain visible.

    Uses ITU-R BT.709 luminance ``L = 0.2126*R + 0.7152*G + 0.0722*B`` (in OCCT linear RGB).
    """
    r = max(0.0, min(1.0, float(rgb[0])))
    g = max(0.0, min(1.0, float(rgb[1])))
    b = max(0.0, min(1.0, float(rgb[2])))
    floor = max(0.0, min(0.85, float(min_brightness)))
    if floor <= 0.0:
        return (r, g, b)

    lum = 0.2126 * r + 0.7152 * g + 0.0722 * b
    if lum >= floor:
        return (r, g, b)

    if max(r, g, b) < 1e-3 or lum < 1e-4:
        return (floor, floor, floor)

    scale = floor / lum
    sr, sg, sb = r * scale, g * scale, b * scale
    if max(sr, sg, sb) <= 1.0:
        return (sr, sg, sb)

    t = max(0.0, min(1.0, (floor - lum) / max(1e-6, 1.0 - lum)))
    return (
        min(1.0, r + t * (1.0 - r)),
        min(1.0, g + t * (1.0 - g)),
        min(1.0, b + t * (1.0 - b)),
    )


def _extract_representative_color(
    bodies: list[PcbSubBody],
    default_color: RGBColor = _DEFAULT_BODY_COLOR,
    min_brightness: float = 0.0,
) -> RGBColor:
    """Extract the main body's representative RGB color, ignoring tiny marking faces."""
    picked: RGBColor = default_color
    if bodies:
        sorted_bodies = sorted(bodies, key=lambda b: (b.volume, b.surface_area), reverse=True)
        found = False
        for body in sorted_bodies:
            if body.face_colors:
                if len(body.face_colors) == 1:
                    picked = body.face_colors[0][0]
                    found = True
                    break
                max_area = max(a for _, a in body.face_colors)
                significant = [(rgb, a) for rgb, a in body.face_colors if a >= max_area * 0.005]
                if not significant:
                    significant = body.face_colors
                buckets: dict[tuple[int, int, int], list[float]] = {}
                for (r, g, b), area in significant:
                    key = (int(round(r * 64)), int(round(g * 64)), int(round(b * 64)))
                    entry = buckets.get(key)
                    if entry is None:
                        buckets[key] = [area, r * area, g * area, b * area]
                    else:
                        entry[0] += area
                        entry[1] += r * area
                        entry[2] += g * area
                        entry[3] += b * area
                best = max(buckets.values(), key=lambda v: v[0])
                if best[0] > 0.0:
                    picked = (best[1] / best[0], best[2] / best[0], best[3] / best[0])
                    found = True
                    break
            if body.color is not None:
                picked = body.color
                found = True
                break
        if not found:
            picked = default_color

    return _ensure_min_brightness(picked, min_brightness) if min_brightness > 0.0 else picked


# ---------------------------------------------------------------------------
# Board / Heatsink Detection & O(N log N) Flat-STEP Spatial Clustering
# ---------------------------------------------------------------------------

def _analyze_slab_topology(
    body: PcbSubBody,
    thin_axis: int,
) -> tuple[float, float, int, int]:
    """Analyze a candidate slab along ``thin_axis`` (0=X, 1=Y, 2=Z).

    Returns ``(bot_plane_area, top_plane_area, cone_count, sphere_bspline_count)``.
    """
    bmin, bmax = body.bbox_min, body.bbox_max
    t_lo, t_hi = float(bmin[thin_axis]), float(bmax[thin_axis])
    tol = max(0.08, 0.06 * max(0.1, t_hi - t_lo))

    bot_area = 0.0
    top_area = 0.0
    cone_cnt = 0
    freeform_cnt = 0

    exp = TopExp_Explorer(body.shape, TopAbs_FACE)
    while exp.More():
        face = to_face(exp.Current())
        try:
            surf = BRepAdaptor_Surface(face, False)
            st = surf.GetType()
            if st == GeomAbs_Plane:
                d = surf.Plane().Axis().Direction()
                n_comp = abs((float(d.X()), float(d.Y()), float(d.Z()))[thin_axis])
                if n_comp > 0.98:
                    fmin, fmax = _shape_bbox(face)
                    fz = 0.5 * (float(fmin[thin_axis]) + float(fmax[thin_axis]))
                    if abs(fz - t_lo) <= tol:
                        props = GProp_GProps()
                        BRepGProp.SurfaceProperties_s(face, props)
                        bot_area += abs(float(props.Mass()))
                    elif abs(fz - t_hi) <= tol:
                        props = GProp_GProps()
                        BRepGProp.SurfaceProperties_s(face, props)
                        top_area += abs(float(props.Mass()))
            elif st == GeomAbs_Cone:
                cone_cnt += 1
            elif st in (GeomAbs_Sphere, GeomAbs_BSplineSurface):
                freeform_cnt += 1
        except Exception:
            pass
        exp.Next()

    return bot_area, top_area, cone_cnt, freeform_cnt


def _is_electronic_refdes(comp: PcbComponentGroup) -> bool:
    ref = (comp.ref_des or "").strip()
    if ref and _ELECTRONIC_REFDES_RE.match(ref):
        return True
    return False


def _component_own_name(comp: PcbComponentGroup) -> str:
    """Return the component's own RefDes/leaf name without any ancestor PCB sub-assembly prefix."""
    own = f"{comp.ref_des} {comp.leaf_name}".strip()
    return own if own else comp.name


def _detect_board_indices(components: list[PcbComponentGroup]) -> set[int]:
    """Identify 1, 2, or more PCB substrate boards by flat double-sided slab geometry & naming."""
    if not components:
        return set()

    board_indices: set[int] = set()
    best_fallback_idx: Optional[int] = None
    best_fallback_score = -1.0

    for idx, comp in enumerate(components):
        if not comp.bodies:
            continue
        if _is_electronic_refdes(comp):
            continue

        own_name = _component_own_name(comp)
        has_board_name = _BOARD_NAME_RE.search(own_name) is not None
        has_heatsink_name = _HEATSINK_NAME_RE.search(own_name) is not None
        if has_heatsink_name and not has_board_name:
            continue

        main_body = max(comp.bodies, key=lambda b: (b.volume, b.surface_area))
        if len(comp.bodies) > 25 and main_body.volume < 0.50 * max(comp.total_volume, 1e-6):
            continue
        sz = main_body.bbox_size
        order = np.argsort(sz)
        thin_axis = int(order[0])
        t_min = float(sz[order[0]])
        d_mid = float(sz[order[1]])
        d_max = float(sz[order[2]])

        if not (0.25 <= t_min <= 6.5):
            continue
        if d_mid < 10.0 or d_max < 12.0:
            continue
        aspect_mid = d_mid / max(t_min, 1e-3)
        aspect_max = d_max / max(t_min, 1e-3)
        if aspect_mid < 3.5 or aspect_max < 4.5:
            continue

        bot_area, top_area, cone_cnt, freeform_cnt = _analyze_slab_topology(main_body, thin_axis)
        face_area_ref = max(1e-6, d_mid * d_max)
        cov_both = (bot_area + top_area) / (2.0 * face_area_ref)
        balance = min(bot_area, top_area) / max(bot_area, top_area, 1e-6)

        is_flat_double_sided = (
            cov_both >= (0.30 if has_board_name else 0.48)
            and balance >= (0.40 if has_board_name else 0.50)
            and freeform_cnt <= 8
        )

        if has_board_name and (is_flat_double_sided or (aspect_max >= 5.0 and cone_cnt <= 8)):
            board_indices.add(idx)
            continue

        if (
            is_flat_double_sided
            and 0.30 <= t_min <= 4.5
            and d_mid >= 18.0
            and d_max >= 20.0
            and aspect_max >= 6.0
            and cone_cnt <= 4
        ):
            board_indices.add(idx)
            continue

        if aspect_max >= 5.0 and freeform_cnt <= 12 and cone_cnt <= 6:
            score = d_mid * d_max + (5000.0 if has_board_name else 0.0)
            if score > best_fallback_score:
                best_fallback_score = score
                best_fallback_idx = idx

    if not board_indices and best_fallback_idx is not None:
        board_indices.add(best_fallback_idx)
    return board_indices


def _has_parallel_fin_array(body: PcbSubBody) -> bool:
    """Return True if a body exhibits an extruded finned heatsink profile (>= 6 parallel fin walls)."""
    total_area = float(body.surface_area)
    if total_area <= 1e-6:
        return False

    dir_groups: list[dict[str, Any]] = []
    min_wall_area = max(1.5, 0.012 * total_area)

    exp = TopExp_Explorer(body.shape, TopAbs_FACE)
    while exp.More():
        face = to_face(exp.Current())
        try:
            surf = BRepAdaptor_Surface(face, False)
            if surf.GetType() == GeomAbs_Plane:
                props = GProp_GProps()
                BRepGProp.SurfaceProperties_s(face, props)
                area = abs(float(props.Mass()))
                if area >= min_wall_area:
                    pl = surf.Plane()
                    d = pl.Axis().Direction()
                    n = np.array([float(d.X()), float(d.Y()), float(d.Z())], dtype=np.float64)
                    nlen = float(np.linalg.norm(n))
                    if nlen > 1e-12:
                        n /= nlen
                        dom = int(np.argmax(np.abs(n)))
                        if n[dom] < 0.0:
                            n = -n
                        loc = pl.Location()
                        offset = float(n[0] * loc.X() + n[1] * loc.Y() + n[2] * loc.Z())
                        placed = False
                        for grp in dir_groups:
                            if abs(float(np.dot(grp["n"], n))) > 0.995:
                                grp["planes"].append((offset, area))
                                placed = True
                                break
                        if not placed:
                            dir_groups.append({"n": n, "planes": [(offset, area)]})
        except Exception:
            pass
        exp.Next()

    for grp in dir_groups:
        planes = sorted(grp["planes"], key=lambda x: x[0])
        merged: list[tuple[float, float]] = []
        for off, area in planes:
            if merged and abs(off - merged[-1][0]) <= 0.15:
                merged[-1] = (merged[-1][0], merged[-1][1] + area)
            else:
                merged.append((off, area))
        if len(merged) >= 6:
            fin_area = sum(a for _, a in merged)
            if fin_area >= 0.25 * total_area:
                return True
    return False


def _has_pin_fin_array(body: PcbSubBody) -> bool:
    """Return True if a body is a pin-fin heatsink (flat base + >= 9 similar vertical pin posts)."""
    bsz = body.bbox_size
    if float(np.min(bsz)) < 3.5 or float(np.max(bsz)) < 12.0:
        return False

    cyl_posts: list[tuple[float, float, float]] = []
    exp = TopExp_Explorer(body.shape, TopAbs_FACE)
    while exp.More():
        face = to_face(exp.Current())
        try:
            surf = BRepAdaptor_Surface(face, False)
            if surf.GetType() == GeomAbs_Cylinder:
                cyl = surf.Cylinder()
                d = cyl.Axis().Direction()
                if abs(float(d.Z())) > 0.98 and _is_cylinder_face_concave(face, cyl) is False:
                    r = float(cyl.Radius())
                    if 0.30 <= r <= 3.0:
                        fmin, fmax = _shape_bbox(face)
                        h = float(fmax[2] - fmin[2])
                        if h >= 2.0:
                            loc = cyl.Location()
                            cyl_posts.append((round(r, 1), round(float(loc.X()), 1) * 1000.0 + round(float(loc.Y()), 1), h))
        except Exception:
            pass
        exp.Next()

    if len(cyl_posts) < 9:
        return False
    by_r: dict[float, set[float]] = {}
    for r_key, pos_key, _h in cyl_posts:
        by_r.setdefault(r_key, set()).add(pos_key)
    return any(len(centers) >= 9 for centers in by_r.values())


def _detect_heatsink_indices(
    components: list[PcbComponentGroup],
    board_indices: set[int],
) -> set[int]:
    """Identify heatsink / thermal spreader / machined heat-plate components to preserve intact."""
    heatsink_indices: set[int] = set()
    board_areas = [
        float(np.sort(components[i].bbox_size)[1] * np.sort(components[i].bbox_size)[2])
        for i in board_indices
        if components[i].bodies
    ]
    max_board_area = max(board_areas) if board_areas else 0.0
    board_boxes = [
        (components[i].bbox_min, components[i].bbox_max)
        for i in board_indices
        if components[i].bodies
    ]

    for idx, comp in enumerate(components):
        if idx in board_indices or not comp.bodies:
            continue

        own_name = _component_own_name(comp)
        sz = comp.bbox_size
        s_sorted = np.sort(sz)
        t_min, d_mid, d_max = float(s_sorted[0]), float(s_sorted[1]), float(s_sorted[2])

        if _HEATSINK_NAME_RE.search(own_name) and d_max >= 8.0 and len(comp.bodies) <= 8:
            heatsink_indices.add(idx)
            continue

        if _is_electronic_refdes(comp) or len(comp.bodies) > 6:
            continue

        main_body = max(comp.bodies, key=lambda b: (b.volume, b.surface_area))
        bbox_vol = max(1e-6, float(sz[0] * sz[1] * sz[2]))
        fill_ratio = comp.total_volume / bbox_vol

        if d_max >= 12.0 and d_mid >= 8.0 and t_min >= 3.0 and fill_ratio < 0.80:
            if _has_parallel_fin_array(main_body) or _has_pin_fin_array(main_body):
                heatsink_indices.add(idx)
                continue

        if (
            len(comp.bodies) <= 4
            and d_mid >= 25.0
            and d_max >= 35.0
            and (max_board_area <= 0.0 or (d_mid * d_max) >= 0.25 * max_board_area)
        ):
            overlaps_board = False
            for bmin, bmax in board_boxes:
                ox = min(float(comp.bbox_max[0]), float(bmax[0])) - max(float(comp.bbox_min[0]), float(bmin[0]))
                oy = min(float(comp.bbox_max[1]), float(bmax[1])) - max(float(comp.bbox_min[1]), float(bmin[1]))
                if ox > 5.0 and oy > 5.0:
                    overlaps_board = True
                    break
            if overlaps_board:
                heatsink_indices.add(idx)
                continue

    return heatsink_indices


def _detect_board_artwork_indices(
    components: list[PcbComponentGroup],
    board_indices: set[int],
) -> set[int]:
    """Identify non-component PCB artwork/layer groups (pads, vias, copper pours, traces, silkscreen).

    PADS / KiCad / ECAD STEP exporters often emit all board copper pours (``*_copper``),
    solder pads (``*_pad``), via barrels (``*_via``), or silkscreen graphics as board-spanning
    multi-body component groups embedded within the PCB thickness band. Treating these scattered
    layers as mounted electronic parts turns them into giant solid slabs engulfing the entire PCB.
    """
    artwork_indices: set[int] = set()
    if not components or not board_indices:
        return artwork_indices

    board_geoms: list[tuple[np.ndarray, np.ndarray, int, int, int, float, float]] = []
    for bi in board_indices:
        bc = components[bi]
        if not bc.bodies:
            continue
        bmin, bmax = bc.bbox_min, bc.bbox_max
        bsz = bmax - bmin
        thin_axis = int(np.argmin(bsz))
        u_axis, v_axis = ((1, 2), (2, 0), (0, 1))[thin_axis]
        bw = max(1.0, float(bsz[u_axis]))
        bd = max(1.0, float(bsz[v_axis]))
        board_geoms.append((bmin, bmax, thin_axis, u_axis, v_axis, bw, bd))

    if not board_geoms:
        return artwork_indices

    for idx, comp in enumerate(components):
        if idx in board_indices or not comp.bodies:
            continue
        if _is_electronic_refdes(comp):
            continue

        own_name = _component_own_name(comp)
        has_artwork_name = (
            _BOARD_ARTWORK_NAME_RE.search(own_name) is not None
            or _BOARD_ARTWORK_NAME_RE.search(comp.name) is not None
        )
        # Do not confuse a solid heatsink / thermal pad with scattered PCB artwork
        if _HEATSINK_NAME_RE.search(own_name) and len(comp.bodies) <= 4:
            continue

        cmin, cmax = comp.bbox_min, comp.bbox_max
        csz = comp.bbox_size
        bbox_vol = max(1e-6, float(csz[0] * csz[1] * csz[2]))
        fill_ratio = comp.total_volume / bbox_vol
        n_bodies = len(comp.bodies)

        is_artwork = False
        for bmin, bmax, thin_axis, u_axis, v_axis, bw, bd in board_geoms:
            # Must stay within the PCB board thickness band (+ small surface copper/pad allowance)
            if (
                float(cmin[thin_axis]) < float(bmin[thin_axis]) - 0.65
                or float(cmax[thin_axis]) > float(bmax[thin_axis]) + 0.65
            ):
                continue

            ov_u = min(float(cmax[u_axis]), float(bmax[u_axis])) - max(float(cmin[u_axis]), float(bmin[u_axis]))
            ov_v = min(float(cmax[v_axis]), float(bmax[v_axis])) - max(float(cmin[v_axis]), float(bmin[v_axis]))
            if ov_u <= 0.12 * bw or ov_v <= 0.12 * bd:
                continue

            span_u = float(csz[u_axis])
            span_v = float(csz[v_axis])
            spans_board = max(span_u / bw, span_v / bd) >= 0.25

            # Rule A: Explicitly named PCB copper / pad / via / silkscreen layer
            if has_artwork_name:
                if n_bodies >= 3 and fill_ratio < 0.20:
                    is_artwork = True
                    break
                if n_bodies >= 1 and float(csz[thin_axis]) <= 0.25 and spans_board:
                    is_artwork = True
                    break

            # Rule B: Geometry-only fallback for unnamed / localized board-spanning scattered layers
            if (
                n_bodies >= 20
                and spans_board
                and max(span_u, span_v) >= 15.0
                and fill_ratio < 0.06
            ):
                is_artwork = True
                break

        if is_artwork:
            artwork_indices.add(idx)

    return artwork_indices


def _cluster_flat_components(
    components: list[PcbComponentGroup],
    board_indices: set[int],
    gap_mm: float = 0.25,
) -> list[PcbComponentGroup]:
    """Group spatially touching/overlapping bodies via O(N log N) Sweep-and-Prune."""
    boards = [c for i, c in enumerate(components) if i in board_indices]
    others = [c for i, c in enumerate(components) if i not in board_indices and c.bodies]
    if len(others) <= 1:
        return boards + others

    n = len(others)
    parent = list(range(n))

    def _find(x: int) -> int:
        while parent[x] != x:
            parent[x] = parent[parent[x]]
            x = parent[x]
        return x

    def _union(a: int, b: int) -> None:
        ra, rb = _find(a), _find(b)
        if ra != rb:
            parent[rb] = ra

    mins = np.array([c.bbox_min - gap_mm for c in others], dtype=np.float64)
    maxs = np.array([c.bbox_max + gap_mm for c in others], dtype=np.float64)

    order = np.argsort(mins[:, 0], kind="mergesort")
    s_mins = mins[order]
    s_maxs = maxs[order]
    s_xmin = s_mins[:, 0]

    for pos in range(n):
        end = int(np.searchsorted(s_xmin, s_maxs[pos, 0], side="right"))
        if end <= pos + 1:
            continue
        sub_mins = s_mins[pos + 1 : end]
        sub_maxs = s_maxs[pos + 1 : end]
        hits = np.flatnonzero(
            (sub_mins[:, 1] <= s_maxs[pos, 1])
            & (sub_maxs[:, 1] >= s_mins[pos, 1])
            & (sub_mins[:, 2] <= s_maxs[pos, 2])
            & (sub_maxs[:, 2] >= s_mins[pos, 2])
        )
        ia = int(order[pos])
        for h in hits:
            _union(ia, int(order[pos + 1 + int(h)]))

    groups: dict[int, list[PcbComponentGroup]] = {}
    for i in range(n):
        groups.setdefault(_find(i), []).append(others[i])

    merged: list[PcbComponentGroup] = list(boards)
    for grp in groups.values():
        all_bodies = [b for c in grp for b in c.bodies]
        main = max(grp, key=lambda c: c.total_volume)
        merged.append(
            PcbComponentGroup(
                comp_id=len(merged),
                name=main.name,
                assembly_path=main.assembly_path,
                bodies=all_bodies,
                rotation_xy_deg=main.rotation_xy_deg,
            )
        )
    return merged


# ---------------------------------------------------------------------------
# Text/Logo Filtering, Surface Normals, Holes, Hex & Cylinder Feature Analyzers
# ---------------------------------------------------------------------------

def _filter_text_bodies(
    bodies: list[PcbSubBody],
) -> tuple[list[PcbSubBody], int]:
    """Drop tiny engraved/embossed text & logo solids sitting on top/bottom of the main body."""
    if len(bodies) <= 1:
        return bodies, 0

    main = max(bodies, key=lambda b: (b.volume, b.surface_area))
    main_vol = max(main.volume, 1e-9)
    mmin, mmax = main.bbox_min, main.bbox_max

    kept: list[PcbSubBody] = []
    removed = 0
    for b in bodies:
        if b is main:
            kept.append(b)
            continue
        bsz = b.bbox_size
        min_dim = float(np.min(bsz))
        inside_xy = (
            b.bbox_min[0] >= mmin[0] - 0.05
            and b.bbox_max[0] <= mmax[0] + 0.05
            and b.bbox_min[1] >= mmin[1] - 0.05
            and b.bbox_max[1] <= mmax[1] + 0.05
        )
        near_top_or_bot = (
            abs(float(b.bbox_min[2]) - float(mmax[2])) < 0.25
            or abs(float(b.bbox_max[2]) - float(mmax[2])) < 0.25
            or abs(float(b.bbox_max[2]) - float(mmin[2])) < 0.25
            or abs(float(b.bbox_min[2]) - float(mmin[2])) < 0.25
        )
        is_tiny_text = (
            inside_xy
            and near_top_or_bot
            and b.volume < main_vol * 0.008
            and min_dim < 0.25
        )
        if is_tiny_text:
            removed += 1
        else:
            kept.append(b)

    return (kept if kept else [main]), removed


def _face_outward_normal_at_mid(face: TopoDS_Shape) -> Optional[tuple[np.ndarray, np.ndarray]]:
    """Return (midpoint_3d, outward_unit_normal) accounting for topological face orientation."""
    try:
        bf = BRepGProp_Face(face)
        u1, u2, v1, v2 = bf.Bounds()
        if not (math.isfinite(u1) and math.isfinite(u2) and math.isfinite(v1) and math.isfinite(v2)):
            return None
        p = gp_Pnt()
        vnorm = gp_Vec()
        bf.Normal(0.5 * (u1 + u2), 0.5 * (v1 + v2), p, vnorm)
        n = np.array([float(vnorm.X()), float(vnorm.Y()), float(vnorm.Z())], dtype=np.float64)
        nlen = float(np.linalg.norm(n))
        if nlen < 1e-12:
            return None
        return np.array([float(p.X()), float(p.Y()), float(p.Z())], dtype=np.float64), n / nlen
    except Exception:
        return None


def _is_cylinder_face_concave(face: TopoDS_Shape, cyl: Any) -> Optional[bool]:
    """Return True if cylindrical face normal points inward toward axis (internal bore/hole)."""
    res = _face_outward_normal_at_mid(face)
    if res is None:
        return None
    pt, n = res
    loc = cyl.Location()
    d = cyl.Axis().Direction()
    ax_orig = np.array([float(loc.X()), float(loc.Y()), float(loc.Z())], dtype=np.float64)
    ax_dir = np.array([float(d.X()), float(d.Y()), float(d.Z())], dtype=np.float64)
    alen = float(np.linalg.norm(ax_dir))
    if alen < 1e-12:
        return None
    ax_dir /= alen
    rel = pt - ax_orig
    radial = rel - float(np.dot(rel, ax_dir)) * ax_dir
    rlen = float(np.linalg.norm(radial))
    if rlen < 1e-9:
        return None
    dot = float(np.dot(n, radial / rlen))
    if dot < -0.2:
        return True
    if dot > 0.2:
        return False
    return None


def _collect_coaxial_cylinders(
    shapes: list[TopoDS_Shape],
    axis_pt: np.ndarray,
    axis_dir: np.ndarray,
    axis_tol: float,
) -> tuple[list[tuple[float, float, float, float]], list[tuple[float, float, float, float]]]:
    """Collect coaxial outer (convex) and inner (concave hole) cylindrical features."""
    outer_buckets: dict[int, list[float]] = {}
    inner_buckets: dict[int, list[float]] = {}

    for sh in shapes:
        exp = TopExp_Explorer(sh, TopAbs_FACE)
        while exp.More():
            face = to_face(exp.Current())
            try:
                surf = BRepAdaptor_Surface(face, False)
                if surf.GetType() != GeomAbs_Cylinder:
                    exp.Next()
                    continue
                cyl = surf.Cylinder()
                d = cyl.Axis().Direction()
                cdir = np.array([float(d.X()), float(d.Y()), float(d.Z())], dtype=np.float64)
                clen = float(np.linalg.norm(cdir))
                if clen < 1e-12 or abs(float(np.dot(cdir / clen, axis_dir))) < 0.97:
                    exp.Next()
                    continue
                loc = cyl.Location()
                cloc = np.array([float(loc.X()), float(loc.Y()), float(loc.Z())], dtype=np.float64)
                off = cloc - axis_pt
                perp_dist = float(np.linalg.norm(off - float(np.dot(off, axis_dir)) * axis_dir))
                if perp_dist > axis_tol:
                    exp.Next()
                    continue

                props = GProp_GProps()
                BRepGProp.SurfaceProperties_s(face, props)
                area = abs(float(props.Mass()))
                if area < 0.05:
                    exp.Next()
                    continue

                is_concave = _is_cylinder_face_concave(face, cyl)
                if is_concave is None:
                    exp.Next()
                    continue

                fmin, fmax = _shape_bbox(face)
                corners = np.array(
                    [
                        [fmin[0], fmin[1], fmin[2]],
                        [fmax[0], fmin[1], fmin[2]],
                        [fmin[0], fmax[1], fmin[2]],
                        [fmax[0], fmax[1], fmin[2]],
                        [fmin[0], fmin[1], fmax[2]],
                        [fmax[0], fmin[1], fmax[2]],
                        [fmin[0], fmax[1], fmax[2]],
                        [fmax[0], fmax[1], fmax[2]],
                    ],
                    dtype=np.float64,
                )
                ts = (corners - axis_pt) @ axis_dir
                t0, t1 = float(np.min(ts)), float(np.max(ts))

                r = float(cyl.Radius())
                rkey = int(round(r * 25.0))
                target = inner_buckets if is_concave else outer_buckets
                entry = target.get(rkey)
                if entry is None:
                    target[rkey] = [r * area, area, t0, t1]
                else:
                    entry[0] += r * area
                    entry[1] += area
                    entry[2] = min(entry[2], t0)
                    entry[3] = max(entry[3], t1)
            except Exception:
                pass
            exp.Next()

    def _finalize(buckets: dict[int, list[float]]) -> list[tuple[float, float, float, float]]:
        items = [
            (v[0] / v[1], v[1], v[2], v[3])
            for v in buckets.values()
            if v[1] > 0.0
        ]
        items.sort(key=lambda x: x[1], reverse=True)
        return items

    return _finalize(outer_buckets), _finalize(inner_buckets)


def _count_freeform_faces(bodies: list[PcbSubBody]) -> int:
    """Count BSpline and spherical faces (typically heavy filleted SMD chips or BGA balls)."""
    cnt = 0
    for b in bodies:
        exp = TopExp_Explorer(b.shape, TopAbs_FACE)
        while exp.More():
            try:
                st = BRepAdaptor_Surface(to_face(exp.Current()), False).GetType()
                if st in (GeomAbs_BSplineSurface, GeomAbs_Sphere):
                    cnt += 1
            except Exception:
                pass
            exp.Next()
    return cnt


def _bodies_have_significant_hole(bodies: list[PcbSubBody]) -> bool:
    """Return True if any body contains a significant concave cylindrical bore/hole."""
    for b in bodies:
        exp = TopExp_Explorer(b.shape, TopAbs_FACE)
        while exp.More():
            face = to_face(exp.Current())
            try:
                surf = BRepAdaptor_Surface(face, False)
                if surf.GetType() == GeomAbs_Cylinder:
                    cyl = surf.Cylinder()
                    if float(cyl.Radius()) >= 0.20:
                        props = GProp_GProps()
                        BRepGProp.SurfaceProperties_s(face, props)
                        if abs(float(props.Mass())) >= 1.0 and _is_cylinder_face_concave(face, cyl) is True:
                            return True
            except Exception:
                pass
            exp.Next()
    return False


def _detect_hex_prism(body: PcbSubBody) -> Optional[dict[str, Any]]:
    """Detect a regular hexagonal prism aligned with X, Y, or Z in a single face pass."""
    bsz = body.bbox_size
    if float(np.min(bsz)) < 0.70 or body.face_count < 8:
        return None
    bbox_vol = max(1e-6, float(bsz[0] * bsz[1] * bsz[2]))
    if body.volume / bbox_vol > 0.90:
        return None

    total_area = float(body.surface_area)
    if total_area <= 1e-6:
        return None

    perp_by_axis: dict[int, list[tuple[float, float, float, float, float, float, float]]] = {
        2: [],
        0: [],
        1: [],
    }
    uv_map = {0: (1, 2), 1: (2, 0), 2: (0, 1)}

    exp = TopExp_Explorer(body.shape, TopAbs_FACE)
    while exp.More():
        face = to_face(exp.Current())
        try:
            surf = BRepAdaptor_Surface(face, False)
            if surf.GetType() == GeomAbs_Plane:
                res = _face_outward_normal_at_mid(face)
                if res is not None:
                    pt, n = res
                    matched_axes = [ax for ax in (2, 0, 1) if abs(float(n[ax])) < 0.05]
                    if matched_axes:
                        props = GProp_GProps()
                        BRepGProp.SurfaceProperties_s(face, props)
                        area = abs(float(props.Mass()))
                        if area >= 0.05:
                            fmin, fmax = _shape_bbox(face)
                            for ax in matched_axes:
                                u_idx, v_idx = uv_map[ax]
                                nu, nv = float(n[u_idx]), float(n[v_idx])
                                plen = math.hypot(nu, nv)
                                if plen > 0.95:
                                    nu /= plen
                                    nv /= plen
                                    ang = math.atan2(nv, nu) % (2.0 * math.pi)
                                    dist = nu * float(pt[u_idx]) + nv * float(pt[v_idx])
                                    perp_by_axis[ax].append(
                                        (ang, nu, nv, dist, area, float(fmin[ax]), float(fmax[ax]))
                                    )
        except Exception:
            pass
        exp.Next()

    pts_cache: Optional[np.ndarray] = None
    best_hex: Optional[dict[str, Any]] = None

    for axis_idx in (2, 0, 1):
        perp_planes = perp_by_axis[axis_idx]
        if len(perp_planes) < 6:
            continue

        clusters: list[dict[str, float]] = []
        for ang, nu, nv, dist, area, t0, t1 in sorted(perp_planes, key=lambda x: x[4], reverse=True):
            placed = False
            for cl in clusters:
                da = abs(((ang - cl["ang"] + math.pi) % (2.0 * math.pi)) - math.pi)
                if da < math.radians(3.5) and abs(dist - cl["dist"]) < 0.08:
                    tot = cl["area"] + area
                    cl["dist"] = (cl["dist"] * cl["area"] + dist * area) / tot
                    cl["area"] = tot
                    cl["t0"] = min(cl["t0"], t0)
                    cl["t1"] = max(cl["t1"], t1)
                    placed = True
                    break
            if not placed:
                clusters.append(
                    {"ang": ang, "nu": nu, "nv": nv, "dist": dist, "area": area, "t0": t0, "t1": t1}
                )

        if len(clusters) < 6:
            continue

        clusters.sort(key=lambda c: c["area"], reverse=True)
        top6 = clusters[:6]
        sum6_area = sum(c["area"] for c in top6)
        all_perp_area = sum(c["area"] for c in clusters)
        min6_area = min(c["area"] for c in top6)
        max6_area = max(c["area"] for c in top6)

        if max6_area <= 1e-6 or (min6_area / max6_area) < 0.40:
            continue
        if (sum6_area / total_area) < 0.25 or (sum6_area / max(1e-6, all_perp_area)) < 0.55:
            continue

        top6.sort(key=lambda c: c["ang"])
        angs_deg = [math.degrees(c["ang"]) for c in top6]
        diffs = [(angs_deg[(i + 1) % 6] - angs_deg[i]) % 360.0 for i in range(6)]
        if any(abs(d - 60.0) > 5.0 for d in diffs):
            continue

        A = np.array([[c["nu"], c["nv"], 1.0] for c in top6], dtype=np.float64)
        rhs = np.array([c["dist"] for c in top6], dtype=np.float64)
        sol, _, _, _ = np.linalg.lstsq(A, rhs, rcond=None)
        uc, vc, r_in = float(sol[0]), float(sol[1]), float(sol[2])
        if r_in < 0.50:
            continue
        max_err = float(np.max(np.abs(A @ sol - rhs)))
        if max_err > max(0.08, 0.05 * r_in):
            continue

        r_hex = r_in / math.cos(math.pi / 6.0)
        t_hex0 = min(c["t0"] for c in top6)
        t_hex1 = max(c["t1"] for c in top6)
        if (t_hex1 - t_hex0) < 0.40:
            continue

        u_idx, v_idx = uv_map[axis_idx]
        if pts_cache is None:
            pts_cache = _collect_shape_points(body.shape)
        t_pts = pts_cache[:, axis_idx]
        in_span = (t_pts >= t_hex0 - 0.05) & (t_pts <= t_hex1 + 0.05)
        if np.any(in_span):
            du = pts_cache[in_span, u_idx] - uc
            dv = pts_cache[in_span, v_idx] - vc
            max_rad = float(np.max(np.hypot(du, dv)))
            if max_rad > r_hex * 1.22:
                continue

        axis_vec = np.zeros(3, dtype=np.float64)
        axis_vec[axis_idx] = 1.0
        cand = {
            "axis_idx": axis_idx,
            "axis_vec": axis_vec,
            "u_idx": u_idx,
            "v_idx": v_idx,
            "uc": uc,
            "vc": vc,
            "r_in": r_in,
            "r_hex": r_hex,
            "phi0": top6[0]["ang"] + math.pi / 6.0,
            "t_hex0": t_hex0,
            "t_hex1": t_hex1,
            "score": sum6_area / total_area,
        }
        if best_hex is None or cand["score"] > best_hex["score"]:
            best_hex = cand
            if axis_idx == 2:
                break

    return best_hex


def _analyze_cylinder_candidate(
    body: PcbSubBody,
    circularity_min: float,
) -> Optional[tuple[np.ndarray, np.ndarray, float, float, float]]:
    """If body is predominantly cylindrical, return (axis_origin, axis_dir, radius, t_min, t_max)."""
    bsz = body.bbox_size
    max_dim = float(np.max(bsz))
    if max_dim < 0.5:
        return None

    total_area = float(body.surface_area)
    if total_area <= 1e-6:
        return None
    cyl_faces: list[tuple[np.ndarray, np.ndarray, float, float]] = []
    min_dim = min(float(bsz[0]), float(bsz[1]), float(bsz[2]))
    exp = TopExp_Explorer(body.shape, TopAbs_FACE)
    while exp.More():
        face = to_face(exp.Current())
        try:
            surf = BRepAdaptor_Surface(face, False)
            if surf.GetType() == GeomAbs_Cylinder:
                cyl = surf.Cylinder()
                r = float(cyl.Radius())
                if r >= 0.25 * min_dim or r >= 0.18 * max_dim:
                    if _is_cylinder_face_concave(face, cyl) is True:
                        exp.Next()
                        continue
                    props = GProp_GProps()
                    BRepGProp.SurfaceProperties_s(face, props)
                    area = abs(float(props.Mass()))
                    if area > 1e-6:
                        loc = cyl.Location()
                        d = cyl.Axis().Direction()
                        cyl_faces.append(
                            (
                                np.array([loc.X(), loc.Y(), loc.Z()], dtype=np.float64),
                                np.array([d.X(), d.Y(), d.Z()], dtype=np.float64),
                                r,
                                area,
                            )
                        )
        except Exception:
            pass
        exp.Next()

    if not cyl_faces:
        return None

    cyl_faces.sort(key=lambda x: x[3], reverse=True)
    dom_orig, dom_dir, dom_r, _ = cyl_faces[0]
    dom_dir = dom_dir / max(1e-12, float(np.linalg.norm(dom_dir)))
    if dom_dir[int(np.argmax(np.abs(dom_dir)))] < 0:
        dom_dir = -dom_dir

    aligned_area = 0.0
    weighted_r = 0.0
    weighted_orig = np.zeros(3, dtype=np.float64)
    max_coaxial_r = dom_r
    for orig, d, r, area in cyl_faces:
        if abs(float(np.dot(d, dom_dir))) > 0.98:
            off = orig - dom_orig
            perp_off = float(np.linalg.norm(off - float(np.dot(off, dom_dir)) * dom_dir))
            if perp_off <= max(0.15, 0.10 * dom_r):
                max_coaxial_r = max(max_coaxial_r, r)
            if abs(r - dom_r) <= max(0.15, 0.12 * dom_r):
                aligned_area += area
                weighted_r += r * area
                weighted_orig += orig * area

    if aligned_area <= 0.0:
        return None
    radius = weighted_r / aligned_area
    axis_pt = weighted_orig / aligned_area

    pts = _collect_shape_points(body.shape)
    rel = pts - axis_pt
    t_vals = rel @ dom_dir
    t_min, t_max = float(np.min(t_vals)), float(np.max(t_vals))
    height = t_max - t_min
    if height < 0.25 or radius < 0.25:
        return None

    perp = rel - np.outer(t_vals, dom_dir)
    radii = np.linalg.norm(perp, axis=1)
    max_r = float(np.max(radii))
    allowed_r = max(radius, max_coaxial_r) * 1.28
    if max_r > allowed_r:
        return None

    full_cyl_lat = 2.0 * math.pi * radius * height
    full_cyl_vol = math.pi * radius * radius * height
    lat_coverage = aligned_area / max(1e-6, full_cyl_lat)
    cyl_area_ratio = aligned_area / total_area
    vol_ratio = body.volume / max(1e-6, full_cyl_vol)

    min_lat_cov = max(0.45, circularity_min - 0.22)
    if lat_coverage >= min_lat_cov and cyl_area_ratio >= 0.28 and 0.40 <= vol_ratio <= 1.35:
        return (axis_pt, dom_dir, radius, t_min, t_max)

    return None


def _split_1d_clusters(
    items: list[tuple[float, tuple[float, float, float, float, float, float]]],
    gap_threshold: float,
) -> list[list[tuple[float, float, float, float, float, float]]]:
    """Split a list of (coord, box) entries along a bank axis whenever a wide empty gap occurs."""
    if not items:
        return []
    items_sorted = sorted(items, key=lambda x: x[0])
    clusters: list[list[tuple[float, float, float, float, float, float]]] = [[items_sorted[0][1]]]
    prev_c = items_sorted[0][0]
    for coord, box in items_sorted[1:]:
        if coord - prev_c > gap_threshold:
            clusters.append([box])
        else:
            clusters[-1].append(box)
        prev_c = coord
    return clusters
