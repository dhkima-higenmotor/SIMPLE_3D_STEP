"""Strictly-interior analytic B-Rep core generation via multi-core Embree & cropped EDT.

Voxelizes kept outer solids using vectorized 3-axis Embree ray parity, isolates internal
cavities via cropped/parallel 3D Euclidean distance transforms and 26-direction sky carving,
and extracts pure analytic B-Rep cylinders, coaxial annular tubes, and holed polygonal prisms
without touching any exterior surface, screw hole, recess, or hollow shaft.
"""

from __future__ import annotations

from concurrent.futures import ThreadPoolExecutor, as_completed
import math
from typing import Optional

import numpy as np
from OCP.BRepBuilderAPI import (
    BRepBuilderAPI_MakeEdge,
    BRepBuilderAPI_MakeFace,
    BRepBuilderAPI_MakePolygon,
    BRepBuilderAPI_MakeWire,
)
from OCP.BRepLib import BRepLib
from OCP.BRepPrimAPI import BRepPrimAPI_MakeCylinder, BRepPrimAPI_MakePrism
from OCP.gp import gp_Ax2, gp_Circ, gp_Dir, gp_Pln, gp_Pnt, gp_Vec
from OCP.TopoDS import TopoDS_Solid, TopoDS_Wire
from scipy import ndimage
from skimage.measure import approximate_polygon, find_contours
import trimesh

from simple_3d_step.core.occt_compat import default_ray_threads, to_wire
from simple_3d_step.core.shape_ops import extract_solids
from simple_3d_step.core.tessellation import (
    TessellatedAssembly,
    build_subset_trimesh,
    extract_shape_triangles,
    mesh_shapes_in_parallel_buckets,
)
from simple_3d_step.models import CancelCheck, PartNode


_DIRS_26: Optional[np.ndarray] = None


def _26_unit_directions() -> np.ndarray:
    """Return cached 26 unit grid directions (6 axis + 12 edge + 8 corner) for sky visibility."""
    global _DIRS_26
    if _DIRS_26 is None:
        dirs = []
        for dx in (-1, 0, 1):
            for dy in (-1, 0, 1):
                for dz in (-1, 0, 1):
                    if dx == 0 and dy == 0 and dz == 0:
                        continue
                    v = np.array([dx, dy, dz], dtype=np.float64)
                    dirs.append(v / np.linalg.norm(v))
        _DIRS_26 = np.vstack(dirs)
    return _DIRS_26


def _mask_bbox_3d(mask: np.ndarray) -> Optional[tuple[int, int, int, int, int, int]]:
    """Return tight 3D index bounds ``(x0, x1, y0, y1, z0, z1)`` of True voxels via 1D projections."""
    xs = np.flatnonzero(mask.any(axis=(1, 2)))
    if len(xs) == 0:
        return None
    ys = np.flatnonzero(mask.any(axis=(0, 2)))
    zs = np.flatnonzero(mask.any(axis=(0, 1)))
    return (
        int(xs[0]),
        int(xs[-1]) + 1,
        int(ys[0]),
        int(ys[-1]) + 1,
        int(zs[0]),
        int(zs[-1]) + 1,
    )


def _edt_inside_foreground(fg_mask: np.ndarray, pitch: float) -> np.ndarray:
    """Exact 3D EDT on ``fg_mask`` (assumed surrounded by False exterior) via tight 1-voxel crop."""
    bb = _mask_bbox_3d(fg_mask)
    out = np.zeros(fg_mask.shape, dtype=np.float64)
    if bb is None:
        return out
    nx, ny, nz = fg_mask.shape
    x0, x1, y0, y1, z0, z1 = bb
    sx0, sx1 = max(0, x0 - 1), min(nx, x1 + 1)
    sy0, sy1 = max(0, y0 - 1), min(ny, y1 + 1)
    sz0, sz1 = max(0, z0 - 1), min(nz, z1 + 1)
    sub_edt = ndimage.distance_transform_edt(fg_mask[sx0:sx1, sy0:sy1, sz0:sz1]) * pitch
    out[sx0:sx1, sy0:sy1, sz0:sz1] = sub_edt
    return out


def _dilate_within_radius_exact(
    seed_mask: np.ndarray,
    radius_mm: float,
    pitch: float,
) -> np.ndarray:
    """Exact boolean ``(EDT(~seed_mask) * pitch) <= radius_mm`` computed on a cropped sub-volume."""
    out = np.zeros_like(seed_mask)
    bb = _mask_bbox_3d(seed_mask)
    if bb is None:
        return out
    nx, ny, nz = seed_mask.shape
    pad_v = int(math.ceil(radius_mm / pitch)) + 1
    x0, x1, y0, y1, z0, z1 = bb
    sx0, sx1 = max(0, x0 - pad_v), min(nx, x1 + pad_v)
    sy0, sy1 = max(0, y0 - pad_v), min(ny, y1 + pad_v)
    sz0, sz1 = max(0, z0 - pad_v), min(nz, z1 + pad_v)
    sub_inv = ~seed_mask[sx0:sx1, sy0:sy1, sz0:sz1]
    out[sx0:sx1, sy0:sy1, sz0:sz1] = (ndimage.distance_transform_edt(sub_inv) * pitch) <= radius_mm
    return out


def _edt_air_near_solid(
    air: np.ndarray,
    solid: np.ndarray,
    pitch: float,
    max_relevant_mm: float,
) -> np.ndarray:
    """Compute ``EDT(air) * pitch`` exactly up to ``max_relevant_mm`` around ``solid``'s bbox."""
    bb = _mask_bbox_3d(solid)
    if bb is None:
        return np.full(air.shape, np.inf, dtype=np.float64)
    nx, ny, nz = air.shape
    pad_v = int(math.ceil(max(0.0, max_relevant_mm) / pitch)) + 2
    x0, x1, y0, y1, z0, z1 = bb
    sx0, sx1 = max(0, x0 - pad_v), min(nx, x1 + pad_v)
    sy0, sy1 = max(0, y0 - pad_v), min(ny, y1 + pad_v)
    sz0, sz1 = max(0, z0 - pad_v), min(nz, z1 + pad_v)
    out = np.full(air.shape, np.inf, dtype=np.float64)
    out[sx0:sx1, sy0:sy1, sz0:sz1] = (
        ndimage.distance_transform_edt(air[sx0:sx1, sy0:sy1, sz0:sz1]) * pitch
    )
    return out


def _choose_best_slice_axis(safe_core: np.ndarray) -> int:
    """Pick X(0), Y(1), or Z(2) axis giving highest average cross-section circularity."""
    bb = _mask_bbox_3d(safe_core)
    if bb is None:
        return 2
    x0, x1, y0, y1, z0, z1 = bb
    # Keep 1-voxel False padding around cropped core so binary_fill_holes & EDT match exactly
    nx, ny, nz = safe_core.shape
    cropped = safe_core[
        max(0, x0 - 1) : min(nx, x1 + 1),
        max(0, y0 - 1) : min(ny, y1 + 1),
        max(0, z0 - 1) : min(nz, z1 + 1),
    ]

    best_axis = 2
    best_score = -1.0
    for axis in (0, 1, 2):
        n_slices = cropped.shape[axis]
        if n_slices < 3:
            continue
        sample_idxs = np.linspace(0, n_slices - 1, min(12, n_slices), dtype=int)
        scores = []
        for idx in sample_idxs:
            sl = ndimage.binary_fill_holes(np.take(cropped, int(idx), axis=axis))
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
        sols = extract_solids(prism)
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
    """Compute exact 3D solid interior voxel mask via vectorized per-part 3-axis Embree ray parity.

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

    inv_pitch = 1.0 / pitch

    def _voxelize_one_part(
        job: tuple[trimesh.Trimesh, tuple[int, int, int, int, int, int]],
    ) -> tuple[tuple[int, int, int, int, int, int], np.ndarray]:
        if cancel_check and cancel_check():
            raise InterruptedError("Operation cancelled by user.")
        m, bounds_ijk = job
        ix0, ix1, iy0, iy1, iz0, iz1 = bounds_ijk
        dx, dy, dz = ix1 - ix0, iy1 - iy0, iz1 - iz0
        inter = m.ray
        sub_votes = np.zeros((dx, dy, dz), dtype=np.int16)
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

            ijk = np.floor((locs - origin) * inv_pitch).astype(np.intp)
            ok = (
                (ijk[:, 0] >= ix0) & (ijk[:, 0] < ix1)
                & (ijk[:, 1] >= iy0) & (ijk[:, 1] < iy1)
                & (ijk[:, 2] >= iz0) & (ijk[:, 2] < iz1)
            )
            if np.any(ok):
                sub_surf[ijk[ok, 0] - ix0, ijk[ok, 1] - iy0, ijk[ok, 2] - iz0] = True

            # Vectorized ray-interval parity fill via 2D difference prefix-sum (zero Python loops)
            order = np.lexsort((locs[:, axis_idx], r_idx))
            r_s = r_idx[order]
            v_s = locs[order, axis_idx]
            _ur, _st, cnt = np.unique(r_s, return_index=True, return_counts=True)
            even_ray_mask = (cnt >= 2) & ((cnt & 1) == 0)
            if not np.any(even_ray_mask):
                continue

            hit_keep = np.repeat(even_ray_mask, cnt)
            v_even = v_s[hit_keep]
            r_even = r_s[hit_keep]
            ray_u = r_even[0::2]
            o_ax = origin[axis_idx]
            base_i = (ix0, iy0, iz0)[axis_idx]
            dim_ax = (dx, dy, dz)[axis_idx]

            k0 = np.clip(
                np.ceil((v_even[0::2] - o_ax) * inv_pitch - 0.5).astype(np.intp) - base_i,
                0,
                dim_ax,
            )
            k1 = np.clip(
                np.floor((v_even[1::2] - o_ax) * inv_pitch - 0.5).astype(np.intp) - base_i + 1,
                0,
                dim_ax,
            )
            valid_seg = k1 > k0
            if np.any(valid_seg):
                diff = np.zeros((origs.shape[0], dim_ax + 1), dtype=np.int16)
                np.add.at(diff, (ray_u[valid_seg], k0[valid_seg]), 1)
                np.add.at(diff, (ray_u[valid_seg], k1[valid_seg]), -1)
                spans = diff[:, :-1]
                np.cumsum(spans, axis=1, out=spans)
                if axis_idx == 2:
                    sub_votes += spans.reshape(dx, dy, dz)
                elif axis_idx == 0:
                    sub_votes += np.transpose(spans.reshape(dy, dz, dx), (2, 0, 1))
                else:
                    sub_votes += np.transpose(spans.reshape(dx, dz, dy), (0, 2, 1))

        sub_solid = sub_votes >= 2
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
    """Construct clean, strictly-interior analytic B-Rep cylinders, annular tubes & holed prisms."""
    part_meshes: list[trimesh.Trimesh] = []
    mesh: Optional[trimesh.Trimesh] = None
    if tessellated is not None:
        mesh = build_subset_trimesh(tessellated, (p.part_id for p in kept_parts))
        for p in kept_parts:
            pm = build_subset_trimesh(tessellated, (p.part_id,))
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
        # 1. Exact per-part 3D solid voxelization
        solid = _voxelize_kept_solids(
            part_meshes,
            origin=origin,
            pitch=pitch,
            dims=(nx, ny, nz),
            executor=executor,
            cancel_check=cancel_check,
        )
        air = ~solid

        # 2. Throat-pinching cavity extraction using exact cropped EDT
        inset_open_thr = min(float(inset_mm), bridge_mm * 0.5)
        air_dist = _edt_air_near_solid(air, solid, pitch, max(bridge_mm, inset_open_thr))
        if r_close >= 0.75:
            open_air = air_dist > bridge_mm
            lbl_open, _ = ndimage.label(open_air)
            ext_open_lbl = int(lbl_open[0, 0, 0])
            cavity_seeds = open_air & (lbl_open != ext_open_lbl)
            if cavity_seeds.any():
                cav_base = _dilate_within_radius_exact(cavity_seeds, bridge_mm + pitch, pitch) & air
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

        # 3. Safe core construction with parallel cropped 3D EDTs
        weld_overlap = max(1.2, pitch * 2.0)
        wall_guard = max(1.25, pitch * 1.6)
        if r_close >= 0.75:
            open_ext_air = ext_air & (air_dist > inset_open_thr)
        else:
            open_ext_air = ext_air
        need_open_edt = bool(r_close >= 0.75 and open_ext_air.any())

        if executor is not None:
            f_ext = executor.submit(_edt_inside_foreground, ~ext_air, pitch)
            f_cav = executor.submit(_dilate_within_radius_exact, cavity_air, weld_overlap, pitch)
            f_open = (
                executor.submit(_edt_inside_foreground, ~open_ext_air, pitch)
                if need_open_edt
                else None
            )
            dist_to_ext_air = f_ext.result()
            near_cav = f_cav.result()
            dist_to_open_ext = f_open.result() if f_open is not None else dist_to_ext_air
        else:
            dist_to_ext_air = _edt_inside_foreground(~ext_air, pitch)
            near_cav = _dilate_within_radius_exact(cavity_air, weld_overlap, pitch)
            dist_to_open_ext = (
                _edt_inside_foreground(~open_ext_air, pitch)
                if need_open_edt
                else dist_to_ext_air
            )

        safe_solid_weld = solid & near_cav & (dist_to_ext_air >= wall_guard)

        # Inset scales with voxel pitch (2.2*pitch) so slab caps never breach sloped freeform walls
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
    grid_full = np.transpose(safe_core, perm)
    origin_p = origin[perm]

    w_indices = np.flatnonzero(grid_full.any(axis=(0, 1)))
    if len(w_indices) == 0:
        return []

    # Crop (u, v) plane to tight 2-pixel-padded footprint so 2D morphology skips empty borders
    u_active = np.flatnonzero(grid_full.any(axis=(1, 2)))
    v_active = np.flatnonzero(grid_full.any(axis=(0, 2)))
    u0_crop = max(0, int(u_active[0]) - 2)
    u1_crop = min(grid_full.shape[0], int(u_active[-1]) + 3)
    v0_crop = max(0, int(v_active[0]) - 2)
    v1_crop = min(grid_full.shape[1], int(v_active[-1]) + 3)
    grid_p = grid_full[u0_crop:u1_crop, v0_crop:v1_crop, :]
    origin_u = float(origin_p[0]) + u0_crop * pitch
    origin_v = float(origin_p[1]) + v0_crop * pitch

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
            if h_first > 0:
                h_slab = _hole_px_count(slice_2d)
                if h_slab > int(h_first * 1.15) + 4:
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
                if base_holes > 0 and _hole_px_count(cand_inter) > int(base_holes * 1.15) + 4:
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
                    comp, origin_u, origin_v, pitch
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
                filled_area = float(np.count_nonzero(filled_comp)) * (pitch ** 2)
                cu, cv, r_out_insc = _exact_circle_fit_inside(
                    filled_comp, origin_u, origin_v, pitch
                )
                outer_circ = (math.pi * (r_out_insc ** 2)) / max(filled_area, 1e-9)

                if r_out_insc >= 3.0 and outer_circ >= 0.84:
                    r_out_safe = max(r_out_insc - 0.05, 0.5)
                    h_ij = np.argwhere(holes_mask)
                    hu = origin_u + (h_ij[:, 0] + 0.5) * pitch
                    hv = origin_v + (h_ij[:, 1] + 0.5) * pitch
                    h_dists = np.hypot(hu - cu, hv - cv)
                    inner_h_dists = h_dists[h_dists < r_out_safe]
                    if len(inner_h_dists) == 0:
                        cyl_specs.append([cu, cv, r_out_safe, w0, w1])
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
                        origin_u + (approx_o[:-1, 0] + 0.5) * pitch,
                        origin_v + (approx_o[:-1, 1] + 0.5) * pitch,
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
                                origin_u + (approx_h[:-1, 0] + 0.5) * pitch,
                                origin_v + (approx_h[:-1, 1] + 0.5) * pitch,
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
                    sols_p = extract_solids(prism)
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

    if logs is not None:
        logs.append(
            f"Analytic interior core generated ({axis_names[slice_axis]}-axis aligned: "
            f"{len(cyl_specs)} cylinders, {len(tube_specs)} annular tubes, {len(prism_solids)} polygonal prisms | "
            f"protected {carved_voxels:,} exterior-visible voxels)"
        )

    return core_solids
