"""PADS PowerPCB / PADS Layout ASCII (.asc) parser producing IdfBoardData.

Parses Mentor Graphics / Siemens EDA PADS ASCII design database files
(``!PADS-POWERPCB-...`` / ``!PADS-LAYOUT-...`` in ``BASIC``, ``METRIC``, ``MILS``,
or ``INCHES`` units) into the unified ``IdfBoardData`` model used by both:
  - STEP + layout supplementation (RefDes naming & missing-part box insertion)
  - Standalone layout-only 3D PCB STEP generation (board solid, cutouts, holes, components)
"""

from __future__ import annotations

import math
import re
from dataclasses import dataclass, field
from pathlib import Path
from typing import TYPE_CHECKING, Optional

if TYPE_CHECKING:
    from simple_3d_step.core.idf_parser import IdfBoardData


# PADS BASIC database unit: 1 mil = 38,100 DBU -> 1 inch = 38,100,000 DBU -> 1 mm = 1,500,000 DBU
_PADS_BASIC_TO_MM = 1.0 / 1_500_000.0

_LINES_ITEM_TYPES = frozenset({
    "BOARD",
    "BRDCUT",
    "BRDCCO",
    "CUTOUT",
    "LINES",
    "COPPER",
    "KEEPOUT",
    "COPCUT",
    "2DLINE",
    "TAG",
})

_PIECE_TYPES = frozenset({
    "OPEN",
    "CLOSED",
    "CIRCLE",
    "BRDCUT",
    "BRDCCO",
    "CUTOUT",
    "COPCLS",
    "COPOPN",
    "COPCIR",
    "KPTCLS",
    "KPTCIR",
    "ARWHD1",
    "ARWHD2",
    "ARWLN1",
    "ARWLN2",
    "EXTLN1",
    "EXTLN2",
})

_NON_COMPONENT_RE = re.compile(
    r"(HOLE|FIDUCIAL|\bFID\b|MOUNTING|MTG|NPTH|PTH_HOLE|MOT$)",
    re.IGNORECASE,
)


@dataclass
class _PadsTerminal:
    pin_num: str
    x_mm: float
    y_mm: float


@dataclass
class _PadsPadInfo:
    width_mm: float = 0.0
    height_mm: float = 0.0
    drill_mm: float = 0.0
    plated: str = "PTH"


@dataclass
class _PadsDecal:
    name: str
    piece_points_by_layer: dict[int, list[tuple[float, float]]] = field(default_factory=dict)
    circle_pieces: list[tuple[int, float, float, float]] = field(default_factory=list)  # (lvl, cx, cy, r)
    terminals: list[_PadsTerminal] = field(default_factory=list)
    pad_stacks: dict[str, _PadsPadInfo] = field(default_factory=dict)  # pin ("0"=default) -> pad info
    piece_count: int = 0

    def pad_for_pin(self, pin_num: str) -> Optional[_PadsPadInfo]:
        return self.pad_stacks.get(pin_num) or self.pad_stacks.get("0")


@dataclass
class _PadsPartPlacement:
    ref_des: str
    part_type: str
    x_mm: float
    y_mm: float
    ori_deg: float
    mirrored: bool  # True -> BOTTOM, False -> TOP


def _try_float(tok: str) -> Optional[float]:
    try:
        return float(tok)
    except (TypeError, ValueError):
        return None


def _try_int(tok: str) -> Optional[int]:
    try:
        return int(tok)
    except (TypeError, ValueError):
        return None


def _detect_pads_scale(header_line: str, pcb_units_code: Optional[int]) -> tuple[float, str]:
    """Return ``(scale_to_mm, unit_label)`` from the PADS ASCII header and *PCB* UNITS."""
    hdr = header_line.upper()
    if "BASIC" in hdr:
        return _PADS_BASIC_TO_MM, "BASIC"
    if "METRIC" in hdr or "-MM!" in hdr:
        return 1.0, "METRIC"
    if "MILS" in hdr:
        return 0.0254, "MILS"
    if "INCHES" in hdr or "INCH" in hdr:
        return 25.4, "INCHES"
    if pcb_units_code == 0:
        return 0.0254, "MILS"
    if pcb_units_code == 2:
        return 25.4, "INCHES"
    return 1.0, "METRIC"


def _parse_dimension_to_mm(raw_val: str, default_scale: float) -> Optional[float]:
    """Parse a PADS attribute dimension string (e.g. '2.5mm', '100mil', '3750000dbunit', '1.8')."""
    s = raw_val.strip().strip('"').strip()
    if not s:
        return None
    m = re.match(r"^([+-]?\d+(?:\.\d+)?(?:[eE][+-]?\d+)?)\s*([A-Za-z\"']*)$", s)
    if not m:
        return None
    num = _try_float(m.group(1))
    if num is None or num < 0.0:
        return None
    unit = m.group(2).lower()
    if unit == "mm":
        return num
    if unit in ("mil", "mils", "th", "thou"):
        return num * 0.0254
    if unit in ("in", "inch", "inches", '"'):
        return num * 25.4
    if unit in ("dbunit", "dbu", "basic"):
        return num * _PADS_BASIC_TO_MM
    if unit == "cm":
        return num * 10.0
    if unit == "um":
        return num * 0.001
    if unit == "":
        # Bare numeric height: if huge (> 500) in BASIC files, interpret as DBU; else mm
        if default_scale < 1e-3 and num > 500.0:
            return num * default_scale
        return num
    return None


def _sample_pads_arc(
    x0: float,
    y0: float,
    begin_deg: float,
    delta_deg: float,
    bx0: float,
    by0: float,
    bx1: float,
    by1: float,
    out_pts: list[tuple[float, float]],
) -> None:
    """Append sampled points along a PADS arc segment for accurate 2D bounding boxes."""
    cx = 0.5 * (bx0 + bx1)
    cy = 0.5 * (by0 + by1)
    r = 0.5 * max(abs(bx1 - bx0), abs(by1 - by0))
    if r <= 1e-6:
        out_pts.append((x0, y0))
        return
    steps = max(4, int(math.ceil(abs(delta_deg) / 22.5)))
    for k in range(steps + 1):
        ang = math.radians(begin_deg + delta_deg * (k / steps))
        out_pts.append((cx + r * math.cos(ang), cy + r * math.sin(ang)))


def _pads_piece_to_idf_loop(
    piece_type: str,
    ox: float,
    oy: float,
    vertex_lines: list[str],
    scale: float,
) -> Optional[list[tuple[float, float, float]]]:
    """Convert a PADS closed piece (CLOSED / BRDCUT / BRDCCO / CUTOUT / CIRCLE) to an IDF loop in mm."""
    if not vertex_lines:
        return None

    ptype = piece_type.upper()
    if ptype in ("CIRCLE", "KPTCIR", "COPCIR"):
        if len(vertex_lines) < 2:
            return None
        t0 = vertex_lines[0].split()
        t1 = vertex_lines[1].split()
        if len(t0) < 2 or len(t1) < 2:
            return None
        x0, y0 = _try_float(t0[0]), _try_float(t0[1])
        x1, y1 = _try_float(t1[0]), _try_float(t1[1])
        if None in (x0, y0, x1, y1):
            return None
        px0, py0 = ox + x0 * scale, oy + y0 * scale
        px1, py1 = ox + x1 * scale, oy + y1 * scale
        cx, cy = 0.5 * (px0 + px1), 0.5 * (py0 + py1)
        if math.hypot(px1 - cx, py1 - cy) <= 1e-4:
            return None
        return [(cx, cy, 0.0), (px1, py1, 360.0)]

    # Polygon / closed contour with optional circular arcs on vertex i (arc from i -> i+1)
    raw_verts: list[tuple[float, float, float]] = []  # (x_mm, y_mm, outgoing_delta_deg)
    for vl in vertex_lines:
        toks = vl.split()
        if len(toks) < 2:
            continue
        vx = _try_float(toks[0])
        vy = _try_float(toks[1])
        if vx is None or vy is None:
            continue
        delta_deg = 0.0
        if len(toks) >= 4:
            da = _try_float(toks[3])
            if da is not None and abs(da) > 1e-3:
                delta_deg = da / 10.0  # PADS stores angles in tenths of a degree
        raw_verts.append((ox + vx * scale, oy + vy * scale, delta_deg))

    if len(raw_verts) < 2:
        return None

    # Special case: 2 vertices forming a full circle via two 180-deg arcs or one 360-deg arc
    if len(raw_verts) == 2 and abs(abs(raw_verts[0][2]) - 360.0) < 1.0:
        cx = 0.5 * (raw_verts[0][0] + raw_verts[1][0])
        cy = 0.5 * (raw_verts[0][1] + raw_verts[1][1])
        return [(cx, cy, 0.0), (raw_verts[1][0], raw_verts[1][1], 360.0)]

    # Convert PADS outgoing arc angle on vertex i -> IDF incoming arc angle on vertex i+1
    idf_pts: list[tuple[float, float, float]] = [(raw_verts[0][0], raw_verts[0][1], 0.0)]
    for idx in range(1, len(raw_verts)):
        prev_delta = raw_verts[idx - 1][2]
        vx, vy, _ = raw_verts[idx]
        # Avoid degenerate 360-deg arc between coincident points
        if abs(abs(prev_delta) - 360.0) < 1e-2:
            prev_delta = 0.0
        idf_pts.append((vx, vy, prev_delta))

    # Close loop if final vertex does not repeat first vertex
    if math.hypot(raw_verts[-1][0] - raw_verts[0][0], raw_verts[-1][1] - raw_verts[0][1]) > 1e-4:
        closing_delta = raw_verts[-1][2]
        if abs(abs(closing_delta) - 360.0) < 1e-2:
            closing_delta = 0.0
        idf_pts.append((raw_verts[0][0], raw_verts[0][1], closing_delta))

    return idf_pts if len(idf_pts) >= 3 else None


def _parse_pad_stack_line(toks: list[str], scale: float) -> Optional[_PadsPadInfo]:
    """Parse one PADS *PARTDECAL* PAD stack line (preferring level -2 mounted side)."""
    if len(toks) < 3:
        return None
    size = _try_float(toks[1])
    if size is None:
        return None
    shape = toks[2].upper()
    size_mm = abs(size) * scale

    w_mm = size_mm
    h_mm = size_mm
    drill_mm = 0.0
    plated = "PTH"

    if shape == "R":
        # LEVEL SIZE R [DRILL [P|N]]
        if len(toks) >= 4:
            dr = _try_float(toks[3])
            if dr is not None:
                drill_mm = abs(dr) * scale
        if len(toks) >= 5 and toks[4].upper() == "N":
            plated = "NPTH"
    elif shape in ("S", "A"):
        # LEVEL SIZE S ORI [DRILL [P|N]]  or  LEVEL SIZE A IDIA [DRILL [P|N]]
        if len(toks) >= 5:
            dr = _try_float(toks[4])
            if dr is not None:
                drill_mm = abs(dr) * scale
        if len(toks) >= 6 and toks[5].upper() == "N":
            plated = "NPTH"
    elif shape in ("RF", "OF", "RT", "OT"):
        # LEVEL SIZE RF FINORI FINLEN FINOFF [CORNERRAD] [DRILL [P|N ...]]
        # LEVEL SIZE OF FINORI FINLEN FINOFF [DRILL [P|N [SLOTORI SLOTLEN SLOTOFF]]]
        fin_ori = _try_float(toks[3]) if len(toks) >= 4 else 0.0
        fin_len = _try_float(toks[4]) if len(toks) >= 5 else size
        fin_len_mm = abs(fin_len) * scale if fin_len is not None else size_mm
        ori_deg = fin_ori if fin_ori is not None else 0.0
        rad = math.radians(ori_deg)
        c, s = abs(math.cos(rad)), abs(math.sin(rad))
        w_mm = fin_len_mm * c + size_mm * s
        h_mm = fin_len_mm * s + size_mm * c

        if shape in ("OF", "OT"):
            if len(toks) >= 7:
                dr = _try_float(toks[6])
                if dr is not None:
                    drill_mm = abs(dr) * scale
            if len(toks) >= 8 and toks[7].upper() == "N":
                plated = "NPTH"
        else:
            # RF: toks[6] = corner radius, toks[7] = drill, toks[8] = plated
            if len(toks) >= 8:
                dr = _try_float(toks[7])
                if dr is not None:
                    drill_mm = abs(dr) * scale
            if len(toks) >= 9 and toks[8].upper() == "N":
                plated = "NPTH"

    return _PadsPadInfo(width_mm=w_mm, height_mm=h_mm, drill_mm=drill_mm, plated=plated)


def _infer_component_height_mm(
    part_type: str,
    decal_name: str,
    width_mm: float,
    depth_mm: float,
    is_pure_hole: bool,
) -> float:
    """Estimate a realistic component height (mm) when PADS .asc lacks Geometry.Height."""
    if is_pure_hole:
        return 0.0
    combined = f"{part_type} {decal_name}".upper()
    if _NON_COMPONENT_RE.search(combined):
        return 0.0
    if any(tok in combined for tok in ("TP-SMD", "TP_", "TESTPOINT", "TEST_POINT", "FID")):
        return 0.15

    # Standard metric/imperial chip passives (resistors, capacitors, LEDs)
    if re.search(r"(?<![0-9])(0201|0603M)(?![0-9])", combined):
        return 0.30
    if re.search(r"(?<![0-9])(0402|1005)(?![0-9])", combined):
        return 0.50
    if re.search(r"(?<![0-9])(0603|1608)(?![0-9])", combined):
        return 0.85
    if re.search(r"(?<![0-9])(0805|2012)(?![0-9])", combined):
        return 1.25
    if re.search(r"(?<![0-9])(1206|3216)(?![0-9])", combined):
        return 1.65
    if re.search(r"(?<![0-9])(1210|3225|1812|4532)(?![0-9])", combined):
        return 2.20

    # Standard semiconductor & passive packages
    if "SC-70" in combined or "SC70" in combined or "SOT-323" in combined:
        return 1.00
    if "SOT-23" in combined or "SOT23" in combined:
        return 1.15
    if "SOT-223" in combined or "SOT-89" in combined:
        return 1.60
    if "QFN" in combined or "DFN" in combined or "WSON" in combined or "VSON" in combined:
        return 0.90
    if "SOIC" in combined or "SOP" in combined or "SSOP" in combined or "TSSOP" in combined:
        return 1.75
    if "QFP" in combined or "LQFP" in combined or "TQFP" in combined:
        return 1.60
    if "BGA" in combined:
        return 1.40
    if "SMA" in combined or "DO-214AC" in combined:
        return 2.40
    if "SMB" in combined or "DO-214AA" in combined:
        return 2.50
    if "SMC" in combined or "DO-214AB" in combined:
        return 2.60
    if "HEADER" in combined or "HDR" in combined or "CONN" in combined or "XT60" in combined:
        return min(max(3.5, 0.45 * min(width_mm, depth_mm)), 10.0)
    if "IND" in combined or "MAPI" in combined or "CHOKE" in combined:
        return min(max(1.8, 0.45 * min(width_mm, depth_mm)), 6.0)

    # Generic proportional estimate bounded cleanly for small vs large packages
    min_dim = max(0.4, min(width_mm, depth_mm))
    return round(min(max(0.6, 0.45 * min_dim), 5.0), 2)


def _point_in_bbox(x: float, y: float, bbox: tuple[float, float, float, float], margin: float = 0.0) -> bool:
    return (
        bbox[0] + margin <= x <= bbox[2] - margin
        and bbox[1] + margin <= y <= bbox[3] - margin
    )


def parse_pads_asc(asc_path: str | Path) -> IdfBoardData:
    """Parse a PADS PowerPCB / PADS Layout ASCII (.asc) file into ``IdfBoardData`` (mm)."""
    from simple_3d_step.core.idf_parser import (
        IdfBoardData,
        IdfDrilledHole,
        IdfFootprint,
        IdfPlacement,
        _outline_points_to_bbox,
    )

    path = Path(asc_path)
    text = path.read_text(encoding="utf-8", errors="replace")
    lines = text.splitlines()

    header_line = ""
    for raw in lines[:20]:
        s = raw.strip()
        if s:
            header_line = s
            break

    pcb_units_code: Optional[int] = None
    job_name = ""

    # First pass (fast header scan of *PCB* before *LINES*) for units & jobname
    in_pcb = False
    for raw in lines[:120]:
        s = raw.strip()
        if s.startswith("*PCB*"):
            in_pcb = True
            continue
        if in_pcb and s.startswith("*") and not s.startswith("*REMARK*"):
            break
        if in_pcb and s:
            toks = s.split()
            if toks[0].upper() == "UNITS" and len(toks) >= 2:
                pcb_units_code = _try_int(toks[1])
            elif toks[0].upper() == "JOBNAME" and len(toks) >= 2:
                job_name = Path(toks[1]).stem

    scale, unit_label = _detect_pads_scale(header_line, pcb_units_code)

    data = IdfBoardData(
        bdf_path=path.resolve(),
        ldf_path=None,
        idf_version=f"PADS-ASC ({unit_label})",
        board_name=job_name or path.stem,
    )

    # Structures accumulated across sections
    board_outer_loops: list[list[tuple[float, float, float]]] = []
    board_cutout_loops: list[list[tuple[float, float, float]]] = []
    # Potential hollow circular cutouts: keepout circles on layer 0 + drawing circles
    keepout_circles: list[tuple[float, float, float]] = []  # (cx, cy, r)
    drawing_circles: list[tuple[float, float, float]] = []  # (cx, cy, r)

    decals: dict[str, _PadsDecal] = {}
    parttype_to_decal: dict[str, str] = {}
    raw_parts: list[_PadsPartPlacement] = []

    layer_names: dict[int, str] = {}
    total_layer_thickness_raw = 0.0
    total_copper_thickness_raw = 0.0
    part_heights_mm: dict[str, float] = {}       # ref_des.upper() -> height_mm
    parttype_heights_mm: dict[str, float] = {}   # part_type.upper() -> height_mm
    decal_heights_mm: dict[str, float] = {}      # decal.upper() -> height_mm

    n_lines = len(lines)
    i = 0
    section = ""

    while i < n_lines:
        raw = lines[i]
        s = raw.strip()
        if not s:
            i += 1
            continue

        # Detect top-level *SECTION* markers
        if s.startswith("*") and not s.startswith("*REMARK*"):
            tok0 = s.split()[0].upper()
            if tok0 == "*END*":
                break
            section = tok0
            i += 1
            continue

        if s.startswith("*REMARK*"):
            i += 1
            continue

        # ------------------------------------------------------------------
        # *LINES*: board outline, board cutouts, circular keepouts/drawings
        # ------------------------------------------------------------------
        if section == "*LINES*":
            toks = s.split()
            if len(toks) >= 6 and toks[1].upper() in _LINES_ITEM_TYPES:
                itype = toks[1].upper()
                # Support optional unit flag token ("I"/"M") after TYPE
                idx_off = 2
                item_scale = scale
                if toks[2].upper() in ("I", "M") and len(toks) >= 7:
                    idx_off = 3
                ox_raw = _try_float(toks[idx_off])
                oy_raw = _try_float(toks[idx_off + 1])
                npieces = _try_int(toks[idx_off + 2])
                if ox_raw is not None and oy_raw is not None and npieces is not None and npieces >= 0:
                    ox, oy = ox_raw * item_scale, oy_raw * item_scale
                    j = i + 1
                    if j < n_lines and lines[j].strip().startswith(".REUSE."):
                        j += 1
                    for p_idx in range(npieces):
                        if j >= n_lines:
                            break
                        ptoks = lines[j].split()
                        if not ptoks:
                            break
                        ptype = ptoks[0].upper()
                        ncorners = _try_int(ptoks[1]) if len(ptoks) >= 2 else None
                        if ncorners is None or ncorners < 0:
                            break
                        lvl = _try_int(ptoks[3]) if len(ptoks) >= 4 else -1
                        restr = ptoks[4].upper() if len(ptoks) >= 5 else ""
                        v_start = j + 1
                        v_end = min(n_lines, v_start + ncorners)
                        vlines = lines[v_start:v_end]

                        if itype == "BOARD":
                            loop = _pads_piece_to_idf_loop(ptype, ox, oy, vlines, item_scale)
                            if loop is not None:
                                if p_idx == 0 and ptype not in ("BRDCCO", "CUTOUT"):
                                    board_outer_loops.append(loop)
                                else:
                                    board_cutout_loops.append(loop)
                        elif itype in ("BRDCUT", "BRDCCO", "CUTOUT"):
                            loop = _pads_piece_to_idf_loop(ptype, ox, oy, vlines, item_scale)
                            if loop is not None:
                                board_cutout_loops.append(loop)
                        elif itype == "KEEPOUT" and ptype == "KPTCIR" and lvl == 0 and "C" in restr:
                            loop = _pads_piece_to_idf_loop(ptype, ox, oy, vlines, item_scale)
                            if loop and len(loop) == 2:
                                cx, cy, _ = loop[0]
                                rx, ry, _ = loop[1]
                                r = math.hypot(rx - cx, ry - cy)
                                if r >= 2.0:
                                    keepout_circles.append((cx, cy, r))
                        elif itype == "LINES" and ptype == "CIRCLE":
                            loop = _pads_piece_to_idf_loop(ptype, ox, oy, vlines, item_scale)
                            if loop and len(loop) == 2:
                                cx, cy, _ = loop[0]
                                rx, ry, _ = loop[1]
                                r = math.hypot(rx - cx, ry - cy)
                                if r >= 2.0:
                                    drawing_circles.append((cx, cy, r))

                        j = v_end
                    i = j
                    continue
            i += 1
            continue

        # ------------------------------------------------------------------
        # *PARTDECAL*: footprint 2D geometry, terminals, and drill pad stacks
        # ------------------------------------------------------------------
        if section == "*PARTDECAL*":
            toks = s.split()
            # Header: NAME UNITS ORIX ORIY PIECES TERMINALS STACKS TEXT LABELS
            if len(toks) >= 8 and toks[1].upper() in ("I", "M"):
                d_name = toks[0]
                npieces = _try_int(toks[4]) or 0
                nterms = _try_int(toks[5]) or 0
                nstacks = _try_int(toks[6]) or 0
                ntext = _try_int(toks[7]) or 0
                nlabels = _try_int(toks[8]) if len(toks) >= 9 else 0
                nlabels = nlabels or 0

                decal = _PadsDecal(name=d_name, piece_count=npieces)
                j = i + 1

                # 1. Read PIECES graphic blocks
                for _ in range(npieces):
                    while j < n_lines and not lines[j].strip():
                        j += 1
                    if j >= n_lines:
                        break
                    ptoks = lines[j].split()
                    if not ptoks or ptoks[0].upper() not in _PIECE_TYPES:
                        break
                    ptype = ptoks[0].upper()
                    ncorners = _try_int(ptoks[1]) or 0
                    lvl = _try_int(ptoks[3]) if len(ptoks) >= 4 else 0
                    lvl = 0 if lvl is None else lvl
                    v_start = j + 1
                    v_end = min(n_lines, v_start + ncorners)
                    vlines = lines[v_start:v_end]

                    pts_list = decal.piece_points_by_layer.setdefault(lvl, [])
                    if ptype in ("CIRCLE", "COPCIR") and len(vlines) >= 2:
                        t0, t1 = vlines[0].split(), vlines[1].split()
                        if len(t0) >= 2 and len(t1) >= 2:
                            x0, y0 = _try_float(t0[0]), _try_float(t0[1])
                            x1, y1 = _try_float(t1[0]), _try_float(t1[1])
                            if None not in (x0, y0, x1, y1):
                                cx = 0.5 * (x0 + x1) * scale
                                cy = 0.5 * (y0 + y1) * scale
                                r = 0.5 * math.hypot((x1 - x0) * scale, (y1 - y0) * scale)
                                if r > 1e-4:
                                    decal.circle_pieces.append((lvl, cx, cy, r))
                                    pts_list.extend([
                                        (cx - r, cy - r),
                                        (cx + r, cy + r),
                                    ])
                    else:
                        for vl in vlines:
                            vt = vl.split()
                            if len(vt) < 2:
                                continue
                            vx, vy = _try_float(vt[0]), _try_float(vt[1])
                            if vx is None or vy is None:
                                continue
                            vx_mm, vy_mm = vx * scale, vy * scale
                            pts_list.append((vx_mm, vy_mm))
                            if len(vt) >= 8:
                                ba = _try_float(vt[2])
                                da = _try_float(vt[3])
                                bx0 = _try_float(vt[4])
                                by0 = _try_float(vt[5])
                                bx1 = _try_float(vt[6])
                                by1 = _try_float(vt[7])
                                if None not in (ba, da, bx0, by0, bx1, by1) and abs(da) > 1e-3:
                                    _sample_pads_arc(
                                        vx_mm,
                                        vy_mm,
                                        ba / 10.0,
                                        da / 10.0,
                                        bx0 * scale,
                                        by0 * scale,
                                        bx1 * scale,
                                        by1 * scale,
                                        pts_list,
                                    )
                    j = v_end

                # 2. Skip TEXT (3 lines each) and LABELS (3 lines each)
                skip_text_lines = (ntext + nlabels) * 3
                skipped = 0
                while j < n_lines and skipped < skip_text_lines:
                    # Stop early if we hit terminal or PAD block
                    lj_s = lines[j].strip()
                    if lj_s.startswith("T") and len(lj_s) > 1 and (lj_s[1] == "-" or lj_s[1].isdigit() or lj_s[1] == " "):
                        toks_chk = lj_s.split()
                        if len(toks_chk) >= 4 and (toks_chk[0] == "T" or _try_float(toks_chk[0][1:]) is not None):
                            break
                    if lj_s.startswith("PAD "):
                        break
                    j += 1
                    skipped += 1

                # 3. Read TERMINALS (lines starting with T<x> or T <x>)
                terms_read = 0
                while j < n_lines and terms_read < nterms:
                    lj_s = lines[j].strip()
                    if not lj_s:
                        j += 1
                        continue
                    if lj_s.startswith("PAD ") or lj_s.startswith("*"):
                        break
                    tt = lj_s.split()
                    if tt[0] == "T" and len(tt) >= 6:
                        tx = _try_float(tt[1])
                        ty = _try_float(tt[2])
                        pnum = tt[5]
                        if tx is not None and ty is not None:
                            decal.terminals.append(_PadsTerminal(pnum, tx * scale, ty * scale))
                            terms_read += 1
                    elif tt[0].startswith("T") and len(tt) >= 5:
                        tx = _try_float(tt[0][1:])
                        ty = _try_float(tt[1])
                        pnum = tt[4]
                        if tx is not None and ty is not None:
                            decal.terminals.append(_PadsTerminal(pnum, tx * scale, ty * scale))
                            terms_read += 1
                    j += 1

                # 4. Read PAD STACKS
                stacks_read = 0
                while j < n_lines and stacks_read < nstacks:
                    lj_s = lines[j].strip()
                    if not lj_s:
                        j += 1
                        continue
                    if lj_s.startswith("*"):
                        break
                    pt = lj_s.split()
                    if pt[0].upper() == "PAD" and len(pt) >= 3:
                        pin_key = pt[1]
                        slines = _try_int(pt[2]) or 0
                        best_pad: Optional[_PadsPadInfo] = None
                        for k in range(j + 1, min(n_lines, j + 1 + slines)):
                            st = lines[k].split()
                            if not st:
                                continue
                            lvl_tok = st[0]
                            info = _parse_pad_stack_line(st, scale)
                            if info is None:
                                continue
                            # Mounted side (-2) carries authoritative pad size & drill diameter
                            if lvl_tok == "-2":
                                best_pad = info
                                break
                            if best_pad is None or info.drill_mm > best_pad.drill_mm:
                                best_pad = info
                        if best_pad is not None:
                            decal.pad_stacks[pin_key] = best_pad
                        j += 1 + slines
                        stacks_read += 1
                        continue
                    # Stop if next decal header begins unexpectedly
                    if len(pt) >= 8 and pt[1].upper() in ("I", "M"):
                        break
                    j += 1

                decals[d_name.upper()] = decal
                i = j
                continue
            i += 1
            continue

        # ------------------------------------------------------------------
        # *PARTTYPE*: maps part type name -> primary decal name
        # ------------------------------------------------------------------
        if section == "*PARTTYPE*":
            toks = s.split()
            if len(toks) >= 2 and not toks[0].upper().startswith(("GATE", "SIGPIN", "SWAP")):
                # Standard part type header has >= 7 tokens: NAME DECAL UNITS ...
                if len(toks) >= 7:
                    parttype_to_decal[toks[0].upper()] = toks[1].upper()
            i += 1
            continue

        # ------------------------------------------------------------------
        # *PART*: component placements
        # ------------------------------------------------------------------
        if section == "*PART*":
            toks = s.split()
            # REFNM PTYPENM X Y ORI GLUE MIRROR ALT CLSTID CLSTATTR BROTHERID LABELS
            if (
                len(toks) >= 12
                and toks[5].upper() in ("U", "G")
                and toks[6].upper() in ("N", "M")
            ):
                ref_des = toks[0]
                part_type = toks[1]
                px = _try_float(toks[2])
                py = _try_float(toks[3])
                ori = _try_float(toks[4])
                nlabels = _try_int(toks[11]) or 0
                if px is not None and py is not None and ori is not None:
                    raw_parts.append(
                        _PadsPartPlacement(
                            ref_des=ref_des,
                            part_type=part_type,
                            x_mm=px * scale,
                            y_mm=py * scale,
                            ori_deg=ori,
                            mirrored=(toks[6].upper() == "M"),
                        )
                    )
                j = i + 1
                if j < n_lines and lines[j].strip().startswith(".REUSE."):
                    j += 1
                i = j + 3 * max(0, nlabels)
                continue
            i += 1
            continue

        # ------------------------------------------------------------------
        # *MISC*: layer stackup thickness, layer names, Geometry.Height attributes
        # ------------------------------------------------------------------
        if section == "*MISC*":
            if s == "LAYER DATA":
                j = i + 1
                depth = 0
                cur_layer: Optional[int] = None
                while j < n_lines:
                    ls = lines[j].strip()
                    if ls == "{":
                        depth += 1
                    elif ls == "}":
                        depth -= 1
                        if depth <= 0:
                            j += 1
                            break
                        if depth == 1:
                            cur_layer = None
                    elif ls.startswith("LAYER ") and len(ls.split()) == 2:
                        lnum = _try_int(ls.split()[1])
                        if lnum is not None:
                            cur_layer = lnum
                    elif cur_layer is not None:
                        if ls.startswith("LAYER_NAME "):
                            layer_names[cur_layer] = ls[11:].strip()
                        elif ls.startswith("LAYER_THICKNESS "):
                            val = _try_float(ls.split()[1])
                            if val is not None and val > 0.0:
                                total_layer_thickness_raw += val
                        elif ls.startswith("COPPER_THICKNESS "):
                            val = _try_float(ls.split()[1])
                            if val is not None and val > 0.0:
                                total_copper_thickness_raw += val
                    j += 1
                i = j
                continue

            if s == "ATTRIBUTE VALUES":
                j = i + 1
                depth = 0
                cur_kind = ""
                cur_key = ""
                while j < n_lines:
                    ls = lines[j].strip()
                    if ls == "{":
                        depth += 1
                    elif ls == "}":
                        depth -= 1
                        if depth <= 0:
                            j += 1
                            break
                        if depth == 1:
                            cur_kind = ""
                            cur_key = ""
                    elif depth == 1:
                        # e.g. "PART U1", "PARTTYPE C2012", "DECAL SOIC-8"
                        at = ls.split(None, 1)
                        if len(at) == 2 and at[0].upper() in ("PART", "PARTTYPE", "DECAL", "PARTDECAL"):
                            cur_kind = at[0].upper()
                            cur_key = at[1].strip().upper()
                    elif depth == 2 and cur_kind and cur_key:
                        at = ls.split(None, 1)
                        if len(at) == 2:
                            aname = at[0].strip('"').upper()
                            if aname in ("GEOMETRY.HEIGHT", "HEIGHT", "COMP_HEIGHT", "COMPONENT_HEIGHT"):
                                h_mm = _parse_dimension_to_mm(at[1], scale)
                                if h_mm is not None:
                                    if cur_kind == "PART":
                                        part_heights_mm[cur_key] = h_mm
                                    elif cur_kind == "PARTTYPE":
                                        parttype_heights_mm[cur_key] = h_mm
                                    else:
                                        decal_heights_mm[cur_key] = h_mm
                    j += 1
                i = j
                continue

            i += 1
            continue

        # Skip other sections (*ROUTE*, *SIGNAL*, *POUR*, *TEXT*, *VIA*, etc.) quickly
        i += 1

    # ------------------------------------------------------------------
    # Assemble IdfBoardData
    # ------------------------------------------------------------------

    # 1. Board thickness from stackup (default 1.6 mm if unspecified or implausible)
    stackup_mm = (total_layer_thickness_raw + total_copper_thickness_raw) * scale
    if 0.1 <= stackup_mm <= 20.0:
        data.board_thickness_mm = round(stackup_mm, 4)

    # 2. Board outer outline & internal cutouts
    loop_id = 0
    if board_outer_loops:
        # Pick largest-area outer loop as loop 0; any additional loops become cutouts
        best_idx = 0
        best_area = -1.0
        for idx, lp in enumerate(board_outer_loops):
            recs = [(0, x, y, a) for x, y, a in lp]
            bb = _outline_points_to_bbox(recs, 1.0, outer_loop_only=False)
            if bb is not None:
                area = (bb[2] - bb[0]) * (bb[3] - bb[1])
                if area > best_area:
                    best_area = area
                    best_idx = idx
        data.board_outline_loops[0] = board_outer_loops[best_idx]
        loop_id = 1
        for idx, lp in enumerate(board_outer_loops):
            if idx != best_idx:
                data.board_outline_loops[loop_id] = lp
                loop_id += 1

    for cut_lp in board_cutout_loops:
        data.board_outline_loops[loop_id] = cut_lp
        loop_id += 1

    # Compute outer board bbox
    if 0 in data.board_outline_loops:
        outer_recs = [(0, x, y, a) for x, y, a in data.board_outline_loops[0]]
        data.board_bbox_xy = _outline_points_to_bbox(outer_recs, 1.0, outer_loop_only=False)

    # Hollow-board circular cutout heuristic: if a circular keepout (KPTCIR, level 0, C)
    # strictly inside the board encloses zero placed components and matches a concentric
    # drawing circle (or stands alone), emit that circle as a board cutout loop.
    if data.board_bbox_xy is not None and keepout_circles:
        for kcx, kcy, kr in keepout_circles:
            if not _point_in_bbox(kcx, kcy, data.board_bbox_xy, margin=kr * 0.5):
                continue
            # Prefer a concentric drawing circle (actual mechanical cutout diameter inside keepout)
            cut_r = kr
            matched_draw = False
            for dcx, dcy, dr in drawing_circles:
                if math.hypot(dcx - kcx, dcy - kcy) <= 0.5 and 0.5 * kr <= dr <= kr + 0.5:
                    cut_r = dr
                    matched_draw = True
                    break
            if not matched_draw:
                continue
            # Confirm no placed component lies strictly inside the circular cutout
            has_part_inside = any(
                math.hypot(p.x_mm - kcx, p.y_mm - kcy) < cut_r - 0.5
                for p in raw_parts
            )
            if not has_part_inside:
                data.board_outline_loops[loop_id] = [(kcx, kcy, 0.0), (kcx + cut_r, kcy, 360.0)]
                loop_id += 1

    # 3. Identify body/assembly/mechanical layer indices from LAYER DATA names
    body_layers: set[int] = {15, 19, 27, 30}
    silk_layers: set[int] = {0, 26, 29}
    for lnum, lname in layer_names.items():
        lu = lname.upper()
        if any(k in lu for k in ("SILK", "MARKING")):
            silk_layers.add(lnum)
            body_layers.discard(lnum)
        elif any(k in lu for k in ("COMPONENT SHAPE", "ASSEMBLY", "COURTYARD", "MECHANICAL")):
            body_layers.add(lnum)

    # 4. Build IdfFootprint entries for every part_type / decal
    pure_hole_decals: set[str] = set()

    def _build_decal_footprint(
        pkg_name: str,
        part_num: str,
        decal: Optional[_PadsDecal],
        override_height: Optional[float] = None,
    ) -> tuple[Optional[IdfFootprint], bool]:
        if decal is None:
            return None, False

        # Detect pure mounting / mechanical hole decals (no body graphics, 1 drilled pin >= 1.5mm)
        is_pure_hole = False
        if decal.piece_count == 0 and len(decal.terminals) == 1:
            pinfo = decal.pad_for_pin(decal.terminals[0].pin_num)
            if pinfo is not None and pinfo.drill_mm >= 1.5:
                is_pure_hole = True

        # Collect pad extents
        pad_pts: list[tuple[float, float]] = []
        for term in decal.terminals:
            pinfo = decal.pad_for_pin(term.pin_num)
            hw = 0.5 * pinfo.width_mm if pinfo and pinfo.width_mm > 0 else 0.25
            hh = 0.5 * pinfo.height_mm if pinfo and pinfo.height_mm > 0 else 0.25
            pad_pts.append((term.x_mm - hw, term.y_mm - hh))
            pad_pts.append((term.x_mm + hw, term.y_mm + hh))

        # Prefer body/assembly/mechanical outline layers; fall back to silkscreen/all-layers
        body_pts: list[tuple[float, float]] = []
        for lvl, pts in decal.piece_points_by_layer.items():
            if lvl in body_layers:
                body_pts.extend(pts)

        if body_pts:
            all_pts = body_pts + pad_pts
        else:
            silk_pts: list[tuple[float, float]] = []
            for lvl, pts in decal.piece_points_by_layer.items():
                if lvl in silk_layers:
                    silk_pts.extend(pts)
            if silk_pts:
                all_pts = silk_pts + pad_pts
            else:
                # Any other layer graphics + pads
                other_pts: list[tuple[float, float]] = []
                for pts in decal.piece_points_by_layer.values():
                    other_pts.extend(pts)
                all_pts = other_pts + pad_pts

        if not all_pts:
            return None, is_pure_hole

        xs = [p[0] for p in all_pts]
        ys = [p[1] for p in all_pts]
        xmin, xmax = min(xs), max(xs)
        ymin, ymax = min(ys), max(ys)
        w = xmax - xmin
        d = ymax - ymin

        # Check if decal is a purely circular body (e.g. radial electrolytic capacitor)
        is_circle = False
        ccx, ccy, crad = 0.0, 0.0, 0.0
        if decal.circle_pieces and len(decal.circle_pieces) == 1 and decal.piece_count <= 2:
            _, ccx, ccy, crad = decal.circle_pieces[0]
            if crad > 0.2 and abs(w - 2.0 * crad) < 0.5 and abs(d - 2.0 * crad) < 0.5:
                is_circle = True

        if override_height is not None and override_height > 0.0:
            height_mm = override_height
        else:
            height_mm = _infer_component_height_mm(part_num, decal.name, w, d, is_pure_hole)

        fp = IdfFootprint(
            geometry_name=pkg_name,
            part_number=part_num,
            height_mm=max(0.0, height_mm),
            xmin_mm=xmin,
            ymin_mm=ymin,
            xmax_mm=xmax,
            ymax_mm=ymax,
            is_mechanical=is_pure_hole,
            is_circle=is_circle,
            circle_cx_mm=ccx,
            circle_cy_mm=ccy,
            circle_radius_mm=crad,
        )
        return fp, is_pure_hole

    # Pre-build footprints keyed by (part_type, part_type)
    for pt_up, dec_up in parttype_to_decal.items():
        dec = decals.get(dec_up)
        h_ov = parttype_heights_mm.get(pt_up) or decal_heights_mm.get(dec_up)
        fp, is_hole = _build_decal_footprint(pt_up, pt_up, dec, override_height=h_ov)
        if is_hole:
            pure_hole_decals.add(pt_up)
        if fp is not None:
            data.footprints[(pt_up, pt_up)] = fp
            data.footprints_by_geom.setdefault(pt_up, fp)

    for dec_up, dec in decals.items():
        if dec_up not in data.footprints_by_geom:
            h_ov = decal_heights_mm.get(dec_up)
            fp, is_hole = _build_decal_footprint(dec_up, dec_up, dec, override_height=h_ov)
            if is_hole:
                pure_hole_decals.add(dec_up)
            if fp is not None:
                data.footprints[(dec_up, dec_up)] = fp
                data.footprints_by_geom.setdefault(dec_up, fp)

    # 5. Process component placements & extract drilled holes from pad stacks
    seen_holes: set[tuple[int, int, int]] = set()
    for part in raw_parts:
        pt_up = part.part_type.upper()
        dec_up = parttype_to_decal.get(pt_up, pt_up)
        dec = decals.get(dec_up)

        # Extract drilled through-holes using PADS exact transform:
        #   TOP:    (wx, wy) = (px, py) + R(ori) * (tx, ty)
        #   BOTTOM: (wx, wy) = (px, py) + MirrorX(R(ori) * (tx, ty))
        if dec is not None and dec.terminals:
            rad = math.radians(part.ori_deg)
            c, s = math.cos(rad), math.sin(rad)
            is_hole_part = pt_up in pure_hole_decals or dec_up in pure_hole_decals
            for term in dec.terminals:
                pinfo = dec.pad_for_pin(term.pin_num)
                if pinfo is None or pinfo.drill_mm <= 0.02:
                    continue
                rx = term.x_mm * c - term.y_mm * s
                ry = term.x_mm * s + term.y_mm * c
                if part.mirrored:
                    rx = -rx
                hx = part.x_mm + rx
                hy = part.y_mm + ry
                hkey = (int(round(hx * 100)), int(round(hy * 100)), int(round(pinfo.drill_mm * 100)))
                if hkey not in seen_holes:
                    seen_holes.add(hkey)
                    data.drilled_holes.append(
                        IdfDrilledHole(
                            diameter_mm=pinfo.drill_mm,
                            x_mm=hx,
                            y_mm=hy,
                            plating=pinfo.plated,
                            associated_part="BOARD" if is_hole_part else part.ref_des,
                            hole_type="MTG" if is_hole_part else "PIN",
                        )
                    )

        # Skip pure mounting-hole decals from component placements (their drill holes are recorded above)
        if pt_up in pure_hole_decals or dec_up in pure_hole_decals:
            continue

        # Handle per-part Geometry.Height override if present in *MISC* ATTRIBUTE VALUES
        part_h_ov = part_heights_mm.get(part.ref_des.upper())
        pkg_key = part.part_type
        pn_key = part.part_type
        if part_h_ov is not None and part_h_ov > 0.0 and dec is not None:
            fp_custom, _ = _build_decal_footprint(
                f"{part.part_type}__{part.ref_des}",
                part.part_type,
                dec,
                override_height=part_h_ov,
            )
            if fp_custom is not None:
                pkg_key = fp_custom.geometry_name
                data.footprints[(pkg_key.upper(), pn_key.upper())] = fp_custom
                data.footprints_by_geom[pkg_key.upper()] = fp_custom

        # PADS BOTTOM transform is MirrorX(R(ori) * p) == R(-ori) * MirrorX(p).
        # Since IDF 3.0 applies R(idf_rot) * MirrorX(p) for BOTTOM side, set idf_rot = (-ori) % 360.
        side = "BOTTOM" if part.mirrored else "TOP"
        idf_rot = ((-part.ori_deg) % 360.0) if part.mirrored else (part.ori_deg % 360.0)

        data.placements.append(
            IdfPlacement(
                package_name=pkg_key,
                part_number=pn_key,
                ref_des=part.ref_des,
                x_mm=part.x_mm,
                y_mm=part.y_mm,
                z_offset_mm=0.0,
                rotation_deg=idf_rot,
                side=side,
                status="PLACED",
            )
        )

    if data.board_bbox_xy is None and data.placements:
        xs = [p.x_mm for p in data.placements]
        ys = [p.y_mm for p in data.placements]
        data.board_bbox_xy = (min(xs), min(ys), max(xs), max(ys))

    return data
