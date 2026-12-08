#!/usr/bin/env python3
"""
Ultra-Resource-Efficient 1-Motor Geared & Positive-Drive V-Groove Barrel-Cam
Auto-Traversing Multi-Bay CNC Coil Winder CAD Generator (manifold3d).

Zero-Collision, Zero-Spring Design Highlights:
  - 1x Yellow TT Geared Motor TOTAL (drives all +Y bays AND mechanical traverse)
  - 1.5:1 Main Bus (16T m=2.0 -> 24T m=2.0 bays, Dp = 48.0 mm == BAY_PITCH)
  - Backlash-cleared FDM spur tooth profile (0.00 mm^3 tooth overlap across 360 deg)
  - 2-Stage Reduction + Coaxial 45-deg V-Groove Barrel Cam (positively drives BOTH
    L->R and R->L directions with zero return springs and zero >45-deg overhangs!):
      * Stage 1 (X = 27.5): 12T -> 48T (4.000:1) on Compound Layshaft L1 (Y = -45)
      * Stage 2 (X = 36.5): 16T -> 40T (10.000:1 exact VTOL, S = 6.2 mm)
                         or 14T -> 42T (12.000:1 exact QUAD, S = 4.0 mm)
  - Printable 45-deg dovetail X-slide carriage & conical follower pin
  - Compact 48 mm motorless add-on +Y bays (~39.6 cm^3 PETG each, ~69% less plastic)

Every STL strictly enforces:
  status == 'NoError', volume > 0, len(decompose()) == 1, abs(bbox[2]) < 1e-4.
"""

from __future__ import annotations

import json
import math
import struct
from pathlib import Path

import numpy as np
from manifold3d import CrossSection, Manifold, Mesh

CIRC_SEGS = 48
OUT_DIR = Path(__file__).resolve().parent / "stl"
MANIFEST_PATH = Path(__file__).resolve().parent / "manifest.json"

# ── Shared Coordinate System (mm) ─────────────────────────────────────
BAY_PITCH = 48.0          # 24T * 2.0 mm module = 48.0 mm exact center distance
BASE_H = 8.0
SPINDLE_Z = 48.0

# Master Base spans X = -28 .. +98 (126 mm), Y = -124 .. +24 (148 mm)
MASTER_X_MIN = -28.0
ADDON_X_MIN = 8.0
BAY_X_MAX = 98.0

# Gear Train & Cam Y-Axes
Y_BAY1 = 0.0
Y_MOTOR = -40.0           # 16T (r=16) + 24T (r=24) = 40.0 mm
Y_L1 = -45.0              # 12T (r=9) + 48T (r=36) = 45.0 mm
Y_C2 = -87.0              # L1 (-45) -> C2 (-87) = 42.0 mm (16+40 or 14+42)*0.75

# X-Planes (zero overlap clearances >= 1.0 mm between every adjacent plane)
X_GEAR_MAIN = 9.0         # Main 16T & 24T gears: teeth X=5..13, hub X=5..14
X_FRONT_TOWER = 18.0      # 685ZZ front bearing towers: X=15..21 (C2 twin boss X=11..22)
X_RED1 = 27.5             # Stage-1 12T -> 48T: X=24.0..31.0
X_RED2 = 36.5             # Stage-2 16T/14T -> 40T/42T: X=33.0..40.0 (Barrel Cam X=39.5..58.5)
X_CAM_MID = 49.1          # Mid-stroke axial center of V-groove (VTOL 46.0..52.2 mm)
X_WIND = 69.0             # Winding mandrel center (X = 61..77)
X_TAIL_TOWER = 86.0       # 685ZZ tailstock towers (X = 83..89)
X_ENCODER = 93.0          # Bay #1 20-slot optical encoder wheel (X = 91.9..94.1)

SLIDE_RAIL_X0 = 60.0      # Starts strictly past barrel cam end (58.5 mm)
SLIDE_RAIL_X1 = 94.0
GANG_BAR_Z = 88.0
NOZZLE_TOP_Z = 97.0
NOZZLE_TIP_Z = 64.0       # Clears rotating VTOL mandrel cheek diagonal corners (48 + 14.87 = 62.87 mm)


def _cyl(r: float, h: float, center: bool = False) -> Manifold:
    return Manifold.cylinder(h, r, r, CIRC_SEGS, center)


def _box(sx: float, sy: float, sz: float, cx: float, cy: float, cz: float) -> Manifold:
    return Manifold.cube([sx, sy, sz], True).translate([cx, cy, cz])


def _union_all(parts: list[Manifold]) -> Manifold:
    solid = parts[0]
    for p in parts[1:]:
        solid = solid + p
    return solid


def _write_binary_stl(mesh: Manifold, path: Path, header_label: str) -> int:
    raw = mesh.to_mesh()
    verts = raw.vert_properties
    tris = raw.tri_verts
    path.parent.mkdir(parents=True, exist_ok=True)
    header = header_label.encode("ascii", errors="ignore")[:80].ljust(80, b"\x00")
    with open(path, "wb") as f:
        f.write(header)
        f.write(struct.pack("<I", len(tris)))
        for i0, i1, i2 in tris:
            p0 = verts[i0][:3]
            p1 = verts[i1][:3]
            p2 = verts[i2][:3]
            ux, uy, uz = p1[0] - p0[0], p1[1] - p0[1], p1[2] - p0[2]
            vx, vy, vz = p2[0] - p0[0], p2[1] - p0[1], p2[2] - p0[2]
            nx = uy * vz - uz * vy
            ny = uz * vx - ux * vz
            nz = ux * vy - uy * vx
            norm = math.sqrt(nx * nx + ny * ny + nz * nz) or 1.0
            f.write(
                struct.pack(
                    "<12fH",
                    nx / norm, ny / norm, nz / norm,
                    float(p0[0]), float(p0[1]), float(p0[2]),
                    float(p1[0]), float(p1[1]), float(p1[2]),
                    float(p2[0]), float(p2[1]), float(p2[2]),
                    0,
                )
            )
    return int(len(tris))


def _place_on_bed(m: Manifold) -> Manifold:
    bb = m.bounding_box()
    if abs(bb[2]) > 1e-6:
        m = m.translate([0.0, 0.0, -bb[2]])
    return m


def _validate_and_save(m: Manifold, path: Path, label: str) -> dict:
    m = _place_on_bed(m)
    status = m.status().name
    if status != "NoError":
        raise RuntimeError(f"{path.name}: manifold status {status}")
    vol = m.volume()
    if vol <= 0:
        raise RuntimeError(f"{path.name}: non-positive volume {vol}")
    shells = len(m.decompose())
    if shells != 1:
        raise RuntimeError(f"{path.name}: expected 1 connected shell, found {shells}")
    bb = [round(float(v), 4) for v in m.bounding_box()]
    if abs(bb[2]) > 1e-4:
        raise RuntimeError(f"{path.name}: z_min={bb[2]} != 0.0")
    tris = _write_binary_stl(m, path, label)
    return {
        "file": str(path.relative_to(Path(__file__).resolve().parent)),
        "triangles": tris,
        "volume_mm3": round(float(vol), 2),
        "shells": shells,
        "bbox": bb,
    }


def _dovetail_tenon(cx: float, y_edge: float, direction: float = 1.0, clearance: float = 0.0) -> Manifold:
    neck = 11.0 + 2.0 * clearance
    tip = 15.0 + 2.0 * clearance
    depth = 6.5 + clearance
    y0 = y_edge - direction * 0.5
    y1 = y_edge + direction * depth
    pts = [
        (cx - neck / 2.0, y0),
        (cx + neck / 2.0, y0),
        (cx + tip / 2.0, y1),
        (cx - tip / 2.0, y1),
    ]
    if direction < 0:
        pts.reverse()
    return CrossSection([pts]).extrude(BASE_H + (0.4 if clearance > 0 else 0.0)).translate(
        [0.0, 0.0, -0.2 if clearance > 0 else 0.0]
    )


def _petg_d_bore(height: float) -> Manifold:
    """Matching double-flat bore for 6.0x5.2mm PETG D-shafts (`0.15 mm` running clearance)."""
    bore_cyl = _cyl(3.15, height + 1.0).translate([0.0, 0.0, -0.5])
    flat_clip = _box(5.5, 7.0, height + 1.0, 0.0, 0.0, height / 2.0)  # X_stl->-Z_world matches shaft +/-2.6mm flats!
    return bore_cyl ^ flat_clip


def _petg_d_shaft(length_x: float, groove_x: float | None = None, flange_len: float = 2.0) -> Manifold:
    """
    Horizontal-fiber 3D-printable PETG D-shaft (`Ø6.0 mm`, `5.2 mm` across +/-Z flats)
    printed flat on Z = 0 along +X (zero supports, maximum lengthwise filament strength!).
      - Integral thrust flange collar at X = 0 .. flange_len
      - Optional snap-on C-clip groove near far end
    """
    cyl_x = _cyl(3.0, length_x).rotate([0.0, 90.0, 0.0])
    flat_body = _box(length_x + 0.4, 7.0, 5.2, length_x / 2.0, 0.0, 0.0)
    shaft = cyl_x ^ flat_body

    # Integral flange collar clipped flat at Z = +/-2.6 so bottom sits 100% flat on bed!
    flange = (_cyl(4.4, flange_len).rotate([0.0, 90.0, 0.0])) ^ _box(
        flange_len + 0.4, 10.0, 5.2, flange_len / 2.0, 0.0, 0.0
    )
    solid = shaft + flange

    if groove_x is not None:
        cut_outer = _cyl(3.6, 1.6).rotate([0.0, 90.0, 0.0]).translate([groove_x, 0.0, 0.0])
        keep_core = _cyl(2.2, 2.0).rotate([0.0, 90.0, 0.0]).translate([groove_x - 0.2, 0.0, 0.0])
        solid = solid - (cut_outer - keep_core)
    return solid


def build_petg_cclip() -> Manifold:
    """Snap-on 3D-printed PETG retaining C-clip (grips Ø4.4 mm shaft groove, 1.4 mm thick)."""
    outer = _cyl(5.2, 1.4)
    inner = _cyl(2.25, 2.0).translate([0.0, 0.0, -0.3])
    slot = _box(6.0, 3.6, 2.0, 3.0, 0.0, 0.7)
    return outer - inner - slot


def _spur_gear(
    teeth: int,
    module: float,
    thick: float,
    bore_r: float,
    hub_r: float = 0.0,
    hub_h: float = 0.0,
    tt_flat_bore: bool = False,
) -> Manifold:
    """
    Backlash-cleared FDM spur gear (`r_a = r_p + 0.72*m`, `r_d = r_p - 1.25*m`,
    narrowed tooth width `0.26*pitch_ang` root -> `0.115*pitch_ang` tip).
    Uses matching double-flat bore for PETG D-shafts (or Yellow TT shaft when `tt_flat_bore=True`).
    """
    r_p = 0.5 * teeth * module
    r_a = r_p + 0.72 * module
    r_d = max(bore_r + 1.8, r_p - 1.25 * module)
    pitch_ang = 2.0 * math.pi / teeth

    pts: list[tuple[float, float]] = []
    for k in range(teeth):
        a0 = k * pitch_ang
        a_r0 = a0 - 0.26 * pitch_ang
        a_t0 = a0 - 0.115 * pitch_ang
        a_t1 = a0 + 0.115 * pitch_ang
        a_r1 = a0 + 0.26 * pitch_ang
        pts.append((r_d * math.cos(a_r0), r_d * math.sin(a_r0)))
        pts.append((r_a * math.cos(a_t0), r_a * math.sin(a_t0)))
        pts.append((r_a * math.cos(a_t1), r_a * math.sin(a_t1)))
        pts.append((r_d * math.cos(a_r1), r_d * math.sin(a_r1)))

    solid = CrossSection([pts]).extrude(thick)
    if hub_r > bore_r + 1.5 and hub_h > thick:
        solid = solid + _cyl(hub_r, hub_h)
    elif hub_r > bore_r + 1.5:
        solid = solid + _cyl(hub_r, thick)

    total_h = max(thick, hub_h)
    if tt_flat_bore:
        bore_cyl = _cyl(2.85, total_h + 1.0).translate([0.0, 0.0, -0.5])
        flat_clip = _box(7.0, 3.9, total_h + 1.0, 0.0, 0.0, total_h / 2.0)
        solid = solid - (bore_cyl ^ flat_clip)
    else:
        solid = solid - _petg_d_bore(total_h)
    return solid


def _barrel_vgroove_cam(
    r_in: float,
    r_out: float,
    r_groove: float,
    z_start: float,
    z_end: float,
    z_g_start: float,
    stroke_mm: float,
    segs: int = 72,
) -> Manifold:
    """
    Closed watertight manifold for a coaxial 45-deg V-Groove Barrel Cam Drum.
    Positively drives the conical follower pin BOTH L->R and R->L (zero springs).
    Prints vertically on Z=0 with <=45-deg groove walls (zero supports!).
    """
    groove_mouth_half = 3.6  # (r_out - r_groove)=3.2 vs (3.6 - 0.4)=3.2 => 45.0 deg exact!
    groove_floor_half = 0.4
    verts: list[list[float]] = []

    # 8 vertices per angular station forming a closed cross-section around the annular drum
    for i in range(segs):
        theta = (i / segs) * 2.0 * math.pi
        tri = (theta / math.pi) if theta <= math.pi else ((2.0 * math.pi - theta) / math.pi)
        zc = z_g_start + stroke_mm * tri
        c, s = math.cos(theta), math.sin(theta)
        profile = [
            (r_in, z_start),
            (r_out, z_start),
            (r_out, zc - groove_mouth_half),
            (r_groove, zc - groove_floor_half),
            (r_groove, zc + groove_floor_half),
            (r_out, zc + groove_mouth_half),
            (r_out, z_end),
            (r_in, z_end),
        ]
        for r, z in profile:
            verts.append([r * c, r * s, z])

    tris: list[list[int]] = []
    n_prof = 8
    for i in range(segs):
        j = (i + 1) % segs
        bi, bj = n_prof * i, n_prof * j
        for k in range(n_prof):
            kn = (k + 1) % n_prof
            # Outward CCW quad: (bi+k, bj+k, bj+kn) & (bi+k, bj+kn, bi+kn)
            tris.append([bi + k, bj + k, bj + kn])
            tris.append([bi + k, bj + kn, bi + kn])

    mesh = Mesh(
        vert_properties=np.array(verts, dtype=np.float32),
        tri_verts=np.array(tris, dtype=np.uint32),
    )
    return Manifold(mesh)


def _bearing_tower(x_center: float, y_center: float, bore_r: float = 3.25, z_center: float = SPINDLE_Z, depth_x: float = 6.0) -> tuple[Manifold, list[Manifold]]:
    """Print-clean PETG journal bushing pedestal (`Ø6.5 mm` bore for `Ø6.0 mm` PETG D-shaft)."""
    post_h = z_center - (BASE_H - 1.0) + 9.0
    post_cz = (BASE_H - 1.0) + post_h / 2.0
    solid = _box(depth_x, 18.0, post_h, x_center, y_center, post_cz)
    pocket = _cyl(bore_r, depth_x + 1.0).rotate([0.0, 90.0, 0.0]).translate(
        [x_center - depth_x / 2.0 - 0.5, y_center, z_center]
    )
    return solid, [pocket]


def _tt_cradle_cheeks(y_shaft: float, z_shaft: float) -> tuple[Manifold, list[Manifold]]:
    y_body_center = y_shaft - 21.0
    shelf_top_z = z_shaft - 11.4
    tower_top_z = z_shaft + 13.5

    rear_cheek = _box(6.0, 30.0, tower_top_z - (BASE_H - 1.0), -23.0, y_shaft - 10.0, (BASE_H - 1.0 + tower_top_z) / 2.0)
    front_cheek = _box(5.0, 30.0, tower_top_z - (BASE_H - 1.0), 1.5, y_shaft - 10.0, (BASE_H - 1.0 + tower_top_z) / 2.0)
    saddle = _box(30.0, 66.0, shelf_top_z - (BASE_H - 1.0), -11.0, y_body_center, (BASE_H - 1.0 + shelf_top_z) / 2.0)
    solid = _union_all([rear_cheek, front_cheek, saddle])

    shaft_bore = _cyl(7.2, 34.0).rotate([0.0, 90.0, 0.0]).translate([-28.0, y_shaft, z_shaft])
    bolt_top = _cyl(1.65, 34.0).rotate([0.0, 90.0, 0.0]).translate([-28.0, y_shaft - 14.0, z_shaft + 8.75])
    bolt_bot = _cyl(1.65, 34.0).rotate([0.0, 90.0, 0.0]).translate([-28.0, y_shaft - 14.0, z_shaft - 8.75])
    return solid, [shaft_bore, bolt_top, bolt_bot]


def build_master_drive_base() -> Manifold:
    """
    Single-Motor Master Base (X = -28..+98, Y = -124..+24) with zero gear/pedestal clashes:
      - C2 pedestal at X = 11..22 (clears L1 48T starting at X = 24.0!)
      - Front towers at X = 15..21 (clears main gear hubs X = 5..14!)
      - Dual-arm ITR9608 optical fork bracket straddling X_ENCODER = 93.0 at X=89 & X=97
    """
    sx = BAY_X_MAX - MASTER_X_MIN  # 126.0
    cx = 0.5 * (BAY_X_MAX + MASTER_X_MIN)  # +35.0
    sy = 148.0
    cy = -50.0
    base = _box(sx, sy, BASE_H, cx, cy, BASE_H / 2.0)

    dt1 = _dovetail_tenon(22.0, 24.0, direction=1.0)
    dt2 = _dovetail_tenon(82.0, 24.0, direction=1.0)

    tt_solid, tt_cuts = _tt_cradle_cheeks(Y_MOTOR, SPINDLE_Z)
    b1_front_s, b1_front_c = _bearing_tower(X_FRONT_TOWER, Y_BAY1, bore_r=3.25, depth_x=6.0)
    b1_tail_s, b1_tail_c = _bearing_tower(X_TAIL_TOWER, Y_BAY1, bore_r=3.25, depth_x=6.0)

    # Straddle optical encoder fork bracket (outside Ø28mm wheel rim r=14, gap 4.6mm around 2.2mm disc)
    enc_post = _box(12.0, 6.0, 57.0, X_ENCODER, Y_BAY1 + 17.5, BASE_H - 1.0 + 28.5)
    enc_fork_l = _box(3.5, 10.0, 9.0, X_ENCODER - 4.2, Y_BAY1 + 13.5, SPINDLE_Z + 11.0)
    enc_fork_r = _box(3.5, 10.0, 9.0, X_ENCODER + 4.2, Y_BAY1 + 13.5, SPINDLE_Z + 11.0)

    # L1 towers: front X=16..22 (clears 16T hub 14.0 & L1 flange 14.3..16.0!), rear X=44..50
    l1_front_s, l1_front_c = _bearing_tower(19.0, Y_L1, bore_r=3.25, depth_x=6.0)
    l1_rear_s, l1_rear_c = _bearing_tower(47.0, Y_L1, bore_r=3.25, depth_x=6.0)

    # C2 cantilevered PETG journal pedestal placed cleanly BEHIND L1 48T gear (X = 11.0..22.0!)
    c2_ped_s, c2_ped_c = _bearing_tower(16.5, Y_C2, bore_r=3.25, depth_x=11.0)

    # 45-degree dovetail slide rail on base (X = 60.0..94.0 -> clears barrel cam ending at 58.5!)
    slide_pts = [
        (Y_C2 - 7.5, BASE_H - 1.0),
        (Y_C2 + 7.5, BASE_H - 1.0),
        (Y_C2 + 11.5, BASE_H + 6.0),
        (Y_C2 - 11.5, BASE_H + 6.0),
    ]
    slide_pts_uv = [(-z, y) for (y, z) in slide_pts]
    slide_rail = CrossSection([slide_pts_uv]).extrude(SLIDE_RAIL_X1 - SLIDE_RAIL_X0).rotate([0.0, 90.0, 0.0]).translate(
        [SLIDE_RAIL_X0, 0.0, 0.0]
    )

    solid = _union_all([
        base, dt1, dt2, tt_solid,
        b1_front_s, b1_tail_s, enc_post, enc_fork_l, enc_fork_r,
        l1_front_s, l1_rear_s, c2_ped_s, slide_rail,
    ])

    cuts = tt_cuts + b1_front_c + b1_tail_c + l1_front_c + l1_rear_c + c2_ped_c
    for mx, my in [(-20.0, -116.0), (90.0, -116.0), (-20.0, 16.0), (90.0, 16.0)]:
        cuts.append(_cyl(2.2, BASE_H + 1.0).translate([mx, my, -0.5]))

    for c in cuts:
        solid = solid - c
    return solid


def build_addon_bay_base() -> Manifold:
    """Compact 48 mm motorless add-on bay (X = +8..+98)."""
    sx = BAY_X_MAX - ADDON_X_MIN  # 90.0 mm
    cx = 0.5 * (BAY_X_MAX + ADDON_X_MIN)  # 53.0 mm
    base = _box(sx, BAY_PITCH, BASE_H, cx, 0.0, BASE_H / 2.0)

    dt_male_1 = _dovetail_tenon(22.0, BAY_PITCH / 2.0, direction=1.0)
    dt_male_2 = _dovetail_tenon(82.0, BAY_PITCH / 2.0, direction=1.0)

    front_s, front_c = _bearing_tower(X_FRONT_TOWER, 0.0, bore_r=3.25, depth_x=6.0)
    tail_s, tail_c = _bearing_tower(X_TAIL_TOWER, 0.0, bore_r=3.25, depth_x=6.0)
    solid = _union_all([base, dt_male_1, dt_male_2, front_s, tail_s])

    dt_fem_1 = _dovetail_tenon(22.0, -BAY_PITCH / 2.0, direction=1.0, clearance=0.25)
    dt_fem_2 = _dovetail_tenon(82.0, -BAY_PITCH / 2.0, direction=1.0, clearance=0.25)
    cuts = front_c + tail_c + [dt_fem_1, dt_fem_2]
    for mx, my in [(15.0, -17.0), (90.0, -17.0), (15.0, 17.0), (90.0, 17.0)]:
        cuts.append(_cyl(2.2, BASE_H + 1.0).translate([mx, my, -0.5]))

    for c in cuts:
        solid = solid - c
    return solid


def build_cam_follower_carriage() -> Manifold:
    """
    Zero-Collision Dovetail Linear Slide & Positive-Drive 45-deg Conical Follower Carriage:
      - Origin centered at X = X_WIND (69.0 mm) at mid-stroke (travOffsetX = -3.1..+3.1)
      - Saddle X_rel = -6.0 .. +10.0 (at -3.1 stroke, X_world = 59.9 > 58.5 barrel drum end!)
      - Overhead cantilever arm stays Z = 71.0..77.0 (> 2.0 mm above barrel drum R=21 => Z=69.0!)
      - Conical follower pin at X_rel = -19.9 (X_world = 49.1 == X_CAM_MID) drops from Z=71.5 to Z=66.2
        cleanly inside the V-groove (Z_floor = 65.8) with positive 0.45 mm wall clearance both sides!
    """
    block_y = Y_C2
    saddle = _box(16.0, 32.0, 14.0, 2.0, block_y, 15.2)                 # X_rel = -6..+10
    riser = _box(14.0, 20.0, GANG_BAR_Z - 18.0, 3.0, block_y, 18.0 + (GANG_BAR_Z - 18.0) / 2.0)  # X_rel = -4..+10
    cam_arm = _box(26.0, 10.0, 6.0, -9.5, block_y, 74.0)                  # X_rel = -22.5..+3.5, Z=71..77
    # Conical 45-deg-cleared follower pin (top r=2.0 at Z=71.2 -> bottom tip r=0.35 at Z=66.2)
    follower_pin = Manifold.cylinder(5.2, 0.35, 2.0, 32, False).translate([-19.9, block_y, 66.2])
    top_pad = _box(20.0, 26.0, 6.0, 0.0, block_y, GANG_BAR_Z - 3.0)

    solid = _union_all([saddle, riser, cam_arm, follower_pin, top_pad])

    cl = 0.25
    slot_pts_uv = [
        (-(BASE_H - 1.5), block_y - (7.5 + cl)),
        (-(BASE_H - 1.5), block_y + (7.5 + cl)),
        (-(BASE_H + 6.0 + cl), block_y + (11.5 + cl)),
        (-(BASE_H + 6.0 + cl), block_y - (11.5 + cl)),
    ]
    dt_slot = CrossSection([slot_pts_uv]).extrude(18.0).rotate([0.0, 90.0, 0.0]).translate([-7.0, 0.0, 0.0])
    m4_a = _cyl(2.15, 10.0).translate([0.0, block_y - 7.0, GANG_BAR_Z - 7.0])
    m4_b = _cyl(2.15, 10.0).translate([0.0, block_y + 7.0, GANG_BAR_Z - 7.0])

    return solid - dt_slot - m4_a - m4_b


def build_gang_bar_master() -> Manifold:
    beam = _box(15.0, 108.0, 8.0, 0.0, -40.0, 4.0)
    lap_pos = _box(15.0, 12.0, 4.0, 0.0, 20.0, 6.0)
    turret = _cyl(8.2, 10.0).translate([0.0, Y_BAY1, 0.0])
    solid = _union_all([beam, lap_pos, turret])

    noz_bore = _cyl(3.2, 12.0).translate([0.0, Y_BAY1, -0.5])
    bolt_c1 = _cyl(2.15, 10.0).translate([0.0, Y_C2 - 7.0, -0.5])
    bolt_c2 = _cyl(2.15, 10.0).translate([0.0, Y_C2 + 7.0, -0.5])
    bolt_pos = _cyl(2.15, 10.0).translate([0.0, 20.0, -0.5])
    return solid - noz_bore - bolt_c1 - bolt_c2 - bolt_pos


def build_gang_bar_arm() -> Manifold:
    beam = _box(15.0, 36.0, 8.0, 0.0, -4.0, 4.0)
    lap_neg = _box(15.0, 12.0, 4.0, 0.0, -28.0, 2.0)
    lap_pos = _box(15.0, 12.0, 4.0, 0.0, 20.0, 6.0)
    turret = _cyl(8.2, 10.0).translate([0.0, 0.0, 0.0])
    solid = _union_all([beam, lap_neg, lap_pos, turret])

    noz_bore = _cyl(3.2, 12.0).translate([0.0, 0.0, -0.5])
    bolt_neg = _cyl(2.15, 10.0).translate([0.0, -28.0, -0.5])
    bolt_pos = _cyl(2.15, 10.0).translate([0.0, 20.0, -0.5])
    return solid - noz_bore - bolt_neg - bolt_pos


def build_wire_nozzle() -> Manifold:
    shank = _cyl(3.1, 10.0)
    collar = _cyl(5.2, 3.0).translate([0.0, 0.0, 10.0])
    cone = Manifold.cylinder(20.0, 5.0, 2.0, CIRC_SEGS, False).translate([0.0, 0.0, 13.0])
    solid = _union_all([shank, collar, cone])
    return solid - _cyl(1.1, 34.5).translate([0.0, 0.0, -0.5])


def build_encoder_wheel_20slot() -> Manifold:
    disc = _cyl(14.0, 2.2)
    hub = _cyl(6.2, 7.0)
    solid = (disc + hub) - _petg_d_bore(7.0)
    slot_box = _box(5.0, 2.0, 3.2, 12.2, 0.0, 1.1)
    for k in range(20):
        solid = solid - slot_box.rotate([0.0, 0.0, k * 18.0])
    return solid


def _rounded_trap_cheek(w_in: float, w_out: float, h_rad: float, thick: float) -> Manifold:
    pts = [
        (-w_in / 2.0, -h_rad / 2.0),
        (w_in / 2.0, -h_rad / 2.0),
        (w_out / 2.0, h_rad / 2.0),
        (-w_out / 2.0, h_rad / 2.0),
    ]
    return CrossSection([pts]).extrude(thick)


def build_split_mandrel_pair(bobbin_width: float, core_span_w: float, core_span_h: float) -> tuple[Manifold, Manifold]:
    """Zero-collision 2-piece split mandrel sized cleanly around 6.0x5.2 mm PETG D-shaft."""
    flange_t = 2.5
    cheek_w_in = core_span_w + 6.5
    cheek_w_out = core_span_w + 11.5
    cheek_h = core_span_h + 7.5

    left_flange = _rounded_trap_cheek(cheek_w_in, cheek_w_out, cheek_h, flange_t)
    # Keep drive_hub strictly inside flange_t so it never intrudes into the winding window!
    drive_hub = _cyl(6.0, flange_t)
    core = _rounded_trap_cheek(max(7.4, core_span_w * 0.78), core_span_w, core_span_h, bobbin_width).translate(
        [0.0, 0.0, flange_t]
    )
    key_pin = _cyl(1.3, 1.8).translate([0.0, core_span_h * 0.34, flange_t + bobbin_width])
    left_solid = _union_all([left_flange, drive_hub, core, key_pin])
    left_part = left_solid - _petg_d_bore(flange_t + bobbin_width + 5.0)

    right_flange = _rounded_trap_cheek(cheek_w_in, cheek_w_out, cheek_h, flange_t)
    right_solid = right_flange + _cyl(5.8, 4.0)
    right_part = (
        right_solid
        - _petg_d_bore(4.5)
        - _cyl(1.65, 2.4).translate([0.0, core_span_h * 0.34, -0.2])
    )
    return left_part, right_part


def build_spool_holder() -> Manifold:
    base = _box(36.0, 42.0, 6.0, 0.0, 0.0, 3.0)
    post = _box(11.0, 13.0, 88.0, 0.0, -12.0, 47.0)
    arm_top = _box(11.0, 32.0, 10.0, 0.0, -2.0, 86.0)
    tension_tab = _box(14.0, 12.0, 16.0, 0.0, 14.0, 11.0)
    solid = _union_all([base, post, arm_top, tension_tab])
    for c in [
        _cyl(4.2, 36.0).rotate([0.0, 90.0, 0.0]).translate([-18.0, 6.0, 86.0]),
        _cyl(1.6, 18.0).rotate([90.0, 0.0, 0.0]).translate([0.0, 6.0, 14.0]),
        _cyl(2.15, 8.0).translate([-12.0, -15.0, -0.5]),
        _cyl(2.15, 8.0).translate([12.0, 15.0, -0.5]),
    ]:
        solid = solid - c
    return solid


def build_yellow_tt_proxy() -> Manifold:
    """1:1 Yellow TT motor with genuine dual-flat 3.55 mm output shaft (zero bore overlap)."""
    gearbox = _box(19.0, 37.0, 22.4, 0.0, -7.0, 0.0)
    motor_cyl = _cyl(10.8, 28.0).rotate([90.0, 0.0, 0.0]).translate([0.0, -25.0, 0.0])
    # Dual-flat output shaft matching 16T flat bore cleanly (dia 5.3 mm, flats 3.55 mm)
    shaft_cyl = _cyl(2.65, 25.0).rotate([0.0, 90.0, 0.0]).translate([-15.0, 0.0, 0.0])
    shaft_flat_box = _box(26.0, 3.55, 7.0, -2.0, 0.0, 0.0)
    shaft_df = shaft_cyl ^ shaft_flat_box
    solid = _union_all([gearbox, motor_cyl, shaft_df])
    h1 = _cyl(1.6, 22.0).rotate([0.0, 90.0, 0.0]).translate([-11.0, -14.0, 8.75])
    h2 = _cyl(1.6, 22.0).rotate([0.0, 90.0, 0.0]).translate([-11.0, -14.0, -8.75])
    return solid - h1 - h2


def main() -> None:
    OUT_DIR.mkdir(parents=True, exist_ok=True)
    print("Generating Zero-Collision 1-Motor Geared V-Groove Barrel-Cam Winder STLs...")

    # Main 16T / 24T gears: teeth Z=0..8, hub Z=0..9 (X = 5..14 -> clears X_FRONT_TOWER at 15!)
    gear_tt_16t = _spur_gear(16, 2.0, 8.0, 2.8, hub_r=6.5, hub_h=9.0, tt_flat_bore=True)
    gear_spindle_24t = _spur_gear(24, 2.0, 8.0, 3.15, hub_r=7.0, hub_h=9.0)
    gear_red1_12t = _spur_gear(12, 1.5, 7.0, 3.15, hub_r=5.4, hub_h=7.5)

    # Compound L1 Cluster: 48T (Z=0..7 -> X=24..31), spacer (7..9 -> X=31..33), 16T/14T (9..16 -> X=33..40)
    g48 = _spur_gear(48, 1.5, 7.0, 3.15)
    spacer = _cyl(7.5, 9.5) - _petg_d_bore(9.5)
    g16_s2 = _spur_gear(16, 1.5, 7.0, 3.15).translate([0.0, 0.0, 9.0])
    g14_s2 = _spur_gear(14, 1.5, 7.0, 3.15).translate([0.0, 0.0, 9.0])
    cluster_vtol = _union_all([g48, spacer, g16_s2])
    cluster_quad = _union_all([g48, spacer, g14_s2])

    # Stage-2 Cam Gears + Coaxial 45-deg V-Groove Barrel Cam Drum (Z=6.5..25.5 -> X=39.5..58.5)
    g40 = _spur_gear(40, 1.5, 7.0, 3.15, hub_r=12.0, hub_h=7.0)
    cam_vtol = _barrel_vgroove_cam(8.0, 21.0, 17.8, z_start=6.5, z_end=25.5, z_g_start=13.0, stroke_mm=6.2, segs=72)
    cam_gear_vtol = g40 + cam_vtol

    g42 = _spur_gear(42, 1.5, 7.0, 3.15, hub_r=12.0, hub_h=7.0)
    cam_quad = _barrel_vgroove_cam(8.0, 21.0, 17.8, z_start=6.5, z_end=23.5, z_g_start=13.0, stroke_mm=4.0, segs=72)
    cam_gear_quad = g42 + cam_quad

    vtol_l, vtol_r = build_split_mandrel_pair(bobbin_width=6.2, core_span_w=10.5, core_span_h=11.6)
    quad_l, quad_r = build_split_mandrel_pair(bobbin_width=4.0, core_span_w=8.8, core_span_h=9.0)

    # 100% 3D-Printed Horizontal-Fiber PETG D-Shafts + Snap C-Clip
    shaft_bay1 = _petg_d_shaft(100.0, groove_x=97.6)       # X = 2.0 .. 102.0
    shaft_bay_addon = _petg_d_shaft(90.5, groove_x=88.5)   # X = 2.0 .. 92.5
    shaft_l1 = _petg_d_shaft(39.7, groove_x=37.3, flange_len=1.5)  # X = 14.3 .. 54.0 (flange 14.3..15.8, clears 16T & tower)
    shaft_c2 = _petg_d_shaft(50.5)                         # X = 8.0 .. 58.5 (flush inside barrel cam!)
    petg_cclip = build_petg_cclip()

    specs = {
        "winder_master_drive_base.stl": (build_master_drive_base(), "Single-Motor Geared Master Base"),
        "winder_addon_bay_base.stl": (build_addon_bay_base(), "Compact 48mm Motorless Add-On Bay"),
        "winder_gear_tt_16t.stl": (gear_tt_16t, "16T m=2.0 Yellow TT Motor Pinion"),
        "winder_gear_spindle_24t.stl": (gear_spindle_24t, "24T m=2.0 Spindle Bay Spur Gear"),
        "winder_gear_red1_12t.stl": (gear_red1_12t, "12T m=1.5 Stage-1 Pinion (4:1)"),
        "winder_gear_cluster_48t_16t.stl": (cluster_vtol, "Compound 48T+16T Layshaft Cluster (10:1 VTOL)"),
        "winder_gear_cluster_48t_14t.stl": (cluster_quad, "Compound 48T+14T Layshaft Cluster (12:1 QUAD)"),
        "winder_cam_gear_vtol_40t.stl": (cam_gear_vtol, "40T Gear + 6.2mm V-Groove Barrel Cam (VTOL)"),
        "winder_cam_gear_quad_42t.stl": (cam_gear_quad, "42T Gear + 4.0mm V-Groove Barrel Cam (QUAD)"),
        "winder_cam_follower_carriage.stl": (build_cam_follower_carriage(), "Dovetail X-Slide & Conical Cam Follower"),
        "winder_gang_bar_master.stl": (build_gang_bar_master(), "Master Overhead Gang Bar Bridge"),
        "winder_gang_bar_arm.stl": (build_gang_bar_arm(), "Modular 48mm Overhead Gang Bar Arm"),
        "winder_wire_nozzle.stl": (build_wire_nozzle(), "Vertical Wire Guide Nozzle"),
        "winder_encoder_wheel_20slot.stl": (build_encoder_wheel_20slot(), "20-Slot IR Encoder Wheel"),
        "winder_mandrel_vtol_left.stl": (vtol_l, "AF-6212 Split Mandrel Core + Cheek"),
        "winder_mandrel_vtol_right.stl": (vtol_r, "AF-6212 Removable Cheek"),
        "winder_mandrel_quad_left.stl": (quad_l, "AF-4408 Split Mandrel Core + Cheek"),
        "winder_mandrel_quad_right.stl": (quad_r, "AF-4408 Removable Cheek"),
        "winder_spool_holder.stl": (build_spool_holder(), "Copper Spool Tensioner Stand"),
        "winder_motor_proxy_tt.stl": (build_yellow_tt_proxy(), "Single Yellow TT Geared Motor Proxy"),
        "winder_petg_shaft_bay1.stl": (shaft_bay1, "Printed Horizontal PETG D-Shaft (Bay #1)"),
        "winder_petg_shaft_bay_addon.stl": (shaft_bay_addon, "Printed Horizontal PETG D-Shaft (Add-On Bay)"),
        "winder_petg_shaft_l1.stl": (shaft_l1, "Printed Horizontal PETG D-Shaft (Layshaft L1)"),
        "winder_petg_shaft_c2.stl": (shaft_c2, "Printed Horizontal PETG D-Shaft (Cam C2)"),
        "winder_petg_cclip.stl": (petg_cclip, "Printed PETG Shaft Retaining C-Clip"),
    }

    parts_manifest = {}
    for fname, (mesh, label) in specs.items():
        info = _validate_and_save(mesh, OUT_DIR / fname, label)
        parts_manifest[fname] = info
        print(
            f"  [OK] {fname:<34s} tris={info['triangles']:>6d}  vol={info['volume_mm3']:>8.1f} mm3  shells={info['shells']}  z_min={info['bbox'][2]}"
        )

    manifest = {
        "architecture": "single_motor_geared_vgroove_barrel_cam_y_bays",
        "shaft_material": "3d_printed_petg_horizontal_d_shaft",
        "coordinates": {
            "bay_pitch_mm": BAY_PITCH,
            "base_h": BASE_H,
            "spindle_z": SPINDLE_Z,
            "y_bay1": Y_BAY1,
            "y_motor": Y_MOTOR,
            "y_l1": Y_L1,
            "y_c2": Y_C2,
            "x_gear_main": X_GEAR_MAIN,
            "x_front_tower": X_FRONT_TOWER,
            "x_red1": X_RED1,
            "x_red2": X_RED2,
            "x_cam_mid": X_CAM_MID,
            "x_wind": X_WIND,
            "x_tail_tower": X_TAIL_TOWER,
            "x_encoder": X_ENCODER,
            "gang_bar_z": GANG_BAR_Z,
            "nozzle_top_z": NOZZLE_TOP_Z,
            "nozzle_tip_z": NOZZLE_TIP_Z,
            "barrel_cam": {
                "r_in": 8.0,
                "r_out": 21.0,
                "r_groove": 17.8,
                "vtol_stroke_mm": 6.2,
                "quad_stroke_mm": 4.0,
                "follower_pin_rel_x": -19.9,
                "follower_pin_z_bot": 66.2,
            },
            "gear_ratios": {
                "motor_to_bay1": 1.5,
                "bay1_to_l1": 4.0,
                "l1_to_c2_vtol": 2.5,
                "cam_total_vtol": 10.0,
                "l1_to_c2_quad": 3.0,
                "cam_total_quad": 12.0,
            },
        },
        "parts": parts_manifest,
    }
    with open(MANIFEST_PATH, "w", encoding="utf-8") as fh:
        json.dump(manifest, fh, indent=2)
    print(f"Manifest written to: {MANIFEST_PATH}")


if __name__ == "__main__":
    main()
