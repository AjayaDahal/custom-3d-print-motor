#!/usr/bin/env python3
"""
Ultra-Resource-Efficient 1-Motor Geared & Axial-Cam Auto-Traversing
Multi-Bay CNC Coil Winder CAD Generator (manifold3d).

Resource & Hardware Highlights:
  - 1x Yellow TT Geared Motor TOTAL (drives all bays AND mechanical traverse)
  - Zero 2nd motor, zero M8 steel leadscrew, zero LM8UU bearings, zero limit switches
  - Modular 48 mm (+Y) dovetail bays mesh tooth-for-tooth (24T, m = 2.0) along +Y
    with alternating spindle direction and ~60% less filament per added bay
  - 2-Stage Printable Gear Reduction + Integrated Constant-Pitch Axial Face-Cam:
      * Stage 1 (X = 27): 12T -> 48T (4.000:1) on Layshaft L1 (Y = -45)
      * Stage 2 (X = 36): 16T -> 40T (2.500:1 => 10.000:1 exact VTOL, S = 6.2 mm)
                       or 14T -> 42T (3.000:1 => 12.000:1 exact QUAD, S = 4.0 mm)
  - Printable 45-deg dovetail X-linear slide carriage + follower arm + lap-jointed
    48 mm overhead gang bar arms + vertical PTFE-lined wire nozzles
  - 2-piece split-cheek removable coil mandrels + rear 20-slot optical encoder

Every exported STL enforces:
  1. m.status().name == 'NoError'
  2. m.volume() > 0
  3. len(m.decompose()) == 1  (single connected solid shell)
  4. abs(m.bounding_box()[2]) < 1e-4  (z_min == 0.0 flat-bed printable)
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

# ── Master Coordinate System (mm) ─────────────────────────────────────
BAY_PITCH = 48.0          # 24T * 2.0 mm module = 48.0 mm exact pitch diameter!
BASE_H = 8.0
SPINDLE_Z = 48.0          # 40 mm above baseplate -> clears 48T (r_add=37.5 mm -> Z_min=10.5)

# Master Base spans X = -28 .. +88 (116 mm), Y = -124 .. +24 (148 mm)
MASTER_X_MIN = -28.0
ADDON_X_MIN = 8.0         # Compact motorless add-on bay starts at X = +8
BAY_X_MAX = 88.0

# Gear Train & Cam Y-Axes
Y_BAY1 = 0.0              # Bay #1 centered at Y=0 (-24..+24)
Y_MOTOR = -40.0           # Single Yellow TT motor: 16T (r=16) + Bay#1 24T (r=24) == 40.0 mm!
Y_L1 = -45.0              # Compound Layshaft L1: 12T (r=9) + 48T (r=36) == 45.0 mm!
Y_C2 = -87.0              # Cam Shaft C2: L1->C2 = 42.0 mm exact (16+40=56*0.75 or 14+42=56*0.75)!

# X-Planes (along M5 shafts)
X_GEAR_MAIN = 9.0         # Main 16T & 24T power bus (X = 5..13)
X_FRONT_TOWER = 18.0      # 685ZZ front bearing towers (X = 15..21)
X_RED1 = 27.0             # Stage-1 12T -> 48T (X = 23.5..30.5)
X_RED2 = 36.0             # Stage-2 16T/14T -> 40T/42T (X = 32.5..39.5)
X_WIND = 56.0             # Winding mandrel center (X = 48..64)
X_TAIL_TOWER = 76.0       # 685ZZ tailstock towers (X = 73..79)
X_ENCODER = 84.0          # Master Bay #1 rear 20-slot optical encoder wheel

# Traverse Cam Follower & Overhead Gang Bar
SLIDE_RAIL_X0 = 49.0
SLIDE_RAIL_X1 = 83.0
GANG_BAR_Z = 88.0         # Overhead gang bar Z = 88..96 (clears 48T gear + mandrels!)
NOZZLE_TOP_Z = 97.0
NOZZLE_TIP_Z = 61.5       # 3 mm above max rotating mandrel cheek tip (48 + 10.5 = 58.5)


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
                    nx / norm,
                    ny / norm,
                    nz / norm,
                    float(p0[0]),
                    float(p0[1]),
                    float(p0[2]),
                    float(p1[0]),
                    float(p1[1]),
                    float(p1[2]),
                    float(p2[0]),
                    float(p2[1]),
                    float(p2[2]),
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


def _spur_gear(
    teeth: int,
    module: float,
    thick: float,
    bore_r: float,
    hub_r: float = 0.0,
    hub_h: float = 0.0,
    tt_flat_bore: bool = False,
) -> Manifold:
    """Crisp FDM-printable spur gear with involute-approximated trapezoidal teeth."""
    r_p = 0.5 * teeth * module
    r_a = r_p + 0.85 * module
    r_d = max(bore_r + 1.8, r_p - 1.15 * module)
    pitch_ang = 2.0 * math.pi / teeth

    pts: list[tuple[float, float]] = []
    for k in range(teeth):
        a0 = k * pitch_ang
        # Non-overlapping angles around a0
        a_r0 = a0 - 0.34 * pitch_ang
        a_t0 = a0 - 0.16 * pitch_ang
        a_t1 = a0 + 0.16 * pitch_ang
        a_r1 = a0 + 0.34 * pitch_ang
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
        # Standard Yellow TT dual-flat shaft: Ø5.4 mm across flats 3.65 mm (+0.2 mm fit)
        bore_cyl = _cyl(2.8, total_h + 1.0).translate([0.0, 0.0, -0.5])
        flat_clip = _box(7.0, 3.85, total_h + 1.0, 0.0, 0.0, (total_h) / 2.0)
        bore = bore_cyl ^ flat_clip
        solid = solid - bore
    else:
        solid = solid - _cyl(bore_r, total_h + 1.0).translate([0.0, 0.0, -0.5])
    return solid


def _axial_face_cam_ring(
    r_in: float,
    r_out: float,
    z_base: float,
    min_h: float,
    stroke_mm: float,
    segs: int = 72,
) -> Manifold:
    """
    Watertight triangular-wave axial face-cam drum (1 revolution = 1 L->R->L cycle).
    Built directly as a closed manifold triangle mesh so it unions cleanly onto Z=7.0!
    """
    verts: list[list[float]] = []
    # For each angular station i = 0..segs-1, push 4 vertices:
    # 0: (r_in, z_base), 1: (r_out, z_base), 2: (r_out, z_top), 3: (r_in, z_top)
    for i in range(segs):
        theta = (i / segs) * 2.0 * math.pi
        frac = (theta / math.pi) if theta <= math.pi else ((2.0 * math.pi - theta) / math.pi)
        z_top = z_base + min_h + stroke_mm * frac
        c, s = math.cos(theta), math.sin(theta)
        verts.append([r_in * c, r_in * s, z_base])
        verts.append([r_out * c, r_out * s, z_base])
        verts.append([r_out * c, r_out * s, z_top])
        verts.append([r_in * c, r_in * s, z_top])

    tris: list[list[int]] = []
    for i in range(segs):
        j = (i + 1) % segs
        bi, bj = 4 * i, 4 * j
        # Bottom face (-Z normal: (0, 1) -> (j1, j0))
        tris.append([bi + 0, bj + 0, bj + 1])
        tris.append([bi + 0, bj + 1, bi + 1])
        # Outer wall (+radial normal)
        tris.append([bi + 1, bj + 1, bj + 2])
        tris.append([bi + 1, bj + 2, bi + 2])
        # Top cam surface (+Z normal)
        tris.append([bi + 2, bj + 2, bj + 3])
        tris.append([bi + 2, bj + 3, bi + 3])
        # Inner wall (-radial normal)
        tris.append([bi + 3, bj + 3, bj + 0])
        tris.append([bi + 3, bj + 0, bi + 0])

    mesh = Mesh(
        vert_properties=np.array(verts, dtype=np.float32),
        tri_verts=np.array(tris, dtype=np.uint32),
    )
    return Manifold(mesh)


def _bearing_tower(x_center: float, y_center: float, bore_r: float = 5.6, z_center: float = SPINDLE_Z, depth_x: float = 6.0) -> tuple[Manifold, list[Manifold]]:
    """Print-clean vertical pedestal with 685ZZ bearing pocket."""
    post_h = z_center - (BASE_H - 1.0) + 9.0
    post_cz = (BASE_H - 1.0) + post_h / 2.0
    solid = _box(depth_x, 18.0, post_h, x_center, y_center, post_cz)
    pocket = _cyl(bore_r, depth_x + 1.0).rotate([0.0, 90.0, 0.0]).translate(
        [x_center - depth_x / 2.0 - 0.5, y_center, z_center]
    )
    return solid, [pocket]


def _tt_cradle_cheeks(y_shaft: float, z_shaft: float) -> tuple[Manifold, list[Manifold]]:
    """Twin-cheek cradle holding the single Yellow TT motor along -Y, output shaft along +X."""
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


def _dovetail_slide_rail(x0: float, x1: float, cy: float) -> Manifold:
    """Male 45-degree dovetail rail printed atop baseplate along X for the cam follower."""
    half_bot = 8.0
    half_top = 12.0
    z0 = BASE_H - 1.0
    z1 = BASE_H + 6.0
    pts = [
        (cy - half_bot, z0),
        (cy + half_bot, z0),
        (cy + half_top, z1),
        (cy - half_top, z1),
    ]
    # Extrude along X (cross-section in YZ rotated)
    return CrossSection([pts]).extrude(x1 - x0).rotate([0.0, 90.0, 0.0]).rotate([90.0, 0.0, 0.0]).translate([x0, 0.0, 0.0])


def build_master_drive_base() -> Manifold:
    """
    Single-Motor Master Base (X = -28..+88, Y = -124..+24):
      - 1x Yellow TT cradle at Y_MOTOR = -40
      - Bay #1 front & tailstock 685ZZ towers (Y = 0) + ITR9608 optical fork bracket (X = 84)
      - Compound Layshaft L1 685ZZ front/rear towers (Y = -45, X = 18 & X = 44)
      - Cam Shaft C2 cantilevered twin-685ZZ boss (Y = -87, X = 16..28)
      - Printed 45-deg X-dovetail linear slide track (Y = -87, X = 49..83)
      - Male dovetails on +Y (Y = +24) to chain motorless Add-On Bays
    """
    sx = BAY_X_MAX - MASTER_X_MIN  # 116.0
    cx = 0.5 * (BAY_X_MAX + MASTER_X_MIN)  # +30.0
    sy = 24.0 - (-124.0)  # 148.0
    cy = -50.0
    base = _box(sx, sy, BASE_H, cx, cy, BASE_H / 2.0)

    dt1 = _dovetail_tenon(22.0, 24.0, direction=1.0)
    dt2 = _dovetail_tenon(72.0, 24.0, direction=1.0)

    tt_solid, tt_cuts = _tt_cradle_cheeks(Y_MOTOR, SPINDLE_Z)
    b1_front_s, b1_front_c = _bearing_tower(X_FRONT_TOWER, Y_BAY1, bore_r=5.6, depth_x=6.0)
    b1_tail_s, b1_tail_c = _bearing_tower(X_TAIL_TOWER, Y_BAY1, bore_r=5.6, depth_x=6.0)

    # ITR9608 optical encoder bracket straddling Ø28mm wheel at X_ENCODER = 84.0
    enc_post = _box(7.0, 8.0, 46.0, X_ENCODER, Y_BAY1 + 15.5, BASE_H - 1.0 + 22.0)
    enc_arm = _box(7.0, 8.0, 7.0, X_ENCODER, Y_BAY1 + 12.0, SPINDLE_Z + 3.5)

    # Compound Layshaft L1 front & rear bearing posts at Y_L1 = -45
    l1_front_s, l1_front_c = _bearing_tower(X_FRONT_TOWER, Y_L1, bore_r=5.6, depth_x=6.0)
    l1_rear_s, l1_rear_c = _bearing_tower(44.0, Y_L1, bore_r=5.6, depth_x=6.0)

    # Cam Shaft C2 rigid 12 mm dual-685ZZ cantilever pedestal at Y_C2 = -87, X = 22
    c2_ped_s, c2_ped_c = _bearing_tower(22.0, Y_C2, bore_r=5.6, depth_x=12.0)

    # 3D-printed 45-degree dovetail slide rail on base at Y_C2 = -87, X = 49..83
    slide_pts = [
        (Y_C2 - 7.5, BASE_H - 1.0),
        (Y_C2 + 7.5, BASE_H - 1.0),
        (Y_C2 + 11.5, BASE_H + 6.0),
        (Y_C2 - 11.5, BASE_H + 6.0),
    ]
    # Extrude along Z then rotate into X: safer direct polygon in X-Z? No, extrude along +X via rotate([0, 90, 0]):
    # Keep it trivially right-side up in X-Z? Wait: CrossSection(YZ) extruded -> X!
    # Map (u, v) = (z, y) -> rotate([0, 90, 0]) maps +X->-Z, +Y->+Y, +Z->+X! So (u = -z, v = y)!
    slide_pts_uv = [(-z, y) for (y, z) in slide_pts]
    slide_rail = CrossSection([slide_pts_uv]).extrude(SLIDE_RAIL_X1 - SLIDE_RAIL_X0).rotate([0.0, 90.0, 0.0]).translate(
        [SLIDE_RAIL_X0, 0.0, 0.0]
    )

    solid = _union_all([
        base, dt1, dt2, tt_solid,
        b1_front_s, b1_tail_s, enc_post, enc_arm,
        l1_front_s, l1_rear_s, c2_ped_s, slide_rail,
    ])

    cuts = tt_cuts + b1_front_c + b1_tail_c + l1_front_c + l1_rear_c + c2_ped_c
    cuts.append(_cyl(1.6, 10.0).rotate([90.0, 0.0, 0.0]).translate([X_ENCODER, Y_BAY1 + 20.0, SPINDLE_Z + 3.5]))
    for mx, my in [(-20.0, -116.0), (80.0, -116.0), (-20.0, 16.0), (80.0, 16.0)]:
        cuts.append(_cyl(2.2, BASE_H + 1.0).translate([mx, my, -0.5]))

    for c in cuts:
        solid = solid - c
    return solid


def build_addon_bay_base() -> Manifold:
    """
    Ultra-Compact Motorless Add-On Bay (only 48 mm wide along Y, X = +8..+88):
      - Zero TT motor cradle, zero electronics! (~60% less filament per bay)
      - -Y female dovetail sockets (Y = -24), +Y male dovetails (Y = +24)
      - Front (X=18) & Tailstock (X=76) 685ZZ towers at Y=0, Z=48
    """
    sx = BAY_X_MAX - ADDON_X_MIN  # 80.0 mm
    cx = 0.5 * (BAY_X_MAX + ADDON_X_MIN)  # 48.0 mm
    base = _box(sx, BAY_PITCH, BASE_H, cx, 0.0, BASE_H / 2.0)

    dt_male_1 = _dovetail_tenon(22.0, BAY_PITCH / 2.0, direction=1.0)
    dt_male_2 = _dovetail_tenon(72.0, BAY_PITCH / 2.0, direction=1.0)

    front_s, front_c = _bearing_tower(X_FRONT_TOWER, 0.0, bore_r=5.6, depth_x=6.0)
    tail_s, tail_c = _bearing_tower(X_TAIL_TOWER, 0.0, bore_r=5.6, depth_x=6.0)
    solid = _union_all([base, dt_male_1, dt_male_2, front_s, tail_s])

    dt_fem_1 = _dovetail_tenon(22.0, -BAY_PITCH / 2.0, direction=1.0, clearance=0.25)
    dt_fem_2 = _dovetail_tenon(72.0, -BAY_PITCH / 2.0, direction=1.0, clearance=0.25)
    cuts = front_c + tail_c + [dt_fem_1, dt_fem_2]
    for mx, my in [(15.0, -17.0), (81.0, -17.0), (15.0, 17.0), (81.0, 17.0)]:
        cuts.append(_cyl(2.2, BASE_H + 1.0).translate([mx, my, -0.5]))

    for c in cuts:
        solid = solid - c
    return solid


def build_cam_follower_carriage() -> Manifold:
    """
    Printable X-Dovetail Linear Slide + Axial Cam Follower Carriage at Y_C2 = -87:
      - Female 45-degree dovetail channel sliding smoothly along base slide rail
      - Cantilever follower yoke reaching -X onto top rim (r=18, Z=66) of the rotating cam track
      - Vertical riser column ending at Gang Bar M4 mount plateau (Z = GANG_BAR_Z = 88)
    """
    # Centered around X = 0 locally (placed at X = X_WIND = 56 in assembly), Y = -87
    block_y = Y_C2
    # Main dovetail saddle spans Z = 8.4 .. 22.0, Y = -87 ± 16
    saddle = _box(24.0, 32.0, 14.0, 0.0, block_y, 15.2)
    # Riser column offset on +Y/+X side (-87 .. -72, wait: stay centered on Y_C2 = -87) -> X = +2..+12 (8..18 from center) so X-arm reaches left!
    riser = _box(18.0, 20.0, GANG_BAR_Z - 18.0, 4.0, block_y, 18.0 + (GANG_BAR_Z - 18.0) / 2.0)
    # Horizontal cam-follower finger reaching left to engage top cam track at (X_rel = -12, Y = -87, Z = SPINDLE_Z + 18 = 66)
    cam_arm = _box(22.0, 10.0, 10.0, -7.0, block_y, SPINDLE_Z + 18.0)
    cam_pin = _cyl(3.2, 6.0).rotate([0.0, -90.0, 0.0]).translate([-16.0, block_y, SPINDLE_Z + 18.0])
    # Top M4 Gang-Bar Flange Pad at Z = GANG_BAR_Z - 5 .. GANG_BAR_Z
    top_pad = _box(20.0, 26.0, 6.0, 0.0, block_y, GANG_BAR_Z - 3.0)

    solid = _union_all([saddle, riser, cam_arm, cam_pin, top_pad])

    # Carve 45-degree female dovetail slot (0.25 mm print clearance) along X!
    cl = 0.25
    slot_pts_uv = [
        (-(BASE_H - 1.5), block_y - (7.5 + cl)),
        (-(BASE_H - 1.5), block_y + (7.5 + cl)),
        (-(BASE_H + 6.0 + cl), block_y + (11.5 + cl)),
        (-(BASE_H + 6.0 + cl), block_y - (11.5 + cl)),
    ]
    dt_slot = CrossSection([slot_pts_uv]).extrude(26.0).rotate([0.0, 90.0, 0.0]).translate([-13.0, 0.0, 0.0])

    # 2x M4 top mounting holes matching gang_bar_master
    m4_a = _cyl(2.15, 10.0).translate([0.0, block_y - 7.0, GANG_BAR_Z - 7.0])
    m4_b = _cyl(2.15, 10.0).translate([0.0, block_y + 7.0, GANG_BAR_Z - 7.0])

    return solid - dt_slot - m4_a - m4_b


def build_gang_bar_master() -> Manifold:
    """
    Master Overhead Gang Bar linking Cam Follower Carriage (Y = -87) -> Bay #1 (Y = 0),
    with Nozzle #1 turret centered at Y = 0 and +Y lap joint centered at Y = +20.
    """
    # Y = -94 .. +14 main beam, +Y lap at +14..+26 (hole at +20)
    beam = _box(15.0, 108.0, 8.0, 0.0, -40.0, 4.0)       # Y = -94 .. +14
    lap_pos = _box(15.0, 12.0, 4.0, 0.0, 20.0, 6.0)       # Y = +14 .. +26, Z = 4..8
    turret = _cyl(8.2, 10.0).translate([0.0, Y_BAY1, 0.0])
    solid = _union_all([beam, lap_pos, turret])

    noz_bore = _cyl(3.2, 12.0).translate([0.0, Y_BAY1, -0.5])
    bolt_c1 = _cyl(2.15, 10.0).translate([0.0, Y_C2 - 7.0, -0.5])
    bolt_c2 = _cyl(2.15, 10.0).translate([0.0, Y_C2 + 7.0, -0.5])
    bolt_pos = _cyl(2.15, 10.0).translate([0.0, 20.0, -0.5])
    return solid - noz_bore - bolt_c1 - bolt_c2 - bolt_pos


def build_gang_bar_arm() -> Manifold:
    """
    Modular 48 mm (BAY_PITCH) Overhead Gang Bar Segment for Motorless Add-On Bays:
      - Negative lap Y = -34..-22 (Z=0..4, M4 bolt at Y = -28 == +20 - 48!)
      - Main beam Y = -22..+14 (Z=0..8) with Nozzle turret centered over Y = 0
      - Positive lap Y = +14..+26 (Z=4..8, M4 bolt at Y = +20)
    """
    beam = _box(15.0, 36.0, 8.0, 0.0, -4.0, 4.0)         # Y = -22 .. +14
    lap_neg = _box(15.0, 12.0, 4.0, 0.0, -28.0, 2.0)      # Y = -34 .. -22, Z = 0..4
    lap_pos = _box(15.0, 12.0, 4.0, 0.0, 20.0, 6.0)       # Y = +14 .. +26, Z = 4..8
    turret = _cyl(8.2, 10.0).translate([0.0, 0.0, 0.0])
    solid = _union_all([beam, lap_neg, lap_pos, turret])

    noz_bore = _cyl(3.2, 12.0).translate([0.0, 0.0, -0.5])
    bolt_neg = _cyl(2.15, 10.0).translate([0.0, -28.0, -0.5])
    bolt_pos = _cyl(2.15, 10.0).translate([0.0, 20.0, -0.5])
    return solid - noz_bore - bolt_neg - bolt_pos


def build_wire_nozzle() -> Manifold:
    """Vertical Wire Guide Nozzle: length 35.5 mm (clamps at Z=97, tip reaches Z=61.5)."""
    shank = _cyl(3.1, 10.0)
    collar = _cyl(5.2, 3.0).translate([0.0, 0.0, 10.0])
    cone = Manifold.cylinder(22.5, 5.0, 2.0, CIRC_SEGS, False).translate([0.0, 0.0, 13.0])
    solid = _union_all([shank, collar, cone])
    return solid - _cyl(1.1, 37.0).translate([0.0, 0.0, -0.5])


def build_encoder_wheel_20slot() -> Manifold:
    disc = _cyl(14.0, 2.2)
    hub = _cyl(5.8, 7.0)
    solid = (disc + hub) - _cyl(2.6, 8.0).translate([0.0, 0.0, -0.5])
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
    flange_t = 2.5
    cheek_w_in = core_span_w + 6.5
    cheek_w_out = core_span_w + 11.5
    cheek_h = core_span_h + 7.5

    left_flange = _rounded_trap_cheek(cheek_w_in, cheek_w_out, cheek_h, flange_t)
    drive_hub = _cyl(5.8, 5.5)
    core = _rounded_trap_cheek(core_span_w * 0.85, core_span_w, core_span_h, bobbin_width).translate(
        [0.0, 0.0, flange_t]
    )
    key_pin = _cyl(1.45, 2.5).translate([0.0, core_span_h * 0.32, flange_t + bobbin_width])
    left_solid = _union_all([left_flange, drive_hub, core, key_pin])
    left_part = left_solid - _cyl(2.6, flange_t + bobbin_width + 6.0).translate([0.0, 0.0, -0.5])

    right_flange = _rounded_trap_cheek(cheek_w_in, cheek_w_out, cheek_h, flange_t)
    right_solid = right_flange + _cyl(5.4, 4.0)
    right_part = (
        right_solid
        - _cyl(2.6, 5.0).translate([0.0, 0.0, -0.5])
        - _cyl(1.6, 2.2).translate([0.0, core_span_h * 0.32, -0.2])
    )
    return left_part, right_part


def build_spool_holder() -> Manifold:
    """Compact rear copper supply spool & tensioner stand matching gang-bar feed height (Z=86)."""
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
    gearbox = _box(19.0, 37.0, 22.4, 0.0, -7.0, 0.0)
    motor_cyl = _cyl(10.8, 28.0).rotate([90.0, 0.0, 0.0]).translate([0.0, -25.0, 0.0])
    shaft_pos = _cyl(2.7, 9.5).rotate([0.0, 90.0, 0.0]).translate([9.0, 0.0, 0.0])
    shaft_neg = _cyl(2.7, 6.0).rotate([0.0, 90.0, 0.0]).translate([-15.0, 0.0, 0.0])
    solid = _union_all([gearbox, motor_cyl, shaft_pos, shaft_neg])
    h1 = _cyl(1.6, 22.0).rotate([0.0, 90.0, 0.0]).translate([-11.0, -14.0, 8.75])
    h2 = _cyl(1.6, 22.0).rotate([0.0, 90.0, 0.0]).translate([-11.0, -14.0, -8.75])
    return solid - h1 - h2


def main() -> None:
    OUT_DIR.mkdir(parents=True, exist_ok=True)
    print("Generating 1-Motor Geared & Axial-Cam Auto-Traversing Coil Winder STLs...")

    # Spur & Compound Gears + Axial Face-Cams
    gear_tt_16t = _spur_gear(16, 2.0, 8.0, 2.8, hub_r=6.5, hub_h=11.0, tt_flat_bore=True)
    gear_spindle_24t = _spur_gear(24, 2.0, 8.0, 2.6, hub_r=7.0, hub_h=11.0)
    gear_red1_12t = _spur_gear(12, 1.5, 7.0, 2.6, hub_r=5.2, hub_h=9.0)

    # Stage 1 (48T, Z=0..7) + Spacer (7..9) + Stage 2 (16T or 14T, Z=9..16)
    g48 = _spur_gear(48, 1.5, 7.0, 2.6)
    spacer = _cyl(7.5, 9.5) - _cyl(2.6, 10.5).translate([0.0, 0.0, -0.5])
    g16_s2 = _spur_gear(16, 1.5, 7.0, 2.6).translate([0.0, 0.0, 9.0])
    g14_s2 = _spur_gear(14, 1.5, 7.0, 2.6).translate([0.0, 0.0, 9.0])
    cluster_vtol = _union_all([g48, spacer, g16_s2])
    cluster_quad = _union_all([g48, spacer, g14_s2])

    # Stage-2 Cam Gears (40T VTOL / 42T QUAD) + Integrated Axial Face-Cam (Z = 6.5..15)
    g40 = _spur_gear(40, 1.5, 7.0, 2.6, hub_r=12.0, hub_h=7.0)
    cam_vtol = _axial_face_cam_ring(14.0, 21.5, z_base=6.0, min_h=3.0, stroke_mm=6.2, segs=72)
    cam_gear_vtol = g40 + cam_vtol

    g42 = _spur_gear(42, 1.5, 7.0, 2.6, hub_r=12.0, hub_h=7.0)
    cam_quad = _axial_face_cam_ring(14.0, 21.5, z_base=6.0, min_h=3.0, stroke_mm=4.0, segs=72)
    cam_gear_quad = g42 + cam_quad

    vtol_l, vtol_r = build_split_mandrel_pair(bobbin_width=6.2, core_span_w=10.5, core_span_h=12.5)
    quad_l, quad_r = build_split_mandrel_pair(bobbin_width=4.0, core_span_w=7.5, core_span_h=9.5)

    specs = {
        "winder_master_drive_base.stl": (build_master_drive_base(), "Single-Motor Geared Master Base"),
        "winder_addon_bay_base.stl": (build_addon_bay_base(), "Compact 48mm Motorless Add-On Bay"),
        "winder_gear_tt_16t.stl": (gear_tt_16t, "16T m=2.0 Yellow TT Motor Pinion"),
        "winder_gear_spindle_24t.stl": (gear_spindle_24t, "24T m=2.0 Spindle Bay Spur Gear"),
        "winder_gear_red1_12t.stl": (gear_red1_12t, "12T m=1.5 Stage-1 Pinion (4:1)"),
        "winder_gear_cluster_48t_16t.stl": (cluster_vtol, "Compound 48T+16T Layshaft Cluster (10:1 VTOL)"),
        "winder_gear_cluster_48t_14t.stl": (cluster_quad, "Compound 48T+14T Layshaft Cluster (12:1 QUAD)"),
        "winder_cam_gear_vtol_40t.stl": (cam_gear_vtol, "40T Gear + 6.2mm Axial Face Cam (VTOL)"),
        "winder_cam_gear_quad_42t.stl": (cam_gear_quad, "42T Gear + 4.0mm Axial Face Cam (QUAD)"),
        "winder_cam_follower_carriage.stl": (build_cam_follower_carriage(), "Dovetail X-Slide & Cam Follower Carriage"),
        "winder_gang_bar_master.stl": (build_gang_bar_master(), "Master Overhead Gang Bar Bridge"),
        "winder_gang_bar_arm.stl": (build_gang_bar_arm(), "Modular 48mm Overhead Gang Bar Arm"),
        "winder_wire_nozzle.stl": (build_wire_nozzle(), "Vertical Wire Guide Nozzle"),
        "winder_encoder_wheel_20slot.stl": (build_encoder_wheel_20slot(), "20-Slot Optical Encoder Wheel"),
        "winder_mandrel_vtol_left.stl": (vtol_l, "AF-6212 Split Mandrel Core + Cheek"),
        "winder_mandrel_vtol_right.stl": (vtol_r, "AF-6212 Removable Cheek"),
        "winder_mandrel_quad_left.stl": (quad_l, "AF-4408 Split Mandrel Core + Cheek"),
        "winder_mandrel_quad_right.stl": (quad_r, "AF-4408 Removable Cheek"),
        "winder_spool_holder.stl": (build_spool_holder(), "Copper Spool Tensioner Stand"),
        "winder_motor_proxy_tt.stl": (build_yellow_tt_proxy(), "Single Yellow TT Geared Motor Proxy"),
    }

    parts_manifest = {}
    for fname, (mesh, label) in specs.items():
        info = _validate_and_save(mesh, OUT_DIR / fname, label)
        parts_manifest[fname] = info
        print(
            f"  [OK] {fname:<34s} tris={info['triangles']:>6d}  vol={info['volume_mm3']:>8.1f} mm3  shells={info['shells']}  z_min={info['bbox'][2]}"
        )

    manifest = {
        "architecture": "single_motor_geared_axial_cam_y_bays",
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
            "x_wind": X_WIND,
            "x_tail_tower": X_TAIL_TOWER,
            "x_encoder": X_ENCODER,
            "gang_bar_z": GANG_BAR_Z,
            "nozzle_top_z": NOZZLE_TOP_Z,
            "nozzle_tip_z": NOZZLE_TIP_Z,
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
