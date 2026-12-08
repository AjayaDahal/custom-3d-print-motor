#!/usr/bin/env python3
"""
Complete 9N12P Coreless Dual-Rotor Axial-Flux Motor CAD Generator using manifold3d.

Generates 24 watertight single-shell STL meshes (12 per motor) in 02-cad-motors/stl/:
  AF-6212-VTOL (68 mm OD, 6S heavy-lift, dual 685ZZ bearings, M5x40 hex bolt, 24x N52 Ø10x4)
  AF-4408-QUAD (48 mm OD, 4S agile quad, dual MR105ZZ bearings, M5x33 hex bolt, 24x N52 Ø7x3)

Per-motor 12 STLs (printing CF-PETG structural parts + metal hardware models):
  Printable CF-PETG:
    1. <p>_mount_base.stl          (frame standoff mount + 16x16/19x19/25x25 arm holes + wire saddle)
    2. <p>_stator_carrier.stl      (9-spoke ring + dual-bearing turret + open 180 deg wire slot)
    3. <p>_bearing_spacer.stl      (precision inner-race preload sleeve between dual bearings)
    4. <p>_rotor_bottom.stl        (vented bell + M5 hex wrench socket + 12 magnet pockets)
    5. <p>_rotor_top.stl           (vented bell + double-D anti-slip bore + 4x prop bolt holes)
    6. <p>_prop_hub.stl            (cooling impeller fins + stepped prop spigot + double-D bore)
  Metal / Copper / Hardware:
    7. <p>_flux_ring.stl           (1.2 mm steel magnet-indexing & flux-return ring x2)
    8. <p>_winding_coil_pack.stl   (9-coil air-core copper array + Wye collector + 3-phase stubs)
    9. <p>_hw_bearing.stl          (shielded ball bearing 685ZZ / MR105ZZ x2)
   10. <p>_hw_magnet_n52.stl       (beveled N52 disc magnet x24 instanced in viewer & collision proof)
   11. <p>_hw_shaft_m5.stl         (M5 stainless hex bolt shaft with upper double-D drive flat)
   12. <p>_hw_prop_nut.stl         (flanged M5 hex spinner prop locknut)

Every STL enforces:
  1. m.status().name == 'NoError'
  2. m.volume() > 0
  3. len(m.decompose()) == 1   (single watertight connected shell, zero floating islands)
  4. abs(m.bounding_box()[2]) < 1e-4   (z_min == 0.0 for flat bed 3D printing)
"""

from __future__ import annotations

import json
import math
import struct
from dataclasses import dataclass
from pathlib import Path

from manifold3d import CrossSection, Manifold

CIRC_SEGS = 64
OUT_DIR = Path(__file__).resolve().parent / "stl"
MANIFEST_PATH = Path(__file__).resolve().parent / "manifest.json"


@dataclass(frozen=True)
class AxialMotorCADParams:
    key: str
    prefix: str
    stator_od: float
    stator_thickness: float
    airgap: float
    hub_od: float
    turret_height: float
    bearing_id: float
    bearing_od: float
    bearing_w: float
    bearing_pocket_d: float
    bearing_pocket_depth: float
    bearing_spec: str
    shaft_dia: float
    shaft_bore: float
    double_d_flat: float
    double_d_bore: float
    hex_af: float
    hex_socket_af: float
    rim_width: float
    spoke_width: float
    coil_count: int
    coil_inner_r: float
    coil_outer_r: float
    rotor_od: float
    rotor_back_t: float
    flux_t: float
    magnet_count: int
    magnet_dia: float
    magnet_t: float
    magnet_pcd_r: float
    prop_bolt_pcd: float
    prop_bolt_dia: float
    mount_lug_pcd: float
    mount_plate_t: float
    mount_arm_holes_mm: tuple[float, ...]
    mount_standoff_r: float
    shaft_total_len: float
    rotor_bot_z0: float
    rotor_lip_h: float
    hub_boss_r: float
    race_boss_r: float
    wire_dia: float
    vent_count: int
    vent_r_in: float
    vent_r_out: float


VTOL_PARAMS = AxialMotorCADParams(
    key="AF-6212-VTOL",
    prefix="af6212",
    stator_od=68.0,
    stator_thickness=6.4,
    airgap=0.75,
    hub_od=18.0,               # Wall around 11.2 mm 685ZZ bore = 3.4 mm -> strong CF-PETG turret
    turret_height=11.40,       # 2x 5.0 mm 685ZZ + 1.3 mm shoulder + 0.1 mm axial gap
    bearing_id=5.05,
    bearing_od=11.0,
    bearing_w=5.0,
    bearing_pocket_d=11.2,
    bearing_pocket_depth=5.05,
    bearing_spec="2x 685ZZ (5x11x5mm)",
    shaft_dia=5.0,
    shaft_bore=5.20,
    double_d_flat=4.20,
    double_d_bore=4.40,
    hex_af=8.0,
    hex_socket_af=8.25,
    rim_width=4.0,
    spoke_width=3.2,
    coil_count=9,
    coil_inner_r=17.5,
    coil_outer_r=27.5,
    rotor_od=68.0,
    rotor_back_t=2.2,
    flux_t=1.20,
    magnet_count=12,
    magnet_dia=10.0,           # Nominal magnet OD (pocket uses +0.2 mm)
    magnet_t=4.0,
    magnet_pcd_r=22.5,
    prop_bolt_pcd=16.0,
    prop_bolt_dia=2.65,
    mount_lug_pcd=78.0,        # R_ear = 39.0 mm (post R_in = 35.2 mm > 34.0 mm rotor!)
    mount_plate_t=3.2,
    mount_arm_holes_mm=(19.0, 25.0),
    mount_standoff_r=3.8,
    shaft_total_len=40.0,
    rotor_bot_z0=6.00,
    rotor_lip_h=6.60,
    hub_boss_r=6.5,
    race_boss_r=3.8,
    wire_dia=1.10,
    vent_count=9,
    vent_r_in=9.0,
    vent_r_out=14.5,
)

QUAD_PARAMS = AxialMotorCADParams(
    key="AF-4408-QUAD",
    prefix="af4408",
    stator_od=48.0,
    stator_thickness=4.5,
    airgap=0.65,
    hub_od=16.0,
    turret_height=9.00,        # 2x 4.0 mm MR105ZZ + 0.9 mm shoulder + 0.1 mm axial gap
    bearing_id=5.05,
    bearing_od=10.0,
    bearing_w=4.0,
    bearing_pocket_d=10.2,
    bearing_pocket_depth=4.05,
    bearing_spec="2x MR105ZZ (5x10x4mm)",
    shaft_dia=5.0,
    shaft_bore=5.20,
    double_d_flat=4.20,
    double_d_bore=4.40,
    hex_af=8.0,
    hex_socket_af=8.25,
    rim_width=3.2,
    spoke_width=2.5,
    coil_count=9,
    coil_inner_r=13.5,
    coil_outer_r=19.5,
    rotor_od=48.0,
    rotor_back_t=2.0,
    flux_t=1.20,
    magnet_count=12,
    magnet_dia=7.0,
    magnet_t=3.0,
    magnet_pcd_r=16.5,
    prop_bolt_pcd=12.0,
    prop_bolt_dia=2.2,
    mount_lug_pcd=57.6,        # R_ear = 28.8 mm (post R_in = 25.4 mm > 24.0 mm rotor!)
    mount_plate_t=2.8,
    mount_arm_holes_mm=(16.0,),
    mount_standoff_r=3.4,
    shaft_total_len=33.5,
    rotor_bot_z0=5.40,
    rotor_lip_h=5.30,
    hub_boss_r=6.2,
    race_boss_r=3.6,
    wire_dia=0.95,
    vent_count=8,
    vent_r_in=7.4,
    vent_r_out=10.4,
)


def compute_assembly_coords(p: AxialMotorCADParams) -> dict:
    """Exact zero-interference Z-stack coordinates shared by CAD, viewer, and tests."""
    z_rb = p.rotor_bot_z0                                       # Bottom rotor base
    z_flux_bot = round(z_rb + p.rotor_back_t + 0.05, 3)         # Bottom steel flux ring
    z_mag_bot = round(z_flux_bot + p.flux_t + 0.05, 3)          # Bottom 12x N52 magnets
    z_stator = round(z_mag_bot + p.magnet_t + p.airgap, 3)      # Stator carrier bottom
    z_mount_top = round(z_stator - 0.05, 3)                     # Mount pillars & rotor race boss top
    z_brg_bot = z_stator                                        # Bottom bearing bottom
    z_spacer = round(z_stator + p.bearing_pocket_depth, 3)      # Bearing inner-race spacer
    spacer_h = round(p.turret_height - 2.0 * p.bearing_pocket_depth, 3)
    z_brg_top = round(z_spacer + spacer_h + 0.05, 3)            # Top bearing bottom
    z_turret_top = round(z_stator + p.turret_height, 3)         # Turret top == top bearing top
    z_coils = round(z_stator + 0.30, 3)                         # 9-coil pack bottom
    z_mag_top = round(z_stator + p.stator_thickness + p.airgap, 3)  # Top 12x N52 magnets bottom
    z_flux_top = round(z_mag_top + p.magnet_t + 0.05, 3)        # Top steel flux ring bottom
    z_rotor_top_floor = round(z_flux_top + p.flux_t + 0.05, 3)  # Inner floor of flipped top rotor
    z_rotor_top = round(z_rotor_top_floor + p.rotor_back_t, 3)  # Outer top face (with rot=[180,0,0])
    z_prop_hub = round(z_rotor_top + 0.05, 3)                   # Prop hub bottom
    prop_hub_h = 6.50 if p.stator_od >= 60.0 else 5.50
    z_prop_nut = round(z_prop_hub + prop_hub_h + 0.10, 3)       # M5 spinner nut bottom
    z_shaft = round(z_rb + 0.05, 3)                             # M5 hex bolt bottom

    return {
        "z_mount_top": z_mount_top,
        "z_shaft": z_shaft,
        "z_rotor_bot": z_rb,
        "z_flux_bot": z_flux_bot,
        "z_mag_bot": z_mag_bot,
        "z_stator": z_stator,
        "z_brg_bot": z_brg_bot,
        "z_spacer": z_spacer,
        "spacer_h": spacer_h,
        "z_brg_top": z_brg_top,
        "z_turret_top": z_turret_top,
        "z_coils": z_coils,
        "z_mag_top": z_mag_top,
        "z_flux_top": z_flux_top,
        "z_rotor_top_floor": z_rotor_top_floor,
        "z_rotor_top": z_rotor_top,
        "z_prop_hub": z_prop_hub,
        "prop_hub_h": prop_hub_h,
        "z_prop_nut": z_prop_nut,
        "magnet_pcd_r": p.magnet_pcd_r,
        "magnet_count": p.magnet_count,
        "mount_lug_pcd": p.mount_lug_pcd,
        "stator_od": p.stator_od,
        "rotor_od": p.rotor_od,
        "turret_height": p.turret_height,
        "rotor_lip_h": p.rotor_lip_h,
        "wire_dia": p.wire_dia,
    }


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
            p0, p1, p2 = verts[i0][:3], verts[i1][:3], verts[i2][:3]
            ux, uy, uz = p1[0] - p0[0], p1[1] - p0[1], p1[2] - p0[2]
            vx, vy, vz = p2[0] - p0[0], p2[1] - p0[1], p2[2] - p0[2]
            nx, ny, nz = uy * vz - uz * vy, uz * vx - ux * vz, ux * vy - uy * vx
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


def _cyl(r: float, h: float, center: bool = False) -> Manifold:
    return Manifold.cylinder(h, r, r, CIRC_SEGS, center)


def _hex(af: float, h: float, z0: float = 0.0) -> Manifold:
    r = (af / 2.0) / math.cos(math.pi / 6.0)
    return Manifold.cylinder(h, r, r, 6, False).translate([0.0, 0.0, z0])


def _box(sx: float, sy: float, sz: float, cx: float = 0.0, cy: float = 0.0, cz: float = 0.0) -> Manifold:
    return Manifold.cube([sx, sy, sz], True).translate([cx, cy, cz])


def _ring(r_outer: float, r_inner: float, h: float) -> Manifold:
    return _cyl(r_outer, h) - _cyl(r_inner, h + 0.4).translate([0.0, 0.0, -0.2])


def _double_d_cyl(r: float, flat_w: float, h: float) -> Manifold:
    return _cyl(r, h) ^ _box(flat_w, r * 2.5, h + 0.4, 0.0, 0.0, h / 2.0)


# ── Printable CF-PETG Motor Parts ─────────────────────────────────────
def build_mount_base(p: AxialMotorCADParams, c: dict) -> Manifold:
    """
    Printable CF-PETG airframe standoff base:
      - Lightweight 3-arm spider plate with 16x16 / 19x19 / 25x25 M3 quad/VTOL holes
      - Center socket-wrench clearance bore (Ø16 / Ø15 mm)
      - 3 outer M3 standoff pillars outside rotor OD supporting stator ears cleanly
      - Strain-relief ESC wire saddle on -X side (180 deg)
    """
    r_ear = p.mount_lug_pcd / 2.0
    t = p.mount_plate_t
    h_pillar = c["z_mount_top"]
    r_hub_plate = (18.5 if p.stator_od >= 60.0 else 15.0)
    plate = _cyl(r_hub_plate, t)

    parts: list[Manifold] = [plate]
    holes: list[Manifold] = [_cyl(8.0 if p.stator_od >= 60.0 else 7.5, t + 1.0).translate([0.0, 0.0, -0.5])]

    # 3 radial spider legs + tall stator standoff pillars at 20, 140, 260 deg
    leg_w = 9.0 if p.stator_od >= 60.0 else 7.6
    for i in range(3):
        ang = 20.0 + i * 120.0
        leg = _box(r_ear + 4.0, leg_w, t, r_ear / 2.0, 0.0, t / 2.0)
        pillar = _cyl(p.mount_standoff_r, h_pillar).translate([r_ear, 0.0, 0.0])
        flare = _cyl(p.mount_standoff_r + 1.4, t + 1.4).translate([r_ear, 0.0, 0.0])
        m3 = _cyl(1.65, h_pillar + 1.0).translate([r_ear, 0.0, -0.5])
        parts.append((leg + pillar + flare).rotate([0.0, 0.0, ang]))
        holes.append(m3.rotate([0.0, 0.0, ang]))

    # Airframe M3 arm mounting patterns rotated 45 deg cleanly between pillars
    for pat in p.mount_arm_holes_mm:
        rad = pat * 0.5 * math.sqrt(2.0)
        if rad + 2.2 > r_hub_plate:
            # Extend local M3 tabs along +/-X, +/-Y / 45 deg
            for k in range(4):
                a = math.radians(45.0 + k * 90.0)
                tx, ty = rad * math.cos(a), rad * math.sin(a)
                tab = (_cyl(3.8, t).translate([rad, 0.0, 0.0]) + _box(rad, 7.2, t, rad / 2.0, 0.0, t / 2.0)).rotate(
                    [0.0, 0.0, 45.0 + k * 90.0]
                )
                parts.append(tab)
                holes.append(_cyl(1.65, t + 1.0).translate([tx, ty, -0.5]))
        else:
            for k in range(4):
                a = math.radians(45.0 + k * 90.0)
                holes.append(_cyl(1.65, t + 1.0).translate([rad * math.cos(a), rad * math.sin(a), -0.5]))

    # -X (180 deg) 3-phase ESC wire strain-relief guide bridge outside rotor envelope
    saddle_x = -(p.rotor_od / 2.0 + 4.8)
    arm_len = abs(saddle_x) - 10.0
    saddle_arm = _box(arm_len, 10.0, t, saddle_x / 2.0 - 4.0, 0.0, t / 2.0)
    saddle_wall_top = _box(4.8, 10.4, h_pillar, saddle_x, 0.0, h_pillar / 2.0)
    saddle_slot = _box(6.4, 7.2, h_pillar - t + 1.0, saddle_x, 0.0, (h_pillar + t) / 2.0)
    parts.append(saddle_arm + saddle_wall_top - saddle_slot)

    solid = parts[0]
    for nxt in parts[1:]:
        solid = solid + nxt
    for h in holes:
        solid = solid - h
    return solid


def build_stator_carrier(p: AxialMotorCADParams) -> Manifold:
    """
    Flat-bottom 9-spoke coreless stator carrier with:
      - Tall central dual-bearing turret (bottom & top bearing pockets + internal shoulder)
      - 3 external M3 stator mounting ears matching standoff pillars
      - Open-top 3-phase wire exit U-slot at 180 deg + recessed Wye bus groove
    """
    r_outer = p.stator_od / 2.0
    r_rim_in = r_outer - p.rim_width
    r_hub = p.hub_od / 2.0

    hub = _cyl(r_hub, p.turret_height)
    rim = _ring(r_outer, r_rim_in, p.stator_thickness)
    parts: list[Manifold] = [hub, rim]

    spoke_len = (r_rim_in + 1.0) - (r_hub - 1.0)
    spoke_x = (r_hub - 1.0) + spoke_len / 2.0
    spoke = _box(spoke_len, p.spoke_width, p.stator_thickness, spoke_x, 0.0, p.stator_thickness / 2.0)
    for i in range(p.coil_count):
        parts.append(spoke.rotate([0.0, 0.0, i * (360.0 / p.coil_count)]))

    ear_r = p.mount_lug_pcd / 2.0
    ear_len = ear_r - (r_outer - 2.0)
    for i in range(3):
        ang = 20.0 + i * 120.0
        ear_pad = _cyl(p.mount_standoff_r + 0.2, p.stator_thickness).translate([ear_r, 0.0, 0.0])
        ear_arm = _box(ear_len + 1.0, 7.2, p.stator_thickness, (r_outer - 2.0) + ear_len / 2.0, 0.0, p.stator_thickness / 2.0)
        ear_hole = _cyl(1.65, p.stator_thickness + 1.0).translate([ear_r, 0.0, -0.5])
        parts.append((ear_pad + ear_arm - ear_hole).rotate([0.0, 0.0, ang]))

    solid = parts[0]
    for nxt in parts[1:]:
        solid = solid + nxt

    r_brg = p.bearing_pocket_d / 2.0
    r_shoulder = (p.bearing_od - 2.2) / 2.0 if p.bearing_od >= 11.0 else (p.bearing_od - 1.8) / 2.0
    shoulder_hole = _cyl(r_shoulder, p.turret_height + 0.6).translate([0.0, 0.0, -0.3])
    bot_pocket = _cyl(r_brg, p.bearing_pocket_depth + 0.1).translate([0.0, 0.0, -0.1])
    top_pocket = _cyl(r_brg, p.bearing_pocket_depth + 0.1).translate(
        [0.0, 0.0, p.turret_height - p.bearing_pocket_depth]
    )

    # Open-top annular Wye star-bus channel at top of spokes so coil pack lifts +Z cleanly on explode
    r_bus_in = p.coil_inner_r - 1.4
    r_bus_out = p.coil_inner_r + 0.8
    wire_channel = _ring(r_bus_out, r_bus_in, 2.1).translate([0.0, 0.0, p.stator_thickness - 2.0])

    # Open-top wire exit U-slot through outer rim at 180 deg (between 160 & 200 deg spokes)
    wire_slot = _box(p.rim_width + 3.0, 7.2, p.stator_thickness, -(r_outer - p.rim_width / 2.0), 0.0, 1.3 + p.stator_thickness / 2.0)

    return solid - shoulder_hole - bot_pocket - top_pocket - wire_channel - wire_slot


def build_bearing_spacer(p: AxialMotorCADParams, c: dict) -> Manifold:
    """Precision inner-race spacer preventing bearing side-loading when clamping M5 bolt."""
    return _ring((p.shaft_bore / 2.0) + 1.1, p.shaft_bore / 2.0, c["spacer_h"])


def build_rotor_cup(p: AxialMotorCADParams, c: dict, top: bool) -> Manifold:
    """
    Vented dual-rotor bell cup:
      - Bottom: integral M5 hex socket + inner-race preload boss + recessed flux seat + 12 magnet pockets
      - Top: matching inner-race boss + double-D anti-slip bore + 4x M2.x prop bolt holes
    """
    r_outer = p.rotor_od / 2.0
    wall_h = p.rotor_lip_h
    r_mag_out = p.magnet_pcd_r + p.magnet_dia / 2.0 + 1.2
    r_mag_in = p.magnet_pcd_r - p.magnet_dia / 2.0 - 1.1

    base_disc = _cyl(r_outer, p.rotor_back_t)
    outer_lip = _ring(r_outer, r_outer - 1.5, wall_h)
    mag_ring = _ring(r_mag_out, r_mag_in, wall_h)

    if not top:
        boss_h = c["z_mount_top"] - c["z_rotor_bot"]
        hub_base = _cyl(p.hub_boss_r, min(3.75, boss_h))
        race_boss = _cyl(p.race_boss_r, boss_h)
        solid = base_disc + outer_lip + mag_ring + hub_base + race_boss
    else:
        boss_h = c["z_rotor_top"] - (c["z_turret_top"] + 0.05)
        race_boss = _cyl(p.race_boss_r, boss_h)
        hub_outer = _cyl(p.prop_bolt_pcd / 2.0 + 3.0, p.rotor_back_t)
        solid = base_disc + outer_lip + mag_ring + race_boss + hub_outer

    # Flux ring seat (only flux_t + 0.08 mm deep so mag_ring retains full walls around magnets!)
    seat_r_out = p.magnet_pcd_r + p.magnet_dia / 2.0 + 1.0
    seat_r_in = p.magnet_pcd_r - p.magnet_dia / 2.0 - 0.9
    seat_cut = _ring(seat_r_out, seat_r_in, p.flux_t + 0.12).translate([0.0, 0.0, p.rotor_back_t - 0.02])

    cuts: list[Manifold] = [seat_cut]
    if not top:
        cuts.append(_cyl(p.shaft_bore / 2.0, boss_h + 1.0).translate([0.0, 0.0, -0.5]))
        cuts.append(_hex(p.hex_socket_af, 3.65, -0.1))
    else:
        dd_bore = _double_d_cyl(p.shaft_bore / 2.0, p.double_d_bore, boss_h + 1.0).translate([0.0, 0.0, -0.5])
        cuts.append(dd_bore)
        for k in range(4):
            a = math.radians(45.0 + k * 90.0)
            bx = (p.prop_bolt_pcd / 2.0) * math.cos(a)
            by = (p.prop_bolt_pcd / 2.0) * math.sin(a)
            cuts.append(_cyl(p.prop_bolt_dia / 2.0, boss_h + 1.0).translate([bx, by, -0.5]))

    # 12 individual circular magnet retaining pockets
    r_mag_pock = (p.magnet_dia + 0.25) / 2.0
    for i in range(p.magnet_count):
        a = math.radians(i * (360.0 / p.magnet_count))
        mx, my = p.magnet_pcd_r * math.cos(a), p.magnet_pcd_r * math.sin(a)
        cuts.append(_cyl(r_mag_pock, wall_h + 0.5).translate([mx, my, p.rotor_back_t + p.flux_t]))

    # Radial centrifugal cooling vents through backplate
    vent_len = p.vent_r_out - p.vent_r_in
    vent_cx = p.vent_r_in + vent_len / 2.0
    vent_w = 2.6 if p.stator_od >= 60.0 else 2.0
    vent_slot = _box(vent_len, vent_w, p.rotor_back_t + 0.6, vent_cx, 0.0, p.rotor_back_t / 2.0)
    for v in range(p.vent_count):
        cuts.append(vent_slot.rotate([0.0, 0.0, v * (360.0 / p.vent_count)]))

    for c_cut in cuts:
        solid = solid - c_cut
    return solid


def build_prop_hub(p: AxialMotorCADParams, c: dict) -> Manifold:
    """
    Printable CF-PETG prop adapter & cooling impeller:
      - Bolted M2.x prop flange matching rotor_top bolt pattern
      - 6 radial impeller blades pumping air through rotor cooling slots
      - Stepped prop centering spigot + anti-slip double-D shaft bore
    """
    h_tot = c["prop_hub_h"]
    flange_h = 2.4 if p.stator_od >= 60.0 else 2.1
    flange_r = p.prop_bolt_pcd / 2.0 + 3.5

    flange = _cyl(flange_r, flange_h)
    hub_core = _cyl(5.8 if p.stator_od >= 60.0 else 5.2, flange_h + 1.2)
    spigot1 = _cyl(4.0, h_tot - (1.8 if p.stator_od >= 60.0 else 0.0))
    spigot2 = _cyl(3.0, h_tot)

    solid = flange + hub_core + spigot1 + spigot2
    fin_len = flange_r - 4.8
    fin = _box(fin_len, 1.4, 1.4, 4.8 + fin_len / 2.0, 0.0, flange_h + 0.4)
    for k in range(6):
        solid = solid + fin.rotate([0.0, 0.0, k * 60.0])

    # Double-D bore & 4x prop bolt holes
    solid = solid - _double_d_cyl(p.shaft_bore / 2.0, p.double_d_bore, h_tot + 1.0).translate([0.0, 0.0, -0.5])
    for k in range(4):
        a = math.radians(45.0 + k * 90.0)
        bx = (p.prop_bolt_pcd / 2.0) * math.cos(a)
        by = (p.prop_bolt_pcd / 2.0) * math.sin(a)
        solid = solid - _cyl(p.prop_bolt_dia / 2.0, flange_h + 2.0).translate([bx, by, -0.5])
    return solid


# ── Metal / Hardware / Winding Parts ──────────────────────────────────
def build_flux_ring(p: AxialMotorCADParams) -> Manifold:
    """Laser-cut 1.2 mm steel magnet-indexing & flux-return back-iron washer."""
    r_out = p.magnet_pcd_r + p.magnet_dia / 2.0 + 0.8
    r_in = p.magnet_pcd_r - p.magnet_dia / 2.0 - 0.8
    solid = _ring(r_out, r_in, p.flux_t)
    for i in range(p.magnet_count):
        ang = math.radians((i + 0.5) * (360.0 / p.magnet_count))
        notch = _cyl(0.55, p.flux_t + 0.4).translate([r_out * math.cos(ang), r_out * math.sin(ang), -0.2])
        solid = solid - notch
    return solid


def build_winding_coil_pack(p: AxialMotorCADParams) -> Manifold:
    """
    9-coil air-core copper winding array + Wye star collector bus +
    3 rigid U/V/W copper exit stubs pointing along -X (180 deg) through stator U-slot.
    """
    coil_h = p.stator_thickness - 0.8
    r_in = p.coil_inner_r - 0.5
    r_out = p.coil_outer_r + 0.5
    half_ang_out = math.radians(12.2)
    half_ang_in = math.radians(10.5)

    pts_outer = [
        (r_in * math.cos(-half_ang_in), r_in * math.sin(-half_ang_in)),
        (r_out * math.cos(-half_ang_out), r_out * math.sin(-half_ang_out)),
        (r_out * math.cos(half_ang_out), r_out * math.sin(half_ang_out)),
        (r_in * math.cos(half_ang_in), r_in * math.sin(half_ang_in)),
    ]
    wall = 1.6 if p.stator_od >= 60.0 else 1.2
    r_in_hole, r_out_hole = r_in + wall, r_out - wall
    ha_in_h, ha_out_h = half_ang_in * 0.52, half_ang_out * 0.62
    pts_inner = [
        (r_in_hole * math.cos(-ha_in_h), r_in_hole * math.sin(-ha_in_h)),
        (r_out_hole * math.cos(-ha_out_h), r_out_hole * math.sin(-ha_out_h)),
        (r_out_hole * math.cos(ha_out_h), r_out_hole * math.sin(ha_out_h)),
        (r_in_hole * math.cos(ha_in_h), r_in_hole * math.sin(ha_in_h)),
    ]

    single_coil = CrossSection([pts_outer]).extrude(coil_h) - CrossSection([pts_inner]).extrude(coil_h + 0.4).translate([0.0, 0.0, -0.2])
    # Top-side Wye collector bus ring lifts freely +Z with coil pack
    bus_ring = _ring(p.coil_inner_r + 0.3, p.coil_inner_r - 1.2, 1.4).translate([0.0, 0.0, coil_h - 1.4])
    solid = bus_ring
    for i in range(p.coil_count):
        solid = solid + single_coil.rotate([0.0, 0.0, (i + 0.5) * (360.0 / p.coil_count)])

    # 3 phase exit stubs from the 180 deg coil outer turn out past outer rim (clears mount & saddle)
    x_start = -(p.coil_outer_r - 0.4)
    x_end = -(p.stator_od / 2.0 + 1.8)
    stub_len = abs(x_end - x_start)
    for dy in (-2.0, 0.0, 2.0):
        stub = _cyl(p.wire_dia / 2.0, stub_len).rotate([0.0, -90.0, 0.0]).translate([x_start, dy, coil_h - 1.1])
        solid = solid + stub
    return solid


def build_hw_bearing(p: AxialMotorCADParams) -> Manifold:
    """Detailed single-shell shielded chrome-steel ball bearing (685ZZ / MR105ZZ)."""
    r_out = p.bearing_od / 2.0
    r_in = p.bearing_id / 2.0
    w = p.bearing_w
    body = _ring(r_out, r_in, w)
    # Recessed ZZ dust-shield groove on both faces (leaves central core solid so shells==1)
    groove_top = _ring(r_out - 0.85, r_in + 0.85, 0.35).translate([0.0, 0.0, w - 0.35])
    groove_bot = _ring(r_out - 0.85, r_in + 0.85, 0.35).translate([0.0, 0.0, -0.02])
    return body - groove_top - groove_bot


def build_hw_magnet(p: AxialMotorCADParams) -> Manifold:
    """Single beveled N52 neodymium cylinder magnet (flat bed, oriented vertically)."""
    r = p.magnet_dia / 2.0
    ch = 0.25
    main = _cyl(r, p.magnet_t - 2 * ch).translate([0.0, 0.0, ch])
    bot_c = Manifold.cylinder(ch + 0.05, r - ch, r, CIRC_SEGS, False)
    top_c = Manifold.cylinder(ch + 0.05, r, r - ch, CIRC_SEGS, False).translate([0.0, 0.0, p.magnet_t - ch - 0.05])
    return main + bot_c + top_c


def build_hw_shaft_m5(p: AxialMotorCADParams, c: dict) -> Manifold:
    """
    M5 stainless steel hex-head shaft bolt:
      - 8.0 mm AF hex head sits in bottom rotor pocket
      - Smooth Ø5.0 mm bearing journal shank
      - Precision milled 4.20 mm double-D anti-slip drive engaging top rotor & prop hub
      - Upper M5 prop mounting stud
    """
    z_s = c["z_shaft"]
    h_head = 3.40
    z_dd_start = c["z_turret_top"] - z_s
    z_dd_end = c["z_prop_nut"] - z_s - 0.05
    r_s = p.shaft_dia / 2.0

    head = _hex(p.hex_af, h_head)
    shank = _cyl(r_s, z_dd_start - h_head + 0.1).translate([0.0, 0.0, h_head - 0.05])
    dd_sec = _double_d_cyl(r_s, p.double_d_flat, z_dd_end - z_dd_start + 0.1).translate([0.0, 0.0, z_dd_start])
    stud = _cyl(r_s - 0.05, p.shaft_total_len - z_dd_end + 0.05).translate([0.0, 0.0, z_dd_end - 0.05])
    return head + shank + dd_sec + stud


def build_hw_prop_nut(p: AxialMotorCADParams) -> Manifold:
    """Flanged M5 hex prop spinner locknut."""
    flange = _cyl(5.5, 1.4)
    hex_body = _hex(p.hex_af, 3.2, 1.3)
    cap = Manifold.cylinder(2.9, 4.0, 1.8, CIRC_SEGS, False).translate([0.0, 0.0, 4.4])
    bore = _cyl(p.shaft_bore / 2.0, 8.0).translate([0.0, 0.0, -0.3])
    return (flange + hex_body + cap) - bore


def generate_motor(p: AxialMotorCADParams) -> tuple[dict, dict]:
    c = compute_assembly_coords(p)
    parts = {
        f"{p.prefix}_mount_base.stl": (build_mount_base(p, c), f"{p.key} Standoff Mount Base"),
        f"{p.prefix}_stator_carrier.stl": (build_stator_carrier(p), f"{p.key} Stator Carrier"),
        f"{p.prefix}_bearing_spacer.stl": (build_bearing_spacer(p, c), f"{p.key} Bearing Spacer"),
        f"{p.prefix}_rotor_bottom.stl": (build_rotor_cup(p, c, top=False), f"{p.key} Bottom Rotor Cup"),
        f"{p.prefix}_rotor_top.stl": (build_rotor_cup(p, c, top=True), f"{p.key} Top Rotor Cup"),
        f"{p.prefix}_prop_hub.stl": (build_prop_hub(p, c), f"{p.key} Cooling Prop Hub"),
        f"{p.prefix}_flux_ring.stl": (build_flux_ring(p), f"{p.key} Steel Flux Ring"),
        f"{p.prefix}_winding_coil_pack.stl": (build_winding_coil_pack(p), f"{p.key} 9-Coil Copper Pack"),
        f"{p.prefix}_hw_bearing.stl": (build_hw_bearing(p), f"{p.key} Bearing ({p.bearing_spec})"),
        f"{p.prefix}_hw_magnet_n52.stl": (build_hw_magnet(p), f"{p.key} N52 Magnet"),
        f"{p.prefix}_hw_shaft_m5.stl": (build_hw_shaft_m5(p, c), f"{p.key} M5 Hex Shaft Bolt"),
        f"{p.prefix}_hw_prop_nut.stl": (build_hw_prop_nut(p), f"{p.key} M5 Spinner Prop Nut"),
    }
    report = {}
    for fname, (mesh, label) in parts.items():
        info = _validate_and_save(mesh, OUT_DIR / fname, label)
        report[fname] = info
        print(
            f"  [OK] {fname:<34s} tris={info['triangles']:>6d}  vol={info['volume_mm3']:>8.1f} mm3  shells={info['shells']}  z_min={info['bbox'][2]}"
        )
    return report, c


def main() -> None:
    OUT_DIR.mkdir(parents=True, exist_ok=True)
    # Remove any stale files in stl dir before clean export
    for stale in OUT_DIR.glob("*.stl"):
        stale.unlink()

    print("Generating complete 9N12P Axial-Flux Motor STLs (24 meshes: CF-PETG + Metal Hardware)...")
    vtol_parts, vtol_coords = generate_motor(VTOL_PARAMS)
    quad_parts, quad_coords = generate_motor(QUAD_PARAMS)

    manifest = {
        "AF-6212-VTOL": {
            "params": {
                "stator_od_mm": VTOL_PARAMS.stator_od,
                "stator_thickness_mm": VTOL_PARAMS.stator_thickness,
                "turret_height_mm": VTOL_PARAMS.turret_height,
                "bearing_spec": VTOL_PARAMS.bearing_spec,
                "shaft_spec": f"M5 x {VTOL_PARAMS.shaft_total_len:.0f} mm Stainless Hex Bolt + Double-D",
                "magnets": f"24x N52 {VTOL_PARAMS.magnet_dia:.0f}x{VTOL_PARAMS.magnet_t:.0f}mm (12/side)",
            },
            "assembly_coords": vtol_coords,
            "parts": vtol_parts,
        },
        "AF-4408-QUAD": {
            "params": {
                "stator_od_mm": QUAD_PARAMS.stator_od,
                "stator_thickness_mm": QUAD_PARAMS.stator_thickness,
                "turret_height_mm": QUAD_PARAMS.turret_height,
                "bearing_spec": QUAD_PARAMS.bearing_spec,
                "shaft_spec": f"M5 x {QUAD_PARAMS.shaft_total_len:.1f} mm Stainless Hex Bolt + Double-D",
                "magnets": f"24x N52 {QUAD_PARAMS.magnet_dia:.0f}x{QUAD_PARAMS.magnet_t:.0f}mm (12/side)",
            },
            "assembly_coords": quad_coords,
            "parts": quad_parts,
        },
    }
    MANIFEST_PATH.write_text(json.dumps(manifest, indent=2) + "\n", encoding="utf-8")
    print(f"Manifest written to: {MANIFEST_PATH}")


if __name__ == "__main__":
    main()
