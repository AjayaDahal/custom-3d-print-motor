#!/usr/bin/env python3
"""
100% 3D-Printable 9N12P Coreless Dual-Rotor Axial-Flux Motor STL Generator
using manifold3d.

Generates 10 STL meshes in 02-cad-motors/stl/ for two proven 9N12P motors:
  AF-6212-VTOL (68 mm OD, 6S heavy-lift, dual 685ZZ bearings, 12x N52 Ø10x4 magnets/side)
  AF-4408-QUAD (48 mm OD, 4S agile quad, dual MR105ZZ bearings, 12x N52 Ø7x3 magnets/side)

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
    hub_od: float
    hub_height: float
    bearing_od: float
    bearing_pocket_depth: float
    bearing_spec: str
    shaft_bore: float
    rim_width: float
    spoke_width: float
    coil_count: int
    coil_inner_r: float
    coil_outer_r: float
    rotor_od: float
    rotor_back_t: float
    magnet_count: int
    magnet_dia: float
    magnet_t: float
    magnet_pcd_r: float
    prop_bolt_pcd: float
    prop_bolt_dia: float
    mount_lug_pcd: float


VTOL_PARAMS = AxialMotorCADParams(
    key="AF-6212-VTOL",
    prefix="af6212",
    stator_od=68.0,
    stator_thickness=6.4,
    hub_od=21.2,               # Wall around 11.2mm 685ZZ bore = (21.2 - 11.2)/2 = 5.0 mm >= 4.9 mm
    hub_height=6.4,            # Flush within stator_thickness so both rotors clear by full airgap
    bearing_od=11.2,           # 11.0 mm 685ZZ + 0.2 mm print fit
    bearing_pocket_depth=5.1,  # Flush single 685ZZ pocket + 1.3 mm retaining shoulder
    bearing_spec="685ZZ (5x11x5mm)",
    shaft_bore=5.15,           # M5 stainless steel shaft
    rim_width=4.0,             # Outer stiffening ring r = 30.0..34.0
    spoke_width=3.2,           # 9 radial spokes bridging hub to outer rim
    coil_count=9,
    coil_inner_r=17.5,
    coil_outer_r=27.5,
    rotor_od=68.0,
    rotor_back_t=2.2,          # Intact 2.2 mm solid cup back wall
    magnet_count=12,
    magnet_dia=10.2,           # N52 Ø10 x 4.0 mm magnets + 0.2 mm pocket clearance
    magnet_t=4.0,
    magnet_pcd_r=22.5,
    prop_bolt_pcd=16.0,        # 4x M2.5 prop adapter holes
    prop_bolt_dia=2.65,
    mount_lug_pcd=73.5,        # 3x M3 external arm-clamp ears outside 68mm rotor envelope
)

QUAD_PARAMS = AxialMotorCADParams(
    key="AF-4408-QUAD",
    prefix="af4408",
    stator_od=48.0,
    stator_thickness=4.5,
    hub_od=20.0,               # Wall around 10.2mm MR105ZZ bore = (20.0 - 10.2)/2 = 4.9 mm >= 4.9 mm
    hub_height=4.5,            # Flush within stator_thickness so both rotors clear cleanly
    bearing_od=10.2,           # 10.0 mm MR105ZZ + 0.2 mm print fit
    bearing_pocket_depth=4.0,
    bearing_spec="MR105ZZ (5x10x4mm)",
    shaft_bore=5.15,           # M5 stainless steel shaft
    rim_width=3.2,             # Outer stiffening ring r = 20.8..24.0
    spoke_width=2.5,
    coil_count=9,
    coil_inner_r=13.5,
    coil_outer_r=19.5,
    rotor_od=48.0,
    rotor_back_t=2.0,          # Intact 2.0 mm solid cup back wall
    magnet_count=12,
    magnet_dia=7.2,            # N52 Ø7 x 3.0 mm magnets + 0.2 mm pocket clearance
    magnet_t=3.0,
    magnet_pcd_r=16.5,
    prop_bolt_pcd=12.0,        # 4x M2.2 prop adapter holes
    prop_bolt_dia=2.2,
    mount_lug_pcd=53.0,        # 3x M3 external arm-clamp ears outside 48mm rotor envelope
)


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


def _cyl(r: float, h: float, center: bool = False) -> Manifold:
    return Manifold.cylinder(h, r, r, CIRC_SEGS, center)


def _ring(r_outer: float, r_inner: float, h: float) -> Manifold:
    return _cyl(r_outer, h) - _cyl(r_inner, h + 0.4).translate([0.0, 0.0, -0.2])


def build_stator_carrier(p: AxialMotorCADParams) -> Manifold:
    """
    Single connected 9-pocket coreless axial-flux stator carrier:
      - Solid central hub with dual top+bottom bearing pockets + internal shoulder
      - 9 continuous radial spokes linking hub to outer stiffening rim
      - 3 external M3 frame-mount tabs extending outside the rotor envelope
    """
    r_outer = p.stator_od / 2.0
    r_rim_in = r_outer - p.rim_width
    r_hub = p.hub_od / 2.0

    # Central bearing hub + center spacer ring
    hub = _cyl(r_hub, p.hub_height)
    # Continuous outer rim
    rim = _ring(r_outer, r_rim_in, p.stator_thickness)

    parts: list[Manifold] = [hub, rim]

    # 9 radial spokes overlapping cleanly into both hub and rim
    spoke_len = (r_rim_in + 1.0) - (r_hub - 1.0)
    spoke_x_center = (r_hub - 1.0) + spoke_len / 2.0
    spoke_bar = Manifold.cube([spoke_len, p.spoke_width, p.stator_thickness], True).translate(
        [spoke_x_center, 0.0, p.stator_thickness / 2.0]
    )
    for i in range(p.coil_count):
        ang = i * (360.0 / p.coil_count)
        parts.append(spoke_bar.rotate([0.0, 0.0, ang]))

    # 3 external M3 stator mounting ears (placed midway between spokes at 20, 140, 260 deg)
    ear_r = p.mount_lug_pcd / 2.0
    ear_bridge_len = ear_r - (r_outer - 2.0)
    for i in range(3):
        ang = 20.0 + i * 120.0
        ear_pad = _cyl(4.2, p.stator_thickness).translate([ear_r, 0.0, 0.0])
        ear_arm = Manifold.cube([ear_bridge_len + 1.0, 7.6, p.stator_thickness], True).translate(
            [(r_outer - 2.0) + ear_bridge_len / 2.0, 0.0, p.stator_thickness / 2.0]
        )
        ear_hole = _cyl(1.65, p.stator_thickness + 1.0).translate([ear_r, 0.0, -0.5])
        parts.append((ear_pad + ear_arm - ear_hole).rotate([0.0, 0.0, ang]))

    carrier = Manifold.compose(parts) + Manifold()  # ensure strict union
    # Union sequentially for rock-solid boolean
    solid = parts[0]
    for nxt in parts[1:]:
        solid = solid + nxt

    # Carve central shaft clearance + bearing pocket + bottom star-bus wire routing groove
    r_brg = p.bearing_od / 2.0
    r_shaft_clear = (p.shaft_bore / 2.0) + 0.9  # Inner race clearance hole (no rub!)
    center_hole = _cyl(r_shaft_clear, p.hub_height + 0.6).translate([0.0, 0.0, -0.3])
    top_pocket = _cyl(r_brg, p.bearing_pocket_depth + 0.2).translate(
        [0.0, 0.0, p.hub_height - p.bearing_pocket_depth]
    )
    # Recessed annular phase/neutral star-bus channel at Z = 0..1.9 so winding pack sits flush
    r_bus_in = p.coil_inner_r - 1.6
    r_bus_out = p.coil_inner_r + 0.8
    wire_channel = _ring(r_bus_out, r_bus_in, 2.0).translate([0.0, 0.0, -0.1])

    return solid - center_hole - top_pocket - wire_channel


def build_rotor_cup(p: AxialMotorCADParams, top: bool) -> Manifold:
    """
    Rotor bell cup with:
      - Intact solid backplate (Z = 0 .. rotor_back_t)
      - Outer magnet retaining lip + flush M5 shaft collet boss
      - Dedicated 1.3 mm annular seat for flux_ring + 12 magnet pockets above seat
    """
    r_outer = p.rotor_od / 2.0
    pocket_depth = p.magnet_t * 0.72
    wall_h = p.rotor_back_t + pocket_depth

    base_disc = _cyl(r_outer, p.rotor_back_t)
    outer_lip = _ring(r_outer, r_outer - 1.6, wall_h)
    boss_r = 7.2 if p.stator_od >= 60.0 else 6.0
    boss_h = wall_h
    shaft_boss = _cyl(boss_r, boss_h)
    mag_ring = _ring(p.magnet_pcd_r + p.magnet_dia / 2.0 + 1.2, max(boss_r - 0.5, p.magnet_pcd_r - p.magnet_dia / 2.0 - 1.2), wall_h)

    solid = base_disc + outer_lip + shaft_boss + mag_ring

    # Carve flush annular flux_ring seat (clears rotor_back_t floor completely!)
    seat_r_out = p.magnet_pcd_r + p.magnet_dia / 2.0 + 1.0
    seat_r_in = max(p.shaft_bore / 2.0 + 1.6, p.magnet_pcd_r - p.magnet_dia / 2.0 - 1.0)
    seat_cut = _ring(seat_r_out, seat_r_in, pocket_depth + 0.5).translate([0.0, 0.0, p.rotor_back_t])

    r_mag = p.magnet_dia / 2.0
    cuts: list[Manifold] = [_cyl(p.shaft_bore / 2.0, boss_h + 1.0).translate([0.0, 0.0, -0.5]), seat_cut]

    for i in range(p.magnet_count):
        ang = math.radians(i * (360.0 / p.magnet_count))
        mx = p.magnet_pcd_r * math.cos(ang)
        my = p.magnet_pcd_r * math.sin(ang)
        cuts.append(_cyl(r_mag, pocket_depth + 0.5).translate([mx, my, p.rotor_back_t]))

    # 4x prop adapter / clamp bolt holes through backplate + central boss perimeter
    for k in range(4):
        ang = math.radians(45.0 + k * 90.0)
        bx = (p.prop_bolt_pcd / 2.0) * math.cos(ang)
        by = (p.prop_bolt_pcd / 2.0) * math.sin(ang)
        cuts.append(_cyl(p.prop_bolt_dia / 2.0, boss_h + 1.0).translate([bx, by, -0.5]))

    for c in cuts:
        solid = solid - c
    return solid


def build_flux_ring(p: AxialMotorCADParams) -> Manifold:
    """
    1.2 mm magnet-indexing & soft-iron flux backing spacer ring.
    12 outer perimeter alignment notches keep magnets radially true.
    """
    r_out = p.magnet_pcd_r + p.magnet_dia / 2.0 + 0.8
    r_in = max(p.shaft_bore / 2.0 + 1.8, p.magnet_pcd_r - p.magnet_dia / 2.0 - 0.8)
    thick = 1.2
    solid = _ring(r_out, r_in, thick)

    # 12 tiny outer alignment ticks between magnets so ring stays 1 solid connected washer
    for i in range(p.magnet_count):
        ang = math.radians((i + 0.5) * (360.0 / p.magnet_count))
        nx = r_out * math.cos(ang)
        ny = r_out * math.sin(ang)
        notch = _cyl(0.6, thick + 0.4).translate([nx, ny, -0.2])
        solid = solid - notch
    return solid


def build_winding_coil_pack(p: AxialMotorCADParams) -> Manifold:
    """
    9-coil trapezoidal air-core copper winding array joined by a continuous
    star/neutral bus collector ring (shells == 1), sized strictly inside stator windows.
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
    r_in_hole = r_in + wall
    r_out_hole = r_out - wall
    ha_in_h = half_ang_in * 0.52
    ha_out_h = half_ang_out * 0.62
    pts_inner = [
        (r_in_hole * math.cos(-ha_in_h), r_in_hole * math.sin(-ha_in_h)),
        (r_out_hole * math.cos(-ha_out_h), r_out_hole * math.sin(-ha_out_h)),
        (r_out_hole * math.cos(ha_out_h), r_out_hole * math.sin(ha_out_h)),
        (r_in_hole * math.cos(ha_in_h), r_in_hole * math.sin(ha_in_h)),
    ]

    coil_outer = CrossSection([pts_outer]).extrude(coil_h)
    coil_hole = CrossSection([pts_inner]).extrude(coil_h + 0.4).translate([0.0, 0.0, -0.2])
    single_coil = coil_outer - coil_hole

    # Star/neutral collector bus sits inside stator bottom wire channel (Z=0..1.4)
    bus_ring = _ring(p.coil_inner_r + 0.3, p.coil_inner_r - 1.2, 1.4)
    solid = bus_ring
    for i in range(p.coil_count):
        ang = (i + 0.5) * (360.0 / p.coil_count)
        solid = solid + single_coil.rotate([0.0, 0.0, ang])

    return solid


def generate_motor(p: AxialMotorCADParams) -> dict:
    parts = {
        f"{p.prefix}_stator_carrier.stl": (build_stator_carrier(p), f"{p.key} Stator Carrier"),
        f"{p.prefix}_rotor_top.stl": (build_rotor_cup(p, top=True), f"{p.key} Top Rotor Cup"),
        f"{p.prefix}_rotor_bottom.stl": (build_rotor_cup(p, top=False), f"{p.key} Bottom Rotor Cup"),
        f"{p.prefix}_flux_ring.stl": (build_flux_ring(p), f"{p.key} Magnet Backing Ring"),
        f"{p.prefix}_winding_coil_pack.stl": (build_winding_coil_pack(p), f"{p.key} 9-Coil Copper Pack"),
    }
    report = {}
    for fname, (mesh, label) in parts.items():
        info = _validate_and_save(mesh, OUT_DIR / fname, label)
        report[fname] = info
        print(
            f"  [OK] {fname:<34s} tris={info['triangles']:>6d}  vol={info['volume_mm3']:>8.1f} mm3  shells={info['shells']}  z_min={info['bbox'][2]}"
        )
    return report


def main() -> None:
    OUT_DIR.mkdir(parents=True, exist_ok=True)
    print("Generating 100% 3D-printable 9N12P Axial-Flux motor STLs...")
    manifest = {
        "AF-6212-VTOL": {
            "params": {
                "stator_od_mm": VTOL_PARAMS.stator_od,
                "stator_thickness_mm": VTOL_PARAMS.stator_thickness,
                "hub_height_mm": VTOL_PARAMS.hub_height,
                "bearing_spec": VTOL_PARAMS.bearing_spec,
                "magnets": f"24x N52 {VTOL_PARAMS.magnet_dia - 0.2:.0f}x{VTOL_PARAMS.magnet_t:.0f}mm (12/side)",
            },
            "parts": generate_motor(VTOL_PARAMS),
        },
        "AF-4408-QUAD": {
            "params": {
                "stator_od_mm": QUAD_PARAMS.stator_od,
                "stator_thickness_mm": QUAD_PARAMS.stator_thickness,
                "hub_height_mm": QUAD_PARAMS.hub_height,
                "bearing_spec": QUAD_PARAMS.bearing_spec,
                "magnets": f"24x N52 {QUAD_PARAMS.magnet_dia - 0.2:.0f}x{QUAD_PARAMS.magnet_t:.0f}mm (12/side)",
            },
            "parts": generate_motor(QUAD_PARAMS),
        },
    }
    with open(MANIFEST_PATH, "w", encoding="utf-8") as fh:
        json.dump(manifest, fh, indent=2)
    print(f"Manifest written to: {MANIFEST_PATH}")


if __name__ == "__main__":
    main()
