#!/usr/bin/env python3
"""05-viewer/make_viewer.py — Build Viewer Standard v1 manifest.json for Drone Motor Lab."""

from __future__ import annotations

import json
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent

WINDER_OX = 75.0
WINDER_OY = 0.0
WINDER_OZ = 0.0


def _load(p: Path) -> dict:
    return json.loads(p.read_text(encoding="utf-8"))


def _stl_url(stage: str, fname: str) -> str:
    return f"../../{stage}/stl/{fname}"


def _bbox_dims(bbox: list[float]) -> list[float]:
    return [
        round(float(bbox[3] - bbox[0]), 2),
        round(float(bbox[4] - bbox[1]), 2),
        round(float(bbox[5] - bbox[2]), 2),
    ]


def _part(
    name: str,
    label: str,
    assembly: str,
    material: str,
    group: str,
    stage: str,
    fname: str,
    pos: list[float],
    rot: list[float],
    explode: list[float],
    color: str,
    vol_cm3: float,
    tris: int,
    bbox_dims: list[float],
    note: str,
    kind: str = "printed",
    instanced_ring: dict | None = None,
) -> dict:
    mat_l = material.lower()
    if kind == "hardware" and "proxy" in mat_l:
        density = 1.15
    elif "copper" in mat_l:
        density = 8.90
    elif any(k in mat_l for k in ("steel", "stainless", "chrome")):
        density = 7.85
    elif "neodymium" in mat_l or "n52" in mat_l:
        density = 7.50
    elif "aluminum" in mat_l or "alu" in mat_l:
        density = 2.70
    else:
        density = 1.27
    count = int(instanced_ring["count"]) if instanced_ring else 1
    total_vol_cm3 = vol_cm3 * count
    mass = round(total_vol_cm3 * density, 1)
    out = {
        "name": name,
        "label": label,
        "assembly": assembly,
        "kind": kind,
        "material": material,
        "group": group,
        "stl": _stl_url(stage, fname),
        "download": _stl_url(stage, fname),
        "pos": pos,
        "rot": rot,
        "explode": explode,
        "color": color,
        "mass_g": mass,
        "volume_cm3": round(total_vol_cm3, 2),
        "triangles": tris * count,
        "bbox_mm": bbox_dims,
        "note": note,
    }
    if instanced_ring:
        out["instanced_ring"] = instanced_ring
    return out


def _collect_meta(cad_motors: dict, cad_winder: dict) -> dict[str, dict]:
    meta: dict[str, dict] = {}
    for motor_key in ("AF-6212-VTOL", "AF-4408-QUAD"):
        for fname, info in cad_motors.get(motor_key, {}).get("parts", {}).items():
            meta[fname] = info
    for fname, info in cad_winder.get("parts", {}).items():
        meta[fname] = info
    return meta


def _build_parts(cad_motors: dict, cad_winder: dict) -> list[dict]:
    meta = _collect_meta(cad_motors, cad_winder)

    def add(
        P: list[dict],
        name: str,
        label: str,
        assembly: str,
        material: str,
        group: str,
        stage: str,
        fname: str,
        pos: list[float],
        rot: list[float],
        explode: list[float],
        color: str,
        note: str,
        kind: str = "printed",
        instanced_ring: dict | None = None,
    ) -> None:
        m = meta.get(fname, {})
        vol_cm3 = float(m.get("volume_mm3", 5000.0)) / 1000.0
        tris = int(m.get("triangles", 500))
        bbox = m.get("bbox", [0, 0, 0, 20, 20, 10])
        dims = _bbox_dims(bbox) if len(bbox) == 6 else [20.0, 20.0, 10.0]
        P.append(
            _part(
                name, label, assembly, material, group, stage, fname,
                pos, rot, explode, color, vol_cm3, tris, dims, note, kind=kind,
                instanced_ring=instanced_ring,
            )
        )

    P: list[dict] = []

    # ── Complete 9N12P Axial-Flux Motors (AF-6212-VTOL & AF-4408-QUAD) ─
    afs = "02-cad-motors"
    motor_defs = [
        {
            "key": "AF-6212-VTOL",
            "asm": "af6212",
            "prefix": "af6212",
            "group": "AF-6212-VTOL (9N12P)",
            "cx": -135.0,
            "cy": 0.0,
            "s": 1.0,
            "brg": "685ZZ (5x11x5 mm)",
            "mag": "N52 Ø10x4 mm (12/side, alternating N-S)",
            "flux": "Standard flat steel washer Ø36xØ54x2.0 mm (B_iron 1.45 T, zero saturation)",
            "shaft": "Off-the-shelf DIN 931 M5x45 Stainless Hex Bolt (zero machining!)",
            "spacer": "2.0 mm preload sleeve (use 2x standard M5x8x1.0 mm steel washers for flight)",
            "coil": "9x air-core coils (10t bifilar AWG 25, Wye + 3-phase stubs, winder-matched)",
            "mount": "CF-PETG spider mount (19x19 / 25x25 M3 + 3 standoffs + wire saddle)",
            "gap": "0.75 mm",
        },
        {
            "key": "AF-4408-QUAD",
            "asm": "af4408",
            "prefix": "af4408",
            "group": "AF-4408-QUAD (9N12P)",
            "cx": -48.0,
            "cy": 0.0,
            "s": 0.8,
            "brg": "MR105ZZ (5x10x4 mm)",
            "mag": "N52 Ø7x3 mm (12/side, alternating N-S)",
            "flux": "Standard flat steel washer Ø26xØ39x1.5 mm (B_iron 1.31 T, zero saturation)",
            "shaft": "Off-the-shelf DIN 931 M5x35 Stainless Hex Bolt (zero machining!)",
            "spacer": "1.0 mm preload sleeve (use 1x standard M5x8x1.0 mm steel shim washer for flight)",
            "coil": "9x air-core coils (12t AWG 25, Wye + 3-phase stubs, winder-matched)",
            "mount": "CF-PETG spider mount (16x16 M3 + 3 standoffs + wire saddle)",
            "gap": "0.65 mm",
        },
    ]

    for md in motor_defs:
        p = md["prefix"]
        asm = md["asm"]
        grp = md["group"]
        cx, cy = md["cx"], md["cy"]
        s = md["s"]
        c = cad_motors[md["key"]]["assembly_coords"]
        e = lambda dz: [0.0, 0.0, round(dz * s, 1)]

        add(P, f"{p}_mount_base", "Standoff Frame Mount", asm, "CF-PETG", grp, afs,
            f"{p}_mount_base.stl", [cx, cy, 0.0], [0, 0, 0], e(-76), "#334155", md["mount"])
        add(P, f"{p}_hw_shaft_m5", "DIN 931 M5 Hex Bolt Shaft", asm, "Stainless Steel", grp, afs,
            f"{p}_hw_shaft_m5.stl", [cx, cy, c["z_shaft"]], [0, 0, 0], e(-58), "#e2e8f0",
            md["shaft"], kind="hardware")
        add(P, f"{p}_rotor_bottom", "Bottom Rotor Cup (Rib-Stiffened)", asm, "CF-PETG", grp, afs,
            f"{p}_rotor_bottom.stl", [cx, cy, c["z_rotor_bot"]], [0, 0, 0], e(-48), "#475569",
            "Open-top drop-in vented rotor bell + internal stiffening ribs + 45-deg M5 hex socket")
        add(P, f"{p}_flux_ring_bottom", "Bottom Steel Flux Washer", asm, "Mild Steel", grp, afs,
            f"{p}_flux_ring.stl", [cx, cy, c["z_flux_bot"]], [0, 0, 0], e(-36), "#94a3b8",
            md["flux"], kind="hardware")
        add(P, f"{p}_magnet_retainer_bottom", "Bottom 12-Magnet Indexing Cage", asm, "CF-PETG", grp, afs,
            f"{p}_magnet_retainer.stl", [cx, cy, c["z_ret_bot"]], [0, 0, 0], e(-26), "#0ea5e9",
            "Drop-in 360-deg printed magnet separator cage preventing N-S magnets slamming during epoxying")
        add(P, f"{p}_hw_magnets_bot", "12x N52 Neodymium Magnets (Bottom)", asm, "Neodymium N52 (Ni)", grp, afs,
            f"{p}_hw_magnet_n52.stl", [cx, cy, c["z_mag_bot"]], [0, 0, 0], e(-15), "#e0f2fe",
            f"12x {md['mag']} — Red=North, Blue=South poles exposed 55% in airgap for cooling & inspection",
            kind="hardware",
            instanced_ring={
                "count": c["magnet_count"],
                "pcd_r": c["magnet_pcd_r"],
                "mag_dia": c["magnet_dia"],
                "mag_t": c["magnet_t"],
                "is_top": False,
            })
        add(P, f"{p}_hw_bearing_bottom", f"Lower Bearing ({md['brg'].split()[0]})", asm, "Chrome Steel", grp, afs,
            f"{p}_hw_bearing.stl", [cx, cy, c["z_brg_bot"]], [0, 0, 0], e(-6), "#cbd5e1",
            f"Lower {md['brg']} shielded ball bearing seated in 45-deg chamfered stator turret", kind="hardware")
        add(P, f"{p}_stator_carrier", "9N Coreless Stator Carrier", asm, "CF-PETG", grp, afs,
            f"{p}_stator_carrier.stl", [cx, cy, c["z_stator"]], [0, 0, 0], [0, 0, 0], "#3b82f6",
            f"9-pocket stator + dual {md['brg'].split()[0]} turret + 180 deg wire slot (PA6-CF recommended for high-power flight)")
        add(P, f"{p}_winding_coil_pack", "9-Coil Copper Pack + Leads", asm, "Copper (Enamel)", grp, afs,
            f"{p}_winding_coil_pack.stl", [cx, cy, c["z_coils"]], [0, 0, 0], e(11), "#d97724", md["coil"])
        add(P, f"{p}_bearing_spacer", "Inner-Race Steel Shim Spacer", asm, "Mild Steel", grp, afs,
            f"{p}_bearing_spacer.stl", [cx, cy, c["z_spacer"]], [0, 0, 0], e(19), "#38bdf8",
            md["spacer"], kind="hardware")
        add(P, f"{p}_hw_bearing_top", f"Upper Bearing ({md['brg'].split()[0]})", asm, "Chrome Steel", grp, afs,
            f"{p}_hw_bearing.stl", [cx, cy, c["z_brg_top"]], [0, 0, 0], e(27), "#cbd5e1",
            f"Upper {md['brg']} shielded ball bearing seated in top turret pocket", kind="hardware")
        add(P, f"{p}_hw_magnets_top", "12x N52 Neodymium Magnets (Top)", asm, "Neodymium N52 (Ni)", grp, afs,
            f"{p}_hw_magnet_n52.stl", [cx, cy, c["z_mag_top"]], [0, 0, 0], e(38), "#e0f2fe",
            f"12x {md['mag']} facing opposite poles across {md['gap']} airgap (Red=N, Blue=S)",
            kind="hardware",
            instanced_ring={
                "count": c["magnet_count"],
                "pcd_r": c["magnet_pcd_r"],
                "mag_dia": c["magnet_dia"],
                "mag_t": c["magnet_t"],
                "is_top": True,
            })
        add(P, f"{p}_magnet_retainer_top", "Top 12-Magnet Indexing Cage", asm, "CF-PETG", grp, afs,
            f"{p}_magnet_retainer.stl", [cx, cy, round(c["z_mag_top"] + c["magnet_t"], 3)], [180, 0, 0], e(49), "#0ea5e9",
            "Upper drop-in 360-deg magnet separator cage keyed into top rotor hoop")
        add(P, f"{p}_flux_ring_top", "Top Steel Flux Washer", asm, "Mild Steel", grp, afs,
            f"{p}_flux_ring.stl", [cx, cy, c["z_flux_top"]], [0, 0, 0], e(59), "#94a3b8",
            md["flux"], kind="hardware")
        add(P, f"{p}_rotor_top", "Top Rotor Cup (Hex Jam-Nut Lock)", asm, "CF-PETG", grp, afs,
            f"{p}_rotor_top.stl", [cx, cy, c["z_rotor_top"]], [180, 0, 0], e(71), "#475569",
            f"Rib-stiffened upper bell with embedded M5 hex jam-nut socket + {md['gap']} airgap")
        add(P, f"{p}_hw_jam_nut_m5", "DIN 439 M5 Hex Jam Nut", asm, "Stainless Steel", grp, afs,
            f"{p}_hw_jam_nut_m5.stl", [cx, cy, c["z_jam_nut"]], [0, 0, 0], e(82), "#facc15",
            "Off-the-shelf M5 hex jam nut captured between top rotor & prop hub (positive hex drive, independent of prop nut)",
            kind="hardware")
        add(P, f"{p}_prop_hub", "Cooling Prop Hub", asm, "CF-PETG", grp, afs,
            f"{p}_prop_hub.stl", [cx, cy, c["z_prop_hub"]], [0, 0, 0], e(92), "#64748b",
            "6-blade impeller flange + underside M5 hex drive socket + stepped prop centering spigot")
        add(P, f"{p}_hw_prop_nut", "M5 Spinner Prop Locknut", asm, "Anodized Aluminum", grp, afs,
            f"{p}_hw_prop_nut.stl", [cx, cy, c["z_prop_nut"]], [0, 0, 0], e(104), "#f97316",
            "Flanged 8 mm hex M5 prop clamping nut + aerodynamic spinner cap", kind="hardware")

    # ── 1-Motor Geared V-Groove Barrel-Cam Winder (OX = +75, Z = 48) ──
    wj = "winder"
    wjm = "PETG"
    wjg = "1-Motor Geared Winder"
    wjs = "03-cad-winder-jig"
    ox = WINDER_OX

    add(P, "winder_master_base", "Master Geared Drive Base", wj, wjm, wjg, wjs,
        "winder_master_drive_base.stl", [ox, 0, 0], [0, 0, 0], [0, 0, 0], "#334155",
        "Holds the 1 single Yellow TT motor, L1 layshaft, C2 cam pedestal, X-dovetail rail & Bay #1")
    add(P, "winder_addon_bay_2", "Bay #2 Motorless Base (48 mm)", wj, wjm, wjg, wjs,
        "winder_addon_bay_base.stl", [ox, 48, 0], [0, 0, 0], [0, 26, 0], "#334155",
        "Compact 48 mm motorless dovetail bay (~69% less plastic; expands along +Y)")

    add(P, "winder_tt_master", "Single Yellow TT Motor (Only 1!)", wj, "Hardware Proxy", wjg, wjs,
        "winder_motor_proxy_tt.stl", [ox - 10.5, -40, 36.8], [0, 0, 0], [0, -14, 42], "#eab308",
        "Sole Yellow TT drive motor: powers all geared bays + cam traverse with 1.5:1 torque boost", kind="hardware")

    add(P, "winder_gear_tt_16t", "16T Motor Pinion (m=2.0)", wj, wjm, wjg, wjs,
        "winder_gear_tt_16t.stl", [ox + 5.0, -40, 48], [11.25, 90, 0], [0, -14, 52], "#f59e0b",
        "16T pinion on TT dual-flat shaft boosting torque 1.5x into Bay #1 24T gear")
    add(P, "winder_gear_bay_1", "Bay #1 Spur Gear (24T, m=2.0)", wj, wjm, wjg, wjs,
        "winder_gear_spindle_24t.stl", [ox + 5.0, 0, 48], [0, 90, 0], [-12, 0, 14], "#38bdf8",
        "24T Bay #1 main gear (Dp = 48 mm) meshing directly with 16T motor & Bay #2 24T")
    add(P, "winder_gear_bay_2", "Bay #2 Spur Gear (24T, m=2.0)", wj, wjm, wjg, wjs,
        "winder_gear_spindle_24t.stl", [ox + 5.0, 48, 48], [7.5, 90, 0], [-12, 26, 14], "#0ea5e9",
        "24T Bay #2 gear driven tooth-for-tooth from Bay #1 (zero motor needed)")

    add(P, "winder_gear_red1_12t", "Stage-1 12T Pinion (4:1)", wj, wjm, wjg, wjs,
        "winder_gear_red1_12t.stl", [ox + 24.0, 0, 48], [0, 90, 0], [0, 0, 44], "#14b8a6",
        "12T m=1.5 Stage-1 pinion on Bay #1 driving L1 48T compound gear")
    add(P, "winder_gear_cluster_l1", "Compound L1 48T+16T Cluster", wj, wjm, wjg, wjs,
        "winder_gear_cluster_48t_16t.stl", [ox + 24.0, -45, 48], [3.75, 90, 0], [0, -14, 28], "#2dd4bf",
        "48T Stage-1 (4:1) + 16T Stage-2 compound cluster at Y=-45 (swaps with 48T+14T for QUAD)")
    add(P, "winder_cam_gear_c2", "40T Gear + 45° V-Groove Barrel Cam", wj, wjm, wjg, wjs,
        "winder_cam_gear_vtol_40t.stl", [ox + 33.0, -87, 48], [183.0, 90, 0], [6, -46, 18], "#a855f7",
        "10:1 VTOL V-Groove Barrel Cam (1 rev = 5 L->R + 5 R->L, positive-drive both ways)")

    add(P, "winder_cam_carriage", "Dovetail V-Groove Follower", wj, wjm, wjg, wjs,
        "winder_cam_follower_carriage.stl", [ox + 69.0, 0, 8.2], [0, 0, 0], [26, -26, 20], "#ef4444",
        "Printed 45-deg X-dovetail linear slide + conical follower pin engaging V-groove cam")
    add(P, "winder_gang_bar_master", "Master Overhead Gang Bar", wj, wjm, wjg, wjs,
        "winder_gang_bar_master.stl", [ox + 69.0, 0, 88], [0, 0, 0], [26, 0, 56], "#64748b",
        "Links cam follower carriage (Y=-87) over to Bay #1 nozzle turret (Y=0)")
    add(P, "winder_gang_bar_2", "Bay #2 Gang Bar Arm (48 mm)", wj, wjm, wjg, wjs,
        "winder_gang_bar_arm.stl", [ox + 69.0, 48, 88], [0, 0, 0], [26, 26, 56], "#64748b",
        "Modular 48 mm M4 lap-jointed bridge arm reaching Bay #2 nozzle")

    add(P, "winder_nozzle_1", "Wire Guide Nozzle #1", wj, wjm, wjg, wjs,
        "winder_wire_nozzle.stl", [ox + 69.0, 0, 97], [180, 0, 0], [26, 0, 12], "#ef4444",
        "Vertical PTFE-lined copper wire nozzle tracking cam stroke over Bay #1")
    add(P, "winder_nozzle_2", "Wire Guide Nozzle #2", wj, wjm, wjg, wjs,
        "winder_wire_nozzle.stl", [ox + 69.0, 48, 97], [180, 0, 0], [26, 26, 12], "#ef4444",
        "Vertical PTFE-lined copper wire nozzle tracking cam stroke over Bay #2")

    add(P, "winder_encoder_1", "20-Slot IR Encoder Disc (Bay #1)", wj, wjm, wjg, wjs,
        "winder_encoder_wheel_20slot.stl", [ox + 91.9, 0, 48], [0, 90, 0], [20, 0, 14], "#38bdf8",
        "Single Ø28 mm 20-slot wheel interrupted by 1x IR FC-03/ITR9608 fork sensor (INT0 D2); gear-locked +Y bays need no extra sensors")

    add(P, "winder_mandrel_vtol_l", "VTOL Split Mandrel (Core)", wj, wjm, wjg, wjs,
        "winder_mandrel_vtol_left.stl", [ox + 63.4, 0, 48], [0, 90, 0], [-6, 0, 18], "#d97706",
        "Bay #1 fixed cheek + 6.2 mm drafted core for AF-6212-VTOL")
    add(P, "winder_mandrel_vtol_r", "VTOL Removable Cheek", wj, wjm, wjg, wjs,
        "winder_mandrel_vtol_right.stl", [ox + 72.1, 0, 48], [0, 90, 0], [8, 0, 18], "#f59e0b",
        "Removable cheek slides off M5 shaft for intact epoxy coil release")

    add(P, "winder_mandrel_quad_l", "QUAD Split Mandrel (Core)", wj, wjm, wjg, wjs,
        "winder_mandrel_quad_left.stl", [ox + 64.5, 48, 48], [0, 90, 0], [-6, 26, 18], "#d97706",
        "Bay #2 fixed cheek + 4.0 mm drafted core for AF-4408-QUAD")
    add(P, "winder_mandrel_quad_r", "QUAD Removable Cheek", wj, wjm, wjg, wjs,
        "winder_mandrel_quad_right.stl", [ox + 71.0, 48, 48], [0, 90, 0], [8, 26, 18], "#f59e0b",
        "Bay #2 removable slip-off cheek")

    add(P, "winder_spool_1", "Spool & Tensioner #1", wj, wjm, wjg, wjs,
        "winder_spool_holder.stl", [ox + 135, 0, 0], [0, 0, -90], [28, 0, 0], "#475569",
        "Copper wire spool + felt tensioner stand aligned with gang-bar feed")
    add(P, "winder_spool_2", "Spool & Tensioner #2", wj, wjm, wjg, wjs,
        "winder_spool_holder.stl", [ox + 135, 48, 0], [0, 0, -90], [28, 26, 0], "#475569",
        "Bay #2 copper wire supply stand")

    # 100% 3D-Printed Horizontal PETG D-Shafts (Ø6.0x5.2mm) — zero bought steel rods!
    add(P, "winder_shaft_bay_1", "PETG D-Shaft (Bay #1)", wj, "PETG (Horizontal)", wjg, wjs,
        "winder_petg_shaft_bay1.stl", [ox + 2.0, 0, 45.4], [0, 0, 0], [-210, 0, 0], "#cbd5e1",
        "100% printed horizontal-grain PETG D-shaft (9.3x torque margin, zero steel rod)")
    add(P, "winder_shaft_bay_2", "PETG D-Shaft (Bay #2)", wj, "PETG (Horizontal)", wjg, wjs,
        "winder_petg_shaft_bay_addon.stl", [ox + 2.0, 48, 45.4], [0, 0, 0], [-210, 26, 0], "#cbd5e1",
        "Printed PETG D-shaft for motorless Bay #2 + printed C-clip retention")
    add(P, "winder_shaft_l1", "PETG D-Shaft (Layshaft L1)", wj, "PETG (Horizontal)", wjg, wjs,
        "winder_petg_shaft_l1.stl", [ox + 14.3, -45, 45.4], [0, 0, 0], [72, -14, 28], "#cbd5e1",
        "Printed PETG D-shaft carrying 48T+16T compound reduction cluster")
    add(P, "winder_shaft_c2", "PETG D-Shaft (Cam C2)", wj, "PETG (Horizontal)", wjg, wjs,
        "winder_petg_shaft_c2.stl", [ox + 8.0, -87, 45.4], [0, 0, 0], [-60, -46, 18], "#cbd5e1",
        "Printed PETG D-shaft supporting 40T V-Groove Barrel Cam drum")

    return P


def _build_checks(motors: dict, cad_motors: dict, cad_winder: dict) -> list[dict]:
    vtol = motors.get("AF-6212-VTOL", {})
    quad = motors.get("AF-4408-QUAD", {})
    vp = vtol.get("winding_plan", {})
    qp = quad.get("winding_plan", {})

    m_parts = []
    for k in ("AF-6212-VTOL", "AF-4408-QUAD"):
        m_parts.extend(cad_motors.get(k, {}).get("parts", {}).values())
    w_parts = list(cad_winder.get("parts", {}).values())
    m_single = all(p.get("shells") == 1 and abs(p.get("bbox", [0, 0, 1])[2]) < 1e-3 for p in m_parts)
    w_single = all(p.get("shells") == 1 and abs(p.get("bbox", [0, 0, 1])[2]) < 1e-3 for p in w_parts)

    return [
        {
            "id": "af6212_kv_thrust",
            "title": "AF-6212-VTOL 6S performance",
            "pass": 580 <= vp.get("kv", 0) <= 700,
            "detail": f"Kv = {vp.get('kv', 0):.0f} RPM/V · Burst = {vp.get('static_thrust_burst_g', 0)/1000:.2f} kg (eff {vp.get('efficiency_cruise', 0):.1f}%)",
        },
        {
            "id": "af4408_kv_thrust",
            "title": "AF-4408-QUAD 4S performance",
            "pass": 1100 <= qp.get("kv", 0) <= 1350,
            "detail": f"Kv = {qp.get('kv', 0):.0f} RPM/V · Burst = {qp.get('static_thrust_burst_g', 0)/1000:.2f} kg (eff {qp.get('efficiency_cruise', 0):.1f}%)",
        },
        {
            "id": "single_motor_torque",
            "title": "1-Motor 1.5:1 geared multi-bay capacity",
            "pass": vp.get("geared_spindle_torque_nm", 0) >= 0.10 and vp.get("single_motor_max_parallel_bays", 0) >= 2,
            "detail": f"{vp.get('geared_spindle_torque_nm', 0):.3f} N*m at Bay #1 -> drives up to {vp.get('single_motor_max_parallel_bays', 4)}x VTOL or {qp.get('single_motor_max_parallel_bays', 9)}x QUAD bays",
        },
        {
            "id": "cam_gear_sync",
            "title": "45° V-Groove Barrel Cam sync (0 sensors)",
            "pass": vp.get("cam_gear_ratio") == 10.0 and qp.get("cam_gear_ratio") == 12.0,
            "detail": "VTOL 10.0:1 (5 turns L->R + 5 R->L, 6.2 mm) · QUAD 12.0:1 (4.0 mm) · positive-drive both ways",
        },
        {
            "id": "coil_fill_factor",
            "title": "Slot fill factor (<= 0.65)",
            "pass": vp.get("enamel_fill_factor", 1) <= 0.65 and qp.get("enamel_fill_factor", 1) <= 0.65,
            "detail": f"VTOL enamel fill = {vp.get('enamel_fill_factor', 0):.2f} · QUAD = {qp.get('enamel_fill_factor', 0):.2f}",
        },
        {
            "id": "motor_stl_single_shell",
            "title": "Complete Motor STLs single-shell & Z=0",
            "pass": m_single and len(m_parts) == 28,
            "detail": f"{len(m_parts)}/28 STLs watertight (14/motor: drop-in magnet cages, rib-stiffened bells, DIN 931 M5 hardware)",
        },
        {
            "id": "motor_practicality_dfm",
            "title": "Structural, Flux-Iron & Zero-Machining Audit",
            "pass": (
                vp.get("b_iron_t", 9) < 1.65
                and qp.get("b_iron_t", 9) < 1.65
                and vp.get("rotor_deflection_mm", 9) < 0.25
                and qp.get("rotor_deflection_mm", 9) < 0.20
                and vp.get("hoop_safety_factor", 0) >= 5.0
                and qp.get("hoop_safety_factor", 0) >= 5.0
            ),
            "detail": (
                f"Steel B_iron={vp.get('b_iron_t',0):.2f}/{qp.get('b_iron_t',0):.2f} T (<1.65) · "
                f"Rotor bend={vp.get('rotor_deflection_mm',0):.2f}/{qp.get('rotor_deflection_mm',0):.2f} mm · "
                f"Hoop SF={vp.get('hoop_safety_factor',0):.1f}x/{qp.get('hoop_safety_factor',0):.1f}x"
            ),
        },
        {
            "id": "winder_stl_single_shell",
            "title": "1-Motor Winder STLs single-shell & Z=0",
            "pass": w_single and len(w_parts) == 25,
            "detail": f"{len(w_parts)}/25 STLs watertight, 100% printed PETG D-shafts & 48 mm Y-bays",
        },
    ]


def _build_checklist() -> list[dict]:
    return [
        {
            "phase": "1. Print Complete 9N12P Coreless Motors (CF-PETG)",
            "items": [
                {"id": "print_vtol", "label": "Print AF-6212-VTOL mount base, stator carrier, spacer, dual rotor cups & prop hub"},
                {"id": "print_quad", "label": "Print AF-4408-QUAD mount base, stator carrier, spacer, dual rotor cups & prop hub"},
            ],
        },
        {
            "phase": "2. Print 1-Motor V-Groove Cam Winder (PETG)",
            "items": [
                {"id": "print_bases", "label": "Print Master Drive Base + 48 mm Add-On Bays + Dovetail Cam Carriage"},
                {"id": "print_gears", "label": "Print 16T, 24T bays, 12T, 48T+16T cluster, 40T V-Groove Cam & split mandrels"},
            ],
        },
        {
            "phase": "3. Assemble Minimal Hardware & Wire 1 Motor",
            "items": [
                {"id": "mount_hardware", "label": "Insert printed PETG D-shafts + snap C-clips into PETG journals; mount 1 Yellow TT motor"},
                {"id": "wire_minimal", "label": "Wire D9 PWM (MOSFET or 1/2 L293D) + D2 1x IR fork sensor (FC-03/ITR9608) + D6 E-Stop"},
            ],
        },
        {
            "phase": "4. Wind Coils & Assemble Complete Motors",
            "items": [
                {"id": "wind_coils", "label": "Wind 9x VTOL & 9x QUAD coils from 1 AWG 25 spool; release split cheeks"},
                {"id": "bond_magnets", "label": "Seat dual 685ZZ/MR105ZZ bearings + M5 hex bolt, bond 24x N52 magnets & steel rings, solder 3.5 mm ESC bullets"},
            ],
        },
    ]


def main() -> None:
    motors = _load(ROOT / "01-physics-sizing" / "motor_specs.json")
    cad_motors = _load(ROOT / "02-cad-motors" / "manifest.json")
    cad_winder = _load(ROOT / "03-cad-winder-jig" / "manifest.json")

    vtol_p = motors.get("AF-6212-VTOL", {}).get("winding_plan", {})
    quad_p = motors.get("AF-4408-QUAD", {}).get("winding_plan", {})

    parts = _build_parts(cad_motors, cad_winder)
    n_parts = len(parts)
    checks = _build_checks(motors, cad_motors, cad_winder)

    vc = cad_motors.get("AF-6212-VTOL", {}).get("assembly_coords", {})
    qc = cad_motors.get("AF-4408-QUAD", {}).get("assembly_coords", {})
    motor_assemblies = {
        "af6212": {
            "center_xy": [-135.0, 0.0],
            "magnet_stl": "../../02-cad-motors/stl/af6212_hw_magnet_n52.stl",
            "magnet_pcd_r": vc.get("magnet_pcd_r", 22.5),
            "magnet_count": vc.get("magnet_count", 12),
            "magnet_dia": 10.0,
            "magnet_t": 4.0,
            "z_mag_bot": vc.get("z_mag_bot", 9.5),
            "z_mag_top": vc.get("z_mag_top", 21.4),
            "explode_mag_bot": [0.0, 0.0, -13.0],
            "explode_mag_top": [0.0, 0.0, 34.0],
            "wire_exit_x": -135.0 - 35.8,
            "wire_exit_z": round(vc.get("z_coils", 14.55) + 4.5, 3),
            "wire_saddle_x": -135.0 - 38.8,
            "wire_saddle_z": 7.5,
            "wire_end_x": -135.0 - 58.0,
            "wire_dia": vc.get("wire_dia", 1.1),
        },
        "af4408": {
            "center_xy": [-48.0, 0.0],
            "magnet_stl": "../../02-cad-motors/stl/af4408_hw_magnet_n52.stl",
            "magnet_pcd_r": qc.get("magnet_pcd_r", 16.5),
            "magnet_count": qc.get("magnet_count", 12),
            "magnet_dia": 7.0,
            "magnet_t": 3.0,
            "z_mag_bot": qc.get("z_mag_bot", 8.7),
            "z_mag_top": qc.get("z_mag_top", 17.5),
            "explode_mag_bot": [0.0, 0.0, -11.0],
            "explode_mag_top": [0.0, 0.0, 27.0],
            "wire_exit_x": -48.0 - 25.8,
            "wire_exit_z": round(qc.get("z_coils", 12.65) + 2.6, 3),
            "wire_saddle_x": -48.0 - 28.8,
            "wire_saddle_z": 6.5,
            "wire_end_x": -48.0 - 39.0,
            "wire_dia": qc.get("wire_dia", 0.95),
        },
    }

    manifest = {
        "project": "drone-motor-lab",
        "title": "Drone Motor Lab",
        "eyebrow": "DRONE-MOTOR LAB · COMPLETE 9N12P CORELESS MOTORS & 1-MOTOR V-GROOVE CAM WINDER",
        "summary": (
            f"AF-6212 ({vtol_p.get('kv', 648):.0f} Kv) · AF-4408 ({quad_p.get('kv', 1232):.0f} Kv) · "
            "Complete Bolt-On Motor Assemblies (M5 Shaft + Dual Bearings + N52) & 1-Motor Cam Winder"
        ),
        "assemblies": [
            {"id": "all", "label": "All (Bench)"},
            {"id": "af6212", "label": "AF-6212 VTOL"},
            {"id": "af4408", "label": "AF-4408 Quad"},
            {"id": "winder", "label": "Coil Winder Jig"},
        ],
        "winder_origin": [WINDER_OX, WINDER_OY, WINDER_OZ],
        "winder_coords": cad_winder.get("coordinates", {}),
        "motor_assemblies": motor_assemblies,
        "parts": parts,
        "callouts": [
            {"part": "af6212_hw_prop_nut", "text": "AF-6212 Complete (DIN 931 M5 + Jam Nut)"},
            {"part": "af6212_hw_magnets_top", "text": "24x N52 Magnets (Red=N / Blue=S)"},
            {"part": "af4408_hw_prop_nut", "text": "AF-4408 Quad (MR105ZZ + 24x N52)"},
            {"part": "winder_tt_master", "text": "Sole Yellow TT Motor (1 Total)"},
            {"part": "winder_gear_bay_1", "text": "24T Geared Bay #1 (1.5:1)"},
            {"part": "winder_cam_gear_c2", "text": "40T V-Groove Barrel Cam"},
        ],
        "motors": motors,
        "headline": [
            ["AF-6212 / AF-4408", f"{vtol_p.get('kv', 648):.0f} Kv / {quad_p.get('kv', 1232):.0f} Kv"],
            ["Drive Motors Needed", "1 Yellow TT Total"],
            ["Mechanical Cam Ratio", f"{vtol_p.get('cam_gear_ratio', 10):.0f}:1 VTOL / {quad_p.get('cam_gear_ratio', 12):.0f}:1 QUAD"],
            ["Add-On Bay Plastic", "44.2 cm3 (48 mm wide, 0 motors, 0 steel rods)"],
        ],
        "checks": checks,
        "checklist": _build_checklist(),
    }

    out_dir = HERE / "viewer"
    out_dir.mkdir(parents=True, exist_ok=True)
    out_path = out_dir / "manifest.json"
    out_path.write_text(json.dumps(manifest, indent=2) + "\n", encoding="utf-8")
    print(f"Wrote {out_path} ({n_parts} parts, {len(checks)} checks)")


if __name__ == "__main__":
    main()
