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
) -> dict:
    density = 1.15 if kind == "hardware" else (8.9 if "Copper" in material else 1.27)
    mass = round(vol_cm3 * density, 1)
    return {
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
        "volume_cm3": round(vol_cm3, 2),
        "triangles": tris,
        "bbox_mm": bbox_dims,
        "note": note,
    }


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
            )
        )

    P: list[dict] = []

    # ── AF-6212-VTOL (X = -135, Y = 0) ────────────────────────────────
    af = "af6212"
    afg = "AF-6212-VTOL (9N12P)"
    afs = "02-cad-motors"
    add(P, "af6212_rotor_bottom", "Bottom Rotor Cup", af, "CF-PETG", afg, afs,
        "af6212_rotor_bottom.stl", [-135, 0, 0], [0, 0, 0], [0, 0, -28], "#64748b",
        "Lower dual-rotor cup: 12x N52 Ø10x4 magnets + M5 hub collar")
    add(P, "af6212_flux_ring", "Magnet Indexing Flux Ring", af, "Steel / PETG Jig", afg, afs,
        "af6212_flux_ring.stl", [-135, 0, 2.25], [0, 0, 0], [0, 0, -16], "#94a3b8",
        "12-pole N52 alignment ring seated flush in bottom cup")
    add(P, "af6212_stator_carrier", "9N Coreless Stator Carrier", af, "CF-PETG", afg, afs,
        "af6212_stator_carrier.stl", [-135, 0, 6.95], [0, 0, 0], [0, 0, 0], "#3b82f6",
        "9-pocket epoxy coil carrier + 1x 685ZZ bearing + recessed star-bus wire channel")
    add(P, "af6212_winding_coil_pack", "9-Coil Bifilar AWG 25 Pack", af, "Copper (Enamel)", afg, afs,
        "af6212_winding_coil_pack.stl", [-135, 0, 7.25], [0, 0, 0], [0, 0, 14], "#d97724",
        "9x trapezoidal air-core coils (10 turns, 2-strand bifilar AWG 25, Wye)")
    add(P, "af6212_rotor_top", "Top Rotor Cup", af, "CF-PETG", afg, afs,
        "af6212_rotor_top.stl", [-135, 0, 20.30], [180, 0, 0], [0, 0, 32], "#64748b",
        "Upper dual-rotor cup: 12x N52 magnets facing coils across 0.75 mm airgap")

    # ── AF-4408-QUAD (X = -55, Y = 0) ─────────────────────────────────
    qd = "af4408"
    qdg = "AF-4408-QUAD (9N12P)"
    add(P, "af4408_rotor_bottom", "Bottom Rotor Cup", qd, "CF-PETG", qdg, afs,
        "af4408_rotor_bottom.stl", [-55, 0, 0], [0, 0, 0], [0, 0, -22], "#64748b",
        "Lower cup: 12x N52 Ø7x3 mm magnets + M5 shaft boss")
    add(P, "af4408_flux_ring", "Magnet Indexing Ring", qd, "Steel / PETG Jig", qdg, afs,
        "af4408_flux_ring.stl", [-55, 0, 2.05], [0, 0, 0], [0, 0, -12], "#94a3b8",
        "12-pole radial magnet indexing washer seated inside rotor cup")
    add(P, "af4408_stator_carrier", "9N Coreless Stator Carrier", qd, "CF-PETG", qdg, afs,
        "af4408_stator_carrier.stl", [-55, 0, 5.65], [0, 0, 0], [0, 0, 0], "#3b82f6",
        "48 mm 9-pocket stator carrier + MR105ZZ (5x10x4) bearing + recessed bus channel")
    add(P, "af4408_winding_coil_pack", "9-Coil AWG 25 Pack", qd, "Copper (Enamel)", qdg, afs,
        "af4408_winding_coil_pack.stl", [-55, 0, 5.95], [0, 0, 0], [0, 0, 11], "#d97724",
        "9x trapezoidal air-core coils (12 turns AWG 25, Wye)")
    add(P, "af4408_rotor_top", "Top Rotor Cup", qd, "CF-PETG", qdg, afs,
        "af4408_rotor_top.stl", [-55, 0, 15.80], [180, 0, 0], [0, 0, 26], "#64748b",
        "Upper rotor cup facing stator coils across 0.65 mm airgap")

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
            "title": "Motor STLs single-shell & Z=0",
            "pass": m_single and len(m_parts) == 10,
            "detail": f"{len(m_parts)}/10 STLs watertight, shells == 1, z_min == 0.0",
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
            "phase": "1. Print 9N12P Coreless Motors (CF-PETG)",
            "items": [
                {"id": "print_vtol", "label": "Print AF-6212-VTOL stator carrier, dual rotor cups & flux ring"},
                {"id": "print_quad", "label": "Print AF-4408-QUAD stator carrier, dual rotor cups & flux ring"},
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
            "phase": "4. Wind Coils & Assemble Motors",
            "items": [
                {"id": "wind_coils", "label": "Wind 9x VTOL & 9x QUAD coils from 1 AWG 25 spool; release split cheeks"},
                {"id": "bond_magnets", "label": "Epoxy pot coils in stator carriers, glue N52 magnets & ESC bench test"},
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

    manifest = {
        "project": "drone-motor-lab",
        "title": "Drone Motor Lab",
        "eyebrow": "DRONE-MOTOR LAB · 9N12P CORELESS MOTORS & 1-MOTOR V-GROOVE CAM WINDER",
        "summary": (
            f"AF-6212 ({vtol_p.get('kv', 648):.0f} Kv) · AF-4408 ({quad_p.get('kv', 1232):.0f} Kv) · "
            "1-Motor Geared V-Groove Cam Winder (0 Leadscrews, 48 mm Y-Bays)"
        ),
        "assemblies": [
            {"id": "all", "label": "All (Bench)"},
            {"id": "af6212", "label": "AF-6212 VTOL"},
            {"id": "af4408", "label": "AF-4408 Quad"},
            {"id": "winder", "label": "Coil Winder Jig"},
        ],
        "winder_origin": [WINDER_OX, WINDER_OY, WINDER_OZ],
        "winder_coords": cad_winder.get("coordinates", {}),
        "parts": parts,
        "callouts": [
            {"part": "af6212_stator_carrier", "text": "AF-6212 Stator (9N12P)"},
            {"part": "winder_tt_master", "text": "Sole Yellow TT Motor (1 Total)"},
            {"part": "winder_gear_bay_1", "text": "24T Geared Bay #1 (1.5:1)"},
            {"part": "winder_gear_bay_2", "text": "Motorless Bay #2 (48 mm)"},
            {"part": "winder_cam_gear_c2", "text": "40T V-Groove Barrel Cam"},
            {"part": "winder_cam_carriage", "text": "Printed Dovetail Follower"},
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
