"""tests/test_project.py — Comprehensive engineering gate suite for drone-motor-lab."""

import json
import os
import struct
import subprocess

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))


def _load(path: str) -> dict:
    with open(os.path.join(ROOT, path), "r", encoding="utf-8") as f:
        return json.load(f)


def _read_bytes(path: str) -> bytes:
    with open(os.path.join(ROOT, path), "rb") as f:
        return f.read()


def _read_text(path: str) -> str:
    with open(os.path.join(ROOT, path), "r", encoding="utf-8") as f:
        return f.read()


def test_motor_specs_physics():
    specs = _load("01-physics-sizing/motor_specs.json")
    for key, kv_lo, kv_hi, thrust_min in [
        ("AF-6212-VTOL", 580, 700, 1500),
        ("AF-4408-QUAD", 1100, 1350, 850),
    ]:
        spec = specs[key]["motor_spec"]
        plan = specs[key]["winding_plan"]
        perf = specs[key]["performance"]
        assert spec["coreless"] is True
        assert spec["wire_awg"] >= 25
        assert kv_lo <= perf["kv"] <= kv_hi
        assert 0.5 <= perf["b_airgap"] <= 1.0
        assert plan["copper_fill_factor"] <= 0.65
        assert plan["enamel_fill_factor"] <= 0.65
        assert plan["tt_torque_margin"] >= 2.0
        assert plan["geared_spindle_torque_nm"] >= 0.10
        assert plan["single_motor_max_parallel_bays"] >= 2
        assert plan["cam_gear_ratio"] in (10.0, 12.0)
        assert perf["efficiency_cruise"] > 72.0
        assert perf["static_thrust_burst_g"] > thrust_min
        # Practicality & structural audit gates
        assert plan["b_iron_t"] < 1.65, f"{key} steel back-iron saturating: {plan['b_iron_t']} T"
        assert plan["rotor_deflection_mm"] < 0.30 * spec["airgap"], (
            f"{key} rotor deflection {plan['rotor_deflection_mm']} mm too close to airgap {spec['airgap']} mm"
        )
        assert plan["hoop_safety_factor"] >= 5.0, f"{key} centrifugal hoop SF too low: {plan['hoop_safety_factor']}"


def _verify_stl_entry(base_dir: str, info: dict) -> None:
    assert info["shells"] == 1, f"{info['file']}: shells={info['shells']}"
    assert abs(info["bbox"][2]) < 1e-4, f"{info['file']}: z_min={info['bbox'][2]}"
    fpath = os.path.join(ROOT, base_dir, info["file"])
    assert os.path.isfile(fpath), f"Missing STL: {fpath}"
    data = _read_bytes(os.path.join(base_dir, info["file"]))
    assert len(data) > 84
    tri_count = struct.unpack("<I", data[80:84])[0]
    assert tri_count == info["triangles"] and tri_count > 100
    assert len(data) == 84 + 50 * tri_count


def test_motor_stls_single_shell_and_flat():
    manifest = _load("02-cad-motors/manifest.json")
    total = 0
    for key in ("AF-6212-VTOL", "AF-4408-QUAD"):
        parts = manifest[key]["parts"]
        assert len(parts) == 14
        for info in parts.values():
            _verify_stl_entry("02-cad-motors", info)
            total += 1
    assert total == 28


def test_winder_jig_single_motor_geared_cam_stls():
    manifest = _load("03-cad-winder-jig/manifest.json")
    assert manifest["architecture"] == "single_motor_geared_vgroove_barrel_cam_y_bays"
    assert manifest["shaft_material"] == "3d_printed_petg_horizontal_d_shaft"
    coords = manifest["coordinates"]
    assert coords["bay_pitch_mm"] == 48.0
    assert coords["gear_ratios"]["motor_to_bay1"] == 1.5
    assert coords["gear_ratios"]["cam_total_vtol"] == 10.0
    assert coords["gear_ratios"]["cam_total_quad"] == 12.0
    parts = manifest["parts"]
    assert len(parts) == 25
    assert "winder_petg_shaft_bay1.stl" in parts
    assert "winder_petg_cclip.stl" in parts
    # Add-on motorless bay must save substantial filament (< 46 cm3)
    assert parts["winder_addon_bay_base.stl"]["volume_mm3"] < 46000.0
    for info in parts.values():
        _verify_stl_entry("03-cad-winder-jig", info)


def test_firmware_single_motor_protocol():
    src = _read_text("04-firmware/coil_winder/coil_winder.ino")
    for token in [
        "PIN_MOTOR_PWM",
        "PIN_SPINDLE_ENC",
        "PIN_ESTOP",
        "calcCamTraverseMm",
        "motorDynamicBrake",
        "coil_winder_v3_single_motor",
    ]:
        assert token in src, f"Missing firmware token: {token}"
    # Confirm traverse motor pins are eliminated!
    assert "PIN_TRAV_EN" not in src
    for cmd in ["CONFIG", "START", "PAUSE", "STOP", "HOME", "JOG_SPINDLE", "ADD_ARM", "REMOVE_ARM"]:
        assert cmd in src


def test_viewer_standard_bundle_and_links():
    html = _read_text("05-viewer/viewer/index.html")
    app_js = _read_text("05-viewer/viewer/app.js")
    winder_js = _read_text("05-viewer/viewer/winder.js")
    manifest = _load("05-viewer/viewer/manifest.json")

    for token in ["kit/kit.css", "three/addons/", 'id="winder"', 'id="w-cam-ratio"', 'id="callout-layer"', 'id="spin-motors"']:
        assert token in html, f"Missing in index.html: {token}"
    for token in ["initKit", "initWinder", "kit.ready", "wrapCamGearC2", "wrapPinionTT", "createMotors3D"]:
        assert token in app_js, f"Missing in app.js: {token}"
    for token in ["navigator.serial", "ADD_ARM", "JOG_SPINDLE", "AF-6212-VTOL", "AF-4408-QUAD"]:
        assert token in winder_js, f"Missing in winder.js: {token}"

    # Exactly 1 TT motor hardware proxy in manifest
    tt_parts = [p for p in manifest["parts"] if "winder_motor_proxy_tt.stl" in p["stl"]]
    assert len(tt_parts) == 1, f"Expected 1 TT motor proxy, found {len(tt_parts)}"

    assert len(manifest["parts"]) == 61
    # All 4 N52 magnet rings must be first-class searchable/clickable parts in manifest.parts!
    mag_parts = [p for p in manifest["parts"] if "hw_magnets_" in p["name"]]
    assert len(mag_parts) == 4
    assert all(p.get("instanced_ring", {}).get("count") == 12 for p in mag_parts)
    assert len(manifest["callouts"]) >= 3
    for p in manifest["parts"]:
        stl_path = os.path.normpath(os.path.join(ROOT, "05-viewer/viewer", p["stl"]))
        assert os.path.isfile(stl_path), f"Missing viewer STL link: {p['stl']}"
    for asm_key, ma in manifest.get("motor_assemblies", {}).items():
        mag_path = os.path.normpath(os.path.join(ROOT, "05-viewer/viewer", ma["magnet_stl"]))
        assert os.path.isfile(mag_path), f"Missing magnet STL for {asm_key}: {ma['magnet_stl']}"


def test_3d_boolean_kinematics_and_collisions():
    venv_py = "/home/ai-is-taking-over/Projects/3D Print/fpv-drone/.venv/bin/python"
    if not os.path.isfile(venv_py):
        venv_py = os.sys.executable
    res = subprocess.run(
        [venv_py, "-m", "pytest", "-q", os.path.join(ROOT, "tests", "test_kinematics_collisions.py")],
        capture_output=True,
        text=True,
        timeout=60,
    )
    assert res.returncode == 0, f"Collision suite failed:\n{res.stdout}\n{res.stderr}"
