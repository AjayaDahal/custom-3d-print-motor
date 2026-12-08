#!/usr/bin/env python3
"""
Electromagnetic, thermal, and coil-winding sizing calculator for two
100% 3D-printable 9N12P Coreless Dual-Rotor Axial-Flux drone motors:

  AF-6212-VTOL  – 6S Heavy-Lift Coreless Dual-Rotor Axial-Flux 9N12P (Bifilar AWG 25)
  AF-4408-QUAD  – 4S Agile Quad Coreless Dual-Rotor Axial-Flux 9N12P (AWG 25)

Both motors share:
  - Pure air-core trapezoidal coils (zero laminated silicon steel needed)
  - 9N12P dual-rotor topology with M5 stainless steel bolt shaft + dual bearings (685ZZ / MR105ZZ)
  - Supple AWG 25 magnet wire sized for >= 2.0x Yellow TT geared motor torque margin

Standard library only. Python 3.10+.
"""

from __future__ import annotations

import argparse
import json
import math
from dataclasses import asdict, dataclass
from pathlib import Path

# ── Physical constants ────────────────────────────────────────────────
RHO_AIR = 1.225             # kg/m^3 (sea-level standard atmosphere)
GRAVITY = 9.81              # m/s^2
COPPER_TEMP_COEFF = 0.00393 # /degC
YELLOW_TT_RATED_NM = 0.080  # N*m continuous output of 1:48 Yellow TT geared motor at 6V
SPINDLE_DRIVE_RATIO = 1.5   # 16T motor pinion -> 24T Bay #1 spur gear
GEAR_TRAIN_EFF = 0.90       # 3D-printed PETG spur stage efficiency

# ── AWG copper wire table ─────────────────────────────────────────────
# bare_mm, enamel_od_mm, ohm_per_m_20c
AWG_TABLE: dict[int, tuple[float, float, float]] = {
    20: (0.8128, 0.9144, 0.0330),
    21: (0.7239, 0.8382, 0.0418),
    22: (0.6439, 0.7620, 0.0530),
    23: (0.5733, 0.7112, 0.0668),
    24: (0.5105, 0.6604, 0.0842),
    25: (0.4547, 0.6096, 0.1065),
    26: (0.4048, 0.5588, 0.1340),
    27: (0.3607, 0.5080, 0.1696),
    28: (0.3211, 0.4572, 0.2141),
    29: (0.2858, 0.4064, 0.2710),
    30: (0.2546, 0.3556, 0.3422),
}


# ── Data classes ──────────────────────────────────────────────────────
@dataclass
class MotorSpec:
    """Static geometry and electrical parameters for one 9N12P axial motor."""

    name: str
    motor_type: str            # 'axial'
    poles: int
    phases: int
    coils_per_phase: int
    magnet_count: int          # per rotor disc (dual rotor uses 2 * magnet_count total)
    magnet_br: float           # T (remanent flux density, N52 ~1.42-1.44 T)
    magnet_thickness: float    # mm
    stator_od: float           # mm
    stator_thickness: float    # mm
    airgap: float              # mm (per side)
    coreless: bool
    turns_per_coil: int
    wire_awg: int
    parallel_strands: int      # 1 = single strand, 2 = bifilar parallel
    bobbin_width: float        # mm (axial width between removable mandrel cheeks)
    bobbin_height: float       # mm (radial build allowance per coil leg)
    winding_build: float       # mm (finished single-leg radial thickness)
    termination: str           # 'wye' | 'delta'
    target_voltage: float      # V
    cruise_current: float      # A
    burst_current: float       # A
    prop_diameter_in: float    # inches
    k_w: float                 # winding factor (0.945 for 9N12P)
    active_inner_radius: float # mm
    active_outer_radius: float # mm
    mandrel_core_span_mm: float = 12.0  # mm tangential/radial mandrel core diagonal for torque check
    bearing_spec: str = "625ZZ (5x16x5mm)"
    shaft_diameter_mm: float = 5.0


@dataclass
class WindingPlan:
    """Computed winding geometry, electromagnetic constants, and TT drive margin."""

    motor_name: str
    turns_per_layer: int
    layers: int
    copper_fill_factor: float
    enamel_fill_factor: float
    mean_turn_length_mm: float
    wire_length_per_coil_m: float
    total_wire_length_m: float
    r_phase_20c: float          # Ohm
    r_phase_85c: float          # Ohm
    r_line_to_line: float       # Ohm
    b_airgap: float             # T
    ke_line_to_line: float      # V*s/rad
    kv: float                   # RPM/V
    kt: float                   # N*m/A
    no_load_rpm: float
    loaded_rpm_cruise: float
    loaded_rpm_burst: float
    torque_cruise: float        # N*m
    torque_burst: float         # N*m
    copper_loss_cruise: float   # W
    copper_loss_burst: float    # W
    mech_power_cruise: float    # W
    mech_power_burst: float     # W
    efficiency_cruise: float    # %
    efficiency_burst: float     # %
    static_thrust_cruise_g: float
    static_thrust_burst_g: float
    winding_torque_req_nm: float
    tt_torque_margin: float     # YELLOW_TT_RATED_NM / winding_torque_req_nm
    geared_spindle_torque_nm: float
    single_motor_max_parallel_bays: int
    cam_gear_ratio: float
    cam_stroke_mm: float
    flux_ring_thick_mm: float = 2.0
    b_iron_t: float = 1.45
    axial_pull_n: float = 0.0
    rotor_deflection_mm: float = 0.0
    centrifugal_per_mag_n: float = 0.0
    hoop_stress_mpa: float = 0.0
    hoop_safety_factor: float = 0.0
    current_density_cruise_a_mm2: float = 0.0


@dataclass
class PerformanceEstimate:
    """High-level performance and manufacturability summary."""

    motor_name: str
    kv: float
    kt: float
    b_airgap: float
    r_line_to_line: float
    no_load_rpm: float
    loaded_rpm_cruise: float
    torque_cruise: float
    copper_loss_cruise: float
    mech_power_cruise: float
    efficiency_cruise: float
    static_thrust_cruise_g: float
    static_thrust_burst_g: float
    copper_fill_factor: float
    enamel_fill_factor: float
    total_wire_length_m: float
    winding_torque_req_nm: float
    tt_torque_margin: float
    b_iron_t: float = 1.45
    axial_pull_n: float = 0.0
    rotor_deflection_mm: float = 0.0
    hoop_safety_factor: float = 0.0


# ── Helper functions ──────────────────────────────────────────────────
def _ceil(x: float) -> int:
    return int(math.ceil(x))


def _resistance_at_temp(r_20: float, temp_c: float) -> float:
    """Scale 20 degC resistance to *temp_c* using copper linear tempco."""
    return r_20 * (1.0 + COPPER_TEMP_COEFF * (temp_c - 20.0))


def _airgap_flux_density(spec: MotorSpec) -> float:
    """
    Effective airgap flux density B_g for coreless dual-rotor Halbach/N-S facing array:
        B_g = Br * (2 * t_mag) / (2 * t_mag + 2 * airgap + stator_thickness) * 0.92
    """
    denom = 2.0 * spec.magnet_thickness + 2.0 * spec.airgap + spec.stator_thickness
    return spec.magnet_br * (2.0 * spec.magnet_thickness) / denom * 0.92


def _active_conductor_length(spec: MotorSpec) -> float:
    """Active radial conductor length per turn (2 active legs) in metres."""
    return 2.0 * (spec.active_outer_radius - spec.active_inner_radius) * 1e-3


def _mean_radius(spec: MotorSpec) -> float:
    """Mean active conductor radius in metres."""
    return 0.5 * (spec.active_inner_radius + spec.active_outer_radius) * 1e-3


def _ke_line_to_line(spec: MotorSpec, b_g: float) -> float:
    """
    Back-EMF constant, line-to-line, V*s/rad.
      Ke_ph = coils_per_phase * turns * B_g * active_len * r_mean * k_w
      Wye:  Ke_ll = sqrt(3) * Ke_ph
    """
    active_len = _active_conductor_length(spec)
    r_mean = _mean_radius(spec)
    ke_ph = spec.coils_per_phase * spec.turns_per_coil * b_g * active_len * r_mean * spec.k_w
    return math.sqrt(3.0) * ke_ph if spec.termination == "wye" else ke_ph


def _kv_from_ke(ke_ll: float) -> float:
    return 60.0 / (2.0 * math.pi * ke_ll)


def _kt_from_kv(kv: float) -> float:
    return 60.0 / (2.0 * math.pi * kv)


def _mean_turn_length_mm(spec: MotorSpec) -> float:
    """Mean turn perimeter of one trapezoidal air-core coil in mm."""
    radial_span = spec.active_outer_radius - spec.active_inner_radius
    r_mid = 0.5 * (spec.active_inner_radius + spec.active_outer_radius)
    # 9 coils share the annulus; ~62% of angular pitch is coil end-turn tangential span
    circum_pitch = (2.0 * math.pi * r_mid) / (spec.phases * spec.coils_per_phase)
    end_turn_avg = max(spec.bobbin_width + 2.0, circum_pitch * 0.62)
    return 2.0 * radial_span + 2.0 * end_turn_avg


def _line_to_line_resistance(r_phase: float, termination: str) -> float:
    if termination == "wye":
        return 2.0 * r_phase
    return (2.0 / 3.0) * r_phase


def _static_thrust_g(mech_power_w: float, prop_diameter_in: float) -> float:
    """Static actuator-disk thrust estimate in grams."""
    if mech_power_w <= 0.0:
        return 0.0
    prop_radius_m = prop_diameter_in * 0.0254 / 2.0
    a_disk = math.pi * prop_radius_m ** 2
    eta_prop = 0.68
    force_n = (2.0 * RHO_AIR * a_disk * (eta_prop * mech_power_w) ** 2) ** (1.0 / 3.0)
    return (force_n / GRAVITY) * 1000.0


def _winding_torque_requirement_nm(spec: MotorSpec, bare_mm: float) -> float:
    """
    Peak torque needed at the winding spindle to pull `parallel_strands`
    of magnet wire under felt-pad tension + plastic bending over the mandrel corner.
    """
    strands = max(1, spec.parallel_strands)
    # Controlled back-tension (~0.75 N per strand for AWG 25-26) + bending drag
    tension_n = 0.75 * strands
    sigma_y_cu = 70.0e6  # Annealed magnet copper yield stress (~70 MPa)
    d_m = bare_mm * 1e-3
    plastic_moment = (1.0 / 6.0) * sigma_y_cu * (d_m ** 3)
    bend_force_n = strands * (plastic_moment / 0.004)  # ~4 mm corner radius
    r_max_m = (0.5 * spec.mandrel_core_span_mm + spec.winding_build) * 1e-3
    bearing_drag_nm = 0.004
    return (tension_n + bend_force_n) * r_max_m + bearing_drag_nm


# ── Core calculation ──────────────────────────────────────────────────
def calculate_winding_plan(spec: MotorSpec) -> WindingPlan:
    """Run electromagnetic, copper-fill, thermal, and TT-motor torque calculations."""
    bare_mm, enamel_od_mm, ohm_per_m_20c = AWG_TABLE[spec.wire_awg]
    strands = max(1, spec.parallel_strands)

    b_g = _airgap_flux_density(spec)

    # Effective X-pitch per turn on the split-cheek mandrel
    turn_pitch_mm = enamel_od_mm * strands
    turns_per_layer = max(1, int(math.floor(spec.bobbin_width / turn_pitch_mm + 1e-9)))
    layers = _ceil(spec.turns_per_coil / turns_per_layer)

    bare_area_mm2 = math.pi * (bare_mm / 2.0) ** 2 * strands
    enamel_area_mm2 = math.pi * (enamel_od_mm / 2.0) ** 2 * strands
    bobbin_window_mm2 = spec.bobbin_width * spec.bobbin_height

    copper_fill_factor = (spec.turns_per_coil * bare_area_mm2) / bobbin_window_mm2
    enamel_fill_factor = (spec.turns_per_coil * enamel_area_mm2) / bobbin_window_mm2

    mean_turn_len_mm = _mean_turn_length_mm(spec)
    # Total linear copper strand length consumed per coil (multiply by parallel strands)
    single_path_len_m = spec.turns_per_coil * mean_turn_len_mm * 1e-3
    wire_length_per_coil_m = single_path_len_m * strands
    total_coils = spec.phases * spec.coils_per_phase
    total_wire_length_m = total_coils * wire_length_per_coil_m

    # Resistance: parallel strands divide per-coil resistance
    r_coil_20c = (ohm_per_m_20c * single_path_len_m) / strands
    r_phase_20c = r_coil_20c * spec.coils_per_phase
    r_phase_85c = _resistance_at_temp(r_phase_20c, 85.0)
    r_ll = _line_to_line_resistance(r_phase_85c, spec.termination)

    ke_ll = _ke_line_to_line(spec, b_g)
    kv = _kv_from_ke(ke_ll)
    kt = _kt_from_kv(kv)

    v = spec.target_voltage
    no_load_rpm = v * kv

    def _perf(current_a: float) -> tuple[float, float, float, float, float, float]:
        loaded_rpm = max(0.0, (v - current_a * r_ll) * kv)
        i_no_load = 0.75
        torque = kt * max(0.0, current_a - i_no_load)
        copper_loss = (current_a ** 2) * r_ll
        elec_power = v * current_a
        mech_power = torque * loaded_rpm * 2.0 * math.pi / 60.0
        eff = (mech_power / elec_power * 100.0) if elec_power > 0 else 0.0
        thrust_g = _static_thrust_g(mech_power, spec.prop_diameter_in)
        return loaded_rpm, torque, copper_loss, mech_power, eff, thrust_g

    loaded_rpm_cruise, torque_cruise, cu_loss_cruise, mech_cruise, eff_cruise, thrust_cruise = _perf(
        spec.cruise_current
    )
    loaded_rpm_burst, torque_burst, cu_loss_burst, mech_burst, eff_burst, thrust_burst = _perf(
        spec.burst_current
    )

    wind_torque_nm = _winding_torque_requirement_nm(spec, bare_mm)
    tt_margin = YELLOW_TT_RATED_NM / wind_torque_nm
    geared_torque_nm = YELLOW_TT_RATED_NM * SPINDLE_DRIVE_RATIO * GEAR_TRAIN_EFF
    max_bays = max(1, int(math.floor(geared_torque_nm / (wind_torque_nm * 1.15))))
    cam_ratio = float(2 * turns_per_layer)  # 1 cam revolution = 1 full L->R + R->L (2 layers)
    cam_stroke = spec.bobbin_width

    # Practicality & mechanical integrity checks (steel back-iron saturation, axial magnetic pull, centrifugal hoop)
    is_vtol = spec.stator_od >= 60.0
    mag_d_mm = 10.0 if is_vtol else 7.0
    mag_pcd_mm = 22.5 if is_vtol else 16.5
    flux_t_mm = 2.0 if is_vtol else 1.5
    flux_radial_w_mm = 9.0 if is_vtol else 6.5  # Ø36xØ54x2.0 (VTOL) / Ø26xØ39x1.5 (QUAD) standard washers
    back_t_mm = 3.0 if is_vtol else 2.4
    min_hoop_w_mm = 3.38 if is_vtol else 2.18

    a_mag_mm2 = math.pi * (mag_d_mm / 2.0) ** 2
    b_iron_t = (b_g * a_mag_mm2 / 2.0) / (flux_t_mm * flux_radial_w_mm)

    mu0 = 4.0 * math.pi * 1e-7
    axial_pull_n = (b_g ** 2 / (2.0 * mu0)) * (spec.magnet_count * a_mag_mm2 * 1e-6)
    # Effective bending thickness including internal radial stiffening ribs (height = back_t + flux_t)
    t_eff_mm = (back_t_mm ** 3 + 0.30 * ((back_t_mm + flux_t_mm) ** 3 - back_t_mm ** 3)) ** (1.0 / 3.0)
    span_m = (mag_pcd_mm - 6.5) * 1e-3
    b_eff_m = 2.0 * math.pi * ((mag_pcd_mm + 6.5) / 2.0 * 1e-3) * 0.65
    i_eff = b_eff_m * ((t_eff_mm * 1e-3) ** 3) / 12.0
    rotor_defl_mm = (axial_pull_n * (span_m ** 3) / (3.0 * 4.5e9 * i_eff)) * 1000.0

    m_mag_kg = 7500.0 * (a_mag_mm2 * 1e-6) * (spec.magnet_thickness * 1e-3)
    omega_max = no_load_rpm * 2.0 * math.pi / 60.0
    f_cent_n = m_mag_kg * (omega_max ** 2) * (mag_pcd_mm * 1e-3)
    collar_h_mm = back_t_mm + flux_t_mm + (1.8 if is_vtol else 1.4)
    t_hoop_n = spec.magnet_count * f_cent_n / (2.0 * math.pi)
    hoop_stress_mpa = t_hoop_n / (min_hoop_w_mm * collar_h_mm)
    hoop_sf = 55.0 / hoop_stress_mpa if hoop_stress_mpa > 0 else 99.0
    j_cruise = spec.cruise_current / bare_area_mm2

    return WindingPlan(
        motor_name=spec.name,
        turns_per_layer=turns_per_layer,
        layers=layers,
        copper_fill_factor=copper_fill_factor,
        enamel_fill_factor=enamel_fill_factor,
        mean_turn_length_mm=mean_turn_len_mm,
        wire_length_per_coil_m=wire_length_per_coil_m,
        total_wire_length_m=total_wire_length_m,
        r_phase_20c=r_phase_20c,
        r_phase_85c=r_phase_85c,
        r_line_to_line=r_ll,
        b_airgap=b_g,
        ke_line_to_line=ke_ll,
        kv=kv,
        kt=kt,
        no_load_rpm=no_load_rpm,
        loaded_rpm_cruise=loaded_rpm_cruise,
        loaded_rpm_burst=loaded_rpm_burst,
        torque_cruise=torque_cruise,
        torque_burst=torque_burst,
        copper_loss_cruise=cu_loss_cruise,
        copper_loss_burst=cu_loss_burst,
        mech_power_cruise=mech_cruise,
        mech_power_burst=mech_burst,
        efficiency_cruise=eff_cruise,
        efficiency_burst=eff_burst,
        static_thrust_cruise_g=thrust_cruise,
        static_thrust_burst_g=thrust_burst,
        winding_torque_req_nm=wind_torque_nm,
        tt_torque_margin=tt_margin,
        geared_spindle_torque_nm=geared_torque_nm,
        single_motor_max_parallel_bays=max_bays,
        cam_gear_ratio=cam_ratio,
        cam_stroke_mm=cam_stroke,
        flux_ring_thick_mm=flux_t_mm,
        b_iron_t=round(b_iron_t, 3),
        axial_pull_n=round(axial_pull_n, 1),
        rotor_deflection_mm=round(rotor_defl_mm, 3),
        centrifugal_per_mag_n=round(f_cent_n, 1),
        hoop_stress_mpa=round(hoop_stress_mpa, 2),
        hoop_safety_factor=round(hoop_sf, 2),
        current_density_cruise_a_mm2=round(j_cruise, 1),
    )


def build_performance_estimate(spec: MotorSpec, plan: WindingPlan) -> PerformanceEstimate:
    return PerformanceEstimate(
        motor_name=spec.name,
        kv=plan.kv,
        kt=plan.kt,
        b_airgap=plan.b_airgap,
        r_line_to_line=plan.r_line_to_line,
        no_load_rpm=plan.no_load_rpm,
        loaded_rpm_cruise=plan.loaded_rpm_cruise,
        torque_cruise=plan.torque_cruise,
        copper_loss_cruise=plan.copper_loss_cruise,
        mech_power_cruise=plan.mech_power_cruise,
        efficiency_cruise=plan.efficiency_cruise,
        static_thrust_cruise_g=plan.static_thrust_cruise_g,
        static_thrust_burst_g=plan.static_thrust_burst_g,
        copper_fill_factor=plan.copper_fill_factor,
        enamel_fill_factor=plan.enamel_fill_factor,
        total_wire_length_m=plan.total_wire_length_m,
        winding_torque_req_nm=plan.winding_torque_req_nm,
        tt_torque_margin=plan.tt_torque_margin,
        b_iron_t=plan.b_iron_t,
        axial_pull_n=plan.axial_pull_n,
        rotor_deflection_mm=plan.rotor_deflection_mm,
        hoop_safety_factor=plan.hoop_safety_factor,
    )


def winding_jig_preset(spec: MotorSpec, plan: WindingPlan) -> dict:
    """Return a preset dict for the CNC coil winder firmware & 3D viewer."""
    wire_od_mm = AWG_TABLE[spec.wire_awg][1]
    return {
        "motor_id": spec.name,
        "coils_needed": spec.phases * spec.coils_per_phase,
        "target_turns": spec.turns_per_coil,
        "wire_awg": spec.wire_awg,
        "parallel_strands": spec.parallel_strands,
        "wire_od_mm": round(wire_od_mm, 4),
        "effective_pitch_mm": round(wire_od_mm * spec.parallel_strands, 4),
        "bobbin_width_mm": spec.bobbin_width,
        "expected_layers": plan.layers,
        "turns_per_layer": plan.turns_per_layer,
        "recommended_spindle_rpm": 85 if spec.parallel_strands == 2 else 110,
        "winding_torque_req_nm": round(plan.winding_torque_req_nm, 4),
        "tt_torque_margin": round(plan.tt_torque_margin, 2),
        "geared_spindle_torque_nm": round(plan.geared_spindle_torque_nm, 4),
        "single_motor_max_parallel_bays": plan.single_motor_max_parallel_bays,
        "cam_gear_ratio": plan.cam_gear_ratio,
        "cam_stroke_mm": plan.cam_stroke_mm,
    }


# ── Motor definitions ─────────────────────────────────────────────────
def make_af_6212_vtol() -> MotorSpec:
    """6S 22.2V Heavy-Lift 9N12P Coreless Dual-Rotor Axial-Flux Motor."""
    return MotorSpec(
        name="AF-6212-VTOL",
        motor_type="axial",
        poles=12,
        phases=3,
        coils_per_phase=3,
        magnet_count=12,
        magnet_br=1.44,
        magnet_thickness=4.0,
        stator_od=68.0,
        stator_thickness=6.4,
        airgap=0.75,
        coreless=True,
        turns_per_coil=10,
        wire_awg=25,
        parallel_strands=2,       # 2-strand bifilar AWG 25 (~AWG 22 copper area, half stiffness)
        bobbin_width=6.2,         # 5 bifilar turns/layer x 2 layers inside 6.4 mm carrier
        bobbin_height=1.6,        # radial window per leg
        winding_build=1.5,
        termination="wye",
        target_voltage=22.2,      # 6S LiPo nominal
        cruise_current=12.0,      # Thermal-safe cruise (~23 W Cu loss for air-cooled CF-PETG / PA6-CF)
        burst_current=22.0,       # 10s peak burst (~77 W Cu loss -> 2.4 kg thrust)
        prop_diameter_in=12.0,
        k_w=0.945,
        active_inner_radius=17.5,
        active_outer_radius=27.5,
        mandrel_core_span_mm=14.0,
        bearing_spec="2x 685ZZ (5x11x5mm)",
        shaft_diameter_mm=5.0,
    )


def make_af_4408_quad() -> MotorSpec:
    """4S 14.8V Agile Quad 9N12P Coreless Dual-Rotor Axial-Flux Motor."""
    return MotorSpec(
        name="AF-4408-QUAD",
        motor_type="axial",
        poles=12,
        phases=3,
        coils_per_phase=3,
        magnet_count=12,
        magnet_br=1.42,
        magnet_thickness=3.0,
        stator_od=48.0,
        stator_thickness=4.5,
        airgap=0.65,
        coreless=True,
        turns_per_coil=12,
        wire_awg=25,
        parallel_strands=1,       # Single-strand AWG 25 (shared spool with VTOL!)
        bobbin_width=4.0,         # 6 turns/layer x 2 layers inside 4.5 mm carrier
        bobbin_height=1.6,
        winding_build=1.4,
        termination="wye",
        target_voltage=14.8,      # 4S LiPo nominal
        cruise_current=8.0,       # Thermal-safe cruise (~16 W Cu loss)
        burst_current=15.0,       # 10s peak burst (~57 W Cu loss -> 0.96 kg thrust)
        prop_diameter_in=8.0,
        k_w=0.945,
        active_inner_radius=13.5,
        active_outer_radius=19.5,
        mandrel_core_span_mm=10.5,
        bearing_spec="2x MR105ZZ (5x10x4mm)",
        shaft_diameter_mm=5.0,
    )


# ── Pretty-print summary table ────────────────────────────────────────
def _fmt_row(label: str, v1: float | str, v2: float | str, unit: str = "") -> str:
    def _s(v: float | str) -> str:
        if isinstance(v, str):
            return f"{v:>14s}"
        if abs(v) >= 100:
            return f"{v:>14.1f}"
        if abs(v) >= 1:
            return f"{v:>14.3f}"
        return f"{v:>14.4f}"

    return f"  {label:<28s} {_s(v1)} {_s(v2)}   {unit}"


def print_summary_table(
    spec_1: MotorSpec,
    plan_1: WindingPlan,
    spec_2: MotorSpec,
    plan_2: WindingPlan,
) -> None:
    sep = "=" * 72
    print()
    print(sep)
    print("  3D-PRINTABLE 9N12P CORELESS AXIAL-FLUX MOTOR SIZING SUMMARY")
    print(sep)
    print(f"  {'Metric':<28s} {spec_1.name:>14s} {spec_2.name:>14s}   Unit")
    print("-" * 72)

    rows: list[tuple[str, float | str, float | str, str]] = [
        ("Topology", "9N12P Coreless", "9N12P Coreless", ""),
        ("Stator OD", spec_1.stator_od, spec_2.stator_od, "mm"),
        ("Voltage", spec_1.target_voltage, spec_2.target_voltage, "V"),
        ("Wire AWG x Strands", f"{spec_1.wire_awg} x{spec_1.parallel_strands}", f"{spec_2.wire_awg} x{spec_2.parallel_strands}", ""),
        ("Turns per coil", spec_1.turns_per_coil, spec_2.turns_per_coil, "turns"),
        ("Turns/layer x Layers", f"{plan_1.turns_per_layer} x {plan_1.layers}", f"{plan_2.turns_per_layer} x {plan_2.layers}", ""),
        ("Airgap flux B_g", plan_1.b_airgap, plan_2.b_airgap, "T"),
        ("Kv (estimated)", plan_1.kv, plan_2.kv, "RPM/V"),
        ("Kt", plan_1.kt, plan_2.kt, "N*m/A"),
        ("R phase (20 degC)", plan_1.r_phase_20c, plan_2.r_phase_20c, "Ohm"),
        ("R line-to-line (85 degC)", plan_1.r_line_to_line, plan_2.r_line_to_line, "Ohm"),
        ("Copper fill (bare)", plan_1.copper_fill_factor, plan_2.copper_fill_factor, ""),
        ("Enamel slot fill", plan_1.enamel_fill_factor, plan_2.enamel_fill_factor, ""),
        ("Winding torque req", plan_1.winding_torque_req_nm, plan_2.winding_torque_req_nm, "N*m"),
        ("Yellow TT torque margin", plan_1.tt_torque_margin, plan_2.tt_torque_margin, "x"),
        ("Total wire length", plan_1.total_wire_length_m, plan_2.total_wire_length_m, "m"),
        ("Loaded RPM (cruise)", plan_1.loaded_rpm_cruise, plan_2.loaded_rpm_cruise, "RPM"),
        ("Mech power (cruise)", plan_1.mech_power_cruise, plan_2.mech_power_cruise, "W"),
        ("Efficiency (cruise)", plan_1.efficiency_cruise, plan_2.efficiency_cruise, "%"),
        ("Static thrust (cruise)", plan_1.static_thrust_cruise_g, plan_2.static_thrust_cruise_g, "g"),
        ("Static thrust (burst)", plan_1.static_thrust_burst_g, plan_2.static_thrust_burst_g, "g"),
    ]

    for label, v1, v2, unit in rows:
        print(_fmt_row(label, v1, v2, unit))

    print(sep)
    print()


# ── CLI entrypoint ────────────────────────────────────────────────────
def main() -> None:
    parser = argparse.ArgumentParser(
        description="9N12P Coreless Axial-Flux motor & coil-winder torque sizing calculator"
    )
    parser.add_argument(
        "--out",
        type=str,
        default=None,
        help="Output JSON path (default: motor_specs.json next to this script)",
    )
    args = parser.parse_args()

    spec_vtol = make_af_6212_vtol()
    spec_quad = make_af_4408_quad()

    plan_vtol = calculate_winding_plan(spec_vtol)
    plan_quad = calculate_winding_plan(spec_quad)

    perf_vtol = build_performance_estimate(spec_vtol, plan_vtol)
    perf_quad = build_performance_estimate(spec_quad, plan_quad)

    print_summary_table(spec_vtol, plan_vtol, spec_quad, plan_quad)

    output_path = (
        Path(args.out)
        if args.out
        else Path(__file__).resolve().parent / "motor_specs.json"
    )
    output_path.parent.mkdir(parents=True, exist_ok=True)

    payload = {
        spec_vtol.name: {
            "motor_spec": asdict(spec_vtol),
            "winding_plan": asdict(plan_vtol),
            "performance": asdict(perf_vtol),
            "winding_jig_preset": winding_jig_preset(spec_vtol, plan_vtol),
        },
        spec_quad.name: {
            "motor_spec": asdict(spec_quad),
            "winding_plan": asdict(plan_quad),
            "performance": asdict(perf_quad),
            "winding_jig_preset": winding_jig_preset(spec_quad, plan_quad),
        },
    }

    with open(output_path, "w", encoding="utf-8") as fh:
        json.dump(payload, fh, indent=2, default=str)

    print(f"Results written to: {output_path}")


if __name__ == "__main__":
    main()
