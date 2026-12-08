# Drone Motor Lab

Two complete, home-manufacturable **9N12P Coreless Dual-Rotor Axial-Flux** BLDC drone motors (`AF-6212-VTOL` & `AF-4408-QUAD`) — printing all structural/aerodynamic parts in CF-PETG (or PA6-CF/PC-CF for high-power stators) while using **100% off-the-shelf hardware-store metal parts with ZERO custom machining** (standard DIN 931 M5 stainless hex bolt + DIN 439 M5 hex jam nut, dual shielded ball bearings + M5 steel shim washers, standard non-saturating flat steel flux washers, 24× N52 magnets seated in drop-in 360° printed magnet cages, M5 spinner locknut, and 3-phase ESC bullet leads) — paired with an ultra-resource-efficient **1-Motor Geared & 45° V-Groove Barrel-Cam Auto-Traversing Multi-Bay Coil Winder**, complete with physics/structural/thermal sizing, 53 collision-verified single-shell `manifold3d` STLs (28 motor STLs + 25 winder STLs with **0 bought steel rods and 0 bought winder bearings**), minimal Arduino firmware, mathematical 3D Boolean motion proofs (40 meshes/motor + 25 winder meshes), and a Viewer Standard v1 interactive 3D viewer.

---

## Motors (Practical Bolt-On 9N12P Coreless Dual-Rotor Axial-Flux)

| Spec | `AF-6212-VTOL` (6S Heavy-Lift) | `AF-4408-QUAD` (4S Agile Quad) |
|---|---|---|
| Topology & OD | 9N12P dual-rotor coreless, Ø68 stator / Ø62 rotor | 9N12P dual-rotor coreless, Ø48 stator / Ø46 rotor |
| Winding | 10 turns/coil, **2-strand bifilar AWG 25** (Wye) | 12 turns/coil, **single AWG 25** (Wye, same spool!) |
| Kv / Cruise / Burst Thrust | `648 Kv` · `1.66 kg` cruise (`12 A`) · `2.40 kg` 10s burst (`22 A`, `12"` prop) | `1232 Kv` · `0.69 kg` cruise (`8 A`) · `0.99 kg` 10s burst (`15 A`, `8"` prop) |
| Practicality Audit | `B_iron = 1.45 T` · Rotor bend `0.18 mm` (`4.1×` gap margin) · Hoop SF `6.0×` | `B_iron = 1.31 T` · Rotor bend `0.06 mm` (`11.6×` gap margin) · Hoop SF `7.0×` |
| Geared TT Capacity | **`0.108 N·m`** (`1.5:1`) -> up to **4× bays at once** | **`0.108 N·m`** (`1.5:1`) -> up to **9× bays at once** |
| Printable CF-PETG (7 STLs) | `mount_base`, `stator_carrier`, `bearing_spacer`, `rotor_bottom`, `rotor_top`, `magnet_retainer` (×2), `prop_hub` | `mount_base`, `stator_carrier`, `bearing_spacer`, `rotor_bottom`, `rotor_top`, `magnet_retainer` (×2), `prop_hub` |
| Off-the-Shelf Metal Hardware | `2× 685ZZ` + `DIN 931 M5×45` bolt + `DIN 439 M5` jam nut + `2× M5×8×1` steel washers + `2× Ø36×Ø54×2.0` steel washers + `24× N52 Ø10×4` + `M5` spinner nut + `3× 3.5 mm` ESC bullets | `2× MR105ZZ` + `DIN 931 M5×35` bolt + `DIN 439 M5` jam nut + `1× M5×8×1` steel washer + `2× Ø26×Ø39×1.5` steel washers + `24× N52 Ø7×3` + `M5` spinner nut + `3× 3.5 mm` ESC bullets |

> **Thermal & Material Note:** Standard **CF-PETG (`Tg ≈ 80 °C`)** handles bench testing and rated cruise (`12 A` VTOL / `8 A` QUAD with prop airflow + vented impeller hub). For sustained full-throttle flight, print `stator_carrier` in **PA6-CF or PC-CF (`HDT > 150 °C`)** and pot the 9 coils in high-temp epoxy (`JB Weld` / `MG Chemicals 832HT`).

---

## Why the 1-Motor Geared V-Groove Barrel-Cam Winder Saves So Many Resources

- **1 Yellow TT Motor TOTAL:** Drives all `+Y` spindle bays AND the automatic level-winding traverse through backlash-cleared printable involute spur gears (**zero 2nd motor**).
- **`1.5:1` Mechanical Torque Boost:** `16T` TT pinion -> `24T` Master Bay #1 (`Dp = 48 mm`) boosts torque to `0.108 N·m`, then chains tooth-for-tooth along `+Y` in **`48 mm` motorless bays** (`44.2 cm³` PETG — **~65% less plastic per bay**).
- **Zero Metal Rods, Zero Winder Bearings, Zero Leadscrews, Zero Springs:** Horizontal-fiber printed PETG D-shafts (`Ø6.0 × 5.2 mm` flat-bed) + snap-on PETG C-clips run inside `Ø6.5 mm` integral PETG journal bushings (**0 steel rods, 0 bought `685ZZ` winder bearings**), while a 2-stage printable reduction (`12T->48T` `4:1`, then `16T->40T` `10:1` VTOL or `14T->42T` `12:1` QUAD) drives a **coaxial 45° V-Groove Barrel Cam** (`6.2 mm` / `4.0 mm` stroke) and printed 45° dovetail slide both Left→Right and Right→Left.
- **Minimal Electronics:** Single PWM pin (`D9` to MOSFET or half L293D) + single **IR slotted optical interrupter** (`FC-03` / `ITR9608` on Bay #1 `D2`) + E-Stop (`D6`). Only Bay #1 needs the 20-slot optical encoder wheel because all `+Y` bays are gear-locked `1:1`.

---

## Directory Map

```
.
├── 01-physics-sizing/      # 9N12P sizing & 1-motor geared multi-bay torque math
├── 02-cad-motors/          # 28 single-shell motor STLs (14/motor: CF-PETG + off-the-shelf metal hardware)
├── 03-cad-winder-jig/      # 25 single-shell 1-motor geared + V-groove cam + PETG shaft STLs
├── 04-firmware/            # Arduino coil_winder_v3_single_motor + verified BOM (WIRING.md)
├── 05-viewer/              # Viewer Standard v1 3D gear-mesh simulator & inspector
├── index.html              # Redirects cleanly to 05-viewer/viewer/
└── tests/                  # Pytest CAD/physics gates + 3D Boolean full-cycle collision proofs
```

## Quick Start

```bash
python3 01-physics-sizing/motor_sizing.py
../fpv-drone/.venv/bin/python 02-cad-motors/generate_motors.py
../fpv-drone/.venv/bin/python 03-cad-winder-jig/generate_winder_jig.py
python3 05-viewer/make_viewer.py
python3 -m pytest -v tests/test_project.py
python3 05-viewer/serve_viewer.py
```
