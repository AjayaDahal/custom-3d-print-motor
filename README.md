# Drone Motor Lab

Two complete, bolt-on **9N12P Coreless Dual-Rotor Axial-Flux** BLDC drone motors (`AF-6212-VTOL` & `AF-4408-QUAD`) — printing all structural/aerodynamic parts in CF-PETG while integrating real metal hardware where physics demands (M5 stainless hex shaft bolt + double-D flat, dual shielded ball bearings, dual steel flux-return rings, 24× N52 magnets, M5 spinner locknut, and 3-phase ESC bullet leads) — paired with an ultra-resource-efficient **1-Motor Geared & 45° V-Groove Barrel-Cam Auto-Traversing Multi-Bay Coil Winder**, complete with physics sizing, 49 collision-verified single-shell `manifold3d` STLs (24 motor STLs + 25 winder STLs with **0 bought steel rods and 0 bought winder bearings**), minimal Arduino firmware, mathematical 3D Boolean motion proofs (37 meshes/motor + 25 winder meshes), and a Viewer Standard v1 interactive 3D viewer.

---

## Motors (Complete Bolt-On 9N12P Coreless Dual-Rotor Axial-Flux)

| Spec | `AF-6212-VTOL` (6S Heavy-Lift) | `AF-4408-QUAD` (4S Agile Quad) |
|---|---|---|
| Topology & OD | 9N12P dual-rotor coreless, Ø68 mm | 9N12P dual-rotor coreless, Ø48 mm |
| Winding | 10 turns/coil, **2-strand bifilar AWG 25** (Wye) | 12 turns/coil, **single AWG 25** (Wye, same spool!) |
| Kv / Burst Thrust | `648 Kv` · `3.01 kg` (`12"` prop) | `1232 Kv` · `1.17 kg` (`8"` prop) |
| Geared TT Capacity | **`0.108 N·m`** (`1.5:1`) -> up to **4× bays at once** | **`0.108 N·m`** (`1.5:1`) -> up to **9× bays at once** |
| Printable CF-PETG (6 STLs) | `mount_base` (19×19/25×25 M3), `stator_carrier`, `bearing_spacer`, `rotor_bottom`, `rotor_top`, `prop_hub` (`42.8 cm³`) | `mount_base` (16×16 M3), `stator_carrier`, `bearing_spacer`, `rotor_bottom`, `rotor_top`, `prop_hub` (`20.1 cm³`) |
| Metal / EM Hardware | `2× 685ZZ` bearings + `M5×40` hex shaft + `2×` `1.2 mm` steel flux rings + `24× N52 Ø10×4` + `M5` spinner nut + `3× 3.5 mm` ESC bullets | `2× MR105ZZ` bearings + `M5×33.5` hex shaft + `2×` `1.2 mm` steel flux rings + `24× N52 Ø7×3` + `M5` spinner nut + `3× 3.5 mm` ESC bullets |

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
├── 02-cad-motors/          # 24 single-shell motor STLs (12/motor: CF-PETG + metal hardware)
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
