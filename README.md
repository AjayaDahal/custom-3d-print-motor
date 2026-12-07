# Drone Motor Lab

Two 100% 3D-printable **9N12P Coreless Dual-Rotor Axial-Flux** BLDC motors paired with an ultra-resource-efficient **1-Motor Geared & Axial-Cam Auto-Traversing Multi-Bay Coil Winder**, complete with physics sizing, 30 single-shell `manifold3d` STLs, minimal Arduino firmware, and a Viewer Standard v1 interactive 3D engineering viewer.

---

## Motors (100% 3D-Printable 9N12P Coreless Axial-Flux)

| Spec | `AF-6212-VTOL` (6S Heavy-Lift) | `AF-4408-QUAD` (4S Agile Quad) |
|---|---|---|
| Topology & OD | 9N12P dual-rotor coreless, Ø68 mm | 9N12P dual-rotor coreless, Ø48 mm |
| Winding | 10 turns/coil, **2-strand bifilar AWG 25** (Wye) | 12 turns/coil, **single AWG 25** (Wye, same spool!) |
| Kv / Burst Thrust | `648 Kv` · `3.01 kg` (`12"` prop) | `1232 Kv` · `1.17 kg` (`8"` prop) |
| Geared TT Capacity | **`0.108 N·m`** (`1.5:1`) -> up to **4× bays at once** | **`0.108 N·m`** (`1.5:1`) -> up to **9× bays at once** |
| Bearings & Magnets | `2x 685ZZ` + M5 shaft + `24x N52 Ø10x4` | `2x MR105ZZ` + M5 shaft + `24x N52 Ø7x3` |

---

## Why the 1-Motor Geared Axial-Cam Winder Saves So Many Resources

- **1 Yellow TT Motor TOTAL:** Drives all `+Y` spindle bays AND the automatic level-winding traverse through printable involute spur gears (**zero 2nd motor**).
- **`1.5:1` Mechanical Torque Boost:** `16T` TT pinion -> `24T` Master Bay #1 (`Dp = 48 mm`) boosts torque to `0.108 N·m`, then chains tooth-for-tooth along `+Y` in **`48 mm` motorless bays** (`39.6 cm³` PETG — **69% less plastic per bay**).
- **Zero Leadscrews, Zero LM8UU Bearings, Zero Limit Switches:** A 2-stage printable reduction (`12T->48T` `4:1`, then `16T->40T` `10:1` VTOL or `14T->42T` `12:1` QUAD) rotates a constant-pitch **Axial Face-Cam** (`6.2 mm` / `4.0 mm` stroke) driving a printed 45° dovetail slide & lap-jointed overhead gang bar.
- **Minimal Electronics:** Single PWM pin (`D9` to MOSFET or half L293D) + single `20-slot` optical fork encoder (`D2`) + E-Stop (`D6`).

---

## Directory Map

```
.
├── 01-physics-sizing/      # 9N12P sizing & 1-motor geared multi-bay torque math
├── 02-cad-motors/          # 10 single-shell motor STLs (AF-6212-VTOL & AF-4408-QUAD)
├── 03-cad-winder-jig/      # 20 single-shell 1-motor geared + axial-cam winder STLs
├── 04-firmware/            # Arduino coil_winder_v3_single_motor + slashed BOM (WIRING.md)
├── 05-viewer/              # Viewer Standard v1 3D gear-mesh simulator & inspector
├── index.html              # Redirects cleanly to 05-viewer/viewer/
└── tests/                  # Pytest engineering gates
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
