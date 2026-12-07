# Wiring Guide & Slashed-Resource Bill of Materials — 1-Motor Geared Axial-Cam Coil Winder

> **System Concept:** ONE single Yellow TT motor drives all motorless modular `+Y` bays AND the entire automatic level-winding traverse through a 2-stage 3D-printed spur gear train and axial face-cam.  
> **Firmware:** [coil_winder.ino](coil_winder/coil_winder.ino) (`coil_winder_v3_single_motor`)

---

## 1. Resource Savings vs Dual-Motor Leadscrew Winder

| Component | Old 2-Motor Design | **New 1-Motor Geared Cam Design** |
|---|---|---|
| Yellow TT Geared Motors | 2 + 1 per bay | **1 TOTAL (even for 2–4 bays)** |
| M8 Threaded Leadscrew + Brass Nut | 1× bought metal kit | **0 (eliminated)** |
| Ø8 mm Smooth Rods + LM8UU Bearings | 2 rods + 2 LM8UU | **0 (printed 45° dovetail slide)** |
| Limit Switches (`D4`, `D5`) | 2 switches | **0 (mechanical cam auto-reverses)** |
| Add-On Bay Filament (`Y` pitch) | `80 mm` (`128 cm³`) | **`48 mm` (`39.6 cm³` — 69% less plastic!)** |
| Power Driver Needed | Full L293D Dual H-Bridge | **Half L293D OR 1× logic-level MOSFET** |

---

## 2. Minimal Arduino Wiring (4 Signal Pins + Motor Supply)

| Signal | Arduino Pin | Notes |
|---|---|---|
| Motor Speed PWM | **D9** | Drives L293D Pin 1 (`EN1,2`) OR IRLZ44N MOSFET Gate (+10 kΩ pulldown) |
| Motor Dir / Dynamic Brake | **D8 (`IN1`), D7 (`IN2`)** | Optional (L293D only): `IN1=H, IN2=L` spin; `IN1=H, IN2=H` active brake |
| 20-Slot Optical Fork Encoder | **D2 (`INT0`)** | ITR9608 / LM393 sensor on Bay #1 rear tailstock (`X = 84 mm`) |
| Emergency Stop Button | **D6 (`INPUT_PULLUP`)** | Active LOW latching push-button -> instant PWM zero |

**Motor Power (`Vcc2`):** External `7.4 V (2S LiPo)` or `6–9 V 2 A` supply on L293D Pin 8 (`Vcc2`) sharing **Common GND** with Arduino + `100 µF` decoupling cap. Single TT draw under `3–4` bay load stays ~`320–450 mA` (within L293D `600 mA` continuous rating).

---

## 3. Printable Gear Train & Mechanical Traverse Timing

1. **Main Power Bus (`X = 9 mm`, `m = 2.0`):** `16T` TT pinion -> `24T` Bay #1 (`1.5:1` torque boost -> **`0.108 N·m`** at Bay #1) -> meshes tooth-for-tooth (`48 mm` pitch diameter == `BAY_PITCH`) with Bay #2, #3, ... `24T` gears along `+Y`.
2. **Stage-1 Reduction (`X = 27 mm`, `m = 1.5`, `C = 45.0 mm`):** `12T` on Bay #1 -> `48T` on Compound Layshaft `L1` (`4.000:1`).
3. **Stage-2 + Integrated Axial Face-Cam (`X = 36 mm`, `m = 1.5`, `C = 42.0 mm`):**
   - **VTOL Mode (`10.000:1` exact = 5 turns L→R + 5 turns R→L):** `16T` -> `40T` with `6.2 mm` linear-pitch face cam.
   - **QUAD Mode (`12.000:1` exact = 6 turns L→R + 6 turns R→L):** `14T` -> `42T` with `4.0 mm` linear-pitch face cam.

---

## 4. Hardware BOM (Winder + Both 9N12P Axial Motors)

- **1x Yellow TT Geared Motor** (`1:48`, `0.080 N·m`), **1x Arduino Uno/Nano**, **1x L293D IC (or 1x IRLZ44N MOSFET)**, **1x ITR9608 Optical Sensor**, **1x E-Stop switch**
- **Short Ø5 mm Shafting & `685ZZ (5x11x5 mm)` Bearings** (no `Ø8 mm` rods, no `M8` leadscrew, no `LM8UU` bearings!)
- **1 Spool AWG 25 Enamel Copper Magnet Wire** (feeds both `AF-6212-VTOL` bifilar & `AF-4408-QUAD` single-strand)
- **Motor Magnets & Bearings:** `24x N52 Ø10x4 mm` + `2x 685ZZ` (`AF-6212-VTOL`), `24x N52 Ø7x3 mm` + `2x MR105ZZ` (`AF-4408-QUAD`)
