# Wiring Guide & Verified Bill of Materials — 1-Motor V-Groove Barrel-Cam Winder

> **System Concept:** ONE single Yellow TT motor drives all `+Y` motorless spindle bays AND the positive-drive 45° V-Groove Barrel Cam traverse (zero 2nd motor, zero M8 leadscrew, zero LM8UU bearings, zero limit switches, zero springs).  
> **Firmware:** [coil_winder.ino](coil_winder/coil_winder.ino) (`coil_winder_v3_single_motor`)

---

## 1. Resource Savings vs Dual-Motor Leadscrew Winder

| Component | Old 2-Motor Design | **Verified 1-Motor V-Groove Cam Design** |
|---|---|---|
| Yellow TT Geared Motors | 2 + 1 per bay | **1 TOTAL (powers up to 4× VTOL or 9× QUAD bays)** |
| M8 Leadscrew + Brass Nut | 1× bought metal kit | **0 (eliminated)** |
| Ø8 mm Smooth Rods + LM8UU Bearings | 2 rods + 2 LM8UU | **0 (printed 45° dovetail slide on base)** |
| Metal M5 Spindle Rods + Nuts | 1 m steel rod + nuts | **0 (`Ø6.0 × 5.2 mm` horizontal-fiber printed PETG D-shafts + snap C-clips)** |
| Winder `685ZZ` Ball Bearings | 8+ bought bearings | **0 (`Ø6.5 mm` integral PETG journal bushings lubricated with dry PTFE/candle wax)** |
| Endstop Microswitches (`D4`, `D5`) | 2 switches | **0 (45° V-Groove cam positively reverses both ways)** |
| Add-On Bay Filament (`Y` pitch) | `80 mm` (`128.0 cm³`) | **`48 mm` (`44.2 cm³` — ~65% less filament per bay)** |
| Motor Power Driver | Full L293D Dual H-Bridge | **Half L293D OR 1× logic-level MOSFET** |

---

## 2. Sensor Clarification: IR Slotted Optical Interrupter (Not a Standalone LED)

- **Sensor Used:** **1× IR Slotted Optical Interrupter Module** (`FC-03` / `LM393` / `ITR9608`), mounted on the Bay #1 rear tailstock bracket (`X = 93.0 mm`).
- **How It Works:** One side of the U-shaped fork shines an **infrared (940 nm) IR LED** through the `20` perimeter slots of the printed cyan encoder disc (`winder_encoder_wheel_20slot.stl`); the opposite side holds an **IR phototransistor** feeding an LM393 comparator (`OUT -> Arduino D2 / INT0`).
  - *(Note: The small sphere shown above the fork in the 3D viewer represents the module's status indicator LED blinking with each slot pulse—not the IR beam itself.)*
- **Why Only Bay #1 Needs the Encoder Wheel:** Because Bays `#1, #2, #3...` are **mechanically gear-locked `1:1`** via meshing `24T, m = 2.0` spur gears along `+Y`, they cannot slip out of phase. Every turn on Bay #1 is guaranteed identical to every other bay (with alternating CW/CCW direction), so **1 sensor on Bay #1 counts every bay simultaneously** and keeps the tailstock compact.

---

## 3. Minimal Arduino Wiring (4 Signal Pins + Motor Rail)

| Signal | Arduino Pin | Connection / Notes |
|---|---|---|
| Motor Speed PWM | **D9** | Drives L293D Pin 1 (`EN1,2`) OR `IRLZ44N` MOSFET Gate (+`10 kΩ` gate-to-GND pulldown + `1N4007` flyback diode across motor) |
| Motor Dir / Dynamic Brake | **D8 (`IN1`), D7 (`IN2`)** | Optional (L293D only): `IN1=H, IN2=L` spin; `IN1=H, IN2=H` active brake |
| 20-Slot IR Fork Sensor | **D2 (`INT0`)** | `FC-03` / `ITR9608` `VCC -> 5V`, `GND -> GND`, `DO/OUT -> D2` |
| Emergency Stop Button | **D6 (`INPUT_PULLUP`)** | Active LOW latching push-button to `GND` -> immediate PWM zero |

**Motor Power (`Vcc2`):** Connect external `7.4 V (2S LiPo)` or `6–9 V 2 A` DC supply to L293D Pin 8 (`Vcc2`) sharing **Common GND** with Arduino + `100 µF` electrolytic capacitor across `Vcc2–GND`. Single TT motor draw across `2–3` bays stays ~`320–450 mA` (within L293D `600 mA` continuous limit).

---

## 4. Printable Gear Train & 45° V-Groove Barrel Cam Mechanics

1. **Main Power Bus (`X = 9.0 mm`, `m = 2.0`):** `16T` TT pinion -> `24T` Bay #1 (`C = 40.0 mm`, **`1.5:1` torque boost -> `0.108 N·m`**) -> meshes tooth-for-tooth (`Dp = 48.0 mm == BAY_PITCH`) with Bay `#2, #3...` `24T` gears along `+Y`.
2. **Stage-1 Reduction (`X = 27.5 mm`, `m = 1.5`, `C = 45.0 mm`):** `12T` on Bay #1 -> `48T` on Compound Layshaft `L1` (`4.000:1`).
3. **Stage-2 + Coaxial 45° V-Groove Barrel Cam (`X = 36.5 mm`, `m = 1.5`, `C = 42.0 mm`):**
   - **VTOL Mode (`10.000:1` exact = 5 turns L→R + 5 R→L):** `16T` (`L1`) -> `40T` drum with `6.2 mm` stroke 45° V-Groove (`R_out = 21.0`, `R_groove = 17.8`).
   - **QUAD Mode (`12.000:1` exact = 6 turns L→R + 6 R→L):** Swap in `14T` (`48T+14T` cluster) -> `42T` drum with `4.0 mm` stroke 45° V-Groove.
   - Conical follower pin on `winder_cam_follower_carriage.stl` rides inside the V-groove (`Z = 66.2..71.2`), sliding the `45°` dovetail carriage and lap-jointed overhead gang bar (`Z = 88 mm`) Left ↔ Right without springs.

---

## 5. Complete Verified Bill of Materials (2-Bay Winder + Both Motors)

### A. Off-the-Shelf Hardware & Electronics
| Item | Spec / Cut List | Qty (2-Bay Setup + Motors) | Per Extra Bay |
|---|---|---|---|
| Drive Motor | Yellow TT Dual-Shaft Geared DC Motor (`1:48`, `~0.08 N·m`) | **1** | **0** |
| MCU & Driver | Arduino Uno/Nano + (`L293D` IC or `IRLZ44N` MOSFET + `1N4007`) | **1 + 1** | **0** |
| IR Encoder & E-Stop | `FC-03` / `ITR9608` IR Slotted Sensor + Latching E-Stop Switch | **1 + 1** | **0** |
| Bearings (`685ZZ`) | `5 × 11 × 5 mm` shielded (`AF-6212-VTOL` dual-bearing turret — **0 on winder!**) | **2** | **0** |
| Bearings (`MR105ZZ`) | `5 × 10 × 4 mm` shielded (`AF-4408-QUAD` dual-bearing turret — **0 on winder!**) | **2** | **0** |
| Motor Shaft Bolts | `1× DIN 931 M5×45 mm` (`AF-6212`) + `1× DIN 931 M5×35 mm` (`AF-4408`) off-the-shelf Stainless Hex Bolt (**ZERO machining!**) | **2 bolts** | **0** |
| Motor Jam & Prop Nuts | `1× DIN 439 M5` hex jam nut (locks top rotor & prop hub hex sockets!) + `1×` flanged `M5` spinner locknut per motor | **2 + 2 nuts** | **0** |
| Bearing Preload Shims | `2× M5×8×1.0 mm` steel shim washers (`AF-6212`, `2.0 mm` stack) + `1× M5×8×1.0 mm` (`AF-4408`, `1.0 mm` stack) — prevents bearing crush under M5 bolt preload | **3 washers** | **0** |
| Steel Flux-Return Washers | Standard flat mild-steel washers: `Ø36×Ø54×2.0 mm` (`AF-6212`, `B_iron=1.45 T`) & `Ø26×Ø39×1.5 mm` (`AF-4408`, `B_iron=1.31 T`) — **no laser cutting needed!** | **2 + 2** | **0** |
| Motor Fasteners | `3× M3×22` stator standoff bolts + `4× M2.5×8` (`AF-6212`) / `4× M2.2×6` (`AF-4408`) prop-hub bolts | **1 set / motor** | **0** |
| ESC Phase Connectors | `3.5 mm` gold bullet connectors + heatshrink (`3` per motor, `U/V/W` silicone leads) | **3 + 3** | **0** |
| Printed Winder Shafts & C-Clips | `winder_petg_shaft_*` (`Ø6.0 × 5.2 mm` flat D-shafts) + `winder_petg_cclip` | **Printed** | **+1 Bay PETG shaft + C-clip** |
| Winder Fasteners | `2× M3×30` (TT cradle), `3× M4×16` (gang bar carriage & bay lap joint) | **5 bolts** | **+1× M4×16** |
| Magnet Wire | **AWG 25** Enameled Copper (1 single spool winds both motors: `~10 m` needed) | **1 spool** | — |
| N52 Magnets | `24× Ø10×4 mm` (`AF-6212-VTOL`, 12/side) + `24× Ø7×3 mm` (`AF-4408-QUAD`, 12/side) | **24 + 24** | — |

### B. 3D-Printed Parts (`03-cad-winder-jig/stl/` in PETG & `02-cad-motors/stl/` in CF-PETG / PA6-CF)
*Every STL verified watertight single-shell (`shells == 1`) with `z_min == 0.0` (support-free flat-bed printing with 45° internal chamfers on bearing pockets and hex sockets). `02-cad-motors/stl/` exports 28 total STLs (14/motor = 7 printable CF-PETG STLs + 7 metal/copper/hardware assembly reference STLs).*

| STL File | Role | Qty | Solid Vol (`cm³`) | ~Mass @40% infill (`g`) |
|---|---|---|---|---|
| `winder_master_drive_base.stl` | Single-motor base + `L1`/`C2` PETG journal towers + dovetail + Bay #1 | 1 | 251.22 | ~145 g |
| `winder_addon_bay_base.stl` | Compact `48 mm` motorless add-on bay (`+Y` dovetail + PETG journals) | 1+ | 44.21 | ~26 g / bay |
| `winder_petg_shaft_bay1.stl` | Horizontal-fiber PETG D-shaft (`100.0 mm`, `Ø6.0×5.2`, integral flange) | 1 | 2.67 | ~2 g |
| `winder_petg_shaft_bay_addon.stl` | Horizontal-fiber PETG D-shaft (`90.5 mm`, add-on bays) | 1+ | 2.42 | ~2 g / bay |
| `winder_petg_shaft_l1.stl` | Horizontal-fiber PETG D-shaft (`39.7 mm`, Compound Layshaft `L1`) | 1 | 1.06 | ~1 g |
| `winder_petg_shaft_c2.stl` | Horizontal-fiber PETG D-shaft (`50.5 mm`, Barrel Cam `C2`) | 1 | 1.38 | ~1 g |
| `winder_petg_cclip.stl` | Snap-on PETG shaft retaining C-clip (print spares in one batch!) | 4+ | 0.08 ea | <1 g |
| `winder_gear_tt_16t.stl` | `16T, m=2.0` TT flat-D motor pinion | 1 | 5.61 | ~5 g |
| `winder_gear_spindle_24t.stl` | `24T, m=2.0` Bay spur gear (`Dp = 48 mm`, PETG D-bore) | 2+ | 13.17 | ~11 g ea |
| `winder_gear_red1_12t.stl` | `12T, m=1.5` Stage-1 pinion on Bay #1 (PETG D-bore) | 1 | 1.33 | ~1.5 g |
| `winder_gear_cluster_48t_16t.stl` | Compound `48T + 16T` Layshaft cluster (`10:1` VTOL, PETG D-bore) | 1 | 29.97 | ~22 g |
| `winder_gear_cluster_48t_14t.stl` | Swappable `48T + 14T` cluster (`12:1` QUAD, PETG D-bore) | 1 | 29.28 | ~21 g |
| `winder_cam_gear_vtol_40t.stl` | `40T` + `6.2 mm` 45° V-Groove Barrel Cam (`VTOL`) | 1 | 38.89 | ~28 g |
| `winder_cam_gear_quad_42t.stl` | Swappable `42T` + `4.0 mm` 45° V-Groove Barrel Cam (`QUAD`) | 1 | 38.50 | ~27 g |
| `winder_cam_follower_carriage.stl` | 45° dovetail slide + conical cam follower pin | 1 | 25.99 | ~19 g |
| `winder_gang_bar_master.stl` | Master overhead bridge linking carriage to Bay #1 | 1 | 13.60 | ~10 g |
| `winder_gang_bar_arm.stl` | Modular `48 mm` overhead lap-jointed arm | 1+ | 5.79 | ~5 g / bay |
| `winder_wire_nozzle.stl` | Vertical wire guide nozzle (`Z = 97 -> 64 mm`) | 2+ | 1.24 | ~1.5 g ea |
| `winder_encoder_wheel_20slot.stl` | `20-slot` IR optical interrupter wheel (Bay #1 only, PETG D-bore) | 1 | 1.35 | ~1.5 g |
| `winder_mandrel_vtol_left/right.stl` | Split-cheek removable mandrel (`6.2 mm` VTOL, PETG D-bore) | 1 pair | 2.52 pair | ~3 g pair |
| `winder_mandrel_quad_left/right.stl` | Split-cheek removable mandrel (`4.0 mm` QUAD, PETG D-bore) | 1 pair | 1.84 pair | ~2 g pair |
| `winder_spool_holder.stl` | Copper supply spool stand + tensioner pad | 2+ | 24.72 | ~18 g ea |
| `af6212_{mount_base,stator_carrier,bearing_spacer,rotor_bottom,rotor_top,magnet_retainer,prop_hub}.stl` | `Ø68/62 mm` VTOL printed set (standoff mount, 45°-chamfered stator, rib-stiffened drop-in bells, 2× 360° magnet cages, impeller hub) | 7 STLs (print 2× cage) | ~46.5 set | ~42 g motor |
| `af4408_{mount_base,stator_carrier,bearing_spacer,rotor_bottom,rotor_top,magnet_retainer,prop_hub}.stl` | `Ø48/46 mm` QUAD printed set (standoff mount, 45°-chamfered stator, rib-stiffened drop-in bells, 2× 360° magnet cages, impeller hub) | 7 STLs (print 2× cage) | ~21.7 set | ~20 g motor |
| `<p>_{flux_ring,winding_coil_pack,hw_bearing,hw_magnet_n52,hw_shaft_m5,hw_jam_nut_m5,hw_prop_nut}.stl` | Off-the-shelf metal/copper hardware reference STLs (`14` total across both motors) | 7 STLs / motor | — | Metal / Cu |
