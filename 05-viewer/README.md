# Viewer

Interactive 3D engineering viewer for **Drone Motor Lab** following **Viewer Standard v1** (the shared viewer kit used across all projects under `3D Print`).

## Open it

```bash
python3 05-viewer/serve_viewer.py          # then open http://127.0.0.1:28781/viewer/
python3 05-viewer/serve_viewer.py 8080     # custom port
```

Opening `index.html` straight from disk (`file://`) will not load STLs because of browser CORS rules — always serve via `05-viewer/serve_viewer.py`.

## Tabs

| Tab | What it shows |
| :--- | :--- |
| **Model** | Interactive 3D assembly of `AF-4210-VTOL`, `OF-2814-FPV`, and the 2-Arm Modular Yellow-TT Coil Winder Jig (assembly filter, camera views, material/mass color modes, explode slider, section cuts, X-ray, turntable, non-overlapping labels, click-to-inspect). |
| **Parts** | Filterable list of all 19 printed parts with mass, material, volume, and STL download links. |
| **Checks** | Headline motor physics specs and design-gate pass/fail checks. |
| **Coil Winder** | Live **Arduino + L293D Multi-Arm Auto-Traverse Coil Winder** controller (Web Serial USB 115200 baud JSON + built-in live simulator, `AF-4210`/`OF-2814`/Custom presets, expandable arms, jog controls, and serial console). |
| **Checklist** | Browser-persisted build, wiring, winding, and bring-up checklist. |

## Regenerating & Checking

```bash
python3 05-viewer/make_viewer.py                # rebuild viewer/manifest.json from sizing + CAD manifests
python3 05-viewer/check_viewer.py --verify-only # verify kit/ matches Mach-X master byte-for-byte
python3 05-viewer/check_viewer.py               # full Playwright check (if Playwright is installed)
```
