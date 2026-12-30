# Fusion Milling Parity & Manufacturing UI Roadmap (Sprint + Pat)

*Captured from live Autodesk Fusion Manufacture (`MILLING` workspace: `SETUP`, `2D`, `3D`, `DRILLING`, `MULTI-AXIS`, `MODIFY`, `ACTIONS`, `MANAGE`, `BROWSER`) on 2026-12-29.*

## 1. Strategic Architecture: 6 Reusable Kernel Families

Pat's Rust core (`pat-core`) already implements the hardest foundational CAM primitives: constant-engagement adaptive clearing (`adaptive.rs`), drop-cutter raster height fields (`raster.rs`), 4-axis rotary (`rotary.rs`), 5-axis surface & swarf (`fiveaxis.rs`), voxel stock simulation (`stock.rs`), holder/machine BVH collision & tilt avoidance (`collision.rs`, `access.rs`), trochoidal slotting (`slot.rs`), and 2D ops (`ops2d.rs`).

Rather than maintaining 45 disconnected algorithms, full Fusion Milling parity is organized into **6 reusable kernel families** in `pat-core` paired with a clean **Fusion-style Manufacturing UI** in Sprint:

| Family | Fusion Operations Covered | Pat Core Module |
| :--- | :--- | :--- |
| **1. 2D Milling & Holes** | 2D Adaptive, 2D Offset Pocket, Face, 2D Contour, Slot, Trace, Thread, Bore, Circular, Engrave, 2D Chamfer | `pat-core/src/ops2d.rs`, `adaptive.rs`, `slot.rs` |
| **2. Drilling & Hole Sets** | Drill (`G81`/`G82`/`G73`/`G83`/`G84`/`G85`/`G86`), Hole Recognition, Auto Drill Sets | `pat-core/src/ops2d.rs` + Sprint OCCT `recognize_holes` |
| **3. CL Post-Modification** | Trim, Delete Passes, Leads & Links, Replace Tool, Move Entry Positions | `pat-core/src/modify.rs` (pure `ClProgram` filters) |
| **4. 3D Finishing & Waterline** | Parallel, Radial, Spiral, Flat/Horizontal, Project, 3D Contour, Ramp, Steep & Shallow, 3D Offset Rough, Pencil/Corner, Deburr | `pat-core/src/finish3d.rs` (on `raster.rs` + Z-slicing) |
| **5. Multi-Axis** | Rotary Rough, Rotary Parallel, Rotary Contour, Swarf, Advanced Swarf, Multi-Axis Contour, Multi-Axis Finishing, 3+2 Rough | `pat-core/src/rotary.rs`, `fiveaxis.rs`, `orient.rs`, `plan.rs` |
| **6. Simulation & Surface** | Live Voxel Stock Removal, Rest-Stock Chaining, Animated Machine Kinematics (`Simulate with Machine`), OCCT Flow/Blend/Morph, Mesh Scallop/Geodesic | `pat-core/src/stock.rs`, `sim.rs`, `kinematics.rs` + Sprint OCCT NURBS |

---

## 2. Feature Coverage Matrix & Phased Plan

### Phase M1 — Complete 2D, Drilling, `MODIFY` Pipeline & Fusion-Style Sprint UI *(Current Phase)*
**Pat Core (`pat-core` + `pat-py`):**
- `ops2d.rs`:
  - `adaptive_2d` (constant-engagement 2D adaptive clearing inside closed boundaries + islands)
  - Upgraded `pocket_2d` (concentric inward offset rings + island avoidance + helical entry)
  - `bore_helical` (helical interpolation boring with floor spring pass)
  - `circular_pocket` (spiral circular pocket / boss milling)
  - `thread_mill` (helical `G2/G3` + Z-pitch internal/external thread milling)
  - `chamfer_2d` (chamfer-mill width + tip-offset 2D beveling)
  - `trace_3d` (centerline follow on arbitrary 2D/3D polylines with axial offset)
  - `engrave_vbit` (V-bit variable-Z centerline engraving)
  - Expanded `DrillCycle`: `Spot`, `Drill` (`G81`), `Dwell` (`G82`), `ChipBreak` (`G73`), `Peck` (`G83`), `Tap` (`G84`), `Bore` (`G85`), `Ream` (`G86`)
- `modify.rs` (All 5 Fusion `MODIFY` operations as pure `ClProgram` transforms):
  - `trim_cl` (clip CL segments inside/outside a 2D boundary polygon with safe retracts)
  - `delete_passes` (remove selected pass indices / Z-levels and relink)
  - `update_leads_and_links` (override lead-in/out arcs, clearance/retract Z, and feeds)
  - `replace_tool` (swap `ClTool` and re-verify collisions/kinematics instantaneously)
  - `move_entry_position` (rotate closed-loop pass start point toward a target XY point)
- `pat-py`: expose `adaptive_2d`, `bore`, `circular`, `thread_mill`, `chamfer_2d`, `trace`, `engrave`, `modify_cl`.

**Sprint Backend & UI (`pat_bridge.py`, `server.py`, `App.tsx`, `gpu/engine.ts`):**
- **Tool Library Manager (`MANAGE`):** Full CRUD Tool Library (Flat, Ball, Bull, Face, Drill, Tap, Chamfer, Thread Mill, V-Bit) + holder assembly dimensions.
- **Setup & Operation Tree with Stale Tracking:** Any CAD edit in Design marks existing CAM ops `● stale` until regenerated (`⌘G`).
- **Fusion-Style Grouped Ribbon:** `SETUP ▾` | `2D ▾` | `3D ▾` | `DRILLING ▾` | `MULTI-AXIS ▾` | `MODIFY ▾` | `ACTIONS ▾` | `MANAGE ▾` with clean categorized dropdowns.
- **Left CAM Browser Tree:** `CAM Root → Models → Setup 1 (G54 · Machine) → Stock / Fixtures / Operations` with verified (`✓`), stale (`●`), and collision (`✕`) badges + per-op cycle time.
- **Unified 5-Tab Operation Editor:** Every operation uses the same 5 tabs (`Tool` | `Geometry` | `Heights` | `Passes` | `Linking`) plus live Z-height plane guides in the WebGPU HUD.
- Wire Pat's already-compiled `Swarf` (`swarf_wall`) and `Rotary Parallel` (`rotary(..., mode="finish")`) right into the `MULTI-AXIS ▾` menu.

### Phase M2 — Core 3D Finishing & Multi-Axis Expansion
- `pat-core/src/finish3d.rs`: `Parallel`, `Radial`, `Spiral`, `Flat/Horizontal`, `Project`, `3D Contour` (waterline), `Ramp`, `Steep & Shallow`, `3D Offset Roughing`, `Pencil`/`Corner` rest cleanup, and 3/5-axis `Deburr` (from OCCT sharp edges).
- `Multi-Axis Contour`, `Rotary Contour`, and `Advanced Swarf` (multi-wall + tilt fallback).

### Phase M3 — In-Process Stock & Machine Simulation
- Rest-stock voxel chaining across queued operations (`Voxels::to_surface_mesh()` rendered live in WebGPU).
- `pat.trace_links(machine, gcode)` streaming per-link `Iso` transforms + machine geometry from `machines/*.toml` for full animated `Simulate with Machine`.

### Phase M4 — Advanced Mold/Die Finishing & Secondary Workspaces
- OCCT NURBS iso-parametric `Flow` / `Blend` / `Morph` toolpaths.
- Mesh `Scallop`, `Morphed Spiral`, and `Geodesic` finishing.
- Dedicated `TURNING`, `INSPECTION` (probing), and `FABRICATION` (2D laser/waterjet/nesting) sub-tabs.
