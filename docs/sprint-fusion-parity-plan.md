# Pat + Sprint Manufacturing: Autodesk Fusion CAM Parity Plan

> **Baseline:** Live inspection of **Autodesk Fusion `2707.1.38`** (`Manufacture → Milling` workspace via Fusion MCP) + **Pat** (`/Users/nate/Developer/Git/Pat`, MIT/Apache-2.0, `pat-core` + `pat-py` v0.1.0).  
> **Goal:** Upgrade Pat's Rust core & Python bindings (`pat-py`) AND embed them natively inside Sprint's Manufacturing workspace to deliver a clean, verified, multi-operation CNC CAM workflow on par with Fusion's Milling + Multi-Axis plugin.

---

## 1. Feature Parity Matrix (Fusion `2707.1.38` vs. Pat + Sprint)

| Fusion Manufacture Category | Fusion Capabilities | Pat + Sprint Target Architecture |
| :--- | :--- | :--- |
| **Setup & Stock** | New Setup, WCS (`G54`), Stock, Fixtures, Manufacturing Model | Sprint `SETUP & STOCK` + `MODEL PREP` fork + **In-Memory Mesh (`Shape::Mesh` + `SceneDef::from_json`)** zero-disk-I/O bridge to Pat |
| **2D Milling** | Face, 2D Contour, 2D Pocket, Trochoidal Slot, Bore | New **`pat_core::ops2d`** (`face_mill`, `contour_2d`, `pocket_2d`) + expose **`pat_core::slot::trochoidal_slot`** in `pat-py` |
| **3D & 3+2 Milling** | 3D Adaptive Roughing, 3+2 Indexed Roughing, Rest Machining | Pat `rough` (`auto=False` & `auto=True`) + `orient` + **Remaining Stock Surface Mesh** (`Voxels::to_surface_mesh`) |
| **Drilling & Hole Recognition** | Hole Recognition, Spot, Drill (`G81`), Peck (`G83`), Tap (`G84`) | Sprint OCCT **Auto Hole Recognition** (cylinders + `Hole Wizard` `tag.mfg` threads) → **`pat_core::ops2d::drill_holes`** |
| **Multi-Axis** | 4-Axis Rotary Rough/Finish, Wrap 2D, 5-Axis Surface, Swarf | Pat `rotary`, `wrap_paths`, `surface`, `swarf_wall`, `tilt`, `reach` |
| **Simulation & Verification** | Machine/Holder/Fixture Collision, Gouge Check, Cycle Time, Travel Limits | Pat `sim::simulate` with **3D WCS `position: Option<[f64; 3]>`** on every `Issue` → clickable WebGPU 3D collision markers! |
| **Post-Processing & Docs** | Fanuc, Haas NGC, LinuxCNC, GRBL, Siemens 840D, Setup Sheet | Expand `pat_core::post::Dialect` (`linuxcnc-joint`, `fanuc-tcp`, `haas-ngc`, `grbl`, `siemens-840d`) + **HTML/JSON Setup Sheet** |
| **Operations Browser** | Multi-operation Setup tree (`Op 1 → Op 2 → ...`), Generate All, Post All | Sprint **Multi-Operation CAM Queue** with add/reorder/delete, per-op or full-program post & simulate |

---

## 2. Implementation Phases

### Step A — Pat Core & `pat-py` Upgrades (`/Users/nate/Developer/Git/Pat`)
1. **In-Memory Scene & Mesh Support (`collision.rs`, `pat-py`):**
   - Add `Shape::Mesh { vertices: Vec<[f64; 3]>, indices: Vec<[u32; 3]> }` and `SceneDef::from_json(&str)` (auto-detecting JSON or TOML in `pat-py`!).
2. **Expanded Post-Processor Dialects (`post.rs`):**
   - Add `Dialect::HaasNgc` (`haas-ngc`, `G234 H#` TCPC), `Dialect::Grbl` (`grbl`, clean 3-axis `G94` feed without multi-axis codes), and `Dialect::Siemens840d` (`siemens-840d`, `TRAORI` / `TRAFOOF`) alongside `linuxcnc-joint` and `fanuc-tcp`.
3. **3D Collision / Gouge Marker Positions (`sim.rs`):**
   - Add `position: Option<[f64; 3]>` (skip-serializing if `None`) on `sim::Issue`, populated automatically from the active WCS tool tip (`last_pose` / sampled pose) whenever a collision, gouge, or limit violation occurs.
4. **2D Milling, Drilling & Trochoidal Slotting (`ops2d.rs` + `pat-py`):**
   - `face_mill` (zig-zag facing across stock top with stepover & lead-in/out)
   - `contour_2d` (multi-depth offset contour milling around closed 2D loops)
   - `pocket_2d` (multi-pass inward offset pocket clearing)
   - `drill_holes` (`spot`, `drill`, `peck`, `tap` cycles over recognized holes)
   - Expose `trochoidal_slot` (`pat.slot`) directly in `pat-py`!
5. **Remaining Stock Surface Mesh (`stock.rs`):**
   - Add `Voxels::to_surface_mesh(&self) -> Mesh` (boundary quad extraction on occupied/empty voxel transitions) so Sprint can visualize machined stock!
6. **Build Packaging (`crates/pat-py/pyproject.toml` + `.cargo/config.toml`):**
   - Enable zero-config macOS PyO3 linking and `maturin` / `uv pip install -e` support.

### Step B — Sprint Manufacturing Workspace Expansion (`/Users/nate/Developer/Git/Sprint`)
1. **Zero-Disk-I/O In-Memory Scene Bridge (`pat_bridge.py`):** Pass Sprint's OCCT tessellations straight into Pat via JSON `Shape::Mesh`!
2. **OCCT Auto Hole Recognition & Face Loop Extraction (`pat_bridge.py`, `server.py`):**
   - `POST /api/pat/recognize_holes`: Extracts every hole's center, diameter, top/bottom Z, and `tag.mfg` thread spec for 1-click Drilling/Tapping.
   - Auto-extracts boundary loops from selected Sprint planar faces for 2D Pocket / 2D Contour / Trochoidal Slot.
3. **Multi-Operation CAM Queue + Unified Post + HTML Setup Sheet (`pat_bridge.py`, `server.py`, `App.tsx`):**
   - Build & run multi-op setups (`Face Mill` → `3D Adaptive Rough` → `2D Contour` → `2D Pocket` → `Trochoidal Slot` → `Drill / Peck / Tap` → `4-Axis Rotary` → `5-Axis Surface`), verify collisions with **3D red WebGPU collision markers** (`gpu/engine.ts`), download combined multi-tool G-code (`.nc`), and export a **Fusion-style HTML Setup Sheet**!
