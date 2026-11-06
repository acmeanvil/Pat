# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

## What this is

Pat is an open-source (MIT OR Apache-2.0) 3/4/5-axis CAM engine: a Rust core with Python bindings, a CLI, an MCP server for AI agents, and a Fusion add-in ("PatCAM"). Pat computes, simulates and posts toolpaths itself; Fusion supplies only geometry and the UI, because Fusion add-ins cannot register native toolpath strategies. [docs/architecture.md](docs/architecture.md) holds the design, each milestone's known limits and the roadmap. Read it before changing a strategy.

## Commands

CI ([.github/workflows/ci.yml](.github/workflows/ci.yml)) runs these. All must pass:

```sh
cargo fmt --all --check
cargo clippy --all-targets -- -D warnings
cargo test
```

Single test file or test: `cargo test -p pat-core --test rough` (files are in `crates/pat-core/tests/`), or `cargo test -p pat-core <name_substring>`.

`pat-py` is a workspace member but not a default member. Build it with maturin, not plain cargo. Fusion adapter tests need the built module:

```sh
# Windows dev setup uses the project venv at .venv (contains maturin)
maturin develop --release -m crates/pat-py/Cargo.toml
python -m unittest discover -s fusion/tests -v
```

Build the Fusion add-in zip (`dist/PatCAM-<platform>.zip`): `python fusion/build_addin.py` (add `--universal2` on macOS). On Windows it needs a Python matching Fusion's embedded one (`FUSION_PYTHON`, currently 3.14; `uv python install 3.14`). Fusion's Python has no `python3.dll`, so the abi3 module alone fails there with "DLL load failed". The script also builds a version-specific `pat.cp314-win_amd64.pyd` (`--no-default-features` turns off the `abi3` feature). Installed copy: `%APPDATA%\Autodesk\Autodesk Fusion 360\API\AddIns\PatCAM`. To test the engine without Fusion, import it with Fusion's own `Python\python.exe` under `%LOCALAPPDATA%\Autodesk\webdeploy\production\<hash>\`.

CLI: `cargo run --release -- <subcommand> ...` (`machine`, `check`, `post`, `ik`, `tilt`, `reach`, `orient`, `rough`, `rotary`, `wrap`, `slot`, `surface`, `swarf`). The README's Quick start has a working invocation for each one, using `machines/` and `examples/`. Use `--release` for planning commands. The dev profile already uses `opt-level = 2` because the numeric code is slow unoptimised.

MCP server: [.mcp.json](.mcp.json) runs `cargo run -q --release -p pat-mcp -- --root .`, so the `pat` MCP tools need a working cargo.

## Architecture

All layers exchange plain serialisable data: TOML machine and scene files, CL JSON (tip + axis paths), G-code text and JSON reports. Front ends are thin:

- **`pat-core`**: everything substantive. Rough data flow: `machine` (TOML defs, product-of-exponentials axes at home) → `kinematics` (FK, analytic IK enumerating all branches and wraps) → strategies (`adaptive`, `rough`, `orient`/`plan::auto_rough` for 3+2, `rotary` for 4-axis, `fiveaxis` for surface/swarf, `slot` for trochoidal), which emit CL → `post` (CL → G-code; LinuxCNC joint-space with G93, or Fanuc G43.4 TCP; arc fitting) → `sim` (replays G-code through `subs` (subroutine flattening), `gcode`/`interp` and `planner` (accel-aware cycle time)). Collision checks use `geom` (meshes, BVH, exact cylinder/sphere tests), `collision` (tool assemblies, scene bodies, machine components) and `stock` (voxel material removal and gouge detection). `raster` provides height-field drop-cutters used by roughing.
- **`session::Session`**: the JSON-in/JSON-out workspace shared by every front end. It holds the safety rules, which are enforced here and not by callers:
  - every generating call posts and replays its program, then stores `verified` plus a report with a remedy per issue kind;
  - `save_program` refuses unverified programs unless `force` is set;
  - file paths are confined to the workspace root.
- **`pat-mcp`**: a dependency-free MCP stdio server (hand-rolled JSON-RPC) that exposes `Session` methods as tools.
- **`pat-py`**: a PyO3 abi3 module (`pat`) exposing standalone functions plus `pat.Session`, with the same tools and rules as the MCP server.
- **`fusion/PatCAM`**: `pat_fusion/` has **no `adsk` imports** and is unit tested in CI. It handles tool JSON conversion, STL output, scene TOML, cm↔mm WCS conversion, preview polylines and the `Job` wrapper. `patcam_glue.py` is the only Fusion-API code, and it **has never been run inside Fusion**. Keep Fusion-independent logic in `pat_fusion` so it stays testable.

Tests in `crates/pat-core/tests/` load the example machines through `tests/common/mod.rs` (`include_str!` of `machines/*.toml`). Most strategy tests verify end to end: they generate, post, then re-simulate with collision and stock checks and assert zero gouges or collisions. New strategies should be verified the same way.

## Conventions

- Units are mm and degrees. Points and axes are in the work coordinate system (part zero). Machine axis conventions are documented in [crates/pat-core/src/machine.rs](crates/pat-core/src/machine.rs).
- Licensing rules ([docs/architecture.md](docs/architecture.md)): MIT/Apache code may be vendored with its notices. LGPL libraries (OpenCAMLib, OCCT) may only be used as separate runtime dependencies and never copied in. GPL CAM code is reference reading only; clean-room work must come from papers. Unlicensed code (e.g. OpenMill) must not be read for implementation detail.
- When adding a capability, update all front ends that expose it (CLI, `Session`/MCP tool schema, `pat-py`), plus [docs/agent.md](docs/agent.md) and the architecture doc's milestone and known-limits sections.
