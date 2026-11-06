"""Everything in the add-in that talks to the Fusion API.

Commands (Manufacture workspace):

- **Pat: Generate & Verify**: export the chosen CAM setup and run a Pat
  strategy. The result is shown with its verification report and previewed
  in the canvas, and G-code can be saved.
- **Pat: Check G-code**: simulate an existing NC file against the machine
  and the setup (collisions, gouges, limits, singularities).
- **Pat: Clear Preview**: remove Pat's custom graphics.

This module is kept thin: it pulls plain data out of Fusion and hands it to
``pat_fusion``, which is tested outside Fusion. API calls that vary between
Fusion versions are wrapped defensively, and failures are reported to the
user rather than ignored.
"""

import json
import os
import shutil
import traceback

import adsk.cam
import adsk.core
import adsk.fusion

from pat_fusion import geometry, scene, stl, tools
from pat_fusion.engine import Job, PatError, verification_text

HERE = os.path.dirname(os.path.abspath(__file__))
SETTINGS = os.path.join(os.path.expanduser("~"), ".pat_fusion.json")
GRAPHICS_ID = "PatPreview"

CMD_GENERATE = "PatGenerateCmd"
CMD_CHECK = "PatCheckCmd"
CMD_CLEAR = "PatClearCmd"
PANEL_CANDIDATES = ["CAMScriptsAddinsPanel", "SolidScriptsAddinsPanel"]

STRATEGIES = [
    ("Adaptive rough (fixed axis)", "rough"),
    ("Adaptive rough (automatic 3+2)", "rough-auto"),
    ("Rotary rough (4th axis)", "rotary-rough"),
    ("Rotary finish (4th axis)", "rotary-finish"),
    ("5-axis surface finish (normal + lead)", "surface"),
]

_handlers = []  # keep event handlers alive
_last = {}  # last job and program, for saving
_dlg = {}  # Generate dialog state: library sources and the tools listed
CUSTOM_TOOL = "Custom tool (enter dimensions below)"


def app():
    return adsk.core.Application.get()


def ui():
    return app().userInterface


def load_settings():
    try:
        with open(SETTINGS, "r", encoding="utf-8") as f:
            return json.load(f)
    except Exception:
        return {}


def save_settings(d):
    try:
        with open(SETTINGS, "w", encoding="utf-8") as f:
            json.dump(d, f, indent=1)
    except Exception:
        pass


def bundled_machines():
    folder = os.path.join(HERE, "resources", "machines")
    if not os.path.isdir(folder):
        return []
    return sorted(os.path.join(folder, f) for f in os.listdir(folder) if f.endswith(".toml"))


# ------------------------------------------------------------------ export


def cam_product():
    doc = app().activeDocument
    cam = adsk.cam.CAM.cast(doc.products.itemByProductType("CAMProductType")) if doc else None
    if not cam:
        raise PatError("Open a design with a Manufacture setup first.")
    return cam


def wcs_matrix(setup):
    """The setup's work coordinate system as a 16-element list (cm)."""
    try:
        m = setup.workCoordinateSystem
        if m:
            return list(m.asArray())
    except Exception:
        pass
    return list(geometry.IDENTITY)


def bodies_of(entity):
    """BRep bodies of a model entry (body, occurrence or component)."""
    body = adsk.fusion.BRepBody.cast(entity)
    if body:
        return [body]
    occ = adsk.fusion.Occurrence.cast(entity)
    if occ:
        out = list(occ.bRepBodies)
        for child in occ.childOccurrences:
            out += bodies_of(child)
        return out
    comp = adsk.fusion.Component.cast(entity)
    if comp:
        return list(comp.bRepBodies)
    return []


def body_to_stl(body, m, path):
    calc = body.meshManager.createMeshCalculator()
    calc.setQuality(adsk.fusion.TriangleMeshQualityOptions.HighQualityTriangleMesh)
    mesh = calc.calculate()
    verts, tris = geometry.mesh_to_wcs(m, list(mesh.nodeCoordinatesAsDouble), list(mesh.nodeIndices))
    stl.write_binary_stl(path, verts, tris, body.name)
    return verts


def convert_tools(fusion_tools, where=""):
    """Pat definitions (with notes) for Fusion Tool objects, skipping duplicates."""
    out, notes, seen = [], [], set()
    for t in fusion_tools:
        try:
            data = json.loads(t.toJson())
            td, n = tools.fusion_tool_to_pat(data)
        except Exception as e:
            notes.append("%s: skipped a tool (%s)" % (where or "library", e))
            continue
        key = json.dumps(td, sort_keys=True)
        if key in seen:
            continue
        seen.add(key)
        out.append((td, n))
    return out, notes


def setup_tools(setup):
    """Pat tool definitions for every tool used in the setup's operations."""
    ops = []
    for op in setup.allOperations:
        try:
            ops.append(op.tool)
        except Exception:
            pass
    pairs, notes = convert_tools(ops, setup.name)
    out, seen = [], set()
    for td, n in pairs:
        if td["number"] not in seen:
            seen.add(td["number"])
            out.append(td)
            notes += ["T%d: %s" % (td["number"], x) for x in n]
    return out, notes


def library_sources(cam):
    """(label, key) for every tool library the dialog can browse.

    ``key`` is "setup", "document" or an ``adsk.core.URL`` of a library.
    Locations that fail (offline, older Fusion) are skipped.
    """
    out = [("Tools used in the setup", "setup")]
    try:
        if cam.documentToolLibrary is not None:
            out.append(("Document tool library", "document"))
    except Exception:
        pass
    try:
        libs = adsk.cam.CAMManager.get().libraryManager.toolLibraries
    except Exception:
        return out
    L = adsk.cam.LibraryLocations
    for attr, tag in [("LocalLibraryLocation", "Local"), ("CloudLibraryLocation", "Cloud"),
                      ("NetworkLibraryLocation", "Network"), ("Fusion360LibraryLocation", "Fusion samples")]:
        loc = getattr(L, attr, None)
        if loc is None:
            continue
        try:
            stack, depth = [(libs.urlByLocation(loc), 0)], 0
            while stack:
                url, depth = stack.pop(0)
                for a in libs.childAssetURLs(url):
                    out.append(("%s: %s" % (tag, a.leafName), a))
                if depth < 2:
                    stack += [(f, depth + 1) for f in libs.childFolderURLs(url)]
        except Exception:
            continue
    return out


def library_tools(cam, setup, key):
    """[(pat_def, notes)] for one library source."""
    if key == "setup":
        ops = []
        for op in setup.allOperations:
            try:
                ops.append(op.tool)
            except Exception:
                pass
        return convert_tools(ops, setup.name)[0]
    if key == "document":
        lib = cam.documentToolLibrary
    else:
        lib = adsk.cam.CAMManager.get().libraryManager.toolLibraries.toolLibraryAtURL(key)
    return convert_tools([lib.item(i) for i in range(lib.count)])[0]


def export_job(setup, machine_path, part_bodies, stock_bodies, fixture_bodies, stock_offset_mm, folder, tool_defs=None):
    """Write machine, STL bodies and scene for a setup; returns (Job, notes, wcs).

    ``part_bodies`` empty means the setup's Model; ``tool_defs`` None means
    the tools used by the setup's operations.
    """
    m = wcs_matrix(setup)
    job = Job(folder)
    job.write_machine(machine_path)
    bodies, lo, hi = [], [1e18] * 3, [-1e18] * 3
    parts = list(part_bodies) or [b for entity in setup.models for b in bodies_of(entity)]
    for k, b in enumerate(parts, 1):
        name = "part_%d.stl" % k
        for v in body_to_stl(b, m, job.path(name)):
            lo = [min(a, c) for a, c in zip(lo, v)]
            hi = [max(a, c) for a, c in zip(hi, v)]
        bodies.append({"name": b.name or name, "role": "part", "stl": name})
    if not bodies:
        raise PatError("No part to machine: select Part bodies in the dialog, or set the setup's Model.")
    if stock_bodies:
        for i, b in enumerate(stock_bodies):
            name = "stock_%d.stl" % (i + 1)
            body_to_stl(b, m, job.path(name))
            bodies.append({"name": b.name or name, "role": "stock", "stl": name})
    else:
        o = stock_offset_mm
        bodies.append({"name": "stock box", "role": "stock", "box": ([lo[0] - o, lo[1] - o, lo[2]], [hi[0] + o, hi[1] + o, hi[2] + o])})
    for i, b in enumerate(fixture_bodies):
        name = "fixture_%d.stl" % (i + 1)
        body_to_stl(b, m, job.path(name))
        bodies.append({"name": b.name or name, "role": "fixture", "stl": name})
    notes = []
    if tool_defs is None:
        tool_defs, notes = setup_tools(setup)
    if not tool_defs:
        raise PatError("No tools found: the setup's operations use no tools.")
    job.write_scene(scene.scene_toml(tool_defs, bodies))
    job.load()
    return job, notes, m


# ----------------------------------------------------------------- preview


def clear_preview():
    design = adsk.fusion.Design.cast(app().activeProduct) or adsk.fusion.Design.cast(
        app().activeDocument.products.itemByProductType("DesignProductType")
    )
    if not design:
        return
    groups = design.rootComponent.customGraphicsGroups
    for i in range(groups.count - 1, -1, -1):
        g = groups.item(i)
        if g.id == GRAPHICS_ID:
            g.deleteMe()
    app().activeViewport.refresh()


def draw_preview(moves, m):
    design = adsk.fusion.Design.cast(app().activeDocument.products.itemByProductType("DesignProductType"))
    if not design:
        return
    clear_preview()
    group = design.rootComponent.customGraphicsGroups.add()
    group.id = GRAPHICS_ID
    colors = {"feed": (30, 110, 230), "rapid": (230, 60, 40), "axis": (40, 170, 90)}
    for kind, coords in geometry.preview_polylines(moves, m, axis_every=25):
        cg = adsk.fusion.CustomGraphicsCoordinates.create(coords)
        lines = group.addLines(cg, [], kind != "axis")
        r, g, b = colors[kind]
        lines.color = adsk.fusion.CustomGraphicsSolidColorEffect.create(adsk.core.Color.create(r, g, b, 255))
        lines.weight = 1.0 if kind == "feed" else 0.5
    app().activeViewport.refresh()


# ------------------------------------------------------------------ commands


def pick_file(title, filt, save=False, initial=None):
    dlg = ui().createFileDialog()
    dlg.title = title
    dlg.filter = filt
    if initial:
        dlg.initialFilename = initial
    res = dlg.showSave() if save else dlg.showOpen()
    return dlg.filename if res == adsk.core.DialogResults.DialogOK else None


def job_folder(setup_name):
    root = load_settings().get("job_root") or os.path.join(os.path.expanduser("~"), "Documents", "Pat Jobs")
    doc = app().activeDocument.name if app().activeDocument else "design"
    safe = "".join(c if c.isalnum() or c in "-_ " else "_" for c in "%s - %s" % (doc, setup_name))
    return os.path.join(root, safe)


def offer_save(job, result):
    pid = result.get("program_id")
    if pid is None:
        return
    force = False
    if not result.get("verified"):
        r = ui().messageBox(
            "This program FAILED verification:\n\n%s\n\nSave it anyway? Only do this if you have checked "
            "the issues and accept the risk." % verification_text(result),
            "Pat: unverified program",
            adsk.core.MessageBoxButtonTypes.YesNoButtonType,
            adsk.core.MessageBoxIconTypes.WarningIconType,
        )
        if r != adsk.core.DialogResults.DialogYes:
            return
        force = True
    target = pick_file("Save G-code", "NC files (*.nc);;All files (*.*)", save=True, initial="pat_%d.nc" % pid)
    if not target:
        return
    saved = job.call("save_program", id=pid, path="program_%d.nc" % pid, force=force)
    shutil.copyfile(saved["written"], target)
    ui().messageBox("Wrote %s (%d blocks, %s)." % (target, saved["blocks"], saved["note"]), "Pat")


class GenerateCreated(adsk.core.CommandCreatedEventHandler):
    def notify(self, args):
        try:
            cmd = args.command
            inputs = cmd.commandInputs
            settings = load_settings()
            cam = cam_product()
            dd = inputs.addDropDownCommandInput("setup", "Setup", adsk.core.DropDownStyles.TextListDropDownStyle)
            for i in range(cam.setups.count):
                dd.listItems.add(cam.setups.item(i).name, i == 0)
            mdd = inputs.addDropDownCommandInput("machine", "Machine", adsk.core.DropDownStyles.TextListDropDownStyle)
            last = settings.get("machine")
            choices = bundled_machines()
            if last and last not in choices:
                choices.insert(0, last)
            for p in choices:
                mdd.listItems.add(os.path.basename(p), p == last or (not last and p == choices[0]))
            mdd.listItems.add("Browse...", not choices)
            sdd = inputs.addDropDownCommandInput("strategy", "Strategy", adsk.core.DropDownStyles.TextListDropDownStyle)
            for i, (label, _) in enumerate(STRATEGIES):
                sdd.listItems.add(label, i == 0)
            pt = inputs.addSelectionInput("part", "Part bodies", "Bodies to machine (empty: the setup's Model)")
            pt.addSelectionFilter("Bodies")
            pt.setSelectionLimits(0, 0)
            add_tool_inputs(inputs, cam, settings)
            st = inputs.addSelectionInput("stock", "Stock bodies", "Optional: bodies to use as stock")
            st.addSelectionFilter("Bodies")
            st.setSelectionLimits(0, 0)
            fx = inputs.addSelectionInput("fixtures", "Fixtures", "Optional: vises, clamps, plates")
            fx.addSelectionFilter("Bodies")
            fx.setSelectionLimits(0, 0)
            mm = lambda v: adsk.core.ValueInput.createByReal(v / 10.0)  # noqa: E731 (cm internally)
            inputs.addValueInput("stock_offset", "Stock box offset", "mm", mm(2.0))
            inputs.addValueInput("stepdown", "Stepdown", "mm", mm(2.0))
            inputs.addValueInput("stepover", "Stepover / pitch", "mm", mm(1.0))
            inputs.addValueInput("leave", "Stock to leave", "mm", mm(0.3))
            inputs.addValueInput("resolution", "Resolution", "mm", mm(0.5))
            inputs.addValueInput("lead", "Lead angle (5-axis)", "deg", adsk.core.ValueInput.createByString("10 deg"))
            on_exec = GenerateExecute()
            cmd.execute.add(on_exec)
            _handlers.append(on_exec)
            on_change = GenerateChanged()
            cmd.inputChanged.add(on_change)
            _handlers.append(on_change)
        except Exception:
            ui().messageBox(traceback.format_exc(), "Pat")


def add_tool_inputs(inputs, cam, settings):
    """Tool library and tool dropdowns, the chosen tool's details, custom fields."""
    _dlg["sources"] = library_sources(cam)
    lib = inputs.addDropDownCommandInput("library", "Tool library", adsk.core.DropDownStyles.TextListDropDownStyle)
    for i, (label, _) in enumerate(_dlg["sources"]):
        lib.listItems.add(label, i == 0)
    inputs.addDropDownCommandInput("tool", "Tool", adsk.core.DropDownStyles.TextListDropDownStyle)
    inputs.addTextBoxCommandInput("tool_info", "Tool details", "", 6, True)

    c = settings.get("custom_tool", {})
    g = inputs.addGroupCommandInput("custom", "Custom tool")
    ch = g.children
    kd = ch.addDropDownCommandInput("c_kind", "Type", adsk.core.DropDownStyles.TextListDropDownStyle)
    for k in tools.TOOL_KINDS:
        kd.listItems.add(k, k == c.get("kind", tools.TOOL_KINDS[0]))
    ch.addIntegerSpinnerCommandInput("c_number", "Tool number", 1, 999, 1, int(c.get("number", 1)))

    def mm(key, default):
        return adsk.core.ValueInput.createByReal(float(c.get(key, default)) / 10.0)  # cm internally

    ch.addValueInput("c_diameter", "Diameter", "mm", mm("diameter", 6.0))
    ch.addValueInput("c_corner", "Corner radius (bull nose)", "mm", mm("corner", 0.5))
    ch.addValueInput("c_flute", "Flute length", "mm", mm("flute", 15.0))
    ch.addValueInput("c_stickout", "Stick-out from holder", "mm", mm("stickout", 30.0))
    ch.addValueInput("c_holder_d", "Holder diameter", "mm", mm("holder_d", 32.0))
    ch.addValueInput("c_holder_l", "Holder length", "mm", mm("holder_l", 40.0))
    fill_tools(inputs, cam, settings.get("tool_label"))


def fill_tools(inputs, cam, prefer=None):
    """List the selected library's tools (plus the custom option)."""
    dd = inputs.itemById("tool")
    key = _dlg["sources"][inputs.itemById("library").selectedItem.index][1]
    setup = cam.setups.item(inputs.itemById("setup").selectedItem.index) if cam.setups.count else None
    err = None
    try:
        found = library_tools(cam, setup, key) if (setup or key != "setup") else []
    except Exception as e:
        found, err = [], str(e)
    _dlg["tools"] = [td for td, _ in found]
    dd.listItems.clear()
    labels = [tools.tool_label(td) for td in _dlg["tools"]]
    pick = labels.index(prefer) if prefer in labels else 0
    for i, label in enumerate(labels):
        dd.listItems.add(label, i == pick)
    dd.listItems.add(CUSTOM_TOOL, not labels or prefer == CUSTOM_TOOL)
    show_tool(inputs, err)


def show_tool(inputs, err=None):
    custom = inputs.itemById("tool").selectedItem.name == CUSTOM_TOOL
    inputs.itemById("custom").isVisible = custom
    info = inputs.itemById("tool_info")
    if err:
        info.text = "Could not read this library: " + err
    elif custom:
        info.text = "Enter the tool's dimensions under Custom tool. Stick-out is measured from the holder face."
    else:
        info.text = tools.tool_summary(_dlg["tools"][inputs.itemById("tool").selectedItem.index])


def custom_values(inputs):
    def v(i):
        return inputs.itemById(i).value * 10.0  # cm -> mm

    return {
        "kind": inputs.itemById("c_kind").selectedItem.name, "number": inputs.itemById("c_number").value,
        "diameter": v("c_diameter"), "corner": v("c_corner"), "flute": v("c_flute"),
        "stickout": v("c_stickout"), "holder_d": v("c_holder_d"), "holder_l": v("c_holder_l"),
    }


def chosen_tool(inputs):
    """The Pat tool definition picked in the dialog."""
    item = inputs.itemById("tool").selectedItem
    if item.name != CUSTOM_TOOL:
        return _dlg["tools"][item.index]
    c = custom_values(inputs)
    try:
        return tools.custom_tool(c["kind"], c["number"], c["diameter"], c["corner"], c["flute"],
                                 c["stickout"], c["holder_d"], c["holder_l"])
    except ValueError as e:
        raise PatError("Custom tool: %s." % e)


class GenerateChanged(adsk.core.InputChangedEventHandler):
    def notify(self, args):
        try:
            changed = args.input.id
            inputs = args.input.parentCommand.commandInputs  # args.inputs is only the changed input's group
            from_setup = _dlg["sources"][inputs.itemById("library").selectedItem.index][1] == "setup"
            if changed == "library" or (changed == "setup" and from_setup):
                fill_tools(inputs, cam_product())
            elif changed == "tool":
                show_tool(inputs)
        except Exception:
            ui().messageBox(traceback.format_exc(), "Pat")


class GenerateExecute(adsk.core.CommandEventHandler):
    def notify(self, args):
        try:
            inputs = args.command.commandInputs
            cam = cam_product()
            setup = cam.setups.item(inputs.itemById("setup").selectedItem.index)
            choice = inputs.itemById("machine").selectedItem.name
            machine = next((p for p in bundled_machines() + [load_settings().get("machine") or ""] if p and os.path.basename(p) == choice), None)
            if choice == "Browse..." or not machine:
                machine = pick_file("Pat machine file", "Pat machine (*.toml)")
                if not machine:
                    return
            strategy = STRATEGIES[inputs.itemById("strategy").selectedItem.index][1]
            tool_def = chosen_tool(inputs)
            tool = tool_def["number"]
            sel = lambda i: [inputs.itemById(i).selection(k).entity for k in range(inputs.itemById(i).selectionCount)]  # noqa: E731
            val = lambda i: inputs.itemById(i).value * 10.0  # noqa: E731 (cm -> mm)
            bodies = lambda i: [adsk.fusion.BRepBody.cast(e) for e in sel(i) if adsk.fusion.BRepBody.cast(e)]  # noqa: E731
            save_settings(dict(load_settings(), machine=machine, tool_label=inputs.itemById("tool").selectedItem.name,
                               custom_tool=custom_values(inputs)))

            job, notes, m = export_job(setup, machine, bodies("part"), bodies("stock"), bodies("fixtures"),
                                       val("stock_offset"), job_folder(setup.name), [tool_def])
            stepdown, stepover, leave, res = val("stepdown"), val("stepover"), val("leave"), val("resolution")
            if strategy == "rough":
                r = job.call("rough", tool=tool, params={"stepdown": stepdown, "stepover": stepover, "leave": leave, "resolution": res})
            elif strategy == "rough-auto":
                r = job.call("rough", tool=tool, auto=True, params={"stepdown": stepdown, "stepover": stepover, "leave": leave, "resolution": res})
            elif strategy in ("rotary-rough", "rotary-finish"):
                r = job.call("rotary", tool=tool, mode=strategy.split("-")[1], params={"stepdown": stepdown, "stepover": stepover, "leave": leave, "dx": res})
            else:
                lead = inputs.itemById("lead").value * 57.29577951308232  # rad -> deg
                r = job.call("surface_finish", tool=tool, params={
                    "stepover": stepover, "step": max(stepover, res), "leave": leave,
                    "axis": {"control": {"type": "normal", "lead_deg": lead, "tilt_deg": 0.0}},
                })
            prog = job.call("get_program", id=r["program_id"], gcode_lines=0, include_cl=True)
            draw_preview(prog.get("cl_moves", []), m)
            _last.update(job=job, result=r)
            text = verification_text(r)
            if notes:
                text += "\n\nNotes:\n" + "\n".join(notes[:8])
            ui().messageBox(text + "\n\nJob folder: " + job.folder, "Pat")
            offer_save(job, r)
        except PatError as e:
            ui().messageBox(str(e), "Pat")
        except Exception:
            ui().messageBox(traceback.format_exc(), "Pat")


class CheckCreated(adsk.core.CommandCreatedEventHandler):
    def notify(self, args):
        try:
            on_exec = CheckExecute()
            args.command.execute.add(on_exec)
            _handlers.append(on_exec)
            inputs = args.command.commandInputs
            cam = cam_product()
            dd = inputs.addDropDownCommandInput("setup", "Setup (for collision checks)", adsk.core.DropDownStyles.TextListDropDownStyle)
            for i in range(cam.setups.count):
                dd.listItems.add(cam.setups.item(i).name, i == 0)
            inputs.addBoolValueInput("stock", "Simulate stock removal", True, "", True)
        except Exception:
            ui().messageBox(traceback.format_exc(), "Pat")


class CheckExecute(adsk.core.CommandEventHandler):
    def notify(self, args):
        try:
            inputs = args.command.commandInputs
            nc = pick_file("G-code to check", "NC files (*.nc *.ngc *.tap *.gcode);;All files (*.*)")
            if not nc:
                return
            machine = load_settings().get("machine") or pick_file("Pat machine file", "Pat machine (*.toml)")
            if not machine:
                return
            setup = cam_product().setups.item(inputs.itemById("setup").selectedItem.index)
            job, _, _ = export_job(setup, machine, [], [], [], 2.0, job_folder(setup.name))
            local = job.path("checked.nc")
            shutil.copyfile(nc, local)
            v = job.call("check_gcode", path="checked.nc", simulate_stock=inputs.itemById("stock").value)
            ui().messageBox(verification_text(v), "Pat: %s" % os.path.basename(nc))
        except PatError as e:
            ui().messageBox(str(e), "Pat")
        except Exception:
            ui().messageBox(traceback.format_exc(), "Pat")


class ClearCreated(adsk.core.CommandCreatedEventHandler):
    def notify(self, args):
        try:
            clear_preview()
        except Exception:
            ui().messageBox(traceback.format_exc(), "Pat")


def _panel():
    ws = ui().workspaces.itemById("CAMEnvironment")
    if not ws:
        return None
    for pid in PANEL_CANDIDATES:
        p = ws.toolbarPanels.itemById(pid)
        if p:
            return p
    return ws.toolbarPanels.itemById("PatPanel") or ws.toolbarPanels.add("PatPanel", "PAT")


def start():
    defs = ui().commandDefinitions
    panel = _panel()
    for cid, name, tip, created in [
        (CMD_GENERATE, "Pat: Generate & Verify", "Generate a verified toolpath with Pat for a setup", GenerateCreated),
        (CMD_CHECK, "Pat: Check G-code", "Simulate an NC program against the machine and setup", CheckCreated),
        (CMD_CLEAR, "Pat: Clear Preview", "Remove Pat toolpath previews", ClearCreated),
    ]:
        d = defs.itemById(cid) or defs.addButtonDefinition(cid, name, tip)
        handler = created()
        d.commandCreated.add(handler)
        _handlers.append(handler)
        if panel and not panel.controls.itemById(cid):
            panel.controls.addCommand(d)


def stop():
    panel = _panel()
    for cid in (CMD_GENERATE, CMD_CHECK, CMD_CLEAR):
        if panel:
            c = panel.controls.itemById(cid)
            if c:
                c.deleteMe()
        d = ui().commandDefinitions.itemById(cid)
        if d:
            d.deleteMe()
    try:
        clear_preview()
    except Exception:
        pass
    _handlers.clear()
