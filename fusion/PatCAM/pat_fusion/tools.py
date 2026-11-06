"""Fusion tool-library JSON -> Pat tool definitions.

Fusion's tool JSON (``adsk.cam.Tool.toJson()`` or a ``.json`` tool library)
keeps cutter geometry under ``geometry`` with ISO-style keys:

    DC    cutting diameter       LCF   flute (cutting) length
    LB    body length (stick-out from the holder)
    RE    corner radius          SFDM  shaft diameter

plus ``holder.segments`` (height, lower-diameter, upper-diameter, listed
from the tool end up), ``post-process.number`` and ``unit``.
"""

INCH = 25.4

# Holder assumed when the tool has none, so collision checks still guard
# the spindle nose region.
DEFAULT_HOLDER = {"height": 40.0, "lower-diameter": 32.0, "upper-diameter": 40.0}


def _num(d, key, default=None):
    v = d.get(key, default)
    if isinstance(v, dict):  # some exports wrap values: {"value": 6, "unit": "mm"}
        v = v.get("value", default)
    return default if v is None else float(v)


def fusion_tool_to_pat(tool, gauge_length=None):
    """Convert one Fusion tool (dict) to a Pat tool definition.

    Returns ``(tool_def, notes)``: ``tool_def`` is a dict matching Pat's
    ``[[tools]]`` table, ``notes`` lists assumptions made.
    """
    notes = []
    unit = str(tool.get("unit", "millimeters")).lower()
    k = INCH if unit.startswith("inch") else 1.0
    g = tool.get("geometry", {})
    kind = str(tool.get("type", "flat end mill")).lower()

    dc = _num(g, "DC")
    if dc is None or dc <= 0:
        raise ValueError("tool has no cutting diameter (geometry.DC)")
    dc *= k
    lcf = (_num(g, "LCF") or dc * 2.0) * k
    lb = (_num(g, "LB") or lcf * 1.5) * k
    sfdm = (_num(g, "SFDM") or dc / k) * k

    if "ball" in kind:
        corner = dc / 2.0
    elif "bull" in kind or "radius" in kind:
        corner = min((_num(g, "RE") or 0.0) * k, dc / 2.0)
    elif "flat" in kind or "end mill" in kind:
        corner = 0.0
    else:
        corner = min((_num(g, "RE") or 0.0) * k, dc / 2.0)
        notes.append("tool type '%s' is treated as an end mill" % kind)

    segments = [{"kind": "cutter", "length": round(lcf, 4), "diameter": round(dc, 4)}]
    if corner > 0:
        segments[0]["corner_radius"] = round(corner, 4)
    shank_len = lb - lcf
    if shank_len > 1e-6:
        segments.append({"kind": "shank", "length": round(shank_len, 4), "diameter": round(sfdm, 4)})

    holder = (tool.get("holder") or {}).get("segments") or []
    if not holder:
        holder = [DEFAULT_HOLDER]
        notes.append("no holder in the tool definition; assumed a 40 mm tall Ø32-40 holder")
        hk = 1.0
    else:
        hk = k
    holder_height = 0.0
    for s in holder:
        h = _num(s, "height", 0.0) * hk
        lo = _num(s, "lower-diameter", 0.0) * hk
        hi = _num(s, "upper-diameter", lo / hk if hk else lo) * hk
        if h <= 0:
            continue
        holder_height += h
        if abs(lo - hi) < 1e-9:
            segments.append({"kind": "holder", "length": round(h, 4), "diameter": round(lo, 4)})
        else:
            segments.append({"kind": "holder", "length": round(h, 4), "diameter_bottom": round(lo, 4), "diameter_top": round(hi, 4)})

    pp = tool.get("post-process", {})
    number = int(pp.get("number", 1) or 1)
    if gauge_length is None:
        gauge_length = lb + holder_height
        notes.append("gauge length taken as stick-out + holder height = %.2f mm" % gauge_length)

    return (
        {
            "number": number,
            "name": str(tool.get("description", kind)),
            "gauge_length": round(float(gauge_length), 4),
            "segments": segments,
        },
        notes,
    )


TOOL_KINDS = ["flat end mill", "ball end mill", "bull nose end mill"]


def custom_tool(kind, number, diameter, corner_radius, flute_length, stickout, holder_diameter, holder_length, name=None):
    """A Pat tool from dimensions typed into the dialog (all mm).

    ``stickout`` is the length out of the holder, ``holder_length`` the
    holder's height; the gauge length is their sum.
    """
    if diameter <= 0:
        raise ValueError("tool diameter must be positive")
    if flute_length <= 0 or stickout < flute_length:
        raise ValueError("flute length must be positive and no longer than the stick-out")
    if holder_diameter <= 0 or holder_length <= 0:
        raise ValueError("holder diameter and length must be positive")
    fusion = {
        "type": kind,
        "unit": "millimeters",
        "description": name or "%g mm %s" % (diameter, kind),
        "geometry": {"DC": diameter, "RE": corner_radius, "LCF": flute_length, "LB": stickout, "SFDM": diameter},
        "holder": {"segments": [{"height": holder_length, "lower-diameter": holder_diameter, "upper-diameter": holder_diameter}]},
        "post-process": {"number": int(number)},
    }
    td, _ = fusion_tool_to_pat(fusion, gauge_length=stickout + holder_length)
    return td


def tool_kind(td):
    """'flat', 'ball' or 'bull' from a Pat tool definition."""
    c = td["segments"][0]
    r = c.get("corner_radius", 0.0)
    if r <= 0:
        return "flat"
    return "ball" if abs(r - c["diameter"] / 2.0) < 1e-6 else "bull"


def tool_label(td):
    """One-line description for a dropdown, e.g. 'T3  Ø6 ball, 15 flute, 80 gauge  (6mm ball)'."""
    c = td["segments"][0]
    kind = tool_kind(td)
    extra = " R%g" % c["corner_radius"] if kind == "bull" else ""
    return "T%d  Ø%g %s%s, %g flute, %g gauge  (%s)" % (
        td["number"], c["diameter"], kind, extra, c["length"], td["gauge_length"], td["name"])


def tool_summary(td):
    """Multi-line description of a tool assembly for the dialog."""
    lines = []
    for s in td["segments"]:
        if "diameter" in s:
            d = "Ø%g" % s["diameter"]
        else:
            d = "Ø%g→%g" % (s["diameter_bottom"], s["diameter_top"])
        r = " R%g" % s["corner_radius"] if s.get("corner_radius") else ""
        lines.append("%s %s%s × %g mm" % (s["kind"], d, r, s["length"]))
    lines.append("gauge length %g mm" % td["gauge_length"])
    return "\n".join(lines)
