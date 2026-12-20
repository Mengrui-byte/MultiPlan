"""Make a FreeCAD deck review macro using a finished run and its own IGS.

Usage: python cad_decks.py RUN_DIRECTORY
Open the resulting open_decks.FCMacro in a separate FreeCAD window.
"""
import json
from pathlib import Path
import sys

from cad_all import (_load, _polyline, _profile_layers, _property, _verify_fcstd,
                     WALL_COLORS, LAYERS, PROFILE_KINDS, _retained_role)

PLATE = (0.73, 0.83, 0.89)
WING = (0.98, 0.78, 0.46)
HULL = (0.01, 0.56, 0.33)
TRIM = (0.97, 0.38, 0.03)
INK = (0.08, 0.18, 0.26)
GOLD = (0.95, 0.52, 0.01)
BLUE = (0.03, 0.36, 0.79)
DECK_LINES = {
    "deck_longitudinal": ("02  甲板纵骨", (0.21, 0.34, 0.44), 1.3),
    "longitudinal_beam": ("03  纵向强梁", (0.08, 0.21, 0.42), 2.2),
    "transverse_station": ("04  横向肋位", (0.33, 0.45, 0.56), 1.2),
    "compartment_boundary": ("05  舱室交线", (0.53, 0.27, 0.51), 1.8),
    "transverse_reinforcement": ("06  横向补筋", (0.05, 0.44, 0.48), 2.3),
}
TRACES = {"UPPER_DECK": "上甲板梁拱", "DECK_1ST": "一甲板", "DECK_2ND": "二甲板",
          "TWEEN_DECK": "中间平台", "DECK_3RD": "三甲板", "DECK_4TH": "四甲板"}


def _feature(doc, groups, layer, label, shape, color, width, *, rid=None, plate=False):
    if layer not in groups:
        group = doc.addObject("App::DocumentObjectGroup", "ViewLayer")
        group.Label = layer
        groups[layer] = group
    obj = doc.addObject("Part::Feature", "Member" if rid else "Highlight")
    obj.Shape = shape
    obj.Label = label
    groups[layer].addObject(obj)
    if rid:
        _property(obj, "RegistryId", rid)
    view = obj.ViewObject
    view.LineWidth = float(width)
    if plate:
        view.ShapeColor = color
        view.LineColor = INK
        view.DisplayMode = "Flat Lines"
    else:
        view.LineColor = color
        if not rid:
            # Keep the annotation at the exact intersection. No geometric offset.
            from pivy import coin
            depth = coin.SoDepthBuffer()
            depth.getField("test").setValue(False)
            depth.getField("write").setValue(False)
            view.RootNode.insertChild(depth, 0)
    return obj


def _save(run, doc, stem, title, size=(1240, 1120)):
    import FreeCADGui as Gui
    doc.Label = title + "（12.17）"
    doc.recompute()
    Gui.updateGui()
    path = run / (doc.Label + ".FCStd")
    doc.saveAs(str(path))
    _verify_fcstd(path)
    info = dict(file=path.name, mapped=sum(hasattr(o, "RegistryId") for o in doc.Objects),
                objects=len(doc.Objects), archive_check="passed")
    image = run / (stem + ".png")
    try:
        Gui.getDocument(doc.Name).activeView().saveImage(str(image), *size, "Current")
        if image.exists() and image.stat().st_size > 0:
            info["preview"] = image.name
    except Exception as exc:
        info["capture_warning"] = str(exc)
    return info


def _overview(run, m, reg, panels):
    import FreeCADGui as Gui
    from engine_room.freecad_review import open_review

    doc = open_review(run / m["preview"], manifest_path=run / "manifest.json")
    objs = {o.RegistryId: o for o in doc.Objects if hasattr(o, "RegistryId")}
    if objs.keys() != reg.keys():
        raise ValueError("总览构件与清单不一致 " + str(sorted(objs.keys() ^ reg.keys())[:6]))
    changes = {e["line_id"]: name for p in panels.values() for name in ("added", "extended")
               for e in p.get(name, ())}
    for rid, obj in objs.items():
        rec = reg[rid]
        av = obj.ViewObject
        if rec["kind"] == "deck_panel" and rec["attributes"].get("z_end_mm") is None:
            wing = rid.startswith("UPPER_DECK-C") and obj.Shape.BoundBox.ZLength > .1
            av.ShapeColor = WING if wing else PLATE
            av.LineColor = INK
        elif rec["kind"] == "longitudinal_bulkhead":
            av.ShapeColor = WALL_COLORS.get(int(rec["attributes"]["y_mm"]), PLATE)
        elif rec["kind"] in PROFILE_KINDS:
            role = changes.get(rid, _retained_role(rid, rec))
            _, av.LineColor, av.LineWidth = LAYERS[role]
    doc.recompute()
    view = Gui.getDocument(doc.Name).activeView()
    view.viewIsometric()
    view.fitAll()
    stats = _save(run, doc, "overview_decks", "七层总览 · 甲板与布筋", (1560, 1000))
    return stats, objs


def _plan(run, pid, name, m, reg, objs):
    import FreeCAD as App
    import FreeCADGui as Gui
    import Part

    doc = App.newDocument("Plan_" + pid)
    layers = {}
    report = m.get("deck_boundary_trim", {}).get(pid, {})
    fr = report.get("fr_boundary") or {}
    active = fr.get("active_x_mm")
    # Only mark a template if it actually survived the FR operation.
    cropped = (active and report.get("status") == "applied" and fr.get("face_count")
               and not fr.get("template_skip_reason"))
    end = active[1] if cropped else None
    roof = pid == "UPPER_DECK"
    keys = sorted(k for k, r in reg.items() if r["kind"] == "deck_panel" and
                  r["attributes"].get("owner_id") == pid)
    if not keys:
        raise KeyError(pid)
    if roof:
        name += " · 梁拱俯视"
    elif cropped:
        name += " · " + fr["stations"][1] + " 分界"
    contours = [[], []]
    plates = []
    for rid in keys:
        shape = objs[rid].Shape.copy()
        b = shape.BoundBox
        sloping = roof and b.ZLength > .1
        desc = f"{rid}   Y {b.YMin:.0f} ~ {b.YMax:.0f}   Z {b.ZMin:.1f} ~ {b.ZMax:.1f}"
        _feature(doc, layers, "01  实际板面", desc, shape, WING if sloping else PLATE, 2.0,
                 rid=rid, plate=True)
        plates.append(dict(id=rid, area_mm2=shape.Area, y_mm=[b.YMin, b.YMax],
                           z_mm=[b.ZMin, b.ZMax], holes=len(shape.Wires)-len(shape.Faces)))
        if end is not None:
            for face in shape.Faces:
                for edge in face.OuterWire.Edges:
                    box = edge.BoundBox
                    if box.XLength < .01 and abs(box.XMin-report["baseline_x_mm"]) < .02:
                        continue
                    # The transverse step on the last station belongs to the template.
                    after = box.XMin >= end-.05 and box.XMax > end+.05
                    if not after and box.XMax > end+.05:
                        continue  # do not recolor a curve spanning both regions
                    contours[int(after)].append(edge.copy())
    for rid, rec in reg.items():
        kind, attrs = rec["kind"], rec["attributes"]
        if kind not in DECK_LINES or attrs.get("owner_id") != pid:
            continue
        layer, color, width = DECK_LINES[kind]
        shape = objs[rid].Shape.copy()
        box = shape.BoundBox
        if (end is not None and kind == "transverse_station"
                and abs(box.XMin-end) < .1 and abs(box.XMax-end) < .1):
            layer, color, width = "07  " + fr["stations"][1] + " 实际肋位线", (0.78, .26, .04), 3.4
        _feature(doc, layers, layer, rid, shape, color, width, rid=rid)
    for edges, text, color in zip(contours, ("橙色  模板段外缘", "绿色  贴壳段外缘"), (TRIM, HULL)):
        if edges:
            _feature(doc, layers, "08  外轮廓高亮", text, Part.makeCompound(edges), color, 5.)
    doc.recompute()
    view = Gui.getDocument(doc.Name).activeView()
    view.setCameraType("Orthographic")
    view.viewTop()
    view.fitAll()
    info = _save(run, doc, pid, name)
    info.update(plates=plates, fr_boundary=fr, outer_edges=[len(c) for c in contours])
    return info


def _fr75(run, panel, reg, objs):
    import FreeCAD as App
    import FreeCADGui as Gui

    doc = App.newDocument("DeckSectionFR75")
    key = panel["id"]
    groups = {}
    wall = objs[key].Shape.copy()
    _feature(doc, groups, "01  横舱壁", key, wall, (.84, .89, .93), 2., rid=key, plate=True)
    for rid, (role, _) in _profile_layers(panel, reg).items():
        _, color, width = LAYERS[role]
        layer = ("03  实际补筋" if role in ("added", "extended") else "02  保留筋")
        _feature(doc, groups, layer, rid, objs[rid].Shape.copy(), color, width, rid=rid)
    traces = []
    low = None
    for ref in panel["references"]:
        if ref.get("kind") != "deck":
            continue
        # The solver splits traces at plate seams and openings. Draw those
        # individual segments, never an inferred chord across an empty interval.
        ids = ref.get("source_ids", [])
        src = next((name for name in TRACES if any(s == name or s.startswith(name+"-") for s in ids)), None)
        if src is None:
            continue
        pts = ref.get("points_mm") or ref["endpoints_mm"]
        if src == "DECK_3RD":
            low = min(p[2] for p in pts)
        shape = _polyline(pts)
        label = f"{TRACES[src]}   Y {pts[0][1]:.1f} ~ {pts[-1][1]:.1f}"
        roof = src == "UPPER_DECK"
        layer = "04  金色  梁拱实交线" if roof else "05  蓝色  甲板实交线"
        obj = _feature(doc, groups, layer, label, shape, GOLD if roof else BLUE, 5.5 if roof else 3.8)
        _property(obj, "Sources", ", ".join(ids))
        traces.append(dict(id=src, source_ids=ids, points_mm=pts))
    doc.recompute()
    view = Gui.getDocument(doc.Name).activeView()
    view.setCameraType("Orthographic")
    view.viewLeft()
    view.fitAll()
    Gui.updateGui()
    bounds = wall.BoundBox
    camera = view.getCameraNode()
    width, height = view.getSize()
    aspect = min(1.62, width/max(1, height))
    bottom = low if low is not None else bounds.ZMax-17000.
    span = max(bounds.ZMax-bottom+3200., 11500./max(.5, aspect))
    center = bounds.YMin + min(11800., span*aspect*.41)
    camera.position.setValue(float(camera.position.getValue()[0]), float(center),
                             float((bounds.ZMax+bottom)/2))
    camera.height.setValue(float(span))
    info = _save(run, doc, "FR75_decks", "FR75 · 梁拱与甲板交线", (1560, 1000))
    info.update(traces=traces, center_y_mm=center, height_mm=span)
    return info


def show(run):
    import FreeCAD as App
    import FreeCADGui as Gui
    m, reg, panels = _load(run)
    overview, objs = _overview(run, m, reg, panels)
    docs = [overview]
    for pid, title in (("DECK_4TH", "四甲板"), ("DECK_3RD", "三甲板"), ("UPPER_DECK", "上甲板")):
        if any(r["kind"] == "deck_panel" and r["attributes"].get("owner_id") == pid
               for r in reg.values()):
            docs.append(_plan(run, pid, title, m, reg, objs))
    if "WT-FR75" in panels:
        docs.append(_fr75(run, panels["WT-FR75"], reg, objs))
    Gui.updateGui()
    result = dict(opened=True, active=App.ActiveDocument.Label, documents=docs)
    (run / "decks_opened.json").write_text(json.dumps(result, ensure_ascii=False, indent=2),
                                           encoding="utf-8")


def make_macro(run):
    run = Path(run).resolve(strict=True)
    package = Path(__file__).resolve().parent
    _load(run)
    target = run / "open_decks.FCMacro"
    target.write_text(
        "import sys, traceback\n"
        "from pathlib import Path\n"
        f"sys.path.insert(0, {ascii(str(package))})\n"
        f"run = Path({ascii(str(run))})\n"
        "try:\n"
        "    from cad_decks import show\n"
        "    show(run)\n"
        "except Exception:\n"
        "    (run / 'decks_error.txt').write_text(traceback.format_exc(), encoding='utf-8')\n"
        "    raise\n",
        encoding="ascii")
    return target


if __name__ == "__main__":
    print(make_macro(*sys.argv[1:]))
