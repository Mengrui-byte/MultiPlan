"""Build the FreeCAD review macro for one completed cambered deck export.

Use a regular Python interpreter to run cad_all.py RUN_DIRECTORY. Open the
resulting open_all_spacing.FCMacro with the desktop FreeCAD application.
"""

import json
from pathlib import Path
import sys
from xml.etree import ElementTree
from zipfile import ZipFile


# Draw history on separate layers. Only registry objects may enter the overview.
LAYERS = {
    "plate": ("01 浅灰  板面", (0.84, 0.89, 0.93), 1.8),
    "applied": ("02 浅黄  调整前过密", (1.00, 0.86, 0.41), 1.1),
    "remaining": ("03 橙色  复查待核板格", (1.00, 0.55, 0.19), 1.4),
    "kept": ("04 深灰  保留筋", (0.13, 0.19, 0.25), 1.8),
    "refs": ("05 蓝色  结构交线", (0.025, 0.36, 0.77), 2.4),
    "removed": ("06 红虚线  已删原筋", (0.86, 0.04, 0.16), 4.5),
    "added": ("07 绿色  最终补筋", (0.00, 0.54, 0.29), 4.6),
    "extended": ("08 紫色  接长原筋", (0.48, 0.18, 0.76), 4.5),
    "previous_removed": ("09 灰紫虚线  旧补筋缩减", (0.50, 0.42, 0.62), 3.2),
    "rejected": ("10 品红虚线  复检未采用", (0.85, 0.04, 0.69), 3.8),
    "main": ("11 深蓝  主筋和强框筋", (0.025, 0.21, 0.46), 2.8),
    "example": ("12 青色  截图选中筋保留段", (0.01, 0.76, 0.86), 4.2),
    "guide": ("13 灰蓝  横向肋位定位线", (0.30, 0.42, 0.54), 1.5),
    "camber": ("14 金色  上甲板实交线", (0.93, 0.53, 0.015), 5.5),
    "edge_fill": ("15 亮绿  一二甲板外侧补筋", (0.00, 0.68, 0.22), 6.0),
}
SAMPLE = "WT-FR46-Y_ORDINARY_Z-Y-17010-S01"
HISTORY = {"removed", "previous_removed", "rejected"}
AREAS = {"plate", "remaining", "applied"}
PROFILE_KINDS = {
    "deck_longitudinal", "transverse_reinforcement", "transverse_station",
    "longitudinal_beam", "compartment_stiffener", "watertight_bulkhead_stiffener",
    "longitudinal_bulkhead_stiffener",
}
WALL_COLORS = {7770: (0.10, 0.75, 0.79), -7770: (0.25, 0.55, 0.93),
               23100: (0.98, 0.59, 0.15), -23100: (0.95, 0.37, 0.23)}
ROOF_COLORS = ((0.94, 0.67, 0.25), (0.73, 0.85, 0.93), (0.94, 0.67, 0.25))


def _roof(key, rec):
    if rec["kind"] != "deck_panel":
        return False
    return rec["attributes"].get("owner_id") == "UPPER_DECK" or key.startswith("UPPER_DECK")


def _load(run):
    manifest = json.loads((run / "manifest.json").read_text(encoding="utf-8"))
    if manifest["status"] not in {"complete", "preview_with_warnings"}:
        raise RuntimeError(f"当前导出状态为 {manifest['status']}，请检查清单。")
    if not (run / manifest["preview"]).is_file():
        raise FileNotFoundError(run / manifest["preview"])
    registry = {r["id"]: r for r in manifest["component_registry"]}
    if len(registry) != len(manifest["component_registry"]):
        raise ValueError("构件编号重复。")
    panels = {p["id"]: p for p in manifest["panel_spacing"]["panels"]}
    return manifest, registry, panels


def _choose(panels):
    # Match the dry run's representative faces where possible. If a different
    # input set has been used, prefer a face that actually changed.
    def score(p):
        cuts = len(p.get("removed", ()))
        fills = len(p.get("added", ())) + len(p.get("extended", ()))
        return bool(cuts and fills), cuts + fills, len(p.get("rejected", ()))

    for stem, title, family, axes, preferred in [
        ("room_xz", "舱室纵面", "room", "XZ", "NO.4 VOID(P)-FACE-023"),
        ("room_yz", "舱室横面", "room", "ZY", "ENGINEROOM BELOW FLOOR-FACE-007"),
        ("room_xy", "舱室水平面", "room", "XY", "ENGINEROOM BELOW FLOOR-FACE-015-P01"),
        ("bottom", "双层底", "bottom", "XY", "DOUBLE_BOTTOM_Z2500-P05"),
        ("deck", "甲板", "deck", "XY", "DECK_3RD"),
    ]:
        candidates = [p for p in panels.values() if p["family"] == family
                      and set(p.get("axes") or "") == set(axes)]
        if not candidates:
            continue
        panel = panels.get(preferred)
        if not panel or set(panel.get("axes") or "") != set(axes) or not any(score(panel)):
            panel = max(candidates, key=score)
        if panel["id"] == "DECK_3RD":
            title = "三甲板"
        if family == "bottom":
            title += " " + panel["id"].rsplit("-", 1)[-1]
        yield stem, title, panel
    for y in (23100, -23100, 7770, -7770):
        key = f"LONG-BULKHEAD-Y{y:+d}"
        for ident in sorted(panels):
            if ident == key or ident.startswith(key + "-P"):
                # With a larger hull, one wall can consist of several panels.
                suffix = ident[len(key):]
                stem = f"Y{y}{suffix}".replace("-", "m")
                yield stem, f"纵舱壁 Y{y:+d}{suffix}", panels[ident]
    for station in ("FR93", "FR75", "FR46"):
        key = f"WT-{station}"
        if key in panels:
            yield station, f"{station} 横舱壁", panels[key]


def _retained_role(obj_id, record):
    attrs = record["attributes"]
    rule = (attrs.get("candidate") or {}).get("id", "")
    if obj_id == SAMPLE or obj_id.startswith(SAMPLE + "-"):
        return "example"
    if record["kind"] == "transverse_station":
        return "guide"
    if (record["kind"] == "longitudinal_beam"
            or attrs.get("stiffener_class") == "main"
            or rule.startswith(("Y_MAIN_", "X_FRAME_"))):
        return "main"
    return "kept"


def _profile_layers(panel, registry):
    host = panel["id"]
    if host not in registry:
        raise ValueError(f"找不到板面 {host}。")
    profiles = {key: (_retained_role(key, r), None) for key, r in registry.items()
                if r["kind"] in PROFILE_KINDS and r["attributes"].get("host_face_id") == host}
    for role in ("added", "extended"):
        for entry in panel.get(role, ()):
            key = entry["line_id"]
            if key not in profiles:
                raise ValueError(f"{host} 在最终构件中找不到 {key}。")
            profiles[key] = role, entry
    return profiles


def _property(obj, name, value):
    obj.addProperty("App::PropertyString", name, "Review")
    setattr(obj, name, str(value))
    obj.setEditorMode(name, 1)


def _draw(doc, groups, layer, shape, label, registry_id=None, data=None):
    # Keep annotation coordinates unchanged for measurement, even when the
    # annotation and the plate share a depth buffer value in the CAD view.
    from pivy import coin

    title, color, width = LAYERS[layer]
    group = groups[layer]
    obj = doc.addObject("Part::Feature", "PanelReview")
    obj.Label = label
    obj.Shape = shape
    _property(obj, "ReviewRole", title)
    if registry_id:
        _property(obj, "RegistryId", registry_id)
    if data:
        small = {k: v for k, v in data.items() if k not in {"points_mm", "polygon_mm"}}
        if "conflict" in small:
            small["conflict"] = {k: v for k, v in small["conflict"].items() if k != "polygon_mm"}
        _property(obj, "Details", json.dumps(small, ensure_ascii=False))
    group.addObject(obj)
    view = obj.ViewObject
    view.LineWidth = float(width)
    if layer in AREAS:
        view.ShapeColor = color
        view.LineColor = LAYERS["kept"][1] if layer == "plate" else (0.73, 0.39, 0.045)
        view.Transparency = 0
    else:
        view.LineColor = color
        if layer in HISTORY and "DrawStyle" in view.PropertiesList:
            view.DrawStyle = "Dashed"
    if layer != "plate":
        depth = coin.SoDepthBuffer()
        depth.getField("test").setValue(False)
        depth.getField("write").setValue(False)
        view.RootNode.insertChild(depth, 0)
    return obj


def _polyline(points, closed=False):
    import FreeCAD as app
    import Part

    verts = []
    for coords in points:
        point = app.Vector(*map(float, coords))
        if not verts or (point - verts[-1]).Length > 1e-6:
            verts.append(point)
    if closed and len(verts) > 1:
        if (verts[-1] - verts[0]).Length <= 1e-6:
            verts.pop()
        verts.append(verts[0])
    if len(verts) < 2:
        raise ValueError("标记长度为零。")
    if len(verts) == 2:
        return Part.makeLine(*verts)
    return Part.makePolygon(verts)


def _region(item, stats):
    import Part

    wire = _polyline(item["polygon_mm"], True)
    try:
        face = Part.Face(wire)
        if face.isNull() or not face.isValid() or face.Area <= 0:
            raise ValueError("多边形无有效面积。")
        return face
    except Exception as exc:
        # A sampled boundary can be valid as a wire but not as an OCC face.
        stats["outline_only"].append(str(exc)[:180])
        return wire


def _position(points, axes):
    start, end = points[0], points[-1]
    labels = []
    for name in axes:
        idx = "XYZ".index(name)
        lo, hi = sorted([start[idx], end[idx]])
        labels.append(f"{name} {lo:.1f}" if hi - lo < 0.05 else f"{name} {lo:.1f}~{hi:.1f}")
    return "   ".join(labels)


def _markers(doc, groups, panel, stats, *, focus=False):
    for layer, entries in (
            ("applied", [e for e in panel.get("issues", ()) if e.get("status") == "applied"]),
            ("remaining", panel.get("remaining", ())),
            ("refs", panel.get("references", ())),
            ("removed", panel.get("removed", ())),
            ("previous_removed", panel.get("previous_removed", ())),
            ("rejected", panel.get("rejected", ()))):
        if focus and layer != "refs":
            continue
        seen = set()
        for i, entry in enumerate(entries, 1):
            try:
                if layer in AREAS:
                    if not entry.get("polygon_mm"):
                        stats["without_polygon"] += 1
                        continue
                    coords = entry["polygon_mm"]
                    shape = _region(entry, stats)
                    gap = entry.get("gap_mm", entry.get("shortest_mm"))
                    label = f"{i:03d}   板格"
                    if gap is not None:
                        label += f"   {gap:.1f} mm"
                else:
                    coords = entry.get("points_mm") or entry["endpoints_mm"]
                    if layer == "refs":
                        points = tuple(tuple(round(axis, 4) for axis in pt) for pt in coords)
                        if points in seen or points[::-1] in seen:
                            continue
                        seen.add(points)
                    shape = _polyline(coords)
                    label = (f"{i:03d}   {shape.Length:.1f} mm   " +
                             _position(coords, panel["axes"]))
                    if layer == "rejected":
                        conflict = entry.get("conflict", {})
                        gap = conflict.get("gap_mm", conflict.get("shortest_mm"))
                        if gap is not None:
                            kind = "净距" if "gap_mm" in conflict else "短边"
                            label = f"{kind} {gap:.1f} mm   " + label
            except Exception as exc:
                if layer in HISTORY or isinstance(exc, (KeyError, TypeError)):
                    raise
                stats["annotation_warnings"].append([layer, i, str(exc)[:180]])
                continue
            role = layer
            if focus:
                sources = entry.get("source_ids", ())
                if any(s.startswith("UPPER_DECK") for s in sources):
                    role = "camber"
                label = " · ".join(sources) + "   " + label
            _draw(doc, groups, role, shape, label, data=entry)


def _verify_fcstd(path):
    with ZipFile(path) as archive:
        damaged = archive.testzip()
        if damaged:
            raise IOError(f"{path.name} 的 {damaged} 未通过 CRC 检查。")
        files = set(archive.namelist())
        for item in ("Document.xml", "GuiDocument.xml"):
            tree = ElementTree.fromstring(archive.read(item))
            linked = {node.get("file") for node in tree.iter() if node.get("file")}
            missing = linked - files
            if missing:
                raise IOError(f"{path.name} 有 {len(missing)} 份内部数据缺失，例如 {sorted(missing)[:3]}。")


def _save(doc, view, run, name, label, stats):
    import FreeCADGui as gui

    doc.Label = label
    doc.recompute()
    gui.updateGui()
    path = run / (label + ".FCStd")
    doc.saveAs(str(path))
    _verify_fcstd(path)
    stats.update(file=str(path), archive_check="passed")
    try:
        image = run / (name + ".png")
        view.saveImage(str(image), 1560, 920, "Current")
        if image.is_file() and image.stat().st_size > 0:
            stats["image"] = str(image)
    except Exception as exc:
        stats["capture_warning"] = str(exc)


def _deck_continuations(panel):
    """Highlight only real exported fills meeting a first/second deck end."""
    matches = {}
    for trace in panel.get("references", ()):
        level = next((label for key, label in (("DECK_1ST", "一甲板"), ("DECK_2ND", "二甲板"))
                      if key in trace.get("source_ids", ())), None)
        if level is None:
            continue
        for record in panel.get("added", ()):
            ends = record["endpoints_mm"]
            if abs(ends[0][2] - ends[1][2]) > 0.002:
                continue
            for index, p in enumerate(ends):
                if not any(max(abs(a-b) for a,b in zip(p,q)) <= 0.002 for q in trace["endpoints_mm"]):
                    continue
                if abs(ends[1-index][1]) <= abs(p[1]):
                    continue
                ident = record["line_id"]
                matches[ident] = dict(line_id=ident, deck=level, z_mm=p[2], junction_y_mm=p[1],
                                      end_y_mm=ends[1-index][1], length_mm=record["length_mm"])
    return matches


def _frame_camber(view, bounds, stats):
    """Camera crop only. The document retains the entire wall at native scale."""
    # From the left, negative Y is on screen right. Include the upper fold
    # and both deck junctions in a single side view.
    try:
        camera = view.getCameraNode()
        pos = camera.position.getValue()
        width, height = view.getSize()
        aspect = min(1.68, width/max(1,height))
        low_z = min((e["z_mm"] for e in stats["continuations"]),default=bounds.ZMax-6656.)
        height_mm = max(bounds.ZMax - low_z + 2350., 12300./max(.5,aspect))
        yc, zc = bounds.YMin + 5200., (low_z + bounds.ZMax)/2
        camera.position.setValue(float(pos[0]), float(yc), float(zc))
        camera.height.setValue(float(height_mm))
        stats["camera"] = dict(y_mm=yc, z_mm=zc, height_mm=height_mm)
    except Exception as exc:
        stats["camera_warning"] = str(exc)
        view.fitAll()


def _detail(run, stem, title, panel, registry, shapes, *, focus=False):
    import FreeCAD as app
    import FreeCADGui as gui

    ident = panel["id"]
    doc = app.newDocument("Spacing_" + stem)
    stats = dict(id=ident, title=title, axes=panel["axes"], outline_only=[],
                 annotation_warnings=[], without_polygon=0)
    groups = {key: doc.addObject("App::DocumentObjectGroup", "Layer_" + key) for key in LAYERS}
    _draw(doc, groups, "plate", shapes[ident].Shape.copy(), ident, ident)
    _markers(doc, groups, panel, stats, focus=focus)
    highlight = _deck_continuations(panel) if focus else {}
    if focus:
        stats["continuations"] = list(highlight.values())
    profiles = _profile_layers(panel, registry)
    for key, (layer, data) in profiles.items():
        shape = shapes[key].Shape.copy()
        label = key
        if layer in ("added", "extended", "example"):
            points = registry[key]["attributes"]["endpoints_mm"]
            label = f"{shape.Length:.1f} mm   " + _position(points, panel["axes"])
            if data and data.get("station_id"):
                label = data["station_id"] + "   " + label
        if key in highlight:
            layer = "edge_fill"
            entry = highlight[key]
            label = entry["deck"] + "   " + label
            data = dict(**data, deck_junction=entry)
        _draw(doc, groups, layer, shape, label, key, data)
    stats["layers"] = {key: len(group.Group) for key, group in groups.items()}
    stats["mapped_profiles"] = len(profiles)
    stats["mapped_objects"] = len(profiles) + 1
    for key, group in groups.items():
        if group.Group:
            group.Label = f"{LAYERS[key][0]}   {len(group.Group)}"
        else:
            doc.removeObject(group.Name)
    doc.recompute()
    view = gui.getDocument(doc.Name).activeView()
    view.setCameraType("Orthographic")
    normal, = set("XYZ") - set(panel["axes"])
    {"X": view.viewLeft, "Y": view.viewFront, "Z": view.viewTop}[normal]()
    view.fitAll()
    gui.updateGui()
    # Frame the plate rather than the sphere enclosing its diagonal.
    bounds = shapes[ident].Shape.BoundBox
    width, height = {"X": (bounds.YLength, bounds.ZLength),
                     "Y": (bounds.XLength, bounds.ZLength),
                     "Z": (bounds.XLength, bounds.YLength)}[normal]
    try:
        w, h = view.getSize()
        aspect = min(1.65, w / max(h, 1))
        view.getCameraNode().height.setValue(1.12 * max(height, width / aspect))
    except Exception as exc:
        stats["camera_warning"] = str(exc)
    if focus:
        _frame_camber(view, bounds, stats)
    _save(doc, view, run, stem, title + ("（梁拱版）" if focus else " 布筋对照（梁拱版）"), stats)
    return stats


def _overview(run, manifest, registry, panels):
    import FreeCADGui as gui
    from engine_room.freecad_review import open_review

    doc = open_review(run / manifest["preview"], manifest_path=run / "manifest.json")
    objects = {obj.RegistryId: obj for obj in doc.Objects if hasattr(obj, "RegistryId")}
    missing = set(registry) - set(objects)
    if missing:
        raise RuntimeError(f"总览缺少 {len(missing)} 个构件，例如 {sorted(missing)[:3]}。")
    roof_faces = sorted((key for key, rec in registry.items() if _roof(key, rec)),
                        key=lambda k: objects[k].Shape.BoundBox.YMin)
    changed = {e["line_id"]: k for p in panels.values()
               for k in ("added", "extended") for e in p.get(k, ())}
    missing = set(changed) - set(objects)
    if missing:
        raise ValueError(f"补筋没有登记，例如 {sorted(missing)[:3]}。")
    for key, obj in objects.items():
        kind, attrs = registry[key]["kind"], registry[key]["attributes"]
        view = obj.ViewObject
        if kind == "longitudinal_bulkhead":
            view.ShapeColor = WALL_COLORS.get(int(attrs["y_mm"]), (0.65, 0.76, 0.78))
        elif key in roof_faces:
            view.ShapeColor = ROOF_COLORS[roof_faces.index(key) % 3] if len(roof_faces)>1 else ROOF_COLORS[1]
            view.LineColor = (0.22, 0.28, 0.37)
        elif kind == "deck_panel" and attrs.get("z_end_mm") is None:
            view.ShapeColor = (0.77, 0.82, 0.87)
            view.LineColor = (0.24, 0.38, 0.50)
        elif kind in PROFILE_KINDS:
            role = changed.get(key, _retained_role(key, registry[key]))
            _, color, width = LAYERS[role]
            view.LineColor, view.LineWidth = color, width
    view = gui.getDocument(doc.Name).activeView()
    view.viewIsometric()
    view.fitAll()
    stats = dict(mapped_objects=len(objects), readback_status=manifest["iges_readback"]["status"],
                 source_iges=str(run / manifest["preview"]))
    _save(doc, view, run, "overview", "七层总览 全板面布筋（梁拱版）", stats)
    return stats, objects


def _fr(x_mm, stations):
    nearest = min(stations, key=lambda pair: abs(x_mm-pair[1]), default=None)
    if nearest and abs(nearest[1]-x_mm)<0.01:
        return nearest[0]
    return f"X={x_mm:.1f}"


def _structure(run, manifest, registry, shapes):
    """An uncluttered, measurable assembly made only of actual registered surfaces."""
    import FreeCAD as app
    import FreeCADGui as gui
    doc = app.newDocument("CamberStructure")
    stats = dict(title="梁拱、四道纵壁与内底板", walls=[], roof=[], bottom=[])
    case = manifest["case"]
    ov = case["overview"]
    stations = list(case.get("profile_stations") or ())
    bottom_id = ov["bottom_panel_id"]
    bottom_range = next((r for r in manifest["panel_ranges"] if r["panel_id"]==bottom_id), None)
    if bottom_range:
        stats["bottom_range"] = bottom_range
    stats["profile_yz_mm"] = ov.get("upper_profile_yz_mm", [])
    walls = sorted((k for k,r in registry.items() if r["kind"]=="longitudinal_bulkhead"),
                   key=lambda k: (registry[k]["attributes"]["y_mm"], shapes[k].Shape.BoundBox.XMin))
    roof = sorted((k for k,r in registry.items() if _roof(k,r)), key=lambda k:shapes[k].Shape.BoundBox.YMin)
    bottom = sorted(k for k,r in registry.items() if r["kind"]=="deck_panel" and (
                    r["attributes"].get("owner_id")==bottom_id or k.startswith(bottom_id)))
    groups = {}

    def part(key, group, label, color, transparency, record):
        if group not in groups:
            parent = doc.addObject("App::DocumentObjectGroup", "AssemblyLayer")
            parent.Label = group
            groups[group] = parent
        obj = doc.addObject("Part::Feature", "Plate")
        obj.Label = label
        obj.Shape = shapes[key].Shape.copy()
        _property(obj,"RegistryId",key)
        _property(obj,"GeometryMM",json.dumps(record,ensure_ascii=False))
        obj.ViewObject.ShapeColor = color
        obj.ViewObject.LineWidth = 2.4
        obj.ViewObject.LineColor = tuple(max(.06, x * .48) for x in color)
        obj.ViewObject.Transparency = transparency
        groups[group].addObject(obj)

    for i,key in enumerate(roof):
        b = shapes[key].Shape.BoundBox
        rec = dict(id=key, y_mm=[b.YMin,b.YMax], z_mm=[b.ZMin,b.ZMax])
        stats["roof"].append(rec)
        side = f"Y {b.YMin:+.0f}~{b.YMax:+.0f}   Z {b.ZMin:.1f}~{b.ZMax:.1f}"
        part(key,"01 上甲板   半透明", side,
             ROOF_COLORS[1] if abs(b.ZMax-b.ZMin)<.01 else ROOF_COLORS[i%3], 68, rec)
    for key in walls:
        attrs = registry[key]["attributes"]
        b = shapes[key].Shape.BoundBox
        y = attrs["y_mm"]
        span = "–".join(_fr(x,stations) for x in (b.XMin,b.XMax))
        rec = dict(id=key, y_mm=y, x_mm=[b.XMin,b.XMax], actual_span=span, top_z_mm=b.ZMax)
        stats["walls"].append(rec)
        part(key,"02 纵舱壁   实际范围", f"Y {y:+.0f}   {span}   顶 Z {b.ZMax:.2f}",
             WALL_COLORS.get(int(y),(.34,.65,.73)), 15, rec)
    bottom_title = "03 内底板"
    if bottom_range:
        target = _fr(bottom_range["target_x_mm"][0],stations)
        actual = _fr(bottom_range["actual_x_mm"][0],stations)
        bottom_title += f"   目标 {target}   实际 {actual}"
    for key in bottom:
        b = shapes[key].Shape.BoundBox
        rec = dict(id=key, x_mm=[b.XMin,b.XMax], z_mm=[b.ZMin,b.ZMax])
        stats["bottom"].append(rec)
        part(key,bottom_title, f"{key.rsplit('-',1)[-1]}   X {b.XMin:.0f}~{b.XMax:.0f}   "
             f"Z {b.ZMin:.0f}~{b.ZMax:.0f}", (.26,.64,.46) if b.ZMax-b.ZMin<.01 else (.54,.82,.59),
             0,rec)
    stats["mapped_objects"] = len(roof) + len(walls) + len(bottom)
    doc.recompute()
    view = gui.getDocument(doc.Name).activeView()
    view.setCameraType("Orthographic")
    view.viewIsometric()
    view.fitAll()
    gui.updateGui()
    _save(doc,view,run,"structure","主体结构与内底板（梁拱版）",stats)
    return stats


def _guide(run, overview, views, structure, focus):
    """Keep each set of images and comparison files linked to its own export."""
    lines = [
        "# 梁拱版机舱结构与布筋",
        "",
        f"[打开七层总览](<{Path(overview['file']).name}>)。总览按最终 IGS 建模，"
        f"共登记 {overview['mapped_objects']} 个构件。对照图中的删筋、未采用的补筋和板格色块仅用于核对。",
        "",
    ]
    if focus:
        lines += [
            f"[FR75 梁拱与补筋局部图](<{Path(focus['file']).name}>)  ·  [局部预览](FR75_focus.png)",
            "",
            "当前视口放大至 FR75 的负 Y 侧。金线为上甲板与横舱壁的实交线，"
            "深灰边缘为横舱壁外轮廓。上面四层保留按船壳求交得到的甲板轮廓。"
            "按 V 再按 F 可查看整面。"
            "全部构件保持原始三维尺寸，坡度未夸大。",
            "",
        ]
        if focus["continuations"]:
            lines += ["亮绿色为从一、二甲板交线端部接出的实物补筋。", "",
                      "| 交线 | Z (mm) | 交线端 Y (mm) | 补筋外端 Y (mm) | 补筋长度 (mm) |",
                      "|---|---:|---:|---:|---:|"]
        else:
            lines += ["本次一、二甲板交线外端没有额外接出的横向补筋。"]
        for rec in sorted(focus["continuations"],key=lambda x:(-x["z_mm"],x["junction_y_mm"])):
            lines.append(f"| {rec['deck']} | {rec['z_mm']:.0f} | {rec['junction_y_mm']:+.2f} | "
                         f"{rec['end_y_mm']:+.2f} | {rec['length_mm']:.2f} |")
        lines += [""]
    if structure:
        lines += [
            f"[主体结构与内底板](<{Path(structure['file']).name}>)  ·  [结构预览](structure.png)",
            "",
            "在模型树隐藏 01 组，可以查看纵舱壁实际长度与内底板折点。隐藏 02 组可单看内底板。"
            "目标范围以外或本船壳未生成的部分没有补画。",
            "",
            "| 纵舱壁 Y (mm) | 实际范围 | 起止 X (mm) | 顶高 Z (mm) |",
            "|---:|---|---|---:|",
        ]
        for rec in structure["walls"]:
            lines.append(f"| {rec['y_mm']:+.0f} | {rec['actual_span']} | "
                         f"{rec['x_mm'][0]:.2f} – {rec['x_mm'][1]:.2f} | {rec['top_z_mm']:.2f} |")
        lines += [""]
        if structure.get("bottom_range"):
            bottom = structure["bottom_range"]
            a,b = bottom["target_x_mm"]
            c,d = bottom["actual_x_mm"]
            lines += [f"内底板目标 X 范围为 {a:.0f}–{b:.0f} mm，本次实测为 {c:.0f}–{d:.0f} mm。", ""]
    lines += [
        "## 分面布筋",
        "",
        "横舱壁按左视图打开，纵舱壁按前视图打开，水平板按俯视图打开。"
        "在模型树选中图层，按空格键控制显隐。隐藏 02、03、06、09、10 可看实际保留的筋和参考交线。"
        "要单看实物，再隐藏 05、13。每张图只显示有内容的图层。",
        "",
        "| 对照图 | 板面编号 | 已删原筋 | 最终补筋 | 接长原筋 | 旧补筋缩减 | 复检未采用 |",
        "| --- | --- | ---: | ---: | ---: | ---: | ---: |",
    ]
    for view in reversed(views):
        link = f"[{view['title']}](<{Path(view['file']).name}>)"
        if view.get("image"):
            link += f" [预览](<{Path(view['image']).name}>)"
        amounts = " | ".join(str(view["layers"][key]) for key in
                             ("removed", "added", "extended", "previous_removed", "rejected"))
        lines.append(f"| {link} | {view['id']} | {amounts} |")
    lines += [
        "",
        "上表按对照图中的区段数统计。舱室、双层底及甲板各图只展示选中的一个实际板面。"
        "最终结果及其他板面记录见 [清单](manifest.json) 的 `panel_spacing.panels`。",
        "",
        "## 图层",
        "",
        "- 01 浅灰为板面。02 浅黄标出触发调整的过密区域。03 橙色标出复查后待核的板格。",
        "- 04 深灰是保留筋。05 蓝色是结构交线。11 深蓝是主筋和强框筋。13 灰蓝是横向肋位定位线。",
        "- 06 红虚线为已删区段。07 绿色为最终补筋。08 紫色为接长后的原筋。",
        "- 09 灰紫虚线为旧补筋缩减部分。10 品红虚线为复检后未采用的补筋。",
        "- 12 青色为 FR46 上 Y=-17010 mm 的示例竖筋保留段。",
        "",
        "选中一根筋可在属性面板 Review 下查看登记编号。历史标记可在 Details 中查到调整依据。"
        "颜色和虚线仅用于分组识别，所有标记均保留原坐标。",
    ]
    (run / "看图说明.md").write_text("\n".join(lines) + "\n", encoding="utf-8")


def open_all(run):
    import FreeCAD as app
    import FreeCADGui as gui

    if not app.GuiUp:
        raise RuntimeError("请在 FreeCAD 图形界面运行。")
    manifest, registry, panels = _load(run)
    overview, objects = _overview(run, manifest, registry, panels)
    views = []
    for stem, title, panel in _choose(panels):
        views.append(_detail(run, stem, title, panel, registry, objects))
    structure = _structure(run,manifest,registry,objects) if manifest["case"].get("overview") else None
    focus = (_detail(run,"FR75_focus","FR75 梁拱与补筋局部",panels["WT-FR75"],
                     registry,objects,focus=True) if "WT-FR75" in panels else None)
    gui.updateGui()
    result = dict(opened=True, overview=overview, views=views, structure=structure, focus=focus,
                  active_document=app.ActiveDocument.Label)
    _guide(run, overview, views, structure, focus)
    (run / "all_spacing_opened.json").write_text(
        json.dumps(result, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")


def make_macro(run, package=None):
    run = Path(run).resolve(strict=True)
    work = Path(__file__).resolve().parent
    default = work if (work / "engine_room").is_dir() else work / "engine_room_intranet_20261217_deck_fr"
    package = Path(package).resolve(strict=True) if package else default
    if not (package / "engine_room" / "freecad_review.py").is_file():
        raise FileNotFoundError(package / "engine_room" / "freecad_review.py")
    _, registry, panels = _load(run)
    for _, _, panel in _choose(panels):
        _profile_layers(panel, registry)
    target = run / "open_all_spacing.FCMacro"
    target.write_text(
        "import sys, traceback\n"
        "from pathlib import Path\n"
        f"sys.path.insert(0, {ascii(str(package))})\n"
        f"sys.path.insert(0, {ascii(str(work))})\n"
        f"run = Path({ascii(str(run))})\n"
        "try:\n"
        "    from cad_all import open_all\n"
        "    open_all(run)\n"
        "except Exception:\n"
        "    (run / 'all_spacing_error.txt').write_text(traceback.format_exc(), encoding='utf-8')\n"
        "    raise\n",
        encoding="ascii")
    return target


if __name__ == "__main__":
    print(make_macro(*sys.argv[1:]))
