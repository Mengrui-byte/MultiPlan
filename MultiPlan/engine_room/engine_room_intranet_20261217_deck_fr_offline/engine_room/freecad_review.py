"""Open a named review IGS and organize its FreeCAD tree for local review."""

import json
import shutil
import subprocess
from collections import Counter
from pathlib import Path
from tempfile import NamedTemporaryFile


DECK_LABELS = {
    "UPPER_DECK": "上甲板",
    "DECK_1ST": "一甲板",
    "DECK_2ND": "二甲板",
    "TWEEN_DECK": "中间平台",
    "DECK_3RD": "三甲板",
    "DECK_4TH": "四甲板",
    "FLOOR_Z5195": "楼板 Z5195",
    "DOUBLE_BOTTOM_Z2500": "分段双层底",
}

PROFILE_LABELS = {
    "deck_longitudinal": "纵骨",
    "longitudinal_beam": "纵向强梁定位线",
    "transverse_station": "横向肋位定位线",
    "transverse_reinforcement": "收边补横筋",
    "profile_adjustment_marker": "型材调整标记",
}


def _group_path(record: dict) -> tuple[str, ...]:
    kind = record["kind"]
    attributes = record.get("attributes", {})
    owner = attributes.get("owner_id")
    parameters = attributes.get("parameters", {})
    station = attributes.get("station_id") or parameters.get("station_id")
    if kind == "deck_panel":
        return "01 甲板", DECK_LABELS.get(owner or record["id"], owner or record["id"])
    if kind in PROFILE_LABELS or "profile" in kind:
        panel = owner or attributes.get("panel_id") or parameters.get("panel_id")
        level = DECK_LABELS.get(panel, panel) or "甲板标高未登记"
        return "02 型材与定位线", f"{level}型材", f"{level} {PROFILE_LABELS.get(kind, kind)}"
    if kind == "watertight_bulkhead":
        return "03 水密舱壁", f"{station or '肋位未登记'} 水密舱壁", "板面"
    if kind == "watertight_bulkhead_stiffener":
        direction = {"y": "横筋", "z": "竖筋"}[attributes["direction_axis"]]
        return "03 水密舱壁", f"{station or '肋位未登记'} 水密舱壁", direction
    if kind == "longitudinal_bulkhead":
        return "03 水密舱壁", owner or record["id"], "纵舱壁板面"
    if kind == "longitudinal_bulkhead_stiffener":
        return "03 水密舱壁", owner, "纵舱壁布筋"
    if kind == "transverse_frame":
        return "04 梁框", "横向强框", f"{station or '肋位未登记'} 强框"
    if kind == "longitudinal_beam_web":
        panel = parameters.get("panel_id")
        return "04 梁框", "纵梁腹板", f"{DECK_LABELS.get(panel, panel) or '甲板标高未登记'}纵梁腹板"
    if kind in ("compartment_surface", "compartment_stiffener"):
        role = "舱室面" if kind == "compartment_surface" else "布筋线"
        room = owner or "舱室未登记"
        return "05 舱室", room, f"{room} {role}"
    if kind == "compartment_boundary":
        return "06 舱室分区交线", f"{DECK_LABELS.get(owner, owner) or '甲板标高未登记'}交线"
    if kind == "hull_inward_band":
        return "07 船壳内缩带", f"{station or '肋位未登记'} 内缩带"
    if kind.startswith("hull_inward_"):
        return "07 船壳内缩参考", f"{station or '肋位未登记'} 内缩参考"
    return "08 其他构件", kind


def organize_review(document, manifest: dict, *, mapping_report=None) -> tuple[dict, dict]:
    """Map imported IGS labels to records, then create the native FreeCAD groups."""
    records = manifest["component_registry"]
    if not records:
        raise ValueError("构件清单为空。")
    expected = {f"R{item['geometry_index']:07d}": item for item in records}
    if len(expected) != len(records):
        raise ValueError("构件清单的几何索引重复。")
    imported = [obj for obj in document.Objects if hasattr(obj, "Shape") and not obj.Shape.isNull()]
    by_label = {obj.Label.strip(): obj for obj in imported}
    missing = sorted(expected.keys() - by_label.keys())
    extra = sorted(by_label.keys() - expected.keys())
    duplicates = sorted(label for label, count in Counter(obj.Label.strip() for obj in imported).items()
                        if count > 1)
    allow_partial_mapping = manifest.get("iges_readback", {}).get("status") == "warnings"
    if (missing or extra or duplicates) and not allow_partial_mapping:
        raise RuntimeError(
            f"IGS 名称与构件清单不匹配。预期 {len(expected)} 个，导入 {len(imported)} 个。"
            f"缺失标签示例 {missing[:5]}，额外标签示例 {extra[:5]}。"
        )
    if allow_partial_mapping:
        ambiguous = set(duplicates)
        expected = {label: record for label, record in expected.items()
                    if label in by_label and label not in ambiguous}
        if mapping_report is not None:
            mapping_report.update({
                "missing_labels": missing,
                "extra_labels": extra,
                "duplicate_labels": duplicates,
                "unmatched_imported_objects": len(imported) - len(expected),
            })
        if not expected:
            raise RuntimeError("IGS 中没有可与清单匹配的有效构件。")

    group_paths = {label: _group_path(record) for label, record in expected.items()}
    groups = {}
    parts = {}
    for path in sorted(dict.fromkeys(group_paths.values()), key=lambda item: item[0]):
        parent = None
        for level in range(1, len(path) + 1):
            key = path[:level]
            if key not in groups:
                group = document.addObject("App::DocumentObjectGroup", "ReviewGroup")
                group.Label = key[-1]
                if parent is not None:
                    parent.addObject(group)
                groups[key] = group
            parent = groups[key]

    for label, record in expected.items():
        obj = by_label[label]
        path = group_paths[label]
        groups[path].addObject(obj)
        obj.addProperty("App::PropertyString", "RegistryId", "Review").RegistryId = record["id"]
        obj.addProperty("App::PropertyString", "IgesRootLabel", "Review").IgesRootLabel = label
        obj.setEditorMode("RegistryId", 1)
        obj.setEditorMode("IgesRootLabel", 1)
        obj.Label = record["id"]
        if obj.ViewObject and obj.Shape.Faces:
            obj.ViewObject.Transparency = 0
        if obj.ViewObject and record["kind"] == "watertight_bulkhead":
            view = obj.ViewObject
            needs_review = any(contact["status"] == "needs_review"
                               for contact in record["attributes"].get("contacts", {}).values())
            view.ShapeColor = (0.90, 0.40, 0.14) if needs_review else (0.91, 0.65, 0.29)
            obj.Label += "（接合待核对）" if needs_review else "（预览）"
        if obj.ViewObject and record["kind"] == "longitudinal_bulkhead":
            obj.ViewObject.ShapeColor = (0.96, 0.56, 0.22)
        if record["kind"] == "hull_inward_band":
            info = record["attributes"]
            step = f" {info['piece_number']}/{info['piece_count']}" if info["piece_count"] > 1 else ""
            obj.Label = f"{info['station_id']} U 形内缩带{step}"
            if obj.ViewObject:
                obj.ViewObject.ShapeColor = (0.34, 0.57, 0.72)
        if (obj.ViewObject and record["kind"] == "deck_panel"
                and record["attributes"].get("z_end_mm") is not None):
            obj.ViewObject.ShapeColor = (0.31, 0.65, 0.70)
        parts.setdefault(path, []).append(obj)
    if any(set(groups[path].Group) != set(items) for path, items in parts.items()):
        raise RuntimeError("看模树未将构件完整加入对应组。")
    document.recompute()
    return groups, parts


def _verify_visibility(groups: dict, parts: dict) -> dict:
    families = {}
    for path, objs in parts.items():
        families.setdefault(path[:1], []).extend(objs)
    test_rows = []
    for path, children in families.items():
        group = groups[path]
        other_children = [obj for other, objs in families.items() if other != path for obj in objs]
        group.ViewObject.hide()
        group_hide_ok = all(not obj.ViewObject.Visibility for obj in children)
        group_isolated = all(obj.ViewObject.Visibility for obj in other_children)
        group.ViewObject.show()
        group_show_ok = all(obj.ViewObject.Visibility for obj in children)

        sample, *siblings = children
        sample.ViewObject.hide()
        object_hide_ok = not sample.ViewObject.Visibility
        object_isolated = all(obj.ViewObject.Visibility for obj in siblings)
        sample.ViewObject.show()
        object_show_ok = sample.ViewObject.Visibility
        checks = (group_hide_ok, group_isolated, group_show_ok,
                  object_hide_ok, object_isolated, object_show_ok)
        if not all(checks):
            raise RuntimeError(f"{group.Label} 的分类或独立构件显隐检查失败：{checks}。")
        test_rows.append({"group": group.Label, "objects": len(children), "sample": sample.Label,
                          "group_hide_show": True, "object_hide_show": True})
    return {"status": "passed", "groups": test_rows}


def open_review(iges_path, *, manifest_path=None, acceptance_path=None):
    """Load an IGS in a fresh document and verify grouping and visibility in FreeCAD."""
    import FreeCAD as App

    iges_path = Path(iges_path).resolve(strict=True)
    manifest_path = Path(manifest_path or iges_path.with_name("manifest.json")).resolve(strict=True)
    acceptance_path = Path(acceptance_path or iges_path.with_name("freecad_review_acceptance.json")).resolve()
    if acceptance_path in (iges_path, manifest_path):
        raise ValueError("看模验收报告不能覆盖 IGS 或构件清单。")
    manifest = json.loads(manifest_path.read_text(encoding="utf-8"))
    document = App.newDocument("EngineRoomReview")
    document.Label = "机舱分组看模"
    readback_warnings = manifest.get("iges_readback", {}).get("status") == "warnings"
    if readback_warnings:
        document.Label = "机舱分组看模（回读有告警）"
    report = {"iges": iges_path.name, "manifest": manifest_path.name,
              "freecad_version": ".".join(App.Version()[:3]), "gui": bool(App.GuiUp)}
    if readback_warnings:
        report["mapping"] = {}
    try:
        if App.GuiUp:
            import ImportGui

            ImportGui.insert(str(iges_path), document.Name, merge=False, useLinkGroup=False)
        else:
            import Import

            Import.insert(str(iges_path), document.Name)

        groups, parts = organize_review(document, manifest, mapping_report=report.get("mapping"))
        report["mapped_objects"] = sum(len(items) for items in parts.values())
        kinds = {record["id"]: record["kind"] for record in manifest["component_registry"]}
        report["groups"] = [
            {"path": list(path), "objects": len(items),
             "kinds": dict(Counter(kinds[obj.RegistryId] for obj in items))}
            for path, items in parts.items()
        ]
        if App.GuiUp:
            import FreeCADGui as Gui

            report["visibility"] = _verify_visibility(groups, parts)
            view = Gui.getDocument(document.Name).activeView()
            view.viewIsometric()
            view.fitAll()
        else:
            report["visibility"] = {"status": "not_run", "reason": "FreeCAD GUI 未启用"}
        report["status"] = "warnings" if readback_warnings else "passed"
    except Exception as exc:
        report["status"] = "failed"
        report["error"] = str(exc)
        App.closeDocument(document.Name)
        raise
    finally:
        pending = acceptance_path.with_name(acceptance_path.name + ".pending")
        pending.write_text(json.dumps(report, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
        pending.replace(acceptance_path)
    return document


def launch_review(iges_path, executable=None):
    """Open the grouped review in a separate FreeCAD window."""
    iges_path = Path(iges_path).resolve(strict=True)
    executable = executable or shutil.which("FreeCAD")
    if executable is None:
        raise FileNotFoundError("找不到 FreeCAD，请用 --freecad-exe 指定 FreeCAD 程序路径。")
    executable = Path(executable).resolve(strict=True)
    source_root = Path(__file__).resolve().parents[1]
    with NamedTemporaryFile(mode="w", encoding="ascii", suffix=".FCMacro",
                            prefix="_freecad_review_", dir=iges_path.parent, delete=False) as stream:
        macro_path = Path(stream.name)
        stream.write(
            "from pathlib import Path\n"
            "try:\n"
            "    from engine_room.freecad_review import open_review\n"
            f"    open_review({ascii(str(iges_path))})\n"
            "finally:\n"
            f"    Path({ascii(str(macro_path))}).unlink(missing_ok=True)\n"
        )
    try:
        return subprocess.Popen([str(executable), "--python-path", str(source_root), str(macro_path)],
                                stdin=subprocess.DEVNULL, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    except OSError:
        macro_path.unlink(missing_ok=True)
        raise
