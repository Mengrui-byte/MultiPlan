#!/usr/bin/env python3
"""甲板开孔单文件工具。依赖 Python 3.10+ 和 pythonocc-core 7.x。

工程内可直接调用 apply_openings()，或明确指定输入输出运行：
    python jicang/apply_openings.py --panels panels.igs --openings openings.igs --output result.igs

函数接口：
    apply_openings(panels_igs, openings_igs, output_igs, tolerance=0.001)

panels_igs 可包含一块或多块有效平面甲板，openings_igs 包含闭合平面孔轮廓。
按所在平面及甲板外轮廓内的实际重合范围匹配孔，其他甲板的孔会跳过并报告。
完整位于板内的孔按原轮廓扣除。交叠孔、跨板边孔或多个宿主的歧义会报告错误。
全部输入使用同一坐标系，IGES 文件头单位须正确，内部统一为 mm。
输出由甲板面及其内孔构成，每块板面作为独立 IGES 根实体保存。
"""

from __future__ import annotations

import argparse
import json
import math
from pathlib import Path
from uuid import uuid4

try:
    from OCC.Core.BRep import BRep_Tool
    from OCC.Core.BRepAdaptor import BRepAdaptor_Curve
    from OCC.Core.BRepAlgoAPI import BRepAlgoAPI_Common, BRepAlgoAPI_Cut
    from OCC.Core.BRepBuilderAPI import BRepBuilderAPI_MakeFace
    from OCC.Core.BRepCheck import BRepCheck_Analyzer
    from OCC.Core.BRepGProp import brepgprop
    from OCC.Core.BRepTools import breptools
    from OCC.Core.GeomAbs import GeomAbs_Circle
    from OCC.Core.GeomLib import GeomLib_IsPlanarSurface
    from OCC.Core.GProp import GProp_GProps
    from OCC.Core.IFSelect import IFSelect_RetDone
    from OCC.Core.IGESControl import IGESControl_Reader, IGESControl_Writer
    from OCC.Core.Interface import Interface_Static
    from OCC.Core.TopAbs import TopAbs_EDGE, TopAbs_FACE, TopAbs_WIRE
    from OCC.Core.TopExp import TopExp_Explorer
    from OCC.Core.TopoDS import topods
    from OCC.Core.TopTools import TopTools_IndexedMapOfShape, TopTools_ListOfShape
except ImportError as error:
    raise SystemExit(
        "请使用已安装 pythonocc-core 的 Python 环境运行本文件。\n"
        f"无法加载 OCC：{error}"
    ) from error


def subshapes(shape, kind):
    converters = {TopAbs_FACE: topods.Face, TopAbs_EDGE: topods.Edge, TopAbs_WIRE: topods.Wire}
    seen = TopTools_IndexedMapOfShape()
    explorer = TopExp_Explorer(shape, kind)
    result = []
    while explorer.More():
        item = explorer.Current()
        if not seen.Contains(item):
            seen.Add(item)
            result.append(converters[kind](item))
        explorer.Next()
    return result


def read_iges(path):
    reader = IGESControl_Reader()
    if not Interface_Static.SetCVal("xstep.cascade.unit", "MM"):
        raise RuntimeError("无法将 IGES 导入单位设为 mm。")
    if reader.ReadFile(str(path)) != IFSelect_RetDone or reader.TransferRoots() <= 0:
        raise RuntimeError(f"读取 IGES 失败：{path}")
    shape = reader.OneShape()
    if shape.IsNull():
        raise RuntimeError(f"IGES 几何为空：{path}")
    return shape


def face_properties(face):
    properties = GProp_GProps()
    brepgprop.SurfaceProperties(face, properties, 1e-10)
    return properties.Mass(), properties.CentreOfMass().Coord()


def area(shape):
    return face_properties(shape)[0]


def plane_of(face, tolerance):
    if not BRepCheck_Analyzer(face).IsValid():
        raise ValueError("输入包含无效面，请先核对几何。")
    check = GeomLib_IsPlanarSurface(BRep_Tool.Surface(face), tolerance)
    if not check.IsPlanar():
        raise ValueError("开孔工具需要平面甲板及平面孔轮廓。")
    return check.Plan()


def same_plane(first, second, tolerance):
    return (first.Axis().Direction().IsParallel(second.Axis().Direction(), 1e-10)
            and first.Distance(second.Location()) <= tolerance)


def inner_wires(face):
    outer = breptools.OuterWire(face)
    return [wire for wire in subshapes(face, TopAbs_WIRE) if not wire.IsSame(outer)]


def hole_radii(face):
    radii = []
    for wire in inner_wires(face):
        for edge in subshapes(wire, TopAbs_EDGE):
            curve = BRepAdaptor_Curve(edge)
            if curve.GetType() == GeomAbs_Circle:
                radii.append(curve.Circle().Radius())
    return sorted(radii)


def boolean_result(operation, first, second, tolerance, label):
    arguments, tools = TopTools_ListOfShape(), TopTools_ListOfShape()
    arguments.Append(first)
    tools.Append(second)
    operation.SetArguments(arguments)
    operation.SetTools(tools)
    operation.SetNonDestructive(True)
    operation.SetFuzzyValue(tolerance)
    operation.Build()
    if not operation.IsDone() or operation.HasErrors() or operation.Shape().IsNull():
        raise RuntimeError(f"{label} 几何计算失败。")
    return operation.Shape()


def load_panels(shape, tolerance):
    faces = subshapes(shape, TopAbs_FACE)
    if not faces:
        raise ValueError("甲板输入没有面对象。")
    panels = []
    for index, face in enumerate(faces, 1):
        plane = plane_of(face, tolerance)
        maker = BRepBuilderAPI_MakeFace(breptools.OuterWire(face), True)
        if not maker.IsDone() or not BRepCheck_Analyzer(maker.Face()).IsValid():
            raise ValueError(f"甲板 #{index} 的外轮廓无效。")
        panels.append({
            "id": index, "face": face, "footprint": maker.Face(), "plane": plane,
            "area_before_mm2": area(face), "opening_indices": [], "new_openings": 0,
            "already_empty_indices": [],
        })
    return panels


def load_openings(shape, tolerance):
    wires = subshapes(shape, TopAbs_WIRE)
    if not wires:
        raise ValueError("开孔输入没有闭合轮廓。")
    openings = []
    for index, wire in enumerate(wires, 1):
        if not BRep_Tool.IsClosed(wire):
            raise ValueError(f"开孔轮廓 #{index} 未闭合。")
        maker = BRepBuilderAPI_MakeFace(wire, True)
        if not maker.IsDone():
            raise ValueError(f"开孔轮廓 #{index} 无法建面。")
        cutter = maker.Face()
        plane = plane_of(cutter, tolerance)
        cutter_area = area(cutter)
        if cutter_area <= tolerance**2:
            raise ValueError(f"开孔轮廓 #{index} 面积过小。")
        openings.append({"id": index, "face": cutter, "plane": plane, "area_mm2": cutter_area})
    return openings


def match_openings(panels, openings, tolerance):
    skipped = []
    for opening in openings:
        candidates = []
        for panel in panels:
            if not same_plane(panel["plane"], opening["plane"], tolerance):
                continue
            overlap = boolean_result(
                BRepAlgoAPI_Common(), panel["footprint"], opening["face"], tolerance,
                f"甲板 #{panel['id']} 与轮廓 #{opening['id']} 的匹配",
            )
            overlap_area = area(overlap)
            if overlap_area <= tolerance**2:
                continue
            if not math.isclose(overlap_area, opening["area_mm2"], rel_tol=1e-8, abs_tol=tolerance**2):
                raise ValueError(f"轮廓 #{opening['id']} 跨过甲板 #{panel['id']} 的外边界，请核对孔与板边。")
            candidates.append(panel)
        if len(candidates) > 1:
            raise ValueError(f"轮廓 #{opening['id']} 同时匹配多块甲板，需明确宿主。")
        if not candidates:
            skipped.append(opening["id"])
            continue
        candidates[0]["opening_indices"].append(opening["id"])
    return skipped


def cut_panel_openings(panel, openings, tolerance):
    face = panel["face"]
    for opening_id in panel["opening_indices"]:
        opening = openings[opening_id - 1]
        result = boolean_result(
            BRepAlgoAPI_Cut(), face, opening["face"], tolerance,
            f"甲板 #{panel['id']} 的轮廓 #{opening_id} 扣除",
        )
        faces = subshapes(result, TopAbs_FACE)
        if len(faces) != 1:
            raise ValueError(f"轮廓 #{opening_id} 扣除后得到 {len(faces)} 块板，请核对孔与板边。")
        updated = faces[0]
        removed = area(face) - area(updated)
        if abs(removed) <= tolerance**2:
            panel["already_empty_indices"].append(opening_id)
            continue
        if (not BRepCheck_Analyzer(updated).IsValid()
                or len(inner_wires(updated)) != len(inner_wires(face)) + 1
                or not math.isclose(removed, opening["area_mm2"], rel_tol=1e-8, abs_tol=tolerance**2)):
            raise ValueError(f"轮廓 #{opening_id} 未形成完整内孔，请核对板边及已有孔的交叠。")
        face = updated
        panel["new_openings"] += 1
    panel["face"] = face


def verify_output(path, panels, tolerance):
    reader = IGESControl_Reader()
    if reader.ReadFile(str(path)) != IFSelect_RetDone:
        raise RuntimeError("无法回读开孔结果。")
    roots = reader.NbRootsForTransfer()
    if roots != len(panels) or reader.TransferRoots() != roots:
        raise RuntimeError("输出甲板的独立根实体数量不符。")
    shape = reader.OneShape()
    faces = subshapes(shape, TopAbs_FACE)
    if len(faces) != len(panels) or not BRepCheck_Analyzer(shape).IsValid():
        raise RuntimeError("回读后的面数或几何有效性不符。")
    explorer = TopExp_Explorer(shape, TopAbs_EDGE, TopAbs_FACE)
    if explorer.More():
        raise RuntimeError("回读结果出现了板面以外的独立线。")
    for panel in panels:
        expected = panel["face"]
        expected_area, expected_center = face_properties(expected)
        for index, actual in enumerate(faces):
            actual_area, actual_center = face_properties(actual)
            if (math.isclose(actual_area, expected_area, rel_tol=1e-8, abs_tol=tolerance**2)
                    and math.dist(actual_center, expected_center) <= tolerance
                    and same_plane(plane_of(actual, tolerance), panel["plane"], tolerance)):
                faces.pop(index)
                break
        else:
            raise RuntimeError(f"甲板 #{panel['id']} 回读后的面积、位置或所在平面变化。")
        radii, expected_radii = hole_radii(actual), hole_radii(expected)
        if (len(inner_wires(actual)) != len(inner_wires(expected))
                or len(radii) != len(expected_radii)
                or any(abs(a - b) > tolerance for a, b in zip(radii, expected_radii))):
            raise RuntimeError(f"甲板 #{panel['id']} 回读后的孔数或圆角半径变化。")
    return {"faces": len(panels), "roots": roots, "standalone_edges": 0}


def apply_openings(panels_igs, openings_igs, output_igs, tolerance=0.001):
    """匹配一块或多块甲板并扣孔，返回孔的匹配、扣除及回读统计。"""
    if not math.isfinite(tolerance) or tolerance <= 0:
        raise ValueError("容差必须为有限正数，单位 mm。")
    panels_path, openings_path, output_path = (
        Path(path).resolve() for path in (panels_igs, openings_igs, output_igs)
    )
    if output_path in (panels_path, openings_path):
        raise ValueError("输出路径需要与两份输入分别指定。")
    for path in (panels_path, openings_path):
        if not path.is_file():
            raise FileNotFoundError(f"找不到输入文件：{path}")
    panels = load_panels(read_iges(panels_path), tolerance)
    openings = load_openings(read_iges(openings_path), tolerance)
    skipped = match_openings(panels, openings, tolerance)
    for panel in panels:
        cut_panel_openings(panel, openings, tolerance)

    output_path.parent.mkdir(parents=True, exist_ok=True)
    # 同目录创建文件并继承目标目录权限，回读通过后原子替换结果。
    pending = output_path.with_name(f".{output_path.stem}.{uuid4().hex}.pending.igs")
    pending.touch(exist_ok=False)
    try:
        writer = IGESControl_Writer("MM", 0)
        for panel in panels:
            if not writer.AddShape(panel["face"]):
                raise RuntimeError(f"无法导出甲板 #{panel['id']}。")
        if not writer.Write(str(pending)):
            raise RuntimeError("开孔 IGS 写入失败。")
        readback = verify_output(pending, panels, tolerance)
        pending.replace(output_path)
    finally:
        pending.unlink(missing_ok=True)

    return {
        "units": "mm", "skipped_opening_indices": skipped, "readback": readback,
        "panels": [
            {
                "panel_index": panel["id"], "center_mm": face_properties(panel["face"])[1],
                "matched_opening_indices": panel["opening_indices"],
                "new_openings": panel["new_openings"],
                "already_empty_indices": panel["already_empty_indices"],
                "inner_wires": len(inner_wires(panel["face"])),
                "removed_area_mm2": panel["area_before_mm2"] - area(panel["face"]),
                "opening_arc_radii_mm": hole_radii(panel["face"]),
            }
            for panel in panels
        ],
    }


def main():
    parser = argparse.ArgumentParser(description="自动匹配一块或多块平面甲板并按轮廓开孔。")
    parser.add_argument("--panels", type=Path, required=True)
    parser.add_argument("--openings", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--tol", type=float, default=0.001)
    args = parser.parse_args()
    report = apply_openings(args.panels, args.openings, args.output, args.tol)
    print(json.dumps(report, ensure_ascii=False, indent=2))
    print(f"开孔结果已通过回读检查：{args.output.resolve()}")


if __name__ == "__main__":
    main()
