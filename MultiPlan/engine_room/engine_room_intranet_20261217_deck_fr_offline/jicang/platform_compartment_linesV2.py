#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""在完整平台面上叠加舱室界线：两个 IGS 输入，一个 IGS 输出。

依赖：Python 3.9+、pythonocc-core 7.x；不依赖本项目、PyQt、pandas。

用法（在已经安装 pythonocc-core 的环境中运行）：
    python platform_compartment_lines.py chambers.igs platform.igs result.igs
    python platform_compartment_lines.py chambers.igs platform.igs result.igs --tol 0.001
    python platform_compartment_lines.py --self-test

约定：
* chambers.igs 是舱壁面集合，不要求构成封闭实体。
* platform.igs 必须包含恰好一个有效平面 Face，允许带孔和倾斜。
* 输入位于同一坐标系，IGES 文件头的单位必须正确；导入/输出统一为 mm。
* 求有限面的实际交线及共面重叠边界，不投影、不延长舱壁、不移动模型。
* 输出 = 原平台 Face + 独立的交线 Edge，不分割平台、不输出原舱壁。
* 共面时标出重叠区域的外边界和孔洞边界；仅共边时标出公共边段。
* 完全重合时标出平台边界；仅点接触不画线；无交线仍输出原平台。
* 重复和部分重合交线合并，交叉处可能分成数条 Edge。
* 本程序保留几何，不负责保留源文件的颜色、图层、名称或舱室编号。
* 在 CAD 中请启用曲线显示；界线不是刻槽，也不是平台拓扑中的分割边。

核心接口：imprint_platform_lines(chambers_path, platform_path, output_path)。
可用 --self-test 检查边界裁切、孔洞、重复线、斜面及共面重叠。
"""

from __future__ import annotations

import argparse
import json
import logging
import math
import os
from pathlib import Path
import sys
import tempfile

LOG = logging.getLogger("platform_lines")
OCC_IMPORT_ERROR = None

try:
    from OCC.Core.BRep import BRep_Builder, BRep_Tool
    from OCC.Core.BRepAlgoAPI import BRepAlgoAPI_Common, BRepAlgoAPI_Section
    from OCC.Core.BRepBndLib import brepbndlib
    from OCC.Core.BRepCheck import BRepCheck_Analyzer
    from OCC.Core.BRepGProp import brepgprop
    from OCC.Core.Bnd import Bnd_Box
    from OCC.Core.BOPAlgo import BOPAlgo_Builder
    from OCC.Core.GeomLib import GeomLib_IsPlanarSurface
    from OCC.Core.GProp import GProp_GProps
    from OCC.Core.IFSelect import IFSelect_RetDone
    from OCC.Core.IGESControl import IGESControl_Reader, IGESControl_Writer
    from OCC.Core.Interface import Interface_Static
    from OCC.Core.TopAbs import TopAbs_EDGE, TopAbs_FACE
    from OCC.Core.TopExp import TopExp_Explorer
    from OCC.Core.TopoDS import TopoDS_Compound, topods
    from OCC.Core.TopTools import TopTools_IndexedMapOfShape, TopTools_ListOfShape
except ImportError as exc:
    OCC_IMPORT_ERROR = str(exc)


def require_occ():
    if OCC_IMPORT_ERROR is not None:
        raise RuntimeError(
            "无法加载 pythonocc-core。请在原有 OCC/货舱开发环境运行本文件。\n"
            f"当前解释器：{sys.executable}\n详细原因：{OCC_IMPORT_ERROR}"
        )


def unique_subshapes(shape, kind):
    """按拓扑身份去重；不按端点去重，避免误删同端点的不同曲线。"""
    seen = TopTools_IndexedMapOfShape()
    explorer = TopExp_Explorer(shape, kind)
    result = []
    while explorer.More():
        item = explorer.Current()
        if not seen.Contains(item):
            seen.Add(item)
            result.append(topods.Face(item) if kind == TopAbs_FACE else topods.Edge(item))
        explorer.Next()
    return result


def read_iges(path):
    reader = IGESControl_Reader()
    # Reader 初始化翻译器参数后、TransferRoots 前设置内部单位。
    if not Interface_Static.SetCVal("xstep.cascade.unit", "MM"):
        raise RuntimeError("无法将 IGES 导入单位设为 MM。")
    if reader.ReadFile(str(path)) != IFSelect_RetDone:
        raise RuntimeError(f"读取 IGES 失败：{path}")
    if reader.TransferRoots() <= 0:
        raise RuntimeError(f"IGES 未成功转换任何几何：{path}")
    shape = reader.OneShape()
    if shape.IsNull():
        raise RuntimeError(f"IGES 返回空几何：{path}")
    return shape


def bounding_box(shape, tolerance):
    box = Bnd_Box()
    brepbndlib.Add(shape, box)
    box.Enlarge(tolerance)
    return box


def planar_surface(face, tolerance):
    # BRep_Tool.Surface(face) 返回应用了 Location 的曲面，保持世界坐标。
    # IGES 中几何上为平面的 BSpline 也可由此识别。
    check = GeomLib_IsPlanarSurface(BRep_Tool.Surface(face), tolerance)
    return check.Plan() if check.IsPlanar() else None


def same_plane(first, second, tolerance):
    return (
        second is not None
        and first.Axis().Direction().IsParallel(second.Axis().Direction(), 1e-10)
        and first.Distance(second.Location()) <= tolerance
    )


def edge_length(edge):
    properties = GProp_GProps()
    brepgprop.LinearProperties(edge, properties)
    return properties.Mass()


def surface_area(face):
    properties = GProp_GProps()
    brepgprop.SurfaceProperties(face, properties)
    return properties.Mass()


def normalize_edges(edges, tolerance):
    """只对交线做 General Fuse，合并重叠段，绝不把平台加入该操作。"""
    seen = TopTools_IndexedMapOfShape()
    distinct = []
    for edge in edges:
        if not seen.Contains(edge):
            seen.Add(edge)
            distinct.append(edge)
    edges = distinct
    if len(edges) < 2:
        return edges
    builder = BOPAlgo_Builder()
    builder.SetNonDestructive(True)
    builder.SetFuzzyValue(tolerance)
    for edge in edges:
        builder.AddArgument(edge)
    builder.Perform()
    if builder.HasErrors():
        raise RuntimeError("交线合并失败，未输出不完整结果。请检查舱壁或调整 --tol。")
    return [
        edge for edge in unique_subshapes(builder.Shape(), TopAbs_EDGE)
        if not BRep_Tool.Degenerated(edge) and edge_length(edge) > tolerance
    ]


def coplanar_overlap_edges(platform, wall, tolerance, wall_index):
    """获取有限共面重叠区域的边界，平台原面不参与修改。

    Face/Face Common 通常只返回二维公共区域；仅公共边段由后续
    Section 补充，不能把 Common 为空等同于两面完全无交集。
    """
    arguments, tools = TopTools_ListOfShape(), TopTools_ListOfShape()
    arguments.Append(platform)
    tools.Append(wall)
    common = BRepAlgoAPI_Common()
    common.SetArguments(arguments)
    common.SetTools(tools)
    common.SetNonDestructive(True)
    common.SetFuzzyValue(tolerance)
    common.Build()
    if not common.IsDone() or common.Shape().IsNull():
        raise RuntimeError(f"舱壁面 #{wall_index} 的共面重叠计算失败，未输出不完整结果。")
    overlap = common.Shape()
    return unique_subshapes(overlap, TopAbs_EDGE), len(unique_subshapes(overlap, TopAbs_FACE))


def _coplanar_wall_boundary(wall, platform, tolerance):
    """Clip the room's own edges, excluding perimeter created by the platform."""
    edges = []
    for edge in unique_subshapes(wall, TopAbs_EDGE):
        arguments, tools = TopTools_ListOfShape(), TopTools_ListOfShape()
        arguments.Append(edge)
        tools.Append(platform)
        common = BRepAlgoAPI_Common()
        common.SetArguments(arguments)
        common.SetTools(tools)
        common.SetNonDestructive(True)
        common.SetFuzzyValue(tolerance)
        common.Build()
        if not common.IsDone() or common.HasErrors():
            raise RuntimeError("无法核对共面舱室的实际边线。")
        edges.extend(unique_subshapes(common.Shape(), TopAbs_EDGE))
    return edges


def build_overlay(chambers_shape, platform_shape, tolerance=1e-4, *, structural_edges=None):
    """返回原平台、展示交线与统计，可另行收集实际舱壁边界。"""
    require_occ()
    if not math.isfinite(tolerance) or tolerance <= 0:
        raise ValueError("容差必须为有限正数，单位 mm。")
    platforms = unique_subshapes(platform_shape, TopAbs_FACE)
    if len(platforms) != 1:
        raise ValueError(f"平台 IGS 必须恰好包含一个面，当前检测到 {len(platforms)} 个。")
    platform = platforms[0]
    if not BRepCheck_Analyzer(platform).IsValid():
        raise ValueError("平台面无效，请先修复原始面及孔洞边界。")
    plane = planar_surface(platform, tolerance)
    if plane is None:
        raise ValueError("平台不是平面；此版本只处理平面平台，可倾斜、可带孔。")
    walls = unique_subshapes(chambers_shape, TopAbs_FACE)
    if not walls:
        raise ValueError("舱室 IGS 中没有面。线框无法定义舱壁，请导出舱壁面。")

    original_area = surface_area(platform)
    box = bounding_box(platform, tolerance)
    stats = {
        "wall_faces": len(walls),
        "bbox_skipped": 0,
        "coplanar_wall_indices": [],
        "coplanar_overlap_faces": 0,
        "intersecting_wall_faces": 0,
        "short_edges_skipped": 0,
        "raw_line_edges": 0,
        "line_edges": 0,
        "line_length_mm": 0.0,
        "platform_faces": 1,
        "platform_area_mm2": original_area,
        "tolerance_mm": tolerance,
    }
    lines, physical_boundaries = [], []
    for index, wall in enumerate(walls, start=1):
        if box.IsOut(bounding_box(wall, tolerance)):
            stats["bbox_skipped"] += 1
            continue
        if not BRepCheck_Analyzer(wall).IsValid():
            raise ValueError(f"舱壁面 #{index} 无效，已停止，避免漏画界线。")
        candidate_edges = []
        coplanar = same_plane(plane, planar_surface(wall, tolerance), tolerance)
        if coplanar:
            stats["coplanar_wall_indices"].append(index)
            overlap_edges, overlap_count = coplanar_overlap_edges(platform, wall, tolerance, index)
            candidate_edges.extend(overlap_edges)
            stats["coplanar_overlap_faces"] += overlap_count
            LOG.info("舱壁面 #%d 共面，检测到 %d 个重叠区域。", index, overlap_count)
        # 两个有限 Face 求交，自动尊重平台/舱壁边界以及平台孔洞。
        # 共面时仍计算 Section，补上只有一维公共边、没有二维重叠的情况。
        section = BRepAlgoAPI_Section(platform, wall, False)
        section.SetNonDestructive(True)
        section.SetFuzzyValue(tolerance)
        section.Approximation(False)
        section.ComputePCurveOn1(True)
        section.Build()
        if not section.IsDone() or section.Shape().IsNull():
            raise RuntimeError(f"舱壁面 #{index} 与平台求交失败，未输出不完整结果。")
        wall_lines = []
        section_edges = unique_subshapes(section.Shape(), TopAbs_EDGE)
        candidate_edges.extend(section_edges)
        if structural_edges is not None:
            physical_boundaries.extend(_coplanar_wall_boundary(wall, platform, tolerance)
                                       if coplanar else section_edges)
        for edge in candidate_edges:
            if BRep_Tool.Degenerated(edge) or edge_length(edge) <= tolerance:
                stats["short_edges_skipped"] += 1
            else:
                wall_lines.append(edge)
        if wall_lines:
            stats["intersecting_wall_faces"] += 1
            lines.extend(wall_lines)
        if index % 50 == 0:
            LOG.info("已处理 %d / %d 个舱壁面。", index, len(walls))

    stats["raw_line_edges"] = len(lines)
    lines = normalize_edges(lines, tolerance)
    if stats["raw_line_edges"] and not lines:
        raise RuntimeError("存在原始交线，但合并后为空，已停止输出。")
    if structural_edges is not None:
        valid_boundaries = [edge for edge in physical_boundaries
                            if not BRep_Tool.Degenerated(edge) and edge_length(edge) > tolerance]
        actual = normalize_edges(valid_boundaries, tolerance)
        structural_edges.extend(actual)
        stats["structural_line_edges"] = len(actual)
    stats["line_edges"] = len(lines)
    stats["line_length_mm"] = sum(edge_length(edge) for edge in lines)
    if not lines:
        LOG.warning("没有得到有效交线；输出将只包含原平台面。请核对坐标和舱壁范围。")
    if stats["short_edges_skipped"]:
        LOG.warning("忽略了 %d 条退化或长度不大于容差的交线。", stats["short_edges_skipped"])
    return platform, lines, stats


def write_overlay(platform, lines, output_path, overwrite=False):
    """先写同目录临时文件，写入成功后替换目标，避免留下半成品。"""
    output_path = Path(output_path)
    if output_path.exists() and not overwrite:
        raise FileExistsError(f"输出文件已存在：{output_path}；需要覆盖时加 --overwrite。")
    output_path.parent.mkdir(parents=True, exist_ok=True)
    writer = IGESControl_Writer("MM", 0)
    for index, shape in enumerate([platform] + list(lines)):
        if not writer.AddShape(shape):
            raise RuntimeError(f"IGES 写出器无法接受几何 #{index}（0 为平台）。")
    descriptor, temporary = tempfile.mkstemp(suffix=".igs", prefix="platform_lines_", dir=output_path.parent)
    os.close(descriptor)
    try:
        if not writer.Write(temporary) or Path(temporary).stat().st_size == 0:
            raise RuntimeError("IGES 写出失败。")
        if output_path.exists() and not overwrite:
            raise FileExistsError(f"输出文件已存在：{output_path}")
        os.replace(temporary, output_path)
    finally:
        if os.path.exists(temporary):
            os.unlink(temporary)


def imprint_platform_lines(chambers_path, platform_path, output_path,
                           tolerance=1e-4, overwrite=False):
    """文件级接口：两个 IGS 输入，一个含完整平台和交线的 IGS 输出。"""
    chambers_path, platform_path, output_path = [
        Path(path).expanduser().resolve()
        for path in (chambers_path, platform_path, output_path)
    ]
    for path in (chambers_path, platform_path):
        if not path.is_file():
            raise FileNotFoundError(f"输入文件不存在：{path}")
    if output_path in (chambers_path, platform_path):
        raise ValueError("输出路径不能与任一输入路径相同。")
    if output_path.exists() and not overwrite:
        raise FileExistsError(f"输出文件已存在：{output_path}；需要覆盖时加 --overwrite。")
    if not math.isfinite(tolerance) or tolerance <= 0:
        raise ValueError("容差必须为有限正数，单位 mm。")
    require_occ()
    LOG.info("读取平台：%s", platform_path)
    platform_shape = read_iges(platform_path)
    LOG.info("读取舱室：%s", chambers_path)
    chambers_shape = read_iges(chambers_path)
    platform, lines, stats = build_overlay(chambers_shape, platform_shape, tolerance)
    write_overlay(platform, lines, output_path, overwrite)
    stats["output"] = str(output_path)
    return stats


def self_test():
    """在 OCC 环境运行真实几何检查，不需要用户输入文件。"""
    require_occ()
    from OCC.Core.BRepBuilderAPI import (
        BRepBuilderAPI_MakeFace, BRepBuilderAPI_MakePolygon, BRepBuilderAPI_Transform,
    )
    from OCC.Core.gp import gp_Ax1, gp_Dir, gp_Pnt, gp_Trsf

    def wire(points):
        maker = BRepBuilderAPI_MakePolygon()
        for point in points:
            maker.Add(gp_Pnt(*point))
        maker.Close()
        return maker.Wire()

    def face(points, hole=None):
        maker = BRepBuilderAPI_MakeFace(wire(points))
        if hole:
            maker.Add(wire(hole))
        return maker.Face()

    def compound(shapes):
        builder = BRep_Builder()
        result = TopoDS_Compound()
        builder.MakeCompound(result)
        for shape in shapes:
            builder.Add(result, shape)
        return result

    def check(condition, message):
        if not condition:
            raise AssertionError(message)

    square = [(0, 0, 0), (10, 0, 0), (10, 10, 0), (0, 10, 0)]
    xwall = [(5, -5, -5), (5, 15, -5), (5, 15, 5), (5, -5, 5)]
    ywall = [(-5, 5, -5), (15, 5, -5), (15, 5, 5), (-5, 5, 5)]
    platform = face(square)
    cases = [
        ("十字及重复壁", platform, [face(xwall), face(ywall), face(xwall)], 20.0, 100.0),
        ("孔洞裁切", face(square, [(4, 4, 0), (4, 6, 0), (6, 6, 0), (6, 4, 0)]), [face(xwall)], 8.0, 96.0),
        ("部分重合及有限舱壁", platform, [
            face([(5, 1, -2), (5, 6, -2), (5, 6, 2), (5, 1, 2)]),
            face([(5, 4, -2), (5, 8, -2), (5, 8, 2), (5, 4, 2)]),
        ], 7.0, 100.0),
        ("不相交", platform, [face([(30, -5, -5), (30, 15, -5), (30, 15, 5), (30, -5, 5)])], 0.0, 100.0),
        ("共面完全重合", platform, [face(square)], 40.0, 100.0),
        ("共面部分重叠", platform, [face([(5, -5, 0), (15, -5, 0), (15, 5, 0), (5, 5, 0)])], 20.0, 100.0),
        ("共面面片在平台内部", platform, [face([(2, 2, 0), (8, 2, 0), (8, 8, 0), (2, 8, 0)])], 24.0, 100.0),
        ("共面仅公共边", platform, [face([(10, 2, 0), (15, 2, 0), (15, 8, 0), (10, 8, 0)])], 6.0, 100.0),
        ("共面覆盖带孔平台", face(square, [(4, 4, 0), (4, 6, 0), (6, 6, 0), (6, 4, 0)]), [
            face([(-1, -1, 0), (11, -1, 0), (11, 11, 0), (-1, 11, 0)]),
        ], 48.0, 96.0),
        ("共面面片完全在孔内", face(square, [(4, 4, 0), (4, 6, 0), (6, 6, 0), (6, 4, 0)]), [
            face([(4.2, 4.2, 0), (5.8, 4.2, 0), (5.8, 5.8, 0), (4.2, 5.8, 0)]),
        ], 0.0, 96.0),
        ("共面仅点接触", platform, [face([(10, 10, 0), (12, 10, 0), (12, 12, 0), (10, 12, 0)])], 0.0, 100.0),
    ]
    rotation = gp_Trsf()
    rotation.SetRotation(gp_Ax1(gp_Pnt(0, 0, 0), gp_Dir(1, 0, 0)), math.radians(30))
    rotated = lambda shape: BRepBuilderAPI_Transform(shape, rotation, True).Shape()
    cases.append(("斜平台", rotated(platform), [rotated(face(xwall))], 10.0, 100.0))
    with tempfile.TemporaryDirectory(prefix="platform_lines_test_") as directory:
        for number, (name, source, walls, expected_length, expected_area) in enumerate(cases):
            original, lines, stats = build_overlay(compound(walls), source)
            check(original.IsSame(unique_subshapes(source, TopAbs_FACE)[0]), f"{name}：替换了原平台")
            check(math.isclose(surface_area(original), expected_area, abs_tol=1e-6), f"{name}：平台面积变化")
            check(math.isclose(stats["line_length_mm"], expected_length, abs_tol=1e-5), f"{name}：交线长度错误 {stats}")
            output = Path(directory) / f"case_{number}.igs"
            write_overlay(original, lines, output)
            restored = read_iges(output)
            restored_faces = unique_subshapes(restored, TopAbs_FACE)
            check(len(restored_faces) == 1, f"{name}：输出平台被切分或混入舱壁")
            check(math.isclose(surface_area(restored_faces[0]), expected_area, abs_tol=1e-5), f"{name}：导出面积变化")
            # 忽略面内部的边，只统计独立叠加曲线。
            explorer = TopExp_Explorer(restored, TopAbs_EDGE, TopAbs_FACE)
            restored_length = 0.0
            while explorer.More():
                restored_length += edge_length(topods.Edge(explorer.Current()))
                explorer.Next()
            check(math.isclose(restored_length, expected_length, abs_tol=1e-5), f"{name}：导出独立曲线丢失或重复")
            print(f"PASS {name}")
    print(f"全部 {len(cases)} 个几何和 IGES 往返检查通过。")


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("chambers", nargs="?", help="舱室舱壁面 IGS")
    parser.add_argument("platform", nargs="?", help="单个平台面 IGS")
    parser.add_argument("output", nargs="?", help="输出 IGS")
    parser.add_argument("--tol", type=float, default=1e-4, help="几何容差，mm，默认 0.0001")
    parser.add_argument("--overwrite", action="store_true", help="允许覆盖输出文件（始终禁止覆盖输入）")
    parser.add_argument("--self-test", action="store_true", help="执行内置几何及 IGES 往返检查")
    parser.add_argument("--debug", action="store_true", help="发生错误时打印完整堆栈")
    args = parser.parse_args(argv)
    if args.self_test and any((args.chambers, args.platform, args.output)):
        parser.error("--self-test 单独使用，不接受输入输出文件。")
    if not args.self_test and not all((args.chambers, args.platform, args.output)):
        parser.error("请提供舱室、平台、输出三个文件路径。")
    logging.basicConfig(level=logging.INFO, format="%(levelname)s: %(message)s")
    try:
        if args.self_test:
            self_test()
        else:
            stats = imprint_platform_lines(args.chambers, args.platform, args.output, args.tol, args.overwrite)
            print(json.dumps(stats, ensure_ascii=False, indent=2))
        return 0
    except Exception as exc:
        LOG.error("%s", exc, exc_info=args.debug)
        return 1


if __name__ == "__main__":
    sys.exit(main())
