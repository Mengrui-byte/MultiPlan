#!/usr/bin/env python3
"""将 OCX 舱室的 NURBS 边界面转换为毫米单位的 IGES。

需要 pythonocc-core。本机可使用：
  /Applications/FreeCAD.app/Contents/Resources/bin/python ocx_to_iges.py

也可指定输入、输出：
  python ocx_to_iges.py input.3docx -o output.igs

支持本次文件的 CompartmentFace / NURBSSurface / NURBS3D 结构。
按 FaceBoundaryCurve 裁剪曲面；任何面转换失败时不导出缺面的 IGES。
逐舱缝合并统一朝向，输出封闭的舱室体积；不推断板厚或开孔。
"""

from __future__ import annotations

import argparse
from collections import Counter
import hashlib
import json
import math
import re
from pathlib import Path
import sys
import tempfile
import xml.etree.ElementTree as ET

DEFAULT_INPUT = Path(
    "/Users/mengrui/Library/Containers/com.tencent.xinWeChat/Data/Documents/"
    "xwechat_files/wxid_zg049entv1bz22_2d70/msg/file/2026-09/"
    "No.5and6_Cargo Hold Structure1_arrangement1.3docx"
)
DEFAULT_OUTPUT = Path(__file__).resolve().parent / "output" / "cargo_hold_original.igs"


def required(element, path):
    child = element.find(path)
    if child is None:
        raise ValueError(f"{element.get('id', element.tag)} 缺少 {path}")
    return child


def finite_numbers(value):
    values = [float(x) for x in value.split()]
    if not values or not all(math.isfinite(x) for x in values):
        raise ValueError("坐标/节点必须是有限数值")
    return values


def unit_scale(unit):
    # Um 在此 OCX 的 UnitsML 中明确表示 meter，不是微米。
    scales = {"Um": 1000.0, "m": 1000.0, "meter": 1000.0,
              "mm": 1.0, "Umm": 1.0, "cm": 10.0}
    if unit not in scales:
        raise ValueError(f"不支持的长度单位 {unit!r}")
    return scales[unit]


def control_points(element):
    points, weights = [], []
    for cp in required(element, "{*}ControlPtList"):
        if cp.tag.split("}")[-1] != "ControlPoint":
            raise ValueError(f"不支持的控制点节点 {cp.tag}")
        coords = finite_numbers(cp.attrib["coordinates"])
        if len(coords) != 3:
            raise ValueError("ControlPoint 必须有三个坐标")
        scale = unit_scale(cp.get("unit"))
        weight = float(cp.get("weight", "1"))
        if not math.isfinite(weight) or weight <= 0:
            raise ValueError("NURBS 权重必须为有限正数")
        points.append(tuple(x * scale for x in coords))
        weights.append(weight)
    return points, weights


def knot_data(element, props_name, knots_name):
    props = required(element, "{*}" + props_name)
    degree = int(props.attrib["degree"])
    count = int(props.attrib["numCtrlPts"])
    values = finite_numbers(required(element, "{*}" + knots_name).attrib["value"])
    if len(values) != int(props.attrib["numKnots"]):
        raise ValueError("numKnots 与节点向量长度不一致")
    if degree < 1 or count <= degree or len(values) != count + degree + 1:
        raise ValueError("不支持的 NURBS 阶次/控制点/节点数量（要求非周期 B 样条）")
    if any(a > b for a, b in zip(values, values[1:])):
        raise ValueError("节点向量必须单调不减")
    knots, mults = [], []
    for value in values:
        if knots and value == knots[-1]:
            mults[-1] += 1
        else:
            knots.append(value)
            mults.append(1)
    return degree, count, knots, mults


def load_occ():
    # 延迟加载，普通 Python 也能使用 --help 和解析工具函数。
    try:
        from OCC.Core import BRep, BRepBndLib, BRepBuilderAPI, BRepCheck, BRepGProp
        from OCC.Core import Geom, GProp, IGESControl, IFSelect, ShapeFix, BRepLib
        from OCC.Core import TColgp, TColStd, TopAbs, TopExp, TopoDS, Bnd, gp
    except ImportError as exc:
        raise RuntimeError(
            "当前 Python 缺少 pythonocc-core。此 Mac 请使用 "
            "/Applications/FreeCAD.app/Contents/Resources/bin/python 运行脚本。"
        ) from exc
    return locals()


def array(values, cls):
    result = cls(1, len(values))
    for i, value in enumerate(values, 1):
        result.SetValue(i, value)
    return result


def build_surface(element, occ):
    ud, nu, uk, um = knot_data(element, "U_NURBSproperties", "UknotVector")
    vd, nv, vk, vm = knot_data(element, "V_NURBSproperties", "VknotVector")
    points, weights = control_points(element)
    if len(points) != nu * nv:
        raise ValueError("曲面控制点数量与 U/V 维度不一致")
    poles = occ["TColgp"].TColgp_Array2OfPnt(1, nu, 1, nv)
    ws = occ["TColStd"].TColStd_Array2OfReal(1, nu, 1, nv)
    # OCX 列表中 U 变化最快，不能按相反顺序重排。
    for v in range(nv):
        for u in range(nu):
            index = v * nu + u
            poles.SetValue(u + 1, v + 1, occ["gp"].gp_Pnt(*points[index]))
            ws.SetValue(u + 1, v + 1, weights[index])
    real = occ["TColStd"].TColStd_Array1OfReal
    integer = occ["TColStd"].TColStd_Array1OfInteger
    return occ["Geom"].Geom_BSplineSurface(
        poles, ws, array(uk, real), array(vk, real),
        array(um, integer), array(vm, integer), ud, vd, False, False,
    )


def build_curve(element, occ):
    degree, count, knots, mults = knot_data(element, "NURBSproperties", "KnotVector")
    points, weights = control_points(element)
    if len(points) != count:
        raise ValueError("边界曲线控制点数量不一致")
    return occ["Geom"].Geom_BSplineCurve(
        array([occ["gp"].gp_Pnt(*p) for p in points], occ["TColgp"].TColgp_Array1OfPnt),
        array(weights, occ["TColStd"].TColStd_Array1OfReal),
        array(knots, occ["TColStd"].TColStd_Array1OfReal),
        array(mults, occ["TColStd"].TColStd_Array1OfInteger), degree, False,
    )


def boundary_loops(element, tolerance):
    """把一个 FaceBoundaryCurve 拆成若干闭环。

    带孔的舱室面（例如舱壁外框 + 开口）在 OCX 里仍只有一条 NURBS3D：外轮廓走完
    回到起点，接着一段“连接段”跳到内轮廓，再走一圈内轮廓。因此判据不是
    “整条曲线首尾重合”，而是“同一个角点再次出现即为相邻两环的分界”。

    返回 (degree, points, corner_indices, corner_params, loops)；
    loops 里每项是角点序号列表，最后一个环若未回到自身起点，用一条直线收口。
    """
    degree, count, knots, mults = knot_data(element, "NURBSproperties", "KnotVector")
    points, _ = control_points(element)
    indices, params, acc = [], [], 0
    for value, mult in zip(knots, mults):
        acc += mult
        indices.append(min(acc - degree - 1, count - 1))
        params.append(value)
    loops, start = [], 0
    while start < len(indices):
        group = [start]
        cursor = start + 1
        closed = False
        while cursor < len(indices):
            group.append(cursor)
            if any(math.dist(points[indices[earlier]], points[indices[cursor]]) <= tolerance
                   for earlier in group[:-1]):
                closed = True
                break
            cursor += 1
        loops.append(group)
        # 环闭合后紧跟的一段是连到下一环的连接段，跳过它
        start = cursor + 1 if closed else len(indices)
    return degree, points, indices, params, loops


def _loop_closed(points, loop, indices, tolerance):
    return math.dist(points[indices[loop[0]]], points[indices[loop[-1]]]) <= tolerance


def build_face(element, occ, tolerance):
    geometry = required(element, "{*}UnboundedGeometry")
    boundary = required(element, "{*}FaceBoundaryCurve")
    if boundary.get('igesExplicitLoops') == 'true':
        surface = build_surface(required(geometry, "{*}NURBSSurface"), occ)
        return _build_explicit_face(surface, boundary, occ, tolerance)
    if len(geometry) != 1 or len(boundary) != 1:
        raise ValueError("此转换器要求单一 NURBS 曲面和单一闭合 NURBS 边界")
    surface = build_surface(required(geometry, "{*}NURBSSurface"), occ)
    curve_element = required(boundary, "{*}NURBS3D")
    curve = build_curve(curve_element, occ)
    degree, points, indices, params, loops = boundary_loops(curve_element, tolerance)
    if len(loops) > 1:
        return _build_face_with_holes(surface, curve, loops, indices, params, points,
                                      occ, tolerance)
    gap = curve.StartPoint().Distance(curve.EndPoint())
    if gap > tolerance:
        raise ValueError(f"边界未闭合，端点间距 {gap:.6g} mm")
    # 在 C0 转角处分边，保持原始 B 样条几何，避免把整圈折角作为一条边。
    breaks = [curve.FirstParameter()]
    for i in range(2, curve.NbKnots()):
        if curve.Multiplicity(i) >= curve.Degree():
            breaks.append(curve.Knot(i))
    breaks.append(curve.LastParameter())
    # 外轮廓必须有正确的 UV 方向；源文件未提供一致的轮廓朝向。
    for reverse in (False, True):
        wire_builder = occ["BRepBuilderAPI"].BRepBuilderAPI_MakeWire()
        for first, last in zip(breaks, breaks[1:]):
            edge_builder = occ["BRepBuilderAPI"].BRepBuilderAPI_MakeEdge(curve, first, last)
            if not edge_builder.IsDone():
                raise ValueError("无法构造边界边")
            wire_builder.Add(edge_builder.Edge())
        if not wire_builder.IsDone():
            raise ValueError("无法构造闭合边界线框")
        wire = wire_builder.Wire()
        if reverse:
            wire.Reverse()
        maker = occ["BRepBuilderAPI"].BRepBuilderAPI_MakeFace(surface, wire, False)
        if not maker.IsDone():
            continue
        fixer = occ["ShapeFix"].ShapeFix_Face(maker.Face())
        fixer.SetPrecision(min(tolerance, 0.001))
        fixer.SetMaxTolerance(tolerance)
        # 不允许以曲面的自然参数边界补面，否则可能导出外轮廓的补集。
        fixer.SetFixAddNaturalBoundMode(0)
        fixer.Perform()
        face = fixer.Face()
        if not face.IsNull() and occ["BRepCheck"].BRepCheck_Analyzer(face).IsValid():
            wires = occ["TopExp"].TopExp_Explorer(face, occ["TopAbs"].TopAbs_WIRE)
            count = 0
            while wires.More():
                count += 1
                wires.Next()
            if count == 1:
                return face
    raise ValueError("裁剪后的曲面未通过 OCC 有效性检查")


def _build_explicit_face(surface, boundary, occ, tolerance):
    """Build independently stored IGES trim loops in outer-first order."""
    api = occ["BRepBuilderAPI"]
    wires = []
    for element in boundary.findall('{*}NURBS3D'):
        curve = build_curve(element, occ)
        if curve.StartPoint().Distance(curve.EndPoint()) > tolerance:
            raise ValueError("IGES 裁剪环未闭合")
        params = [curve.FirstParameter()]
        params.extend(curve.Knot(i) for i in range(2, curve.NbKnots())
                      if curve.Multiplicity(i) >= curve.Degree())
        params.append(curve.LastParameter())
        wire = api.BRepBuilderAPI_MakeWire()
        for start, end in zip(params, params[1:]):
            wire.Add(api.BRepBuilderAPI_MakeEdge(curve, start, end).Edge())
        if not wire.IsDone():
            raise ValueError("无法重建 IGES 裁剪环")
        wires.append(wire.Wire())
    if not wires:
        raise ValueError("IGES 面缺少裁剪环")
    for reverse in (False, True):
        outer = wires[0].Reversed() if reverse else wires[0]
        maker = api.BRepBuilderAPI_MakeFace(surface, occ["TopoDS"].topods.Wire(outer), False)
        if not maker.IsDone():
            continue
        fixer = occ["ShapeFix"].ShapeFix_Face(maker.Face())
        for hole in wires[1:]:
            fixer.Add(hole)
        fixer.SetPrecision(min(tolerance, 0.001))
        fixer.SetMaxTolerance(tolerance)
        fixer.SetFixAddNaturalBoundMode(0)
        fixer.Perform()
        face = fixer.Face()
        if face.IsNull():
            continue
        explorer = occ["TopExp"].TopExp_Explorer(face, occ["TopAbs"].TopAbs_WIRE)
        count = 0
        while explorer.More():
            count += 1
            explorer.Next()
        if count == len(wires):
            area = occ["GProp"].GProp_GProps()
            occ["BRepGProp"].brepgprop.SurfaceProperties(face, area)
            if abs(area.Mass()) > 0:
                return face  # The assembled solid is validated after sewing.
    raise ValueError("IGES 裁剪面未能保留全部轮廓")


def _build_face_with_holes(surface, curve, loops, indices, params, points, occ, tolerance):
    """按“外轮廓 + 内孔”建面：环间连接段不参与面边界，内环未回到起点时用直线收口。"""
    wires = []
    for loop in loops:
        builder = occ["BRepBuilderAPI"].BRepBuilderAPI_MakeWire()
        for first, last in zip(loop, loop[1:]):
            edge = occ["BRepBuilderAPI"].BRepBuilderAPI_MakeEdge(curve, params[first], params[last])
            if not edge.IsDone():
                raise ValueError("无法构造边界边")
            builder.Add(edge.Edge())
        if not _loop_closed(points, loop, indices, tolerance):
            # 内轮廓最后一个角点没有回到本环起点：按源文件约定用一条直线边收口
            builder.Add(occ["BRepBuilderAPI"].BRepBuilderAPI_MakeEdge(
                occ["gp"].gp_Pnt(*points[indices[loop[-1]]]),
                occ["gp"].gp_Pnt(*points[indices[loop[0]]])).Edge())
        if not builder.IsDone():
            raise ValueError("无法构造闭合边界线框")
        wire = builder.Wire()
        if not wire.Closed():
            raise ValueError("边界环未闭合")
        probes = occ["GProp"].GProp_GProps()
        occ["BRepGProp"].brepgprop.SurfaceProperties(wire, probes)
        wires.append((abs(probes.Mass()), wire))
    if len(wires) < 2:
        raise ValueError("多环边界只解析出 1 个环")
    wires.sort(key=lambda item: -item[0])
    maker = occ["BRepBuilderAPI"].BRepBuilderAPI_MakeFace(surface, wires[0][1], False)
    if not maker.IsDone():
        raise ValueError("无法以最外环建面")
    fixer = occ["ShapeFix"].ShapeFix_Face(maker.Face())
    for _, hole in wires[1:]:
        fixer.Add(hole)
    fixer.SetPrecision(min(tolerance, 0.001))
    fixer.SetMaxTolerance(tolerance)
    fixer.SetFixAddNaturalBoundMode(0)
    fixer.Perform()
    face = fixer.Face()
    if face.IsNull():
        raise ValueError("带孔面构造失败")
    explorer = occ["TopExp"].TopExp_Explorer(face, occ["TopAbs"].TopAbs_WIRE)
    found = 0
    while explorer.More():
        found += 1
        explorer.Next()
    if found != len(wires):
        raise ValueError(f"带孔面 wire 数不符：期望 {len(wires)}，实际 {found}")
    area = occ["GProp"].GProp_GProps()
    occ["BRepGProp"].brepgprop.SurfaceProperties(face, area)
    if abs(area.Mass()) <= 0:
        raise ValueError("带孔面面积为零")
    return face


def shape_summary(shape, occ):
    explorer = occ["TopExp"].TopExp_Explorer(shape, occ["TopAbs"].TopAbs_FACE)
    count = 0
    while explorer.More():
        count += 1
        explorer.Next()
    box = occ["Bnd"].Bnd_Box()
    occ["BRepBndLib"].brepbndlib.AddOptimal(shape, box, False, False)
    props = occ["GProp"].GProp_GProps()
    area_integration_error = occ["BRepGProp"].brepgprop.SurfaceProperties(shape, props, 1e-8)
    volume = occ["GProp"].GProp_GProps()
    volume_integration_error = occ["BRepGProp"].brepgprop.VolumeProperties(shape, volume, 1e-8)
    return {"faces": count, "valid": occ["BRepCheck"].BRepCheck_Analyzer(shape).IsValid(),
            "volume_mm3": volume.Mass(),
            "center_of_mass_mm": list(volume.CentreOfMass().Coord()),
            "area_integration_error": area_integration_error,
            "volume_integration_error": volume_integration_error,
            "area_mm2": props.Mass(), "bounds_mm": list(box.Get())}


def closed_solid(faces, occ, tolerance, repair=False, diagnostics=None):
    """逐舱缝合，拒绝开口或非流形模型，并将所有壳统一朝向外部。"""
    sewing = occ["BRepBuilderAPI"].BRepBuilderAPI_Sewing(tolerance)
    for face in faces:
        sewing.Add(face)
    sewing.Perform()
    if sewing.NbFreeEdges() or sewing.NbMultipleEdges():
        raise ValueError(f"舱室未封闭：自由边 {sewing.NbFreeEdges()}，非流形边 {sewing.NbMultipleEdges()}")
    explorer = occ["TopExp"].TopExp_Explorer(sewing.SewedShape(), occ["TopAbs"].TopAbs_SHELL)
    shells = []
    while explorer.More():
        shells.append(occ["TopoDS"].topods.Shell(explorer.Current()))
        explorer.Next()
    if len(shells) != 1 or not shells[0].Closed():
        raise ValueError(f"要求一个封闭壳，实际得到 {len(shells)} 个壳")
    solid = occ["BRepBuilderAPI"].BRepBuilderAPI_MakeSolid(shells[0]).Solid()
    if not occ["BRepLib"].breplib.OrientClosedSolid(solid):
        raise ValueError("无法统一舱室内外朝向")
    summary = shape_summary(solid, occ)
    if not summary["valid"] and repair:
        fixer = occ["ShapeFix"].ShapeFix_Shape(solid)
        fixer.SetPrecision(min(tolerance, 0.001))
        fixer.SetMaxTolerance(tolerance)
        fixer.Perform()
        explorer = occ["TopExp"].TopExp_Explorer(fixer.Shape(), occ["TopAbs"].TopAbs_SOLID)
        repaired = []
        while explorer.More():
            repaired.append(occ["TopoDS"].topods.Solid(explorer.Current()))
            explorer.Next()
        if len(repaired) != 1:
            raise ValueError("拓扑修复改变了舱室实体数量")
        candidate = repaired[0]
        explorer = occ["TopExp"].TopExp_Explorer(candidate, occ["TopAbs"].TopAbs_SHELL)
        repaired_shells = []
        while explorer.More():
            repaired_shells.append(explorer.Current())
            explorer.Next()
        if len(repaired_shells) != 1 or not repaired_shells[0].Closed():
            raise ValueError("拓扑修复未保留单个封闭壳")
        if not occ["BRepLib"].breplib.OrientClosedSolid(candidate):
            raise ValueError("修复后的舱室无法统一朝向")
        checked = shape_summary(candidate, occ)
        if checked["faces"] != summary["faces"]:
            raise ValueError("拓扑修复改变了舱室边界面数量")
        if diagnostics is not None:
            diagnostics["topology_repair"] = {"applied": True, "before": summary, "after": checked,
                                               "configured_max_tolerance_mm": tolerance}
        solid, summary = candidate, checked
    if not summary["valid"] or summary["volume_mm3"] <= 0:
        raise ValueError("舱室实体无效或体积非正")
    return solid


def mirror_y(solid, occ):
    transform = occ["gp"].gp_Trsf()
    transform.SetMirror(occ["gp"].gp_Ax2(occ["gp"].gp_Pnt(0, 0, 0), occ["gp"].gp_Dir(0, 1, 0)))
    result = occ["BRepBuilderAPI"].BRepBuilderAPI_Transform(solid, transform, True).Shape()
    result = occ["TopoDS"].topods.Solid(result)
    if not occ["BRepLib"].breplib.OrientClosedSolid(result):
        raise ValueError("镜像舱室朝向修复失败")
    return result


def source_mirror_error(first, second):
    """核对源文件的曲面/曲线控制点集合；不依赖两个舱室的面排列顺序。"""
    maximum = 0.0
    for kind in ("NURBSSurface", "NURBS3D"):
        nodes_a, nodes_b = first.findall(".//{*}" + kind), second.findall(".//{*}" + kind)
        if len(nodes_a) != len(nodes_b):
            return math.inf
        def properties(nodes):
            return Counter(tuple(sorted(e.attrib.items())) for n in nodes for e in n
                           if "properties" in e.tag)
        if properties(nodes_a) != properties(nodes_b):
            return math.inf
        a = [(x, -y, z) for n in nodes_a for x, y, z in control_points(n)[0]]
        b = [p for n in nodes_b for p in control_points(n)[0]]
        if len(a) != len(b):
            return math.inf
        # 列表按坐标排序后的配对可受微小舍入扰动影响，按坐标桶匹配近邻。
        buckets = {}
        grid = 0.01
        # 闭合曲线起点可不同，首尾控制点重复次数不作为几何差异。
        for source, target in ((a, b), (b, a)):
            buckets = {}
            for p in target:
                key = tuple(math.floor(v / grid) for v in p)
                buckets.setdefault(key, []).append(p)
            for p in source:
                key = tuple(math.floor(v / grid) for v in p)
                candidates = []
                for dx in (-1, 0, 1):
                    for dy in (-1, 0, 1):
                        for dz in (-1, 0, 1):
                            k = (key[0]+dx, key[1]+dy, key[2]+dz)
                            candidates.extend(math.dist(p, q) for q in buckets.get(k, []))
                if not candidates:
                    return math.inf
                maximum = max(maximum, min(candidates))
    return maximum


def enforce_source_symmetry(compartments, solids, records, occ):
    by_name = {}
    pairs = []
    for i, comp in enumerate(compartments):
        name = re.sub(r"[^A-Z0-9]", "", comp.get("name", "").upper())
        by_name[name] = i
    for name, i in by_name.items():
        if not name.endswith("P") or name[:-1]+"S" not in by_name:
            continue
        j = by_name[name[:-1]+"S"]
        error = source_mirror_error(compartments[i], compartments[j])
        if error > 0.01:
            raise ValueError(f"{name} 的源数据不满足 0.01 mm 镜像核对条件，拒绝强行对称化")
        solids[j] = mirror_y(solids[i], occ)
        records[j]["solid"] = shape_summary(solids[j], occ)
        records[j]["mirrored_from"] = records[i]["name"]
        pairs.append({"positive_index": i, "negative_index": j,
                      "source_control_point_error_mm": error})
    if not pairs:
        raise ValueError("没有找到名称以 P/S 配对且源数据满足对称关系的舱室")
    return pairs


def convert(input_path, output_path, tolerance=None, symmetrize=False,
            repair_shapes=False, roundtrip_relative_limit=1e-5):
    input_path, output_path = Path(input_path).resolve(), Path(output_path).resolve()
    if input_path == output_path:
        raise ValueError("输出文件不能覆盖输入文件")
    root = ET.parse(input_path).getroot()
    compartments = root.findall(".//{*}Compartment")
    total = len(root.findall(".//{*}CompartmentFace"))
    if not compartments or not total:
        raise ValueError("输入文件没有舱室边界面 CompartmentFace")
    if tolerance is None:
        node = root.find(".//{*}DistanceTolerance")
        tolerance = (float(node.attrib["numericvalue"]) * unit_scale(node.get("unit"))
                     if node is not None else 1.0)
    if not math.isfinite(tolerance) or tolerance <= 0:
        raise ValueError("容差必须为有限正数，单位毫米")
    if not math.isfinite(roundtrip_relative_limit) or not 0 < roundtrip_relative_limit <= 0.001:
        raise ValueError("回读相对误差上限必须在 (0, 0.001] 内")
    occ = load_occ()
    builder = occ["BRep"].BRep_Builder()
    compound = occ["TopoDS"].TopoDS_Compound()
    builder.MakeCompound(compound)
    report = {"input": str(input_path), "output": str(output_path), "unit": "mm",
              "tolerance_mm": tolerance, "source_faces": total,
              "repair_shapes": repair_shapes, "roundtrip_relative_limit": roundtrip_relative_limit,
              "input_sha256": hashlib.sha256(input_path.read_bytes()).hexdigest(),
              "source_inventory": {tag: len(root.findall(".//{*}" + tag)) for tag in
                                   ("Compartment", "CompartmentFace", "Panel", "CutBy", "InnerContour", "Hole2DContour")},
              "compartments": [], "errors": []}
    processed = 0
    solids = []
    for compartment in compartments:
        name = compartment.get("name", compartment.get("id", ""))
        nodes = compartment.findall(".//{*}CompartmentFace")
        record = {"name": name, "source_faces": len(nodes), "converted_faces": 0}
        compartment_faces = []
        for node in nodes:
            try:
                face = build_face(node, occ, tolerance)
                compartment_faces.append(face)
                record["converted_faces"] += 1
            except Exception as exc:
                report["errors"].append({"compartment": name, "face_id": node.get("id"),
                                         "error": str(exc)})
            processed += 1
        if record["converted_faces"] == len(nodes):
            try:
                solid = closed_solid(compartment_faces, occ, tolerance, repair_shapes, record)
                solids.append(solid)
                record["solid"] = shape_summary(solid, occ)
            except Exception as exc:
                report["errors"].append({"compartment": name, "error": str(exc)})
        report["compartments"].append(record)
        print(f"[{processed}/{total}] {name}: {record['converted_faces']}/{len(nodes)}", flush=True)
    output_path.parent.mkdir(parents=True, exist_ok=True)
    if processed != total:
        report["errors"].append({"error": "存在未归属舱室或重复归属的边界面"})
    if report["errors"]:
        details = json.dumps(report["errors"], ensure_ascii=False)
        raise RuntimeError(f"{len(report['errors'])} 个转换错误，未导出 IGES：{details}")
    if symmetrize:
        report["mirror_pairs"] = enforce_source_symmetry(compartments, solids, report["compartments"], occ)
    for solid in solids:
        builder.Add(compound, solid)
    report["before_export"] = shape_summary(compound, occ)
    # 先导出临时文件并回读验证，成功后才替换最终结果。
    with tempfile.TemporaryDirectory(prefix="ocx_iges_") as tmp:
        temporary = Path(tmp) / "model.igs"
        writer = occ["IGESControl"].IGESControl_Writer("MM", 1)
        if not all(writer.AddShape(solid) for solid in solids) or not writer.Write(str(temporary)):
            raise RuntimeError("IGES 写出失败")
        reader = occ["IGESControl"].IGESControl_Reader()
        if reader.ReadFile(str(temporary)) != occ["IFSelect"].IFSelect_RetDone:
            raise RuntimeError("IGES 回读失败")
        reader.TransferRoots()
        report["after_import"] = shape_summary(reader.OneShape(), occ)
        explorer = occ["TopExp"].TopExp_Explorer(reader.OneShape(), occ["TopAbs"].TopAbs_SOLID)
        imported_solids = 0
        while explorer.More():
            imported_solids += 1
            explorer.Next()
        report["closed_solids"] = imported_solids
        if imported_solids != len(compartments):
            raise RuntimeError(f"IGES 回读实体数错误：{imported_solids}")
        before, after = report["before_export"], report["after_import"]
        if after["faces"] != total or not after["valid"]:
            raise RuntimeError(f"IGES 回读面数或几何有效性不符合预期：{after}")
        area_error = abs(after["area_mm2"] - before["area_mm2"]) / max(before["area_mm2"], 1.0)
        report["roundtrip_relative_area_error"] = area_error
        if area_error > roundtrip_relative_limit:
            raise RuntimeError(f"IGES 回读面积变化过大：{area_error:.6g}")
        output_path.write_bytes(temporary.read_bytes())
        report["output_sha256"] = hashlib.sha256(temporary.read_bytes()).hexdigest()
    print(f"完成：{output_path}\n{total} 个曲面，单位 mm，回读检查通过。")
    return report


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("input", nargs="?", type=Path, default=DEFAULT_INPUT, help="输入 OCX XML/.3docx")
    parser.add_argument("-o", "--output", type=Path, help="输出 .igs（默认写入脚本旁 output 目录）")
    parser.add_argument("--tolerance-mm", type=float, help="几何修复容差；默认读取源文件 DistanceTolerance")
    parser.add_argument("--symmetrize", action="store_true", help="源控制点核对通过后，用 P 侧镜像生成 S 侧")
    parser.add_argument("--repair-topology", action="store_true", help="在现有容差内修复缝合后的拓扑，仍检查封闭性与面数")
    parser.add_argument("--roundtrip-relative-limit", type=float, default=1e-5)
    args = parser.parse_args()
    output = args.output or (DEFAULT_OUTPUT if args.input.resolve() == DEFAULT_INPUT.resolve()
                             else DEFAULT_OUTPUT.with_name(args.input.stem + ".igs"))
    try:
        convert(args.input, output, args.tolerance_mm, args.symmetrize,
                args.repair_topology, args.roundtrip_relative_limit)
    except Exception as exc:
        print(f"转换失败：{exc}", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
