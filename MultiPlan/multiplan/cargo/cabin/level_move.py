#!/usr/bin/env python3
"""调整 IGES 中指定水平层，联动相邻曲面，保留每个舱室的封闭性。

默认将 Z=2300 mm 改为 2380 mm，模型底部和顶部保持原高度。
只改变 Z，X/Y 不变；上下区域分别做连续的仿射拉伸/压缩。
需要 pythonocc-core，以及本目录的 ocx_to_iges.py。
"""
from __future__ import annotations

import argparse
import hashlib
import json
import math
from pathlib import Path
import sys
import tempfile

from multiplan.cargo.cabin.ocx_to_iges import closed_solid, load_occ, shape_summary, mirror_y

DEFAULT_INPUT = Path(__file__).resolve().parent / "output/cargo_hold_original.igs"


def shapes_of_type(shape, kind, occ):
    explorer = occ["TopExp"].TopExp_Explorer(shape, kind)
    shapes = []
    while explorer.More():
        shapes.append(explorer.Current())
        explorer.Next()
    return shapes


def bounds(shape, occ):
    box = occ["Bnd"].Bnd_Box()
    occ["BRepBndLib"].brepbndlib.AddOptimal(shape, box, False, False)
    return box.Get()


def read_solids(path, occ):
    reader = occ["IGESControl"].IGESControl_Reader()
    if reader.ReadFile(str(path)) != occ["IFSelect"].IFSelect_RetDone:
        raise ValueError(f"IGES 读取失败：{path}")
    reader.TransferRoots()
    model = reader.OneShape()
    solids = shapes_of_type(model, occ["TopAbs"].TopAbs_SOLID, occ)
    if not solids:
        raise ValueError("输入 IGES 没有封闭实体。请先运行 ocx_to_iges.py 逐舱缝合并导出 BRep IGES。")
    if len(shapes_of_type(model, occ["TopAbs"].TopAbs_FACE, occ)) != sum(
        len(shapes_of_type(s, occ["TopAbs"].TopAbs_FACE, occ)) for s in solids
    ):
        raise ValueError("输入含舱室实体之外的独立曲面，拒绝忽略这些曲面")
    for i, solid in enumerate(solids, 1):
        shells = shapes_of_type(solid, occ["TopAbs"].TopAbs_SHELL, occ)
        if len(shells) != 1 or not shells[0].Closed():
            raise ValueError(f"第 {i} 个舱室必须恰好含一个封闭壳（不支持内置空腔壳）")
        if not occ["BRepCheck"].BRepCheck_Analyzer(solid).IsValid():
            raise ValueError(f"第 {i} 个舱室未通过几何检查")
    return model, solids


def map_z(z, old_z, new_z, bottom, top):
    if z <= old_z:
        return bottom + (z - bottom) * (new_z - bottom) / (old_z - bottom)
    return top + (z - top) * (top - new_z) / (top - old_z)


def horizontal_faces(solids, z, occ, tolerance=0.001, axis=2):
    count = 0
    for solid in solids:
        for face in shapes_of_type(solid, occ["TopAbs"].TopAbs_FACE, occ):
            box = bounds(face, occ)
            if abs(box[axis] - z) <= tolerance and abs(box[axis+3] - z) <= tolerance:
                count += 1
    return count


def model_tolerance(shape, occ):
    values = [1e-7]
    for kind, cast in ((occ["TopAbs"].TopAbs_EDGE, occ["TopoDS"].topods.Edge),
                       (occ["TopAbs"].TopAbs_VERTEX, occ["TopoDS"].topods.Vertex)):
        values.extend(occ["BRep"].BRep_Tool.Tolerance(cast(s)) for s in shapes_of_type(shape, kind, occ))
    return max(values)


def trimmed_axis_range(face, axis, occ):
    """用裁剪域内的曲线/曲面采样交叉核对面侧别，避免支撑面包围盒误判。

    该范围是侧别诊断值，不是严格几何误差界。精确切分由 OCC Splitter
    完成；采样核对其结果，导出仍为原 NURBS，不离散化输出模型。
    """
    from OCC.Core.BRepAdaptor import BRepAdaptor_Curve
    from OCC.Core.BRepTools import breptools
    from OCC.Core.BRepClass import BRepClass_FaceClassifier
    face = occ["TopoDS"].topods.Face(face)
    values = []
    for edge in shapes_of_type(face, occ["TopAbs"].TopAbs_EDGE, occ):
        curve = BRepAdaptor_Curve(occ["TopoDS"].topods.Edge(edge))
        first, last = curve.FirstParameter(), curve.LastParameter()
        values.extend(curve.Value(first+(last-first)*i/200).Coord(axis+1) for i in range(201))
    u0, u1, v0, v1 = breptools.UVBounds(face)
    surface = occ["BRep"].BRep_Tool.Surface(face)
    for i in range(33):
        for j in range(33):
            u, v = u0+(u1-u0)*i/32, v0+(v1-v0)*j/32
            classifier = BRepClass_FaceClassifier(face, occ["gp"].gp_Pnt2d(u, v), 1e-7)
            if classifier.State() in (occ["TopAbs"].TopAbs_IN, occ["TopAbs"].TopAbs_ON):
                values.append(surface.Value(u, v).Coord(axis+1))
    if not values:
        raise ValueError("裁剪面没有可用于侧别检查的有效点")
    return min(values), max(values)


def deform_solid(solid, old_z, new_z, bottom, top, occ, tolerance=1.0, axis=2):
    from OCC.Core.BOPAlgo import BOPAlgo_Splitter

    box = bounds(solid, occ)
    # 用截面切分壳的边界面，不给每个舱室增加内部隔板。
    point, normal = [0, 0, 0], [0, 0, 0]
    point[axis], normal[axis] = old_z, 1
    plane = occ["gp"].gp_Pln(occ["gp"].gp_Pnt(*point), occ["gp"].gp_Dir(*normal))
    # 无界平面避免把世界坐标包围盒误当作 Y/X 切面的局部 UV 范围。
    tool = occ["BRepBuilderAPI"].BRepBuilderAPI_MakeFace(plane).Face()
    splitter = BOPAlgo_Splitter()
    splitter.SetRunParallel(False)
    splitter.SetNonDestructive(True)
    splitter.SetFuzzyValue(0.001)
    for shell in shapes_of_type(solid, occ["TopAbs"].TopAbs_SHELL, occ):
        splitter.AddArgument(shell)
    splitter.AddTool(tool)
    splitter.Perform()
    if splitter.HasErrors():
        raise ValueError("舱室边界在目标高度处切分失败")
    pieces = shapes_of_type(splitter.Shape(), occ["TopAbs"].TopAbs_FACE, occ)
    if not pieces:
        raise ValueError("切分后没有边界面")
    transformed = []
    for face in pieces:
        box = bounds(face, occ)
        low, high = box[axis], box[axis+3]
        side_tolerance = min(tolerance, 0.01)
        if low < old_z-side_tolerance and high > old_z+side_tolerance:
            low, high = trimmed_axis_range(face, axis, occ)
        if low < old_z-side_tolerance and high > old_z+side_tolerance:
            raise ValueError(f"{('X','Y','Z')[axis]}={old_z:g} 切分后实际面仍跨层："
                             f"范围 [{low:.9g}, {high:.9g}]，拒绝分段变形")
        lower = (low + high) / 2 <= old_z
        anchor = bottom if lower else top
        scale = ((new_z - bottom) / (old_z - bottom) if lower
                 else (top - new_z) / (top - old_z))
        transform = occ["gp"].gp_GTrsf()
        transform.SetValue(axis+1, axis+1, scale)
        transform.SetValue(axis+1, 4, anchor * (1 - scale))
        maker = occ["BRepBuilderAPI"].BRepBuilderAPI_GTransform(face, transform, True)
        if not maker.IsDone():
            raise ValueError("曲面 Z 方向变形失败")
        transformed.extend(shapes_of_type(maker.Shape(), occ["TopAbs"].TopAbs_FACE, occ))
    return closed_solid(transformed, occ, tolerance)


def check_roundtrip(before, after, tolerance, relative_limit):
    """同时约束交换的拓扑、体积、面积和包围盒误差。

    |ΔV|/A 仅为整体体积误差的等效长度，不是最大曲面偏差。
    不使用输入中可能很大的 OCC 边容差放宽交换误差检查。
    """
    if not after["valid"] or after["volume_mm3"] <= 0 or after["faces"] != before["faces"]:
        raise RuntimeError("IGES 回读面数、有效性或体积检查失败")
    volume_error = abs(after["volume_mm3"] - before["volume_mm3"])
    metrics = {
        "relative_volume_error": volume_error / before["volume_mm3"],
        "relative_area_error": abs(after["area_mm2"] - before["area_mm2"]) / before["area_mm2"],
        "volume_error_over_area_mm": volume_error / before["area_mm2"],
        "bounds_deviation_mm": max(abs(a-b) for a, b in zip(before["bounds_mm"], after["bounds_mm"])),
    }
    if (metrics["relative_volume_error"] > relative_limit
            or metrics["relative_area_error"] > relative_limit
            or metrics["volume_error_over_area_mm"] > tolerance
            or metrics["bounds_deviation_mm"] > tolerance):
        raise RuntimeError(f"IGES 回读误差超限：{metrics}")
    return metrics


def modify(input_path, output_path, old_z=2300.0, new_z=2380.0, tolerance=1.0,
           roundtrip_relative_limit=0.001, axis="z"):
    input_path, output_path = Path(input_path).resolve(), Path(output_path).resolve()
    if input_path == output_path:
        raise ValueError("请指定新的输出路径，保留原始模型")
    if not all(math.isfinite(v) for v in (old_z, new_z, tolerance)) or tolerance <= 0:
        raise ValueError("高度必须有限，容差必须为有限正数")
    if not math.isfinite(roundtrip_relative_limit) or not 0 < roundtrip_relative_limit <= 0.001:
        raise ValueError("回读相对误差限值必须在 (0, 0.001] 内")
    if axis not in ("y", "z"):
        raise ValueError("只支持 Y/Z 方向")
    axis_index = "xyz".index(axis)
    occ = load_occ()
    model, solids = read_solids(input_path, occ)
    original_bounds = bounds(model, occ)
    bottom, top = original_bounds[axis_index], original_bounds[axis_index+3]
    # 清除包围盒算法在精确平面外附加的 1e-7 mm 数值容差。
    bottom, top = round(bottom, 6), round(top, 6)
    if not bottom < old_z < top or not bottom < new_z < top:
        raise ValueError(f"原高度和新高度必须严格位于底部 {bottom} 与顶部 {top} 之间")
    count = horizontal_faces(solids, old_z, occ, axis=axis_index)
    if not count:
        raise ValueError(f"没有找到 {axis.upper()}={old_z:g} mm 的坐标平面")
    report = {"input": str(input_path), "output": str(output_path), "unit": "mm",
              "old_z_mm": old_z, "new_z_mm": new_z,
              "fixed_bottom_mm": bottom, "fixed_top_mm": top,
              "lower_z_scale": (new_z-bottom)/(old_z-bottom),
              "upper_z_scale": (top-new_z)/(top-old_z),
              "original_target_faces": count, "compartments": [],
              "input_sha256": hashlib.sha256(input_path.read_bytes()).hexdigest(),
              "tolerance_mm": tolerance,
              "roundtrip_relative_limit": roundtrip_relative_limit,
              "deformation": "continuous_piecewise_affine_z_fixed_xy_bottom_top",
              "warnings": []}
    report.update(axis=axis, old_position_mm=old_z, new_position_mm=new_z)
    if axis != "z":
        for key in list(report):
            if "_z_" in key:
                report[key.replace("_z_", "_y_")] = report.pop(key)
        report["deformation"] = "continuous_piecewise_affine_y_fixed_xz_extents"
    # 只使用与 IGES 内容哈希完全对应的源报告中的镜像关系。
    pairs = []
    names = []
    sidecar = input_path.with_suffix(".report.json")
    if sidecar.exists():
        source_report = json.loads(sidecar.read_text(encoding="utf-8"))
        if source_report.get("output_sha256") == hashlib.sha256(input_path.read_bytes()).hexdigest():
            pairs = source_report.get("mirror_pairs", []) if axis == "z" else []
            names = [c.get("name", str(i+1)) for i, c in enumerate(source_report.get("compartments", []))]
    mirror_sources = {p["negative_index"]: p["positive_index"] for p in pairs}
    cache = {}
    def transformed(index):
        if index not in cache:
            if index in mirror_sources:
                cache[index] = mirror_y(transformed(mirror_sources[index]), occ)
            else:
                cache[index] = deform_solid(solids[index], old_z, new_z, bottom, top, occ, tolerance, axis_index)
        return cache[index]
    modified = []
    for i, solid in enumerate(solids, 1):
        before = shape_summary(solid, occ)
        result = transformed(i - 1)
        after = shape_summary(result, occ)
        # X/Y 范围保持不变。Z 范围应符合统一的连续映射。
        expected = list(before["bounds_mm"])
        expected[axis_index] = map_z(expected[axis_index], old_z, new_z, bottom, top)
        expected[axis_index+3] = map_z(expected[axis_index+3], old_z, new_z, bottom, top)
        # 原始 OCX 的空间边界与支撑曲面可能存在间隙；切分后重新求值的
        # 误差必须限制在输入几何已有的连接容差内，不默认为用户指定的 1 mm。
        input_tolerance = model_tolerance(solid, occ)
        allowed = max(tolerance, input_tolerance * max((new_z-bottom)/(old_z-bottom),
                                                       (top-new_z)/(top-old_z)))
        deviation = max(abs(a-b) for a, b in zip(expected, after["bounds_mm"]))
        if deviation > allowed:
            raise ValueError(f"第 {i} 个舱室的变形包围盒不符合预期")
        modified.append(result)
        report["compartments"].append({"index": i, "before": before, "after": after,
            "name": names[i-1] if len(names) == len(solids) else str(i),
            "input_connection_tolerance_mm": input_tolerance,
            "output_connection_tolerance_mm": model_tolerance(result, occ),
            "bounds_deviation_mm": deviation, "allowed_deviation_mm": allowed})
        if input_tolerance > tolerance or model_tolerance(result, occ) > tolerance:
            report["warnings"].append(f"第 {i} 舱的 OCC 连接容差超过 {tolerance:g} mm；拓扑封闭不代表接缝精度达到该值")
        print(f"[{i}/{len(solids)}] 封闭性检查通过；面数 {before['faces']} → {after['faces']}", flush=True)
    output_path.parent.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory(prefix="move_iges_z_") as tmp:
        temporary = Path(tmp) / "model.igs"
        writer = occ["IGESControl"].IGESControl_Writer("MM", 1)
        if not all(writer.AddShape(s) for s in modified) or not writer.Write(str(temporary)):
            raise RuntimeError("IGES 写出失败")
        _, imported = read_solids(temporary, occ)
        if len(imported) != len(solids):
            raise RuntimeError("回读后的封闭舱室数量发生变化")
        new_count = horizontal_faces(imported, new_z, occ, axis=axis_index)
        old_count = horizontal_faces(imported, old_z, occ, axis=axis_index)
        if new_count != count or (old_z != new_z and old_count != 0):
            raise RuntimeError(f"水平面高度检查失败：目标高度 {new_count} 个，原高度剩余 {old_count} 个")
        roundtrip_errors = []
        for index, (before_export, after_import) in enumerate(zip(modified, imported), 1):
            a, b = shape_summary(before_export, occ), shape_summary(after_import, occ)
            try:
                metrics = check_roundtrip(a, b, tolerance, roundtrip_relative_limit)
            except RuntimeError as exc:
                raise RuntimeError(f"第 {index} 舱：{exc}") from exc
            roundtrip_errors.append(metrics["relative_volume_error"])
            report["compartments"][index-1].update(
                after_import=b, roundtrip=metrics,
                imported_connection_tolerance_mm=model_tolerance(after_import, occ))
        report.update(closed_solids=len(imported), modified_target_faces=new_count,
                      remaining_old_target_faces=old_count, roundtrip_valid=True, mirror_pairs=pairs,
                      roundtrip_relative_volume_errors=roundtrip_errors)
        output_path.write_bytes(temporary.read_bytes())
        report["output_sha256"] = hashlib.sha256(temporary.read_bytes()).hexdigest()
    report_path = output_path.with_suffix(".report.json")
    report_path.write_text(json.dumps(report, ensure_ascii=False, indent=2), encoding="utf-8")
    print(f"已保存：{output_path}\n{len(imported)} 个封闭舱室；{count} 个 {axis.upper()} 坐标平面：{old_z:g} → {new_z:g} mm")
    if report["warnings"]:
        print(f"精度说明：{len(report['warnings'])} 个舱室存在较大连接容差，详见 {report_path}")
    return report


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("input", nargs="?", type=Path, default=DEFAULT_INPUT)
    parser.add_argument("-o", "--output", type=Path)
    parser.add_argument("--from-z", type=float, default=2300)
    parser.add_argument("--to-z", type=float, default=2380)
    parser.add_argument("--tolerance-mm", type=float, default=1.0)
    parser.add_argument("--roundtrip-relative-limit", type=float, default=0.001,
                        help="IGES 回读体积/面积相对误差上限，默认 0.001（0.1%%），可收紧")
    args = parser.parse_args()
    output = args.output or args.input.with_name(args.input.stem + f"_z{args.to_z:g}.igs")
    try:
        modify(args.input, output, args.from_z, args.to_z, args.tolerance_mm,
               args.roundtrip_relative_limit)
    except Exception as exc:
        print(f"修改失败：{exc}", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
