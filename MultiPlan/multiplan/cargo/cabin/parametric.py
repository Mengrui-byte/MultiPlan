#!/usr/bin/env python3
"""以原始 OCX、Y/Z 平面参数和固定坐标约束重建 NURBS 舱室。

每次从源 OCX 控制网重新生成，输出方案 OCX、IGS、参数和检查报告。
这是已有舱室拓扑的控制网参数化，不是板件/扶强材设计特征生成器。
"""
from __future__ import annotations

import argparse
from bisect import bisect_right
from collections import Counter
import copy
import hashlib
import json
import math
from pathlib import Path
import re
import sys
import tempfile
import xml.etree.ElementTree as ET

import multiplan.cargo.cabin.ocx_to_iges as ocx
from multiplan.cargo.cabin.ocx_export import serialize_ocx
from multiplan.cargo.cabin.level_move import check_roundtrip, horizontal_faces, model_tolerance, read_solids


def number(value):
    if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value):
        raise ValueError(f"参数必须为有限数字，实际为 {value!r}")
    return float(value)


class AxisParameters:
    """单调分段线性控制坐标函数，范围外保持原值，禁止层间顺序颠倒。"""
    def __init__(self, axis, spec, lower, upper, automatic_fixed=()):
        if axis not in ('y', 'z') or not isinstance(spec, dict):
            raise ValueError('坐标参数要求 y/z 对象')
        unknown = set(spec)-{'planes', 'fixed', 'symmetric'}
        if unknown:
            raise ValueError(f'{axis} 含未知参数：{sorted(unknown)}')
        symmetric = spec.get('symmetric', False)
        if not isinstance(symmetric, bool) or (axis == 'z' and symmetric):
            raise ValueError('symmetric 必须为布尔值，且仅 Y 方向支持对称')
        self.axis, self.symmetric = axis, symmetric
        if not lower < upper:
            raise ValueError(f'{axis} 源数据范围无效')
        if symmetric and abs(lower+upper) > 0.01:
            raise ValueError('左右对称要求源边界控制网的 Y 范围关于 0 对称')
        controls = {}
        def add(old, new):
            old, new = number(old), number(new)
            if not lower <= old <= upper or not lower <= new <= upper:
                raise ValueError(f'{axis} 参数 {old:g} → {new:g} 超出源边界范围 [{lower:g}, {upper:g}]')
            if old in controls and abs(controls[old]-new) > 1e-9:
                raise ValueError(f'{axis}={old:g} 有冲突约束：既固定或另有映射，又要求移动')
            controls[old] = new
        add(lower, lower)
        add(upper, upper)
        if symmetric:
            add(0, 0)
        fixed = spec.get('fixed', [])
        planes = spec.get('planes', [])
        if not isinstance(fixed, list) or not isinstance(planes, list):
            raise ValueError('fixed 和 planes 必须为列表')
        self.automatic_fixed = sorted(set(automatic_fixed))
        for point in list(fixed)+self.automatic_fixed:
            add(point, point)
            if symmetric:
                add(-number(point), -number(point))
        self.requested = []
        for plane in planes:
            if not isinstance(plane, dict) or set(plane) != {'from', 'to'}:
                raise ValueError('每个 planes 元素必须恰好包含 from 和 to')
            old, new = number(plane['from']), number(plane['to'])
            add(old, new)
            self.requested.append((old, new))
            if symmetric:
                add(-old, -new)
        self.knots = sorted(controls.items())
        self.x = [p[0] for p in self.knots]
        if any(a[1] >= b[1] for a, b in zip(self.knots, self.knots[1:])):
            raise ValueError(f'{axis} 新坐标必须严格递增，不能跨越固定层或让舱室坍缩')

    def __call__(self, value):
        if value <= self.x[0] or value >= self.x[-1]:
            return value
        i = bisect_right(self.x, value)-1
        a, b = self.knots[i:i+2]
        return a[1]+(value-a[0])*(b[1]-a[1])/(b[0]-a[0])


def source_planes(root, axis):
    """根据实际边界控制网识别坐标平面，避免支撑面包围盒造成误判。"""
    index = 'xyz'.index(axis)
    values = Counter()
    for face in root.findall('.//{*}CompartmentFace'):
        points = [point for curve in face.findall('{*}FaceBoundaryCurve/{*}NURBS3D')
                  for point in ocx.control_points(curve)[0]]
        coords = [p[index] for p in points]
        if max(coords)-min(coords) <= 0.001:
            values[round(sum(coords)/len(coords), 6)] += 1
    return values


def surface_planes(root, axis):
    """仅统计支撑面和裁剪轮廓均位于同一坐标平面的面。"""
    index, values = 'xyz'.index(axis), Counter()
    for face in root.findall('.//{*}CompartmentFace'):
        points = []
        for path in ('{*}FaceBoundaryCurve/{*}NURBS3D', '{*}UnboundedGeometry/{*}NURBSSurface'):
            for element in face.findall(path):
                points.extend(ocx.control_points(element)[0])
        coords = [p[index] for p in points]
        if max(coords)-min(coords) <= 1e-5:
            values[round(sum(coords)/len(coords), 6)] += 1
    return values


def geometry_surface_planes(solids, axis, occ):
    from OCC.Core.BRepAdaptor import BRepAdaptor_Surface
    from OCC.Core.GeomAbs import GeomAbs_BSplineSurface, GeomAbs_Plane
    from multiplan.cargo.cabin.level_move import shapes_of_type
    index, levels = 'xyz'.index(axis), Counter()
    for solid in solids:
        for face in shapes_of_type(solid, occ['TopAbs'].TopAbs_FACE, occ):
            surface = BRepAdaptor_Surface(occ['TopoDS'].topods.Face(face), False)
            if surface.GetType() == GeomAbs_Plane:
                plane = surface.Plane()
                normal = plane.Axis().Direction()
                if abs(abs(normal.Coord(index+1))-1) <= 1e-10:
                    levels[round(plane.Location().Coord(index+1), 6)] += 1
            elif surface.GetType() == GeomAbs_BSplineSurface:
                spline = surface.BSpline()
                values = [spline.Pole(i,j).Coord(index+1) for i in range(1,spline.NbUPoles()+1)
                          for j in range(1,spline.NbVPoles()+1)]
                if max(values)-min(values) <= 1e-5:
                    levels[round(sum(values)/len(values), 6)] += 1
    return levels


def reference_positions(root, axis):
    return [float(n.attrib['numericvalue'])*ocx.unit_scale(n.get('unit'))
            for n in root.findall('.//{*}'+axis.upper()+'RefPlanes/{*}RefPlane/{*}ReferenceLocation')]


def prepare_source(source_root, parameters):
    if not isinstance(parameters, dict) or type(parameters.get('version')) is not int or parameters.get('version') != 1:
        raise ValueError('参数文件必须包含 version: 1')
    unknown = set(parameters)-{'version', 'y', 'z', 'tolerance_mm'}
    if unknown:
        raise ValueError(f'未知参数：{sorted(unknown)}')
    if not any(axis in parameters for axis in ('y', 'z')):
        raise ValueError('至少提供 y 或 z 参数')
    # 这些设计对象不能仅靠舱室控制网更新，禁止生成不一致的混合模型。
    for tag in ('Panel', 'CutBy', 'InnerContour', 'Hole2DContour', 'Stiffener'):
        if source_root.find('.//{*}'+tag) is not None:
            raise ValueError(f'源数据包含 {tag}；当前入口只支持舱室布置，不支持板件特征联动')
    compartments = source_root.findall('.//{*}Compartment')
    points = [p for curve in source_root.findall('.//{*}FaceBoundaryCurve/{*}NURBS3D')
              for p in ocx.control_points(curve)[0]]
    if not compartments or not points:
        raise ValueError('源数据没有舱室边界')
    result = copy.deepcopy(source_root)
    mappings = {}
    for axis in ('y', 'z'):
        if axis not in parameters:
            continue
        index = 'xyz'.index(axis)
        levels = source_planes(source_root, axis)
        references = reference_positions(source_root, axis)
        # 参考平面没有舱室坐标面，但 v5 可以只更新其参考坐标；
        # 多方案联动允许把“3 平台”等基准参考平面一起移动。
        known = set(levels) | set(references)
        lower, upper = min(p[index] for p in points), max(p[index] for p in points)
        mapping = AxisParameters(axis, parameters[axis], lower, upper)
        for old, _ in mapping.requested:
            if not any(abs(old-value) <= 0.001 for value in known):
                raise ValueError(f'源数据没有 {axis.upper()}={old:g} mm 的舱室坐标平面或参考平面')
            if mapping.symmetric and not any(abs(-old-value) <= 0.001 for value in known):
                raise ValueError(f'源数据没有与 {axis.upper()}={old:g} 对称的平面')
        spec = copy.deepcopy(parameters[axis])
        for plane in spec.get('planes', []):
            plane['from'] = min(known, key=lambda value: abs(value-plane['from']))
        selected = {p['from'] for p in spec.get('planes', [])}
        if mapping.symmetric:
            selected.update(-v for v in list(selected))
        automatic = sorted(v for v in known
                           if lower <= v <= upper and not any(abs(v-s) <= 1e-6 for s in selected))
        mapping = AxisParameters(axis, spec, lower, upper, automatic)
        mappings[axis] = mapping
    # 分别更新曲面和轮廓的源控制网，保留 ID、节点向量、权重及舱室拓扑。
    # 此控制网参数化不等同于对曲面上每个点执行分段仿射映射。
    for compartment in result.findall('.//{*}Compartment'):
        for control in compartment.findall('.//{*}ControlPoint'):
            tokens = control.attrib['coordinates'].split()
            coords = ocx.finite_numbers(control.attrib['coordinates'])
            if len(coords) != 3:
                raise ValueError('控制点坐标必须是三维')
            scale = ocx.unit_scale(control.get('unit'))
            for axis, mapping in mappings.items():
                index = 'xyz'.index(axis)
                value = mapping(coords[index]*scale)/scale
                if abs(value-coords[index]) > 1e-12:
                    tokens[index] = format(value, '.17g')
            if tokens != control.attrib['coordinates'].split():
                control.set('coordinates', ' '.join(tokens))
    for axis, mapping in mappings.items():
        for plane in result.findall('.//{*}'+axis.upper()+'RefPlanes/{*}RefPlane'):
            location = ocx.required(plane, '{*}ReferenceLocation')
            scale = ocx.unit_scale(location.get('unit'))
            before = float(location.attrib['numericvalue'])
            value = mapping(before*scale)/scale
            if abs(value-before) > 1e-12:
                location.set('numericvalue', format(value, '.17g'))
                if re.fullmatch(axis.upper()+r'[-+]?\d+(?:\.\d+)?', plane.get('name', '')):
                    plane.set('name', axis.upper()+format(value, '.12g'))
    return result, mappings


def refresh_properties(root, summaries):
    volume_scales = {'Um3': 1e9, 'm3': 1e9, 'Umm3': 1, 'mm3': 1}
    for comp, summary in zip(root.findall('.//{*}Compartment'), summaries):
        props = comp.find('{*}CompartmentProperties')
        if props is None:
            continue
        cog = props.find('{*}CenterOfGravity')
        if cog is not None:
            scale = ocx.unit_scale(cog.get('unit'))
            cog.set('coordinates', ' '.join(format(v/scale, '.17g') for v in summary['center_of_mass_mm']))
        volume = props.find('{*}Volume')
        if volume is not None:
            unit = volume.get('unit')
            if unit not in volume_scales:
                raise ValueError(f'不支持的舱室体积单位 {unit!r}')
            volume.set('numericvalue', format(summary['volume_mm3']/volume_scales[unit], '.17g'))


def check_independence(source_root, root, mappings, solids, occ):
    checks = dict(reference_planes=[], coordinate_faces=[])
    for axis in 'xyz':
        mapping = mappings.get(axis, lambda x:x)
        before, after = reference_positions(source_root, axis), reference_positions(root, axis)
        if len(before) != len(after):
            raise ValueError(f'{axis} 参考平面数量发生变化')
        for old, new in zip(before, after):
            expected = mapping(old)
            if abs(new-expected) > 1e-6:
                raise ValueError(f'{axis} 参考平面约束不符：{old:g} → {new:g}，预期 {expected:g}')
            checks['reference_planes'].append(dict(axis=axis, source_mm=old, expected_mm=expected,
                actual_mm=new, changed=abs(new-old)>1e-6))
        expected = Counter()
        for old, count in surface_planes(source_root, axis).items():
            expected[round(mapping(old), 6)] += count
        generated = surface_planes(root, axis)
        actual = geometry_surface_planes(solids, axis, occ)
        for value, count in expected.items():
            xml_count = sum(n for v,n in generated.items() if abs(v-value) <= 1e-5)
            geometry_count = sum(n for v,n in actual.items() if abs(v-value) <= 0.001)
            if xml_count != count or geometry_count < count:
                raise ValueError(f'{axis.upper()}={value:g} 参数独立性检查失败：源坐标面 {count}，'
                                 f'方案 OCX {xml_count}，IGS 至少应有 {count}，实际 {geometry_count}')
            checks['coordinate_faces'].append(dict(axis=axis, position_mm=value,
                expected=count, ocx_faces=xml_count, igs_faces=geometry_count))
    checks['passed'] = True
    return checks


def output_paths(source, output, ocx_output=None):
    output = Path(output).resolve()
    xml = Path(ocx_output).resolve() if ocx_output is not None else output.with_suffix('.3docx')
    if xml.suffix.lower() not in ('.3docx', '.ocx', '.xml'):
        raise ValueError('OCX 输出扩展名须为 .3docx、.ocx 或 .xml')
    paths = [output, xml, output.with_suffix('.parameters.json'), output.with_suffix('.report.json')]
    if len(set(paths)) != len(paths) or xml == output.with_suffix('.failure.report.json'):
        raise ValueError('IGS、OCX 和报告输出路径不能重合')
    if Path(source).resolve() in paths:
        raise ValueError('方案输出不能覆盖原始源文件，请使用新的输出目录或文件名')
    return paths


def _generate(source, parameters, output, ocx_output=None, *, normalized_source=None, import_report=None):
    source, output = Path(source).resolve(), Path(output).resolve()
    if output.suffix.lower() not in ('.igs', '.iges'):
        raise ValueError('输出扩展名必须为 .igs 或 .iges')
    destinations = output_paths(source, output, ocx_output)
    original_data = source.read_bytes()
    source_data = original_data if normalized_source is None else normalized_source
    source_root = ET.fromstring(source_data)
    root, mappings = prepare_source(source_root, parameters)
    tolerance = parameters.get('tolerance_mm')
    if tolerance is not None and number(tolerance) <= 0:
        raise ValueError('tolerance_mm 必须为正数')
    occ = ocx.load_occ()
    with tempfile.TemporaryDirectory(prefix='parametric_cargo_') as temporary:
        tmp = Path(temporary)
        xml_path, igs_path = tmp/'model.3docx', tmp/'model.igs'
        xml_data, _ = serialize_ocx(source_data, root)
        xml_path.write_bytes(xml_data)
        try:
            report = ocx.convert(xml_path, igs_path, tolerance=tolerance,
                                 repair_shapes=True, roundtrip_relative_limit=0.001)
        except Exception:
            # The converter includes its details in the exception; do not use a
            # sidecar report file, which is not reliably readable on Windows.
            raise
        model, solids = read_solids(igs_path, occ)
        if len(solids) != len(root.findall('.//{*}Compartment')):
            raise ValueError('参数化生成改变了舱室数量')
        plane_checks = []
        for axis, mapping in mappings.items():
            levels = source_planes(source_root, axis)
            selected = {p[0] for p in mapping.requested}
            selected.update(number(v) for v in parameters[axis].get('fixed', []))
            if mapping.symmetric:
                selected.update(-v for v in list(selected))
            expected = Counter()
            for old, count in levels.items():
                if any(abs(old-value) <= 0.001 for value in selected):
                    expected[round(mapping(old), 6)] += count
            for value, count in expected.items():
                actual = horizontal_faces(solids, value, occ, axis='xyz'.index(axis))
                if actual != count:
                    raise ValueError(f'{axis.upper()}={value:g} 平面数不符：预期 {count}，实际 {actual}')
                plane_checks.append(dict(axis=axis, position_mm=value, expected=count, actual=actual))
        summaries = [ocx.shape_summary(s, occ) for s in solids]
        independence = check_independence(source_root, root, mappings, solids, occ)
        refresh_properties(root, summaries)
        xml_data, xml_format = serialize_ocx(source_data, root)
        xml_path.write_bytes(xml_data)
        warnings = []
        for entry, solid, summary in zip(report['compartments'], solids, summaries):
            entry['roundtrip'] = check_roundtrip(entry['solid'], summary, report['tolerance_mm'], 0.001)
            entry['after_import'] = summary
            entry['connection_tolerance_mm'] = model_tolerance(solid, occ)
            if entry['connection_tolerance_mm'] > report['tolerance_mm']:
                warnings.append(f"{entry['name']} 的连接容差为 {entry['connection_tolerance_mm']:.6g} mm，不能视作毫米级接缝认证")
        report.update(
            source=str(source), source_sha256=hashlib.sha256(original_data).hexdigest(),
            input=str(destinations[1]), input_sha256=hashlib.sha256(xml_path.read_bytes()).hexdigest(),
            output=str(output), parameters=parameters,
            generation_mode='source_nurbs_control_net_parameters',
            coordinate_constraints={axis:mapping.knots for axis,mapping in mappings.items()},
            automatic_fixed_planes_mm={axis:mapping.automatic_fixed for axis,mapping in mappings.items()},
            independence_checks=independence, ocx_format=xml_format,
            ocx_output=str(destinations[1]), ocx_sha256=hashlib.sha256(xml_data).hexdigest(),
            symmetric_y=mappings['y'].symmetric if 'y' in mappings else False,
            plane_checks=plane_checks, roundtrip_valid=True, warnings=warnings,
            limitations=['控制网映射不是曲面点的精确分段仿射映射；曲面形状和舱室体积会随参数变化',
                         '只保证通过的单舱拓扑有效性，不构成逐对舱室共壁、无重叠或接缝精度认证'])
        if normalized_source is not None:
            report['source_format'] = 'iges'
            report['import'] = import_report
            report['ocx_format']['source_kind'] = 'iges_geometry'
            report['ocx_format']['ids_units_and_metadata_preserved'] = False
            report['limitations'].append('IGES 输入仅恢复舱室几何，OCX 编号为新生成，不恢复原始设计元数据')
        payloads = [igs_path.read_bytes(), xml_path.read_bytes(),
                    (json.dumps(parameters, ensure_ascii=False, indent=2)+'\n').encode(),
                    (json.dumps(report, ensure_ascii=False, indent=2)+'\n').encode()]
        # 所有几何验证完成后才发布方案文件，错误不会覆盖已有方案。
        output.parent.mkdir(parents=True, exist_ok=True)
        for destination, payload in zip(destinations, payloads):
            destination.parent.mkdir(parents=True, exist_ok=True)
            destination.write_bytes(payload)
    print(f'参数化方案已生成：{output}\nOCX：{destinations[1]}\n{len(solids)} 个封闭舱室；其他坐标平面锁定检查通过。', flush=True)
    if warnings:
        print(f'精度提示：{len(warnings)} 个舱室连接容差较大，详见报告。', flush=True)
    return report


def generate(source, parameters, output, ocx_output=None, *, normalized_source=None, import_report=None):
    """失败报告单独保存，不覆盖已有成功方案及其报告。"""
    source, output = Path(source).resolve(), Path(output).resolve()
    failure = output.with_suffix('.failure.report.json')
    if failure == source:
        raise ValueError('失败报告不能覆盖输入源文件')
    try:
        return _generate(source, parameters, output, ocx_output,
                         normalized_source=normalized_source, import_report=import_report)
    except Exception as exc:
        failure.parent.mkdir(parents=True, exist_ok=True)
        failure.write_text(json.dumps(dict(source=str(source), output=str(output),
            parameters=parameters, error=str(exc), status='failed'), ensure_ascii=False, indent=2)+'\n', encoding='utf-8')
        raise ValueError(f'{exc}\n失败报告：{failure}') from exc


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('source', type=Path, help='原始舱室 OCX/.3docx，不能传入 IGS')
    parser.add_argument('--params', type=Path, required=True, help='版本 1 的参数 JSON')
    parser.add_argument('-o', '--output', type=Path, required=True)
    parser.add_argument('--ocx-output', type=Path, help='按源 OCX 格式导出的路径，默认同名 .3docx')
    args = parser.parse_args()
    try:
        destinations = output_paths(args.source, args.output, args.ocx_output)
        if args.params.resolve() in destinations+[args.output.resolve().with_suffix('.failure.report.json')]:
            raise ValueError('输出不能覆盖输入参数文件')
        generate(args.source, json.loads(args.params.read_text(encoding='utf-8-sig')), args.output, args.ocx_output)
    except Exception as exc:
        print(f'参数化生成失败：{exc}', file=sys.stderr)
        return 1
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
