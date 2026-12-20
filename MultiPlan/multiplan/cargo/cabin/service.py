"""舱室参数服务：无界面依赖，调用者不需要读写 JSON 配置。"""
from __future__ import annotations

from dataclasses import dataclass, field
import hashlib
import shutil
import json
import math
from pathlib import Path
from typing import Mapping
import xml.etree.ElementTree as ET

import multiplan.cargo.cabin.ocx_to_iges as ocx
import multiplan.cargo.cabin.parametric as engine


@dataclass(frozen=True)
class PlaneParameter:
    key: str
    axis: str
    original_mm: float
    target_mm: float
    face_count: int
    editable: bool
    description: str
    # 参考平面没有舱室坐标面，手工 v5 界面里保持只读；但多方案自动联动时
    # 可以只更新参考坐标，不影响舱室几何，因此单独标记为可自动移动。
    auto_movable: bool = False


@dataclass(frozen=True)
class GeometryIssue:
    """源模型中会导致无法生成封闭舱室的几何问题；只报告，不修改几何。"""
    kind: str
    compartment: str
    face_id: str
    detail: str
    gap_mm: float | None = None


@dataclass(frozen=True)
class ModelParameters:
    source: Path
    source_sha256: str
    compartment_count: int
    face_count: int
    planes: tuple[PlaneParameter, ...]
    _source_data: bytes = field(repr=False)
    source_format: str = 'ocx'
    import_report: dict = field(default_factory=dict, repr=False)
    geometry_issues: tuple[GeometryIssue, ...] = field(default_factory=tuple, repr=False)

    @property
    def generation_ready(self) -> bool:
        return not self.geometry_issues


def _model_tolerance(root) -> float:
    node = root.find('{*}DistanceTolerance')
    if node is None:
        return 1.0
    try:
        return float(node.attrib['numericvalue']) * ocx.unit_scale(node.get('unit'))
    except (KeyError, TypeError, ValueError):
        return 1.0


def _coord_text(point) -> str:
    return '(' + ', '.join(f'{value:.6g}' for value in point) + ') mm'


def geometry_preflight(root) -> tuple[GeometryIssue, ...]:
    """只读检查：找出边界曲线不闭合、环数异常或缺失的舱室边界面。

    判断依据与 ocx_to_iges.boundary_loops 一致：一条 FaceBoundaryCurve 可以包含
    多个闭环（带孔面的外轮廓 + 内孔，环之间有一段连接段），所以不能拿整条曲线的
    首尾控制点是否重合来判定。这里逐环检查，并要求每个环至少能围出面积。

    返回的问题不会改动源 DOM；生成入口据此明确拒绝，而不是把开口面
    交给 OCC 后得到含糊的失败信息。
    """
    tolerance = max(1e-3, _model_tolerance(root))
    issues: list[GeometryIssue] = []
    for compartment in root.findall('.//{*}Compartment'):
        name = compartment.get('name') or compartment.get('id') or '未命名舱室'
        for face in compartment.findall('./{*}CompartmentFace'):
            face_id = face.get('id') or ''
            curves = face.findall('./{*}FaceBoundaryCurve')
            if len(curves) != 1:
                issues.append(GeometryIssue(
                    'boundary_count', name, face_id,
                    f'边界面应包含 1 条 FaceBoundaryCurve，实际 {len(curves)} 条'))
                continue
            nurbs = curves[0].findall('./{*}NURBS3D')
            if curves[0].get('igesExplicitLoops') == 'true':
                for loop in nurbs:
                    points, _ = ocx.control_points(loop)
                    if len(points) < 2 or math.dist(points[0], points[-1]) > tolerance:
                        issues.append(GeometryIssue(
                            'open_boundary', name, face_id, 'IGES 裁剪环未闭合'))
                if not nurbs:
                    issues.append(GeometryIssue('boundary_count', name, face_id, 'IGES 面缺少裁剪环'))
                continue
            if len(nurbs) != 1:
                issues.append(GeometryIssue(
                    'boundary_count', name, face_id,
                    f'边界曲线应包含 1 条 NURBS3D，实际 {len(nurbs)} 条'))
                continue
            try:
                points, _ = ocx.control_points(nurbs[0])
                degree, _, indices, _, loops = ocx.boundary_loops(nurbs[0], tolerance)
            except (KeyError, TypeError, ValueError) as exc:
                issues.append(GeometryIssue('boundary_invalid', name, face_id, f'边界曲线无法解析：{exc}'))
                continue
            if len(points) < 2 or not loops:
                issues.append(GeometryIssue('boundary_invalid', name, face_id, '边界曲线控制点少于 2 个'))
                continue
            for index, loop in enumerate(loops, 1):
                # 一个环至少要有 3 个角点才可能围出面积；角点由节点多重度给出
                if len(loop) < 3 and len(set(indices[i] for i in loop)) < 3:
                    issues.append(GeometryIssue(
                        'boundary_invalid', name, face_id,
                        f'第 {index} 个边界环的角点少于 3 个，无法围成闭合轮廓'))
                if index == len(loops) and len(loops) == 1:
                    gap = math.dist(points[indices[loop[0]]], points[indices[loop[-1]]])
                    if gap > tolerance:
                        issues.append(GeometryIssue(
                            'open_boundary', name, face_id,
                            f'边界曲线首尾未闭合，端点间距 {gap:.6g} mm（容差 {tolerance:g} mm）；'
                            f'起点 {_coord_text(points[indices[loop[0]]])}，'
                            f'终点 {_coord_text(points[indices[loop[-1]]])}',
                            gap))
    return tuple(issues)


def inspect_model(source: str | Path) -> ModelParameters:
    """解析 OCX 或 IGES，返回 mm 单位的 Y/Z 参数；IGES 解析需要 OCC。"""
    source = Path(source).expanduser().resolve()
    data = source.read_bytes()
    source_sha256 = hashlib.sha256(data).hexdigest()
    source_format, import_report = 'ocx', {}
    if source.suffix.lower() in ('.igs', '.iges'):
        from multiplan.cargo.cabin.iges_import import import_iges
        data, import_report = import_iges(source)
        source_format = 'iges'
        if hashlib.sha256(source.read_bytes()).hexdigest() != source_sha256:
            raise ValueError('原始文件在解析期间发生变化，请重新加载模型')
    try:
        root = ET.fromstring(data)
    except ET.ParseError as exc:
        raise ValueError('输入必须是 OCX XML（.ocx/.3docx/.xml）或 IGES（.igs/.iges），不能是 Word 文档') from exc
    # 复用生成器的输入范围校验，提前拒绝不能联动的板件/孔特征。
    engine.prepare_source(root, {'version': 1, 'z': {'planes': []}})
    points = [p for curve in root.findall('.//{*}FaceBoundaryCurve/{*}NURBS3D')
              for p in ocx.control_points(curve)[0]]
    rows = []
    for axis in ('z', 'y'):
        boundary = engine.source_planes(root, axis)
        surfaces = engine.surface_planes(root, axis)
        values = set(boundary)
        for ref in engine.reference_positions(root, axis):
            if not math.isfinite(ref):
                raise ValueError('参考平面坐标必须是有限数字')
            if not any(abs(ref - v) <= 1e-6 for v in values):
                values.add(ref)
        index = 'xyz'.index(axis)
        lower, upper = min(p[index] for p in points), max(p[index] for p in points)
        for value in sorted(values):
            count = boundary.get(value, 0)
            planar = sum(n for v, n in surfaces.items() if abs(v-value) <= 1e-6)
            editable = False
            auto_movable = False
            if not count:
                reason = '参考平面（只读，无对应舱室坐标面）'
                # 只允许模型内部的参考平面参与自动联动；外边界/甲板等
                # 参考层不应被方案坐标映射误移动。
                auto_movable = lower+0.001 < value < upper-0.001
            elif value <= lower+0.001 or value >= upper-0.001:
                reason = '模型外边界（固定）'
            elif planar != count:
                reason = '含非平面支撑面（只读）'
            else:
                editable = True
                reason = '水平面' if axis == 'z' else '纵向平面'
            rows.append(PlaneParameter(f'{axis}:{value:.6f}', axis, value, value,
                                       count, editable, reason, auto_movable))
    # Y 修改始终成对：缺少可编辑的镜像面时不能只移动一侧；中心线固定。
    from dataclasses import replace
    paired_rows = []
    for row in rows:
        if row.axis == 'y' and (row.editable or row.auto_movable):
            partner = next((p for p in rows if p.axis == 'y'
                            and abs(p.original_mm+row.original_mm) <= 1e-6), None)
            if abs(row.original_mm) <= 1e-6:
                row = replace(row, editable=False, auto_movable=False,
                              description='中心线（正负同步时固定）')
            elif partner is None or not (partner.editable or partner.auto_movable):
                row = replace(row, editable=False, auto_movable=False,
                              description='缺少可编辑的对侧平面（无法正负同步）')
        paired_rows.append(row)
    return ModelParameters(source, source_sha256,
                           len(root.findall('.//{*}Compartment')),
                           len(root.findall('.//{*}CompartmentFace')), tuple(paired_rows), data,
                           source_format, import_report, geometry_preflight(root))


def _target_number(value, row):
    if isinstance(value, bool) or not isinstance(value, (str, int, float)):
        raise ValueError(f'{row.axis.upper()}={row.original_mm:g} 的目标值必须是有限数字')
    try:
        result = float(value)
    except (ValueError, TypeError, OverflowError) as exc:
        raise ValueError(f'{row.axis.upper()}={row.original_mm:g} 的目标值必须是数字') from exc
    if not math.isfinite(result):
        raise ValueError(f'{row.axis.upper()}={row.original_mm:g} 的目标值必须是有限数字')
    return result


def _movable(row: PlaneParameter, allow_auto: bool) -> bool:
    return bool(row.editable or (allow_auto and row.auto_movable))


def synchronize_targets(model: ModelParameters, targets: Mapping[str, float | str] | None = None,
                        *, allow_auto: bool = False) -> dict[str, float]:
    """将实际修改的 Y 项扩展为正负配对；两侧明确设置了冲突目标时报错。

    allow_auto=True 时允许多方案自动映射同时更新参考平面（只改参考坐标，
    不改变舱室坐标面）；手工 v5 编辑仍保持参考平面只读。
    """
    targets = {} if targets is None else targets
    if not isinstance(targets, Mapping):
        raise ValueError('目标值必须是参数 key 到数值的映射')
    by_key = {row.key: row for row in model.planes}
    unknown = set(targets)-set(by_key)
    if unknown:
        raise ValueError(f'未知参数：{", ".join(map(str, unknown))}')
    changed = {}
    for key, value in targets.items():
        row = by_key[key]
        target = _target_number(value, row)
        if target == row.original_mm:
            continue
        if not _movable(row, allow_auto):
            raise ValueError(f'{row.axis.upper()}={row.original_mm:g} 不能修改：{row.description}')
        changed[key] = target
    synchronized = set()
    for key, target in list(changed.items()):
        row = by_key[key]
        if row.axis != 'y' or key in synchronized:
            continue
        partner = next((p for p in model.planes if p.axis == 'y'
                        and abs(p.original_mm+row.original_mm) <= 1e-6), None)
        if partner is None or not _movable(partner, allow_auto) or partner.key == key:
            raise ValueError(f'Y={row.original_mm:g} 没有可同步编辑的对侧平面')
        if partner.key in changed and abs(changed[partner.key]+target) > 1e-6:
            raise ValueError('Y 正负侧目标冲突：两侧目标必须互为相反数')
        changed[partner.key] = -target
        synchronized.update((key, partner.key))
    return changed


def validate_targets(model: ModelParameters, targets: Mapping[str, float | str] | None = None,
                     *, allow_auto: bool = False) -> dict:
    """Y 正负同步，其他未修改层保持原值；空修改生成原始方案。"""
    changed = synchronize_targets(model, targets, allow_auto=allow_auto)
    parameters = {'version': 1}
    for row in model.planes:
        if row.key not in changed:
            continue
        target = changed[row.key]
        parameters.setdefault(row.axis, {'planes': []})['planes'].append(
            {'from': row.original_mm, 'to': target})
    if 'y' in parameters:
        parameters['y']['symmetric'] = True
    if len(parameters) == 1:
        parameters['z'] = {'planes': []}
    engine.prepare_source(ET.fromstring(model._source_data), parameters)
    return parameters


# 0.14 舱室初始模型所对应的“默认方案”坐标基准。
# 坐标单位 mm。方案 JSON 可用 "0.14_舱室基准参数" 覆盖其中任意项，
# 以便同一个自动流程也能用于其它原始舱室模型。
DEFAULT_SCHEME_BASELINE = {
    '0.5_双层底高度': 2380.0,
    '0.6_4平台高度': 5195.0,
    '0.7_双壳宽度': 2400.0,
    '0.8_第一个纵桁': 2730.0,
    '0.9_纵桁间距': 2520.0,
    '3.2_3平台高度': 13880.0,
    '3.1_2平台高度': 22565.0,
    'z_list': (2380.0, 5195.0, 8090.0, 10985.0, 13880.0,
               16775.0, 19670.0, 22565.0, 25460.0, 28355.0),
    'y_list': (0.0, 2730.0, 5250.0, 7770.0, 10290.0,
               12810.0, 15330.0, 17850.0, 20370.0, 23100.0),
}
BASELINE_KEY = '0.14_舱室基准参数'

# 参数 -> 默认方案 z_list 下标 -> 该参数变化时是否必须落到舱室平面上。
# 3.2_3平台高度在原始模型中通常只是参考平面，允许只提示、不阻断。
Z_SCHEME_BINDINGS = (
    ('0.5_双层底高度', 0, True),
    ('0.6_4平台高度', 1, True),
    ('3.2_3平台高度', 4, False),
    ('3.1_2平台高度', 7, True),
)


def _finite_scheme_number(value, label):
    if value is None or (isinstance(value, str) and not value.strip()):
        return None
    if isinstance(value, bool):
        raise ValueError(f'{label} 必须是有限数字')
    try:
        result = float(value)
    except (TypeError, ValueError, OverflowError) as exc:
        raise ValueError(f'{label} 必须是有限数字') from exc
    if not math.isfinite(result):
        raise ValueError(f'{label} 必须是有限数字')
    return result


def _baseline_values(scheme: Mapping[str, object]) -> dict:
    """读取默认方案基准；允许方案 JSON 用 0.14_舱室基准参数 覆盖。"""
    baseline = {
        key: (list(value) if isinstance(value, (list, tuple)) else value)
        for key, value in DEFAULT_SCHEME_BASELINE.items()
    }
    custom = scheme.get(BASELINE_KEY)
    if custom is None:
        return baseline
    if not isinstance(custom, Mapping):
        raise ValueError(f'{BASELINE_KEY} 必须是对象')
    for key, value in custom.items():
        if key in ('z_list', 'y_list'):
            if not isinstance(value, (list, tuple)) or not value:
                raise ValueError(f'{BASELINE_KEY}.{key} 必须是非空列表')
            baseline[key] = [_finite_scheme_number(item, f'{BASELINE_KEY}.{key}') for item in value]
        elif key in DEFAULT_SCHEME_BASELINE:
            baseline[key] = _finite_scheme_number(value, f'{BASELINE_KEY}.{key}')
        else:
            raise ValueError(f'{BASELINE_KEY} 含未知字段：{key}')
    return baseline


def _slot_value(scheme: Mapping[str, object], key: str, list_key: str, index: int):
    """优先读取显式参数，缺省时回退到方案 z_list/y_list 的同下标值。"""
    value = _finite_scheme_number(scheme.get(key), f'方案参数 {key}')
    if value is not None:
        return value
    values = scheme.get(list_key) or []
    if not isinstance(values, (list, tuple)):
        raise ValueError(f'方案参数 {list_key} 必须是列表')
    if index < len(values):
        return _finite_scheme_number(values[index], f'方案参数 {list_key}[{index}]')
    return None


def _slot_tolerance(values, index: int, reference: float) -> float:
    gaps = []
    if index > 0:
        gaps.append(abs(reference-values[index-1]))
    if index+1 < len(values):
        gaps.append(abs(values[index+1]-reference))
    gap = min(gaps) if gaps else 1000.0
    return max(50.0, gap*0.1)


def _match_source_plane(model: ModelParameters, axis: str, reference: float,
                        tolerance: float):
    """先按默认基准坐标精确匹配，再在同一结构层附近做最近匹配。

    精确匹配优先保证 2380 只对应 2380、5195 只对应 5195，不会因为
    可编辑平面数量不同而把“3 平台”错配到“2 平台”。
    """
    rows = [row for row in model.planes if row.axis == axis]
    exact = [row for row in rows if abs(row.original_mm-reference) <= 1e-6]
    if exact:
        return min(exact, key=lambda row: (not _movable(row, True),
                                           not row.editable, abs(row.original_mm-reference)))
    near = [row for row in rows if abs(row.original_mm-reference) <= tolerance]
    if not near:
        return None
    return min(near, key=lambda row: (not _movable(row, True), not row.editable,
                                      abs(row.original_mm-reference)))


def build_gui_cabin_targets(model: ModelParameters, scheme: Mapping[str, object],
                            hull_half_breadth: float | None = None) -> tuple[dict[str, float], list[str]]:
    """把当前方案的 Z 平面/双壳宽度自动对应到 0.14 舱室模型的原始平面。

    默认方案基准由 DEFAULT_SCHEME_BASELINE 给出（或方案 JSON 的
    0.14_舱室基准参数 覆盖）。匹配顺序：
      1. 基准坐标精确相等的平面；
      2. 同一层附近（默认相邻层间距的 10%）的最近平面；
      3. Y 方向在源平面数与方案层数相同时，按顺序兜底。

    0.7_双壳宽度 不是直接坐标：内壳 Y 面 = 半船宽 − 双壳宽度。
    hull_half_breadth 传入半船宽（mm）；缺省时先读方案里的
    hull_half_breadth，再用 y_list 末项 + 双壳宽度反推。

    每个变化参数必须真正落到一个可更新平面上，否则明确报错，避免生成
    “参数已改、舱室没变”或“把 3 平台当成 2 平台”的不一致模型。
    """
    if not isinstance(scheme, Mapping):
        raise ValueError('方案参数必须是对象')
    baseline = _baseline_values(scheme)
    z_baseline = [float(value) for value in baseline['z_list']]
    y_baseline_all = [float(value) for value in baseline['y_list']]
    y_baseline = [(index, value) for index, value in enumerate(y_baseline_all) if value > 0]
    y_baseline_values = [value for _, value in y_baseline]
    new_y_all = scheme.get('y_list') or []
    if not isinstance(new_y_all, (list, tuple)):
        raise ValueError('方案参数 y_list 必须是列表')
    new_y = [value for value in (_finite_scheme_number(item, '方案参数 y_list')
                                 for item in new_y_all) if value is not None and value > 0]

    targets: dict[str, float] = {}
    messages: list[str] = []
    errors: list[str] = []
    used: dict[str, str] = {}

    # 双壳宽度：内壳面 Y = 半船宽 − 双壳宽度，需要单独绑定源模型的内壳面。
    target_width = _finite_scheme_number(scheme.get('0.7_双壳宽度'),
                                         '方案参数 0.7_双壳宽度')
    baseline_width = _finite_scheme_number(baseline.get('0.7_双壳宽度'),
                                           f'{BASELINE_KEY}.0.7_双壳宽度')
    half = None
    if hull_half_breadth is not None:
        half = _finite_scheme_number(hull_half_breadth, '船壳半宽')
    if half is None:
        half = _finite_scheme_number(scheme.get('hull_half_breadth'), '船壳半宽')
    if half is None and new_y and target_width is not None:
        half = new_y[-1] + target_width
        messages.append(
            f'双壳宽度：未提供半船宽，按 y_list 末项 {new_y[-1]:g} + '
            f'双壳宽度 {target_width:g} 反推半船宽 {half:g}')
    source_inner = None
    target_inner = None
    if half is not None and baseline_width is not None:
        source_inner = half - baseline_width
    if half is not None and target_width is not None:
        target_inner = half - target_width
    elif new_y:
        target_inner = new_y[-1]
    if source_inner is not None and target_inner is not None:
        if target_width is not None:
            messages.append(
                f'双壳宽度：半船宽 {half:g} − 原双壳宽度 {baseline_width:g} = '
                f'{source_inner:g} → 半船宽 {half:g} − 新双壳宽度 {target_width:g} = '
                f'{target_inner:g}')
        else:
            messages.append(
                f'双壳宽度：半船宽 {half:g} − 原双壳宽度 {baseline_width:g} = '
                f'{source_inner:g} → 目标内壳面 {target_inner:g}')
        if new_y and abs(new_y[-1]-target_inner) > 1e-6:
            mismatch = abs(new_y[-1]-target_inner)
            text = (f'0.7_双壳宽度：y_list 末项 {new_y[-1]:g} 与 '
                    f'半船宽−双壳宽度 {target_inner:g} 不一致')
            if mismatch > 1.0:
                errors.append(text + '；请核对配置表船宽、0.7 和 steps_result.max_y')
            else:
                messages.append(text + '（小数舍入，按内壳面公式）')

    def record(axis, label, reference, target, tolerance, required, optional=False,
               fallback=None):
        row = _match_source_plane(model, axis, reference, tolerance)
        if row is None and fallback is not None:
            row = fallback
            messages.append(f'{label}：未找到基准坐标 {axis.upper()}={reference:g}，'
                            f'按源平面顺序使用 {axis.upper()}={row.original_mm:g}')
        shown = f'{label}（基准 {axis.upper()}={reference:g}）'
        if row is None:
            text = f'{shown} 未找到对应的舱室平面'
            if required and not optional:
                errors.append(text)
            else:
                messages.append(text + '，已跳过')
            return
        if row.key in used:
            messages.append(f'{shown} 与 {used[row.key]} 指向同一平面 {row.key}，已跳过')
            return
        if not _movable(row, True):
            text = (f'{shown} 对应平面 {row.key} 只读（{row.description}），'
                    '无法自动更新')
            # 纯参考平面不参与舱室几何；若模型本身缺少对称参考面，只提示。
            if required and not optional and row.face_count > 0:
                errors.append(text)
            else:
                messages.append(text)
            return
        used[row.key] = label
        if target is None:
            messages.append(f'{shown}：方案未提供目标坐标，保持 {row.original_mm:g}')
            return
        if abs(target-row.original_mm) <= 1e-9:
            messages.append(f'{shown}：{row.original_mm:g} 不变')
            return
        targets[row.key] = target
        messages.append(f'{shown} → {axis.upper()}={target:g}'
                        f'（原 {row.original_mm:g}，{row.description}）')

    for key, index, mandatory in Z_SCHEME_BINDINGS:
        if index >= len(z_baseline):
            raise ValueError(f'默认方案基准 z_list 缺少下标 {index}')
        reference = _finite_scheme_number(baseline.get(key), f'{BASELINE_KEY}.{key}')
        if reference is None:
            reference = z_baseline[index]
        target = _slot_value(scheme, key, 'z_list', index)
        tolerance = _slot_tolerance(z_baseline, index, reference)
        required = target is not None and abs(target-reference) > 1e-6
        record('z', key, reference, target, tolerance, required, optional=not mandatory)

    source_y = sorted((row for row in model.planes if row.axis == 'y'
                       and row.original_mm > 0 and _movable(row, True)),
                      key=lambda row: row.original_mm)
    y_fallback = len(source_y) == len(new_y)
    if len(new_y) != len(y_baseline):
        messages.append(f'Y: 默认方案基准层数 {len(y_baseline)}，当前方案 y_list 层数 '
                        f'{len(new_y)}；按基准层逐项匹配。')
    tail_position = len(y_baseline) - 1 if y_baseline else -1
    for position, (original_index, reference) in enumerate(y_baseline):
        # 最后一层是内壳面，必须用“半船宽 − 双壳宽度”计算，而不是
        # 用默认方案的固定 Y=23100 或 y_list 下标。
        if position == tail_position and source_inner is not None and target_inner is not None:
            tolerance = _slot_tolerance(y_baseline_values, position, reference)
            required = abs(target_inner-source_inner) > 1e-6
            record('y', '0.7_双壳宽度', source_inner, target_inner, tolerance, required)
            continue
        if position >= len(new_y):
            messages.append(f'y_list[{original_index}]（基准 Y={reference:g}）：'
                            '方案未提供目标坐标，已跳过')
            continue
        target = new_y[position]
        tolerance = _slot_tolerance(y_baseline_values, position, reference)
        required = abs(target-reference) > 1e-6
        fallback = source_y[position] if y_fallback and position < len(source_y) else None
        record('y', f'y_list[{original_index}]', reference, target, tolerance, required,
               fallback=fallback)
    # 默认基准之外的附加 Y 层（例如船宽 56000 时多出的 22890 层）。
    # 若它仍符合“第一个纵桁 + n × 纵桁间距”，按默认规律找到源平面；
    # 否则只提示，避免把辅助参考层当成结构层移动。
    base_first = _finite_scheme_number(baseline.get('0.8_第一个纵桁'),
                                       f'{BASELINE_KEY}.0.8_第一个纵桁')
    base_step = _finite_scheme_number(baseline.get('0.9_纵桁间距'),
                                      f'{BASELINE_KEY}.0.9_纵桁间距')
    new_first = _finite_scheme_number(scheme.get('0.8_第一个纵桁'),
                                      '方案参数 0.8_第一个纵桁')
    new_step = _finite_scheme_number(scheme.get('0.9_纵桁间距'),
                                     '方案参数 0.9_纵桁间距')
    for extra in range(max(tail_position, 0), len(new_y)-1):
        target = new_y[extra]
        if target_inner is not None and abs(target-target_inner) <= 1e-6:
            continue
        regular = (
            base_first is not None and base_step is not None
            and new_first is not None and new_step is not None
            and abs(target-(new_first+extra*new_step)) <= 1e-6
        )
        if regular:
            reference = base_first + extra*base_step
            record('y', f'y_list[{extra+1}]', reference, target,
                   max(50.0, abs(base_step)*0.1), False)
        else:
            messages.append(
                f'方案 y_list[{extra+1}]={target:g} 为附加参考层，未自动移动；'
                f'如需联动，请在 "{BASELINE_KEY}" 中补充对应 y_list')

    if errors:
        raise ValueError(
            '舱室平面自动匹配失败：\n' + '\n'.join(f'- {text}' for text in errors)
            + f'\n提示：若该 0.14 模型对应另一套默认方案，请在方案 JSON 中提供 '
              f'"{BASELINE_KEY}" 基准坐标；若涉及 0.7_双壳宽度，请核对配置表 '
              '「主尺度信息」的 MouldedBreadth / 船宽与 0.14 原始舱室是否一致。'
        )
    if targets:
        try:
            validate_targets(model, targets, allow_auto=True)
        except ValueError as exc:
            raise ValueError(f'舱室平面目标校验失败：{exc}') from exc
    ordered = {
        row.key: targets[row.key]
        for row in sorted((row for row in model.planes if row.key in targets),
                          key=lambda row: (row.axis, row.original_mm))
    }
    return ordered, messages


def generate_model(model: ModelParameters, targets: Mapping[str, float | str] | None,
                   output: str | Path, ocx_output: str | Path | None = None,
                   *, allow_auto: bool = False) -> dict:
    """从解析过的源文件生成 IGES + OCX，返回检查报告。

    默认 OCX 路径为 IGES 同名 .ocx；参数记录和报告自动写出，无需手工配置。
    源文件发生变化时要求重新解析，避免把旧参数应用到新模型。
    """
    if hashlib.sha256(model.source.read_bytes()).hexdigest() != model.source_sha256:
        raise ValueError('原始文件在解析后发生变化，请重新加载模型')
    if model.geometry_issues:
        details = '\n'.join(
            f'- {issue.compartment} / {issue.face_id or "未编号面"}：{issue.detail}'
            for issue in model.geometry_issues)
        raise ValueError(
            '0.14 舱室模型存在未闭合边界面，按“不修改几何”的要求停止生成：\n'
            + details
            + '\n请在原始 CAD 中修复上述边界面后重新导出；本流程不会补洞、改点或重算边界。')
    parameters = validate_targets(model, targets, allow_auto=allow_auto)
    output = Path(output).expanduser().resolve()
    if output.suffix.lower() not in ('.igs', '.iges'):
        raise ValueError('IGES 输出扩展名必须为 .igs 或 .iges')
    xml = Path(ocx_output).expanduser().resolve() if ocx_output else output.with_suffix('.ocx')
    if model.source_format == 'iges':
        return engine.generate(model.source, parameters, output, xml,
                               normalized_source=model._source_data, import_report=model.import_report)
    return engine.generate(model.source, parameters, output, xml)


def generate_water_tank(source: Path, output: Path, coordinate_constraints: Mapping) -> Path:
    """单独导出水舱，使用 0.14 舱室生成报告中的坐标控制点。"""
    mappings = {
        axis: engine.AxisParameters(
            axis, {'planes': [{'from': old, 'to': new} for old, new in knots[1:-1]]},
            knots[0][0], knots[-1][0])
        for axis, knots in coordinate_constraints.items()
        if any(old != new for old, new in knots)
    }
    if not mappings:
        shutil.copyfile(source, output)
        return output

    from multiplan.cargo.cabin.iges_import import deform_iges_faces
    deform_iges_faces(source, output, mappings)
    return output


def _compartment_properties(root) -> list[dict]:
    result = []
    for compartment in root.findall('.//{*}Compartment'):
        props = compartment.find('{*}CompartmentProperties')
        item = {'name': compartment.get('name') or compartment.get('id'),
                'id': compartment.get('id'),
                'faces': len(compartment.findall('./{*}CompartmentFace')),
                'volume': None, 'volume_unit': None,
                'center_of_gravity': None}
        if props is not None:
            volume = props.find('{*}Volume')
            if volume is not None:
                item['volume'] = volume.get('numericvalue')
                item['volume_unit'] = volume.get('unit')
            cog = props.find('{*}CenterOfGravity')
            if cog is not None:
                item['center_of_gravity'] = cog.get('coordinates')
        result.append(item)
    return result


def iges_surface_summary(source: str | Path) -> dict:
    """只读统计 IGES 的面/实体/壳与自由边，用于判断能否直接参数化。"""
    source = Path(source).expanduser().resolve()
    occ = ocx.load_occ()
    reader = occ['IGESControl'].IGESControl_Reader()
    if reader.ReadFile(str(source)) != occ['IFSelect'].IFSelect_RetDone:
        raise ValueError('IGES 读取失败，请检查文件内容')
    reader.TransferRoots()
    shape = reader.OneShape()
    if shape.IsNull():
        raise ValueError('IGES 没有可读取的几何')
    from multiplan.cargo.cabin.level_move import shapes_of_type

    def count(kind):
        return len(shapes_of_type(shape, kind, occ))

    faces = count(occ['TopAbs'].TopAbs_FACE)
    solids = count(occ['TopAbs'].TopAbs_SOLID)
    shells = count(occ['TopAbs'].TopAbs_SHELL)
    sewing = occ['BRepBuilderAPI'].BRepBuilderAPI_Sewing(0.001)
    for face in shapes_of_type(shape, occ['TopAbs'].TopAbs_FACE, occ):
        sewing.Add(face)
    sewing.Perform()
    box = occ['Bnd'].Bnd_Box()
    occ['BRepBndLib'].brepbndlib.AddOptimal(shape, box, False, False)
    return {
        'path': str(source),
        'sha256': hashlib.sha256(source.read_bytes()).hexdigest(),
        'faces': faces,
        'solids': solids,
        'shells': shells,
        'free_edges_after_sew': sewing.NbFreeEdges(),
        'multiple_edges_after_sew': sewing.NbMultipleEdges(),
        'bounds_mm': [round(v, 6) for v in box.Get()],
        'closed_solid_ready': solids > 0 or (sewing.NbFreeEdges() == 0 and sewing.NbMultipleEdges() == 0),
    }


def diagnose_model(source: str | Path, reference_iges: str | Path | None = None) -> dict:
    """输出新舱室模型的只读诊断：舱室、平面、几何问题与参考 IGES 状态。"""
    source = Path(source).expanduser().resolve()
    model = inspect_model(source)
    root = ET.fromstring(model._source_data)
    levels = {}
    for axis in ('z', 'y'):
        levels[axis] = [round(row.original_mm, 6) for row in model.planes if row.axis == axis]
    report = {
        'source': str(source),
        'source_sha256': model.source_sha256,
        'source_format': model.source_format,
        'compartment_count': model.compartment_count,
        'face_count': model.face_count,
        'generation_ready': model.generation_ready,
        'compartments': _compartment_properties(root),
        'coordinate_levels_mm': levels,
        'planes': [
            {'key': row.key, 'axis': row.axis, 'original_mm': round(row.original_mm, 6),
             'face_count': row.face_count, 'editable': row.editable,
             'auto_movable': row.auto_movable, 'description': row.description}
            for row in model.planes
        ],
        'geometry_issues': [
            {'kind': issue.kind, 'compartment': issue.compartment, 'face_id': issue.face_id,
             'detail': issue.detail, 'gap_mm': None if issue.gap_mm is None else round(issue.gap_mm, 6)}
            for issue in model.geometry_issues
        ],
    }
    if reference_iges:
        report['reference_iges'] = iges_surface_summary(reference_iges)
    return report


def _main():
    import argparse
    parser = argparse.ArgumentParser(description='仓室模型只读诊断（不修改几何）')
    parser.add_argument('source', help='0.14 仓室模型：.3docx/.ocx/.xml/.igs/.iges')
    parser.add_argument('--reference-iges', help='可选的 0.15 水舱/合并 IGES')
    parser.add_argument('--json', help='诊断 JSON 输出路径；缺省打印到标准输出')
    args = parser.parse_args()
    report = diagnose_model(args.source, args.reference_iges)
    text = json.dumps(report, ensure_ascii=False, indent=2)
    if args.json:
        Path(args.json).write_text(text + '\n', encoding='utf-8')
        print(f'诊断已写入：{args.json}')
    else:
        print(text)
    return 0 if report['generation_ready'] else 2


if __name__ == '__main__':
    raise SystemExit(_main())
