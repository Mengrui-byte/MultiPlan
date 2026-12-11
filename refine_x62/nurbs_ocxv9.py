# -*- coding: utf-8 -*-

"""
===========================================================
OCC NURBS 截面曲线 v9：重叠去重、连续定向和真实节点导出
===========================================================

功能：
-----------------------------------------------------------
1. 从 IGES / 3DOCX / XML 中读取 NURBS 曲面
2. 进行截面求交
3. 精确裁剪位于范围内的 curve 子段
4. 导出：
    - XML
    - IGES
5. 错误/警告诊断：保留范围内曲线的合并/逐条 IGS、BREP、布尔拓扑及异常报告

核心升级：
-----------------------------------------------------------
旧版：
    基于 sample 点粗略裁剪

新版：
    基于：
        - 参数域递归细分
        - OCC 精确求值
        - 二分法边界逼近
        - Geom_TrimmedCurve 精确生成

v9 增加：
-----------------------------------------------------------
- OCC General Fuse 拆分重叠区间，按拓扑身份去重
- 端点连通图分链、去重、短支路清理和短缺口补线，最终校验单一连续轮廓
- 容差内唯一端点连接直接对齐，真实缺口才补线并再次检查交叉
- 低阶曲线精确升至三阶，高阶曲线按误差限制近似，写出实际 knot 和 weight
- 输出前检查端点连续性、整条曲线范围及截面平面

注意：保留 v8 的采样裁剪策略；极窄的进出范围仍可能漏检。
容差按当前 OCC 几何坐标单位设置，与 output_unit 无关。

===========================================================
"""

import os
import sys
import re
import math
import json
import tempfile
import traceback
import warnings
import zipfile
import xml.etree.ElementTree as ET

from collections import OrderedDict
from contextvars import ContextVar
from dataclasses import asdict, dataclass, replace
from datetime import datetime
from functools import wraps
from threading import RLock
from typing import Optional

from OCC.Core.gp import gp_Pnt, gp_Pln, gp_Dir, gp_Vec

from OCC.Core.TopoDS import TopoDS_Compound, TopoDS_Iterator, topods
from OCC.Core.TopAbs import TopAbs_EDGE, TopAbs_REVERSED, TopAbs_VERTEX

from OCC.Core.TopExp import TopExp_Explorer

from OCC.Core.BRep import BRep_Builder, BRep_Tool
from OCC.Core.BRepTools import breptools
from OCC.Core.BRepCheck import BRepCheck_Analyzer

from OCC.Core.BRepBuilderAPI import (
    BRepBuilderAPI_MakeFace,
    BRepBuilderAPI_MakeEdge,
    BRepBuilderAPI_Copy,
)

from OCC.Core.BRepAlgoAPI import BRepAlgoAPI_Section
from OCC.Core.BOPAlgo import BOPAlgo_Builder
from OCC.Core.TopTools import TopTools_IndexedMapOfShape, TopTools_ListIteratorOfListOfShape

from OCC.Core.Geom import (
    Geom_Curve,
    Geom_BSplineCurve,
    Geom_BSplineSurface,
    Geom_TrimmedCurve,
)

from OCC.Core.GeomConvert import GeomConvert_ApproxCurve, geomconvert
from OCC.Core.GC import GC_MakeSegment

from OCC.Core.GCPnts import GCPnts_AbscissaPoint

from OCC.Core.GeomAdaptor import GeomAdaptor_Curve
from OCC.Core.GeomAbs import (
    GeomAbs_Line, GeomAbs_Circle, GeomAbs_Ellipse, GeomAbs_Hyperbola,
    GeomAbs_Parabola, GeomAbs_BezierCurve, GeomAbs_BSplineCurve, GeomAbs_C0,
)

from OCC.Core.TColgp import (
    TColgp_Array1OfPnt,
    TColgp_Array2OfPnt,
)

from OCC.Core.TColStd import (
    TColStd_Array1OfReal,
    TColStd_Array1OfInteger,
)

from OCC.Core.IGESControl import (
    IGESControl_Reader,
    IGESControl_Writer,
)

from OCC.Core.IFSelect import IFSelect_RetDone
from OCC.Core.IGESData import IGESData_IGESWriter, IGESData_Protocol
from OCC.Core.Interface import Interface_Static

from OCC.Core.Bnd import Bnd_Box
from OCC.Core.BndLib import BndLib_Add3dCurve
from OCC.Core.BRepBndLib import brepbndlib


# =========================================================
# 单位
# =========================================================

UNIT_TO_M = {
    "Um": 1.0,
    "mm": 1e-3,
}

def expand3Dpoint(line, point, scale, weight=1.0):
    ControlPoint = ET.SubElement(line, 'ocx:ControlPoint', attrib={"weight": str(weight)})
    Point3D = ET.SubElement(ControlPoint, 'ocx:Point3D')
    ET.SubElement(Point3D, "ocx:X", attrib={"numericvalue": str(point.X() * scale), "unit":"Um"})
    ET.SubElement(Point3D, "ocx:Y", attrib={"numericvalue": str(point.Y() * scale), "unit":"Um"})
    ET.SubElement(Point3D, "ocx:Z", attrib={"numericvalue": str(point.Z() * scale), "unit":"Um"})

# =========================================================
# 参数
# =========================================================

@dataclass
class SectionParams:
    """
    截面参数设置
    """

    input_geometry: str

    axis: str
    value: float

    xmin: Optional[float] = None
    xmax: Optional[float] = None

    ymin: Optional[float] = None
    ymax: Optional[float] = None

    zmin: Optional[float] = None
    zmax: Optional[float] = None

    input_unit: str = "mm"
    output_unit: str = "mm"

    samples: int = 500

    fit_tol: float = 1e-6

    min_curve_length: float = 1e-4

    duplicate_tol: float = 1e-7

    boundary_tol: float = 1e-10

    recursive_clip_depth: int = 50

    export_iges: bool = True

    export_iges_path: str = "section_curves.igs"

    output_xml: str = "debug_output.xml"

    # 以下均为几何坐标单位的距离，不是曲线参数域容差。
    overlap_tol: float = 1e-7

    connection_tol: float = 1e-5

    # 已有端点连接的识别精度；connection_tol 仅用于悬空端点间隙修复。
    endpoint_tol: float = 1e-7

    # 最终始终要求单轮廓。True 禁止自动补线/删短支路，仅做严格检查。
    require_single_contour: bool = False

    # 几何坐标单位。None 自动取 max(connection_tol, 包围盒对角线 * 1e-4,
    # min_curve_length * 10)。补线可大于 connection_tol，但不能超过此上限。
    max_bridge_gap: Optional[float] = None

    # 仅删除挂在分叉节点上的短末端支路，不删除独立短链或完整闭环。
    # None 使用 max_bridge_gap；0 禁止删除支路。
    short_branch_tol: Optional[float] = None

    # 异常/警告诊断始终启用，与 export_iges 无关。None 使用正常 IGS 路径旁的
    # <文件名>_diagnostics；每次有问题的截取另建唯一子目录，不覆盖其他截面。
    diagnostic_dir: Optional[str] = None


# =========================================================
# 非侵入式截面诊断：仅保存几何和报告，不参与裁剪、去重、补线或拟合
# =========================================================

_SECTION_DIAGNOSTICS = ContextVar("section_curve_diagnostics", default=None)
_SECTION_WARNING_LOCK = RLock()
_SECTION_WARNING_USERS = 0
_SECTION_WARNING_HOOK = None
_SECTION_WARNING_PREVIOUS = None


def _start_section_warning_capture():
    """所有活跃截面共用一个转发器，不修改过滤规则或 warning registry。"""
    global _SECTION_WARNING_USERS, _SECTION_WARNING_HOOK, _SECTION_WARNING_PREVIOUS
    with _SECTION_WARNING_LOCK:
        if _SECTION_WARNING_USERS == 0:
            previous_showwarning = warnings.showwarning

            def showwarning(message, category, filename, lineno, file=None, line=None):
                state = _SECTION_DIAGNOSTICS.get()
                if state is not None:
                    try:
                        state.record("WARNING", f"{category.__name__}: {message} ({filename}:{lineno})")
                    except Exception:
                        # 记录失败不能阻止调用方原有的警告显示。
                        pass
                previous_showwarning(message, category, filename, lineno, file=file, line=line)

            _SECTION_WARNING_PREVIOUS = previous_showwarning
            _SECTION_WARNING_HOOK = showwarning
            warnings.showwarning = showwarning
        _SECTION_WARNING_USERS += 1


def _stop_section_warning_capture():
    global _SECTION_WARNING_USERS, _SECTION_WARNING_HOOK, _SECTION_WARNING_PREVIOUS
    with _SECTION_WARNING_LOCK:
        _SECTION_WARNING_USERS -= 1
        if _SECTION_WARNING_USERS == 0:
            # 调用方若在截面运行期间主动换了 hook，不覆盖其新设置。
            if warnings.showwarning is _SECTION_WARNING_HOOK:
                warnings.showwarning = _SECTION_WARNING_PREVIOUS
            _SECTION_WARNING_HOOK = None
            _SECTION_WARNING_PREVIOUS = None


def _write_precise_iges(writer, path):
    """Use 17 significant digits for actual IGES parameter serialization.

    IGESControl_Writer.Write constructs its own IGESData writer with a short
    real format. Changing the global resolution does not fix that rounding.
    SetFormat(reset=True) also disables its secondary format for small values.
    """
    writer.ComputeModel()
    model = writer.Model()
    serializer = IGESData_IGESWriter(model)
    serializer.FloatWriter().SetFormat("%.17g", True)
    serializer.SendModel(IGESData_Protocol.DownCast(model.Protocol()))
    success, payload = serializer.Print()
    if not success:
        return False
    with open(os.fspath(path), "w", encoding="ascii", newline="\n") as stream:
        stream.write(payload)
    return bool(payload)


def _write_diagnostic_brep(shape, path):
    """Native BREP retains knots, weights, edge ranges and topology tolerances."""
    if shape.IsNull():
        raise ValueError("不能导出空 BREP shape")
    # Python owns path handling, including Chinese directories on Windows.
    payload = breptools.Write(shape)
    if not payload:
        raise OSError("BREP Write 未生成有效数据")
    with open(os.fspath(path), "w", encoding="ascii", newline="\n") as stream:
        stream.write(payload)


def _diagnostic_compound(shapes):
    result = TopoDS_Compound()
    builder = BRep_Builder()
    builder.MakeCompound(result)
    for shape in shapes:
        builder.Add(result, shape)
    return result


def _diagnostic_shape_metadata(shape):
    """Record tolerances from the stored topology, without repairing it."""
    result = {"orientation": int(shape.Orientation()), "edges": [], "vertices": []}
    explorer = TopExp_Explorer(shape, TopAbs_EDGE)
    while explorer.More():
        edge = topods.Edge(explorer.Current())
        item = {"index": len(result["edges"]) + 1,
                "orientation": int(edge.Orientation()), "tolerance": BRep_Tool.Tolerance(edge)}
        curve, first, last = BRep_Tool.Curve(edge)
        item["parameter_range"] = [first, last]
        if curve is not None:
            start, end = curve.Value(first), curve.Value(last)
            item["start"] = [start.X(), start.Y(), start.Z()]
            item["end"] = [end.X(), end.Y(), end.Z()]
        result["edges"].append(item)
        explorer.Next()
    explorer = TopExp_Explorer(shape, TopAbs_VERTEX)
    while explorer.More():
        vertex = topods.Vertex(explorer.Current())
        point = BRep_Tool.Pnt(vertex)
        result["vertices"].append({"index": len(result["vertices"]) + 1,
                                   "point": [point.X(), point.Y(), point.Z()],
                                   "tolerance": BRep_Tool.Tolerance(vertex)})
        explorer.Next()
    return result


def _write_diagnostic_iges(curves, path):
    """直接写原始 Geom_Curve，避免诊断再次依赖失败的拓扑建边操作。"""
    writer = IGESControl_Writer("MM", 0)
    for curve in curves:
        if not writer.AddGeom(curve):
            raise RuntimeError("IGES AddGeom 返回 False")
    if not _write_precise_iges(writer, path):
        raise OSError(f"IGES Write 返回 False: {path}")
    if not os.path.isfile(path) or os.path.getsize(path) == 0:
        raise OSError(f"IGES 未生成有效文件: {path}")


class _SectionDiagnostics:
    def __init__(self, params):
        self.params = params
        self.stage = "validate_params"
        self.raw_curves = []
        self.raw_complete = False
        self.current_curves = []
        self.clipping_curve = None
        self.events = []
        self.snapshots = []
        self.shape_snapshots = []
        self.repairs = []

    def record(self, level, message, *, stage=None, curves=None, trace=None):
        event = {"level": level, "stage": stage or self.stage, "message": str(message)}
        if trace:
            event["traceback"] = trace
        if curves is not None:
            # 保存触发处的输入顺序，对应终端 curve=N（可能已经拆分/去重）。
            snapshot = list(curves)
            folder = f"event_{len(self.events) + 1:03d}_curves"
            self.snapshots.append((folder, snapshot))
            event["curves_directory"] = folder
        self.events.append(event)

    def record_shapes(self, label, shapes, *, stage, metadata=None):
        # Copy the whole compound once so shared topology is retained and later
        # Boolean operations cannot mutate the diagnostic tolerances in place.
        folder = f"shape_{len(self.shape_snapshots) + 1:03d}_{label}"
        entry = {"directory": folder, "stage": stage, "metadata": metadata or {}}
        self.shape_snapshots.append((entry, None, []))
        try:
            copied = BRepBuilderAPI_Copy(_diagnostic_compound(shapes), True, False).Shape()
            children = []
            iterator = TopoDS_Iterator(copied)
            while iterator.More():
                children.append(iterator.Value())
                iterator.Next()
            self.shape_snapshots[-1] = (entry, copied, children)
        except Exception as exc:
            entry["snapshot_error"] = f"{type(exc).__name__}: {exc}"

    def _export_set(self, directory, curves):
        os.makedirs(directory, exist_ok=True)
        result = {"curve_count": len(curves), "curves": [], "combined_file": None,
                  "combined_brep_file": None}
        exportable = []
        brep_exportable = []
        for i, curve in enumerate(curves, 1):
            item = {"index": i, "file": f"curve_{i:04d}.igs"}
            try:
                _write_diagnostic_iges([curve], os.path.join(directory, item["file"]))
                exportable.append((i, curve))
                item["exported"] = True
            except Exception as exc:
                item["exported"] = False
                item["export_error"] = f"{type(exc).__name__}: {exc}"
            # BREP topology building and IGES geometry transfer fail
            # independently; keep either successful representation.
            item["brep_file"] = f"curve_{i:04d}.brep"
            try:
                maker = BRepBuilderAPI_MakeEdge(curve, curve.FirstParameter(), curve.LastParameter())
                if not maker.IsDone():
                    raise RuntimeError(f"BREP 建边失败: {maker.Error()}")
                edge = maker.Edge()
                _write_diagnostic_brep(edge, os.path.join(directory, item["brep_file"]))
                brep_exportable.append((i, edge))
                item["brep_exported"] = True
                try:
                    item["brep_topology"] = _diagnostic_shape_metadata(edge)
                except Exception as exc:
                    item["brep_metadata_error"] = f"{type(exc).__name__}: {exc}"
            except Exception as exc:
                item["brep_exported"] = False
                item["brep_export_error"] = f"{type(exc).__name__}: {exc}"
            # 元数据失败不影响已经写出的曲线，也不阻止后面的曲线导出。
            try:
                first, last = curve.FirstParameter(), curve.LastParameter()
                a, b = curve.Value(first), curve.Value(last)
                item.update(parameter_range=[first, last],
                            start=[a.X(), a.Y(), a.Z()], end=[b.X(), b.Y(), b.Z()],
                            length=curve_length(curve))
            except Exception as exc:
                item["metadata_error"] = f"{type(exc).__name__}: {exc}"
            result["curves"].append(item)
        result["combined_curve_indices"] = [i for i, _ in exportable]
        if exportable:
            try:
                _write_diagnostic_iges([c for _, c in exportable],
                                       os.path.join(directory, "all_curves.igs"))
                result["combined_file"] = "all_curves.igs"
            except Exception as exc:
                result["combined_error"] = f"{type(exc).__name__}: {exc}"
        result["combined_brep_curve_indices"] = [i for i, _ in brep_exportable]
        if brep_exportable:
            try:
                _write_diagnostic_brep(_diagnostic_compound([edge for _, edge in brep_exportable]),
                                       os.path.join(directory, "all_curves.brep"))
                result["combined_brep_file"] = "all_curves.brep"
            except Exception as exc:
                result["combined_brep_error"] = f"{type(exc).__name__}: {exc}"
        return result

    def _export_shapes(self, directory, shape, children):
        os.makedirs(directory, exist_ok=True)
        result = {"shapes": [], "combined_file": None}
        for i, child in enumerate(children, 1):
            item = {"index": i, "file": f"shape_{i:04d}.brep"}
            try:
                _write_diagnostic_brep(child, os.path.join(directory, item["file"]))
                item["exported"] = True
            except Exception as exc:
                item["exported"] = False
                item["export_error"] = f"{type(exc).__name__}: {exc}"
            try:
                item["topology"] = _diagnostic_shape_metadata(child)
            except Exception as exc:
                item["metadata_error"] = f"{type(exc).__name__}: {exc}"
            result["shapes"].append(item)
        try:
            _write_diagnostic_brep(shape, os.path.join(directory, "all_shapes.brep"))
            result["combined_file"] = "all_shapes.brep"
        except Exception as exc:
            result["combined_error"] = f"{type(exc).__name__}: {exc}"
        return result

    def dump(self):
        if not self.events:
            return
        params = self.params
        root = params.diagnostic_dir
        if root is None:
            root = os.path.splitext(os.fspath(params.export_iges_path))[0] + "_diagnostics"
        root = os.path.abspath(root)
        os.makedirs(root, exist_ok=True)
        label = re.sub(r"[^A-Za-z0-9_.-]+", "_", f"{params.axis}_{params.value}")
        directory = tempfile.mkdtemp(
            prefix=datetime.now().strftime("%Y%m%d_%H%M%S_%f_") + label + "_", dir=root,
        )
        print(f"[section diagnostic] 本次曲线诊断目录: {directory}", file=sys.stderr, flush=True)
        report = {
            "parameters": asdict(params),
            "stage": self.stage,
            "clipping_complete": self.raw_complete,
            "notes": [
                "clipped_curves 是范围裁剪后、去重/补线/拟合前的 curve，编号从 1 开始。",
                "event_*_curves 对应各事件触发处的曲线顺序，用于对照该阶段终端 curve 编号。",
                "坐标保留 OCC 当前几何坐标，IGS 单位为 MM，与正常 IGS 导出一致；不按 output_unit 缩放。",
                "clipping_complete=false 表示裁剪尚未完成，仅能保存已提取的范围内曲线。",
                "failed_clipping_curve_unclipped 若存在，是裁剪失败的原始边曲线，可能超出范围。",
                "IGS 参数使用 17 位有效数字；BREP 保存原生曲线参数、权重和拓扑容差，两种格式独立导出。",
                "shape_* 保存布尔运算当时的实际输入/输出拓扑；curve_* BREP 是按曲线重建的边。",
            ],
            "events": self.events,
            "repairs": self.repairs,
            "curve_sets": {},
            "shape_snapshots": [],
        }
        sets = [("clipped_curves", self.raw_curves)] + self.snapshots
        if self.clipping_curve is not None:
            sets.append(("failed_clipping_curve_unclipped", [self.clipping_curve]))
        for folder, curves in sets:
            try:
                report["curve_sets"][folder] = self._export_set(os.path.join(directory, folder), curves)
            except Exception as exc:
                report["curve_sets"][folder] = {"export_error": f"{type(exc).__name__}: {exc}"}
        for entry, shape, children in self.shape_snapshots:
            entry = dict(entry)
            if shape is not None:
                try:
                    entry.update(self._export_shapes(os.path.join(directory, entry["directory"]),
                                                     shape, children))
                except Exception as exc:
                    entry["export_error"] = f"{type(exc).__name__}: {exc}"
            report["shape_snapshots"].append(entry)
        with open(os.path.join(directory, "report.json"), "w", encoding="utf-8") as stream:
            json.dump(report, stream, ensure_ascii=False, indent=2, default=str)
        for folder, result in report["curve_sets"].items():
            failures = sum(not item["exported"] for item in result.get("curves", []))
            brep_failures = sum(not item.get("brep_exported", False) for item in result.get("curves", []))
            if failures or brep_failures or any(key in result for key in
                                                ("export_error", "combined_error", "combined_brep_error")):
                print(f"[section diagnostic] {folder} 部分导出失败，详见 report.json", file=sys.stderr, flush=True)
        if not self.raw_curves:
            print("[section diagnostic] 尚无范围内曲线可导出，已保存参数和错误报告。", file=sys.stderr, flush=True)


def _record_section_shapes(params, label, shapes, *, stage="overlap", metadata=None):
    """Retain Boolean topology snapshots; write them only if this run has an issue."""
    state = _SECTION_DIAGNOSTICS.get()
    if state is None:
        return
    try:
        safe_label = re.sub(r"[^A-Za-z0-9_.-]+", "_", str(label))
        state.record_shapes(safe_label, list(shapes), stage=stage, metadata=metadata)
    except Exception as exc:
        # Diagnostics must never mask the original Boolean operation result.
        print(f"[section diagnostic] topology snapshot failed: {exc}", file=sys.stderr, flush=True)


def _diagnostic_stage(stage, curves=None):
    state = _SECTION_DIAGNOSTICS.get()
    if state is not None:
        state.stage = stage
        if curves is not None:
            state.current_curves = curves


def _record_section_issue(params, level, message, *, stage, curves=None):
    """同时支持主流程和独立调用 overlap/order；诊断失败不影响原有行为。"""
    try:
        state = _SECTION_DIAGNOSTICS.get()
        standalone = state is None
        if standalone:
            state = _SectionDiagnostics(params)
            state.stage = stage
            state.raw_curves = list(curves) if curves is not None else []
            # 独立调用没有本次裁剪上下文，报告不能声称裁剪已完成。
        state.record(level, message, stage=stage, curves=curves)
        if standalone:
            state.dump()
    except Exception as exc:
        print(f"[section diagnostic] 诊断导出失败: {exc}", file=sys.stderr, flush=True)


def _capture_section_diagnostics(function):
    @wraps(function)
    def wrapped(params, *args, **kwargs):
        state = _SectionDiagnostics(params)
        token = _SECTION_DIAGNOSTICS.set(state)
        warning_capture_started = False
        try:
            _start_section_warning_capture()
            warning_capture_started = True
            return function(params, *args, **kwargs)
        except Exception as exc:
            try:
                state.record("ERROR", f"{type(exc).__name__}: {exc}",
                             curves=state.current_curves, trace=traceback.format_exc())
            except Exception:
                # 即使错误记录本身失败，仍将原业务异常交还调用方。
                pass
            raise
        finally:
            try:
                if warning_capture_started:
                    _stop_section_warning_capture()
                state.dump()
            except Exception as exc:
                try:
                    print(f"[section diagnostic] 诊断导出失败: {exc}", file=sys.stderr, flush=True)
                except Exception:
                    pass
            finally:
                _SECTION_DIAGNOSTICS.reset(token)
    return wrapped


# =========================================================
# 单位换算
# =========================================================

def unit_scale(input_unit, output_unit):
    """
    计算输入输出单位缩放。

    参数：
    ---------------------------------------------------
    input_unit:
        输入单位

    output_unit:
        输出单位

    返回：
    ---------------------------------------------------
    float
    """

    input_unit = input_unit.strip()
    output_unit = output_unit.strip()

    if input_unit not in UNIT_TO_M:
        raise ValueError(f"未知输入单位: {input_unit}")

    if output_unit not in UNIT_TO_M:
        raise ValueError(f"未知输出单位: {output_unit}")

    return UNIT_TO_M[input_unit] / UNIT_TO_M[output_unit]


# =========================================================
# OCC Array
# =========================================================

def occ_real_array(values):
    arr = TColStd_Array1OfReal(1, len(values))

    for i, v in enumerate(values, start=1):
        arr.SetValue(i, float(v))

    return arr


def occ_int_array(values):
    arr = TColStd_Array1OfInteger(1, len(values))

    for i, v in enumerate(values, start=1):
        arr.SetValue(i, int(v))

    return arr


# =========================================================
# knot 压缩
# =========================================================

def compress_knots(full_knots):
    """
    OCC knot 压缩。

    参数：
    ---------------------------------------------------
    full_knots:
        完整 knot 列表

    返回：
    ---------------------------------------------------
    knots, mults
    """

    knots = []
    mults = []

    for k in full_knots:

        if not knots or abs(k - knots[-1]) > 1e-12:
            knots.append(k)
            mults.append(1)
        else:
            mults[-1] += 1

    return knots, mults


# =========================================================
# 文本读取
# =========================================================

def read_3docx_text(path):
    """
    读取 3DOCX/XML 文本。
    """

    try:
        texts = []

        with zipfile.ZipFile(path, "r") as z:

            for name in z.namelist():

                if name.endswith(".xml"):
                    s = z.read(name).decode(
                        "utf-8",
                        errors="ignore",
                    )

                    texts.append(s)

        text = "\n".join(texts)

    except zipfile.BadZipFile:

        with open(path, "r", encoding="utf-8", errors="ignore") as f:
            text = f.read()

    return (
        text.replace("&lt;", "<")
        .replace("&gt;", ">")
        .replace("&quot;", '"')
        .replace("&apos;", "'")
        .replace("&amp;", "&")
    )


# =========================================================
# surface xml
# =========================================================

def float_list(s):
    return [float(x) for x in s.strip().split()]


def find_all_surface_nodes(text):
    return re.findall(
        r"<ocx:NURBSSurface\b.*?</ocx:NURBSSurface>",
        text,
        flags=re.S,
    )


def parse_surface_node(surface_xml):
    """
    解析 NURBS surface XML。
    """

    clean_xml = re.sub(r"\bocx:", "", surface_xml)

    root = ET.fromstring(clean_xml)

    u_prop = root.find("U_NURBSproperties")
    v_prop = root.find("V_NURBSproperties")

    u_degree = int(u_prop.attrib["degree"])
    v_degree = int(v_prop.attrib["degree"])

    u_count = int(u_prop.attrib["numCtrlPts"])
    v_count = int(v_prop.attrib["numCtrlPts"])

    u_knots_full = float_list(
        root.find("UknotVector").attrib["value"]
    )

    v_knots_full = float_list(
        root.find("VknotVector").attrib["value"]
    )

    ctrl_pts = []

    for cp in root.find("ControlPtList").findall("ControlPoint"):
        ctrl_pts.append(
            float_list(cp.attrib["coordinates"])
        )

    return {
        "u_degree": u_degree,
        "v_degree": v_degree,
        "u_count": u_count,
        "v_count": v_count,
        "u_knots_full": u_knots_full,
        "v_knots_full": v_knots_full,
        "ctrl_pts": ctrl_pts,
    }


# =========================================================
# build surface
# =========================================================

def build_surface(data, scale):
    """
    构建 OCC BSpline Surface。
    """

    u_count = data["u_count"]
    v_count = data["v_count"]

    poles = TColgp_Array2OfPnt(
        1,
        u_count,
        1,
        v_count,
    )

    idx = 0

    for v in range(1, v_count + 1):

        for u in range(1, u_count + 1):

            x, y, z = data["ctrl_pts"][idx]

            poles.SetValue(
                u,
                v,
                gp_Pnt(
                    x * scale,
                    y * scale,
                    z * scale,
                ),
            )

            idx += 1

    u_knots, u_mults = compress_knots(
        data["u_knots_full"]
    )

    v_knots, v_mults = compress_knots(
        data["v_knots_full"]
    )

    return Geom_BSplineSurface(
        poles,
        occ_real_array(u_knots),
        occ_real_array(v_knots),
        occ_int_array(u_mults),
        occ_int_array(v_mults),
        data["u_degree"],
        data["v_degree"],
        False,
        False,
    )


# =========================================================
# IGES
# =========================================================

_SURFACE_CACHE = OrderedDict()
_SURFACE_CACHE_LOCK = RLock()
_SURFACE_CACHE_READ_ATTEMPTS = 2
_SURFACE_CACHE_MAX_ENTRIES = 4


def _normalize_geometry_path(path):
    """Return one stable cache key for equivalent filesystem paths."""

    value = os.path.expanduser(os.fspath(path))
    value = os.path.abspath(value)
    value = os.path.realpath(value)
    return os.path.normcase(value)


def _geometry_file_signature(path):
    """Return the metadata used to invalidate a cached geometry file."""

    stat_result = os.stat(path)
    return (
        stat_result.st_dev,
        stat_result.st_ino,
        stat_result.st_size,
        stat_result.st_mtime_ns,
        stat_result.st_ctime_ns,
    )


def load_surfaces_from_iges(path):
    """
    读取 IGES。
    """

    reader = IGESControl_Reader()

    status = reader.ReadFile(path)

    if status != IFSelect_RetDone:
        raise RuntimeError(
            f"IGES file read failed: {path} (status={status})"
        )

    reader.TransferRoots()

    shape = reader.OneShape()

    if shape.IsNull():
        raise RuntimeError(
            f"IGES did not produce a valid shape: {path}"
        )

    return shape


def get_cached_surfaces_from_iges(path, *, force_reload=False):
    """Load an IGES shape once and reuse it while the source file is unchanged.

    The cache key is the normalized absolute path. Filesystem identity, size,
    and nanosecond timestamps invalidate an existing entry. A file that changes
    during loading is retried once and is never cached inconsistently.
    """

    normalized_path = _normalize_geometry_path(path)

    with _SURFACE_CACHE_LOCK:
        try:
            signature = _geometry_file_signature(normalized_path)
        except OSError:
            _SURFACE_CACHE.pop(normalized_path, None)
            raise

        cached = _SURFACE_CACHE.get(normalized_path)

        if (
            not force_reload
            and cached is not None
            and cached[0] == signature
        ):
            _SURFACE_CACHE.move_to_end(normalized_path)
            return cached[1]

        # A failed refresh must not leave a stale entry available for reuse.
        _SURFACE_CACHE.pop(normalized_path, None)

        for _ in range(_SURFACE_CACHE_READ_ATTEMPTS):
            signature_before = _geometry_file_signature(normalized_path)
            shape = load_surfaces_from_iges(normalized_path)
            signature_after = _geometry_file_signature(normalized_path)

            if signature_before == signature_after:
                _SURFACE_CACHE[normalized_path] = (
                    signature_after,
                    shape,
                )
                _SURFACE_CACHE.move_to_end(normalized_path)

                while len(_SURFACE_CACHE) > _SURFACE_CACHE_MAX_ENTRIES:
                    _SURFACE_CACHE.popitem(last=False)

                return shape

        raise RuntimeError(
            "IGES source changed repeatedly while it was being loaded: "
            f"{normalized_path}"
        )


def clear_surface_cache(path=None):
    """Clear one cached IGES shape, or all shapes when path is omitted.

    Returns the number of cache entries removed.
    """

    with _SURFACE_CACHE_LOCK:
        if path is None:
            removed = len(_SURFACE_CACHE)
            _SURFACE_CACHE.clear()
            return removed

        normalized_path = _normalize_geometry_path(path)
        return int(_SURFACE_CACHE.pop(normalized_path, None) is not None)


# =========================================================
# plane
# =========================================================

def make_section_plane(axis, value):
    """
    创建截面平面。
    """

    axis = axis.lower()

    if axis == "x":
        return gp_Pln(
            gp_Pnt(value, 0, 0),
            gp_Dir(1, 0, 0),
        )

    if axis == "y":
        return gp_Pln(
            gp_Pnt(0, value, 0),
            gp_Dir(0, 1, 0),
        )

    if axis == "z":
        return gp_Pln(
            gp_Pnt(0, 0, value),
            gp_Dir(0, 0, 1),
        )

    raise ValueError("axis 必须为 x/y/z")


# =========================================================
# bbox
# =========================================================

def print_bbox(shape):
    """
    打印 bbox。
    """

    box = Bnd_Box()

    brepbndlib.Add(shape, box)

    xmin, ymin, zmin, xmax, ymax, zmax = box.Get()

    print("\n========== BBOX ==========")
    print("xmin xmax =", xmin, xmax)
    print("ymin ymax =", ymin, ymax)
    print("zmin zmax =", zmin, zmax)
    print("==========================\n")


# =========================================================
# section
# =========================================================

def section_surfaces(shape, plane):
    """
    截面求交。
    """

    section = BRepAlgoAPI_Section(
        shape,
        plane,
        False,
    )

    section.ComputePCurveOn1(True)

    section.SetNonDestructive(True)

    section.Approximation(False)

    section.Build()

    # OCC 的警告不一定以 Python warning 发出；仅记录，不改变 IsDone 的判断。
    try:
        if section.HasWarnings():
            message = "OCC 截面求交返回警告"
            try:
                message += "\n" + (section.DumpWarnings() or "")
            except Exception as exc:
                message += f"（无法读取警告报告: {exc}）"
            state = _SECTION_DIAGNOSTICS.get()
            if state is not None:
                state.record("WARNING", message, stage="section")
            print(f"[section WARNING] {message}", file=sys.stderr, flush=True)
    except Exception as exc:
        print(f"[section diagnostic] 无法读取 OCC 截面警告: {exc}", file=sys.stderr, flush=True)

    if not section.IsDone():
        raise RuntimeError("截面失败")

    return section.Shape()


# =========================================================
# range
# =========================================================

def point_in_range(p, params):
    """
    判断点是否位于范围内。
    """

    x = p.X()
    y = p.Y()
    z = p.Z()

    if params.xmin is not None and x < params.xmin:
        return False

    if params.xmax is not None and x > params.xmax:
        return False

    if params.ymin is not None and y < params.ymin:
        return False

    if params.ymax is not None and y > params.ymax:
        return False

    if params.zmin is not None and z < params.zmin:
        return False

    if params.zmax is not None and z > params.zmax:
        return False

    return True


def classify_param(curve, u, params):
    """
    判断参数点是否在范围内。
    """

    p = curve.Value(u)

    return point_in_range(p, params)


# =========================================================
# curve fully inside
# =========================================================

def curve_is_fully_inside_range(
    curve,
    params,
    samples=64,
):
    """
    判断整条曲线是否完全位于范围内。
    """

    first = curve.FirstParameter()
    last = curve.LastParameter()

    for i in range(samples):

        u = first + (last - first) * i / (samples - 1)

        if not classify_param(curve, u, params):
            return False

    return True


# =========================================================
# recursive clip
# =========================================================

def recursive_collect_intervals(
    curve,
    ua,
    ub,
    inside_a,
    inside_b,
    params,
    result,
    depth=0,
):
    """
    递归细分参数域。
    """

    if depth > params.recursive_clip_depth:

        if inside_a and inside_b:
            result.append((ua, ub))

        return

    if abs(ub - ua) < params.boundary_tol:

        if inside_a and inside_b:
            result.append((ua, ub))

        return

    um = 0.5 * (ua + ub)

    inside_m = classify_param(
        curve,
        um,
        params,
    )

    if inside_a == inside_m == inside_b:

        if inside_a:
            result.append((ua, ub))

        return
    

    recursive_collect_intervals(
        curve,
        ua,
        um,
        inside_a,
        inside_m,
        params,
        result,
        depth + 1,
    )

    recursive_collect_intervals(
        curve,
        um,
        ub,
        inside_m,
        inside_b,
        params,
        result,
        depth + 1,
    )


# =========================================================
# merge
# =========================================================

def merge_intervals(intervals, tol=1e-8):
    """
    合并参数区间。
    """

    if not intervals:
        return []

    intervals.sort(key=lambda x: x[0])

    merged = [intervals[0]]

    for u0, u1 in intervals[1:]:

        pu0, pu1 = merged[-1]

        if u0 <= pu1 + tol:

            merged[-1] = (
                pu0,
                max(pu1, u1),
            )

        else:
            merged.append((u0, u1))

    return merged


# =========================================================
# curve length
# =========================================================

def curve_length(curve):
    """
    曲线长度。
    """

    adaptor = GeomAdaptor_Curve(curve)

    return GCPnts_AbscissaPoint.Length(
        adaptor,
        curve.FirstParameter(),
        curve.LastParameter(),
    )


# =========================================================
# precise clip
# =========================================================

# def precise_clip_curve_by_range(curve, params):
#     """
#     精确裁剪 curve。

#     返回：
#     ---------------------------------------------------
#     所有位于范围内的 curve 子段
#     """

#     first = curve.FirstParameter()
#     last = curve.LastParameter()

#     inside_first = classify_param(
#         curve,
#         first,
#         params,
#     )

#     inside_last = classify_param(
#         curve,
#         last,
#         params,
#     )

#     intervals = []

#     recursive_collect_intervals(
#         curve,
#         first,
#         last,
#         inside_first,
#         inside_last,
#         params,
#         intervals,
#     )

#     intervals = merge_intervals(intervals)

#     clipped = []

#     for u0, u1 in intervals:

#         if abs(u1 - u0) < params.boundary_tol:
#             continue

#         try:

#             sub = Geom_TrimmedCurve(
#                 curve,
#                 u0,
#                 u1,
#             )

#             length = curve_length(sub)

#             if length < params.min_curve_length:
#                 continue

#             clipped.append(sub)

#         except Exception:
#             pass

#     return clipped

def precise_clip_curve_by_range(curve, params):
    """
    高精度 + 高速度 curve clipping。

    核心：
        1. 粗扫描参数域
        2. 找 crossing interval
        3. 二分精确求边界
        4. 生成 trimmed curve

    相比递归：
        - 快很多
        - 更稳定
        - 不会爆炸递归
        - 小范围稳定
    """

    first = curve.FirstParameter()
    last = curve.LastParameter()

    # 粗扫描数量
    scan_n = 128

    us = []

    flags = []

    for i in range(scan_n):

        u = first + (last - first) * i / (scan_n - 1)

        p = curve.Value(u)

        inside = point_in_range(p, params)

        us.append(u)

        flags.append(inside)

    intervals = []

    current_start = None

    # ---------------------------------------------------
    # 二分 refine
    # ---------------------------------------------------

    def refine_crossing(u0, u1, target_inside):

        for _ in range(60):

            um = 0.5 * (u0 + u1)

            pm = curve.Value(um)

            inside = point_in_range(pm, params)

            if inside == target_inside:
                u1 = um
            else:
                u0 = um

            if abs(u1 - u0) < params.boundary_tol:
                break

        return 0.5 * (u0 + u1)

    # ---------------------------------------------------
    # 扫描 crossing
    # ---------------------------------------------------

    for i in range(scan_n - 1):

        u0 = us[i]
        u1 = us[i + 1]

        in0 = flags[i]
        in1 = flags[i + 1]

        # entering
        if not in0 and in1:

            enter_u = refine_crossing(
                u0,
                u1,
                True,
            )

            current_start = enter_u

        # leaving
        elif in0 and not in1:

            leave_u = refine_crossing(
                u0,
                u1,
                False,
            )

            if current_start is None:
                current_start = u0

            intervals.append(
                (current_start, leave_u)
            )

            current_start = None

        # inside-inside
        elif in0 and in1:

            if current_start is None:
                current_start = u0

    # 尾部收尾
    if current_start is not None:

        intervals.append(
            (current_start, last)
        )

    # ---------------------------------------------------
    # build trimmed curves
    # ---------------------------------------------------

    clipped_curves = []

    for u0, u1 in intervals:

        if abs(u1 - u0) < params.boundary_tol:
            continue

        try:

            sub = Geom_TrimmedCurve(
                curve,
                u0,
                u1,
            )

            length = curve_length(sub)

            if length < params.min_curve_length:
                continue

            clipped_curves.append(sub)

        except Exception as e:
            raise RuntimeError("范围裁剪失败，停止导出") from e

    return clipped_curves


# =========================================================
# collect curves
# =========================================================

def collect_trimmed_curves(
    section_shape,
    params,
):
    """
    从 section shape 提取并精确裁剪曲线。
    """

    curves = []
    diagnostics = _SECTION_DIAGNOSTICS.get()
    if diagnostics is not None:
        diagnostics.raw_curves = curves
        diagnostics.current_curves = curves
        diagnostics.raw_complete = False

    exp = TopExp_Explorer(
        section_shape,
        TopAbs_EDGE,
    )

    raw_count = 0

    while exp.More():

        edge = topods.Edge(exp.Current())

        curve, first, last = BRep_Tool.Curve(edge)

        if curve is not None:

            raw_count += 1

            try:

                trimmed = Geom_TrimmedCurve(
                    curve,
                    first,
                    last,
                )

                if edge.Orientation() == TopAbs_REVERSED:
                    trimmed.Reverse()

                if diagnostics is not None:
                    diagnostics.clipping_curve = trimmed

                length = curve_length(trimmed)

                if length < params.min_curve_length:
                    if diagnostics is not None:
                        diagnostics.clipping_curve = None
                    exp.Next()
                    continue

                if curve_is_fully_inside_range(
                    trimmed,
                    params,
                ):

                    curves.append(trimmed)

                else:

                    clipped = precise_clip_curve_by_range(
                        trimmed,
                        params,
                    )

                    curves.extend(clipped)

                if diagnostics is not None:
                    diagnostics.clipping_curve = None

            except Exception as e:
                raise RuntimeError(
                    f"第 {raw_count} 条截面边处理失败，停止导出"
                ) from e

        exp.Next()

    print("raw edges =", raw_count)
    print("final curves =", len(curves))

    if diagnostics is not None:
        diagnostics.raw_complete = True

    return curves


# =========================================================
# overlap / order
# =========================================================


def remove_overlapping_curves(curves, params):
    """拆分完整/反向/部分重叠曲线，每个公共子段只保留一次。

    在原始 trimmed curve 上执行 General Fuse，避免拟合误差影响
    重叠判定。不同曲线即使端点相同，也不会仅凭端点被删除。
    """

    _diagnostic_stage("overlap", curves)
    if len(curves) < 2:
        return list(curves)

    builder = BOPAlgo_Builder()
    builder.SetNonDestructive(True)
    builder.SetFuzzyValue(params.overlap_tol)
    builder.SetToFillHistory(True)

    def diagnostic(message, *, fatal=False, details=False):
        level = "ERROR" if fatal else "WARNING"
        lines = [f"[section overlap {level}] {message}",
                 f"input={params.input_geometry!r}, plane={params.axis}:{params.value}, "
                 f"curves={len(curves)}, overlap_tol={params.overlap_tol:.12g}, "
                 f"endpoint_tol={params.endpoint_tol:.12g}, connection_tol={params.connection_tol:.12g}"]
        for label, dump in (("OCC errors", builder.DumpErrors), ("OCC warnings", builder.DumpWarnings)):
            try:
                report = dump()
                if report:
                    lines.append(f"{label}:\n{report.strip()}")
            except Exception as exc:
                lines.append(f"{label}: 无法读取报告 ({exc})")
        if details:
            for i, curve in enumerate(curves, 1):
                a, b = curve.Value(curve.FirstParameter()), curve.Value(curve.LastParameter())
                lines.append(f"curve={i}, length={curve_length(curve):.12g}, "
                             f"start=({a.X():.12g}, {a.Y():.12g}, {a.Z():.12g}), "
                             f"end=({b.X():.12g}, {b.Y():.12g}, {b.Z():.12g})")
        _record_section_issue(params, level, "\n".join(lines), stage="overlap", curves=curves)
        print("\n".join(lines), file=sys.stderr, flush=True)
        if fatal:
            raise RuntimeError(message + "；OCC 报告及输入曲线详情见终端 [section overlap ERROR]")

    input_edges = []
    for i, curve in enumerate(curves, 1):
        maker = BRepBuilderAPI_MakeEdge(curve)
        if not maker.IsDone():
            diagnostic(f"重叠处理：无法构造第 {i} 条曲线边", fatal=True, details=True)
        edge = maker.Edge()
        input_edges.append(edge)
        builder.AddArgument(edge)

    _record_section_shapes(params, "overlap_inputs", input_edges,
                           metadata={"curve_indices": list(range(1, len(curves) + 1))})
    try:
        builder.Perform()
    except Exception as exc:
        diagnostic(f"重叠区间拆分执行异常：{exc}", details=True)
        raise RuntimeError("重叠区间拆分执行异常，详见终端 OCC 报告") from exc

    # 在完整性检查可能抛错之前保存真实拓扑结果，保留顶点/边容差和历史定位依据。
    # 读取诊断快照失败不得替代 OCC 本身的错误报告。
    try:
        _record_section_shapes(params, "overlap_result", [builder.Shape()],
                               metadata={"input_curve_count": len(curves),
                                         "has_errors": builder.HasErrors(),
                                         "has_warnings": builder.HasWarnings()})
    except Exception:
        pass

    if builder.HasErrors():
        diagnostic("重叠区间拆分失败：OCC 返回错误", fatal=True, details=True)
    has_warnings = builder.HasWarnings()
    if has_warnings:
        diagnostic("OCC 返回警告；开始检查结果有效性和输入曲线覆盖情况")

    shape = builder.Shape()
    if shape.IsNull():
        diagnostic("重叠区间拆分得到空 shape", fatal=True, details=True)
    if has_warnings and not BRepCheck_Analyzer(shape).IsValid():
        diagnostic("带警告的重叠拆分结果几何/拓扑无效", fatal=True, details=True)

    seen = TopTools_IndexedMapOfShape()
    exp = TopExp_Explorer(shape, TopAbs_EDGE)
    result = []
    result_lengths = {}

    while exp.More():
        edge = topods.Edge(exp.Current())
        exp.Next()

        # 公共区间在不同输入边的 image 中可能重复出现。
        if seen.Contains(edge):
            continue
        seen.Add(edge)

        curve, first, last = BRep_Tool.Curve(edge)
        if curve is None:
            diagnostic("拆分后的边没有三维曲线", fatal=True, details=True)

        trimmed = Geom_TrimmedCurve(curve, first, last)
        if edge.Orientation() == TopAbs_REVERSED:
            trimmed.Reverse()

        # 不再次按 min_curve_length 丢弃子段，否则会在拆分点制造缺口。
        length = curve_length(trimmed)
        if not math.isfinite(length) or length <= 0.0:
            diagnostic("重叠拆分产生零长度或无效长度曲线", fatal=True, details=True)
        result.append(trimmed)
        result_lengths[seen.FindIndex(edge)] = length

    if not result:
        diagnostic("重叠处理未保留任何有效曲线", fatal=True, details=True)

    if has_warnings:
        # 不能只因为 Shape 非空就放行：有的警告可能伴随部分输入丢失。
        # 对每条输入单独检查历史映射，重复输入允许映射到同一个结果子段。
        # 弧长检查在来源映射基础上进行，不以所有输入总长比较去重后的总长。
        for i, (source, original) in enumerate(zip(input_edges, curves), 1):
            covered = set()
            if seen.Contains(source):
                covered.add(seen.FindIndex(source))
            modified_shapes = builder.Modified(source)
            history = TopTools_ListIteratorOfListOfShape(modified_shapes)
            while history.More():
                modified = history.Value()
                history.Next()
                if modified.ShapeType() == TopAbs_EDGE:
                    pieces = [modified]
                else:
                    explorer = TopExp_Explorer(modified, TopAbs_EDGE)
                    pieces = []
                    while explorer.More():
                        pieces.append(explorer.Current())
                        explorer.Next()
                for piece in pieces:
                    if seen.Contains(piece):
                        covered.add(seen.FindIndex(piece))
            original_length = curve_length(original)
            covered_length = sum(result_lengths[index] for index in covered)
            # 长度积分和 fuzzy 拆分均存在数值误差；不使用用户的补线长度掩盖缺失。
            length_tol = max(params.overlap_tol * max(1, len(covered)) * 2,
                             original_length * 1e-7, 1e-7)
            if not covered or abs(original_length - covered_length) > length_tol:
                diagnostic(f"带警告的重叠拆分未完整保留曲线 {i}："
                           f"input_length={original_length:.12g}, covered_length={covered_length:.12g}, "
                           f"length_tol={length_tol:.12g}, result_edges={sorted(covered)}",
                           fatal=True, details=True)
        print("[section overlap] OCC 警告结果已通过有效性及逐曲线覆盖检查，继续去重和单链校验")

    print("overlap split curves =", len(result))
    return result


def order_and_orient_curves(curves, params, *, return_closed=False, return_contours=False,
                            reject_ambiguous_connections=False):
    """用端点连通图构造一条开放链或闭环；返回独立曲线副本。

    小容差识别已有连接，大容差仅连接不同链中匹配唯一的悬空端点。
    不依赖 Explorer 顺序；不自动闭合已经连通的开放链。
    默认接口仍要求单轮廓；return_contours=True 返回 [(curves, closed), ...]，
    在分叉处终止当前链，每条输入曲线恰好保留一次，不跨链吸附。
    """

    _diagnostic_stage("topology", curves)
    if return_closed and return_contours:
        raise ValueError("return_closed 和 return_contours 不能同时使用")
    if not curves:
        return ([], False) if return_closed else []

    for name in ("endpoint_tol", "connection_tol"):
        value = getattr(params, name)
        if not math.isfinite(value) or value <= 0:
            raise ValueError(f"{name} 必须为正的有限数值")
    endpoint_tol = min(params.endpoint_tol, params.connection_tol)

    points = []
    for curve in curves:
        points.extend((
            curve.Value(curve.FirstParameter()),
            curve.Value(curve.LastParameter()),
        ))

    parents = list(range(len(points)))

    def find(i):
        while parents[i] != i:
            parents[i] = parents[parents[i]]
            i = parents[i]
        return i

    for i, point in enumerate(points):
        for j in range(i):
            if point.Distance(points[j]) <= endpoint_tol:
                parents[find(i)] = find(j)

    def build_graph():
        groups = {}
        for i in range(len(points)):
            groups.setdefault(find(i), []).append(i)
        adjacency = {node: [] for node in groups}
        ends = []
        for i in range(len(curves)):
            a, b = find(2 * i), find(2 * i + 1)
            ends.append((a, b))
            adjacency[a].append(i)
            adjacency[b].append(i)
        return groups, adjacency, ends

    groups, adjacency, ends = build_graph()

    def report(message, nodes, *, fatal=True):
        """即使调用方捕获异常，终端仍保留原始几何定位信息。"""
        lines = [
            f"[section topology {'ERROR' if fatal else 'WARNING'}] {message}",
            f"input={params.input_geometry!r}, plane={params.axis}:{params.value}",
            "range=" + repr({name: getattr(params, name) for name in
                              ("xmin", "xmax", "ymin", "ymax", "zmin", "zmax")}),
            f"curves={len(curves)}, nodes={len(groups)}, "
            f"endpoint_tol={endpoint_tol:.12g}, connection_tol={params.connection_tol:.12g}, "
            f"overlap_tol={params.overlap_tol:.12g}, min_curve_length={params.min_curve_length:.12g}",
            "curve 编号从 1 开始，对应重叠拆分后的输入顺序；坐标/距离使用当前几何单位。",
        ]
        for node in sorted(set(nodes)):
            lines.append(f"node={node}, degree={len(adjacency[node])}")
            for k in groups[node]:
                p = points[k]
                i = k // 2
                lines.append(
                    f"  curve={i + 1}, end={'start' if k % 2 == 0 else 'end'}, "
                    f"xyz=({p.X():.12g}, {p.Y():.12g}, {p.Z():.12g}), "
                    f"self_loop={ends[i][0] == ends[i][1]}, "
                    f"endpoint_span={points[2*i].Distance(points[2*i+1]):.12g}"
                )
            # 对其他节点求最近端点距离，避免已合并节点的零距离淹没缺口信息。
            nearest = sorted(
                (min(points[i].Distance(points[j])
                     for i in groups[node] for j in members), other)
                for other, members in groups.items() if other != node
            )[:3]
            lines.append("  nearest_nodes=" + repr(nearest) + " (distance, node)")
        _record_section_issue(params, "ERROR" if fatal else "WARNING", "\n".join(lines),
                              stage="topology", curves=curves)
        print("\n".join(lines), file=sys.stderr, flush=True)
        if fatal:
            raise RuntimeError(message + "；端点及容差详情见终端 [section topology ERROR]")

    # 拒绝 A~B、B~C 但 A 与 C 超差的传递聚类，避免错误连接。
    for node, members in groups.items():
        for i in members:
            for j in members:
                if points[i].Distance(points[j]) > endpoint_tol:
                    report("端点容差聚类有歧义，请检查 endpoint_tol", [node])

    branch_nodes = [node for node, edges in adjacency.items() if len(edges) > 2]
    if branch_nodes:
        report("截面曲线存在分叉或交叉，不能组成单条连续轮廓"
               + ("；将在分叉节点分链，保留全部有效曲线" if return_contours else ""),
               branch_nodes, fatal=not return_contours)

    # 记录已有连通分量。禁止用大容差将同一条开放链的首尾合并，
    # 也不把悬空端点吸附到已有的度为 2 的连接点上。
    components = {}
    for seed in groups:
        if seed in components:
            continue
        pending = [seed]
        components[seed] = seed
        while pending:
            node = pending.pop()
            for index in adjacency[node]:
                for other in ends[index]:
                    if other not in components:
                        components[other] = seed
                        pending.append(other)

    open_nodes = [node for node, edges in adjacency.items() if len(edges) == 1]
    matches = {node: [] for node in open_nodes}
    for i, a in enumerate(open_nodes):
        for b in open_nodes[:i]:
            if components[a] == components[b]:
                continue
            distance = points[a].Distance(points[b])
            if distance <= params.connection_tol:
                matches[a].append((b, distance))
                matches[b].append((a, distance))

    ambiguous = [node for node, candidates in matches.items() if len(candidates) > 1]
    if ambiguous:
        report("悬空端点连接有歧义：connection_tol 内存在多个候选"
               + ("；跳过歧义连接，保留独立链" if return_contours and not reject_ambiguous_connections
                  else "，请缩小容差或分别提取轮廓"),
               ambiguous + [other for node in ambiguous for other, _ in matches[node]],
               fatal=not return_contours or reject_ambiguous_connections)

    for a, candidates in matches.items():
        if len(candidates) != 1:
            continue
        b, distance = candidates[0]
        if len(matches[b]) != 1:
            continue
        if a < b:
            parents[find(b)] = find(a)
            print(f"[section gap] curve={a // 2 + 1}:{'start' if a % 2 == 0 else 'end'} "
                  f"<-> curve={b // 2 + 1}:{'start' if b % 2 == 0 else 'end'}, "
                  f"distance={distance:.12g}, connection_tol={params.connection_tol:.12g}")

    groups, adjacency, ends = build_graph()

    open_nodes = [node for node, edges in adjacency.items() if len(edges) == 1]
    if not return_contours and len(open_nodes) not in (0, 2):
        report(f"截面曲线存在断链，不能组成单条连续轮廓（悬空端点数={len(open_nodes)}）",
               open_nodes)

    def node_key(node):
        p = points[node]
        return p.X(), p.Y(), p.Z()

    def curve_key(i):
        curve = curves[i]
        p = curve.Value(0.5 * (curve.FirstParameter() + curve.LastParameter()))
        return p.X(), p.Y(), p.Z(), i

    def oriented_curve(index, current):
        a, b = ends[index]
        source = curves[index]
        # TrimmedCurve 复制基础曲线，反向不会修改输入。
        curve = Geom_TrimmedCurve(source, source.FirstParameter(), source.LastParameter())
        if a != current:
            curve.Reverse()
            return curve, a
        return curve, b

    if return_contours:
        used = set()
        contours = []

        def walk(start, index):
            current = start
            chain = []
            source_indices = []
            while True:
                curve, current = oriented_curve(index, current)
                chain.append(curve)
                source_indices.append(index + 1)
                used.add(index)
                # 分叉节点不猜测下一条边；环回起点也结束当前链。
                if current == start or len(adjacency[current]) != 2:
                    break
                candidates = set(adjacency[current]) - used
                if not candidates:
                    break
                index = min(candidates, key=curve_key)
            closed = current == start
            contours.append((chain, closed))
            print(f"[section contour] id={len(contours)}, closed={closed}, "
                  f"source_curves={source_indices}, start={node_key(start)}, end={node_key(current)}")

        # 先从开放端点和分叉节点出发，得到所有最大无分叉链。
        for node in sorted(groups, key=node_key):
            if len(adjacency[node]) == 2:
                continue
            for index in sorted(set(adjacency[node]), key=curve_key):
                if index not in used:
                    walk(node, index)
        # 剩余边只属于全由度为 2 的节点构成的闭环。
        for node in sorted(groups, key=node_key):
            for index in sorted(set(adjacency[node]), key=curve_key):
                if index not in used:
                    walk(node, index)
        if len(contours) > 1:
            report(f"链梳理结果：{len(contours)} 条连续链/闭环；这是中间结果，尚未合成最终轮廓",
                   open_nodes, fatal=False)
        return contours

    current = min(open_nodes or list(groups), key=node_key)
    used = set()
    ordered = []

    while len(used) < len(curves):
        candidates = sorted(set(adjacency[current]) - used)
        if not candidates:
            report(f"截面包含多个不连通轮廓，请分别提取（已遍历={len(used)}/{len(curves)}）",
                   [node for i, pair in enumerate(ends) if i not in used for node in pair])

        # 闭环起点有两个方向，使用曲线中点确定稳定的遍历方向。
        index = min(candidates, key=curve_key)
        curve, current = oriented_curve(index, current)

        ordered.append(curve)
        used.add(index)

    closed = not open_nodes
    return (ordered, closed) if return_closed else ordered


def assemble_single_contour(curves, params):
    """先梳理全部链，修复小缺口/短支路，再去重并严格验证单链。

    补线保留原曲线端点，不用放大 connection_tol 来扭曲整条曲线。
    独立闭环、长分支、超限缺口不擅自删除，报错时不输出多链半成品。
    """
    _diagnostic_stage("assembly", curves)
    if not curves:
        raise RuntimeError("指定范围内没有有效截面曲线，无法生成单一轮廓")

    def xyz(point):
        return point.X(), point.Y(), point.Z()

    def endpoint(chain, at_start):
        curve = chain[0] if at_start else chain[-1]
        return curve.Value(curve.FirstParameter() if at_start else curve.LastParameter())

    def fail(message):
        _diagnostic_stage("assembly", curves)
        print(f"[section assembly ERROR] {message}; input={params.input_geometry!r}, "
              f"plane={params.axis}:{params.value}", file=sys.stderr, flush=True)
        raise RuntimeError(message)

    for name in ("max_bridge_gap", "short_branch_tol"):
        value = getattr(params, name)
        if value is not None and (not math.isfinite(value) or value < 0):
            raise ValueError(f"{name} 必须为非负有限数值或 None")

    # 使用曲线采样包围盒，而非参数单位或输出单位，确定自动修复尺度。
    samples = [xyz(c.Value(c.FirstParameter() + (c.LastParameter() - c.FirstParameter()) * i / 16))
               for c in curves for i in range(17)]
    diagonal = math.sqrt(sum((max(p[k] for p in samples) - min(p[k] for p in samples)) ** 2
                             for k in range(3)))
    bridge_limit = params.max_bridge_gap
    if bridge_limit is None:
        bridge_limit = max(params.connection_tol, diagonal * 1e-4, params.min_curve_length * 10)
    branch_limit = params.short_branch_tol
    if branch_limit is None:
        branch_limit = bridge_limit
    print(f"[section assembly] max_bridge_gap={bridge_limit:.12g}, "
          f"short_branch_tol={branch_limit:.12g}, bbox_diagonal={diagonal:.12g}")

    # 支路识别只使用已有连接精度，避免把邻近的独立端点误算成分叉。
    graph_params = replace(params, connection_tol=min(params.endpoint_tol, params.connection_tol))
    tolerance = graph_params.connection_tol
    unique = remove_overlapping_curves(curves, params)

    def chain_ends(contours):
        return [endpoint(chain, start) for chain, _ in contours for start in (True, False)]

    def endpoint_degrees(points):
        return [sum(p.Distance(q) <= tolerance for q in points) for p in points]

    while True:
        contours = order_and_orient_curves(unique, graph_params, return_contours=True)
        points = chain_ends(contours)
        degrees = endpoint_degrees(points)
        candidates = []
        for i, (chain, closed) in enumerate(contours):
            a, b = degrees[2*i:2*i+2]
            length = sum(curve_length(c) for c in chain)
            if not closed and ((a == 1 and b > 2) or (b == 1 and a > 2)) and length <= branch_limit:
                candidates.append((length, i))
        if not candidates:
            break
        length, index = min(candidates)
        print(f"[section repair] remove_short_branch chain={index + 1}, length={length:.12g}, "
              f"start={xyz(points[2*index])}, end={xyz(points[2*index+1])}")
        unique = [c for i, (chain, _) in enumerate(contours) if i != index for c in chain]

    branches = [(xyz(points[i]), degree) for i, degree in enumerate(degrees) if degree > 2]
    if branches:
        fail(f"去重及短支路清理后仍存在分叉，不能输出单链；节点/度数={branches}, "
             f"short_branch_tol={branch_limit:.12g}")
    if len(contours) > 1 and any(closed for _, closed in contours):
        fail("存在独立闭环和其他轮廓，无法仅靠短补线合成无分叉单链；请收紧截取范围")

    # 先连接不同链之间匹配唯一的悬空端点。容差内的缝由拟合后的端点
    # 统一消除，不实体化为接近 OCC 容差尺度的极短边。歧义不能留给
    # 后面的最近端点策略猜测，否则会把本应拒绝的连接静默补上。
    contours = order_and_orient_curves(
        unique, params, return_contours=True, reject_ambiguous_connections=True,
    )
    if len(contours) > 1 and any(closed for _, closed in contours):
        fail("存在独立闭环和其他轮廓，无法仅靠短补线合成无分叉单链；请收紧截取范围")
    added_bridges = 0

    def reverse_chain(chain):
        result = []
        for source in reversed(chain):
            copy = Geom_TrimmedCurve(source, source.FirstParameter(), source.LastParameter())
            copy.Reverse()
            result.append(copy)
        return result

    def bridge(a, b):
        nonlocal added_bridges
        # 轴对齐裁剪框是凸集；两端在框内，整条补线就在框内。
        for point in (a, b):
            for coordinate, axis in zip(xyz(point), "xyz"):
                low, high = getattr(params, axis + "min"), getattr(params, axis + "max")
                if ((low is not None and coordinate < low - tolerance) or
                        (high is not None and coordinate > high + tolerance)):
                    fail(f"补线端点不在指定范围内：point={xyz(point)}，axis={axis}")
        distance = a.Distance(b)
        if distance <= params.connection_tol:
            return []
        if distance > bridge_limit:
            fail(f"缺口超过补线上限：distance={distance:.12g}, max_bridge_gap={bridge_limit:.12g}, "
                 f"start={xyz(a)}, end={xyz(b)}")
        print(f"[section repair] add_bridge length={distance:.12g}, start={xyz(a)}, end={xyz(b)}")
        added_bridges += 1
        return [GC_MakeSegment(a, b).Value()]

    while len(contours) > 1:
        # 全局最近端点优先，同时考虑两条链的正/反方向。
        choices = []
        for i, (a, _) in enumerate(contours):
            for j in range(i + 1, len(contours)):
                b = contours[j][0]
                for a_start in (False, True):
                    for b_start in (True, False):
                        p, q = endpoint(a, a_start), endpoint(b, b_start)
                        choices.append((p.Distance(q), xyz(p), xyz(q), i, j, a_start, b_start))
        distance, _, _, i, j, a_start, b_start = min(choices)
        left, right = contours[i][0], contours[j][0]
        if a_start:
            left = reverse_chain(left)
        if not b_start:
            right = reverse_chain(right)
        connector = bridge(endpoint(left, False), endpoint(right, True))
        contours[i] = (left + connector + right, False)
        del contours[j]

    chain, closed = contours[0]
    # 容差内接点保持原始曲线，只有超出 connection_tol 的实际缺口才补线。
    connected = []
    for curve in chain:
        if connected:
            connected.extend(bridge(endpoint(connected, False), curve.Value(curve.FirstParameter())))
        connected.append(curve)
    if closed:
        connected.extend(bridge(endpoint(connected, False), endpoint(connected, True)))

    # 新增实体桥可能与旧曲线交叉或重叠，必须再次去重并拒绝残余分叉。
    # 仅排序/建立容差内连接时复用首次拆分结果，避免重复拆分制造微边。
    cleaned = remove_overlapping_curves(connected, params) if added_bridges else connected
    ordered, closed = order_and_orient_curves(cleaned, params, return_closed=True)
    print(f"[section assembly] final_contours=1, curves={len(ordered)}, closed={closed}")
    return ordered, closed


def _set_bspline_endpoint(curve, point, at_start):
    """仅对端点夹持的 BSpline 修改端点控制点。"""

    knot_index = 1 if at_start else curve.NbKnots()
    if curve.IsPeriodic() or curve.Multiplicity(knot_index) != curve.Degree() + 1:
        raise RuntimeError("拟合曲线端点未夹持，不能直接固定端点")

    pole_index = 1 if at_start else curve.NbPoles()
    curve.SetPole(pole_index, point)


def validate_contour_range(curves, params):
    """用曲线包围盒检查拟合结果，不仅检查端点或稀疏采样点。"""
    _diagnostic_stage("validate_range", curves)
    if all(getattr(params, axis + suffix) is None for axis in "xyz" for suffix in ("min", "max")):
        return
    tolerance = min(params.endpoint_tol, params.connection_tol)
    for i, curve in enumerate(curves, 1):
        box = Bnd_Box()
        BndLib_Add3dCurve.AddOptimal(GeomAdaptor_Curve(curve), 0.0, box)
        box.SetGap(0.0)
        bounds = box.Get()
        for k, axis in enumerate("xyz"):
            low, high = getattr(params, axis + "min"), getattr(params, axis + "max")
            if ((low is not None and bounds[k] < low - tolerance) or
                    (high is not None and bounds[k + 3] > high + tolerance)):
                message = (f"最终曲线超出指定范围：curve={i}, axis={axis}, "
                           f"actual=({bounds[k]:.12g}, {bounds[k+3]:.12g}), "
                           f"requested=({low}, {high}), tolerance={tolerance:.12g}")
                print("[section range ERROR] " + message, file=sys.stderr, flush=True)
                raise RuntimeError(message)


def validate_contour_plane(curves, params):
    """检查整条曲线的截面坐标，捕获端点仍在平面内的内部偏移。"""
    _diagnostic_stage("validate_plane", curves)
    axis_index = "xyz".index(params.axis.lower())
    tolerance = max(params.endpoint_tol, params.overlap_tol, params.fit_tol)
    for index, curve in enumerate(curves, 1):
        box = Bnd_Box()
        BndLib_Add3dCurve.AddOptimal(GeomAdaptor_Curve(curve), 0.0, box)
        box.SetGap(0.0)
        bounds = box.Get()
        low, high = bounds[axis_index], bounds[axis_index + 3]
        if (not math.isfinite(low) or not math.isfinite(high) or
                low < params.value - tolerance or high > params.value + tolerance):
            raise RuntimeError(
                f"最终曲线偏离截面平面：curve={index}, plane={params.axis}:{params.value}, "
                f"actual=({low:.12g}, {high:.12g}), tolerance={tolerance:.12g}"
            )


def connect_fitted_curves(curves, params, *, closed=None):
    """消除容差内端点间隙，并验证最终写出曲线的连续性。"""

    _diagnostic_stage("connect_fitted", curves)

    def check_gap(end, start, label):
        distance = end.Distance(start)
        if distance > params.connection_tol:
            message = (f"拟合后{label}不连续，停止导出：distance={distance:.12g}, "
                       f"connection_tol={params.connection_tol:.12g}, "
                       f"end=({end.X():.12g}, {end.Y():.12g}, {end.Z():.12g}), "
                       f"start=({start.X():.12g}, {start.Y():.12g}, {start.Z():.12g})")
            print("[section fit ERROR] " + message, file=sys.stderr, flush=True)
            raise RuntimeError(message)

    def align_endpoint(curve, point, at_start, index):
        before = curve.Value(curve.FirstParameter() if at_start else curve.LastParameter())
        distance = before.Distance(point)
        _set_bspline_endpoint(curve, point, at_start)
        if distance > 0:
            repair = {"stage": "connect_fitted", "curve_index": index,
                      "endpoint": "start" if at_start else "end",
                      "before": [before.X(), before.Y(), before.Z()],
                      "after": [point.X(), point.Y(), point.Z()], "distance": distance}
            state = _SECTION_DIAGNOSTICS.get()
            if state is not None:
                state.repairs.append(repair)
            if distance > params.endpoint_tol:
                print(f"[section snap] curve={index}, endpoint={repair['endpoint']}, "
                      f"distance={distance:.12g}, connection_tol={params.connection_tol:.12g}")

    for i, (previous, current) in enumerate(zip(curves, curves[1:]), 1):
        end = previous.Value(previous.LastParameter())
        start = current.Value(current.FirstParameter())
        check_gap(end, start, f"曲线 {i} -> {i + 1} 首尾")
        align_endpoint(current, end, True, i + 1)

    if curves:
        start = curves[0].Value(curves[0].FirstParameter())
        end = curves[-1].Value(curves[-1].LastParameter())
        # 主流程传入拓扑结果；独立调用仅按小容差识别闭合。
        if closed is None:
            closed = start.Distance(end) <= min(params.endpoint_tol, params.connection_tol)
        if closed:
            check_gap(end, start, "闭环首尾")
            align_endpoint(curves[-1], start, False, len(curves))


# =========================================================
# rebuild
# =========================================================

def rebuild_curve_to_degree3(
    curve,
    params,
):
    """优先精确升阶；仅对高阶/非解析曲线做有误差限制的三次近似。"""
    first, last = curve.FirstParameter(), curve.LastParameter()
    if not math.isfinite(first) or not math.isfinite(last) or last <= first:
        raise RuntimeError("不能重建无界或空参数区间的曲线")

    adaptor = GeomAdaptor_Curve(curve)
    curve_type = adaptor.GetType()
    exact = None
    if curve_type == GeomAbs_BSplineCurve:
        # adaptor 返回底层样条，必须显式截取真实参数域；在副本上操作，
        # 不能展开 TrimmedCurve 后意外恢复范围外的几何，也不能修改源曲线。
        exact = Geom_BSplineCurve.DownCast(adaptor.BSpline().Copy())
        exact.Segment(first, last, 0.0)
    elif curve_type in (
            GeomAbs_Line, GeomAbs_Circle, GeomAbs_Ellipse,
            GeomAbs_Hyperbola, GeomAbs_Parabola, GeomAbs_BezierCurve):
        exact = geomconvert.CurveToBSplineCurve(
            Geom_TrimmedCurve(Geom_Curve.DownCast(curve.Copy()), first, last)
        )
        exact.Segment(exact.FirstParameter(), exact.LastParameter(), 0.0)

    if exact is not None and exact.Degree() <= 3:
        # 保留折点、权重和真实几何，避免把一阶折线当平滑曲线重新拟合。
        exact.IncreaseDegree(3)
        return exact

    if not math.isfinite(params.fit_tol) or params.fit_tol <= 0:
        raise ValueError("fit_tol 必须是有限正数")

    # 大坐标下直接解全局拟合方程容易丢精度。平移到局部坐标，允许多个
    # C0 分段，但严格限制每段最高三次。预留一半误差预算给端点固定。
    # 近似必须使用原始参数化；解析转样条（例如 trimmed Bezier）可能重参数化。
    local = Geom_Curve.DownCast(curve.Copy())
    origin = curve.Value(first)
    local.Translate(gp_Vec(-origin.X(), -origin.Y(), -origin.Z()))
    fitter = GeomConvert_ApproxCurve(local, params.fit_tol * 0.5, GeomAbs_C0, 4096, 3)
    error = fitter.MaxError()
    if not fitter.IsDone() or not math.isfinite(error) or error > params.fit_tol * 0.5:
        raise RuntimeError(
            f"三阶 BSpline 近似未达到指定精度：max_error={error:.12g}, "
            f"fit_tol={params.fit_tol:.12g}"
        )
    bs = fitter.Curve()
    if bs is None or bs.Degree() > 3:
        raise RuntimeError("三阶 BSpline 近似返回空曲线或错误阶数")
    bs.Segment(bs.FirstParameter(), bs.LastParameter(), 0.0)
    bs.IncreaseDegree(3)
    local_start, local_end = local.Value(local.FirstParameter()), local.Value(local.LastParameter())
    endpoint_change = max(bs.StartPoint().Distance(local_start), bs.EndPoint().Distance(local_end))
    # 对正权重夹持样条，移动端点控制点造成的几何变化不超过其位移。
    if not math.isfinite(endpoint_change) or error + endpoint_change > params.fit_tol:
        raise RuntimeError("三阶 BSpline 固定端点将超过拟合误差容限")
    _set_bspline_endpoint(bs, local_start, True)
    _set_bspline_endpoint(bs, local_end, False)
    bs.Translate(gp_Vec(origin.X(), origin.Y(), origin.Z()))
    _set_bspline_endpoint(bs, curve.Value(first), True)
    _set_bspline_endpoint(bs, curve.Value(last), False)
    _validate_cubic_approximation(curve, bs, params.fit_tol)
    return bs


def _validate_cubic_approximation(source, fitted, tolerance):
    """在原样条和近似样条各 knot span 内复核 OCC 误差及坐标还原。"""
    first, last = source.FirstParameter(), source.LastParameter()
    if fitted.FirstParameter() != first or fitted.LastParameter() != last:
        raise RuntimeError("三阶 BSpline 近似改变了源曲线参数域")
    parameters = {first, last}
    for candidate in (source, fitted):
        adaptor = GeomAdaptor_Curve(candidate)
        if adaptor.GetType() == GeomAbs_BSplineCurve:
            spline = adaptor.BSpline()
            parameters.update(spline.Knot(i) for i in range(1, spline.NbKnots() + 1)
                              if first < spline.Knot(i) < last)
    parameters.update(first + (last - first) * i / 32 for i in range(1, 32))
    knots = sorted(parameters)
    for a, b in zip(knots, knots[1:]):
        for index in range(9):
            parameter = a + (b - a) * index / 8
            distance = source.Value(parameter).Distance(fitted.Value(parameter))
            if not math.isfinite(distance) or distance > tolerance:
                raise RuntimeError(
                    f"三阶 BSpline 几何误差超限：parameter={parameter:.17g}, "
                    f"distance={distance:.12g}, fit_tol={tolerance:.12g}"
                )


# =========================================================
# XML
# =========================================================

def append_bspline_curve_to_panel(
    panel,
    curve,
    index,
    params
):
    """
    导出 XML curve。
    """

    degree = curve.Degree()

    nb_poles = curve.NbPoles()
    nb_knots = curve.NbKnots()

    full_knots = []

    for i in range(1, nb_knots + 1):

        mult = curve.Multiplicity(i)

        full_knots.extend([curve.Knot(i)] * mult)

    nurbs = ET.SubElement(
        panel,
        "ocx:NURBS3D",
        {
            "id": f"curve_{index}",
        },
    )

    ET.SubElement(
        nurbs,
        "ocx:NURBSproperties",
        {
            "degree": str(degree),
            "numCtrlPts": str(nb_poles),
            "numKnots": str(len(full_knots)),
        },
    )

    ET.SubElement(
        nurbs,
        "ocx:KnotVector",
        {
            "value": " ".join(
                f"{x:.17g}"
                for x in full_knots
            )
        },
    )

    cp_list = ET.SubElement(
        nurbs,
        "ocx:ControlPtList",
    )

    for i in range(1, nb_poles + 1):

        p = curve.Pole(i)
        scale = unit_scale(
            params.input_unit,
            params.output_unit
        )
        # ET.SubElement(
        #     cp_list,
        #     "ControlPoint",
        #     {
        #         "x": f"{p.X():.12g}",
        #         "y": f"{p.Y():.12g}",
        #         "z": f"{p.Z():.12g}",
        #     },
        # )
        expand3Dpoint(cp_list, p, scale, curve.Weight(i))


# =========================================================
# IGES export
# =========================================================

def export_curves_to_iges(
    curves,
    path,
):
    """
    导出 IGES。
    """

    if not curves:
        return

    writer = IGESControl_Writer()

    Interface_Static.SetCVal(
        "write.iges.unit",
        "MM",
    )

    for c in curves:

        edge = BRepBuilderAPI_MakeEdge(c).Edge()

        if not writer.AddShape(edge):
            state = _SECTION_DIAGNOSTICS.get()
            if state is not None:
                state.record("ERROR", "正常 IGES 导出 AddShape 返回 False", curves=curves)
            print("[section export ERROR] IGES AddShape 返回 False", file=sys.stderr, flush=True)

    if not _write_precise_iges(writer, path):
        state = _SECTION_DIAGNOSTICS.get()
        if state is not None:
            state.record("ERROR", f"正常 IGES 导出 Write 返回 False: {path}", curves=curves)
        print(f"[section export ERROR] IGES Write 返回 False: {path}", file=sys.stderr, flush=True)
        return

    print("IGES 导出完成:", path)


# =========================================================
# input
# =========================================================

def preload_input_surfaces(input_geometry, *, force_reload=False):
    """Preload one input geometry and return its shared cached shape."""

    input_path = os.fspath(input_geometry)

    if input_path.lower().endswith((".igs", ".iges")):
        return get_cached_surfaces_from_iges(
            input_path,
            force_reload=force_reload,
        )

    raise RuntimeError("Only IGES input is currently supported")


def load_input_surfaces(params, *, use_cache=True, force_reload=False):
    """
    加载输入几何。
    """

    input_path = os.fspath(params.input_geometry)

    if input_path.lower().endswith((".igs", ".iges")):

        if use_cache:
            return get_cached_surfaces_from_iges(
                input_path,
                force_reload=force_reload,
            )

        return load_surfaces_from_iges(
            input_path
        )

    raise RuntimeError("目前示例仅演示 IGES")


# =========================================================
# main
# =========================================================

@_capture_section_diagnostics
def extract_section_curves(
    params,
    panel=None,
    *,
    source_shape=None,
    use_cache=True,
    force_reload=False,
):
    """
    主流程：
        - load
        - section
        - clip
        - overlap / order
        - rebuild
        - export

    错误或警告时在 params.diagnostic_dir 下保存本次诊断；默认目录为
    export_iges_path 去掉扩展名后加 _diagnostics。clipped_curves 保存范围
    裁剪后、去重/补线/拟合前的全部曲线（合并和逐条 IGS、BREP），
    shape_* 保存布尔运算实际拓扑。report.json 记录截取范围、事件、
    编号、端点修正及完整性；诊断不受 export_iges 开关控制。
    """

    for name in ("overlap_tol", "connection_tol", "endpoint_tol", "fit_tol", "boundary_tol"):
        value = getattr(params, name)
        if not math.isfinite(value) or value <= 0:
            raise ValueError(f"{name} 必须为正的有限数值")
    if params.samples < 4:
        raise ValueError("samples 必须至少为 4")

    _diagnostic_stage("load_input")
    if source_shape is not None:
        if force_reload:
            raise ValueError(
                "force_reload cannot be used together with source_shape"
            )
        if source_shape.IsNull():
            raise ValueError("source_shape must not be null")
        shape = source_shape
    else:
        shape = load_input_surfaces(
            params,
            use_cache=use_cache,
            force_reload=force_reload,
        )

    print_bbox(shape)

    _diagnostic_stage("section")
    plane = make_section_plane(
        params.axis,
        params.value,
    )

    section_shape = section_surfaces(
        shape,
        plane,
    )

    _diagnostic_stage("clip")
    raw_curves = collect_trimmed_curves(
        section_shape,
        params,
    )

    diagnostics = _SECTION_DIAGNOSTICS.get()
    diagnostics.raw_curves = list(raw_curves)
    diagnostics.raw_complete = True
    _diagnostic_stage("assembly", raw_curves)

    if params.require_single_contour:
        raw_curves = remove_overlapping_curves(raw_curves, params)
        ordered, closed = order_and_orient_curves(raw_curves, params, return_closed=True)
    else:
        ordered, closed = assemble_single_contour(raw_curves, params)
    if not ordered:
        raise RuntimeError("指定范围内没有有效截面曲线，无法生成单一轮廓")
    contours = [(ordered, closed)]

    final_curves = []

    if panel is None:

        root = ET.Element("Root")

        panel = ET.SubElement(root, "Panel")

    # 全部几何校验通过后再写入，异常时不留下半条轮廓。
    pending = ET.Element("PendingCurves")
    for contour_id, (chain, closed) in enumerate(contours, 1):
        try:
            _diagnostic_stage("rebuild", chain)
            fitted = [rebuild_curve_to_degree3(c, params) for c in chain]
            connect_fitted_curves(fitted, params, closed=closed)
            validate_contour_range(fitted, params)
            validate_contour_plane(fitted, params)
            _diagnostic_stage("export_xml", fitted)
            for sequence, bs in enumerate(fitted, 1):
                append_bspline_curve_to_panel(pending, bs, len(final_curves) + 1, params)
                # 保留 v8/v9 的平铺 NURBS3D 结构，附加链归属而不跨链连接。
                pending[-1].set("contourId", str(contour_id))
                pending[-1].set("contourClosed", str(closed).lower())
                pending[-1].set("contourSequence", str(sequence))
                final_curves.append(bs)
        except Exception as exc:
            print(f"[section contour ERROR] contour={contour_id}, closed={closed}, "
                  f"curves={len(chain)}, input={params.input_geometry!r}, "
                  f"plane={params.axis}:{params.value}: {exc}", file=sys.stderr, flush=True)
            raise

    panel.extend(pending)
    panel.set("contourCount", str(len(contours)))

    panel.set(
        "curveCount",
        str(len(final_curves)),
    )

    print(
        "最终有效曲线 =",
        len(final_curves),
    )

    if params.export_iges:

        _diagnostic_stage("export_iges", final_curves)
        export_curves_to_iges(
            final_curves,
            params.export_iges_path,
        )

    # tree = ET.ElementTree(root)

    # ET.indent(tree, space="  ")

    # tree.write(
    #     params.output_xml,
    #     encoding="utf-8",
    #     xml_declaration=True,
    # )

    # print("XML 输出完成")


# =========================================================
# run
# =========================================================

if __name__ == "__main__":

    params = SectionParams(

        input_geometry="shape_2.igs",

        axis="x",

        value=84000,

        ymin=0,

        ymax=None,

        zmin=22565,

        zmax=30200,

        xmin=None,

        xmax=None,

        input_unit="mm",

        output_unit="Um",

        samples=500,

        fit_tol=1e-7,

        min_curve_length=1e-4,

        duplicate_tol=1e-7,

        boundary_tol=1e-10,

        recursive_clip_depth=50,

        export_iges=True,

        export_iges_path="section_curves.igs",

        output_xml="debug_output.xml",
    )

    root = ET.Element("Root")
    panel = ET.SubElement(root, "Panel")

    extract_section_curves(params, panel)

    tree = ET.ElementTree(root)

    ET.indent(tree, space="  ")

    tree.write(
        params.output_xml,
        encoding="utf-8",
        xml_declaration=True,
    )

    print("XML输出完成:", params.output_xml)
