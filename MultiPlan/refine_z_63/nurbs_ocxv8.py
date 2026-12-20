# -*- coding: utf-8 -*-

"""
===========================================================
OCC NURBS 截面曲线精确范围裁剪版
===========================================================

功能：
-----------------------------------------------------------
1. 从 IGES / 3DOCX / XML 中读取 NURBS 曲面
2. 进行截面求交
3. 精确裁剪位于范围内的 curve 子段
4. 导出：
    - XML
    - IGES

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

因此：
-----------------------------------------------------------
- 不再漏裁
- 不再边界不准
- 高曲率区域稳定
- 真正工业级 OCC curve clipping

===========================================================
"""

import os
import re
import zipfile
import xml.etree.ElementTree as ET

from collections import OrderedDict
from dataclasses import dataclass
from threading import RLock
from typing import Optional

from OCC.Core.gp import gp_Pnt, gp_Pln, gp_Dir

from OCC.Core.TopoDS import TopoDS_Compound
from OCC.Core.TopAbs import TopAbs_EDGE

from OCC.Core.TopExp import TopExp_Explorer

from OCC.Core.BRep import BRep_Builder, BRep_Tool

from OCC.Core.BRepBuilderAPI import (
    BRepBuilderAPI_MakeFace,
    BRepBuilderAPI_MakeEdge,
)

from OCC.Core.BRepAlgoAPI import BRepAlgoAPI_Section

from OCC.Core.Geom import (
    Geom_BSplineSurface,
    Geom_TrimmedCurve,
)

from OCC.Core.GeomAPI import GeomAPI_PointsToBSpline

from OCC.Core.GCPnts import GCPnts_AbscissaPoint

from OCC.Core.GeomAdaptor import GeomAdaptor_Curve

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
from OCC.Core.Interface import Interface_Static

from OCC.Core.Bnd import Bnd_Box
from OCC.Core.BRepBndLib import brepbndlib_Add


# =========================================================
# 单位
# =========================================================

UNIT_TO_M = {
    "Um": 1.0,
    "mm": 1e-3,
}

def expand3Dpoint(line, point, scale):
    ControlPoint = ET.SubElement(line, 'ocx:ControlPoint', attrib={"weight": str(1)})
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

    brepbndlib_Add(shape, box)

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

    section.Approximation(False)

    section.Build()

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

        if abs(u0 - pu1) < tol:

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

        except Exception:
            pass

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

    exp = TopExp_Explorer(
        section_shape,
        TopAbs_EDGE,
    )

    raw_count = 0

    while exp.More():

        edge = exp.Current()

        curve, first, last = BRep_Tool.Curve(edge)

        if curve is not None:

            raw_count += 1

            try:

                trimmed = Geom_TrimmedCurve(
                    curve,
                    first,
                    last,
                )

                length = curve_length(trimmed)

                if length < params.min_curve_length:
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

            except Exception as e:
                print("curve fail:", e)

        exp.Next()

    print("raw edges =", raw_count)
    print("final curves =", len(curves))

    return curves


# =========================================================
# rebuild
# =========================================================

def rebuild_curve_to_degree3(
    curve,
    params,
):
    """
    重建为三阶 BSpline。
    """

    first = curve.FirstParameter()
    last = curve.LastParameter()

    raw_pts = []

    for i in range(params.samples):

        u = first + (
            last - first
        ) * i / (params.samples - 1)

        raw_pts.append(curve.Value(u))

    pts = []

    prev = None

    for p in raw_pts:

        if prev is None or p.Distance(prev) > params.duplicate_tol:
            pts.append(p)
            prev = p

    if len(pts) < 4:
        return None

    arr = TColgp_Array1OfPnt(
        1,
        len(pts),
    )

    for i, p in enumerate(pts, start=1):
        arr.SetValue(i, p)

    fitter = GeomAPI_PointsToBSpline(
        arr,
        3,
        3,
        0,
        params.fit_tol,
    )

    bs = fitter.Curve()

    if bs is None:
        return None

    return bs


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

        full_knots.extend([i - 1] * mult)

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
                f"{x:.12g}"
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
        expand3Dpoint(cp_list, p, scale)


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

        writer.AddShape(edge)

    writer.Write(path)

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
        - rebuild
        - export
    """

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

    plane = make_section_plane(
        params.axis,
        params.value,
    )

    section_shape = section_surfaces(
        shape,
        plane,
    )

    raw_curves = collect_trimmed_curves(
        section_shape,
        params,
    )

    final_curves = []

    if panel == None:

        root = ET.Element("Root")

        panel = ET.SubElement(root, "Panel")

    for i, c in enumerate(raw_curves, start=1):

        bs = rebuild_curve_to_degree3(
            c,
            params,
        )

        if bs is None:
            continue

        final_curves.append(bs)

        append_bspline_curve_to_panel(
            panel,
            bs,
            len(final_curves),
            params
        )

    panel.set(
        "curveCount",
        str(len(final_curves)),
    )

    print(
        "最终有效曲线 =",
        len(final_curves),
    )

    if params.export_iges:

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
