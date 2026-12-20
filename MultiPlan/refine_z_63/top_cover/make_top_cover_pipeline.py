"""Z 方向顶部水密盖板（Top Cover）自动建模。

本模块接在 X 方向 ``run_pipelineX`` 之后运行，直接复用 X 方向横舱壁成果：

* X 边界：读取 ``ocx_with_X.3docx`` 中 ``tightness == WaterTight`` 的横舱壁
  Panel，取这些水密横舱壁 X 坐标的最小值与最大值；
* Y 边界、Z 高度：读取 ``hengcangbi.igs`` 中对应 X 区间的横舱壁几何包围盒，
  Y 只保留半个船宽（默认 Y=0 ~ +y_half，即正半轴那一半，Y=0 的两个端点落在
  船中线上；可用 ``y_keep_side="negative"`` 改为负半轴）。Z 默认取横舱壁最高点，
  但在主流程中会由 ``maindeck_pipeline`` 传入主甲板裁剪边界点的最大 Z。

最终生成：

* ``data/z_top_cover.igs``      —— 矩形板曲面（IGES，单位 mm）
* ``data/z_top_cover.3docx``    —— 以 ``data/tmp.3docx`` 空模板新建、**仅含这一块
  Z 方向盖板** 的 OCX 文件（不再追加到 X 方向 OCX 中）

OCX 写法：Panel 通过 ``UnboundedGeometry/GridRef`` 绑定 Z 参考面；
``LimitedBy`` 只写 ``FreeEdgeCurve3D``（矩形板四周边界），不再写入 4 个
X/Y 边界 ``GridRef``；X/Y 参考面仍会创建，供四条 ``Line3D`` 的 ``refid``
引用。Panel 名称统一为 ``Z`` + 板高（mm），例如 ``Z30200``。
"""

from __future__ import annotations

import argparse
import math
import os
import re
import xml.etree.ElementTree as ET
from typing import Dict, Iterable, List, Optional, Sequence, Tuple

OCX_NS = "http://data.dnvgl.com/Schemas/ocxXMLSchema"
XSI_NS = "http://www.w3.org/2001/XMLSchema-instance"
ET.register_namespace("ocx", OCX_NS)
ET.register_namespace("xsi", XSI_NS)

LOCATION_TOL_MM = 0.01
X_RANGE_TOL_MM = 1.0
# 判断点是否落在 Y=0 上的容差（mm）。
Y_ZERO_TOL_MM = 1e-6

DEFAULT_IGES_NAME = "z_top_cover.igs"
DEFAULT_OCX_NAME = "z_top_cover.3docx"
DEFAULT_OCX_BASE_NAME = "tmp.3docx"
# Z 方向板沿用 inner_bottom 的 OCX 函数类型；名称由 "Z" + 板高(mm) 自动生成。
DEFAULT_FUNCTION_TYPE = "PlatForm"


# ---------------------------------------------------------------------------
# 通用小工具
# ---------------------------------------------------------------------------
def _local(tag) -> str:
    """返回 XML tag/attribute 的本地名（去掉命名空间）。"""
    if not isinstance(tag, str):
        return ""
    if "}" in tag:
        return tag.rsplit("}", 1)[1]
    if ":" in tag:
        return tag.split(":", 1)[1]
    return tag


def _expand_ocx_qnames(root: ET.Element) -> None:
    """兼容 ns0 / ocx 前缀写法的 OCX，统一成带命名空间的 tag。"""
    for element in root.iter():
        if isinstance(element.tag, str) and ":" in element.tag and not element.tag.startswith("{"):
            prefix, local = element.tag.split(":", 1)
            if prefix in {"ocx", "ns0"}:
                element.tag = "{%s}%s" % (OCX_NS, local)
        for name, value in list(element.attrib.items()):
            if isinstance(name, str) and ":" in name and not name.startswith("{"):
                prefix, local = name.split(":", 1)
                if prefix in {"ocx", "ns0"}:
                    del element.attrib[name]
                    element.set("{%s}%s" % (OCX_NS, local), value)


def _attr(element: ET.Element, local_name: str) -> Optional[str]:
    """按本地名读取属性，兼容带命名空间和不带命名空间两种写法。"""
    for key, value in element.attrib.items():
        if _local(key) == local_name:
            return value
    return None


def _find_first(element: ET.Element, local_name: str) -> Optional[ET.Element]:
    for child in element:
        if _local(child.tag) == local_name:
            return child
    return None


def _find_all(element: ET.Element, local_name: str) -> List[ET.Element]:
    return [child for child in element if _local(child.tag) == local_name]


def _iter_descendants(element: ET.Element, local_name: str) -> Iterable[ET.Element]:
    for child in element.iter():
        if _local(child.tag) == local_name:
            yield child


def _to_float(value: Optional[str]) -> Optional[float]:
    if value is None:
        return None
    try:
        result = float(str(value).strip())
    except (TypeError, ValueError):
        return None
    if not math.isfinite(result):
        return None
    return result


def _fmt_mm_as_m(value_mm: float) -> str:
    """按现有 OCX 习惯把 mm 写成 m（保留 ``18.0`` 这种写法）。"""
    return str(float(value_mm) / 1000.0)


def _qn(local_name: str) -> str:
    """构造带 OCX 命名空间的 QName，保证新建节点与文件命名空间一致。"""
    return "{%s}%s" % (OCX_NS, local_name)


def _format_height_token(value_mm: float) -> str:
    """把板高(mm)格式化成 panel 名里使用的数值文本。

    与现有 X 方向 Panel（``X90300``）和 Z 方向板（``Z2300``）一致，
    优先使用整数 mm；非整数时去掉无意义的尾随 0。
    """
    value = round(float(value_mm), 3)
    if abs(value - round(value)) < 1e-6:
        return str(int(round(value)))
    return ("%.3f" % value).rstrip("0").rstrip(".")


def default_panel_name(z_mm: float) -> str:
    """Z 方向板默认名称：``Z`` + 板高(mm)，例如 ``Z21800``。"""
    return "Z" + _format_height_token(z_mm)


# ---------------------------------------------------------------------------
# OCX 读取：找到水密横舱壁的 X 坐标
# ---------------------------------------------------------------------------
def _vessel(root: ET.Element) -> ET.Element:
    vessel = _find_first(root, "Vessel")
    if vessel is None:
        raise ValueError("OCX 中未找到 ocx:Vessel 节点")
    return vessel


def _frame_containers(vessel: ET.Element) -> Dict[str, ET.Element]:
    coordinate_system = _find_first(vessel, "CoordinateSystem")
    if coordinate_system is None:
        raise ValueError("OCX 中未找到 ocx:CoordinateSystem 节点")
    frame_tables = _find_first(coordinate_system, "FrameTables")
    if frame_tables is None:
        raise ValueError("OCX 中未找到 ocx:FrameTables 节点")

    result = {}
    for axis in ("X", "Y", "Z"):
        name = "%sRefPlanes" % axis
        container = _find_first(frame_tables, name)
        if container is None:
            container = ET.SubElement(frame_tables, _qn(name))
        result[axis] = container
    return result


def _refplane_location_mm(refplane: ET.Element) -> Optional[float]:
    """读取 RefPlane 的位置并换算到 mm。

    现有代码写入 OCX 时 ``ReferenceLocation`` 的 numericvalue 是 m
    （例如 X=90300 mm 写成 90.3），这里统一乘 1000 还原为 mm。
    """
    location = _find_first(refplane, "ReferenceLocation")
    if location is None:
        return None
    value = _to_float(_attr(location, "numericvalue"))
    if value is None:
        return None
    return value * 1000.0


def _refplane_index(root: ET.Element) -> Dict[str, ET.Element]:
    index: Dict[str, ET.Element] = {}
    for refplane in _iter_descendants(root, "RefPlane"):
        ref_id = _attr(refplane, "id")
        if ref_id:
            index[ref_id] = refplane
    return index


def _panel_x_mm(panel: ET.Element, refplanes_by_id: Dict[str, ET.Element]) -> Optional[float]:
    """从 Panel 的 UnboundedGeometry/GridRef 找到对应 X 参考面位置。"""
    unbounded = _find_first(panel, "UnboundedGeometry")
    if unbounded is not None:
        grid_ref = _find_first(unbounded, "GridRef")
        if grid_ref is not None:
            ref_id = _attr(grid_ref, "refid")
            refplane = refplanes_by_id.get(ref_id or "")
            if refplane is not None:
                location = _refplane_location_mm(refplane)
                if location is not None:
                    return location

    # 兜底：Panel 名称形如 X90300（mm）或 X90.3（m）。
    name = (_attr(panel, "name") or "").strip()
    if name.upper().startswith("X"):
        value = _to_float(name[1:])
        if value is not None:
            if abs(value) < 1000.0:
                value *= 1000.0
            return value
    return None


def collect_watertight_x_mm(ocx_path: str) -> List[float]:
    """返回 OCX 中所有 ``tightness=WaterTight`` 横舱壁的 X 坐标（mm）。"""
    tree = ET.parse(ocx_path)
    root = tree.getroot()
    _expand_ocx_qnames(root)
    vessel = _vessel(root)
    refplanes_by_id = _refplane_index(root)

    values: List[float] = []
    for panel in _iter_descendants(vessel, "Panel"):
        tightness = (_attr(panel, "tightness") or "").strip().lower()
        if tightness != "watertight":
            continue

        # 只取横舱壁 Panel，避免把主甲板/内底板等其他水密板误当成 X 边界。
        name = (_attr(panel, "name") or "").strip()
        function_type = (_attr(panel, "functiontype") or "").strip().upper()
        is_transverse_bulkhead = (
            name.upper().startswith("X")
            or "TBHD" in function_type
            or "BULKHEAD" in function_type
        )
        if not is_transverse_bulkhead:
            continue

        x_mm = _panel_x_mm(panel, refplanes_by_id)
        if x_mm is not None:
            values.append(x_mm)

    unique = sorted({round(value, 3) for value in values})
    if not unique:
        raise ValueError(
            "在 %s 中没有找到 tightness=WaterTight 的横舱壁 Panel，"
            "无法确定顶部盖板的 X 边界" % ocx_path
        )
    return unique


# ---------------------------------------------------------------------------
# IGES 读取：从横舱壁几何取 Y 边界和最高 Z
# ---------------------------------------------------------------------------
def _read_iges_shape(path: str):
    from OCC.Core.IGESControl import IGESControl_Reader
    from OCC.Core.IFSelect import IFSelect_RetDone

    if not os.path.isfile(path):
        raise FileNotFoundError("横舱壁 IGES 不存在: %s" % path)

    reader = IGESControl_Reader()
    status = reader.ReadFile(path)
    if status != IFSelect_RetDone:
        raise RuntimeError("读取横舱壁 IGES 失败: %s" % path)
    reader.TransferRoots()
    shape = reader.OneShape()
    if shape is None or shape.IsNull():
        raise RuntimeError("横舱壁 IGES 中没有有效几何: %s" % path)
    return shape


def _bbox_of_shape(shape) -> Tuple[float, float, float, float, float, float]:
    from OCC.Core.Bnd import Bnd_Box
    from OCC.Core.BRepBndLib import brepbndlib_Add

    box = Bnd_Box()
    box.SetGap(0.0)
    brepbndlib_Add(shape, box)
    if box.IsVoid():
        raise RuntimeError("几何包围盒为空")
    x_min, y_min, z_min, x_max, y_max, z_max = box.Get()
    return (
        float(x_min),
        float(y_min),
        float(z_min),
        float(x_max),
        float(y_max),
        float(z_max),
    )


def _bbox_in_x_range(shape, x_min_mm: float, x_max_mm: float):
    """只统计与 [x_min, x_max] 有交集的横舱壁面，避免端部杂面干扰。"""
    from OCC.Core.TopAbs import TopAbs_FACE
    from OCC.Core.TopExp import TopExp_Explorer
    from OCC.Core.TopoDS import topods

    bounds = None
    explorer = TopExp_Explorer(shape, TopAbs_FACE)
    while explorer.More():
        face = topods.Face(explorer.Current())
        try:
            face_box = _bbox_of_shape(face)
        except RuntimeError:
            explorer.Next()
            continue

        if (
            face_box[3] >= x_min_mm - X_RANGE_TOL_MM
            and face_box[0] <= x_max_mm + X_RANGE_TOL_MM
        ):
            if bounds is None:
                bounds = list(face_box)
            else:
                bounds[0] = min(bounds[0], face_box[0])
                bounds[1] = min(bounds[1], face_box[1])
                bounds[2] = min(bounds[2], face_box[2])
                bounds[3] = max(bounds[3], face_box[3])
                bounds[4] = max(bounds[4], face_box[4])
                bounds[5] = max(bounds[5], face_box[5])
        explorer.Next()

    if bounds is None:
        bounds = list(_bbox_of_shape(shape))
    return tuple(bounds)


def collect_cover_extents(
    ocx_path: str,
    hengcangbi_iges_path: str,
    x_min_mm: Optional[float] = None,
    x_max_mm: Optional[float] = None,
    z_mm: Optional[float] = None,
    y_half_mm: Optional[float] = None,
    enforce_symmetric_y: bool = True,
    y_keep_side: Optional[str] = None,
    maindeck_y_values_mm: Optional[Sequence[float]] = None,
) -> Dict[str, object]:
    """计算矩形盖板的四个边界值。

    返回的 ``x_min_mm/x_max_mm/y_min_mm/y_max_mm/z_mm`` 均为 mm。

    ``y_keep_side`` 决定 Y 方向保留哪一半：

    * ``None``（默认）——由 ``maindeck_y_values_mm`` 自动判断（未传入时按
      positive 处理）；
    * ``"positive"``——只保留正半轴那一半：Y 下限取 0（船中），上限取 +y_half；
    * ``"negative"``——只保留负半轴那一半：Y 上限取 0，下限取 -y_half。

    ``maindeck_y_values_mm`` 为主甲板裁剪边界点的 Y 集合（mm），仅在
    ``y_keep_side`` 未显式指定时用于自动判断保留哪一半（跨度大的那半优先）。
    两种情况下 X、Z 坐标都不变。
    """
    watertight_x = collect_watertight_x_mm(ocx_path)

    if x_min_mm is None:
        x_min_mm = watertight_x[0]
    if x_max_mm is None:
        x_max_mm = watertight_x[-1]
    if x_max_mm <= x_min_mm:
        raise ValueError(
            "水密横舱壁 X 范围无效: min=%s, max=%s" % (x_min_mm, x_max_mm)
        )

    shape = _read_iges_shape(hengcangbi_iges_path)
    bounds = _bbox_in_x_range(shape, x_min_mm, x_max_mm)
    _, raw_y_min, _, _, raw_y_max, raw_z_max = bounds

    if y_half_mm is None:
        y_half_mm = max(abs(raw_y_min), abs(raw_y_max))
    y_half_mm = abs(float(y_half_mm))
    if y_half_mm <= 0.0:
        raise ValueError("横舱壁 Y 边界无效: %s" % y_half_mm)

    if z_mm is None:
        z_mm = raw_z_max
    z_mm = float(z_mm)

    side_explicit = y_keep_side is not None
    side = str(y_keep_side or "positive").strip().lower()
    if side not in {"positive", "negative"}:
        raise ValueError("y_keep_side 只能是 'positive' 或 'negative': %r" % (y_keep_side,))
    side_source = "参数 y_keep_side"

    # 调用方没有显式指定时，用主甲板边界点自动判断：先看哪一半的跨度更大
    # （主甲板裁剪后一般只覆盖一侧舱口），跨度相同再比点数。这样 z_panel_list
    # 里混入 0 之类的内部哨兵值也不会把判断带偏。
    if not side_explicit and maindeck_y_values_mm:
        ys = sorted(float(v) for v in maindeck_y_values_mm)
        pos_span = max((v for v in ys if v >= 0.0), default=0.0)
        neg_span = abs(min((v for v in ys if v <= 0.0), default=0.0))
        pos_count = len([v for v in ys if v > Y_ZERO_TOL_MM])
        neg_count = len([v for v in ys if v < -Y_ZERO_TOL_MM])
        if abs(pos_span - neg_span) > 1.0:
            side = "positive" if pos_span > neg_span else "negative"
        elif pos_count != neg_count:
            side = "positive" if pos_count > neg_count else "negative"
        side_source = "主甲板边界 Y=%s" % ys
        print("[TopCover] 主甲板边界 Y=%s -> 保留 %s 半轴（来源：%s）" % (ys, side, side_source))

    if enforce_symmetric_y:
        # 2026-11-25：盖板只保留半个船宽（默认正半轴那一半），四个端点
        # 里贴近 y=0 的两个点落在 Y=0 上，另外两点在 |y_half| 侧；
        # X、Z 坐标保持不变。
        if side == "positive":
            y_min_mm, y_max_mm = 0.0, y_half_mm
        else:
            y_min_mm, y_max_mm = -y_half_mm, 0.0
    else:
        y_min_mm, y_max_mm = float(raw_y_min), float(raw_y_max)
        if y_max_mm <= y_min_mm:
            raise ValueError(
                "横舱壁 Y 范围无效: min=%s, max=%s" % (y_min_mm, y_max_mm)
            )

    if not math.isfinite(z_mm) or z_mm <= 0.0:
        raise ValueError("横舱壁最高 Z 无效: %s" % z_mm)

    return {
        "x_min_mm": float(x_min_mm),
        "x_max_mm": float(x_max_mm),
        "y_min_mm": float(y_min_mm),
        "y_max_mm": float(y_max_mm),
        "z_mm": float(z_mm),
        "raw_y_min_mm": float(raw_y_min),
        "raw_y_max_mm": float(raw_y_max),
        "raw_z_max_mm": float(raw_z_max),
        "y_keep_side": side,
        "y_keep_side_source": side_source,
        "watertight_x_count": len(watertight_x),
    }


# ---------------------------------------------------------------------------
# IGES 输出：矩形平面
# ---------------------------------------------------------------------------
def write_rect_plate_iges(
    output_path: str,
    x_min_mm: float,
    x_max_mm: float,
    y_min_mm: float,
    y_max_mm: float,
    z_mm: float,
) -> None:
    from OCC.Core.BRepBuilderAPI import BRepBuilderAPI_MakeFace, BRepBuilderAPI_MakePolygon
    from OCC.Core.gp import gp_Pnt
    from OCC.Core.IFSelect import IFSelect_RetDone
    from OCC.Core.IGESControl import IGESControl_Writer
    from OCC.Core.Interface import Interface_Static

    corners = [
        (x_min_mm, y_min_mm, z_mm),
        (x_max_mm, y_min_mm, z_mm),
        (x_max_mm, y_max_mm, z_mm),
        (x_min_mm, y_max_mm, z_mm),
    ]

    polygon = BRepBuilderAPI_MakePolygon()
    for x, y, z in corners:
        polygon.Add(gp_Pnt(x, y, z))
    polygon.Close()

    face_maker = BRepBuilderAPI_MakeFace(polygon.Wire())
    face = face_maker.Face()

    output_dir = os.path.dirname(os.path.abspath(output_path))
    if output_dir:
        os.makedirs(output_dir, exist_ok=True)

    writer = IGESControl_Writer()
    Interface_Static.SetCVal("write.iges.unit", "MM")
    writer.AddShape(face)
    status = writer.Write(output_path)
    if status != IFSelect_RetDone:
        raise RuntimeError("写入顶部盖板 IGES 失败: %s" % output_path)


# ---------------------------------------------------------------------------
# OCX 输出
# ---------------------------------------------------------------------------
class _IdAllocator:
    """从现有 OCX 中最大的 nplcid 往后分配，避免 id 冲突。"""

    def __init__(self, root: ET.Element) -> None:
        max_id = 0
        for element in root.iter():
            for key, value in element.attrib.items():
                if _local(key) not in {"id", "refid"}:
                    continue
                match = re.fullmatch(r"nplcid(\d+)", str(value).strip())
                if match:
                    max_id = max(max_id, int(match.group(1)))
        self._next = max(max_id + 1, 60000)

    def next_nplcid(self) -> str:
        value = "nplcid%d" % self._next
        self._next += 1
        return value

    def next_int(self) -> int:
        value = self._next
        self._next += 1
        return value


def _ensure_refplane(
    container: ET.Element,
    axis: str,
    value_mm: float,
    ids: _IdAllocator,
) -> str:
    """按位置复用已有参考面，没有则创建。返回 refplane id。"""
    for refplane in _find_all(container, "RefPlane"):
        location = _refplane_location_mm(refplane)
        if location is not None and abs(location - value_mm) <= LOCATION_TOL_MM:
            existing_id = _attr(refplane, "id")
            if existing_id:
                return existing_id

    base_name = "%s%s" % (axis, _fmt_mm_as_m(value_mm))
    used_names = {_attr(refplane, "name") for refplane in _find_all(container, "RefPlane")}
    name = base_name
    suffix = 2
    while name in used_names:
        name = "%s_%d" % (base_name, suffix)
        suffix += 1

    ref_id = ids.next_nplcid()
    refplane = ET.SubElement(container, _qn("RefPlane"), attrib={"id": ref_id, "name": name})
    ET.SubElement(
        refplane,
        _qn("ReferenceLocation"),
        attrib={"numericvalue": _fmt_mm_as_m(value_mm), "unit": "Um"},
    )
    return ref_id


def _add_point3d(line: ET.Element, name: str, point_m: Sequence[float]) -> None:
    node = ET.SubElement(line, _qn(name))
    ET.SubElement(node, _qn("X"), attrib={"numericvalue": str(point_m[0]), "unit": "Um"})
    ET.SubElement(node, _qn("Y"), attrib={"numericvalue": str(point_m[1]), "unit": "Um"})
    ET.SubElement(node, _qn("Z"), attrib={"numericvalue": str(point_m[2]), "unit": "Um"})


def write_top_cover_ocx(
    ocx_base_path: str,
    ocx_out_path: str,
    x_min_mm: float,
    x_max_mm: float,
    y_min_mm: float,
    y_max_mm: float,
    z_mm: float,
    function_type: str = DEFAULT_FUNCTION_TYPE,
    panel_name: Optional[str] = None,
) -> str:
    """基于空模板（默认 ``tmp.3docx``）新建仅含该 Z 方向盖板的 OCX。

    与 maindeck / neidiban 的做法一致：不复制、不追加 X 方向 OCX，而是读取
    空模板后只写这一块板，因此输出 OCX 中只含当前盖板。返回实际使用的
    Panel 名称。
    """
    if not os.path.isfile(ocx_base_path):
        raise FileNotFoundError("OCX 空模板不存在: %s" % ocx_base_path)
    if os.path.abspath(ocx_base_path) == os.path.abspath(ocx_out_path):
        raise ValueError("输出 OCX 不能覆盖空模板文件: %s" % ocx_base_path)

    tree = ET.parse(ocx_base_path)
    root = tree.getroot()
    _expand_ocx_qnames(root)
    vessel = _vessel(root)
    containers = _frame_containers(vessel)
    ids = _IdAllocator(root)

    # 空模板理应没有 Panel；若传入的模板带有旧 Panel，先清掉，确保输出
    # 只包含当前这一块 Z 方向板。不会写回模板文件本身。
    stale_panels = [child for child in vessel if _local(child.tag) == "Panel"]
    for stale in stale_panels:
        vessel.remove(stale)
    if stale_panels:
        print(
            "[TopCover] 模板 %s 含 %d 个 Panel，已移除，输出只保留当前盖板"
            % (ocx_base_path, len(stale_panels))
        )

    z_ref_id = _ensure_refplane(containers["Z"], "Z", z_mm, ids)
    x_min_ref_id = _ensure_refplane(containers["X"], "X", x_min_mm, ids)
    x_max_ref_id = _ensure_refplane(containers["X"], "X", x_max_mm, ids)
    y_min_ref_id = _ensure_refplane(containers["Y"], "Y", y_min_mm, ids)
    y_max_ref_id = _ensure_refplane(containers["Y"], "Y", y_max_mm, ids)

    resolved_panel_name = panel_name or default_panel_name(z_mm)
    panel = ET.SubElement(
        vessel,
        _qn("Panel"),
        attrib={
            "id": ids.next_nplcid(),
            "name": resolved_panel_name,
            "ocx:functiontype": function_type,
            "ocx:tightness": "WaterTight",
        },
    )
    # 与现有板件一致：Description 保持无命名空间写法。
    ET.SubElement(panel, "Description").text = "Z"

    unbounded = ET.SubElement(panel, _qn("UnboundedGeometry"))
    ET.SubElement(
        unbounded,
        _qn("GridRef"),
        attrib={"refid": z_ref_id, "ocx:refType": "ocx:GridRef"},
    )

    limited = ET.SubElement(panel, _qn("LimitedBy"))
    # LimitedBy 只保留 FreeEdgeCurve3D：不再写入 X/Y 四个边界 GridRef
    # （2026-11-13）。四个边界的参考面仍然创建，供下方 Line3D 的 refid 使用。

    # 用 FreeEdgeCurve3D 写出板的四周边界。
    free_edge = ET.SubElement(
        limited,
        _qn("FreeEdgeCurve3D"),
        attrib={"refid": ids.next_nplcid(), "name": "Z"},
    )
    composite = ET.SubElement(
        free_edge,
        _qn("CompositeCurve3D"),
        attrib={"id": str(ids.next_int())},
    )

    corners_mm = [
        (x_min_mm, y_min_mm, z_mm),
        (x_max_mm, y_min_mm, z_mm),
        (x_max_mm, y_max_mm, z_mm),
        (x_min_mm, y_max_mm, z_mm),
    ]
    corners_m = [(x / 1000.0, y / 1000.0, z / 1000.0) for x, y, z in corners_mm]
    # 每条边落在对应的边界参考面上，写回 refid/parameter，保证参考面信息完整。
    edge_refs = [y_min_ref_id, x_max_ref_id, y_max_ref_id, x_min_ref_id]
    for index in range(4):
        start = corners_m[index]
        end = corners_m[(index + 1) % 4]
        line = ET.SubElement(
            composite,
            _qn("Line3D"),
            attrib={"id": ids.next_nplcid(), "refid": edge_refs[index], "parameter": "0"},
        )
        _add_point3d(line, "StartPoint", start)
        _add_point3d(line, "EndPoint", end)

    output_dir = os.path.dirname(os.path.abspath(ocx_out_path))
    if output_dir:
        os.makedirs(output_dir, exist_ok=True)

    ET.indent(tree, space="  ", level=0)
    tree.write(ocx_out_path, encoding="utf-8", xml_declaration=True)
    return resolved_panel_name


# ---------------------------------------------------------------------------
# 主流程
# ---------------------------------------------------------------------------
def _first_existing(paths: Sequence[str], label: str) -> str:
    for path in paths:
        if path and os.path.isfile(path):
            return path
    raise FileNotFoundError("%s 不存在，已尝试: %s" % (label, ", ".join(paths)))


def run_pipeline(
    data_root: str = "data",
    hengcangbi_iges_path: Optional[str] = None,
    ocx_in_path: Optional[str] = None,
    output_iges_path: Optional[str] = None,
    output_ocx_path: Optional[str] = None,
    x_min_mm: Optional[float] = None,
    x_max_mm: Optional[float] = None,
    z_mm: Optional[float] = None,
    y_half_mm: Optional[float] = None,
    function_type: str = DEFAULT_FUNCTION_TYPE,
    panel_name: Optional[str] = None,
    enforce_symmetric_y: bool = True,
    y_keep_side: Optional[str] = None,
    maindeck_y_values_mm: Optional[Sequence[float]] = None,
    ocx_base_path: Optional[str] = None,
) -> Dict[str, object]:
    """生成 Z 方向顶部水密盖板，返回输入/输出路径和四个边界值。

    ``ocx_in_path`` 只用于读取 X 方向水密横舱壁坐标；生成的 OCX 以
    ``ocx_base_path``（默认 ``data/tmp.3docx`` 空模板）新建，只含这一块板。
    """
    data_root = str(data_root)
    hengcangbi_iges_path = _first_existing(
        [
            hengcangbi_iges_path or "",
            os.path.join(data_root, "hengcangbi.igs"),
            os.path.join(data_root, "refined_hengcangbi.igs"),
            os.path.join(data_root, "refined_hengcangbi_1.igs"),
        ],
        "横舱壁 IGES",
    )
    ocx_in_path = _first_existing(
        [
            ocx_in_path or "",
            os.path.join(data_root, "ocx_with_X.3docx"),
            os.path.join(data_root, "ocx_with_X_with_stiffenerd.3docx"),
        ],
        "X 方向 OCX",
    )
    ocx_base_path = _first_existing(
        [
            ocx_base_path or "",
            os.path.join(data_root, DEFAULT_OCX_BASE_NAME),
        ],
        "OCX 空模板",
    )
    output_iges_path = output_iges_path or os.path.join(data_root, DEFAULT_IGES_NAME)
    output_ocx_path = output_ocx_path or os.path.join(data_root, DEFAULT_OCX_NAME)

    # 保护原始生成物：绝不覆盖 X 方向 OCX 或空模板。
    if os.path.abspath(output_ocx_path) == os.path.abspath(ocx_in_path):
        raise ValueError("输出 OCX 不能覆盖 X 方向 OCX: %s" % ocx_in_path)
    if os.path.abspath(output_ocx_path) == os.path.abspath(ocx_base_path):
        raise ValueError("输出 OCX 不能覆盖 OCX 空模板: %s" % ocx_base_path)

    print("[TopCover] 横舱壁 IGES : %s" % hengcangbi_iges_path)
    print("[TopCover] X 方向 OCX  : %s（仅读取 X 边界）" % ocx_in_path)
    print("[TopCover] OCX 空模板  : %s" % ocx_base_path)

    extents = collect_cover_extents(
        ocx_path=ocx_in_path,
        hengcangbi_iges_path=hengcangbi_iges_path,
        x_min_mm=x_min_mm,
        x_max_mm=x_max_mm,
        z_mm=z_mm,
        y_half_mm=y_half_mm,
        enforce_symmetric_y=enforce_symmetric_y,
        y_keep_side=y_keep_side,
        maindeck_y_values_mm=maindeck_y_values_mm,
    )

    print(
        "[TopCover] 四边界: X=[%.3f, %.3f] mm, Y=[%.3f, %.3f] mm（保留 %s 半轴）, Z=%.3f mm"
        % (
            extents["x_min_mm"],
            extents["x_max_mm"],
            extents["y_min_mm"],
            extents["y_max_mm"],
            extents["y_keep_side"],
            extents["z_mm"],
        )
    )

    write_rect_plate_iges(
        output_iges_path,
        extents["x_min_mm"],
        extents["x_max_mm"],
        extents["y_min_mm"],
        extents["y_max_mm"],
        extents["z_mm"],
    )
    resolved_panel_name = write_top_cover_ocx(
        ocx_base_path,
        output_ocx_path,
        extents["x_min_mm"],
        extents["x_max_mm"],
        extents["y_min_mm"],
        extents["y_max_mm"],
        extents["z_mm"],
        function_type=function_type,
        panel_name=panel_name,
    )

    print("[TopCover] IGES -> %s" % output_iges_path)
    print("[TopCover] OCX  -> %s（Panel: %s）" % (output_ocx_path, resolved_panel_name))

    result: Dict[str, object] = {
        "hengcangbi_iges_path": hengcangbi_iges_path,
        "ocx_in_path": ocx_in_path,
        "ocx_base_path": ocx_base_path,
        "iges_path": output_iges_path,
        "ocx_path": output_ocx_path,
        "panel_name": resolved_panel_name,
    }
    result.update(extents)
    return result


def _parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="生成 Z 方向顶部水密盖板（IGES + OCX）")
    parser.add_argument("--data-root", default="data", help="数据目录，默认 data")
    parser.add_argument("--hengcangbi-iges", default=None, help="横舱壁 IGES 路径")
    parser.add_argument("--ocx-in", default=None, help="X 方向 OCX 路径（仅读取 X 边界）")
    parser.add_argument("--ocx-base", default=None, help="OCX 空模板路径，默认 data/tmp.3docx")
    parser.add_argument("--out-iges", default=None, help="输出 IGES 路径")
    parser.add_argument("--out-ocx", default=None, help="输出 OCX 路径")
    parser.add_argument("--x-min", type=float, default=None, help="覆盖 X 最小值（mm）")
    parser.add_argument("--x-max", type=float, default=None, help="覆盖 X 最大值（mm）")
    parser.add_argument("--z", type=float, default=None, help="覆盖盖板 Z（mm）")
    parser.add_argument("--y-half", type=float, default=None, help="覆盖半宽 Y（mm）")
    parser.add_argument("--function-type", default=DEFAULT_FUNCTION_TYPE)
    parser.add_argument(
        "--panel-name",
        default=None,
        help="覆盖 Panel 名称；默认按 Z+板高(mm) 自动生成，例如 Z21800",
    )
    parser.add_argument(
        "--no-symmetric-y",
        action="store_true",
        help="不强制 Y 左右对称，直接使用几何 Y 最小/最大值",
    )
    parser.add_argument(
        "--y-keep-side",
        default=None,
        choices=("positive", "negative"),
        help="强制对称时保留哪半个船宽，默认 positive（Y=0 ~ +y_half）",
    )
    parser.add_argument(
        "--maindeck-y",
        default=None,
        help="主甲板裁剪边界点的 Y 值，逗号分隔（mm），用于自动判断保留哪一半",
    )
    return parser.parse_args()


if __name__ == "__main__":
    args = _parse_args()
    run_pipeline(
        data_root=args.data_root,
        hengcangbi_iges_path=args.hengcangbi_iges,
        ocx_in_path=args.ocx_in,
        output_iges_path=args.out_iges,
        output_ocx_path=args.out_ocx,
        ocx_base_path=args.ocx_base,
        x_min_mm=args.x_min,
        x_max_mm=args.x_max,
        z_mm=args.z,
        y_half_mm=args.y_half,
        function_type=args.function_type,
        panel_name=args.panel_name,
        enforce_symmetric_y=not args.no_symmetric_y,
        y_keep_side=args.y_keep_side,
        maindeck_y_values_mm=(
            [float(v) for v in args.maindeck_y.split(",") if v.strip()]
            if args.maindeck_y
            else None
        ),
    )
