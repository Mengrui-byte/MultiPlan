from OCC.Core.IGESControl import IGESControl_Reader, IGESControl_Writer
from OCC.Core.Interface import Interface_Static
from OCC.Core.BRepAlgoAPI import BRepAlgoAPI_Common
from OCC.Core.BRepPrimAPI import BRepPrimAPI_MakeBox
from OCC.Core.TopoDS import TopoDS_Shape, TopoDS_Compound, Edge
from OCC.Core.BRep import BRep_Builder
from OCC.Core.gp import gp_Pnt, gp_Vec
from OCC.Core.Bnd import Bnd_Box
from OCC.Core.BndLib import BndLib_AddSurface_Add
from OCC.Core.BRepBndLib import brepbndlib_Add
import sys
import os
import json
from nurbs_ocxv8 import extract_section_curves, SectionParams
from find_overlapping_yz_planes_grouped import (
    contains_x_coordinate,
    find_overlapping_yz_plane_x_values,
)

def read_igs_file(filename):
    if not os.path.exists(filename):
        raise FileNotFoundError(f"文件不存在: {filename}")
    reader = IGESControl_Reader()
    status = reader.ReadFile(filename)
    if status != 1:
        raise RuntimeError(f"IGES 读取失败, status={status}")
    reader.TransferRoots()
    shape = reader.Shape()
    if shape.IsNull():
        raise RuntimeError("IGES 文件中无有效几何")
    return shape


def write_igs_file(shape, filename):
    builder = BRep_Builder()
    compound = TopoDS_Compound()
    builder.MakeCompound(compound)
    builder.Add(compound, shape)

    writer = IGESControl_Writer()
    Interface_Static.SetCVal("write.iges.unit", "MM")
    writer.AddShape(compound)
    status = writer.Write(filename)
    '''if status != 0:
        raise RuntimeError(f"IGES 写入失败: {status}")'''
    print(f"✅ 已保存裁剪结果到: {filename}")


def bounding_box_diagonal(shape):
    """获取 shape 的包围盒"""
    box = Bnd_Box()
    brepbndlib_Add(shape, box)
    if box.IsVoid():
        raise RuntimeError("无法计算包围盒")
    xmin, ymin, zmin, xmax, ymax, zmax = box.Get()
    return xmin, ymin, zmin, xmax, ymax, zmax


def keep_z_le_z0(shape, z0, tolerance=1e-4):
    """
    保留 shape 中 z <= z0 的部分
    方法：构造一个巨大的 Box，其 z_max = z0，与原 shape 做布尔交集
    """
    # 获取原 shape 的包围盒
    xmin, ymin, zmin, xmax, ymax, zmax = bounding_box_diagonal(shape)

    # 扩展包围盒，确保 Box 完全覆盖原几何（在 x,y 方向），z 方向只取到 z0
    margin = 1000.0  # 扩展边界，防止裁剪不完整
    large_box = BRepPrimAPI_MakeBox(
        gp_Pnt(xmin - margin, ymin - margin, zmin - margin),
        xmax - xmin + 2 * margin,
        ymax - ymin + 2 * margin,
        z0 - zmin + margin  # z 方向从 zmin 到 z0
    ).Shape()

    # 布尔交集：保留 z <= z0 的部分
    common_op = BRepAlgoAPI_Common(shape, large_box)
    common_op.SetFuzzyValue(tolerance)
    common_op.Build()
    if not common_op.IsDone():
        raise RuntimeError("布尔交集失败")
    return common_op.Shape()

def keep_z_ge_z0(shape: TopoDS_Shape, z0: float, tolerance: float = 1e-4) -> TopoDS_Shape:
    """
    保留 shape 中 z >= z0 的部分
    方法：构造一个巨大的 Box，其 z_min = z0，与原 shape 做布尔交集
    """
    # 获取原 shape 的包围盒
    xmin, ymin, zmin, xmax, ymax, zmax = bounding_box_diagonal(shape)

    # 扩展边界，确保 Box 完全覆盖
    margin = 1000.0

    # 构造 Box：从 (xmin-margin, ymin-margin, z0) 开始，向 x,y,z 正方向延伸
    large_box = BRepPrimAPI_MakeBox(
        gp_Pnt(xmin - margin, ymin - margin, z0),  # Box 起点：z = z0
        xmax - xmin + 2 * margin,                 # x 长度
        ymax - ymin + 2 * margin,                 # y 长度
        zmax - z0 + margin                        # z 长度：从 z0 到 zmax 再加 margin
    ).Shape()

    # 布尔交集：保留 z >= z0 的部分
    common_op = BRepAlgoAPI_Common(shape, large_box)
    common_op.SetFuzzyValue(tolerance)  # 处理微小间隙
    common_op.Build()
    if not common_op.IsDone():
        raise RuntimeError("布尔交集失败")
    
    return common_op.Shape()


def clip(igs_input_list, igs_output_list, z0, upper_list):

    for index, igs_input in enumerate(igs_input_list):
        print(f"🔍 正在读取: {igs_input}")
        original_shape = read_igs_file(igs_input)
        result_1 = None
        result_2 = None
        try:
            if upper_list[index]:
                result_shape = keep_z_ge_z0(original_shape, z0)
                result_1 = result_shape
            else:
                result_shape = keep_z_le_z0(original_shape, z0)
                result_2 = result_shape
        except Exception as e:
            print(f"❌ 裁剪失败: {e}")
            sys.exit(1)

        write_igs_file(result_shape, igs_output_list[index])
    return result_1, result_2


import OCC.Core.BRep as BRep
import OCC.Core.BRepBuilderAPI as BRepBuilderAPI
import OCC.Core.TopExp as TopExp
import OCC.Core.TopoDS as TopoDS
import OCC.Core.TopAbs as TopAbs
import OCC.Core.gp as gp
import OCC.Core.Geom as Geom
import OCC.Core.BRepAdaptor as BRepAdaptor
import OCC.Core.BRepBuilderAPI as BRepBuilderAPI
import OCC.Core.TopTools as TopTools
import OCC.Core.TopAbs as TopAbs
import OCC.Core.GeomAPI as GeomAPI
import OCC.Core.BRepAlgoAPI as BRepAlgoAPI
import OCC.Core.BRepOffsetAPI as BRepOffsetAPI
import OCC.Core.TopAbs as TopAbs
import OCC.Core.TopoDS as TopoDS
import numpy as np

def get_edge_direction(edge):
    """获取边的方向向量"""
    adaptor = BRepAdaptor.BRepAdaptor_Curve(edge)
    start_p = adaptor.Value(adaptor.FirstParameter())
    end_p = adaptor.Value(adaptor.LastParameter())
    direction = gp.gp_Vec(start_p.XYZ(), end_p.XYZ())
    direction.Normalize()
    return direction

def get_edge_end_points(edge):
    """获取边的两个端点"""
    adaptor = BRepAdaptor.BRepAdaptor_Curve(edge)
    start_p = adaptor.Value(adaptor.FirstParameter())
    end_p = adaptor.Value(adaptor.LastParameter())
    return start_p, end_p

def is_vertical_edge(edge, tol=1e-6):
    """判断是否为垂直台阶边：dx≈0, dy≈0, dz≠0"""
    start, end = get_edge_end_points(edge)
    dx = abs(end.X() - start.X())
    dy = abs(end.Y() - start.Y())
    dz = abs(end.Z() - start.Z())
    return dx < tol and dy < tol and dz > tol

def is_horizontal_edge(edge, tol=1e-6):
    """判断是否为水平边（主要是+Y方向）"""
    start, end = get_edge_end_points(edge)
    dx = abs(end.X() - start.X())
    dy = abs(end.Y() - start.Y())
    dz = abs(end.Z() - start.Z())
    return dx < tol and dy > tol and dz < tol

def get_direction_vector(edge):
    """返回边的方向向量（从起点到终点）"""
    start, end = get_edge_end_points(edge)
    return gp.gp_Vec(start, end)

def is_in_direction(edge, target_dir, tol=1e-6):
    """判断边的方向是否与目标方向一致（点积判断）"""
    edge_dir = get_direction_vector(edge)
    dot = edge_dir.Dot(target_dir)
    return dot > 0 and abs(edge_dir.Magnitude() - target_dir.Magnitude()) < tol

def find_start_point(edges, tol=1e-6):
    """找到 y + z 坐标和最小的点"""
    all_points = []
    for edge in edges:
        start, end = get_edge_end_points(edge)
        all_points.extend([start, end])
    
    if not all_points:
        return None

    # 找到 y + z 和最小的点
    min_point = min(all_points, key=lambda p: p.Y() + p.Z())

    return min_point


def sort_edges_by_connectivity(edges, start_point):
    """按几何端点首尾相连排序"""
    # 构建边-点映射
    edge_points = {}
    for edge in edges:
        start, end = get_edge_end_points(edge)
        edge_points[edge] = (start, end)
    
    # 构建邻接表
    adjacency = {}
    for edge in edges:
        start, end = edge_points[edge]
        if start not in adjacency:
            adjacency[start] = []
        if end not in adjacency:
            adjacency[end] = []
        adjacency[start].append((edge, end))
        adjacency[end].append((edge, start))
    
    # 从起点开始DFS遍历
    visited_edges = set()
    result_edges = []
    current_point = start_point

    while len(result_edges) < len(edges):
        found_next = False
        for edge, next_point in adjacency.get(current_point, []):
            if edge not in visited_edges:
                visited_edges.add(edge)
                result_edges.append(edge)
                current_point = next_point
                found_next = True
                break
        if not found_next:
            break

    return result_edges

def _check_half_breadth(y, half_breadth, x, tol=1.0):
    """延伸终点 Y 超过 B/2 时打印警告（不修改几何）"""
    if half_breadth is not None and y > half_breadth + tol:
        print(f"⚠️ x={x:.3f} 延伸终点 Y={y:.3f} 超过 B/2={half_breadth:.3f}")

def get_stair_contour_wire(face, tol=1e-4, half_breadth=None):
    """从face中提取台阶轮廓wire"""
    # 获取所有边界边
    edge_list = TopTools.TopTools_IndexedMapOfShape()
    # print(dir(edge_list))
    explorer = TopExp.TopExp_Explorer(face, TopAbs.TopAbs_EDGE)
    while explorer.More():
        edge = explorer.Current()
        edge_list.Add(edge)
        explorer.Next()

    # 正确遍历 edge_list
    edges = []
    for i in range(1, edge_list.Size() + 1):
        edge_shape = edge_list.FindKey(i)
        edges.append(Edge(edge_shape))
    # print(len(edges))

    if not edges:
        return None

    # 找到起点（y最小且z最小）
    start_point = find_start_point(edges)
    # print(start_point.X(),start_point.Y(),start_point.Z())
    if not start_point:
        return None
    
    # 从起点出发，找到所有相连的边
    connected_edges = []
    for edge in edges:
        start_p, end_p = get_edge_end_points(edge)
        if (abs(start_p.X() - start_point.X()) < tol and
            abs(start_p.Y() - start_point.Y()) < tol and
            abs(start_p.Z() - start_point.Z()) < tol) or \
           (abs(end_p.X() - start_point.X()) < tol and
            abs(end_p.Y() - start_point.Y()) < tol and
            abs(end_p.Z() - start_point.Z()) < tol):
            connected_edges.append(edge)

    if not connected_edges:
        # print("???????????????")
        return None
    # print(len(connected_edges))

    # 选择朝向 +Z 的边作为起点边
    start_edge = None
    for edge in connected_edges:
        start_p, end_p = get_edge_end_points(edge)
        
        # 计算从 start_point 到边的两个端点的方向向量
        if start_point.Distance(start_p) > 1e-3:
            dir_to_start = gp_Vec(start_point, start_p)
        else:
            dir_to_start = None
        if start_point.Distance(end_p) > 1e-3:
            dir_to_end = gp_Vec(start_point, end_p)
        else: 
            dir_to_end = None

        # 检查是否有一个方向是 +Z
        if dir_to_start!=None:
            if (dir_to_start.Dot(gp_Vec(0, 0, 1)) > 0 and 
                abs(dir_to_start.X()) < tol and abs(dir_to_start.Y()) < tol):
                # 找到正确的边
                start_edge = edge
                current_point = start_p
                break
        if dir_to_end!=None:
            if (dir_to_end.Dot(gp_Vec(0, 0, 1)) > 0 and 
            abs(dir_to_end.X()) < tol and abs(dir_to_end.Y()) < tol):
                # 找到正确的边
                start_edge = edge
                current_point = end_p
                break
    # print(current_point.X(),current_point.Y(),current_point.Z())
    if not start_edge:
        # print("!!!!!!!!!!!!!!!!!")
        return None

    # 构建轮廓链
    selected_edges = []
    selected_edges.append(start_edge)
    current_edge = start_edge
    visited_edges = set(selected_edges)

    # 从当前点开始遍历
    while True:
        next_edge = None
        next_point = None
        for edge in edges:
            if edge in visited_edges:
                continue
            start_p, end_p = get_edge_end_points(edge)
            # 检查是否与 current_point 相连
            if (abs(start_p.X() - current_point.X()) < tol and
                abs(start_p.Y() - current_point.Y()) < tol and
                abs(start_p.Z() - current_point.Z()) < tol) or \
               (abs(end_p.X() - current_point.X()) < tol and
                abs(end_p.Y() - current_point.Y()) < tol and
                abs(end_p.Z() - current_point.Z()) < tol):

                next_edge = edge
                if abs(start_p.X() - current_point.X()) < tol and \
                   abs(start_p.Y() - current_point.Y()) < tol and \
                   abs(start_p.Z() - current_point.Z()) < tol:
                    next_point = end_p
                else:
                    next_point = start_p
                break

        if next_edge is None:
            break

        # 停止条件：从 current_point 到 next_point 的方向近似 -Z
        # dir_to_next = gp_Vec(current_point, next_point)
        # if dir_to_next.Dot(gp_Vec(0, 0, -1)) > 0:  # 近似 -Z
        #     break
        # selected_edges.append(next_edge)
        # visited_edges.add(next_edge)
        # current_point = next_point
        # print(current_point.X(),current_point.Y(),current_point.Z())
        # 停止条件：从 current_point 到 next_point 的方向近似 -Z（夹角 < 30°）
        dir_to_next = gp_Vec(current_point, next_point)
        if dir_to_next.Magnitude() < 1e-6:
            break

        # 计算与 -Z 方向的夹角余弦
        cos_angle = dir_to_next.Dot(gp_Vec(0, 0, -1)) / dir_to_next.Magnitude()
        if cos_angle > 0.366:  # 与 -Z 夹角小于一定角度,同时自动延申最后一条符合条件的edge便于建模
            # 最后一条边的外端点即与船壳的交点，终点 Y 取该端点 Y（原为固定 30000）
            p1,p2 = get_edge_points(selected_edges[-1])
            lo, hi = (p2, p1) if p1.Y() > p2.Y() else (p1, p2)
            _check_half_breadth(hi.Y(), half_breadth, hi.X())
            selected_edges[-1] = BRepBuilderAPI_MakeEdge(lo, hi).Edge()
            break
        selected_edges.append(next_edge)
        visited_edges.add(next_edge)
        current_point = next_point

    # 构建 Wire
    # print(len(selected_edges))
    wire_maker = BRepBuilderAPI.BRepBuilderAPI_MakeWire()
    for edge in selected_edges:
        wire_maker.Add(edge)

    # 检查是否成功
    if wire_maker.IsDone():
        return wire_maker.Wire(), selected_edges
    else:
        print("?????????????????")
        return None

def get_contours_from_faces(faces, half_breadth=None):
    wires = []
    edges_list = []
    for face in faces:
        wire, selected_edges = get_stair_contour_wire(face, half_breadth=half_breadth)
        if wire:
            wires.append(wire)
            edges_list.append(selected_edges)
    return wires, edges_list

import OCC.Core.TopoDS as TopoDS
import OCC.Core.TopAbs as TopAbs

def get_faces_from_compound(compound):
    faces = []
    explorer = TopExp.TopExp_Explorer(compound, TopAbs.TopAbs_FACE)
    while explorer.More():
        shape = explorer.Current()
        if shape.ShapeType() == TopAbs.TopAbs_FACE:
            # 使用 topods_Face 函数（全局函数）进行转换
            face = TopoDS.Face(shape)  # ✅ 正确方式！
            faces.append(face)
        explorer.Next()
    return faces

from OCC.Core.TopExp import TopExp_Explorer
from OCC.Core.TopAbs import TopAbs_EDGE
from OCC.Core.BRep import BRep_Tool, BRep_Builder
from OCC.Core.gp import gp_Pnt
from OCC.Core.BRepBuilderAPI import BRepBuilderAPI_MakeEdge, BRepBuilderAPI_MakeWire
from OCC.Core.GeomAdaptor import GeomAdaptor_Curve
from OCC.Core.TopoDS import topods, TopoDS_Compound
from OCC.Core.Interface import Interface_Static
from OCC.Core.Geom import Geom_Circle
from OCC.Core.gp import gp_Pnt, gp_Dir, gp_Ax2, gp_Circ
from OCC.Core.Geom import Geom_Circle, Geom_TrimmedCurve
import xml.etree.ElementTree as ET
from OCC.Core.GeomAbs import GeomAbs_Line, GeomAbs_Circle
from OCC.Core.BRepAdaptor import BRepAdaptor_Curve
OCX_NS = "http://data.dnvgl.com/Schemas/ocxXMLSchema"
XSI_NS = "http://www.w3.org/2001/XMLSchema-instance"
ET.register_namespace('ocx', OCX_NS)
ET.register_namespace("xsi", XSI_NS)
NS = {"ocx": OCX_NS, "xsi": XSI_NS}


def _expand_ocx_qnames(root):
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
def point_to_list(pnt):
    """将 gp_Pnt 转为 [x, y, z]"""
    return [pnt.X() / 1000.0, pnt.Y() / 1000.0, pnt.Z() / 1000.0]


def extract_edge_info(edge, reverse=False):
    """
    提取一条边的信息：直线 or 圆弧
    reverse: 是否反转方向
    """
    curve = BRepAdaptor_Curve(edge)
    start_param = curve.FirstParameter()
    end_param = curve.LastParameter()

    if reverse:
        # print("##############################")
        start_param, end_param = end_param, start_param

    start_pnt = curve.Value(start_param)
    end_pnt = curve.Value(end_param)

    # if reverse:
    #     start_pnt, end_pnt = end_pnt, start_pnt

    # 判断类型
    if curve.GetType() == GeomAbs_Line:
        return {
            "type": "line",
            "start": point_to_list(start_pnt),
            "end": point_to_list(end_pnt)
        }

    elif curve.GetType() == GeomAbs_Circle:
        mid_param = (start_param + end_param) / 2
        mid_pnt = curve.Value(mid_param)
        if reverse:
            # 圆弧反转：start/end 交换，mid 不变但实际路径反了
            # 我们仍用原 mid，路径由 start→mid→end 定义
            pass
        return {
            "type": "arc",
            "start": point_to_list(start_pnt),
            "end": point_to_list(end_pnt),
            "mid": point_to_list(mid_pnt)
        }

    else:
        return {
            "type": "unknown",
            "start": point_to_list(start_pnt),
            "end": point_to_list(end_pnt)
        }

def get_edge_points(edge):
    curve, first, last = BRep_Tool.Curve(edge)
    p1 = curve.Value(first)
    p2 = curve.Value(last)
    return p1, p2

def sort_edges_sequentially(edges, tol=1e-3):
    """
    将一组拓扑相连的 Edge 按几何顺序重新排序并调整方向
    适用于开链（Open Wire）
    
    返回: [(edge, reverse_flag), ...]  # reverse_flag 表示是否需要反转该边
    """
    from OCC.Core.BRep import BRep_Tool
    from OCC.Core.BRepAdaptor import BRepAdaptor_Curve
    from OCC.Core.gp import gp_Pnt

    # 浮点比较
    def points_equal(p1, p2, tol=tol):
        return p1.IsEqual(p2, tol)

    def point_key(p):
        return round(p.X(), 3), round(p.Y(), 3), round(p.Z(), 3)

    # 1. 提取每条边的两个端点（几何点）
    edge_data = []
    for edge in edges:
        curve = BRepAdaptor_Curve(edge)
        p1 = curve.Value(curve.FirstParameter())
        p2 = curve.Value(curve.LastParameter())
        edge_data.append({
            'edge': edge,
            'start': p1,
            'end': p2,
            'start_key': point_key(p1),
            'end_key': point_key(p2)
        })

    # 2. 构建顶点 → 出现次数的映射（用于找端点）
    vertex_degree = {}
    for data in edge_data:
        sk = data['start_key']
        ek = data['end_key']
        vertex_degree[sk] = vertex_degree.get(sk, 0) + 1
        vertex_degree[ek] = vertex_degree.get(ek, 0) + 1

    # 3. 找出所有度为1的顶点（开链的两个端点）
    end_vertices = [k for k, deg in vertex_degree.items() if deg == 1]
    if len(end_vertices) != 2:
        print(f"⚠️ 警告：度为1的顶点有 {len(end_vertices)} 个，预期为 2（开链）")
        # 仍尝试继续（可能是闭链？）
        if len(end_vertices) == 0:
            # 闭链：任选一个起点
            start_key = edge_data[0]['start_key']
            current_end = edge_data[0]['start']
            start_edge_idx = 0
            reverse_start = False
        else:
            # 选第一个度为1的点
            start_key = end_vertices[0]
            # 找到包含这个点的边
            for i, data in enumerate(edge_data):
                if data['start_key'] == start_key:
                    start_edge_idx = i
                    current_end = data['start']
                    reverse_start = False
                    break
                elif data['end_key'] == start_key:
                    start_edge_idx = i
                    current_end = data['end']
                    reverse_start = True
                    break
    else:
        # 开链：选 X 坐标较小的端点作为起点
        p1 = gp_Pnt(*end_vertices[0])
        p2 = gp_Pnt(*end_vertices[1])
        start_key = end_vertices[0] if p1.X() <= p2.X() else end_vertices[1]
        current_end = gp_Pnt(*start_key)

        # 找到起点对应的边和方向
        start_edge_idx = None
        reverse_start = False
        for i, data in enumerate(edge_data):
            if points_equal(gp_Pnt(*start_key), data['start'], tol):
                start_edge_idx = i
                reverse_start = False
                break
            elif points_equal(gp_Pnt(*start_key), data['end'], tol):
                start_edge_idx = i
                reverse_start = True
                break

        if start_edge_idx is None:
            print("❌ 错误：找不到以端点开始的边")
            return []

    # 4. 开始建链
    ordered = []
    used = [False] * len(edge_data)

    # 加入第一条边
    first_data = edge_data[start_edge_idx]
    ordered.append((first_data['edge'], reverse_start))
    used[start_edge_idx] = True

    # 更新当前链尾
    if reverse_start:
        current_end = first_data['start']  # 反转后，原 end → start，新 end = 原 start
    else:
        current_end = first_data['end']

    # 5. 依次连接剩余边
    for _ in range(len(edges) - 1):
        found = False
        for i in range(len(edge_data)):
            if used[i]:
                continue
            data = edge_data[i]

            if points_equal(current_end, data['start'], tol):
                # 正向连接
                ordered.append((data['edge'], False))
                current_end = data['end']
                used[i] = True
                found = True
                break

            elif points_equal(current_end, data['end'], tol):
                # 反向连接
                ordered.append((data['edge'], True))
                current_end = data['start']
                used[i] = True
                found = True
                break

        if not found:
            print(f"❌ 连接中断：无法找到连接到 {current_end.X():.3f},{current_end.Y():.3f},{current_end.Z():.3f} 的边")
            break

    if len(ordered) != len(edges):
        print(f"⚠️ 只连接了 {len(ordered)} / {len(edges)} 条边")
    '''data = []
    for edge, reverse in ordered:
        p1, p2 = get_edge_points(edge)
        edge_info = {
            "p1": {
                "x": p1.X(),
                "y": p1.Y(),
                "z": p1.Z()
            },
            "p2": {
                "x": p2.X(),
                "y": p2.Y(),
                "z": p2.Z()
            },
            "reverse": reverse
        }
        data.append(edge_info)

    # 写入JSON文件
    with open("info.json", 'a', encoding='utf-8') as f:
        json.dump(data, f, indent=4, ensure_ascii=False)'''

    return ordered


def extract_wire_info(wire):
    """
    从 wire 提取有序、连续的边信息
    """
    # 1. 提取所有 edge
    edges = []
    exp = TopExp_Explorer(wire, TopAbs_EDGE)
    while exp.More():
        edge = topods.Edge(exp.Current())
        edges.append(edge)
        exp.Next()
    # print(len(edges))
    if not edges:
        return []

    # 2. 排序并确定是否反转
    ordered_edges = sort_edges_sequentially(edges)
    print("ordered", len(ordered_edges))

    # 3. 提取信息
    edges_info = []
    for edge, reverse in ordered_edges:
        info = extract_edge_info(edge, reverse=reverse)
        edges_info.append(info)

    return edges_info

def expand3Dpoint(line, name, point):
    node = ET.SubElement(line, 'ocx:'+ name)

    ET.SubElement(node, "ocx:X", attrib={"numericvalue": str(point[0]), "unit":"Um"})
    ET.SubElement(node, "ocx:Y", attrib={"numericvalue": str(point[1]), "unit":"Um"})
    ET.SubElement(node, "ocx:Z", attrib={"numericvalue": str(point[2]), "unit":"Um"})


def clip_bottom(input_file_list, output_file_list, z0, upper_list, input_ocx, output_ocx, shape_iges_path=None, water_tank_iges_path=None, half_breadth=None):
    # input_file_list = ["4_x_step_top.igs", "4_x_step_bottom.igs"]
    # output_file_list = ["5_x_fr_top.igs", "5_x_fr_bottom.igs"]
    # z0 = 22565
    # upper_list = [True, False]

    result_1, result_2 = clip(input_file_list, output_file_list, z0, upper_list)

    faces = get_faces_from_compound(result_2)
    # print(len(faces))
    wires, edges_list = get_contours_from_faces(faces, half_breadth)
    # print(len(wires))
    builder = BRep_Builder()
    compound = TopoDS_Compound()
    builder.MakeCompound(compound)
    for e in edges_list[0]:
        builder.Add(compound, e)

    writer = IGESControl_Writer()
    Interface_Static.SetCVal("write.iges.unit", "MM")
    writer.AddShape(compound)
    writer.Write("debug.igs")
    # import time
    # time.sleep(1000)
    # input_ocx = 'tmp.3docx'
    ocxtree = ET.parse(input_ocx)  # 替换为你的文件名
    ocxxml = ocxtree.getroot()  # 获取根节点
    _expand_ocx_qnames(ocxxml)


    vessels = ocxxml.findall("ocx:Vessel", NS)
    vessel = vessels[0]

    # 容器--->坐标系
    cs = vessel.findall("ocx:CoordinateSystem", NS)[0]
    # 参考面
    frametables = cs.findall("ocx:FrameTables", NS)[0]
    xrefplanes = frametables.findall("ocx:XRefPlanes", NS)[0]
    yrefplanes = frametables.findall("ocx:YRefPlanes", NS)[0]
    zrefplanes = frametables.findall("ocx:ZRefPlanes", NS)[0]

    # 初始化空字典
    ref_dict = {}

    # 遍历 X、Y、Z 三个 RefPlanes 容器
    for container in [xrefplanes, yrefplanes, zrefplanes]:
        # 找出所有的 <ocx:RefPlane> 子节点
        for refplane in container.findall("ocx:RefPlane", NS):
            name = refplane.get('name')
            id_ = refplane.get('id')
            if name and id_:
                ref_dict[name] = id_
    
    start_id = 20000

    if not water_tank_iges_path:
        raise ValueError("缺少水舱 IGES 路径 water_tank_iges_path")
    x_list = find_overlapping_yz_plane_x_values(water_tank_iges_path)
    if not x_list:
        raise ValueError("当前方案舱室模型未识别到重叠的 YZ 水密面")

    for i, wire in enumerate(wires):
        edges_info = []
        edges_info = extract_wire_info(wire)
        # builder = BRep_Builder()
        # compound = TopoDS_Compound()
        # builder.MakeCompound(compound)
        # builder.Add(compound, wire)

        # writer = IGESControl_Writer()
        # Interface_Static.SetCVal("write.iges.unit", "MM")
        # writer.AddShape(compound)
        # writer.Write("debug.igs")
        # import time
        # time.sleep(1000)

        # panel = ET.SubElement(vessel, "ocx:Panel", 
        #                                     attrib={"id": 'nplcid'+str(start_id), 
        #                                     "name":'X'+str(int(x)),
        #                                     "ocx:functiontype": 'PlatForm',
        #                                     "ocx:tightness": 'watertight'})
        # start_id += 1
        # ET.SubElement(panel, "Description").text = "X"
        x = get_edge_end_points(edges_list[i][0])[0].X()
        water = False
        print(x,x_list,"______________________________________")
        # import time
        # time.sleep(1000)
        if contains_x_coordinate(x_list, x):
            panel = ET.SubElement(vessel, "ocx:Panel",
                                  attrib={"id": 'nplcid'+str(start_id),
                                          "name": 'X'+str(int(x)),
                                          "ocx:functiontype": 'TransverseBulkhead',
                                          "ocx:tightness": 'WaterTight'})
            start_id += 1
            ET.SubElement(panel, "Description").text = "TransverseBulkhead"
            water = True
        if water == False:
            panel = ET.SubElement(vessel, "ocx:Panel", 
                                        attrib={"id": 'nplcid'+str(start_id), 
                                        "name":'X'+str(int(x)),
                                        "ocx:functiontype": 'FrameWeb',#todo1
                                        "ocx:tightness": 'NonTight'})
            start_id += 1
            ET.SubElement(panel, "Description").text = "FrameWeb"
        # panel = ET.SubElement(vessel, "ocx:Panel", 
        #                                     attrib={"id": 'nplcid'+str(start_id), 
        #                                     "name":'X'+str(int(x)),
        #                                     "ocx:functiontype": 'FrameWeb',#todo1
        #                                     "ocx:tightness": 'watertight'})
        # start_id += 1
        # ET.SubElement(panel, "Description").text = "FrameWeb"
        
        newX = float(x) / 1000.0
        refname = 'X' + str(newX)
        if refname in ref_dict:
            Xrefid = ref_dict[refname]
        else:
            Xrefid = 'nplcid'+str(start_id)
            start_id += 1
            plane = ET.SubElement(xrefplanes, "ocx:RefPlane", 
                                attrib={"id": Xrefid, "name": refname})
            ref_dict[refname] = Xrefid
            ET.SubElement(plane, "ocx:ReferenceLocation", attrib={"numericvalue": str(newX),"unit":"Um"})
        
        # X所在无限面
        UG = ET.SubElement(panel, "ocx:UnboundedGeometry")
        ET.SubElement(UG, "ocx:GridRef", 
                        attrib={"refid": Xrefid,
                        "ocx:refType": "ocx:GridRef"
                        })
        
        # 容器--->panel--->limitedby
        limited = ET.SubElement(panel, "ocx:LimitedBy")
        outercontour = ET.SubElement(panel, "ocx:OuterContour")
        ET.SubElement(limited, "ocx:shellline", 
                    attrib={"refid": Xrefid,
                    "ocx:refType": "ocx:GridRef"
                    })
        
        FreeEdge = ET.SubElement(limited, "ocx:FreeEdgeCurve3D", 
                        attrib={"refid": 'nplcid'+str(start_id),
                        "name": "X"
                        })
        # print(newX)
        params = SectionParams(
            # TODO
            input_geometry=shape_iges_path or os.path.join('data',"shape_3.igs"),
            axis="x",
            value=x,
            ymin=0,
            ymax=None,
            zmin=None,
            zmax=z0,
            input_unit="mm",
            output_unit="Um",
            export_iges_path="section_curves.igs"
        )
        extract_section_curves(params, outercontour)
        start_id += 1
        CompositeCurve3D = ET.SubElement(FreeEdge, "ocx:CompositeCurve3D", attrib={'id': str(start_id)})
        start_id += 1

        for edge_info in edges_info:
            if edge_info['type'] == "line":
                # if edge_info['start'][1]>25.5:
                #     print(edge_info['start'],edge_info['end'])
                #     import time
                #     time.sleep(1000)
                #     print(edge_info['start'],edge_info['end'])
                # if edge_info['end'][1]>25.5:
                #     print(edge_info['start'],edge_info['end'])
                #     import time
                #     time.sleep(1000)
                #     print(edge_info['start'],edge_info['end'])
                line = ET.SubElement(CompositeCurve3D, "ocx:Line3D", attrib={"id": 'nplcid'+str(start_id)})
                start_id += 1
                expand3Dpoint(line, 'StartPoint', edge_info['start'])
                expand3Dpoint(line, 'EndPoint', edge_info['end'])

            if edge_info['type'] == "arc":
                line = ET.SubElement(CompositeCurve3D, "ocx:CircumArc3D", attrib={"id": 'nplcid'+str(start_id)})
                start_id += 1
                expand3Dpoint(line, 'StartPoint', edge_info['start'])
                expand3Dpoint(line, 'EndPoint', edge_info['end'])
                expand3Dpoint(line, 'IntermediatePoint', edge_info['mid'])
        
    # output_ocx = 'ocx_with_X_43.3docx'
    ET.register_namespace("ocx", OCX_NS)
    ET.register_namespace("xsi", XSI_NS)
    ET.indent(ocxtree, space="  ", level=0)
    ocxtree.write(output_ocx, encoding="utf-8", xml_declaration=True)

if __name__ == "__main__":

    clip_bottom(
        ["hengcangbi.igs"],
        ["hengcangbi_1.igs"],
        32050,
        [False],
        "tmp.3docx",
        "test.3docx"
    )


