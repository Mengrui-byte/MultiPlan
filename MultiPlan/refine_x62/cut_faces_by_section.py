#!/usr/bin/env python
# -*- coding: utf-8 -*-
"""
cut_faces_by_section.py

功能：用一个 IGES 定义的面（平面或曲面）切割另一个 IGES 中的 Face(s)
      可选择保留 z 值较小（下半）或较大（上半）的部分
      - 平面：自动延展为无限大
      - 曲面：直接使用，不延展
"""

import sys
import os
from OCC.Core.IGESControl import IGESControl_Reader, IGESControl_Writer
from OCC.Core.BRepPrimAPI import BRepPrimAPI_MakeHalfSpace
from OCC.Core.BRepBuilderAPI import BRepBuilderAPI_MakeFace
from OCC.Core.BRepAdaptor import BRepAdaptor_Surface
from OCC.Core.GeomAbs import GeomAbs_Plane
from OCC.Core.gp import gp_Pln, gp_Pnt, gp_Vec
from OCC.Core.TopoDS import topods, TopoDS_Compound, Edge
from OCC.Core.TopExp import TopExp_Explorer
from OCC.Core.TopAbs import TopAbs_FACE
from OCC.Core.BRep import BRep_Builder
from OCC.Core.BRepAlgoAPI import BRepAlgoAPI_Common
from nurbs_ocxv9 import extract_section_curves, SectionParams
from find_overlapping_yz_planes_grouped import (
    contains_x_coordinate,
    find_overlapping_yz_plane_x_values,
)


def read_iges(filename):
    """读取 IGES 文件，返回 TopoDS_Shape"""
    if not os.path.exists(filename):
        raise FileNotFoundError(f"文件不存在: {filename}")

    reader = IGESControl_Reader()
    status = reader.ReadFile(filename)
    
    reader.TransferRoots()
    return reader.OneShape()


def write_iges(shape, filename):
    """输出 TopoDS_Shape 到 IGES 文件"""
    writer = IGESControl_Writer()
    writer.AddShape(shape)
    writer.Write(filename)
    print(f"✅ 输出成功: {filename}")


def get_faces_from_shape(shape):
    """从 shape 中提取所有 TopoDS_Face"""
    faces = []
    exp = TopExp_Explorer(shape, TopAbs_FACE)
    while exp.More():
        face = topods.Face(exp.Current())
        faces.append(face)
        exp.Next()
    if not faces:
        print("⚠️ 警告: 输入 shape 中没有 Face")
    return faces


def is_planar_face(face, tolerance=1e-4):
    """判断 Face 是否为平面"""
    adaptor = BRepAdaptor_Surface(face, True)
    return adaptor.Surface().GetType() == GeomAbs_Plane


def make_infinite_plane_face(gp_plane, size=1e6):
    """从 gp_Pln 构造一个巨大的平面 Face"""
    make_face = BRepBuilderAPI_MakeFace(gp_plane, -size, size, -size, size)
    if not make_face.IsDone():
        raise RuntimeError("无法从平面构造 Face")
    return make_face.Face()


def create_cutting_tool_from_section_face(cutting_face, keep_upper=True):
    """
    根据切割 face 创建“半空间”工具
    - 如果是平面：延展为大平面，再构造半空间（通过方向点）
    - 如果是曲面：直接用原 face 构造半空间（通过方向点）
    返回: TopoDS_Solid（半空间）
    """
    if is_planar_face(cutting_face):
        print("🔍 检测到平面 Face，使用无限延展切割")
        adaptor = BRepAdaptor_Surface(cutting_face, True)
        gp_plane = adaptor.Plane()

        # 延展为大平面
        large_face = make_infinite_plane_face(gp_plane, size=1e6)

        # 构造方向点
        loc = gp_plane.Location()
        norm = gp_plane.Axis().Direction()
        offset = 100
        if keep_upper:
            test_point = gp_Pnt(loc.X() + norm.X() * offset,
                               loc.Y() + norm.Y() * offset,
                               loc.Z() + norm.Z() * offset)
        else:
            test_point = gp_Pnt(loc.X() - norm.X() * offset,
                               loc.Y() - norm.Y() * offset,
                               loc.Z() - norm.Z() * offset)

        half_space = BRepPrimAPI_MakeHalfSpace(large_face, test_point).Solid()
        return half_space

    else:
        print("🔍 检测到曲面 Face，使用原始曲面切割（不延展）")
        # 直接使用原曲面构造半空间
        # 需要一个方向点来决定保留哪一侧

        # 获取曲面边界框中心作为参考点
        from OCC.Core.Bnd import Bnd_Box
        from OCC.Core.BRepBndLib import brepbndlib_Add
        bbox = Bnd_Box()
        brepbndlib_Add(cutting_face, bbox)
        xmin, ymin, zmin, xmax, ymax, zmax = bbox.Get()
        center = gp_Pnt((xmin + xmax) * 0.5, (ymin + ymax) * 0.5, (zmin + zmax) * 0.5)

        # 在曲面“上方”或“下方”构造一个偏移点
        # 这里简化：沿全局 Z 方向偏移
        if keep_upper:
            test_point = gp_Pnt(center.X(), center.Y(), center.Z() + 100)
        else:
            test_point = gp_Pnt(center.X(), center.Y(), center.Z() - 100)

        # OCC 支持用任意面 + 点 构造半空间
        half_space = BRepPrimAPI_MakeHalfSpace(cutting_face, test_point).Solid()
        return half_space


def cut_shapes_by_section(input_shape, section_shape, keep_upper=False):
    """
    主切割函数
    input_shape: 被切割的 Face(s)
    section_shape: 定义切割的 Face（平面或曲面）
    keep_upper: True → 保留上半；False → 保留下半
    """
    # 提取输入 Face
    input_faces = get_faces_from_shape(input_shape)
    if not input_faces:
        raise ValueError("输入文件中没有可切割的 Face")

    # 提取切割 Face（第一个）
    section_faces = get_faces_from_shape(section_shape)
    if not section_faces:
        raise ValueError("横截面文件中没有 Face")
    cutting_face = section_faces[0]

    # 创建切割工具（半空间）
    print(f"🔧 正在准备切割工具...")
    try:
        half_space = create_cutting_tool_from_section_face(cutting_face, keep_upper=keep_upper)
    except Exception as e:
        raise RuntimeError(f"构造切割工具失败: {e}")

    # 批量切割
    builder = BRep_Builder()
    result_compound = TopoDS_Compound()
    builder.MakeCompound(result_compound)

    direction_str = "上半部分 (z 较大)" if keep_upper else "下半部分 (z 较小)"
    print(f"✂️  开始切割，保留：{direction_str}，共 {len(input_faces)} 个 Face")

    for i, face in enumerate(input_faces):
        print(f"  🔄 切割第 {i+1} 个...")
        try:
            common_op = BRepAlgoAPI_Common(face, half_space)
            common_op.SetFuzzyValue(1e-4)
            common_op.Build()
            if not common_op.IsDone():
                print(f"  ⚠️  第 {i+1} 个切割失败（布尔操作未完成）")
                continue
            piece = common_op.Shape()
            builder.Add(result_compound, piece)
        except Exception as e:
            print(f"  ⚠️  第 {i+1} 个切割失败: {e}")
            continue

    return result_compound


# def print_usage():
#     print("用法: python cut_faces_by_section.py <input.igs> <section.igs> <output.igs> [选项]")
#     print("  input.igs    : 要被切割的几何（Face(s)）")
#     print("  section.igs  : 切割工具（平面或曲面 Face）")
#     print("  output.igs   : 输出文件")
#     print("选项:")
#     print("  --lower      : 保留下半部分（z 值较小）← 默认")
#     print("  --upper      : 保留上半部分（z 值较大）")
#     print("")
#     print("示例:")
#     print("  python cut_faces_by_section.py a.igs plane.igs out.igs        # 保留下半")
#     print("  python cut_faces_by_section.py a.igs hull.igs out.igs --upper # 用船体曲面切上半")


def cut_face(input_igs, section_igs, output_igs, keep_upper = False):
    # if len(sys.argv) < 4:
    #     print_usage()
    #     sys.exit(1)

    # input_igs = sys.argv[1]
    # section_igs = sys.argv[2]
    # output_igs = sys.argv[3]

    # keep_upper = False
    # if len(sys.argv) == 5:
    #     opt = sys.argv[4]
    #     if opt == "--upper":
    #         keep_upper = True
    #     elif opt == "--lower":
    #         keep_upper = False
    #     else:
    #         print(f"❌ 未知参数: {opt}")
    #         print_usage()
    #         sys.exit(1)
    # elif len(sys.argv) > 5:
    #     print("❌ 参数过多")
    #     print_usage()
    #     sys.exit(1)

    try:
        print("🔄 读取输入...")
        input_shape = read_iges(input_igs)
        section_shape = read_iges(section_igs)

        print("🔧 执行切割...")
        result = cut_shapes_by_section(input_shape, section_shape, keep_upper=keep_upper)

        print("📤 输出...")
        write_iges(result, output_igs)

        part = "上半" if keep_upper else "下半"
        print(f"🎉 完成！已保留 {part} 部分")

    except Exception as e:
        print(f"❌ 错误: {e}")
        sys.exit(1)
    return result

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
        return None

    # 选择朝向 +Z 的边作为起点边
    start_edge = None
    for edge in connected_edges:
        start_p, end_p = get_edge_end_points(edge)
        
        # # 计算从 start_point 到边的两个端点的方向向量
        # dir_to_start = gp_Vec(start_point, start_p)
        # dir_to_end = gp_Vec(start_point, end_p)

        # # 检查是否有一个方向是 +Z
        # if (dir_to_start.Dot(gp_Vec(0, 0, 1)) > 0 and 
        #     abs(dir_to_start.X()) < tol and abs(dir_to_start.Y()) < tol) or \
        # (dir_to_end.Dot(gp_Vec(0, 0, 1)) > 0 and 
        #     abs(dir_to_end.X()) < tol and abs(dir_to_end.Y()) < tol):
            
        #     # 找到正确的边
        #     start_edge = edge
        #     # 选择正确的下一个点
        #     if dir_to_start.Dot(gp_Vec(0, 0, 1)) > 0:
        #         current_point = start_p
        #     else:
        #         current_point = end_p
        #     break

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

    if not start_edge:
        # print("!!!!!!!!!!!!!!!!!")
        return None

    # 构建轮廓链
    selected_edges = []
    for edge in connected_edges:
        if edge!=start_edge:
            p1,p2 = get_edge_end_points(edge)
            if p1.Y()<p2.Y():
                # 原方向向量
                dir_vec = gp_Vec(p1, p2)
                
                # 如果方向向量是零向量（p1 == p2），无法延伸
                if dir_vec.Magnitude() < 1e-6:
                    raise ValueError("原边长度为0，无法延伸")

                # 计算 Y 方向上的比例因子
                # 终点 Y 取该边外端点 Y（与船壳交点），原为固定 29000
                target_y = max(p1.Y(), p2.Y())
                _check_half_breadth(target_y, half_breadth, p1.X())
                dy = target_y - p1.Y()
                if abs(dir_vec.Y()) < 1e-6:
                    raise ValueError("原边方向无 Y 分量，无法延伸到 target_y")

                # 缩放因子
                scale = dy / dir_vec.Y()

                # 计算 new_p2
                new_p2 = gp_Pnt(
                    p1.X() + dir_vec.X() * scale,
                    p1.Y() + dir_vec.Y() * scale,
                    p1.Z() + dir_vec.Z() * scale
                )

                # 创建新边
                edge = BRepBuilderAPI_MakeEdge(p1, new_p2).Edge()
            else:
                # 原方向向量
                dir_vec = gp_Vec(p2, p1)
                
                # 如果方向向量是零向量（p1 == p2），无法延伸
                if dir_vec.Magnitude() < 1e-6:
                    raise ValueError("原边长度为0，无法延伸")

                # 计算 Y 方向上的比例因子
                target_y = max(p1.Y(), p2.Y())
                _check_half_breadth(target_y, half_breadth, p2.X())
                dy = target_y - p2.Y()
                if abs(dir_vec.Y()) < 1e-6:
                    raise ValueError("原边方向无 Y 分量，无法延伸到 target_y")

                # 缩放因子
                scale = dy / dir_vec.Y()

                # 计算 new_p2
                new_p1 = gp_Pnt(
                    p2.X() + dir_vec.X() * scale,
                    p2.Y() + dir_vec.Y() * scale,
                    p2.Z() + dir_vec.Z() * scale
                )

                # 创建新边
                edge = BRepBuilderAPI_MakeEdge(p2, new_p1).Edge()
        selected_edges.append(edge)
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
                # print("?????????")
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
        # 停止条件：从 current_point 到 next_point 的方向近似 -Z（夹角 < 30°）
        dir_to_next = gp_Vec(current_point, next_point)
        if dir_to_next.Magnitude() < 1e-6:
            break

        # 计算与 -Z 方向的夹角余弦
        cos_angle = dir_to_next.Dot(gp_Vec(0, 0, -1)) / dir_to_next.Magnitude()
        if cos_angle > 0.366:  # 与 -Z 夹角小于 30°
            p1,p2 = get_edge_end_points(selected_edges[-1])
            if p1.Y()<p2.Y():
                # 原方向向量
                dir_vec = gp_Vec(p1, p2)
                
                # 如果方向向量是零向量（p1 == p2），无法延伸
                if dir_vec.Magnitude() < 1e-6:
                    raise ValueError("原边长度为0，无法延伸")

                # 计算 Y 方向上的比例因子
                # 终点 Y 取该边外端点 Y（与船壳交点），原为固定 30000
                target_y = max(p1.Y(), p2.Y())
                _check_half_breadth(target_y, half_breadth, p1.X())
                dy = target_y - p1.Y()
                if abs(dir_vec.Y()) < 1e-6:
                    raise ValueError("原边方向无 Y 分量，无法延伸到 target_y")

                # 缩放因子
                scale = dy / dir_vec.Y()

                # 计算 new_p2
                new_p2 = gp_Pnt(
                    p1.X() + dir_vec.X() * scale,
                    p1.Y() + dir_vec.Y() * scale,
                    p1.Z() + dir_vec.Z() * scale
                )

                # 创建新边
                selected_edges[-1] = BRepBuilderAPI_MakeEdge(p1, new_p2).Edge()
            else:
                # 原方向向量
                dir_vec = gp_Vec(p2, p1)
                
                # 如果方向向量是零向量（p1 == p2），无法延伸
                if dir_vec.Magnitude() < 1e-6:
                    raise ValueError("原边长度为0，无法延伸")

                # 计算 Y 方向上的比例因子
                target_y = max(p1.Y(), p2.Y())
                _check_half_breadth(target_y, half_breadth, p2.X())
                dy = target_y - p2.Y()
                if abs(dir_vec.Y()) < 1e-6:
                    raise ValueError("原边方向无 Y 分量，无法延伸到 target_y")

                # 缩放因子
                scale = dy / dir_vec.Y()

                # 计算 new_p2
                new_p1 = gp_Pnt(
                    p2.X() + dir_vec.X() * scale,
                    p2.Y() + dir_vec.Y() * scale,
                    p2.Z() + dir_vec.Z() * scale
                )

                # 创建新边
                selected_edges[-1] = BRepBuilderAPI_MakeEdge(p2, new_p1).Edge()
            break
        selected_edges.append(next_edge)
        visited_edges.add(next_edge)
        current_point = next_point
        # print(current_point.X(),current_point.Y(),current_point.Z())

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
    '''print(len(edges))'''
    if not edges:
        return []

    # 2. 排序并确定是否反转
    ordered_edges = sort_edges_sequentially(edges)
    '''print("ordered", len(ordered_edges))'''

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


def cut_face_top(input_igs, clip_igs, output_igs, platform_4, cangkouwei_z, keep_upper, input_ocx, output_ocx, shape_iges_path=None, water_tank_iges_path=None, half_breadth=None):

    result = cut_face(input_igs, clip_igs, output_igs, keep_upper)

    faces = get_faces_from_compound(result)
    # print(len(faces))
    wires, edges_list = get_contours_from_faces(faces, half_breadth)
    # print(len(wires))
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
    
    start_id = 50000

    if not water_tank_iges_path:
        raise ValueError("缺少水舱 IGES 路径 water_tank_iges_path")
    x_list = find_overlapping_yz_plane_x_values(water_tank_iges_path)
    if not x_list:
        raise ValueError("当前方案舱室模型未识别到重叠的 YZ 水密面")

    for i, wire in enumerate(wires):
        edges_info = []
        edges_info = extract_wire_info(wire)
        

        # panel = ET.SubElement(vessel, "ocx:Panel", 
        #                                     attrib={"id": 'nplcid'+str(start_id), 
        #                                     "name":'PlatForm',
        #                                     "ocx:functiontype": 'PlatForm',
        #                                     "ocx:tightness": 'watertight'})
        # start_id += 1
        # ET.SubElement(panel, "Description").text = "XPlatForm"
        x = get_edge_end_points(edges_list[i][0])[0].X()
        water = False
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
        params = SectionParams(

            # TODO
            input_geometry=shape_iges_path or os.path.join('data', "shape_3.igs"),
            axis="x",
            value=x,
            ymin=0,
            ymax=None,
            zmin=platform_4,
            zmax=cangkouwei_z,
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
        
    # output_ocx = 'ocx_with_X_top.3docx'
    ET.register_namespace("ocx", OCX_NS)
    ET.register_namespace("xsi", XSI_NS)
    ET.indent(ocxtree, space="  ", level=0)
    ocxtree.write(output_ocx, encoding="utf-8", xml_declaration=True)

if __name__ == "__main__":

    pass
