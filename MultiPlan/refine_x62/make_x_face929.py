import json
from OCC.Core.IGESControl import IGESControl_Reader, IGESControl_Writer
from OCC.Core.Interface import Interface_Static
from OCC.Core.BRepAlgoAPI import BRepAlgoAPI_Section
from OCC.Core.BRep import BRep_Tool, BRep_Builder
from OCC.Core.BRepBuilderAPI import BRepBuilderAPI_MakeEdge, BRepBuilderAPI_MakeWire, BRepBuilderAPI_MakeFace
from OCC.Core.TopExp import TopExp_Explorer
from OCC.Core.TopAbs import TopAbs_EDGE, TopAbs_VERTEX
from OCC.Core.TopoDS import TopoDS_Compound, topods
from OCC.Core.gp import gp_Pln, gp_Pnt, gp_Dir
from OCC.Core.GeomAbs import GeomAbs_Line, GeomAbs_Circle
from OCC.Core.BRepAdaptor import BRepAdaptor_Curve
from find_overlapping_yz_planes_grouped import (
    contains_x_coordinate,
    find_overlapping_yz_plane_x_values,
)
import math
import os
import xml.etree.ElementTree as ET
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
# ========= 输入 =========
# shape_path = "shape.igs"
# json_path = "dk2_sections.json"
TOL = 1e-3
# out_file = "hengcangbi.igs"
# ========================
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
from make_hole import cut_faces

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

def get_edge_end_points(edge):
    """获取边的两个端点"""
    adaptor = BRepAdaptor.BRepAdaptor_Curve(edge)
    start_p = adaptor.Value(adaptor.FirstParameter())
    end_p = adaptor.Value(adaptor.LastParameter())
    return start_p, end_p
def get_edge_points(edge):
    curve, first, last = BRep_Tool.Curve(edge)
    p1 = curve.Value(first)
    p2 = curve.Value(last)
    return p1, p2
def find_start_point(edges, tol=1e-6):
    """找到 y + z 坐标和最大的点"""
    all_points = []
    for edge in edges:
        start, end = get_edge_end_points(edge)
        all_points.extend([start, end])
    
    if not all_points:
        return None

    # 找到 y + z 和最大的点
    max_point = max(all_points, key=lambda p: p.Y() + p.Z())

    return max_point
def get_stair_contour_wire(face, tol=1e-4):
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
    # print("!!!!!!!!!!!!!!!!!")

    if not edges:
        return None

    # 找到起点（y最大且z最大）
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
    #　print(len(connected_edges))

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

        # 检查是否有一个方向是 -Z
        if dir_to_start!=None:
            if (dir_to_start.Dot(gp_Vec(0, 0, 1)) < 0 and 
                abs(dir_to_start.X()) < tol and abs(dir_to_start.Y()) < tol):
                # 找到正确的边
                start_edge = edge
                current_point = start_p
                break
        if dir_to_end!=None:
            if (dir_to_end.Dot(gp_Vec(0, 0, 1)) < 0 and 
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
        # dir_to_next = gp_Vec(current_point, next_point)
        # if dir_to_next.Magnitude() < 1e-6:
        #     break

        # # 计算与 -Z 方向的夹角余弦
        # cos_angle = dir_to_next.Dot(gp_Vec(0, 0, -1)) / dir_to_next.Magnitude()
        # if cos_angle > 0.366:  # 与 -Z 夹角小于一定角度,同时自动延申最后一条符合条件的edge便于建模
        #     p1,p2 = get_edge_points(selected_edges[-1])
        #     new_end = gp_Pnt(p1.X(),25500,p1.Z())
        #     if p1.Y()>p2.Y():
        #         new_edge = BRepBuilderAPI_MakeEdge(p2, new_end).Edge()
        #         selected_edges[-1]=new_edge
        #     else:
        #         new_edge = BRepBuilderAPI_MakeEdge(p1, new_end).Edge()
        #         selected_edges[-1]=new_edge
        #     break
        selected_edges.append(next_edge)
        visited_edges.add(next_edge)
        current_point = next_point

    # 构建 Wire
    # p1,p2 = get_edge_end_points(selected_edges[-1])
    # print(p1.Z(),p2.Z())
    del selected_edges[-1]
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

def get_contours_from_face(face):

    wire, selected_edges = get_stair_contour_wire(face)
       
    return wire, selected_edges

def read_iges_shape(path):
    reader = IGESControl_Reader()
    status = reader.ReadFile(path)
    if status != 1:
        raise RuntimeError(f"IGES read failed, status={status}")
    reader.TransferRoots()
    return reader.OneShape()

def write_iges(shape, out_path):
    writer = IGESControl_Writer()
    Interface_Static.SetCVal("write.iges.unit", "MM")
    writer.AddShape(shape)
    writer.Write(out_path)

def section_shape_by_x(shape, x):
    plane = gp_Pln(gp_Pnt(x,0,0), gp_Dir(1,0,0))
    section = BRepAlgoAPI_Section(shape, plane, False)
    section.ComputePCurveOn1(True)
    section.Approximation(False)
    section.Build()
    if not section.IsDone():
        raise RuntimeError("BRepAlgoAPI_Section failed.")
    return section.Shape()

def edge_endpoints(edge):
    exp_v = TopExp_Explorer(edge, TopAbs_VERTEX)
    vertices = []
    while exp_v.More():
        v = exp_v.Current()
        p = BRep_Tool.Pnt(v)
        vertices.append(p)
        exp_v.Next()
    return vertices[0], vertices[1]

def dist(p1, p2):
    return math.sqrt((p1.Y()-p2.Y())**2 + (p1.Z()-p2.Z())**2)

def unify_edge_endpoints(edges, tol=TOL):
    points = []
    new_edges = []
    for e in edges:
        p1, p2 = edge_endpoints(e)
        def snap(p):
            for q in points:
                if p.Distance(q) < tol:
                    return gp_Pnt(q.X(), q.Y(), q.Z())
            points.append(p)
            return p
        sp1 = snap(p1)
        sp2 = snap(p2)
        if sp1.Distance(sp2) > tol:
            new_edges.append(BRepBuilderAPI_MakeEdge(sp1, sp2).Edge())
    return new_edges

def find_open_endpoints(edges, tol=TOL):
    vertices = []
    for e in edges:
        p1, p2 = edge_endpoints(e)
        vertices.append(p1)
        vertices.append(p2)
    unique_pts = []
    counts = []
    for p in vertices:
        found = False
        for i, up in enumerate(unique_pts):
            if p.Distance(up) < tol:
                counts[i] += 1
                found = True
                break
        if not found:
            unique_pts.append(p)
            counts.append(1)
    open_pts = [pt for pt, c in zip(unique_pts, counts) if c == 1]
    return open_pts

def sort_edges_geometric(edges, tol=TOL):
    remaining = edges[:]
    sorted_edges = []
    current = remaining.pop(0)
    sorted_edges.append(current)
    _, current_end = edge_endpoints(current)
    while remaining:
        found = False
        for i, e in enumerate(remaining):
            p1, p2 = edge_endpoints(e)
            if dist(current_end, p1) < tol:
                sorted_edges.append(e)
                current_end = p2
                remaining.pop(i)
                found = True
                break
            elif dist(current_end, p2) < tol:
                reversed_edge = BRepBuilderAPI_MakeEdge(p2, p1).Edge()
                sorted_edges.append(reversed_edge)
                current_end = p1
                remaining.pop(i)
                found = True
                break
        if not found:
            raise RuntimeError("Edges cannot form a single closed loop.")
    first_start, _ = edge_endpoints(sorted_edges[0])
    if dist(current_end, first_start) > tol:
        raise RuntimeError("Loop not closed after sorting.")
    return sorted_edges

def edge_length(edge):
    p1, p2 = edge_endpoints(edge)
    return dist(p1, p2)

def find_longest_open_chain_dfs(edges, tol=TOL):
    """
    使用 DFS 从度为 1 的顶点出发，找最长的开放路径
    返回: [edge_occ, ...]（已按顺序排列，含自动反向）
    """
    from collections import defaultdict

    # 构建顶点连接图
    vertex_map = {}  # (y,z) -> gp_Pnt（代表同一空间点）
    graph = defaultdict(list)  # p -> [(edge_idx, other_p, is_reversed), ...]

    def snap_vertex(p):
        for existing_p in vertex_map.values():
            if p.Distance(existing_p) < tol:
                return existing_p
        key = (round(p.Y(), 6), round(p.Z(), 6))
        vertex_map[key] = p
        return p

    # 构建图
    for idx, e in enumerate(edges):
        p1, p2 = edge_endpoints(e)
        v1 = snap_vertex(p1)
        v2 = snap_vertex(p2)
        graph[v1].append((idx, v2, False))  # 正向
        graph[v2].append((idx, v1, True))   # 反向

    # 计算每个顶点的度
    def vertex_degree(v):
        return len(graph[v])

    # 找所有度为 1 的端点
    endpoints = [v for v in graph.keys() if vertex_degree(v) == 1]
    if not endpoints:
        return None  # 无开放链，返回 None，交由闭合链处理

    best_chain = []
    best_length = 0

    for start in endpoints:
        visited_edges = set()
        path = []  # [(edge_occ, reversed), ...]

        def dfs(current):
            nonlocal best_chain, best_length, path

            neighbors = graph[current]
            found = False
            for e_idx, nxt, reversed in neighbors:
                if e_idx in visited_edges:
                    continue
                visited_edges.add(e_idx)
                path.append((edges[e_idx], reversed))
                dfs(nxt)
                path.pop()
                visited_edges.remove(e_idx)
                found = True

            # 无邻居 → 路径结束，检查是否更长
            if not found:
                total_len = sum(edge_length(e) for e, _ in path)
                if total_len > best_length:
                    best_length = total_len
                    best_chain = [(e, rev) for e, rev in path]

        dfs(start)

    # 转换为有序边列表（已反向处理）
    result_edges = []
    for e_occ, reversed in best_chain:
        if reversed:
            p1, p2 = edge_endpoints(e_occ)
            e_occ = BRepBuilderAPI_MakeEdge(p2, p1).Edge()
        result_edges.append(e_occ)
    return result_edges

def build_longest_face_from_edges(edges, tol=TOL):
    print("Unifying edge endpoints...")
    edges = unify_edge_endpoints(edges)
    print(f"Edges after unify: {len(edges)}")

    # === 优先：尝试找最长开放路径（从度为1的点）===
    open_chain = find_longest_open_chain_dfs(edges, tol)
    if open_chain and len(open_chain) > 0:
        print(f"✅ 提取到最长开放链，包含 {len(open_chain)} 条边")
        chain = []
        for i in range(len(open_chain)):
            chain.append(open_chain[i])

    else:
        # === 否则：尝试闭合链（原逻辑）===
        print("🟡 无开放链，尝试闭合链...")
        chains = []
        visited = set()
        for i, e in enumerate(edges):
            if i in visited:
                continue
            chain = [e]
            visited.add(i)
            _, current_end = edge_endpoints(e)
            extended = True
            while extended:
                extended = False
                for j, ej in enumerate(edges):
                    if j in visited:
                        continue
                    p1, p2 = edge_endpoints(ej)
                    if dist(current_end, p1) < tol:
                        chain.append(ej)
                        current_end = p2
                        visited.add(j)
                        extended = True
                        break
                    elif dist(current_end, p2) < tol:
                        chain.append(BRepBuilderAPI_MakeEdge(p2, p1).Edge())
                        current_end = p1
                        visited.add(j)
                        extended = True
                        break
            chains.append(chain)

        if not chains:
            raise RuntimeError("No chains found.")
        chain = max(chains, key=lambda ch: sum(edge_length(e) for e in ch))
        print(f"✅ 提取到最长闭合链，包含 {len(chain)} 条边")

    # === 闭合路径 ===
    first_start, _ = edge_endpoints(chain[0])
    _, last_end = edge_endpoints(chain[-1])
    if dist(first_start, last_end) > tol:
        closing_edge = BRepBuilderAPI_MakeEdge(last_end, first_start).Edge()
        chain.append(closing_edge)
        print(f"🔗 添加闭合边: {last_end} → {first_start}")

    # === 构建 Wire ===
    ordered_edges = chain  # 已有序
    wire_builder = BRepBuilderAPI_MakeWire()
    for e in ordered_edges:
        wire_builder.Add(e)
    if not wire_builder.IsDone():
        raise RuntimeError("Wire build failed.")
    wire = wire_builder.Wire()
    face_builder = BRepBuilderAPI_MakeFace(wire)
    if not face_builder.IsDone():
        raise RuntimeError("Face build failed.")
    # 开链信息作为wire输出
    ordered_edges = open_chain  # 已有序
    print(len(chain),len(open_chain))
    wire_builder_1 = BRepBuilderAPI_MakeWire()
    for e in ordered_edges:
        wire_builder_1.Add(e)
    if not wire_builder_1.IsDone():
        raise RuntimeError("Wire build failed.")
    wire_1 = wire_builder_1.Wire()
    return face_builder.Face(), wire_1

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
        print("##############################")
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

def make_hengcangbi(shape_path, json_path, out_file, out_file_2, ocx_in, ocx_out, cangkouwei_z, platform_4, z_panel_list, y_panel_list, water_tank_iges_path=None):
    print("Reading IGES shape...")
    shape = read_iges_shape(shape_path)

    with open(json_path, "r") as f:
        data = json.load(f)

    # ocx写入
    ocxtree = ET.parse(ocx_in)  # 替换为你的文件名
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
    
    start_id = 60000
    Zrefid = 'nplcid'+str(start_id)
    start_id += 1
    z_name = 'Z'+str(cangkouwei_z/1000)
    plane = ET.SubElement(zrefplanes, "ocx:RefPlane", 
                        attrib={"id": Zrefid, "name": z_name})
    ref_dict[z_name] = Zrefid
    ET.SubElement(plane, "ocx:ReferenceLocation", attrib={"numericvalue": str(cangkouwei_z/1000),"unit":"Um"})


    # 用 compound 收集所有 face
    builder = BRep_Builder()
    all_faces = TopoDS_Compound()
    builder.MakeCompound(all_faces)
    builder_1 = BRep_Builder()
    all_faces_1 = TopoDS_Compound()
    builder_1.MakeCompound(all_faces_1)

    if not water_tank_iges_path:
        raise ValueError("缺少水舱 IGES 路径 water_tank_iges_path")
    x_list = find_overlapping_yz_plane_x_values(water_tank_iges_path)
    if not x_list:
        raise ValueError(
            "当前方案舱室模型未识别到重叠的 YZ 水密面，无法生成水密横舱壁"
        )

    for group in data:
        yz_x_list = group.get("yz_x", [])
        for index, x_val in enumerate(yz_x_list):
            print(f"\nProcessing X = {x_val} ...")
            section_shape = section_shape_by_x(shape, x_val)
            edges = []
            exp = TopExp_Explorer(section_shape, TopAbs_EDGE)
            while exp.More():
                edges.append(exp.Current())   # 到此为止为截取edge代码
                exp.Next()
            if not edges:
                print(f"Warning: no edges found at X = {x_val}")
                continue

            try:
                # if x_val != 90300:
                face, wire = build_longest_face_from_edges(edges)
                if index%2 == 0:
                    builder.Add(all_faces, face)
                    print(f"Face at X={x_val} added to compound.")
            except Exception as e:
                print(f"Error at X = {x_val}: {e}")

            print (x_list)
            # import time 
            # time.sleep(1000)
            water = contains_x_coordinate(x_list, x_val)
            if water:
                panel = ET.SubElement(vessel, "ocx:Panel",
                                      attrib={"id": 'nplcid'+str(start_id),
                                              "name": 'X'+str(int(x_val)),
                                              "ocx:functiontype": 'WaterTightTBhd',
                                              "ocx:tightness": 'WaterTight'})
                start_id += 1
                ET.SubElement(panel, "Description").text = "WaterTightTBhd"
            else:
                panel = ET.SubElement(vessel, "ocx:Panel", 
                                            attrib={"id": 'nplcid'+str(start_id), 
                                            "name":'X'+str(int(x_val)),
                                            "ocx:functiontype": 'FrameWeb',#todo1
                                            "ocx:tightness": 'NonTight'})
                start_id += 1
                ET.SubElement(panel, "Description").text = "FrameWeb"
            newx = float(x_val) / 1000.0
            refname = 'X' + str(newx)
            if refname in ref_dict:
                Xrefid = ref_dict[refname]
            else:
                Xrefid = 'nplcid'+str(start_id)
                start_id += 1
                plane = ET.SubElement(xrefplanes, "ocx:RefPlane", 
                                    attrib={"id": Xrefid, "name": refname})
                ref_dict[refname] = Xrefid
                ET.SubElement(plane, "ocx:ReferenceLocation", attrib={"numericvalue": str(newx),"unit":"Um"})

            # X所在无限面
            UG = ET.SubElement(panel, "ocx:UnboundedGeometry")
            ET.SubElement(UG, "ocx:GridRef", 
                            attrib={"refid": Xrefid,
                            "ocx:refType": "ocx:GridRef"
                            })
            
            # 容器--->panel--->limitedby
            # 2026-11-16：LimitedBy 仅保留 FreeEdgeCurve3D，不再额外挂边界 GridRef。
            # 2026-11-25：一块舱壁的所有边界线合并进唯一的 FreeEdgeCurve3D，
            # 写法对齐 ocx_with_X_bottom.3docx（一个 FreeEdge + 一个 CompositeCurve3D）。
            # 注意：这里不写 shellline —— shellline 表示板与船壳相交的那段边界，
            # 只有 top/bottom 这类贴船壳的板才有（ocx_with_X_top/bottom、
            # neidiban、ocx_with_Z 是 1 Panel:1 shellline）；横舱壁边界全部是
            # 由平面线连成的正交轮廓，不含船壳曲面段，因此不写 shellline。
            # 边界参考面仍会按需创建，供 ref_dict 复用。
            LimitedBy = ET.SubElement(panel, "ocx:LimitedBy")
            ET.SubElement(LimitedBy, "ocx:GridRef", 
                        attrib={"refid": Zrefid,
                        "ocx:refType": "ocx:GridRef"
                        })
            # print(x_list)
            # import time 
            # time.sleep(1000)
            # x_list = [92250, 104850, 106800, 121350, 133950, 135900, 150450, 163050, 165000, 179550, 192150, 194100, 208650, 221250, 223600, 238300, 249450, 262050, 264000, 278550, 291150, 293100,307650, 320250,322200]
            if water:
                # 水密横舱壁保留原始截面轮廓。
                builder_1.Add(all_faces_1, face)
            else:
                result = keep_z_ge_z0(face, platform_4)
                result = cut_faces(result, x_list, platform_4, z_panel_list[-2], -y_panel_list[-3], y_panel_list[-3])
                wire, edges = get_contours_from_face(result)
                print(x_val, len(edges))
                builder_1.Add(all_faces_1, result)
                # builder_1.Add(all_faces_1, face)
            edges_info = extract_wire_info(wire)
            print(len(edges_info))
            print(x_val)
            # 2026-11-25：同一块横舱壁的所有边界线合并到 LimitedBy 下唯一的
            # 一个 FreeEdgeCurve3D 里（一个 CompositeCurve3D 下依次放这些线），
            # 与 ocx_with_X_bottom.3docx 的写法保持一致。原先每条边各起一个
            # FreeEdgeCurve3D。
            if edges_info:
                FreeEdge = ET.SubElement(
                    LimitedBy,
                    "ocx:FreeEdgeCurve3D",
                    attrib={
                        "refid": 'nplcid' + str(start_id),
                        "name": "X",
                    },
                )
                start_id += 1
                CompositeCurve3D = ET.SubElement(
                    FreeEdge,
                    "ocx:CompositeCurve3D",
                    attrib={"id": str(start_id)},
                )
                start_id += 1

                for edge_info in edges_info:
                    if edge_info['type'] == "line":
                        line = ET.SubElement(
                            CompositeCurve3D,
                            "ocx:Line3D",
                            attrib={"id": 'nplcid' + str(start_id)},
                        )
                        start_id += 1
                        expand3Dpoint(line, 'StartPoint', edge_info['start'])
                        expand3Dpoint(line, 'EndPoint', edge_info['end'])

                    if edge_info['type'] == "arc":
                        line = ET.SubElement(
                            CompositeCurve3D,
                            "ocx:CircumArc3D",
                            attrib={"id": 'nplcid' + str(start_id)},
                        )
                        start_id += 1
                        expand3Dpoint(line, 'StartPoint', edge_info['start'])
                        expand3Dpoint(line, 'EndPoint', edge_info['end'])
                        expand3Dpoint(line, 'IntermediatePoint', edge_info['mid'])


    # 写入单个 IGES 文件
    write_iges(all_faces_1, out_file)
    write_iges(all_faces, out_file_2)
    print("\nAll faces written to", out_file)

    ET.register_namespace("ocx", OCX_NS)
    ET.register_namespace("xsi", XSI_NS)
    ET.indent(ocxtree, space="  ", level=0)
    ocxtree.write(ocx_out, encoding="utf-8", xml_declaration=True)



if __name__ == "__main__":
    make_hengcangbi(
        "7_mirror_bottom.igs",
        "dk2_sections.json",
        "hengcangbi.igs",
        "tmp.3docx",
        "ocx_with_X.3docx"
    )
    pass
