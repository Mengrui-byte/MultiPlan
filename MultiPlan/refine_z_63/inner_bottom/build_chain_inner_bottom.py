from OCC.Core.gp import gp_Pnt, gp_Vec
from OCC.Core.BRepBuilderAPI import (
    BRepBuilderAPI_MakeEdge,
    BRepBuilderAPI_MakeWire
)

from OCC.Core.TopExp import topexp
from OCC.Core.TopoDS import topods
from OCC.Core.BRep import BRep_Tool
from OCC.Core.TopExp import TopExp_Explorer 
from OCC.Core.TopAbs import TopAbs_FACE, TopAbs_EDGE, TopAbs_VERTEX
from OCC.Core.IGESControl import IGESControl_Writer
from OCC.Core.Interface import Interface_Static
from inner_bottom_edge_copy import generate_and_export, generate_inner_bottom_edge
from OCC.Display.SimpleGui import init_display
from collections import defaultdict
import os
import math
import xml.etree.ElementTree as ET
from OCC.Core.GeomAbs import GeomAbs_Line, GeomAbs_Circle
from OCC.Core.BRepAdaptor import BRepAdaptor_Curve
OCX_NS = "http://data.dnvgl.com/Schemas/ocxXMLSchema"
XSI_NS = "http://www.w3.org/2001/XMLSchema-instance"
ET.register_namespace('ocx', OCX_NS)
ET.register_namespace("xsi", XSI_NS)
NS = {"ocx": OCX_NS, "xsi": XSI_NS}


# =========================================================
# 参数
# =========================================================

TOL = 1e-7


# =========================================================
# 基础函数
# =========================================================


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
        start_param, end_param = end_param, start_param

    start_pnt = curve.Value(start_param)
    end_pnt = curve.Value(end_param)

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

    # data = []
    # for edge, reverse in ordered:
    #     p1, p2 = get_edge_points(edge)
    #     edge_info = {
    #         "p1": {
    #             "x": p1.X(),
    #             "y": p1.Y(),
    #             "z": p1.Z()
    #         },
    #         "p2": {
    #             "x": p2.X(),
    #             "y": p2.Y(),
    #             "z": p2.Z()
    #         },
    #         "reverse": reverse
    #     }
    #     data.append(edge_info)

    # # 写入JSON文件
    # with open("info.json", 'a', encoding='utf-8') as f:
    #     json.dump(data, f, indent=4, ensure_ascii=False)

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

    if not edges:
        return []

    # 2. 排序并确定是否反转
    ordered_edges = sort_edges_sequentially(edges)
    '''print("ordered", len(ordered_edges))'''

    # 3. 提取信息
    edges_info = []
    for edge,_ in ordered_edges:
        info = extract_edge_info(edge, reverse=False)
        edges_info.append(info)

    return edges_info

def extract_edges_info(edges):
    """
    从 wire 提取有序、连续的边信息
    """
    # 1. 提取所有 edge

    # 2. 排序并确定是否反转
    ordered_edges = sort_edges_sequentially(edges)
    '''print("ordered", len(ordered_edges))'''

    # 3. 提取信息
    edges_info = []
    for edge,reverse in ordered_edges:
        info = extract_edge_info(edge, reverse)
        edges_info.append(info)

    return edges_info
    
def expand3Dpoint(line, name, point, att=None):
    if att == None:
        node = ET.SubElement(line, 'ocx:'+ name)
    else:
        node = ET.SubElement(line, 'ocx:'+ name, attrib=att)

    ET.SubElement(node, "ocx:X", attrib={"numericvalue": str(point[0]), "unit":"Um"})
    ET.SubElement(node, "ocx:Y", attrib={"numericvalue": str(point[1]), "unit":"Um"})
    ET.SubElement(node, "ocx:Z", attrib={"numericvalue": str(point[2]), "unit":"Um"})

def make_edge(p1, p2):

    if p1.Distance(p2) < TOL:
        return None

    builder = BRepBuilderAPI_MakeEdge(p1, p2)

    if not builder.IsDone():
        return None

    return builder.Edge()


def get_edge_points(edge):

    v1 = topods.Vertex(
        topexp.FirstVertex(edge)
    )

    v2 = topods.Vertex(
        topexp.LastVertex(edge)
    )

    p1 = BRep_Tool.Pnt(v1)
    p2 = BRep_Tool.Pnt(v2)

    return p1, p2


def print_edge(edge, name="edge"):

    if edge is None:
        print(name, "None")
        return

    p1, p2 = get_edge_points(edge)

    print(
        f"{name}: "
        f"({p1.X():.2f}, {p1.Y():.2f})"
        f" -> "
        f"({p2.X():.2f}, {p2.Y():.2f})"
    )


def points_equal(p1, p2):
    return p1.Distance(p2) < TOL


def edge_direction(edge):

    p1, p2 = get_edge_points(edge)

    vec = gp_Vec(p1, p2)

    if vec.Magnitude() < TOL:
        return None

    vec.Normalize()

    return vec


def are_parallel(edge1, edge2):

    v1 = edge_direction(edge1)
    v2 = edge_direction(edge2)

    if v1 is None or v2 is None:
        return False

    angle = v1.Angle(v2)

    return (
        abs(angle) < 1e-6
        or abs(angle - math.pi) < 1e-6
    )


def are_collinear(edge1, edge2):

    if not are_parallel(edge1, edge2):
        return False

    p1, p2 = get_edge_points(edge1)
    q1, _ = get_edge_points(edge2)

    v = gp_Vec(p1, p2)
    w = gp_Vec(p1, q1)

    cross = v.Crossed(w)

    return cross.Magnitude() < 1e-6


def line_intersection(edge1, edge2):

    p1, p2 = get_edge_points(edge1)
    q1, q2 = get_edge_points(edge2)

    x1, y1 = p1.X(), p1.Y()
    x2, y2 = p2.X(), p2.Y()

    x3, y3 = q1.X(), q1.Y()
    x4, y4 = q2.X(), q2.Y()

    denom = (
        (x1 - x2) * (y3 - y4)
        - (y1 - y2) * (x3 - x4)
    )

    if abs(denom) < 1e-10:
        return None

    px = (
        (x1 * y2 - y1 * x2) * (x3 - x4)
        - (x1 - x2) * (x3 * y4 - y3 * x4)
    ) / denom

    py = (
        (x1 * y2 - y1 * x2) * (y3 - y4)
        - (y1 - y2) * (x3 * y4 - y3 * x4)
    ) / denom

    return gp_Pnt(px, py, p1.Z())


# =========================================================
# 最近端点搜索
# =========================================================

def nearest_endpoint(curr_tail, edges, used_idx):

    best_idx = None
    best_edge = None
    best_pt = None
    best_other = None

    best_dist = 1e100

    for idx, e in enumerate(edges):

        if idx in used_idx:
            continue

        p1, p2 = get_edge_points(e)

        d1 = curr_tail.Distance(p1)
        d2 = curr_tail.Distance(p2)

        if d1 < best_dist:

            best_dist = d1

            best_idx = idx
            best_edge = e

            best_pt = p1
            best_other = p2

        if d2 < best_dist:

            best_dist = d2

            best_idx = idx
            best_edge = e

            best_pt = p2
            best_other = p1

    return (
        best_idx,
        best_edge,
        best_pt,
        best_other
    )


# =========================================================
# 主算法
# =========================================================

def build_chain_wire(data_root, edges, edge_source_map, x0, y0, output_ocx, start, end):

    # edges = list(edges)

    # for e in edges:
    #     print(edge_source_map[e])
    print(len(edge_source_map))
    # print("!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!")

    # -----------------------------------------------------
    # 找 xmin edge
    # -----------------------------------------------------

    xmin = 1e100

    start_idx = None
    start_edge = None

    start_point = None
    other_point = None

    for idx, e in enumerate(edges):

        p1, p2 = get_edge_points(e)

        if p1.X() < xmin:

            xmin = p1.X()

            start_idx = idx
            start_edge = e

            start_point = p1
            other_point = p2

        if p2.X() < xmin:

            xmin = p2.X()

            start_idx = idx
            start_edge = e

            start_point = p2
            other_point = p1

    print("\n========== 起始edge ==========")

    # print_edge(start_edge)

    # -----------------------------------------------------
    # x0 修正
    # -----------------------------------------------------

    if xmin > x0:

        new_start = gp_Pnt(
            x0,
            start_point.Y(),
            start_point.Z()
        )

        new_edge = make_edge(
            new_start,
            other_point
        )

        if new_edge is not None:
            edge_source_map[new_edge] = edge_source_map[start_edge]
            edges[start_idx] = new_edge
            start_edge = new_edge
        # print("!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!")

    # -----------------------------------------------------
    # chain
    # -----------------------------------------------------

    chain = []

    used_idx = set()

    chain.append(start_edge)

    used_idx.add(start_idx)

    curr_idx = start_idx
    curr_edge = start_edge

    MAX_ITER = 1000

    for _ in range(MAX_ITER):

        cp1, cp2 = get_edge_points(curr_edge)

        curr_tail = cp2

        found = False
        # print(curr_tail.X(),curr_tail.Y())
        

        # -------------------------------------------------
        # 直接连接
        # -------------------------------------------------

        for idx, e in enumerate(edges):

            if idx in used_idx:
                continue

            q1, q2 = get_edge_points(e)

            # 正向
            if points_equal(curr_tail, q1):
                # print(curr_tail.X(),curr_tail.Y())
                # import time
                # time.sleep(1000)
                chain.append(e)

                used_idx.add(idx)

                curr_idx = idx
                curr_edge = e

                found = True

                break

            # 反向(不存在的情況)
            elif points_equal(curr_tail, q2):
                # print(curr_tail.X(),curr_tail.Y())
                # print("反向")
                # import time
                # time.sleep(1000)
                # new_e = make_edge(q2, q1)
                print("####################")
                new_e = e.Reversed()

                if new_e is None:
                    continue

                edges[idx] = new_e

                chain.append(new_e)

                used_idx.add(idx)

                curr_idx = idx
                curr_edge = new_e

                found = True

                break

        if found:
            continue

        # -------------------------------------------------
        # 最近edge
        # -------------------------------------------------

        (
            near_idx,
            near_edge,
            near_pt,
            near_other
        ) = nearest_endpoint(
            curr_tail,
            edges,
            used_idx
        )

        if near_edge is None:
            break

        # -------------------------------------------------
        # CASE1 共线
        # -------------------------------------------------

        if are_collinear(curr_edge, near_edge):

            new_curr = make_edge(cp1, near_pt)

            edge_source_map[new_curr] = edge_source_map[curr_edge]
            # edge_source_map[new_curr]["x1"] = 

            if new_curr is not None:

                edges[curr_idx] = new_curr

                chain[-1] = new_curr

                curr_edge = new_curr

            chain.append(near_edge)

            used_idx.add(near_idx)

            curr_idx = near_idx
            curr_edge = near_edge

            continue

        # -------------------------------------------------
        # CASE2 平行不共线
        # -------------------------------------------------

        elif are_parallel(curr_edge, near_edge):

            bridge = make_edge(
                curr_tail,
                near_pt
            )

            if bridge is not None:
                chain.append(bridge)

            chain.append(near_edge)

            used_idx.add(near_idx)

            curr_idx = near_idx
            curr_edge = near_edge

            continue

        # -------------------------------------------------
        # CASE3 不平行
        # -------------------------------------------------

        else:

            inter = line_intersection(
                curr_edge,
                near_edge
            )

            if inter is None:
                break

            if points_equal(cp1, inter):
                used_idx.add(near_idx)
                continue

            # 当前edge

            new_curr = make_edge(
                cp1,
                inter
            )
            
            if new_curr is not None:

                edge_source_map[new_curr] = edge_source_map[curr_edge]

                edges[curr_idx] = new_curr

                chain[-1] = new_curr

                curr_edge = new_curr

            # near edge

            np1, np2 = get_edge_points(near_edge)

            if near_pt.Distance(np1) < near_pt.Distance(np2):

                new_near = make_edge(
                    inter,
                    np2
                )

            else:

                new_near = make_edge(
                    inter,
                    np1
                )

            if new_near is not None:

                edge_source_map[new_near] = edge_source_map[near_edge]

                edges[near_idx] = new_near

                chain.append(new_near)

                curr_edge = new_near

            used_idx.add(near_idx)

            curr_idx = near_idx

    # -----------------------------------------------------
    # y0 修正
    # -----------------------------------------------------

    last_edge = chain[-1]

    lp1, lp2 = get_edge_points(last_edge)

    if lp2.Y() < y0:

        new_end = gp_Pnt(
            lp2.X(),
            y0,
            lp2.Z()
        )

        new_last = make_edge(
            lp1,
            new_end
        )

        if new_last is not None:
            edge_source_map[new_last] = edge_source_map[last_edge]
            chain[-1] = new_last
            
            # print("!!!!!!!!!!!!!!!!!!!!")

    # =====================================================
    # 构建 OCC Wire
    # =====================================================

    wire_builder = BRepBuilderAPI_MakeWire()
    count =0
    for e in chain:
        if e in edge_source_map:
            # print("!!!!!!!!!!!!!!!!!!!")
            count+=1
        if e is not None:
            wire_builder.Add(e)
    print(count)
    if not wire_builder.IsDone():
        raise RuntimeError("Wire build failed")

    wire = wire_builder.Wire()
    # print("!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!")


    # ==========================================

    ocxtree = ET.parse(os.path.join(data_root,"neidiban.3docx"))  # 替换为你的文件名
    ocxxml = ocxtree.getroot()  # 获取根节点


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
    
    start_id = 80000

    # # 构建统一参考面
    # newY = 0 / 1000.0
    # refname = 'Y' + str(newY)
    # if refname in ref_dict:
    #     Yrefid = ref_dict[refname]
    # else:
    #     Yrefid = 'nplcid'+str(start_id)
    #     start_id += 1
    #     plane = ET.SubElement(yrefplanes, "ocx:RefPlane", 
    #                         attrib={"id": Yrefid, "name": refname})
    #     ref_dict[refname] = Yrefid
    #     ET.SubElement(plane, "ocx:ReferenceLocation", attrib={"numericvalue": str(newY),"unit":"Um"})
    
    # newX = 0 / 1000.0
    # refname = 'X' + str(newX)
    # if refname in ref_dict:
    #     Xrefid = ref_dict[refname]
    # else:
    #     Xrefid = 'nplcid'+str(start_id)
    #     start_id += 1
    #     plane = ET.SubElement(xrefplanes, "ocx:RefPlane", 
    #                         attrib={"id": Xrefid, "name": refname})
    #     ref_dict[refname] = Xrefid
    #     ET.SubElement(plane, "ocx:ReferenceLocation", attrib={"numericvalue": str(newX),"unit":"Um"})

    # # z1,z2 = get_edge_points(chain[0])
    # # z = min(z1.Z(),z2.Z())
    # #     # print(z1.Z(),z2.Z())

    # # x1, x2 = get_edge_points(chain[0])
    # # x3, x4 = get_edge_points(chain[-1])
    # # x_min = min(x1.X(),x2.X(),x3.X(),x4.X())
    # # x_max = max(x1.X(),x2.X(),x3.X(),x4.X())
    # z = 2300
    # x_min = 77700
    # x_max = 334800
    # # print(x_min,x_max)


    # panel = ET.SubElement(vessel, "ocx:Panel", 
    #                                 attrib={"id": 'nplcid'+str(start_id), 
    #                                 "name":'Z'+str(2300),
    #                                 "ocx:functiontype": 'PlatForm',
    #                                 "ocx:tightness": 'watertight'})
    # start_id += 1
    # ET.SubElement(panel, "Description").text = "Z"
    # newZ = float(z) / 1000.0
    # refname = 'Z' + str(newZ)
    # if refname in ref_dict:
    #     Zrefid = ref_dict[refname]
    # else:
    #     Zrefid = 'nplcid'+str(start_id)
    #     start_id += 1
    #     plane = ET.SubElement(zrefplanes, "ocx:RefPlane", 
    #                         attrib={"id": Zrefid, "name": refname})
    #     ref_dict[refname] = Zrefid
    #     ET.SubElement(plane, "ocx:ReferenceLocation", attrib={"numericvalue": str(newZ),"unit":"Um"})
    
    # newY = float(0) / 1000.0
    # refname = 'Y' + str(newY)
    # if refname in ref_dict:
    #     Yrefid = ref_dict[refname]
    # else:
    #     Yrefid = 'nplcid'+str(start_id)
    #     start_id += 1
    #     plane = ET.SubElement(zrefplanes, "ocx:RefPlane", 
    #                         attrib={"id": Yrefid, "name": refname})
    #     ref_dict[refname] = Yrefid
    #     ET.SubElement(plane, "ocx:ReferenceLocation", attrib={"numericvalue": str(newY),"unit":"Um"})
    
    # newX1 = float(x_min) / 1000.0
    # refname = 'X' + str(newX1)
    # if refname in ref_dict:
    #     X1refid = ref_dict[refname]
    # else:
    #     X1refid = 'nplcid'+str(start_id)
    #     start_id += 1
    #     plane = ET.SubElement(xrefplanes, "ocx:RefPlane", 
    #                         attrib={"id": X1refid, "name": refname})
    #     ref_dict[refname] = X1refid
    #     ET.SubElement(plane, "ocx:ReferenceLocation", attrib={"numericvalue": str(newX1),"unit":"Um"})

    # newX2 = float(x_max) / 1000.0
    # refname = 'X' + str(newX2)
    # if refname in ref_dict:
    #     X2refid = ref_dict[refname]
    # else:
    #     X2refid = 'nplcid'+str(start_id)
    #     start_id += 1
    #     plane = ET.SubElement(xrefplanes, "ocx:RefPlane", 
    #                         attrib={"id": X2refid, "name": refname})
    #     ref_dict[refname] = X2refid
    #     ET.SubElement(plane, "ocx:ReferenceLocation", attrib={"numericvalue": str(newX2),"unit":"Um"})

    # # Z所在无限面
    # UG = ET.SubElement(panel, "ocx:UnboundedGeometry")
    # ET.SubElement(UG, "ocx:GridRef", 
    #                 attrib={"refid": Zrefid,
    #                 "ocx:refType": "ocx:GridRef"
    #                 })
    
    # # 容器--->panel--->limitedby
    # limited = ET.SubElement(panel, "ocx:LimitedBy")
    # ET.SubElement(limited, "ocx:shellline", 
    #             attrib={"refid": Zrefid,
    #             "ocx:refType": "ocx:GridRef"
    #             })
    # ET.SubElement(limited, "ocx:GridRef", 
    #             attrib={"refid": Yrefid,
    #             "ocx:refType": "ocx:GridRef"
    #             })
    # ET.SubElement(limited, "ocx:GridRef", 
    #             attrib={"refid": X1refid,
    #             "ocx:refType": "ocx:GridRef"
    #             })
    # ET.SubElement(limited, "ocx:GridRef", 
    #             attrib={"refid": X2refid,
    #             "ocx:refType": "ocx:GridRef"
    #             })

    # 找到每个face对应的OCX panel
    panels = vessel.findall("ocx:Panel", NS)
    panel_dict = defaultdict()

    for panel in panels:

        if panel.find("Description").text == 'InnerBottom':

            UnboundedGeometry = panel.findall("ocx:UnboundedGeometry", NS)[0]
            GridRef_z = UnboundedGeometry.findall("ocx:GridRef", NS)[0]
            zrefid = GridRef_z.get('refid')
            refid = []
            refid.append(zrefid)
            refid = tuple(refid)
            # print(refid)
            panel_dict[refid] = panel
    p1, p2 = get_edge_points(chain[0])
    z_value = p1.Z()/1000
    ref_name = 'Z' + str(z_value)
    z_refid = ref_dict[ref_name]
    refid = []
    refid.append(z_refid)
    refid = tuple(refid)
    # print(panel_dict)
    # print(refid)
    if refid in panel_dict.keys():
        panel = panel_dict[refid]
    else:
        panel = None
    limited = panel.findall("ocx:LimitedBy", NS)[0]
    FreeEdge = ET.SubElement(limited, "ocx:FreeEdgeCurve3D", 
                attrib={"refid": 'nplcid'+str(start_id),
                "name": "Z"
                })
    start_id += 1
    CompositeCurve3D = ET.SubElement(FreeEdge, "ocx:CompositeCurve3D", attrib={'id': str(start_id)})
    start_id += 1

    # edges_info = extract_wire_info(wire_cut_extended)
    edges_info = extract_edges_info(chain)
    count = 0
    template = None
    # ordered_edges=sort_edges_sequentially(edges)
    # ordered_chain = []
    # for edge, reversed in ordered_edges:
    #     ordered_chain.append(edge)
    # for i, edge_info in enumerate(edges_info):
    #     print(edge_info)

    # import time
    # time.sleep(1000)

    for i, edge_info in enumerate(edges_info):

        e = chain[i]
        #　for e_1 in 
        #print(edge_info)
        if e not in edge_source_map:
            print("##############################")
            print(edge_info['start'], edge_info['end'],"?")
            if start <=edge_info['start'][0]<= end or start <=edge_info['end'][0]<= end or (edge_info['start'][0]<=start and edge_info['end'][0]>=end):
                print("##############################")
                newY = get_edge_points(e)[0].Y()/1000
                # print(get_edge_points(e)[0].Y(),"!")
                refname = 'Y' + str(newY)
                if refname in ref_dict:
                    Yrefid = ref_dict[refname] # Y参考面ID，后续写进对应点的约束信息中
                else:  # 没有记录的参考面，在ocx文件的总参考面中加入新消息
                    Yrefid = 'nplcid'+str(start_id)
                    start_id += 1
                    plane = ET.SubElement(yrefplanes, "ocx:RefPlane", 
                                        attrib={"id": Yrefid, "name": refname})
                    ref_dict[refname] = Yrefid
                    ET.SubElement(plane, "ocx:ReferenceLocation", attrib={"numericvalue": str(newY),"unit":"Um"})
                line = ET.SubElement(CompositeCurve3D, "ocx:Line3D", attrib={"id": 'nplcid'+str(start_id),"refid": Yrefid,"parameter":str(0)})
                start_id += 1
                if start > edge_info['start'][0]:
                    edge_info['start'][0] = start
                if end < edge_info['end'][0]:
                    edge_info['end'][0] = end
                expand3Dpoint(line, 'StartPoint', edge_info['start'])
                expand3Dpoint(line, 'EndPoint', edge_info['end'])
        
        else:
            # print("!!!!!!!!!!!!!!!!")
            # print(edge_source_map[e])
            if template == None:
                template = edge_source_map[e]["template"]
                count = 1
            elif template == edge_source_map[e]["template"]:
                count += 1
            else:
                template = edge_source_map[e]["template"]
                count = 1
            if edge_info['end'][0]<=start or edge_info['start'][0]>=end:
                continue
            if edge_info['start'][0] < start:
                edge_info['start'][0] = start
            if edge_info['end'][0] > end:
                edge_info['end'][0] = end
            if template == "IBE":
                if count%5 == 1:
                    newY = float(min(edge_source_map[e]["y1"],edge_source_map[e]["y2"])) / 1000.0
                    refname = 'Y' + str(newY)
                    if refname in ref_dict:
                        Yrefid = ref_dict[refname] # Y参考面ID，后续写进对应点的约束信息中
                    else:  # 没有记录的参考面，在ocx文件的总参考面中加入新消息
                        Yrefid = 'nplcid'+str(start_id)
                        start_id += 1
                        plane = ET.SubElement(yrefplanes, "ocx:RefPlane", 
                                            attrib={"id": Yrefid, "name": refname})
                        ref_dict[refname] = Yrefid
                        ET.SubElement(plane, "ocx:ReferenceLocation", attrib={"numericvalue": str(newY),"unit":"Um"})
                    line = ET.SubElement(CompositeCurve3D, "ocx:Line3D", attrib={"id": 'nplcid'+str(start_id),"refid": Yrefid,"parameter": str(50/1000)})
                    start_id += 1
                    expand3Dpoint(line, 'StartPoint', edge_info['start'])
                    expand3Dpoint(line, 'EndPoint', edge_info['end'])
                if count%5 == 2:
                    line = ET.SubElement(CompositeCurve3D, "ocx:CircumArc3D", attrib={"id": 'nplcid'+str(start_id),"radius":str(edge_source_map[e]["r1"]/1000)})
                    start_id += 1
                    expand3Dpoint(line, 'StartPoint', edge_info['start'])
                    expand3Dpoint(line, 'EndPoint', edge_info['end'])
                    expand3Dpoint(line, 'IntermediatePoint', edge_info['mid'])
                if count%5 == 3:
                    line = ET.SubElement(CompositeCurve3D, "ocx:Line3D", attrib={"id": 'nplcid'+str(start_id),"refid": edge_source_map[e]["refid"],"parameter": str(25/1000)})
                    start_id += 1
                    expand3Dpoint(line, 'StartPoint', edge_info['start'])
                    expand3Dpoint(line, 'EndPoint', edge_info['end'])
                    # expand3Dpoint(line, 'StartPoint', edge_info['start'],{"refid": ref_dict["X0.0"],"parameter": str(edge_info['start'][0]),"refid1": ref_dict["Y0.0"],"parameter1": str(edge_info['start'][1])})
                    # expand3Dpoint(line, 'EndPoint', edge_info['end'],{"refid": ref_dict["X0.0"],"parameter": str(edge_info['end'][0]),"refid1": ref_dict["Y0.0"],"parameter1": str(edge_info['end'][1])})
                if count%5 == 4:
                    line = ET.SubElement(CompositeCurve3D, "ocx:CircumArc3D", attrib={"id": 'nplcid'+str(start_id),"radius":str(edge_source_map[e]["r2"]/1000)})
                    start_id += 1
                    expand3Dpoint(line, 'StartPoint', edge_info['start'])
                    expand3Dpoint(line, 'EndPoint', edge_info['end'])
                    expand3Dpoint(line, 'IntermediatePoint', edge_info['mid'])
                if count%5 == 0:
                    newX = float(max(edge_source_map[e]["x1"],edge_source_map[e]["x2"])) / 1000.0
                    refname = 'X' + str(newX)
                    if refname in ref_dict:
                        Xrefid = ref_dict[refname] # Y参考面ID，后续写进对应点的约束信息中
                    else:  # 没有记录的参考面，在ocx文件的总参考面中加入新消息
                        Xrefid = 'nplcid'+str(start_id)
                        start_id += 1
                        plane = ET.SubElement(xrefplanes, "ocx:RefPlane", 
                                            attrib={"id": Xrefid, "name": refname})
                        ref_dict[refname] = Xrefid
                        ET.SubElement(plane, "ocx:ReferenceLocation", attrib={"numericvalue": str(newX),"unit":"Um"})
                    line = ET.SubElement(CompositeCurve3D, "ocx:Line3D", attrib={"id": 'nplcid'+str(start_id),"refid": Xrefid,"parameter": str(125/1000)})
                    start_id += 1
                    expand3Dpoint(line, 'StartPoint', edge_info['start'])
                    expand3Dpoint(line, 'EndPoint', edge_info['end'])
            if template == "IBE_fore":
                if count%5 == 1:
                    newX = float(min(edge_source_map[e]["x1"],edge_source_map[e]["x2"])) / 1000.0

                    refname = 'X' + str(newX)
                    if refname in ref_dict:
                        Xrefid = ref_dict[refname] # Y参考面ID，后续写进对应点的约束信息中
                    else:  # 没有记录的参考面，在ocx文件的总参考面中加入新消息
                        Xrefid = 'nplcid'+str(start_id)
                        start_id += 1
                        plane = ET.SubElement(xrefplanes, "ocx:RefPlane", 
                                            attrib={"id": Xrefid, "name": refname})
                        ref_dict[refname] = Xrefid
                        ET.SubElement(plane, "ocx:ReferenceLocation", attrib={"numericvalue": str(newX),"unit":"Um"})
                    line = ET.SubElement(CompositeCurve3D, "ocx:Line3D", attrib={"id": 'nplcid'+str(start_id),"refid": Xrefid,"parameter": str(125/1000)})
                    start_id += 1
                    expand3Dpoint(line, 'StartPoint', edge_info['start'])
                    expand3Dpoint(line, 'EndPoint', edge_info['end'])
                if count%5 == 2:
                    line = ET.SubElement(CompositeCurve3D, "ocx:CircumArc3D", attrib={"id": 'nplcid'+str(start_id),"radius":str(edge_source_map[e]["r1"]/1000)})
                    start_id += 1
                    expand3Dpoint(line, 'StartPoint', edge_info['start'])
                    expand3Dpoint(line, 'EndPoint', edge_info['end'])
                    expand3Dpoint(line, 'IntermediatePoint', edge_info['mid'])
                if count%5 == 3:
                    line = ET.SubElement(CompositeCurve3D, "ocx:Line3D", attrib={"id": 'nplcid'+str(start_id),"refid": edge_source_map[e]["refid"],"parameter": str(25/1000)})
                    start_id += 1
                    expand3Dpoint(line, 'StartPoint', edge_info['start'])
                    expand3Dpoint(line, 'EndPoint', edge_info['end'])
                    # expand3Dpoint(line, 'StartPoint', edge_info['start'],{"refid": ref_dict["X0.0"],"parameter": str(edge_info['start'][0]),"refid1": ref_dict["Y0.0"],"parameter1": str(edge_info['start'][1])})
                    # expand3Dpoint(line, 'EndPoint', edge_info['end'],{"refid": ref_dict["X0.0"],"parameter": str(edge_info['end'][0]),"refid1": ref_dict["Y0.0"],"parameter1": str(edge_info['end'][1])})
                if count%5 == 4:
                    line = ET.SubElement(CompositeCurve3D, "ocx:CircumArc3D", attrib={"id": 'nplcid'+str(start_id),"radius":str(edge_source_map[e]["r2"]/1000)})
                    start_id += 1
                    expand3Dpoint(line, 'StartPoint', edge_info['start'])
                    expand3Dpoint(line, 'EndPoint', edge_info['end'])
                    expand3Dpoint(line, 'IntermediatePoint', edge_info['mid'])
                if count%5 == 0:
                    newY = float(min(edge_source_map[e]["y1"],edge_source_map[e]["y2"])) / 1000.0
                    refname = 'Y' + str(newY)
                    if refname in ref_dict:
                        Yrefid = ref_dict[refname] # Y参考面ID，后续写进对应点的约束信息中
                    else:  # 没有记录的参考面，在ocx文件的总参考面中加入新消息
                        Yrefid = 'nplcid'+str(start_id)
                        start_id += 1
                        plane = ET.SubElement(yrefplanes, "ocx:RefPlane", 
                                            attrib={"id": Yrefid, "name": refname})
                        ref_dict[refname] = Yrefid
                        ET.SubElement(plane, "ocx:ReferenceLocation", attrib={"numericvalue": str(newY),"unit":"Um"})
                    line = ET.SubElement(CompositeCurve3D, "ocx:Line3D", attrib={"id": 'nplcid'+str(start_id),"refid": Yrefid,"parameter": str(50/1000)})
                    start_id += 1
                    expand3Dpoint(line, 'StartPoint', edge_info['start'])
                    expand3Dpoint(line, 'EndPoint', edge_info['end'])
                
            if template == "dk6":
                if count%3 == 1:
                    newY = float(edge_source_map[e]["y1"]) / 1000.0
                    refname = 'Y' + str(newY)
                    if refname in ref_dict:
                        Yrefid = ref_dict[refname] # Y参考面ID，后续写进对应点的约束信息中
                    else:  # 没有记录的参考面，在ocx文件的总参考面中加入新消息
                        Yrefid = 'nplcid'+str(start_id)
                        start_id += 1
                        plane = ET.SubElement(yrefplanes, "ocx:RefPlane", 
                                            attrib={"id": Yrefid, "name": refname})
                        ref_dict[refname] = Yrefid
                        ET.SubElement(plane, "ocx:ReferenceLocation", attrib={"numericvalue": str(newY),"unit":"Um"})
                    line = ET.SubElement(CompositeCurve3D, "ocx:Line3D", attrib={"id": 'nplcid'+str(start_id),"refid": Yrefid,"parameter": str(edge_source_map[e]["d2"]/1000)})
                    start_id += 1
                    expand3Dpoint(line, 'StartPoint', edge_info['start'])
                    expand3Dpoint(line, 'EndPoint', edge_info['end'])
                if count%3 == 2:
                    line = ET.SubElement(CompositeCurve3D, "ocx:CircumArc3D", attrib={"id": 'nplcid'+str(start_id),"radius":str(edge_source_map[e]["r1"]/1000)})
                    start_id += 1
                    expand3Dpoint(line, 'StartPoint', edge_info['start'])
                    expand3Dpoint(line, 'EndPoint', edge_info['end'])
                    expand3Dpoint(line, 'IntermediatePoint', edge_info['mid'])
                if count%3 == 0:
                    newX = float(edge_source_map[e]["x1"]) / 1000.0
                    refname = 'X' + str(newX)
                    if refname in ref_dict:
                        Xrefid = ref_dict[refname] # Y参考面ID，后续写进对应点的约束信息中
                    else:  # 没有记录的参考面，在ocx文件的总参考面中加入新消息
                        Xrefid = 'nplcid'+str(start_id)
                        start_id += 1
                        plane = ET.SubElement(xrefplanes, "ocx:RefPlane", 
                                            attrib={"id": Xrefid, "name": refname})
                        ref_dict[refname] = Xrefid
                        ET.SubElement(plane, "ocx:ReferenceLocation", attrib={"numericvalue": str(newX),"unit":"Um"})
                    line = ET.SubElement(CompositeCurve3D, "ocx:Line3D", attrib={"id": 'nplcid'+str(start_id),"refid": Xrefid,"parameter": str(edge_source_map[e]["d3"]/1000)})
                    start_id += 1
                    expand3Dpoint(line, 'StartPoint', edge_info['start'])
                    expand3Dpoint(line, 'EndPoint', edge_info['end'])
    
    ET.indent(ocxtree, space="  ", level=0)
    ocxtree.write(output_ocx, encoding="utf-8", xml_declaration=True)

    return chain, wire



# =========================================================
# IGES 导出
# =========================================================

def export_iges(shape, filename="output_chain.igs"):

    Interface_Static.SetCVal(
        "write.iges.unit",
        "MM"
    )

    writer = IGESControl_Writer()

    writer.AddShape(shape)

    writer.Write(filename)

    print("\nIGES exported:")
    print(filename)


# =========================================================
# 可视化
# =========================================================

def visualize(shape):

    display, start_display, _, _ = init_display()

    display.DisplayShape(
        shape,
        update=True
    )

    start_display()


# =========================================================
# TEST
# =========================================================

if __name__ == "__main__":

    
    x_list = [77700, 81900, 86100.0, 90300.0, 96450.0, 100650.0, 104850.0, 111000.0, 115200.0, 119400.0, 125550.0, 129750.0, 133950.0, 140100.0, 144300.0, 148500.0,
    154650.0, 158850.0, 163050.0, 169200.0, 173400.0, 179550.0, 183750.0, 187950.0, 194100.0, 198300.0, 202500.0, 208650.0, 212850.0, 217050.0, 223600.0, 227800.0, 232000.0, 238300.0, 241060.0, 244740.0, 249450.0, 252706.0, 255962.0, 259006.0, 264000.0, 267256.0, 270512.0, 273556.0, 278550.0, 281806.0, 285062.0, 288106.0, 293100.0, 296356.0, 299612.0, 302656.0, 305700.0, 307650.0, 310906.0, 314162.0, 317206.0, 320250.0, 322200.0, 325456.0, 328712.0, 331756.0, 334800.0]
    y_list = [2730.0,5250.0,7770.0,10290.0,12810.0,15330.0,17850.0,20370.0]

    input_iges = "shape_2.igs"
    output_iges = "result_path_1000.igs"

    # ⚠️ 如果单位是mm改为500
    min_dist_required = 1000

    points = generate_and_export(
        x_list,
        y_list,
        input_iges,
        output_iges,
        z0=2300,
        min_dist_required=min_dist_required
    )
    edges_list = generate_inner_bottom_edge(points, x_list)

    # -----------------------------------------------------
    # 构建
    # -----------------------------------------------------

    chain, wire = build_chain_wire(
        edges_list,
        x0=77700,
        y0=25500
    )

    # -----------------------------------------------------
    # 输出chain
    # -----------------------------------------------------

    print("\n========== 最终chain ==========")

    for i, e in enumerate(chain):

        print_edge(e, f"chain_{i}")

    # -----------------------------------------------------
    # 导出IGES
    # -----------------------------------------------------

    export_iges(
        wire,
        "output_chain.igs"
    )

    # -----------------------------------------------------
    # OCC可视化
    # -----------------------------------------------------

    #　visualize(wire)