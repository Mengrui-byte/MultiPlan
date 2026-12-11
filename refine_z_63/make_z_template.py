import json
import os
from OCC.Core.IGESControl import IGESControl_Reader, IGESControl_Writer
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
from Z_template import dk1_2, dk4, dk6
from nurbs_ocxv8 import extract_section_curves, SectionParams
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
        if isinstance(element.tag, str) and element.tag.startswith("ocx:"):
            element.tag = "{%s}%s" % (OCX_NS, element.tag.split(":", 1)[1])
        for name, value in list(element.attrib.items()):
            if name.startswith("ocx:"):
                del element.attrib[name]
                element.set("{%s}%s" % (OCX_NS, name.split(":", 1)[1]), value)
# ========= 参数 =========
x0 = 175865

# x_start = 169200
# x_end = 219400
#　json_path = "dk2_sections.json"
# ========================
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

def load_json(path):
    with open(path, 'r', encoding='utf-8') as f:
        return json.load(f)

def build_previous_z_map(groups):
    history = []
    history.append(set())
    for i in range(len(groups)-1):
        seen = set()
        g = groups[i]
        for sec in g["sections"]:
            seen.add(sec["z"])
        history.append(seen)
    return history

def edges_from_wire(wire):
    """
    从 TopoDS_Wire 中按顺序提取所有 TopoDS_Edge
    返回: list of TopoDS_Edge
    """
    explorer = TopExp_Explorer(wire, TopAbs_EDGE)
    edges = []
    while explorer.More():
        edge = topods.Edge(explorer.Current())
        edges.append(edge)
        explorer.Next()
    return edges

def process_groups_to_iges(groups, output_path, y0):
    """
    第二段代码的核心：将 groups 转换为初始edges
    """
    edges = []
    edge_source_map = {}
    prev_z_history = build_previous_z_map(groups)
    writer = IGESControl_Writer()
    Interface_Static.SetCVal("write.iges.unit", "MM")

    call_index = 0
    # x0 = 175865  # 分界X
    # y0 = 23050   # 基准Y

    for idx, group in enumerate(groups):
        gid = group["group_index"]
        x_min, x_max = group["yz_x"]

        for sec in group["sections"]:
            z = sec["z"]
            has_y1 = sec["y1"]!=None
            has_y2 = sec["y2"]!=None

            # if sec["y1"] == 0:
            #     if not has_y2:
            #         continue
            #     elif sec["y2"] == 0:
            #         continue
            if sec["y1"]==0 or sec["y1"]==None:
                if sec["y2"]==0 or sec["y2"]==None:
                    continue

            if has_y1 and has_y2:
                y1, y2 = sec["y1"], sec["y2"]
                if y1 == 0 and y2 == 0:
                    continue
                if y1 == 0 or y2 == 0:
                    if y1 == 0:
                        y_single = sec.get("y2")
                    else:
                        y_single = sec.get("y1")
                    shape = dk6.make_dk6(z, y_single, x_min)
                    call_index += 1
                    for e in edges_from_wire(shape):
                        edges.append(e)
                        # print('-' * 50)
                        # print(e)
                        edge_source_map[e] = {
                            "template": "dk6",
                            "call_index": call_index,
                            "z0": z,
                            "y1": y_single,
                            "x1": x_min,
                            "d1": 6000,
                            "d2": 50,
                            "d3": 50,
                            "d4": 2724,
                            "r1": 470
                        }
                        # print(edge_source_map[e])
                    writer.AddShape(shape)
                    continue
                shape = dk1_2.make_dk2(z, y1, y2, x_min, x_max)
                call_index += 1
                for e in edges_from_wire(shape):
                    edges.append(e)
                    edge_source_map[e] = {
                    "template": "dk2",
                    "call_index": call_index,
                    "z0": z,
                    "y1": y1,
                    "y2": y2,
                    "x1": x_min,
                    "x2": x_max,
                    "d1": 2300,
                    "d2": 50,
                    "d3": 50,
                    "d4": 600,
                    "d5": 1950,
                    "d6": 50,
                    "d7": 50,
                    "d8": 2300,
                    "r1": 470,
                    "r2": 470
                }
                writer.AddShape(shape)
                continue

            if has_y1:
                y_single = sec.get("y1")
            else:
                y_single = sec.get("y2")
            if y_single == 0:
                continue
            existed_before = z in prev_z_history[idx]

            if x_max < x0:
                shape = dk4.make_dk2(z, y_single, y0, x_min, x_max)
                call_index += 1
                for e in edges_from_wire(shape):
                    edges.append(e)
                    edge_source_map[e] = {
                    "template": "dk4",
                    "call_index": call_index,
                    "z0": z,
                    "y1": y_single,
                    "y2": y0,
                    "x1": x_min,
                    "x2": x_max,
                    "d1": 1000,
                    "d2": 50,
                    "d3": 50,
                    "d4": 600,
                    "d5": 1950,
                    "d6": 50,
                    "d7": 50,
                    "d8": 1000,
                    "r1": 470,
                    "r2": 470
                }
                writer.AddShape(shape)
            elif x_min > x0:
                if existed_before:
                    shape = dk6.make_dk6(z, y_single, x_min)
                    call_index += 1
                    for e in edges_from_wire(shape):
                        edges.append(e)
                        edge_source_map[e] = {
                            "template": "dk6",
                            "call_index": call_index,
                            "z0": z,
                            "y1": y_single,
                            "x1": x_min,
                            "d1": 6000,
                            "d2": 50,
                            "d3":50,
                            "d4": 2724,
                            "r1": 470
                        }
                    writer.AddShape(shape)
                else:
                    shape = dk4.make_dk2(z, y0, y_single, x_min, x_max)
                    call_index += 1
                    for e in edges_from_wire(shape):
                        edges.append(e)
                        edge_source_map[e] = {
                        "template": "dk4",
                        "call_index": call_index,
                        "z0": z,
                        "y1": y0,
                        "y2": y_single,
                        "x1": x_min,
                        "x2": x_max,
                        "d1": 1000,
                        "d2": 50,
                        "d3": 50,
                        "d4": 600,
                        "d5": 1950,
                        "d6": 50,
                        "d7": 50,
                        "d8": 1000,
                        "r1": 470,
                        "r2": 470
                }
                    writer.AddShape(shape)
            else:
                continue

    # writer.Write(output_path)
    return edges, edge_source_map

# ==================== 第一段代码中的函数 ====================

# TARGET_X = 219400
# TARGET_X_1 = 169200
TOL = 1e-2

def read_iges_edges(path):
    reader = IGESControl_Reader()
    reader.ReadFile(path)
    reader.TransferRoots()
    shape = reader.OneShape()

    edges = []
    exp = TopExp_Explorer(shape, TopAbs_EDGE)
    while exp.More():
        edge = topods.Edge(exp.Current())
        edges.append(edge)
        exp.Next()
    return edges

def get_edge_points(edge):
    curve, first, last = BRep_Tool.Curve(edge)
    p1 = curve.Value(first)
    p2 = curve.Value(last)
    return p1, p2

def is_x_line(p1, p2):
    dx = p2.X() - p1.X()
    dy = p2.Y() - p1.Y()
    dz = p2.Z() - p1.Z()
    if abs(dy) < TOL and abs(dz) < TOL and abs(dx) > TOL:
        return True
    return False

def is_y_line(p1, p2):
    dx = p2.X() - p1.X()
    dy = p2.Y() - p1.Y()
    dz = p2.Z() - p1.Z()
    if abs(dx) < TOL and abs(dz) < TOL and abs(dy) > TOL:
        return True
    return False

def is_connected(point, edges, current_edge):
    for e in edges:
        if e.IsSame(current_edge):
            continue
        p1, p2 = get_edge_points(e)
        if point.Distance(p1) < TOL or point.Distance(p2) < TOL:
            return True
    return False

def almost_equal(a, b, tol=TOL):
    return abs(a - b) < tol

def safe_edge(p1, p2):
    if p1.Distance(p2) < TOL:
        return None
    mk = BRepBuilderAPI_MakeEdge(p1, p2)
    return mk.Edge() if mk.IsDone() else None

def add_x_line(edges, x1, x2, y, z):
    if almost_equal(x1, x2): return
    e = safe_edge(gp_Pnt(x1, y, z), gp_Pnt(x2, y, z))
    if e: edges.append(e)

def get_right_points(p1, p2):
    if p1.X() > p2.X():
        return p1, p2
    else:
        return p2, p1

def extend_x_lines(edges, edge_source_map, bottom_list, top_list, pt_2, pt_3, y_max,start,end):
    new_edges = []
    has_pt2 = False
    has_pt3 = False
    for i, e in enumerate(edges):
        p1, p2 = get_edge_points(e)
        if p1.Z()==pt_2 or p2.Z()==pt_2:
            has_pt2 = True
        if p1.Z()==pt_3 or p2.Z()==pt_3:
            has_pt3 = True

    for i, e in enumerate(edges):
        p1, p2 = get_edge_points(e)
        if not is_x_line(p1, p2):
            if is_y_line(p1, p2):
                if not is_connected(p1, edges, e):
                    if p1.Y()==0: # 特判后续需要修改
                        add_x_line(new_edges, p1.X(), end, p1.Y(), p1.Z())
                        continue 
                    if p1.X()<x0: 
                        if p1.Z()==pt_2 or p1.Z()==pt_3:# 特判后续需要修改
                            add_x_line(new_edges, p1.X(), end, p1.Y(), p1.Z())
                        elif p1.Z()<pt_2:
                            for x_bottom in bottom_list:
                                if x_bottom>p1.X():
                                    x = x_bottom
                                    break
                            add_x_line(new_edges, p1.X(), x, p1.Y(), p1.Z())
                        else:
                            for x_top in top_list:
                                if x_top>p1.X():
                                    x = x_top
                                    break
                            add_x_line(new_edges, p1.X(), x, p1.Y(), p1.Z())
                    else:
                        if p1.Z()==pt_2 or p1.Z()==pt_3:# 特判后续需要修改
                            add_x_line(new_edges, start, p1.X(), p1.Y(), p1.Z())
                        elif p1.Z()<pt_2:
                            for i, x_bottom in enumerate(bottom_list):
                                if x_bottom>p1.X():
                                    x = bottom_list[i-1]
                                    break
                            add_x_line(new_edges, p1.X(), x, p1.Y(), p1.Z())
                        else:
                            flag = 0
                            for i, x_top in enumerate(top_list):
                                if x_top>p1.X():
                                    x = top_list[i-1]
                                    flag = 1
                                    break
                            if flag==0:
                                x = top_list[-1]
                            add_x_line(new_edges, x, p1.X(), p1.Y(), p1.Z())
                if not is_connected(p2, edges, e):
                    if p2.Y()==0: # 特判后续需要修改
                        add_x_line(new_edges, p2.X(), end, p2.Y(), p2.Z())
                        continue 
                    if p2.X()<x0: 
                        if p2.Z()==pt_2 or p2.Z()==pt_3:# 特判后续需要修改
                            add_x_line(new_edges, p2.X(), end, p2.Y(), p2.Z())
                        elif p2.Z()<pt_2:
                            for x_bottom in bottom_list:
                                if x_bottom>p2.X():
                                    x = x_bottom
                                    break
                            add_x_line(new_edges, p2.X(), x, p2.Y(), p2.Z())
                        else:
                            for x_top in top_list:
                                if x_top>p2.X():
                                    x = x_top
                                    break
                            add_x_line(new_edges, p2.X(), x, p2.Y(), p2.Z())
                    else:
                        if p2.Z()==pt_2 or p2.Z()==pt_3:# 特判后续需要修改
                            add_x_line(new_edges, start, p2.X(), p2.Y(), p2.Z())
                        elif p2.Z()<pt_2:
                            for i, x_bottom in enumerate(bottom_list):
                                if x_bottom>p2.X():
                                    x = bottom_list[i-1]
                                    break
                            add_x_line(new_edges, p2.X(), x, p2.Y(), p2.Z())
                        else:
                            flag = 0
                            for i, x_top in enumerate(top_list):
                                if x_top>p2.X():
                                    x = top_list[i-1]
                                    flag = 1
                                    break
                            if flag == 0:
                                x = top_list[-1]
                            add_x_line(new_edges, x, p2.X(), p2.Y(), p2.Z())
                else:
                    continue


            # new_edges.append(e)
            continue
        right, left = get_right_points(p1, p2)
        y = right.Y()
        z = right.Z()
        if is_connected(right, edges, e):
            # new_edges.append(e)
            continue
        nearest_x = end
        for e_other in edges:
            q1, q2 = get_edge_points(e_other)
            for q in [q1, q2]:
                if abs(q.Y() - y) < TOL and abs(q.Z() - z) < TOL:
                    if q.X() > right.X():
                        nearest_x = min(nearest_x, q.X())
        new_end = gp_Pnt(nearest_x, y, z)
        new_edge = BRepBuilderAPI_MakeEdge(left, new_end).Edge()
        edges[i] = new_edge
        edge_source_map[new_edge] = edge_source_map[e]
        del edge_source_map[e]
        for e_1 in edges:
            if edge_source_map[e_1]["call_index"] == edge_source_map[new_edge]["call_index"]:
                if edge_source_map[e_1]["template"] == "dk2":
                    edge_source_map[e_1]["d8"] = new_end.X() - edge_source_map[e_1]["x2"]
                elif edge_source_map[e_1]["template"] == "dk4":
                    edge_source_map[e_1]["d8"] = new_end.X() - edge_source_map[e_1]["x2"]
                elif edge_source_map[e_1]["template"] == "dk6":
                    edge_source_map[e_1]["d5"] = new_end.X() - edge_source_map[e_1]["x1"]

    for i, e in enumerate(edges):
        p1, p2 = get_edge_points(e)
        if not is_x_line(p1, p2):
            continue
        right, left = get_right_points(p1, p2)
        y = right.Y()
        z = right.Z()
        if not is_connected(left, edges, e):
            new_start = gp_Pnt(start, y, z)
            new_edge = BRepBuilderAPI_MakeEdge(new_start, right).Edge()
            edges[i] = new_edge
            edge_source_map[new_edge] = edge_source_map[e]
            del edge_source_map[e]
            for e_1 in edges:
                if edge_source_map[e_1]["call_index"] == edge_source_map[new_edge]["call_index"]:
                    if edge_source_map[e_1]["template"] == "dk2":
                        edge_source_map[e_1]["d1"] = edge_source_map[e_1]["x1"]-new_start.X()
                    elif edge_source_map[e_1]["template"] == "dk4":
                        edge_source_map[e_1]["d1"] = edge_source_map[e_1]["x1"]-new_start.X()

    if has_pt2 == False:
        add_x_line(new_edges, start, end, y_max, pt_2)
    if has_pt3 == False:
        add_x_line(new_edges, start, end, y_max, pt_3)
    return edges,edge_source_map, new_edges

def write_iges(edges, output_path):
    builder = BRep_Builder()
    comp = TopoDS_Compound()
    builder.MakeCompound(comp)
    for e in edges:
        builder.Add(comp, e)
    writer = IGESControl_Writer()
    writer.AddShape(comp)
    writer.Write(output_path)

# ==================== 合并为一个主函数 ====================

def process_z_plane_workflow(json_path, output_igs_path, bottom_list, top_list, pt_2, pt_3, y_max, start, end):
    """
    完整流程：从 JSON 生成 IGES → 读取边 → 延伸 X 向边 → 输出新 IGES
    """
    # 1. 从 JSON 生成原始 IGES
    groups = load_json(json_path)
    edges, edge_source_map = process_groups_to_iges(groups, "z_plane.igs", y_max)
    print("第一步：已生成初始调用模板轮廓")

    # 3. 延伸 X 方向直线
    edges,edge_source_map,new_edges = extend_x_lines(edges, edge_source_map, bottom_list, top_list, pt_2, pt_3, y_max, start, end)
    print(f"第三步：处理完成，生成 {len(new_edges)} 条新边")

    # 4. 写出结果
    # write_iges(new_edges, output_igs_path)
    write_iges(edges+new_edges, output_igs_path)
    print(f"已完成：输出到 {output_igs_path}")

    return edges, edge_source_map, new_edges

def pnt_key(p: gp_Pnt, tol: float = TOL):
    """
    将点转为可哈希的元组（用于字典 key）
    四舍五入到容差级别，避免浮点误差
    """
    r = int(1.0 / tol)
    return (
        round(p.X() * r) / r,
        round(p.Y() * r) / r,
        round(p.Z() * r) / r
    )

def points_equal(p1, p2, tol=1e-2) -> bool:
    """
    判断两个点是否在容差内相等
    支持: gp_Pnt, tuple (x,y,z), list [x,y,z]
    """
    def to_tuple(p):
        if isinstance(p, gp_Pnt):
            return (p.X(), p.Y(), p.Z())
        elif isinstance(p, (tuple, list)):
            return tuple(p)
        else:
            raise TypeError(f"Unsupported point type: {type(p)}")
    
    x1, y1, z1 = to_tuple(p1)
    x2, y2, z2 = to_tuple(p2)
    
    dx = x1 - x2
    dy = y1 - y2
    dz = z1 - z2
    
    return (dx*dx + dy*dy + dz*dz) <= tol*tol  # 用平方避免开根号


def connect_edges_into_chains(edges):
    """
    将一组边连接成若干条连续 chain
    每条 chain 从自由端（度=1）开始，若两端都是自由端，则从 x 小的一端开始
    """
    if not edges:
        return []

    # 1. 建立：点 → [边] 的映射（用于计算每个点的连接度）
    point_to_edges = {}

    # 2. 存储每条边的两个端点（原始顺序）
    edge_endpoints = {}

    for edge in edges:
        p1, p2 = get_edge_points(edge)
        k1, k2 = pnt_key(p1), pnt_key(p2)

        if k1 not in point_to_edges:
            point_to_edges[k1] = []
        if k2 not in point_to_edges:
            point_to_edges[k2] = []

        point_to_edges[k1].append(edge)
        point_to_edges[k2].append(edge)

        edge_endpoints[edge] = (p1, p2)

    # 3. 构建图：点 → 邻接边 → 邻接点
    # 我们不需要显式建图，直接用连接关系遍历

    unvisited_edges = set(edges)
    chains = []

    while unvisited_edges:
        chain = []
        # 找一个自由端（度=1）作为起点
        start_edge = None
        start_point_key = None
        start_is_p1 = True  # 是否从 p1 开始

        # 先尝试找自由端
        for edge in unvisited_edges:
            p1, p2 = edge_endpoints[edge]
            k1, k2 = pnt_key(p1), pnt_key(p2)
            deg1 = len(point_to_edges[k1])
            deg2 = len(point_to_edges[k2])

            if deg1 == 1:
                start_edge = edge
                start_point_key = k1
                start_is_p1 = True
                break
            elif deg2 == 1:
                start_edge = edge
                start_point_key = k2
                start_is_p1 = False
                break
        else:
            # 没有自由端 → 是闭合链或环 → 任意选一条边，从 x 小的一端开始
            start_edge = next(iter(unvisited_edges))
            p1, p2 = edge_endpoints[start_edge]
            if p1.X() <= p2.X():
                start_point_key = pnt_key(p1)
                start_is_p1 = True
            else:
                start_point_key = pnt_key(p2)
                start_is_p1 = False

        # 添加第一条边（按方向）
        if not start_is_p1:
            # chain.append(start_edge.Reversed())
            chain.append(start_edge)
        else:
            chain.append(start_edge)
        unvisited_edges.remove(start_edge)

        # 当前链的“前进端”是另一个端点
        curr_key = pnt_key(edge_endpoints[start_edge][1] if start_is_p1 else edge_endpoints[start_edge][0])

        # 延伸 chain
        while True:
            next_edge = None
            next_reversed = False
            next_curr_key = None

            for edge in unvisited_edges:
                p1, p2 = edge_endpoints[edge]
                k1, k2 = pnt_key(p1), pnt_key(p2)

                if points_equal(curr_key, k1, TOL):  # 连接到 p1
                    next_edge = edge
                    next_reversed = False
                    next_curr_key = k2
                    break
                elif points_equal(curr_key, k2, TOL):  # 连接到 p2
                    next_edge = edge
                    next_reversed = True
                    next_curr_key = k1
                    break

            if not next_edge:
                break  # 链结束

            if next_reversed:
                # chain.append(next_edge.Reversed())
                chain.append(next_edge)
            else:
                chain.append(next_edge)

            unvisited_edges.remove(next_edge)
            curr_key = next_curr_key

        chains.append(chain)

    return chains

# ==================== 主程序 ====================
def make_ztemplate(input_igs, output_igs, input_ocx, output_ocx, bottom_list, top_list, pt_2, pt_3, y_max, start, end, shape):

    # 确保存在 dk2_sections.json 文件，内容格式正确
    edges, edge_source_map, new_edges = process_z_plane_workflow(input_igs, output_igs, bottom_list, top_list, pt_2, pt_3, y_max, start, end)
    # print(len(edges),len(new_edges),len(edge_source_map))
    '''for edge in edges+new_edges:
        if edge not in edge_source_map:
            print("????????")'''
    chains = connect_edges_into_chains(edges+new_edges)


    # input_ocx = r'ocx_with_Y_324_v2.3docx'
    ocxtree = ET.parse(input_ocx)  # 替换为你的文件名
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
    
    start_id = 30000
    # print("=============================================")
    for chain in chains:

        edge_list = []
        for edge in chain:
            edge_list.append(edge)
            '''if edge not in edge_source_map:
                print("!!!!!!!!!!!!!!!!!!!!!!!!")'''
        ordered_edges = sort_edges_sequentially(edge_list)
        ordered_chain = []
        for edge, reversed in ordered_edges:
            ordered_chain.append(edge)

        z1,z2 = get_edge_points(chain[0])
        z = min(z1.Z(),z2.Z())
        # print(z1.Z(),z2.Z())

        x1, x2 = get_edge_points(chain[0])
        x3, x4 = get_edge_points(chain[-1])
        x_min = min(x1.X(),x2.X(),x3.X(),x4.X())
        x_max = max(x1.X(),x2.X(),x3.X(),x4.X())
        # print(x_min,x_max)


        panel = ET.SubElement(vessel, "ocx:Panel", 
                                        attrib={"id": 'nplcid'+str(start_id), 
                                        "name":'Z'+str(int(z)),
                                        "ocx:functiontype": 'PlatForm',
                                        "ocx:tightness": 'watertight'})
        start_id += 1
        ET.SubElement(panel, "{%s}Description" % OCX_NS).text = "PlatForm"
        newZ = float(z) / 1000.0
        refname = 'Z' + str(newZ)
        if refname in ref_dict:
            Zrefid = ref_dict[refname]
        else:
            Zrefid = 'nplcid'+str(start_id)
            start_id += 1
            plane = ET.SubElement(zrefplanes, "ocx:RefPlane", 
                                attrib={"id": Zrefid, "name": refname})
            ref_dict[refname] = Zrefid
            ET.SubElement(plane, "ocx:ReferenceLocation", attrib={"numericvalue": str(newZ),"unit":"Um"})
        
        newX1 = float(x_min) / 1000.0
        refname = 'X' + str(newX1)
        if refname in ref_dict:
            X1refid = ref_dict[refname]
        else:
            X1refid = 'nplcid'+str(start_id)
            start_id += 1
            plane = ET.SubElement(xrefplanes, "ocx:RefPlane", 
                                attrib={"id": X1refid, "name": refname})
            ref_dict[refname] = X1refid
            ET.SubElement(plane, "ocx:ReferenceLocation", attrib={"numericvalue": str(newX1),"unit":"Um"})

        newX2 = float(x_max) / 1000.0
        refname = 'X' + str(newX2)
        if refname in ref_dict:
            X2refid = ref_dict[refname]
        else:
            X2refid = 'nplcid'+str(start_id)
            start_id += 1
            plane = ET.SubElement(xrefplanes, "ocx:RefPlane", 
                                attrib={"id": X2refid, "name": refname})
            ref_dict[refname] = X2refid
            ET.SubElement(plane, "ocx:ReferenceLocation", attrib={"numericvalue": str(newX2),"unit":"Um"})

        # Z所在无限面
        UG = ET.SubElement(panel, "ocx:UnboundedGeometry")
        ET.SubElement(UG, "ocx:GridRef", 
                        attrib={"refid": Zrefid,
                        "ocx:refType": "ocx:GridRef"
                        })
        
        # 容器--->panel--->limitedby
        limited = ET.SubElement(panel, "ocx:LimitedBy")
        outercontour = ET.SubElement(panel, "ocx:OuterContour")
        ET.SubElement(limited, "ocx:shellline", 
                    attrib={"refid": Zrefid,
                    "ocx:refType": "ocx:GridRef"
                    })
        ET.SubElement(limited, "ocx:GridRef", 
                    attrib={"refid": X1refid,
                    "ocx:refType": "ocx:GridRef"
                    })
        ET.SubElement(limited, "ocx:GridRef", 
                    attrib={"refid": X2refid,
                    "ocx:refType": "ocx:GridRef"
                    })
        FreeEdge = ET.SubElement(limited, "ocx:FreeEdgeCurve3D", 
                    attrib={"refid": 'nplcid'+str(start_id),
                    "name": "Z"
                    })
        params = SectionParams(

            input_geometry=os.path.join('data', shape),
            axis="z",
            value=z,
            ymin=0,
            ymax=None,
            xmin=x_min,
            xmax=x_max,
            input_unit="mm",
            output_unit="Um",
            export_iges_path=f"section_curves.igs"
        )
        extract_section_curves(params, outercontour)
        start_id += 1
        CompositeCurve3D = ET.SubElement(FreeEdge, "ocx:CompositeCurve3D", attrib={'id': str(start_id)})
        start_id += 1
        wire_maker = BRepBuilderAPI_MakeWire()

        for e in chain:
            wire_maker.Add(e)
        wire = wire_maker.Wire()
        edges_info = []
        edges_info = extract_wire_info(wire)

        count = 0
        template = None

        # chain_index = 0
        # print('-' * 25 + 'edges_info' + '-' * 25)
        # for item in edges_info:
        #     print(item)
        dk4_state = None
        for i, edge_info in enumerate(edges_info):
            # print('*' * 50)
            # print(i, edge_info)
            e = ordered_chain[i]
            
            
            
            if e not in edge_source_map:
                # print(e, edge_info['start'], edge_info['end'],"?")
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
                expand3Dpoint(line, 'StartPoint', edge_info['start'])
                expand3Dpoint(line, 'EndPoint', edge_info['end'])
            
            else:
                # print(edge_source_map[e])
                if template == None:
                    template = edge_source_map[e]["template"]
                    count = 1
                elif template == edge_source_map[e]["template"]:
                    count += 1
                else:
                    template = edge_source_map[e]["template"]
                    count = 1

                
                if template == "dk4":

                    if count%8 == 1:
                        if edges_info[i+1]['type'] == 'line':
                            dk4_state = True
                        else:
                            dk4_state = False
                        
                    if dk4_state:
                        if count%8 == 1:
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
                            line = ET.SubElement(CompositeCurve3D, "ocx:Line3D", attrib={"id": 'nplcid'+str(start_id),"refid": Xrefid,"parameter": str(edge_source_map[e]["d1"]/1000.0)})
                            start_id += 1
                            expand3Dpoint(line, 'StartPoint', edge_info['start'])
                            expand3Dpoint(line, 'EndPoint', edge_info['end'])
                        if count%8 == 2:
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
                        if count%8 == 3:
                            line = ET.SubElement(CompositeCurve3D, "ocx:CircumArc3D", attrib={"id": 'nplcid'+str(start_id),"radius":str(edge_source_map[e]["r1"]/1000)})
                            start_id += 1
                            expand3Dpoint(line, 'StartPoint', edge_info['start'])
                            expand3Dpoint(line, 'EndPoint', edge_info['end'])
                            expand3Dpoint(line, 'IntermediatePoint', edge_info['mid'])
                        if count%8 == 4:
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
                        if count%8 == 5:
                            newY = float(edge_source_map[e]["y2"]) / 1000.0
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
                            line = ET.SubElement(CompositeCurve3D, "ocx:Line3D", attrib={"id": 'nplcid'+str(start_id),"refid": Yrefid,"parameter": str(edge_source_map[e]["d4"]/1000)})
                            start_id += 1
                            expand3Dpoint(line, 'StartPoint', edge_info['start'])
                            expand3Dpoint(line, 'EndPoint', edge_info['end'])
                        if count%8 == 6:
                            newX = float(edge_source_map[e]["x2"]) / 1000.0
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
                            line = ET.SubElement(CompositeCurve3D, "ocx:Line3D", attrib={"id": 'nplcid'+str(start_id),"refid": Xrefid,"parameter": str(edge_source_map[e]["d6"]/1000)})
                            start_id += 1
                            expand3Dpoint(line, 'StartPoint', edge_info['start'])
                            expand3Dpoint(line, 'EndPoint', edge_info['end'])
                        if count%8 == 7:
                            line = ET.SubElement(CompositeCurve3D, "ocx:CircumArc3D", attrib={"id": 'nplcid'+str(start_id),"radius":str(edge_source_map[e]["r2"]/1000)})
                            start_id += 1
                            expand3Dpoint(line, 'StartPoint', edge_info['start'])
                            expand3Dpoint(line, 'EndPoint', edge_info['end'])
                            expand3Dpoint(line, 'IntermediatePoint', edge_info['mid'])
                        if count%8 == 0:
                            newY = float(edge_source_map[e]["y2"]) / 1000.0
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
                            line = ET.SubElement(CompositeCurve3D, "ocx:Line3D", attrib={"id": 'nplcid'+str(start_id),"refid": Yrefid,"parameter": str(edge_source_map[e]["d7"]/1000)})
                            start_id += 1
                            expand3Dpoint(line, 'StartPoint', edge_info['start'])
                            expand3Dpoint(line, 'EndPoint', edge_info['end'])
                    
                    else:
                        if count%8 == 1:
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
                        if count%8 == 2:
                            line = ET.SubElement(CompositeCurve3D, "ocx:CircumArc3D", attrib={"id": 'nplcid'+str(start_id),"radius":str(edge_source_map[e]["r1"]/1000)})
                            start_id += 1
                            expand3Dpoint(line, 'StartPoint', edge_info['start'])
                            expand3Dpoint(line, 'EndPoint', edge_info['end'])
                            expand3Dpoint(line, 'IntermediatePoint', edge_info['mid'])
                        if count%8 == 3:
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
                        if count%8 == 4:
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
                            line = ET.SubElement(CompositeCurve3D, "ocx:Line3D", attrib={"id": 'nplcid'+str(start_id),"refid": Yrefid,"parameter": str(edge_source_map[e]["d4"]/1000)})
                            start_id += 1
                            expand3Dpoint(line, 'StartPoint', edge_info['start'])
                            expand3Dpoint(line, 'EndPoint', edge_info['end'])
                        if count%8 == 5:
                            newX = float(edge_source_map[e]["x2"]) / 1000.0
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
                            line = ET.SubElement(CompositeCurve3D, "ocx:Line3D", attrib={"id": 'nplcid'+str(start_id),"refid": Xrefid,"parameter": str(edge_source_map[e]["d6"]/1000)})
                            start_id += 1
                            expand3Dpoint(line, 'StartPoint', edge_info['start'])
                            expand3Dpoint(line, 'EndPoint', edge_info['end'])
                        if count%8 == 6:
                            line = ET.SubElement(CompositeCurve3D, "ocx:CircumArc3D", attrib={"id": 'nplcid'+str(start_id),"radius":str(edge_source_map[e]["r2"]/1000)})
                            start_id += 1
                            expand3Dpoint(line, 'StartPoint', edge_info['start'])
                            expand3Dpoint(line, 'EndPoint', edge_info['end'])
                            expand3Dpoint(line, 'IntermediatePoint', edge_info['mid'])
                        if count%8 == 7:
                            newY = float(edge_source_map[e]["y2"]) / 1000.0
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
                            line = ET.SubElement(CompositeCurve3D, "ocx:Line3D", attrib={"id": 'nplcid'+str(start_id),"refid": Yrefid,"parameter": str(edge_source_map[e]["d7"]/1000)})
                            start_id += 1
                            expand3Dpoint(line, 'StartPoint', edge_info['start'])
                            expand3Dpoint(line, 'EndPoint', edge_info['end'])
                        if count%8 == 0:
                            newX = float(edge_source_map[e]["x2"]) / 1000.0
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
                            line = ET.SubElement(CompositeCurve3D, "ocx:Line3D", attrib={"id": 'nplcid'+str(start_id),"refid": Xrefid,"parameter": str(edge_source_map[e]["d8"]/1000.0)})
                            start_id += 1
                            expand3Dpoint(line, 'StartPoint', edge_info['start'])
                            expand3Dpoint(line, 'EndPoint', edge_info['end'])
               
                if template == "dk2":
                    if count%7 == 1:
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
                    if count%7 == 2:
                        line = ET.SubElement(CompositeCurve3D, "ocx:CircumArc3D", attrib={"id": 'nplcid'+str(start_id),"radius":str(edge_source_map[e]["r1"]/1000)})
                        start_id += 1
                        expand3Dpoint(line, 'StartPoint', edge_info['start'])
                        expand3Dpoint(line, 'EndPoint', edge_info['end'])
                        expand3Dpoint(line, 'IntermediatePoint', edge_info['mid'])
                    if count%7 == 3:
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
                    if count%7 == 4:
                        newY = float(min(edge_source_map[e]["y2"],edge_source_map[e]["y1"])) / 1000.0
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
                        line = ET.SubElement(CompositeCurve3D, "ocx:Line3D", attrib={"id": 'nplcid'+str(start_id),"refid": Yrefid,"parameter": str(edge_source_map[e]["d4"]/1000)})
                        start_id += 1
                        expand3Dpoint(line, 'StartPoint', edge_info['start'])
                        expand3Dpoint(line, 'EndPoint', edge_info['end'])
                    if count%7 == 5:
                        newX = float(edge_source_map[e]["x2"]) / 1000.0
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
                        line = ET.SubElement(CompositeCurve3D, "ocx:Line3D", attrib={"id": 'nplcid'+str(start_id),"refid": Xrefid,"parameter": str(edge_source_map[e]["d6"]/1000)})
                        start_id += 1
                        expand3Dpoint(line, 'StartPoint', edge_info['start'])
                        expand3Dpoint(line, 'EndPoint', edge_info['end'])
                    if count%7 == 6:
                        line = ET.SubElement(CompositeCurve3D, "ocx:CircumArc3D", attrib={"id": 'nplcid'+str(start_id),"radius":str(edge_source_map[e]["r2"]/1000)})
                        start_id += 1
                        expand3Dpoint(line, 'StartPoint', edge_info['start'])
                        expand3Dpoint(line, 'EndPoint', edge_info['end'])
                        expand3Dpoint(line, 'IntermediatePoint', edge_info['mid'])
                    if count%7 == 0:
                        newY = float(edge_source_map[e]["y2"]) / 1000.0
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
                        line = ET.SubElement(CompositeCurve3D, "ocx:Line3D", attrib={"id": 'nplcid'+str(start_id),"refid": Yrefid,"parameter": str(edge_source_map[e]["d7"]/1000)})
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

            
    # output_path = 'ocx_with_Z.3docx'
    _expand_ocx_qnames(ocxxml)
    ET.register_namespace("ocx", OCX_NS)
    ET.register_namespace("xsi", XSI_NS)
    ET.indent(ocxtree, space="  ", level=0)
    ocxtree.write(output_ocx, encoding="utf-8", xml_declaration=True)

if __name__ == "__main__":
    # pass

    input_igs = "dk2_sections_test.json"
    output_igs = "3_try_to_z_template_test.igs"
    # input_ocx = r'ocx_with_Y_324_v2.3docx'
    input_ocx = 'tmp.3docx'
    output_ocx = 'ocx_with_Z_test.3docx'
    with open("FR_info.json", 'r', encoding='utf-8') as f:
        bottom_fr = json.load(f)
    print(f"📌 Loaded {len(bottom_fr)} bottom_fr")
    with open("FR_info_top.json", 'r', encoding='utf-8') as f:
        top_fr = json.load(f)
    print(f"📌 Loaded {len(top_fr)} top_fr")

    bottom_list = []
    top_list = []
    for fr in bottom_fr:
        bottom_list.append(fr.get("X_sum"))
    for fr in top_fr:
        top_list.append(fr.get("X_sum"))
    bottom_list.sort()
    top_list.sort()

    make_ztemplate(input_igs, output_igs, input_ocx, output_ocx, bottom_list, top_list)
    # pass
    # # 确保存在 dk2_sections.json 文件，内容格式正确
    # edges, edge_source_map, new_edges = process_z_plane_workflow("dk2_sections.json", "try_to_z_template.igs")
    
    # chains = connect_edges_into_chains(edges+new_edges)


    # ocx_path = r'ocx_with_Y_324_v2.3docx'
    # ocxtree = ET.parse(ocx_path)  # 替换为你的文件名
    # ocxxml = ocxtree.getroot()  # 获取根节点


    # vessels = ocxxml.findall("ocx:Vessel", NS)
    # vessel = vessels[0]

    # # 容器--->坐标系
    # cs = vessel.findall("ocx:CoordinateSystem", NS)[0]
    # # 参考面
    # frametables = cs.findall("ocx:FrameTables", NS)[0]
    # xrefplanes = frametables.findall("ocx:XRefPlanes", NS)[0]
    # yrefplanes = frametables.findall("ocx:YRefPlanes", NS)[0]
    # zrefplanes = frametables.findall("ocx:ZRefPlanes", NS)[0]

    # # 初始化空字典
    # ref_dict = {}

    # # 遍历 X、Y、Z 三个 RefPlanes 容器
    # for container in [xrefplanes, yrefplanes, zrefplanes]:
    #     # 找出所有的 <ocx:RefPlane> 子节点
    #     for refplane in container.findall("ocx:RefPlane", NS):
    #         name = refplane.get('name')
    #         id_ = refplane.get('id')
    #         if name and id_:
    #             ref_dict[name] = id_
    
    # start_id = 30000
    
    # for chain in chains:
    #     # print(len(chain),"????")

    #     z1,z2 = get_edge_points(chain[0])
    #     z = min(z1.Z(),z2.Z())

    #     x1, x2 = get_edge_points(chain[0])
    #     x3, x4 = get_edge_points(chain[-1])
    #     x_min = min(x1.X(),x2.X(),x3.X(),x4.X())
    #     x_max = max(x1.X(),x2.X(),x3.X(),x4.X())
    #     # print(x_min,x_max)


    #     panel = ET.SubElement(vessel, "ocx:Panel", 
    #                                     attrib={"id": 'nplcid'+str(start_id), 
    #                                     "name":'PlatForm',
    #                                     "ocx:functiontype": 'PlatForm',
    #                                     "ocx:tightness": 'watertight'})
    #     start_id += 1
    #     ET.SubElement(panel, "Description").text = "ZPlatForm"
    #     newZ = float(z) / 1000.0
    #     refname = 'Z' + str(newZ)
    #     if refname in ref_dict:
    #         Zrefid = ref_dict[refname]
    #     else:
    #         Zrefid = 'nplcid'+str(start_id)
    #         start_id += 1
    #         plane = ET.SubElement(zrefplanes, "ocx:RefPlane", 
    #                             attrib={"id": Zrefid, "name": refname})
    #         ref_dict[refname] = Zrefid
    #         ET.SubElement(plane, "ocx:ReferenceLocation", attrib={"numericvalue": str(newZ),"unit":"Um"})
        
    #     newX1 = float(x_min) / 1000.0
    #     refname = 'X' + str(newX1)
    #     if refname in ref_dict:
    #         X1refid = ref_dict[refname]
    #     else:
    #         X1refid = 'nplcid'+str(start_id)
    #         start_id += 1
    #         plane = ET.SubElement(xrefplanes, "ocx:RefPlane", 
    #                             attrib={"id": X1refid, "name": refname})
    #         ref_dict[refname] = X1refid
    #         ET.SubElement(plane, "ocx:ReferenceLocation", attrib={"numericvalue": str(newX1),"unit":"Um"})

    #     newX2 = float(x_max) / 1000.0
    #     refname = 'X' + str(newX2)
    #     if refname in ref_dict:
    #         X2refid = ref_dict[refname]
    #     else:
    #         X2refid = 'nplcid'+str(start_id)
    #         start_id += 1
    #         plane = ET.SubElement(xrefplanes, "ocx:RefPlane", 
    #                             attrib={"id": X2refid, "name": refname})
    #         ref_dict[refname] = X2refid
    #         ET.SubElement(plane, "ocx:ReferenceLocation", attrib={"numericvalue": str(newX2),"unit":"Um"})

    #     # Z所在无限面
    #     UG = ET.SubElement(panel, "ocx:UnboundedGeometry")
    #     ET.SubElement(UG, "ocx:GridRef", 
    #                     attrib={"refid": Zrefid,
    #                     "ocx:refType": "ocx:GridRef"
    #                     })
        
    #     # 容器--->panel--->limitedby
    #     limited = ET.SubElement(panel, "ocx:LimitedBy")
    #     ET.SubElement(limited, "ocx:shellline", 
    #                 attrib={"refid": Zrefid,
    #                 "ocx:refType": "ocx:GridRef"
    #                 })
    #     ET.SubElement(limited, "ocx:GridRef", 
    #                 attrib={"refid": X1refid,
    #                 "ocx:refType": "ocx:GridRef"
    #                 })
    #     ET.SubElement(limited, "ocx:GridRef", 
    #                 attrib={"refid": X2refid,
    #                 "ocx:refType": "ocx:GridRef"
    #                 })
    #     CompositeCurve3D = ET.SubElement(limited, "ocx:CompositeCurve3D", attrib={'id': str(start_id)})
    #     start_id += 1
    #     wire_maker = BRepBuilderAPI_MakeWire()
    #     for e in chain:
    #         wire_maker.Add(e)
    #     wire = wire_maker.Wire()
    #     edges_info = []
    #     edges_info = extract_wire_info(wire)

    #     for edge_info in edges_info:
    #         if edge_info['type'] == "line":

    #             line = ET.SubElement(CompositeCurve3D, "ocx:Line3D", attrib={"id": 'nplcid'+str(start_id)})
    #             start_id += 1
    #             expand3Dpoint(line, 'StartPoint', edge_info['start'])
    #             expand3Dpoint(line, 'EndPoint', edge_info['end'])

    #         if edge_info['type'] == "arc":
    #             line = ET.SubElement(CompositeCurve3D, "ocx:CircumArc3D", attrib={"id": 'nplcid'+str(start_id)})
    #             start_id += 1
    #             expand3Dpoint(line, 'StartPoint', edge_info['start'])
    #             expand3Dpoint(line, 'EndPoint', edge_info['end'])
    #             expand3Dpoint(line, 'IntermediatePoint', edge_info['mid'])
        
    # output_path = 'ocx_with_Z.3docx'
    # ET.indent(ocxtree, space="  ", level=0)
    # ocxtree.write(output_path, encoding="utf-8", xml_declaration=True)
