from OCC.Core.IGESControl import IGESControl_Reader, IGESControl_Writer
from OCC.Core.TopExp import TopExp_Explorer
from OCC.Core.TopAbs import TopAbs_EDGE
from OCC.Core.BRep import BRep_Tool, BRep_Builder
from OCC.Core.gp import gp_Pnt
from OCC.Core.BRepBuilderAPI import BRepBuilderAPI_MakeEdge, BRepBuilderAPI_MakeWire
from OCC.Core.BRepAdaptor import BRepAdaptor_Curve
from OCC.Core.GeomAPI import GeomAPI_PointsToBSpline
from OCC.Core.TColgp import TColgp_Array1OfPnt
from OCC.Core.TopoDS import topods, TopoDS_Compound
import math
import json
from OCC.Core.Interface import Interface_Static
from Z_template import dk1_oval 
import xml.etree.ElementTree as ET
from OCC.Core.GeomAbs import GeomAbs_Line, GeomAbs_Circle, GeomAbs_Ellipse
import os
import time
OCX_NS = "http://data.dnvgl.com/Schemas/ocxXMLSchema"
XSI_NS = "http://www.w3.org/2001/XMLSchema-instance"
ET.register_namespace('ocx', OCX_NS)
ET.register_namespace("xsi", XSI_NS)
NS = {"ocx": OCX_NS, "xsi": XSI_NS}
# TARGET_X = 334800
# TARGET_X_1 = 77700
# TARGET_X = 336550
# TARGET_X_1 = 75750
TOL = 1e-2

def load_json(path):
    with open(path, 'r', encoding='utf-8') as f:
        return json.load(f)

# 读取IGES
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

# 利用json文件信息构建初始的模板曲线
def process_groups_to_iges(groups, cangkouweo_z, y_max):

    writer = IGESControl_Writer()
    Interface_Static.SetCVal("write.iges.unit", "MM")
    edge_source_map = {}
    call_index = 0
    z = cangkouweo_z
    y = y_max - 20 # 待确认
    edges = []

    for group in groups:
        x_min, x_max = group["yz_x"]
        shape = dk1_oval.make_dk2(z, y, y, x_min, x_max, d2=0, d7=0)
        call_index += 1
        for e in edges_from_wire(shape):
            edges.append(e)
            edge_source_map[e] = {
            "template": "dk1_oval",
            "call_index": call_index,
            "z0": z,
            "y1": y,
            "y2": y,
            "x1": x_min,
            "x2": x_max,
            "d1": 2300, 
            "d2": 0, 
            "d3": 20, 
            "d4": 600, 
            "d5": 1950, 
            "d6": 20, 
            "d7": 0, 
            "d8": 2300,
            "r11": 900, 
            "r12": 550,
            "r21": 900, 
            "r22":550
        }
        
    return edges, edge_source_map
# 获取edge端点
def get_edge_points(edge):

    curve, first, last = BRep_Tool.Curve(edge)

    p1 = curve.Value(first)
    p2 = curve.Value(last)

    return p1, p2


# 判断是否为x方向直线
def is_x_line(p1, p2):

    dx = p2.X() - p1.X()
    dy = p2.Y() - p1.Y()
    dz = p2.Z() - p1.Z()

    if abs(dy) < TOL and abs(dz) < TOL and abs(dx) > TOL:
        return True

    return False

def is_connected(point, edges, current_edge):

    for e in edges:
        if e.IsSame(current_edge):
            continue
        p1, p2 = get_edge_points(e)

        if point.Distance(p1)<TOL:
            '''print(p1.X(),p1.Y(),p1.Z())
            print(p2.X(),p2.Y(),p2.Z())'''
            return True
        if point.Distance(p2)<TOL:
            '''print(p1.X(),p1.Y(),p1.Z())
            print(p2.X(),p2.Y(),p2.Z())'''
            return True
    return False
def get_right_points(p1, p2):
    if p1.X()>p2.X():
        return p1,p2
    else:
        return p2,p1

# 延伸x方向直线
def extend_x_lines(edges, edge_source_map ,start, end):

    # new_edges = []

    for i, e in enumerate(edges):

        p1, p2 = get_edge_points(e)

        if not is_x_line(p1, p2):
            # new_edges.append(e)
            continue

        right, left = get_right_points(p1, p2)
        y = right.Y()
        z = right.Z()
        if is_connected(right, edges, e):
            '''if left.X()!=88000 and left.X()!=89300: # 特判
                new_edges.append(e)'''

            # new_edges.append(e) 
            continue
        '''y = right.Y()
        z = right.Z()'''
        nearest_x = end

        for e_1 in edges:
            q1, q2 = get_edge_points(e_1)
            for q in [q1, q2]:

                if abs(q.Y() - y) < TOL and abs(q.Z() - z) < TOL:

                    if q.X() > right.X():
                        nearest_x = min(nearest_x, q.X())

        new_end = gp_Pnt(nearest_x, y, z)

        new_edge = BRepBuilderAPI_MakeEdge(left, new_end).Edge()

        # new_edges.append(new_edge)
        edges[i] = new_edge
        edge_source_map[new_edge] = edge_source_map[e]
        del edge_source_map[e]
        for e_2 in edges:
            if edge_source_map[e_2]["call_index"] == edge_source_map[new_edge]["call_index"]:
                edge_source_map[e_2]["d8"] = new_end.X() - edge_source_map[e_2]["x2"]
            # if e_1 == new_edge:
            #     print("!!!!!!!!!!!!!!!")
            #     time.sleep(10000)
        

    for i_1,e_3 in enumerate(edges):

        p1, p2 = get_edge_points(e_3)
        
        if not is_x_line(p1, p2):
            continue
        
        right, left = get_right_points(p1, p2)
        y = right.Y()
        z = right.Z()
        if not is_connected(left, edges, e_3):

                new_start = gp_Pnt(start, y, z)

                new_edge = BRepBuilderAPI_MakeEdge(new_start, right).Edge()
                edges[i_1] = new_edge
                # new_edges.append(new_edge)
                edge_source_map[new_edge] = edge_source_map[e_3]
                del edge_source_map[e_3]
                for e_4 in edges:
                    if edge_source_map[e_4]["call_index"] == edge_source_map[new_edge]["call_index"]:
                        edge_source_map[e_4]["d1"] = edge_source_map[e_4]["x1"]-new_start.X()

    return edges, edge_source_map


# 写IGES
def write_iges(edges, output_path):

    builder = BRep_Builder()
    comp = TopoDS_Compound()
    builder.MakeCompound(comp)

    for e in edges:
        builder.Add(comp, e)

    writer = IGESControl_Writer()
    writer.AddShape(comp)
    writer.Write(output_path)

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

    elif curve.GetType() == GeomAbs_Ellipse:
        mid_param = (start_param + end_param) / 2
        mid_pnt = curve.Value(mid_param)
        if reverse:
            # 圆弧反转：start/end 交换，mid 不变但实际路径反了
            # 我们仍用原 mid，路径由 start→mid→end 定义
            pass
        return {
            "type": "EllipticArc",
            "start": point_to_list(start_pnt),
            "end": point_to_list(end_pnt),
            "mid": point_to_list(mid_pnt)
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

    data = []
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
        json.dump(data, f, indent=4, ensure_ascii=False)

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


# The OCX consumer used by the hatch workflow does not accept the
# elliptical-arc member in a ``CompositeCurve3D``. Keep the conversion
# settings in one place so every generated ellipse follows the v8 NURBS
# representation.
EDGE_BSPLINE_DEGREE = 3
EDGE_BSPLINE_SAMPLES = 500
EDGE_BSPLINE_TOLERANCE = 1e-6


def edge_to_bspline(
    edge,
    *,
    start=None,
    end=None,
    samples=EDGE_BSPLINE_SAMPLES,
    degree=EDGE_BSPLINE_DEGREE,
    tolerance=EDGE_BSPLINE_TOLERANCE,
):
    """Fit one OCC edge to a degree-three BSpline.

    ``start`` and ``end`` are optional points in the workflow's output
    units (metres, despite the OCX ``Um`` label).  They are used only to
    orient the sampled poles consistently with the surrounding wire.
    The geometry itself remains in OCC millimetres while fitting.
    """

    if samples < degree + 1:
        raise ValueError("samples must be at least degree + 1")

    # Match the v8 extraction path: use the geometric curve and parameter
    # range carried by this concrete edge, without performing an intersection.
    curve, first, last = BRep_Tool.Curve(edge)
    if curve is None:
        raise ValueError("edge has no geometric curve")
    first = float(first)
    last = float(last)
    if not (math.isfinite(first) and math.isfinite(last)):
        raise ValueError("edge has a non-finite parameter range")

    points = []
    for i in range(samples):
        u = first + (last - first) * i / (samples - 1)
        point = curve.Value(u)
        # A repeated endpoint can make the OCC fitter reject a short edge.
        if not points or point.Distance(points[-1]) > 1e-9:
            points.append(point)

    if len(points) < degree + 1:
        raise ValueError("edge does not provide enough distinct sample points")

    # ``extract_wire_info`` reports points after applying the chain's
    # orientation.  Reverse the pole order when the underlying edge uses
    # the opposite orientation.  edge_info points are already divided by
    # 1000, so convert them back to OCC millimetres for this comparison.
    if start is not None and end is not None:
        start_pnt = gp_Pnt(*(float(value) * 1000.0 for value in start))
        end_pnt = gp_Pnt(*(float(value) * 1000.0 for value in end))
        forward_error = (
            points[0].Distance(start_pnt)
            + points[-1].Distance(end_pnt)
        )
        reverse_error = (
            points[-1].Distance(start_pnt)
            + points[0].Distance(end_pnt)
        )
        if reverse_error < forward_error:
            points.reverse()

    poles = TColgp_Array1OfPnt(1, len(points))
    for index, point in enumerate(points, start=1):
        poles.SetValue(index, point)

    fitter = GeomAPI_PointsToBSpline(
        poles,
        degree,
        degree,
        0,
        tolerance,
    )
    curve = fitter.Curve()
    if curve is None:
        raise RuntimeError("failed to fit BSpline control points for edge")
    return curve


def append_edge_bspline_to_composite(
    composite,
    edge,
    element_id,
    *,
    start=None,
    end=None,
    samples=EDGE_BSPLINE_SAMPLES,
    degree=EDGE_BSPLINE_DEGREE,
    tolerance=EDGE_BSPLINE_TOLERANCE,
):
    """Append one edge as an OCX ``NURBS3D`` member.

    The element layout intentionally mirrors
    ``nurbs_ocxv8.append_bspline_curve_to_panel``: properties, a full knot
    vector, and weighted control points containing ``Point3D`` children.
    Coordinates are converted from OCC millimetres to the existing OCX
    ``Um``/model-unit convention by dividing by 1000.
    """

    curve = edge_to_bspline(
        edge,
        start=start,
        end=end,
        samples=samples,
        degree=degree,
        tolerance=tolerance,
    )

    nb_poles = curve.NbPoles()
    full_knots = []
    for knot_index in range(1, curve.NbKnots() + 1):
        # Preserve the fitted BSpline's actual knot values and multiplicity;
        # this keeps the serialized curve mathematically consistent while
        # retaining the v8 XML layout.
        full_knots.extend(
            [curve.Knot(knot_index)] * curve.Multiplicity(knot_index)
        )

    nurbs = ET.SubElement(
        composite,
        "ocx:NURBS3D",
        attrib={"id": str(element_id)},
    )
    ET.SubElement(
        nurbs,
        "ocx:NURBSproperties",
        attrib={
            "degree": str(curve.Degree()),
            "numCtrlPts": str(nb_poles),
            "numKnots": str(len(full_knots)),
        },
    )
    ET.SubElement(
        nurbs,
        "ocx:KnotVector",
        attrib={
            "value": " ".join(f"{value:.12g}" for value in full_knots)
        },
    )

    control_points = ET.SubElement(nurbs, "ocx:ControlPtList")
    for pole_index in range(1, nb_poles + 1):
        point = curve.Pole(pole_index)
        control_point = ET.SubElement(
            control_points,
            "ocx:ControlPoint",
            attrib={"weight": "1"},
        )
        point_3d = ET.SubElement(control_point, "ocx:Point3D")
        ET.SubElement(
            point_3d,
            "ocx:X",
            attrib={"numericvalue": str(point.X() / 1000.0), "unit": "Um"},
        )
        ET.SubElement(
            point_3d,
            "ocx:Y",
            attrib={"numericvalue": str(point.Y() / 1000.0), "unit": "Um"},
        )
        ET.SubElement(
            point_3d,
            "ocx:Z",
            attrib={"numericvalue": str(point.Z() / 1000.0), "unit": "Um"},
        )

    return nurbs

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

def extend_edges_pipeline(json_path, output_igs, input_ocx, output_ocx, y_max, cangkouwei_z, data_root, start, end):

    # edges = read_iges_edges(input_igs)
    groups = load_json(json_path)

    edges, edge_source_map = process_groups_to_iges(groups, cangkouwei_z, y_max)

    new_edges, edge_source_map = extend_x_lines(edges, edge_source_map, start, end)

    chains = connect_edges_into_chains(new_edges)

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
    panel = ET.SubElement(vessel, "ocx:Panel", 
                                        attrib={"id": 'nplcid'+str(start_id), 
                                        "name":'Y'+str(int(y_max)),
                                        "ocx:functiontype": 'CoamingPanel',
                                        "ocx:tightness": 'watertight'})
    start_id += 1
    ET.SubElement(panel, "Description").text = "CoamingPanel"
    from hatch_coaming_y import create_rect_face, export_face_to_igs
    face = create_rect_face(
        axis="y",
        value=y_max,

        x_min=start,
        x_max=end,

        y_min=0,      # y方向参数不会被使用
        y_max=0,

        z_min=0,
        z_max=cangkouwei_z
    )


    export_face_to_igs(
        face,
        os.path.join(data_root, "hatch_coaming_y23100.igs")
    )
    from cut_faces_by_section import cut_face, get_faces_from_compound

    result = cut_face(os.path.join(data_root, "hatch_coaming_y23100.igs"), os.path.join(data_root, "7_refined_maindeck.igs"), os.path.join(data_root, "hatch_coaming_y.igs"), True)

    #　faces = get_faces_from_compound(result)
    from get_boundary import get_face_boundary_xyz

    points = get_face_boundary_xyz(os.path.join(data_root, "hatch_coaming_y.igs"))
    min_x = None
    max_x = None
    min_z = None
    max_z = None
    for p in points:
        if min_x==None:
            min_x = p[0]
        else:
            min_x = min(min_x, p[0])
        if max_x==None:
            max_x = p[0]
        else:
            max_x = max(max_x, p[0])
        if min_z==None:
            min_z = p[2]
        else:
            min_z = min(min_z, p[2])
        if max_z==None:
            max_z = p[2]
        else:
            max_z = max(max_z, p[2])
        
    newZ1 = float(min_z) / 1000.0
    
    refname = 'Z' + str(newZ1)
    if refname in ref_dict:
        Z1refid = ref_dict[refname]
    else:
        Z1refid = 'nplcid'+str(start_id)
        start_id += 1
        plane = ET.SubElement(zrefplanes, "ocx:RefPlane", 
                            attrib={"id": Z1refid, "name": refname})
        ref_dict[refname] = Z1refid
        ET.SubElement(plane, "ocx:ReferenceLocation", attrib={"numericvalue": str(newZ1),"unit":"Um"})

    newZ2 = float(max_z) / 1000.0
    
    refname = 'Z' + str(newZ2)
    if refname in ref_dict:
        Z2refid = ref_dict[refname]
    else:
        Z2refid = 'nplcid'+str(start_id)
        start_id += 1
        plane = ET.SubElement(zrefplanes, "ocx:RefPlane", 
                            attrib={"id": Z2refid, "name": refname})
        ref_dict[refname] = Z2refid
        ET.SubElement(plane, "ocx:ReferenceLocation", attrib={"numericvalue": str(newZ2),"unit":"Um"})

    newX1 = float(min_x) / 1000.0
    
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

    newX2 = float(max_x) / 1000.0
    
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

    newY1 = float(y_max) / 1000.0
    
    refname = 'Y' + str(newY1)
    if refname in ref_dict:
        Y1refid = ref_dict[refname]
    else:
        Y1refid = 'nplcid'+str(start_id)
        start_id += 1
        plane = ET.SubElement(yrefplanes, "ocx:RefPlane", 
                            attrib={"id": Y1refid, "name": refname})
        ref_dict[refname] = Y1refid
        ET.SubElement(plane, "ocx:ReferenceLocation", attrib={"numericvalue": str(newY1),"unit":"Um"})

    # Y所在无限面
    UG = ET.SubElement(panel, "ocx:UnboundedGeometry")
    ET.SubElement(UG, "ocx:GridRef", 
                    attrib={"refid": Y1refid,
                    "ocx:refType": "ocx:GridRef"
                    })
    
    # 容器--->panel--->limitedby
    limited = ET.SubElement(panel, "ocx:LimitedBy")
    ET.SubElement(limited, "ocx:GridRef", 
                attrib={"refid": Z1refid,
                "ocx:refType": "ocx:GridRef"
                })
    ET.SubElement(limited, "ocx:GridRef", 
                attrib={"refid": Z2refid,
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
                                        "ocx:functiontype": 'CoamingPanel',
                                        "ocx:tightness": 'watertight'})
        start_id += 1
        ET.SubElement(panel, "Description").text = "CoamingPanel"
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
        y = y_max -20 +950 #　这里是在hatch.xlsx中的一些參數
        newY = float(y) / 1000.0
        refname = 'Y' + str(newY)
        if refname in ref_dict:
            Yrefid = ref_dict[refname]
        else:
            Yrefid = 'nplcid'+str(start_id)
            start_id += 1
            plane = ET.SubElement(yrefplanes, "ocx:RefPlane", 
                                attrib={"id": Yrefid, "name": refname})
            ref_dict[refname] = Yrefid
            ET.SubElement(plane, "ocx:ReferenceLocation", attrib={"numericvalue": str(newY),"unit":"Um"})
        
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
        ET.SubElement(limited, "ocx:GridRef", 
                    attrib={"refid": Yrefid,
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

        for i, edge_info in enumerate(edges_info):
            # print('*' * 50)
            # print(i, edge_info)
            e = ordered_chain[i]

            if template == None:
                template = edge_source_map[e]["template"]
                count = 1
            elif template == edge_source_map[e]["template"]:
                count += 1
            else:
                template = edge_source_map[e]["template"]
                count = 1
            if template == "dk1_oval":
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
                    append_edge_bspline_to_composite(
                        outercontour,
                        e,
                        'nplcid' + str(start_id),
                        start=edge_info['start'],
                        end=edge_info['end'],
                    )
                    start_id += 1
                    line = ET.SubElement(CompositeCurve3D, "ocx:EllipticArc3D", attrib={"id": 'nplcid'+str(start_id),"MajorRadius":str(edge_source_map[e]["r11"]/1000),"MinorRadius":str(edge_source_map[e]["r12"]/1000)})
                    start_id += 1
                    expand3Dpoint(line, 'StartPoint', edge_info['start'])
                    expand3Dpoint(line, 'EndPoint', edge_info['end'])
                    expand3Dpoint(line, 'IntermediatePoint', edge_info['mid'])
                    node = ET.SubElement(line, "ocx:Center")
                    ET.SubElement(node, "ocx:X", attrib={"numericvalue": str(edge_info['start'][0]), "unit":"Um"})
                    ET.SubElement(node, "ocx:Y", attrib={"numericvalue": str(edge_info['end'][1]), "unit":"Um"})
                    ET.SubElement(node, "ocx:Z", attrib={"numericvalue": str(edge_info['start'][2]), "unit":"Um"})
                    ET.SubElement(line, "ocx:MajorAxis", attrib={"x":  str(1),"y":str(0),"z":str(0)})
                    ET.SubElement(line, "ocx:MinorAxis", attrib={"x":  str(0),"y":str(1),"z":str(0)})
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
                    append_edge_bspline_to_composite(
                        outercontour,
                        e,
                        'nplcid' + str(start_id),
                        start=edge_info['start'],
                        end=edge_info['end'],
                    )
                    start_id += 1
                    line = ET.SubElement(CompositeCurve3D, "ocx:EllipticArc3D", attrib={"id": 'nplcid'+str(start_id),"MajorRadius":str(edge_source_map[e]["r21"]/1000),"MinorRadius":str(edge_source_map[e]["r22"]/1000)})
                    start_id += 1
                    expand3Dpoint(line, 'StartPoint', edge_info['start'])
                    expand3Dpoint(line, 'EndPoint', edge_info['end'])
                    expand3Dpoint(line, 'IntermediatePoint', edge_info['mid'])
                    node = ET.SubElement(line, "ocx:Center")
                    ET.SubElement(node, "ocx:X", attrib={"numericvalue": str(edge_info['end'][0]), "unit":"Um"})
                    ET.SubElement(node, "ocx:Y", attrib={"numericvalue": str(edge_info['start'][1]), "unit":"Um"})
                    ET.SubElement(node, "ocx:Z", attrib={"numericvalue": str(edge_info['start'][2]), "unit":"Um"})
                    ET.SubElement(line, "ocx:MajorAxis", attrib={"x":  str(1),"y":str(0),"z":str(0)})
                    ET.SubElement(line, "ocx:MinorAxis", attrib={"x":  str(0),"y":str(1),"z":str(0)})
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
    ET.indent(ocxtree, space="  ", level=0)
    ocxtree.write(output_ocx, encoding="utf-8", xml_declaration=True)

    write_iges(new_edges, output_igs)

    print("完成边延伸 ->", output_igs)

if __name__ == "__main__":

    extend_edges_pipeline("dk2_sections.json", "z_maindeck.igs", "tmp.3docx", "hatch_coaming.3docx")
