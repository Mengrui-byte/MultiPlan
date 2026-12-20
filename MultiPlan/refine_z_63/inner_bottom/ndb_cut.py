from OCC.Core.gp import gp_Pnt, gp_Vec, gp_Lin, gp_Dir
from OCC.Core.BRepBuilderAPI import (
    BRepBuilderAPI_MakeEdge,
    BRepBuilderAPI_MakeWire,
    BRepBuilderAPI_MakeFace,
    BRepBuilderAPI_MakeVertex
)
from OCC.Core.BRepPrimAPI import BRepPrimAPI_MakePrism
from OCC.Core.BRepAlgoAPI import BRepAlgoAPI_Splitter
from OCC.Core.BRepExtrema import BRepExtrema_DistShapeShape
from OCC.Core.TopExp import TopExp_Explorer 
from OCC.Core.TopAbs import TopAbs_FACE, TopAbs_EDGE, TopAbs_VERTEX
from OCC.Core.IGESControl import IGESControl_Writer, IGESControl_Reader 
from OCC.Core.Interface import Interface_Static
from OCC.Core.TopoDS import topods, TopoDS_Compound, TopoDS_Wire, TopoDS_Face
from OCC.Core.BRep import BRep_Builder, BRep_Tool
from OCC.Core.BRepGProp import brepgprop
from OCC.Core.GProp import GProp_GProps
from OCC.Core.TopTools import TopTools_ListOfShape
from OCC.Core.BRepAdaptor import BRepAdaptor_Curve 
from OCC.Core.BRepAlgoAPI import BRepAlgoAPI_Section
from OCC.Core.BRepBuilderAPI import BRepBuilderAPI_MakeWire
import time
import xml.etree.ElementTree as ET
from OCC.Core.GeomAbs import GeomAbs_Line, GeomAbs_Circle
from OCC.Core.BRepAdaptor import BRepAdaptor_Curve
OCX_NS = "http://data.dnvgl.com/Schemas/ocxXMLSchema"
XSI_NS = "http://www.w3.org/2001/XMLSchema-instance"
ET.register_namespace('ocx', OCX_NS)
ET.register_namespace("xsi", XSI_NS)
NS = {"ocx": OCX_NS, "xsi": XSI_NS}
TOL = 1e-2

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
    
def expand3Dpoint(line, name, point):
    node = ET.SubElement(line, 'ocx:'+ name)

    ET.SubElement(node, "ocx:X", attrib={"numericvalue": str(point[0]), "unit":"Um"})
    ET.SubElement(node, "ocx:Y", attrib={"numericvalue": str(point[1]), "unit":"Um"})
    ET.SubElement(node, "ocx:Z", attrib={"numericvalue": str(point[2]), "unit":"Um"})

def read_iges_edges(file_path):
    """
    从IGES文件中读取所有edges
    """
    reader = IGESControl_Reader()
    status = reader.ReadFile(file_path)
    
    if status != 1:
        raise ValueError(f"无法读取IGES文件: {file_path}, 状态码: {status}")
    
    reader.TransferRoots()
    shape = reader.OneShape()
    
    # 提取所有edges
    edges = []
    explorer = TopExp_Explorer(shape, TopAbs_EDGE)
    while explorer.More():
        edge = topods.Edge(explorer.Current())
        edges.append(edge)
        explorer.Next()
    
    print(f"从IGES文件中读取了 {len(edges)} 条 edge(s)")
    return edges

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

def get_edge_points(edge):
    curve, first, last = BRep_Tool.Curve(edge)
    p1 = curve.Value(first)
    p2 = curve.Value(last)
    return p1, p2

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
            # print(deg1,deg2)
            # time.sleep(1000)
            if deg1 == 1:
                start_edge = edge
                start_point_key = k1
                start_is_p1 = True
                # print(p1.X(),p1.Y(),p1.Z())
                # print("p1")
                # time.sleep(1000)
                break
            elif deg2 == 1:
                start_edge = edge
                start_point_key = k2
                start_is_p1 = False
                # print(p2.X(),p2.Y(),p2.Z())
                # print("p2")
                # time.sleep(1000)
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
            chain.append(start_edge.Reversed())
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
                chain.append(next_edge.Reversed())
            else:
                chain.append(next_edge)

            unvisited_edges.remove(next_edge)
            curr_key = next_curr_key

        chains.append(chain)
        wire_maker = BRepBuilderAPI_MakeWire()
        for e in chain:
            wire_maker.Add(e)
            p1,p2 = get_edge_endpoints(e)
            print(p1.X(),p1.Y(),p1.Z())
            print(p2.X(),p2.Y(),p2.Z())
            print("++++++++++++++++++++++++++++++++++++++++++++")
        wire = wire_maker.Wire()

    return wire
########################################################################   
def read_iges_file(file_path):
    """
    读取 IGS 文件，返回所有形状
    """
    reader = IGESControl_Reader()
    status = reader.ReadFile(file_path)
    
    if status != 1:  # IFSelect_RetDone = 1
        raise RuntimeError(f"无法读取 IGS 文件: {file_path}")
    
    reader.TransferRoots()
    shape = reader.OneShape()
    return shape


def get_faces_from_shape(shape):
    """
    从形状中提取所有面
    """
    faces = []
    explorer = TopExp_Explorer(shape, TopAbs_FACE)
    while explorer.More():
        face = topods.Face(explorer.Current())
        faces.append(face)
        explorer.Next()

    if len(faces) == 0:
        raise RuntimeError("IGS 文件中未找到任何面")
    elif len(faces) == 1:
        face = faces[0]
        print(f"成功读取 1 个面")
    else:
        # 如果有多个面，选择面积最大的作为目标面
        print(f"找到 {len(faces)} 个面，选择面积最大的")
        max_area = 0
        face = None
        for f in faces:
            props = GProp_GProps()
            brepgprop.SurfaceProperties(f, props)
            area = props.Mass()
            if area > max_area:
                max_area = area
                face = f
        print(f"选择的面面积: {max_area:.2f}")
    
    return faces

def get_edge_endpoints(edge):
    """获取边的两个端点"""
    curve_adaptor = BRepAdaptor_Curve(edge)
    u1 = curve_adaptor.FirstParameter()
    u2 = curve_adaptor.LastParameter()
    p1 = curve_adaptor.Value(u1)
    p2 = curve_adaptor.Value(u2)
    return p1, p2

def get_face_boundary_edges(face):
    edges = []
    explorer = TopExp_Explorer(face, TopAbs_EDGE)
    while explorer.More():
        edges.append(topods.Edge(explorer.Current()))
        explorer.Next()
    return edges

def point_on_edge(point, edge, tol=1e-6):
    """判断点是否在边上（容差范围内）"""
    vertex_maker = BRepBuilderAPI_MakeVertex(point)
    vertex = vertex_maker.Vertex()
    
    dist_calc = BRepExtrema_DistShapeShape()
    dist_calc.LoadS1(vertex)
    dist_calc.LoadS2(edge)
    dist_calc.Perform()
    
    if dist_calc.IsDone() and dist_calc.NbSolution() > 0:
        return dist_calc.Value() < tol
    return False


def point_on_any_edge(point, edges, tol=1e-6):
    """判断点是否在任意一条边上"""
    for edge in edges:
        if point_on_edge(point, edge, tol):
            return True, edge
    return False, None


def extend_edge_to_intersection_y_positive(endpoint, face_edges, max_length=10000):
    """
    从 endpoint 沿 +Y 延长，与 face_edges 求真实交点
    """

    # -----------------------------
    # 1️⃣ 构造"有限长度"的延长线
    # -----------------------------
    direction = gp_Dir(0, 1, 0)
    vec = gp_Vec(direction) * max_length
    end_point = endpoint.Translated(vec)

    line_edge = BRepBuilderAPI_MakeEdge(endpoint, end_point).Edge()

    intersections = []

    # -----------------------------
    # 2️⃣ 与每条边做 Section（真实求交）
    # -----------------------------
    for edge in face_edges:

        section = BRepAlgoAPI_Section(line_edge, edge)
        section.ComputePCurveOn1(False)
        section.Approximation(True)
        section.Build()

        if not section.IsDone():
            continue

        # -----------------------------
        # 3️⃣ 提取交点（Vertex）
        # -----------------------------
        explorer = TopExp_Explorer(section.Shape(), TopAbs_VERTEX)

        while explorer.More():
            vertex = explorer.Current()
            pnt = BRep_Tool.Pnt(vertex)

            # -----------------------------
            # 4️⃣ 方向过滤（只要 +Y）
            # -----------------------------
            if pnt.Y() > endpoint.Y() + 1e-6:
                dist = endpoint.Distance(pnt)
                intersections.append((dist, pnt))

            explorer.Next()

    # -----------------------------
    # 5️⃣ 选最近交点
    # -----------------------------
    if not intersections:
        return None

    intersections.sort(key=lambda x: x[0])
    return intersections[0][1]

def extend_edge_to_intersection_x_positive(endpoint, face_edges, max_length=10000):
    """
    从 endpoint 沿 -x 延长，与 face_edges 求真实交点
    """

    # -----------------------------
    # 1️⃣ 构造"有限长度"的延长线
    # -----------------------------
    direction = gp_Dir(-1, 0, 0)
    vec = gp_Vec(direction) * max_length
    end_point = endpoint.Translated(vec)

    line_edge = BRepBuilderAPI_MakeEdge(endpoint, end_point).Edge()

    intersections = []

    # -----------------------------
    # 2️⃣ 与每条边做 Section（真实求交）
    # -----------------------------
    for edge in face_edges:

        section = BRepAlgoAPI_Section(line_edge, edge)
        section.ComputePCurveOn1(False)
        section.Approximation(True)
        section.Build()

        if not section.IsDone():
            continue

        # -----------------------------
        # 3️⃣ 提取交点（Vertex）
        # -----------------------------
        explorer = TopExp_Explorer(section.Shape(), TopAbs_VERTEX)

        while explorer.More():
            vertex = explorer.Current()
            pnt = BRep_Tool.Pnt(vertex)

            # -----------------------------
            # 4️⃣ 方向过滤（只要 -X）
            # -----------------------------
            if pnt.X() < endpoint.X() - 1e-6:
                dist = endpoint.Distance(pnt)
                intersections.append((dist, pnt))

            explorer.Next()

    # -----------------------------
    # 5️⃣ 选最近交点
    # -----------------------------
    if not intersections:
        return None

    intersections.sort(key=lambda x: x[0])
    return intersections[0][1]


def extend_wire_to_face_boundaries(wire, face, tol=1e-6):
    """
    将wire的端点延长到face的边界上（如果不在边界上）
    返回新的wire
    """
    # 获取wire的所有边
    wire_edges = []
    explorer = TopExp_Explorer(wire, TopAbs_EDGE)
    while explorer.More():
        wire_edges.append(topods.Edge(explorer.Current()))
        explorer.Next()
    
    if len(wire_edges) == 0:
        return wire
    
    # 获取face的边界边
    face_edges = get_face_boundary_edges(face)
    # 添加两条特殊的边界边
    # for e in face_edges:
    #     p1,p2 = get_edge_endpoints(e)
    #     if p1.Y()==0 and p2.Y()==0:
    #         wire_edges.append(e)
    #         print("??????????")
    #     if p1.X()==77700 and p2.X()==77700:
    #         wire_edges.append(e)
    #         print("!!!!!!!!!!!")

    print(f"Face 有 {len(face_edges)} 条边界边")
    
    # 找度为1的顶点（只连一条边的顶点）= 自由端点
    # 使用点坐标统计
    point_degrees = {}
    edge_endpoints = []  # 存储每条边的 (p1, p2, edge)
    
    for edge in wire_edges:
        p1, p2 = get_edge_endpoints(edge)
        edge_endpoints.append((p1, p2, edge))
        
        for p in [p1, p2]:
            key = (round(p.X(), 3), round(p.Y(), 3), round(p.Z(), 3))
            point_degrees[key] = point_degrees.get(key, 0) + 1
    
    # 找度为1的点（端点）
    endpoints = []  # (point, edge, is_start, point_key)
    seen = set()
    
    for p1, p2, edge in edge_endpoints:
        for p, is_start in [(p1, True), (p2, False)]:
            key = (round(p.X(), 6), round(p.Y(), 6), round(p.Z(), 6))
            
            if point_degrees.get(key, 0) == 1 and key not in seen:
                seen.add(key)
                endpoints.append((p, edge, is_start, key))
    
    print(f"找到 {len(endpoints)} 个自由端点")
    
    # 处理每个端点
    new_segments = []  # 需要添加的延长线段
    
    for i, (endpoint, edge, is_start, pkey) in enumerate(endpoints):
        # 检查是否在face边界上
        on_edge, _ = point_on_any_edge(endpoint, face_edges, tol)
        
        if on_edge:
            print(f"  端点 {i}: ({endpoint.X():.2f}, {endpoint.Y():.2f}, {endpoint.Z():.2f}) 已在边界上，无需延长")
        else:
            print(f"  端点 {i}: ({endpoint.X():.2f}, {endpoint.Y():.2f}, {endpoint.Z():.2f}) 不在边界上，需要延长")
            
            # 找边的另一个端点，确定延长方向
            p1, p2 = get_edge_endpoints(edge)
            other_point = p2 if is_start else p1
            
            # 延长到边界,但需要优化
            if abs(p1.Y()-p2.Y())>1:
                new_point = extend_edge_to_intersection_y_positive(endpoint, face_edges)
            if abs(p1.X()-p2.X())>1:
                new_point = extend_edge_to_intersection_x_positive(endpoint, face_edges)
            
            if new_point is None:
                print(f"    警告：未能找到交点，跳过此端点")
                continue
                
            print(f"    延长到: ({new_point.X():.2f}, {new_point.Y():.2f}, {new_point.Z():.2f})")
            # new_point.SetY(6000)
            # print(f"    延长到: ({new_point.X():.2f}, {new_point.Y():.2f}, {new_point.Z():.2f})")
            # 检查是否真的延长了
            if not endpoint.IsEqual(new_point, 1e-6):
                new_segments.append((other_point, new_point))
    
    # 如果没有需要延长的，直接返回原wire
    if len(new_segments) == 0:
        print("无需延长，返回原wire")
        return wire
    
    # 重构wire：添加延长线段
    wire_maker = BRepBuilderAPI_MakeWire()
    
    # 先添加原wire的所有边(除了延长边)
    edges = []
    for edge in wire_edges:
        Flag = False
        p1, p2 = get_edge_endpoints(edge)
        for i, (endpoint, e, is_start, pkey) in enumerate(endpoints):
            if p1.Distance(endpoint)<1e-4 or p2.Distance(endpoint)<1e-4:
                Flag = True
        if Flag == False:
            wire_maker.Add(edge)
            edges.append(edge)
        # print("!!!!!!!!!!!!!!!!!!!!!!!!!!!!!")
    
    # 添加延长边
    for (start_p, end_p) in new_segments:
        if start_p.X()>end_p.X():
            extend_edge = BRepBuilderAPI_MakeEdge(end_p, start_p).Edge()
        else:
            extend_edge = BRepBuilderAPI_MakeEdge(start_p, end_p).Edge()
        wire_maker.Add(extend_edge)
        edges.append(extend_edge)
        print(f"  添加延长边: ({start_p.X():.2f}, {start_p.Y():.2f}) -> ({end_p.X():.2f}, {end_p.Y():.2f})")

    #　添加特殊边界
    # for (start_p, end_p) in new_segments:
    #     if start_p.Y()==end_p.Y():
    #         # wire_maker.Add(BRepBuilderAPI_MakeEdge(gp_Pnt(334800,0,end_p.Z()),gp_Pnt(end_p.X(),0,end_p.Z())).Edge())
    #         # wire_maker.Add(BRepBuilderAPI_MakeEdge(gp_Pnt(end_p.X(),0,end_p.Z()), end_p).Edge())
    #         edges.append(BRepBuilderAPI_MakeEdge(gp_Pnt(334800,0,end_p.Z()),gp_Pnt(end_p.X(),0,end_p.Z())).Edge())
    #         edges.append(BRepBuilderAPI_MakeEdge(gp_Pnt(end_p.X(),0,end_p.Z()), end_p).Edge())
    # for e in face_edges:
    #     p1,p2 = get_edge_endpoints(e)
    #     if p1.Y()==0 and p2.Y()==0:
    #         wire_maker.Add(extend_edge)
    #         edges.append(extend_edge)
    #     if p1.X()==77700 and p2.X()==77700:
    #         wire_maker.Add(extend_edge)
    #         edges.append(extend_edge)
    
    if wire_maker.IsDone():
        result_wire = wire_maker.Wire()
        print("Wire 重构成功")
        return result_wire, edges
    else:
        print("警告：Wire构造失败，返回原wire")
        return wire, edges
    
def cut_face(wire_cut_extended,face):
    # # 4. 将曲线拉伸成切割体（沿 Z 方向）
    # prism_vec_up = gp_Vec(0, 0, 1000)
    # cutting_solid_up = BRepPrimAPI_MakePrism(wire_cut_extended, prism_vec_up, True).Shape()

    # prism_vec_down = gp_Vec(0, 0, -1000)
    # cutting_solid_down = BRepPrimAPI_MakePrism(wire_cut_extended, prism_vec_down, True).Shape()

    # # 合并两个拉伸体
    # builder = BRep_Builder()
    # cutting_compound = TopoDS_Compound()
    # builder.MakeCompound(cutting_compound)
    # builder.Add(cutting_compound, cutting_solid_up)
    # builder.Add(cutting_compound, cutting_solid_down)

    # 5. 使用 Splitter 分割平面
    splitter = BRepAlgoAPI_Splitter()

    args = TopTools_ListOfShape()
    args.Append(face[0])

    tools = TopTools_ListOfShape()
    # tools.Append(cutting_compound)
    tools.Append(wire_cut_extended)

    splitter.SetArguments(args)
    splitter.SetTools(tools)

    splitter.Build()

    if not splitter.IsDone():
        raise RuntimeError("Splitter 失败")

    result_shape = splitter.Shape()

    # 6. 提取分割后的面，并根据 Y 值筛选
    def get_face_centroid_y(a_face):
        props = GProp_GProps()
        brepgprop.SurfaceProperties(a_face, props)
        centroid = props.CentreOfMass()
        return centroid.Y()

    exp = TopExp_Explorer(result_shape, TopAbs_FACE)
    faces = []
    while exp.More():
        f = topods.Face(exp.Current())
        y_center = get_face_centroid_y(f)
        faces.append((y_center, f))
        exp.Next()

    print(f"\n分割后共得到 {len(faces)} 个面")
    for i, (y, f) in enumerate(faces):
        print(f"  面 {i}: Y 中心 = {y:.2f}")
    for i, (y, f) in enumerate(faces):
        edges = get_face_boundary_edges(f)
        y_min = None
        for e in edges:
            p1, p2 = get_edge_points(e)
            if y_min == None:
                y_min = min(p1.Y(), p2.Y())
            else:
                y_min = min(p1.Y(), p2.Y(), y_min)
            if y_min == 0:
                count = i
                break
    # 保留 Y 较小的部分
    y_threshold = 10000
    #　selected_faces = [f for y, f in faces if y < y_threshold]
    selected_faces = [faces[count][1]]
    print(f"保留 {len(selected_faces)} 个面（Y < {y_threshold}）")
    return selected_faces

def main(face_iges_path, wire_cut, edge_source_map, edges_1):

    face_shape = read_iges_file(face_iges_path)
    face = get_faces_from_shape(face_shape)
    # edges = read_iges_edges(WIRE_IGES_PATH)
    #　from get_clip_edge import build_long_chain
    # wire_cut = build_long_chain("IBE_fore_all.igs", "output.igs")
    
    print("=" * 60)
    print("IGS 文件读取完成，准备处理...")
    print("=" * 60)

    # 3. 延长切割线到面边界
    print("\n" + "=" * 60)
    print("延长切割线到面边界...")
    print("=" * 60)
    wire_cut_extended,edges = extend_wire_to_face_boundaries(wire_cut, face[0])

    print("=" * 60)

    selected_faces = cut_face(wire_cut_extended, face)

    # 4. 输出结果
    writer = IGESControl_Writer()
    Interface_Static.SetCVal("write.iges.unit", "MM")
    # writer.AddShape(wire_cut)           # 原始切割线
    # for e in edges:
    #     writer.AddShape(e)
    # print(len(edges))
    # wire_maker = BRepBuilderAPI_MakeWire()
    # for e in edges:
    #     wire_maker.Add(e)
    # wire = wire_maker.Wire()
    # writer.AddShape(wire_cut_extended)  # 延长后的切割线
    # writer.AddShape(wire)
    for f in selected_faces:
        writer.AddShape(f)

    writer.Write("cut_result_extended.igs")
    print("\n✅ 完成，已输出到 cut_result_extended.igs")


    ocxtree = ET.parse("tmp.3docx")  # 替换为你的文件名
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
    
    start_id = 100000

    # z1,z2 = get_edge_points(chain[0])
    # z = min(z1.Z(),z2.Z())
    #     # print(z1.Z(),z2.Z())

    # x1, x2 = get_edge_points(chain[0])
    # x3, x4 = get_edge_points(chain[-1])
    # x_min = min(x1.X(),x2.X(),x3.X(),x4.X())
    # x_max = max(x1.X(),x2.X(),x3.X(),x4.X())
    z = 2300
    x_min = 77700
    x_max = 334800
    # print(x_min,x_max)


    panel = ET.SubElement(vessel, "ocx:Panel", 
                                    attrib={"id": 'nplcid'+str(start_id), 
                                    "name":'Z'+str(2300),
                                    "ocx:functiontype": 'PlatForm',
                                    "ocx:tightness": 'watertight'})
    start_id += 1
    ET.SubElement(panel, "Description").text = "Z"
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
    
    newY = float(0) / 1000.0
    refname = 'Y' + str(newY)
    if refname in ref_dict:
        Yrefid = ref_dict[refname]
    else:
        Yrefid = 'nplcid'+str(start_id)
        start_id += 1
        plane = ET.SubElement(zrefplanes, "ocx:RefPlane", 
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
    ET.SubElement(limited, "ocx:shellline", 
                attrib={"refid": Zrefid,
                "ocx:refType": "ocx:GridRef"
                })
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

    # edges_info = extract_wire_info(wire_cut_extended)
    edges_info = extract_edges_info(edges)
    count = 0
    template = None
    ordered_edges=sort_edges_sequentially(edges)
    ordered_chain = []
    for edge, reversed in ordered_edges:
        ordered_chain.append(edge)


    for i, edge_info in enumerate(edges_info):

        # e = ordered_chain[i]
        # #　for e_1 in 

        # if e not in edge_source_map:
        #     # print(e, edge_info['start'], edge_info['end'],"?")
        #     newY = get_edge_points(e)[0].Y()/1000
        #     # print(get_edge_points(e)[0].Y(),"!")
        #     refname = 'Y' + str(newY)
        #     if refname in ref_dict:
        #         Yrefid = ref_dict[refname] # Y参考面ID，后续写进对应点的约束信息中
        #     else:  # 没有记录的参考面，在ocx文件的总参考面中加入新消息
        #         Yrefid = 'nplcid'+str(start_id)
        #         start_id += 1
        #         plane = ET.SubElement(yrefplanes, "ocx:RefPlane", 
        #                             attrib={"id": Yrefid, "name": refname})
        #         ref_dict[refname] = Yrefid
        #         ET.SubElement(plane, "ocx:ReferenceLocation", attrib={"numericvalue": str(newY),"unit":"Um"})
        #     line = ET.SubElement(CompositeCurve3D, "ocx:Line3D", attrib={"id": 'nplcid'+str(start_id),"refid": Yrefid,"parameter":str(0)})
        #     start_id += 1
        #     expand3Dpoint(line, 'StartPoint', edge_info['start'])
        #     expand3Dpoint(line, 'EndPoint', edge_info['end'])
        
        # else:
        #     print("!!!!!!!!!!!!!!!!")
        #     # print(edge_source_map[e])
        #     if template == None:
        #         template = edge_source_map[e]["template"]
        #         count = 1
        #     elif template == edge_source_map[e]["template"]:
        #         count += 1
        #     else:
        #         template = edge_source_map[e]["template"]
        #         count = 1
            
        #     if template == "IBE":
        #         if count%5 == 1:
        #             newY = float(min(edge_source_map[e]["y1"],edge_source_map[e]["y2"])) / 1000.0
        #             refname = 'Y' + str(newY)
        #             if refname in ref_dict:
        #                 Yrefid = ref_dict[refname] # Y参考面ID，后续写进对应点的约束信息中
        #             else:  # 没有记录的参考面，在ocx文件的总参考面中加入新消息
        #                 Yrefid = 'nplcid'+str(start_id)
        #                 start_id += 1
        #                 plane = ET.SubElement(yrefplanes, "ocx:RefPlane", 
        #                                     attrib={"id": Yrefid, "name": refname})
        #                 ref_dict[refname] = Yrefid
        #                 ET.SubElement(plane, "ocx:ReferenceLocation", attrib={"numericvalue": str(newY),"unit":"Um"})
        #             line = ET.SubElement(CompositeCurve3D, "ocx:Line3D", attrib={"id": 'nplcid'+str(start_id),"refid": Yrefid,"parameter": str(50/1000)})
        #             start_id += 1
        #             expand3Dpoint(line, 'StartPoint', edge_info['start'])
        #             expand3Dpoint(line, 'EndPoint', edge_info['end'])
        #         if count%5 == 2:
        #             line = ET.SubElement(CompositeCurve3D, "ocx:CircumArc3D", attrib={"id": 'nplcid'+str(start_id),"radius":str(edge_source_map[e]["r1"]/1000)})
        #             start_id += 1
        #             expand3Dpoint(line, 'StartPoint', edge_info['start'])
        #             expand3Dpoint(line, 'EndPoint', edge_info['end'])
        #             expand3Dpoint(line, 'IntermediatePoint', edge_info['mid'])
        #         if count%5 == 3:
        #             line = ET.SubElement(CompositeCurve3D, "ocx:Line3D", attrib={"id": 'nplcid'+str(start_id),"refid": Yrefid,"parameter":str(0)})
        #             start_id += 1
        #             expand3Dpoint(line, 'StartPoint', edge_info['start'])
        #             expand3Dpoint(line, 'EndPoint', edge_info['end'])
        #         if count%5 == 4:
        #             line = ET.SubElement(CompositeCurve3D, "ocx:CircumArc3D", attrib={"id": 'nplcid'+str(start_id),"radius":str(edge_source_map[e]["r2"]/1000)})
        #             start_id += 1
        #             expand3Dpoint(line, 'StartPoint', edge_info['start'])
        #             expand3Dpoint(line, 'EndPoint', edge_info['end'])
        #             expand3Dpoint(line, 'IntermediatePoint', edge_info['mid'])
        #         else:
        #             newX = float(max(edge_source_map[e]["x1"],edge_source_map[e]["x2"])) / 1000.0
        #             refname = 'X' + str(newX)
        #             if refname in ref_dict:
        #                 Xrefid = ref_dict[refname] # Y参考面ID，后续写进对应点的约束信息中
        #             else:  # 没有记录的参考面，在ocx文件的总参考面中加入新消息
        #                 Xrefid = 'nplcid'+str(start_id)
        #                 start_id += 1
        #                 plane = ET.SubElement(xrefplanes, "ocx:RefPlane", 
        #                                     attrib={"id": Yrefid, "name": refname})
        #                 ref_dict[refname] = Xrefid
        #                 ET.SubElement(plane, "ocx:ReferenceLocation", attrib={"numericvalue": str(newX),"unit":"Um"})
        #             line = ET.SubElement(CompositeCurve3D, "ocx:Line3D", attrib={"id": 'nplcid'+str(start_id),"refid": Xrefid,"parameter": str(125/1000)})
        #             start_id += 1
        #             expand3Dpoint(line, 'StartPoint', edge_info['start'])
        #             expand3Dpoint(line, 'EndPoint', edge_info['end'])
        #         if template == "IBE_fore":
        #             if count%5 == 1:
        #                 newX = float(min(edge_source_map[e]["x1"],edge_source_map[e]["x2"])) / 1000.0
        #                 refname = 'X' + str(newX)
        #                 if refname in ref_dict:
        #                     Xrefid = ref_dict[refname] # Y参考面ID，后续写进对应点的约束信息中
        #                 else:  # 没有记录的参考面，在ocx文件的总参考面中加入新消息
        #                     Xrefid = 'nplcid'+str(start_id)
        #                     start_id += 1
        #                     plane = ET.SubElement(xrefplanes, "ocx:RefPlane", 
        #                                         attrib={"id": Yrefid, "name": refname})
        #                     ref_dict[refname] = Xrefid
        #                     ET.SubElement(plane, "ocx:ReferenceLocation", attrib={"numericvalue": str(newX),"unit":"Um"})
        #                 line = ET.SubElement(CompositeCurve3D, "ocx:Line3D", attrib={"id": 'nplcid'+str(start_id),"refid": Xrefid,"parameter": str(125/1000)})
        #                 start_id += 1
        #                 expand3Dpoint(line, 'StartPoint', edge_info['start'])
        #                 expand3Dpoint(line, 'EndPoint', edge_info['end'])
        #             if count%5 == 2:
        #                 line = ET.SubElement(CompositeCurve3D, "ocx:CircumArc3D", attrib={"id": 'nplcid'+str(start_id),"radius":str(edge_source_map[e]["r1"]/1000)})
        #                 start_id += 1
        #                 expand3Dpoint(line, 'StartPoint', edge_info['start'])
        #                 expand3Dpoint(line, 'EndPoint', edge_info['end'])
        #                 expand3Dpoint(line, 'IntermediatePoint', edge_info['mid'])
        #             if count%5 == 3:
        #                 line = ET.SubElement(CompositeCurve3D, "ocx:Line3D", attrib={"id": 'nplcid'+str(start_id),"refid": Yrefid,"parameter":str(0)})
        #                 start_id += 1
        #                 expand3Dpoint(line, 'StartPoint', edge_info['start'])
        #                 expand3Dpoint(line, 'EndPoint', edge_info['end'])
        #             if count%5 == 4:
        #                 line = ET.SubElement(CompositeCurve3D, "ocx:CircumArc3D", attrib={"id": 'nplcid'+str(start_id),"radius":str(edge_source_map[e]["r2"]/1000)})
        #                 start_id += 1
        #                 expand3Dpoint(line, 'StartPoint', edge_info['start'])
        #                 expand3Dpoint(line, 'EndPoint', edge_info['end'])
        #                 expand3Dpoint(line, 'IntermediatePoint', edge_info['mid'])
        #             else:
        #                 newY = float(min(edge_source_map[e]["y1"],edge_source_map[e]["y2"])) / 1000.0
        #                 refname = 'Y' + str(newY)
        #                 if refname in ref_dict:
        #                     Yrefid = ref_dict[refname] # Y参考面ID，后续写进对应点的约束信息中
        #                 else:  # 没有记录的参考面，在ocx文件的总参考面中加入新消息
        #                     Yrefid = 'nplcid'+str(start_id)
        #                     start_id += 1
        #                     plane = ET.SubElement(yrefplanes, "ocx:RefPlane", 
        #                                         attrib={"id": Yrefid, "name": refname})
        #                     ref_dict[refname] = Yrefid
        #                     ET.SubElement(plane, "ocx:ReferenceLocation", attrib={"numericvalue": str(newY),"unit":"Um"})
        #                 line = ET.SubElement(CompositeCurve3D, "ocx:Line3D", attrib={"id": 'nplcid'+str(start_id),"refid": Yrefid,"parameter": str(50/1000)})
        #                 start_id += 1
        #                 expand3Dpoint(line, 'StartPoint', edge_info['start'])
        #                 expand3Dpoint(line, 'EndPoint', edge_info['end'])
                
        #         if template == "dk6":
        #             if count%3 == 1:
        #                 newY = float(edge_source_map[e]["y1"]) / 1000.0
        #                 refname = 'Y' + str(newY)
        #                 if refname in ref_dict:
        #                     Yrefid = ref_dict[refname] # Y参考面ID，后续写进对应点的约束信息中
        #                 else:  # 没有记录的参考面，在ocx文件的总参考面中加入新消息
        #                     Yrefid = 'nplcid'+str(start_id)
        #                     start_id += 1
        #                     plane = ET.SubElement(yrefplanes, "ocx:RefPlane", 
        #                                         attrib={"id": Yrefid, "name": refname})
        #                     ref_dict[refname] = Yrefid
        #                     ET.SubElement(plane, "ocx:ReferenceLocation", attrib={"numericvalue": str(newY),"unit":"Um"})
        #                 line = ET.SubElement(CompositeCurve3D, "ocx:Line3D", attrib={"id": 'nplcid'+str(start_id),"refid": Yrefid,"parameter": str(edge_source_map[e]["d2"]/1000)})
        #                 start_id += 1
        #                 expand3Dpoint(line, 'StartPoint', edge_info['start'])
        #                 expand3Dpoint(line, 'EndPoint', edge_info['end'])
        #             if count%3 == 2:
        #                 line = ET.SubElement(CompositeCurve3D, "ocx:CircumArc3D", attrib={"id": 'nplcid'+str(start_id),"radius":str(edge_source_map[e]["r1"]/1000)})
        #                 start_id += 1
        #                 expand3Dpoint(line, 'StartPoint', edge_info['start'])
        #                 expand3Dpoint(line, 'EndPoint', edge_info['end'])
        #                 expand3Dpoint(line, 'IntermediatePoint', edge_info['mid'])
        #             if count%3 == 0:
        #                 newX = float(edge_source_map[e]["x1"]) / 1000.0
        #                 refname = 'X' + str(newX)
        #                 if refname in ref_dict:
        #                     Xrefid = ref_dict[refname] # Y参考面ID，后续写进对应点的约束信息中
        #                 else:  # 没有记录的参考面，在ocx文件的总参考面中加入新消息
        #                     Xrefid = 'nplcid'+str(start_id)
        #                     start_id += 1
        #                     plane = ET.SubElement(xrefplanes, "ocx:RefPlane", 
        #                                         attrib={"id": Xrefid, "name": refname})
        #                     ref_dict[refname] = Xrefid
        #                     ET.SubElement(plane, "ocx:ReferenceLocation", attrib={"numericvalue": str(newX),"unit":"Um"})
        #                 line = ET.SubElement(CompositeCurve3D, "ocx:Line3D", attrib={"id": 'nplcid'+str(start_id),"refid": Xrefid,"parameter": str(edge_source_map[e]["d3"]/1000)})
        #                 start_id += 1
        #                 expand3Dpoint(line, 'StartPoint', edge_info['start'])
        #                 expand3Dpoint(line, 'EndPoint', edge_info['end'])
                
                
        if edge_info['type'] == "arc":
            line = ET.SubElement(CompositeCurve3D, "ocx:CircumArc3D", attrib={"id": 'nplcid'+str(start_id),"radius":str(800/1000)})
            start_id += 1
            expand3Dpoint(line, 'StartPoint', edge_info['start'])
            expand3Dpoint(line, 'EndPoint', edge_info['end'])
            expand3Dpoint(line, 'IntermediatePoint', edge_info['mid'])
        else:
            line = ET.SubElement(CompositeCurve3D, "ocx:Line3D", attrib={"id": 'nplcid'+str(start_id),"refid": Yrefid,"parameter":str(0)})
            start_id += 1
            expand3Dpoint(line, 'StartPoint', edge_info['start'])
            expand3Dpoint(line, 'EndPoint', edge_info['end'])
    ET.indent(ocxtree, space="  ", level=0)
    ocxtree.write("neidiban.3docx", encoding="utf-8", xml_declaration=True)

# ========== 主程序 ==========
if __name__ == "__main__":
    FACE_IGES_PATH = "z_2300.igs"      # 替换为实际的面文件路径
    WIRE_IGES_PATH = "output_3.igs"  # 替换为实际的切割线文件路径

    print("=" * 60)
    print("从 IGS 文件读取几何数据...")
    print("=" * 60)

    face_shape = read_iges_file(FACE_IGES_PATH)
    face = get_faces_from_shape(face_shape)
    # edges = read_iges_edges(WIRE_IGES_PATH)
    from get_clip_edge import build_long_chain
    wire_cut = build_long_chain("IBE_fore_all.igs", "output.igs")
    
    print("=" * 60)
    print("IGS 文件读取完成，准备处理...")
    print("=" * 60)

    # 3. 延长切割线到面边界
    print("\n" + "=" * 60)
    print("延长切割线到面边界...")
    print("=" * 60)
    wire_cut_extended,edges = extend_wire_to_face_boundaries(wire_cut, face[0])

    print("=" * 60)

    selected_faces = cut_face(wire_cut_extended)

    # 4. 输出结果
    writer = IGESControl_Writer()
    Interface_Static.SetCVal("write.iges.unit", "MM")
    # writer.AddShape(wire_cut)           # 原始切割线
    # for e in edges:
    #     writer.AddShape(e)
    # print(len(edges))
    # wire_maker = BRepBuilderAPI_MakeWire()
    # for e in edges:
    #     wire_maker.Add(e)
    # wire = wire_maker.Wire()
    # writer.AddShape(wire_cut_extended)  # 延长后的切割线
    # writer.AddShape(wire)
    for f in selected_faces:
        writer.AddShape(f)

    writer.Write("cut_result_extended.igs")
    print("\n✅ 完成，已输出到 cut_result_extended.igs")


    ocxtree = ET.parse("tmp.3docx")  # 替换为你的文件名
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
    
    start_id = 110000

    # z1,z2 = get_edge_points(chain[0])
    # z = min(z1.Z(),z2.Z())
    #     # print(z1.Z(),z2.Z())

    # x1, x2 = get_edge_points(chain[0])
    # x3, x4 = get_edge_points(chain[-1])
    # x_min = min(x1.X(),x2.X(),x3.X(),x4.X())
    # x_max = max(x1.X(),x2.X(),x3.X(),x4.X())
    z = 2300
    x_min = 77700
    x_max = 334800
    # print(x_min,x_max)


    panel = ET.SubElement(vessel, "ocx:Panel", 
                                    attrib={"id": 'nplcid'+str(start_id), 
                                    "name":'PlatForm',
                                    "ocx:functiontype": 'PlatForm',
                                    "ocx:tightness": 'watertight'})
    start_id += 1
    ET.SubElement(panel, "Description").text = "ZPlatForm"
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
    
    newY = float(0) / 1000.0
    refname = 'Y' + str(newY)
    if refname in ref_dict:
        Yrefid = ref_dict[refname]
    else:
        Yrefid = 'nplcid'+str(start_id)
        start_id += 1
        plane = ET.SubElement(zrefplanes, "ocx:RefPlane", 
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
    ET.SubElement(limited, "ocx:shellline", 
                attrib={"refid": Zrefid,
                "ocx:refType": "ocx:GridRef"
                })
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

    # edges_info = extract_wire_info(wire_cut_extended)
    edges_info = extract_edges_info(edges)
    
    
    for i, edge_info in enumerate(edges_info):


        if edge_info['type'] == "arc":
            line = ET.SubElement(CompositeCurve3D, "ocx:CircumArc3D", attrib={"id": 'nplcid'+str(start_id),"radius":str(800/1000)})
            start_id += 1
            expand3Dpoint(line, 'StartPoint', edge_info['start'])
            expand3Dpoint(line, 'EndPoint', edge_info['end'])
            expand3Dpoint(line, 'IntermediatePoint', edge_info['mid'])
        else:
            line = ET.SubElement(CompositeCurve3D, "ocx:Line3D", attrib={"id": 'nplcid'+str(start_id),"refid": Yrefid,"parameter":str(0)})
            start_id += 1
            expand3Dpoint(line, 'StartPoint', edge_info['start'])
            expand3Dpoint(line, 'EndPoint', edge_info['end'])
    ET.indent(ocxtree, space="  ", level=0)
    ocxtree.write("neidiban.3docx", encoding="utf-8", xml_declaration=True)
