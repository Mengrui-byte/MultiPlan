from OCC.Core.IGESControl import IGESControl_Reader, IGESControl_Writer
from OCC.Core.IFSelect import IFSelect_RetDone
from OCC.Core.TopAbs import TopAbs_FACE, TopAbs_EDGE, TopAbs_IN, TopAbs_ON
from OCC.Core.TopExp import TopExp_Explorer, topexp
from OCC.Core.TopoDS import TopoDS_Compound, topods
from OCC.Core.BRep import BRep_Builder, BRep_Tool
from OCC.Core.Bnd import Bnd_Box
from OCC.Core.BRepBndLib import brepbndlib
from OCC.Core.BRepClass import BRepClass_FaceClassifier
from OCC.Core.BRepAlgoAPI import BRepAlgoAPI_Fuse, BRepAlgoAPI_Section
from OCC.Core.BRepBuilderAPI import BRepBuilderAPI_MakeFace, BRepBuilderAPI_MakeEdge, BRepBuilderAPI_MakeWire
from OCC.Core.gp import gp_Pln, gp_Pnt, gp_Dir
from collections import defaultdict
from pathlib import Path
import json
import xml.etree.ElementTree as ET
from multiplan.cargo.z_planes.non_watertight_openings import next_available_ocx_id

start_id = 40000

# 判断端点 X 是否已经落在强框上的容差（mm）
FRAME_X_TOL = 1.0
SHELL_DISTANCE_TOL_MM = 70.0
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

TOL = 1e-9

def xml_local_name(tag):
    if not isinstance(tag, str):
        return ""
    if tag.startswith("{") and "}" in tag:
        return tag.split("}", 1)[1]
    return tag.split(":", 1)[-1]


def add_StiffenedBy(panel, p1, p2, ref_info):
    global start_id
    StiffenedBylist = [
        child
        for child in list(panel)
        if xml_local_name(child.tag) == "StiffenedBy"
    ]

    if len(StiffenedBylist) == 0:
        StiffenedBy = ET.Element("{{{}}}StiffenedBy".format(OCX_NS))
        insert_at = len(panel)
        for index, child in enumerate(list(panel)):
            if xml_local_name(child.tag) in {
                "SplitBy", "CutBy", "watertight"
            }:
                insert_at = index
                break
        panel.insert(insert_at, StiffenedBy)
    else:
        StiffenedBy = StiffenedBylist[0]



    stiffener_id = 'nplcid'+str(start_id)

    # print(ref_info)
    if len(ref_info) == 1:
        Stiffener = ET.SubElement(StiffenedBy, "ocx:Stiffener",
                            attrib={"id": stiffener_id, 
                                    "name":'ZStiffener'})
            
        start_id += 1

        TraceLine = ET.SubElement(Stiffener, "ocx:TraceLine")
        line = ET.SubElement(TraceLine, "ocx:Line3D", 
                             attrib={"id": 'nplcid'+str(start_id),
                                     "refid": ref_info[0][0],
                                     "parameter": str(ref_info[0][1] / 1000.0)})
        start_id += 1


        expand3Dpoint(line, 'StartPoint', p1)
        expand3Dpoint(line, 'EndPoint', p2)
    # Stiffener = ET.SubElement(StiffenedBy, "ocx:Stiffener",
    #                         attrib={"id": stiffener_id, 
    #                                 "name":'ZStiffener'})
            
    # start_id += 1

    # TraceLine = ET.SubElement(Stiffener, "ocx:TraceLine")
    # line = ET.SubElement(TraceLine, "ocx:Line3D", 
    #                         attrib={"id": 'nplcid'+str(start_id),
    #                                 "refid": "None",
    #                                 "parameter": str(0 / 1000.0)})
    # start_id += 1


    # expand3Dpoint(line, 'StartPoint', p1)
    # expand3Dpoint(line, 'EndPoint', p2)

    return stiffener_id

def expand3Dpoint(line, name, point):

    global start_id

    node = ET.SubElement(line, 'ocx:'+ name)

    point = [round(i, 5) for i in point]

    ET.SubElement(node, "ocx:X", attrib={"numericvalue": str(point[0]), "unit":"Um"})
    ET.SubElement(node, "ocx:Y", attrib={"numericvalue": str(point[1]), "unit":"Um"})
    ET.SubElement(node, "ocx:Z", attrib={"numericvalue": str(point[2]), "unit":"Um"})

def edge_points(edge):

    curve, u1, u2 = BRep_Tool.Curve(edge)

    p1 = curve.Value(u1)
    p2 = curve.Value(u2)

    return p1, p2

def axis_index(axis):
    axis = axis.lower()
    if axis == "x":
        return 0
    if axis == "y":
        return 1
    if axis == "z":
        return 2
    raise ValueError("axis 必须是 'x', 'y', 'z' 之一")


def axis_dir(axis):
    axis = axis.lower()
    if axis == "x":
        return gp_Dir(1.0, 0.0, 0.0)
    if axis == "y":
        return gp_Dir(0.0, 1.0, 0.0)
    if axis == "z":
        return gp_Dir(0.0, 0.0, 1.0)
    raise ValueError("axis 必须是 'x', 'y', 'z' 之一")


def point_coord(p, axis):
    axis = axis.lower()
    if axis == "x":
        return p.X()
    if axis == "y":
        return p.Y()
    if axis == "z":
        return p.Z()
    raise ValueError("axis 必须是 'x', 'y', 'z' 之一")


def make_point_on_axis_plane(axis, value):
    axis = axis.lower()
    if axis == "x":
        return gp_Pnt(value, 0.0, 0.0)
    if axis == "y":
        return gp_Pnt(0.0, value, 0.0)
    if axis == "z":
        return gp_Pnt(0.0, 0.0, value)
    raise ValueError("axis 必须是 'x', 'y', 'z' 之一")


def read_shape_and_faces_from_igs(igs_path):
    reader = IGESControl_Reader()
    status = reader.ReadFile(igs_path)

    if status != IFSelect_RetDone:
        raise RuntimeError(f"IGES 读取失败: {igs_path}")

    reader.TransferRoots()
    shape = reader.OneShape()

    faces = []
    exp = TopExp_Explorer(shape, TopAbs_FACE)

    while exp.More():
        faces.append(exp.Current())
        exp.Next()

    if not faces:
        raise RuntimeError("IGES 中未找到 face")

    return shape, faces


# def section_face_by_axis_value(face, value_axis, value):
#     """
#     用 value_axis = value 的平面切 face。
#     例如：
#     value_axis='y', value=10 表示平面 Y=10。
#     """
#     plane = gp_Pln(
#         make_point_on_axis_plane(value_axis, value),
#         axis_dir(value_axis)
#     )

#     plane_face = BRepBuilderAPI_MakeFace(plane).Face()

#     section = BRepAlgoAPI_Section(face, plane_face)
#     section.ComputePCurveOn1(True)
#     section.Approximation(True)
#     section.Build()

#     if not section.IsDone():
#         return []

#     result = section.Shape()

#     edges = []
#     exp = TopExp_Explorer(result, TopAbs_EDGE)


#     while exp.More():
#         edges.append(exp.Current())
#         exp.Next()
#     # for i in range(len(edges)):
#     #     p1,p2 = edge_points(edges[i])
#     #     print(p1.X(),p1.Y(),p1.Z())
#     #     print(p2.X(),p2.Y(),p2.Z())
#     # import time 
#     # time.sleep(1000)
#     return edges


from OCC.Core.gp import gp_Pln
from OCC.Core.TopAbs import TopAbs_EDGE
from OCC.Core.TopExp import TopExp_Explorer
from OCC.Core.TopoDS import topods
from OCC.Core.BRep import BRep_Tool
from OCC.Core.BRepBuilderAPI import BRepBuilderAPI_MakeFace, BRepBuilderAPI_MakeVertex
from OCC.Core.BRepAlgoAPI import BRepAlgoAPI_Section
from OCC.Core.BRepExtrema import BRepExtrema_DistShapeShape


def get_face_boundary_edges(face):
    """
    提取 face 自身的边界 edges。
    """
    boundary_edges = []

    exp = TopExp_Explorer(face, TopAbs_EDGE)

    while exp.More():
        boundary_edges.append(topods.Edge(exp.Current()))
        exp.Next()

    return boundary_edges


def point_to_edge_distance(point, edge):
    """
    计算一个 gp_Pnt 到 edge 的最小距离。
    """
    vertex = BRepBuilderAPI_MakeVertex(point).Vertex()

    dist = BRepExtrema_DistShapeShape(vertex, edge)
    dist.Perform()

    if not dist.IsDone():
        return float("inf")

    return dist.Value()


def point_on_any_boundary_edge(point, boundary_edges, tol=1e-6):
    """
    判断点是否落在任意一个 face 边界 edge 上。
    """
    for be in boundary_edges:
        if point_to_edge_distance(point, be) <= tol:
            return True

    return False


def edge_lies_on_face_boundary(edge, boundary_edges, tol=1e-6):
    """
    判断 section 得到的 edge 是否整体落在原 face 的边界上。

    注意：
    不能只判断 edge 和边界是否相交。
    因为正常截线的端点通常也会落在 face 边界上。

    所以这里采用多点采样：
    如果 edge 上多个采样点都在 face 边界上，
    才认为它是边界重合 edge。
    """

    curve, first, last = BRep_Tool.Curve(edge)

    if curve is None:
        return False

    sample_params = [
        first,
        first + (last - first) * 0.25,
        first + (last - first) * 0.50,
        first + (last - first) * 0.75,
        last
    ]

    for u in sample_params:
        p = curve.Value(u)

        if not point_on_any_boundary_edge(p, boundary_edges, tol):
            return False

    return True


def section_face_by_axis_value(face, value_axis, value, tol=1e-6):
    """
    用 value_axis = value 的平面切 face。

    例如：
    value_axis='y', value=10 表示平面 Y=10。

    新增功能：
    如果 section 得到的 edge 整体落在原 face 的边界上，
    则认为它是台阶边界造成的多余 edge，并将其去除。
    """

    plane = gp_Pln(
        make_point_on_axis_plane(value_axis, value),
        axis_dir(value_axis)
    )

    plane_face = BRepBuilderAPI_MakeFace(plane).Face()

    section = BRepAlgoAPI_Section(face, plane_face)
    section.ComputePCurveOn1(True)
    section.Approximation(True)
    section.Build()

    if not section.IsDone():
        return []

    result = section.Shape()

    boundary_edges = get_face_boundary_edges(face)

    edges = []
    exp = TopExp_Explorer(result, TopAbs_EDGE)

    while exp.More():
        edge = topods.Edge(exp.Current())

        if not edge_lies_on_face_boundary(edge, boundary_edges, tol):
            edges.append(edge)

        exp.Next()

    return edges

def get_edge_points(edge):
    v1 = topexp.FirstVertex(edge)
    v2 = topexp.LastVertex(edge)

    p1 = BRep_Tool.Pnt(v1)
    p2 = BRep_Tool.Pnt(v2)

    return p1, p2


def make_edge_between_points(p1, p2):
    if p1.Distance(p2) < TOL:
        return None

    maker = BRepBuilderAPI_MakeEdge(p1, p2)

    if not maker.IsDone():
        return None

    return maker.Edge()


def _normalize_frame_x(frame_x_list):
    """强框 X 列表：去重、升序。"""
    if not frame_x_list:
        return []
    return sorted({float(x) for x in frame_x_list})


def point_shell_distance(point, shell):
    """端点到船壳面的最小距离（mm），调试用；算不出来返回 inf。"""
    if point is None or shell is None or shell.IsNull():
        return float("inf")

    vertex = BRepBuilderAPI_MakeVertex(point).Vertex()
    distance = BRepExtrema_DistShapeShape(vertex, shell)
    if not distance.IsDone() or distance.NbSolution() <= 0:
        return float("inf")
    return distance.Value()


def point_near_shell(point, shell, tol=5.0):
    """判断点是否贴着船壳（点到船壳面的最小距离 <= tol）。

    只用于区分“端点在船壳上”和“端点在板内部（开口/缺口边）”，
    不改动任何几何。
    """
    if shell is None:
        return False

    vertex = BRepBuilderAPI_MakeVertex(point).Vertex()
    distance = BRepExtrema_DistShapeShape(vertex, shell)
    return (
        distance.IsDone()
        and distance.NbSolution() > 0
        and distance.Value() <= tol
    )


def point_in_xz_region(point, regions, tol=5.0):
    """判断点是否在一个或多个 X-Z 区域闭合曲线内（点在曲线上的也算）。"""
    if not regions:
        return False

    for region in regions:
        bb = Bnd_Box()
        brepbndlib.Add(region, bb)
        x_min, y_min, z_min, x_max, y_max, z_max = bb.Get()
        if not (x_min <= point.X() <= x_max and z_min <= point.Z() <= z_max):
            continue
        if point_to_edge_distance(point, region) <= tol:
            return True
        classifier = BRepClass_FaceClassifier(region, point, TOL)
        if classifier.State() in (TopAbs_IN, TopAbs_ON):
            return True
    return False


def build_shell_region(region_lines):
    """把轮廓线（同一舷的船壳剖面线）连成 X-Z 平面上的闭合曲线。

    点直接按 (X, Z) 坐标切到 Z 平面投影；没连成闭合曲线返回 None。
    """
    edges = [line for line in region_lines if line is not None and not line.IsNull()]
    if not edges:
        return None
    try:
        wire = BRepBuilderAPI_MakeWire(*edges).Wire()
    except Exception:
        try:
            wire = BRepAlgoAPI_Fuse(*edges).Shape()
        except Exception:
            wire = None
    if wire is None or wire.IsNull():
        return None

    plane = gp_Pln(gp_Pnt(0.0, 0.0, 0.0), gp_Dir(0.0, 1.0, 0.0))
    try:
        face_maker = BRepBuilderAPI_MakeFace(plane, wire)
        if not face_maker.IsDone():
            return None
        return face_maker.Face()
    except Exception:
        return None


def snap_x_to_frame(p, other_x, frame_x_list, tol=FRAME_X_TOL):
    """把端点的 X 朝另一端（筋的内侧）退到最近的一档强框。

    * 端点 X 已经是强框位置（|x - 强框| <= tol）→ 原样返回；
    * 否则沿 ``other_x`` 方向找最近的强框，退到那里（只往中间退）；
    * 两端的强框范围里没有可退的强框 → 原样返回，不会退过另一端。
    """
    if p is None or not frame_x_list or abs(p.X() - other_x) <= tol:
        return p

    x = p.X()
    for fx in frame_x_list:
        if abs(x - fx) <= tol:
            return p

    lower, upper = (x, other_x) if x <= other_x else (other_x, x)
    candidates = [
        fx for fx in frame_x_list if lower + tol < fx < upper - tol
    ]
    if not candidates:
        return p

    # 左端往 +X 退最近的一档；右端往 -X 退最近的一档。
    fx = candidates[0] if x == lower else candidates[-1]
    return gp_Pnt(fx, p.Y(), p.Z())


def edge_main_axis(edge):
    """
    判断 edge 主要沿哪个全局方向。
    返回 'x' / 'y' / 'z'
    """
    p1, p2 = get_edge_points(edge)

    dx = abs(p2.X() - p1.X())
    dy = abs(p2.Y() - p1.Y())
    dz = abs(p2.Z() - p1.Z())

    max_v = max(dx, dy, dz)

    if max_v < TOL:
        return None

    if max_v == dx:
        return "x"
    if max_v == dy:
        return "y"
    return "z"


def filter_edge_by_axis(edge, target_axis):
    """
    只保留主要方向为 target_axis 的 edge。
    """
    return edge_main_axis(edge) == target_axis.lower()


def interpolate_point_by_axis_value(p1, p2, clip_axis, clip_value):
    """
    在 p1-p2 线段上插值，求 clip_axis = clip_value 的点。
    """
    c1 = point_coord(p1, clip_axis)
    c2 = point_coord(p2, clip_axis)

    if abs(c2 - c1) < TOL:
        return None

    t = (clip_value - c1) / (c2 - c1)

    if t < -TOL or t > 1.0 + TOL:
        return None

    x = p1.X() + t * (p2.X() - p1.X())
    y = p1.Y() + t * (p2.Y() - p1.Y())
    z = p1.Z() + t * (p2.Z() - p1.Z())

    return gp_Pnt(x, y, z)


def clip_edge_by_axis(edge, clip_axis, clip_value, keep_side):
    """
    按 clip_axis = clip_value 裁剪 edge。

    keep_side:
        ">"  保留坐标大于等于 clip_value 的部分
        "<"  保留坐标小于等于 clip_value 的部分
    """
    if keep_side not in [">", "<"]:
        raise ValueError("keep_side 必须是 '>' 或 '<'")

    p1, p2 = get_edge_points(edge)

    c1 = point_coord(p1, clip_axis)
    c2 = point_coord(p2, clip_axis)

    if keep_side == ">":
        p1_keep = c1 >= clip_value - TOL
        p2_keep = c2 >= clip_value - TOL
    else:
        p1_keep = c1 <= clip_value + TOL
        p2_keep = c2 <= clip_value + TOL

    if p1_keep and p2_keep:
        return [edge]

    if not p1_keep and not p2_keep:
        return []

    p_mid = interpolate_point_by_axis_value(
        p1=p1,
        p2=p2,
        clip_axis=clip_axis,
        clip_value=clip_value
    )

    if p_mid is None:
        return []

    if p1_keep:
        new_edge = make_edge_between_points(p1, p_mid)
    else:
        new_edge = make_edge_between_points(p_mid, p2)

    return [new_edge] if new_edge is not None else []

from OCC.Core.TopAbs import TopAbs_EDGE, TopAbs_VERTEX
def face_edges(face):

    edges = []

    exp = TopExp_Explorer(face, TopAbs_EDGE)

    while exp.More():
        edges.append(topods.Edge(exp.Current()))
        exp.Next()

    # TODO

    edge = edges[0]

    vertex_explorer = TopExp_Explorer(edge, TopAbs_VERTEX)
    if not vertex_explorer.More():
        return None

    vertex = vertex_explorer.Current()
    X_value = BRep_Tool().Pnt(vertex).Z() / 1000.0



    return edges, X_value


def generate_edges_from_faces(
    ref_dict, panel_dict, xrefplanes, yrefplanes,
    faces,
    value_list,
    value_axis,
    edge_axis,
    enable_clip=False,
    clip_value=None,
    clip_axis=None,
    keep_side=">",
    x_list=None,
    y_list=None,
    shape_iges_path=None,
    reference_iges_path=None,
    frame_x_list=None
):
    """
    faces:
        多个 face

    value_list:
        截面位置列表

    value_axis:
        输入 list 所属方向。
        例如 value_axis='y'，value_list=[10,20] 表示用 Y=10, Y=20 去切。

    edge_axis:
        期望生成的 edge 方向。
        例如 edge_axis='z' 表示只保留 z 向 edge。

    enable_clip:
        是否启用裁剪

    clip_value:
        裁剪值

    clip_axis:
        裁剪方向，例如 'z'

    keep_side:
        '>' 表示保留 clip_axis 坐标大于等于 clip_value 的部分
        '<' 表示保留 clip_axis 坐标小于等于 clip_value 的部分

    x_list, y_list:
        可选的非水密区域开孔网格坐标，单位为毫米；两者必须同时提供。
    """
    global start_id

    value_axis = value_axis.lower()
    edge_axis = edge_axis.lower()

    # 强框 X 列表（用于把筋端缩回到前一档强框），已去重升序
    frame_x_list = _normalize_frame_x(frame_x_list)

    axis_index(value_axis)
    axis_index(edge_axis)

    if enable_clip:
        if clip_axis is None:
            raise ValueError("enable_clip=True 时必须指定 clip_axis")
        if clip_value is None:
            raise ValueError("enable_clip=True 时必须指定 clip_value")
        axis_index(clip_axis)

    if (x_list is None) != (y_list is None):
        raise ValueError("x_list 和 y_list 必须同时提供")

    if not shape_iges_path:
        raise ValueError("Z 布筋需要当前方案的船壳 IGES 路径")
    _, shell_faces = read_shape_and_faces_from_igs(str(shape_iges_path))

    # 船壳面合成一个 compound，整函数只建一次，用于判断筋端是否贴着船壳
    shell = TopoDS_Compound()
    shell_builder = BRep_Builder()
    shell_builder.MakeCompound(shell)
    for shell_face in shell_faces:
        shell_builder.Add(shell, shell_face)

    edge_items = []
    face_records = []
    panel_groups = {}

    min_z = None
    for face in faces:
        edges, z_value = face_edges(face)
        if min_z == None:
            min_z = z_value
        else:
            min_z = min(min_z, z_value)

    for face_index, face in enumerate(faces):
        # TODO
        # 找所在Z平面
        min_x = None
        edges, z_value = face_edges(face)
        if z_value==min_z:
            continue
        for edge in edges:
            s1, s2 = edge_points(edge)
            if min_x == None:
                min_x = min(s1.X(),s2.X())
            else:
                min_x = min(s1.X(),s2.X(),min_x)

        x_value = min_x / 1000.0

        ref_name_1 = 'Z' + str(z_value)
        ref_name_2 = 'X' + str(x_value)
        z_refid = ref_dict[ref_name_1]
        x_refid = ref_dict[ref_name_2]
        refid = []
        refid.append(z_refid)
        refid.append(x_refid)
        refid = tuple(refid)

        if refid in panel_dict.keys():
            panel = panel_dict[refid]
        else:
            raise KeyError(
                "未找到 face 对应的 OCX panel: ZRef={}, XRef={}".format(
                    z_refid, x_refid
                )
            )
        face_records.append((face_index, face, panel))
        group = panel_groups.setdefault(id(panel), {"panel": panel, "faces": []})
        group["faces"].append(face)

    for face_index, face, _ in face_records:
        for value in value_list:
            value = float(value)

            raw_edges = section_face_by_axis_value(
                face=face,
                value_axis=value_axis,
                value=value
            )

            for raw_edge in raw_edges:
                if not filter_edge_by_axis(raw_edge, edge_axis):
                    continue

                if enable_clip:
                    clipped_edges = clip_edge_by_axis(
                        edge=raw_edge,
                        clip_axis=clip_axis,
                        clip_value=float(clip_value),
                        keep_side=keep_side
                    )
                else:
                    clipped_edges = [raw_edge]

                for edge in clipped_edges:
                    # 只有贴着船壳的端点才吸强框（往筋内侧退到最近一档）；
                    # 板内部（开口/缺口边）的端点不动。
                    p1, p2 = edge_points(edge)
                    if frame_x_list:
                        x1, x2 = p1.X(), p2.X()
                        # ---- 调试打印：端点到船壳的实测距离 ----
                        d1 = point_shell_distance(p1, shell)
                        d2 = point_shell_distance(p2, shell)
                        shell_tol = SHELL_DISTANCE_TOL_MM
                        print(
                            "[shell] y={:.5g} p1=({:.3f},{:.3f},{:.3f}) d1={:.3f} | "
                            "p2=({:.3f},{:.3f},{:.3f}) d2={:.3f} | tol={:.3f} "
                            "frames={}".format(
                                value,
                                p1.X(), p1.Y(), p1.Z(), d1,
                                p2.X(), p2.Y(), p2.Z(), d2,
                                shell_tol, len(frame_x_list),
                            )
                        )
                        # ---- 判定 ----
                        if d1 <= shell_tol:
                            p1 = snap_x_to_frame(p1, x2, frame_x_list)
                        if d2 <= shell_tol:
                            p2 = snap_x_to_frame(p2, x1, frame_x_list)
                        print(
                            "[shell]    -> moved p1=({:.3f},{:.3f}) p2=({:.3f},{:.3f})".format(
                                p1.X(), p1.Y(), p2.X(), p2.Y(),
                            )
                        )
                        if abs(p1.X() - p2.X()) < TOL:
                            # 两端缩到了同一根强框，这条筋没了
                            continue
                        edge = make_edge_between_points(p1, p2)
                        if edge is None:
                            continue

                    edge_items.append({
                        "face_index": face_index,
                        "value_axis": value_axis,
                        "value": value,
                        "edge_axis": edge_axis,
                        "enable_clip": enable_clip,
                        "clip_axis": clip_axis,
                        "clip_value": clip_value,
                        "keep_side": keep_side,
                        "edge": edge
                    })

    if panel_groups and reference_iges_path:
        from multiplan.cargo.z_planes.non_watertight_faces import prepare_extraction_context, extract_watertight_edges
        from multiplan.cargo.z_planes.non_watertight_openings import append_cutby_for_grid_regions

        context = prepare_extraction_context(
            reference=Path(reference_iges_path),
            comparison=Path(shape_iges_path),
        )
        options = context.options
        print(
            f"[Z 水密] 水舱={context.reference_path} 船壳={context.comparison_path} "
            f"缝合容差={options.sew_tolerance:g} mm 布尔容差={options.boolean_tolerance:g} mm "
            f"船壳匹配容差={options.shape_tolerance:g} mm 最小面积={options.min_area:g} mm²",
            flush=True,
        )
        for group in panel_groups.values():
            panel = group["panel"]
            print(f"[Z 水密] Panel {panel.get('id')} {panel.get('name')}，"
                  f"输入板面={len(group['faces'])}", flush=True)
            result = extract_watertight_edges(group["faces"], panel, context=context)
            if x_list is not None:
                cutby_result = append_cutby_for_grid_regions(
                    panel, result, x_list, [*y_list, 25500],
                    ref_dict, xrefplanes, yrefplanes,
                    start_id=start_id,
                    coordinate_scale=options.ocx_coordinate_scale,
                    coordinate_unit=options.ocx_coordinate_unit,
                    boolean_tolerance=options.boolean_tolerance,
                    min_overlap_area=options.min_area,
                )
                start_id = cutby_result.next_id
                print(f"[Z 水密] Panel {panel.get('id')} CutBy 开孔={len(cutby_result.openings)}",
                      flush=True)

    panels_by_face = {face_index: panel for face_index, _, panel in face_records}
    for item in edge_items:
        panel = panels_by_face[item["face_index"]]
        p1, p2 = edge_points(item["edge"])
        ref_info = [[ref_dict["Y0.0"], p1.Y()]]
        if panel:
            add_StiffenedBy(
                panel,
                [p1.X() / 1000.0, p1.Y() / 1000.0, p1.Z() / 1000.0],
                [p2.X() / 1000.0, p2.Y() / 1000.0, p2.Z() / 1000.0],
                ref_info,
            )

    return edge_items


def export_shape_and_edges_to_igs(shape, edge_items, output_path):
    builder = BRep_Builder()
    compound = TopoDS_Compound()
    builder.MakeCompound(compound)

    builder.Add(compound, shape)

    for item in edge_items:
        builder.Add(compound, item["edge"])

    writer = IGESControl_Writer()
    writer.AddShape(compound)

    ok = writer.Write(output_path)

    if not ok:
        raise RuntimeError("IGES 导出失败")

    print(f"IGES 导出成功: {output_path}")


def generate_edges_from_igs(
    ref_dict, panel_dict, xrefplanes, yrefplanes,
    input_igs,
    output_igs,
    value_list,
    value_axis,
    edge_axis,
    enable_clip=False,
    clip_value=None,
    clip_axis=None,
    keep_side=">",
    x_list=None,
    y_list=None,
    shape_iges_path=None,
    reference_iges_path=None,
    frame_x_list=None
):
    """
    总入口函数。
    """
    shape, faces = read_shape_and_faces_from_igs(input_igs)

    print(f"读取到 face 数量: {len(faces)}")

    edge_items = generate_edges_from_faces(
        ref_dict, panel_dict, xrefplanes, yrefplanes,
        faces=faces,
        value_list=value_list,
        value_axis=value_axis,
        edge_axis=edge_axis,
        enable_clip=enable_clip,
        clip_value=clip_value,
        clip_axis=clip_axis,
        keep_side=keep_side,
        x_list=x_list,
        y_list=y_list,
        shape_iges_path=shape_iges_path,
        reference_iges_path=reference_iges_path,
        frame_x_list=frame_x_list
    )

    print(f"生成 edge 数量: {len(edge_items)}")

    export_shape_and_edges_to_igs(
        shape=shape,
        edge_items=edge_items,
        output_path=output_igs
    )

    return edge_items


def print_edge_points(edge, label="edge"):
    p1, p2 = get_edge_points(edge)

    print(label)
    print(f"  start: ({p1.X():.6f}, {p1.Y():.6f}, {p1.Z():.6f})")
    print(f"  end:   ({p2.X():.6f}, {p2.Y():.6f}, {p2.Z():.6f})")

def refine_z_face(input_igs, output_igs, output_igs_1, input_ocx, output_ocx,
                  y_stiff_list, x_list=None, y_list=None,
                  shape_iges_path=None, reference_iges_path=None,
                  frame_x_list=None):

    global start_id
    if (x_list is None) != (y_list is None):
        raise ValueError("x_list 和 y_list 必须同时提供")

    frame_x_list = _normalize_frame_x(frame_x_list)
    if frame_x_list:
        fr_info_path = Path(input_igs).parent / "FR_info.json"
        with fr_info_path.open(encoding="utf-8") as file:
            fr_info = json.load(file)

        bulkhead_spans = []
        for row in fr_info:
            if row["type"] in ("舱壁", "水密舱壁"):
                x_start = row["X_sum"]
                x_end = x_start + (row["FRX2"] - row["FRX1"]) * row["x_split"]
                bulkhead_spans.append((min(x_start, x_end), max(x_start, x_end)))

        frame_x_list = [
            x for x in frame_x_list
            if not any(lo - 0.1 <= x <= hi + 0.1 for lo, hi in bulkhead_spans)
        ]

    ocxtree = ET.parse(input_ocx)
    ocxxml = ocxtree.getroot()
    start_id = next_available_ocx_id(ocxxml, minimum=start_id)
    vessel = ocxxml.findall("ocx:Vessel", NS)[0]

    cs = vessel.findall("ocx:CoordinateSystem", NS)[0]

    frametables = cs.findall("ocx:FrameTables", NS)[0]
    xrefplanes = frametables.findall("ocx:XRefPlanes", NS)[0]
    yrefplanes = frametables.findall("ocx:YRefPlanes", NS)[0]
    zrefplanes = frametables.findall("ocx:ZRefPlanes", NS)[0]

    ref_dict = {}
    
    for container in [xrefplanes, yrefplanes, zrefplanes]:
        for refplane in container.findall("ocx:RefPlane", NS):
            name = refplane.get('name')
            id_ = refplane.get('id')
            if name and id_:
                ref_dict[name] = id_
    # print(ref_dict)

    # import time
    # time.sleep(1000)

    # 找到每个face对应的OCX panel
    newY = float(0) / 1000.0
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
        
    panels = vessel.findall("ocx:Panel", NS)
    panel_dict = defaultdict()

    for panel in panels:

        description = panel.find("ocx:Description", NS)
        if description is None:
            description = panel.find("Description")
        if description is not None and description.text == 'PlatForm':

            UnboundedGeometry = panel.findall("ocx:UnboundedGeometry", NS)[0]
            LimitedBy = panel.findall("ocx:LimitedBy", NS)[0]
            GridRef_z = UnboundedGeometry.findall("ocx:GridRef", NS)[0]
            GridRef_x = LimitedBy.findall("ocx:GridRef", NS)[0]
            zrefid = GridRef_z.get('refid')
            xrefid = GridRef_x.get('refid')
            refid = []
            refid.append(zrefid)
            refid.append(xrefid)
            refid = tuple(refid)
            print(refid)
            panel_dict[refid] = panel

    edge_items = generate_edges_from_igs(
        ref_dict, panel_dict, xrefplanes, yrefplanes,
        input_igs=input_igs,
        output_igs=output_igs,

        # TODO
        # Y 筋
        value_list=y_stiff_list,
        value_axis="y",
        edge_axis="x",
        enable_clip=False,
        x_list=x_list,
        y_list=y_list,
        shape_iges_path=shape_iges_path,
        reference_iges_path=reference_iges_path,
        frame_x_list=frame_x_list
    )

    # edge_items = generate_edges_from_igs(
    #     ref_dict, panel_dict, xrefplanes, yrefplanes,
    #     input_igs=output_igs,
    #     output_igs=output_igs_1,
    #     value_list=[0, 2730.0, 5250.0, 7770.0, 10290.0, 12810.0,
    #                 15330.0, 17850.0, 20370.0, 23100.0,-2730.0, -5250.0, -7770.0, -10290.0, -12810.0,
    #                 -15330.0, -17850.0, -20370.0, -23100.0],
    #     value_axis="y",
    #     edge_axis="z",
    #     enable_clip=False
    # )

    # edge_items = generate_edges_from_igs(
    #     ref_dict, panel_dict, xrefplanes, yrefplanes,
    #     input_igs=output_igs,
    #     output_igs=output_igs_1,
    #     value_list=[767,1534, 3265,4230,6160,7125, 9055,10020, 11950,12915 ,14845,15810, 17740,18705,
    #                 20635,21600, 23530,24495, 26425,27390 ,29035,29715,30395,31075],
    #     value_axis="z",
    #     edge_axis="y",
    #     enable_clip=True,
    #     clip_value=22565,
    #     clip_axis="z",
    #     keep_side=">"
    # )

    # edge_items = generate_edges_from_igs(
    #     ref_dict, panel_dict, xrefplanes, yrefplanes,
    #     input_igs=output_igs,
    #     output_igs=output_igs_1,
    #     value_list=[910.0,1820.0,3570.0,4410.0,6090.0,6930.0,8610.0,9450.0,11130.0,11970.0,13650.0,14490.0,16170.0,17010.0,
    #                 18690.0,19530.0,21280.0,22190.0,23900.0,24700.0,-910.0,-1820.0,-3570.0,-4410.0,-6090.0,-6930.0,-8610.0,
    #                 -9450.0,-11130.0,-11970.0,-13650.0,-14490.0,-16170.0,-17010.0,-18690.0,-19530.0,-21280.0,-22190.0,-23900.0,-24700.0],
    #     value_axis="y",
    #     edge_axis="z",
    #     enable_clip=True,
    #     clip_value=22565,
    #     clip_axis="z",
    #     keep_side="<"
    # )

    ET.register_namespace("ocx", OCX_NS)
    ET.register_namespace("xsi", XSI_NS)
    # 新建节点中仍有旧代码使用 ocx: 前缀字符串，写出前统一转成 QName。
    _expand_ocx_qnames(ocxxml)
    ET.indent(ocxtree, space="  ", level=0)
    ocxtree.write(output_ocx, encoding="utf-8", xml_declaration=True)




if __name__ == "__main__":
    input_igs = "5_refined_z_faces.igs"
    output_igs = "6_finez_test.igs"
    output_igs_1 = "output_with_edges.igs"

    # 示例 1：
    # 用 Y=value_list 切多个 face，
    # 只保留 Z 向 edge，
    # 并按 Z=8 裁剪，只保留 Z<8 的部分。
    # edge_items = generate_edges_from_igs(
    #     input_igs=input_igs,
    #     output_igs=output_igs,
    #     value_list=[2300.0, 5195.0, 8090.0, 10985.0, 13880.0, 16775.0,
    #                19670.0, 22565.0, 25460.0, 28355.0],
    #     value_axis="z",
    #     edge_axis="y",
    #     enable_clip=False,
    #     clip_value=8.0,
    #     clip_axis="z",
    #     keep_side="<"
    # )

    # for i, item in enumerate(edge_items):
    #     label = (
    #         f"edge {i} | "
    #         f"face={item['face_index']} | "
    #         f"{item['value_axis']}={item['value']} | "
    #         f"edge_axis={item['edge_axis']}"
    #     )
    #     print_edge_points(item["edge"], label)
    refine_z_face(
        input_igs,
        output_igs,
        output_igs_1,
        "ocx_with_Z.3docx",
        "neidiban_with_stiffenerd.3docx",
        y_stiff_list=[]
    )
