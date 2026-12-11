from OCC.Core.IGESControl import IGESControl_Reader, IGESControl_Writer
from OCC.Core.IFSelect import IFSelect_RetDone
from OCC.Core.TopAbs import TopAbs_FACE, TopAbs_EDGE
from OCC.Core.TopExp import TopExp_Explorer, topexp
from OCC.Core.TopoDS import TopoDS_Compound, topods
from OCC.Core.BRep import BRep_Builder, BRep_Tool
from OCC.Core.BRepAlgoAPI import BRepAlgoAPI_Section
from OCC.Core.BRepBuilderAPI import BRepBuilderAPI_MakeFace, BRepBuilderAPI_MakeEdge
from OCC.Core.gp import gp_Pln, gp_Pnt, gp_Dir
from collections import defaultdict
import xml.etree.ElementTree as ET
import uuid
start_id = 80000
OCX_NS = "http://data.dnvgl.com/Schemas/ocxXMLSchema"
XSI_NS = "http://www.w3.org/2001/XMLSchema-instance"
ET.register_namespace('ocx', OCX_NS)
ET.register_namespace("xsi", XSI_NS)
NS = {"ocx": OCX_NS, "xsi": XSI_NS}

TOL = 1e-9

def add_StiffenedBy(panel, p1, p2, ref_info, tag):
    global start_id
    StiffenedBylist = panel.findall("ocx:StiffenedBy", NS)

    if len(StiffenedBylist) == 0:
        StiffenedBy = ET.SubElement(panel, f"{{{OCX_NS}}}StiffenedBy")
    else:
        StiffenedBy = StiffenedBylist[0]



    stiffener_id = 'nplcid'+str(start_id)

    # print(ref_info)
    if len(ref_info) == 1:
        Stiffener = ET.SubElement(StiffenedBy, "ocx:Stiffener",
                            attrib={"id": stiffener_id, 
                                    "ocx:GUIDRef": str(uuid.uuid4()),
                                    "name":'ZStiffener' if tag == None else tag})
            
        start_id += 1

        TraceLine = ET.SubElement(Stiffener, "ocx:TraceLine")
        line = ET.SubElement(TraceLine, "ocx:Line3D", 
                             attrib={"id": 'nplcid'+str(start_id),
                                     "ocx:GUIDRef": str(uuid.uuid4()),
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
    X_value = BRep_Tool().Pnt(vertex).X() / 1000.0



    return edges, X_value


def generate_edges_from_faces(
    ref_dict, panel_dict, refplanes,
    faces,
    value_list,
    value_axis,
    edge_axis,
    enable_clip=False,
    clip_value=None,
    clip_axis=None,
    keep_side=">",
    center_value=None,
    tag=None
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
    """
    value_axis = value_axis.lower()
    edge_axis = edge_axis.lower()

    axis_index(value_axis)
    axis_index(edge_axis)

    if enable_clip:
        if clip_axis is None:
            raise ValueError("enable_clip=True 时必须指定 clip_axis")
        if clip_value is None:
            raise ValueError("enable_clip=True 时必须指定 clip_value")
        axis_index(clip_axis)

    edge_items = []

    for face_index, face in enumerate(faces):
        global start_id

        # TODO
        # 找所在X平面
        edges, x_value = face_edges(face)
        flag = True
        if center_value!=None:
            flag = False
            for x in center_value:
                if abs(x-x_value)<=1e-6:
                    flag = True
                    continue
        if flag != True:
            continue
        ref_name = 'X' + str(x_value)
        x_refid = ref_dict[ref_name]
        refid = []
        refid.append(x_refid)
        refid = tuple(refid)
        if refid in panel_dict.keys():
            panel = panel_dict[refid]
        else:
            panel = None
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
                    #　print(len(clipped_edges))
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
                    p1, p2 = edge_points(edge)
                    if p1.Y()==p2.Y():
                        ref_info = [[ref_dict["Y0.0"], p1.Y()]]
                    #　ref_info = None
                    if p1.Z()==p2.Z():
                        ref_info = [[ref_dict["Z0.0"], p1.Z()]]
                    if panel:
                        add_StiffenedBy(panel, 
                                    [p1.X() / 1000.0, p1.Y() / 1000.0, p1.Z() / 1000.0], 
                                    [p2.X() / 1000.0, p2.Y() / 1000.0, p2.Z() / 1000.0],
                                    ref_info,
                                    tag)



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


# def generate_edges_from_igs(
#     ref_dict, panel_dict, refplanes,
#     input_igs,
#     output_igs,
#     value_list,
#     value_axis,
#     edge_axis,
#     enable_clip=False,
#     clip_value=None,
#     clip_axis=None,
#     keep_side=">",
#     center_value=None,
#     tag = None
# ):
#     """
#     总入口函数。
#     """
#     shape, faces = read_shape_and_faces_from_igs(input_igs)

#     print(f"读取到 face 数量: {len(faces)}")

#     edge_items = generate_edges_from_faces(
#         ref_dict, panel_dict, refplanes,
#         faces=faces,
#         value_list=value_list,
#         value_axis=value_axis,
#         edge_axis=edge_axis,
#         enable_clip=enable_clip,
#         clip_value=clip_value,
#         clip_axis=clip_axis,
#         keep_side=keep_side,
#         center_value=center_value,
#         tag = tag
#     )

#     print(f"生成 edge 数量: {len(edge_items)}")

#     export_shape_and_edges_to_igs(
#         shape=shape,
#         edge_items=edge_items,
#         output_path=output_igs
#     )

#     return edge_items
from fine_copy_multi_clip818 import generate_edges_from_igs

def print_edge_points(edge, label="edge"):
    p1, p2 = get_edge_points(edge)

    print(label)
    print(f"  start: ({p1.X():.6f}, {p1.Y():.6f}, {p1.Z():.6f})")
    print(f"  end:   ({p2.X():.6f}, {p2.Y():.6f}, {p2.Z():.6f})")

def refine_x(input_igs, output_igs, output_igs_1, input_ocx, output_ocx,
                z_panel_list, 
                z_stiff_list,
                y_panel_list, 
                y_stiff_list,
                platform_4):

    # import json
    # with open("FR_info_1.json", 'r', encoding='utf-8') as f:
    #     bottom_fr = json.load(f)
    # print(f"📌 Loaded {len(bottom_fr)} bottom_fr")
    
    # bottom_list = []   # 经过多方案数据处理计算后得出的数据，将来与多方案生成关联
   
    # for fr in bottom_fr:
    #     if fr["type"]=="水密舱壁":
    #         bottom_list.append(fr.get("X_sum")/1000)
    
    # bottom_list.sort()
    # bottom_list = [92.250, 104.850, 106.800, 121.350, 133.950, 135.900, 150.450, 163.050, 165.000, 179.550, 192.150, 194.100, 208.650, 221.250, 223.600, 238.300, 249.450, 262.050, 264.000, 278.550, 291.150, 293.100,307.650, 320.250,322.200]
    bottom_list = None
    global start_id

    ocxtree = ET.parse(input_ocx)
    ocxxml = ocxtree.getroot()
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
    # 构建统一参考面
    newZ = 0 / 1000.0
    refname = 'Z' + str(newZ)
    if refname in ref_dict:
        Zrefid = ref_dict[refname]
    else:
        Zrefid = 'nplcid'+str(start_id)
        start_id += 1
        plane = ET.SubElement(zrefplanes, "ocx:RefPlane", 
                            attrib={"id": Zrefid, "ocx:GUIDRef": str(uuid.uuid4()), "name": refname})
        ref_dict[refname] = Zrefid
        ET.SubElement(plane, "ocx:ReferenceLocation", attrib={"numericvalue": str(newZ),"unit":"Um"})
    newY = 0 / 1000.0
    refname = 'Y' + str(newY)
    if refname in ref_dict:
        Yrefid = ref_dict[refname]
    else:
        Yrefid = 'nplcid'+str(start_id)
        start_id += 1
        plane = ET.SubElement(yrefplanes, "ocx:RefPlane", 
                            attrib={"id": Yrefid, "ocx:GUIDRef": str(uuid.uuid4()), "name": refname})
        ref_dict[refname] = Yrefid
        ET.SubElement(plane, "ocx:ReferenceLocation", attrib={"numericvalue": str(newY),"unit":"Um"})

    # 找到每个face对应的OCX panel
    panels = vessel.findall("ocx:Panel", NS)
    panel_dict = defaultdict()

    for panel in panels:

        if panel.find("Description").text == 'FrameWeb':

            UnboundedGeometry = panel.findall("ocx:UnboundedGeometry", NS)[0]
            GridRef_x = UnboundedGeometry.findall("ocx:GridRef", NS)[0]
            xrefid = GridRef_x.get('refid')
            refid = []
            refid.append(xrefid)
            refid = tuple(refid)
            print(refid)
            panel_dict[refid] = panel

        if panel.find("Description").text == 'WaterTightTBhd':

            UnboundedGeometry = panel.findall("ocx:UnboundedGeometry", NS)[0]
            GridRef_x = UnboundedGeometry.findall("ocx:GridRef", NS)[0]
            xrefid = GridRef_x.get('refid')
            refid = []
            refid.append(xrefid)
            refid = tuple(refid)
            print(refid)
            panel_dict[refid] = panel

    # edge_items = generate_edges_from_igs(
    #     ref_dict, panel_dict, zrefplanes,
    #     input_igs=input_igs,
    #     output_igs=output_igs,
    #     value_list=z_panel_list,
    #     value_axis="z",
    #     edge_axis="y",
    #     enable_clip=False,
    #     center_value=bottom_list,
    #     tag = 'Zpanel'
    # )

    # edge_items = generate_edges_from_igs(
    #     ref_dict, panel_dict, yrefplanes,
    #     input_igs=output_igs,
    #     output_igs=output_igs_1,
    #     value_list=y_panel_list,
    #     value_axis="y",
    #     edge_axis="z",
    #     enable_clip=False,
    #     center_value=bottom_list,
    #     tag = 'Ypanel'
    # )

    edge_items = generate_edges_from_igs(
        ref_dict, panel_dict, zrefplanes,
        input_igs=input_igs,
        output_igs=output_igs,
        value_list=z_stiff_list,
        value_axis="z",
        edge_axis="y",
        enable_clip=True,
        clip_value=platform_4,
        clip_axis="z",
        keep_side=">",
        center_value=bottom_list,
        tag=None
    )
    edge_items = generate_edges_from_igs(
        ref_dict, panel_dict, zrefplanes,
        input_igs=output_igs,
        output_igs=output_igs,
        value_list=z_stiff_list,
        value_axis="z",
        edge_axis="y",
        enable_clip=True,
        clip_value=[platform_4,17850],
        clip_axis=["z","y"],
        keep_side=["<",">"],
        center_value=bottom_list,
        tag=None
    )
    edge_items = generate_edges_from_igs(
        ref_dict, panel_dict, zrefplanes,
        input_igs=output_igs,
        output_igs=output_igs,
        value_list=z_stiff_list,
        value_axis="z",
        edge_axis="y",
        enable_clip=True,
        clip_value=[platform_4,-17850],
        clip_axis=["z","y"],
        keep_side=["<","<"],
        center_value=bottom_list,
        tag=None
    )
    more_y_stiff_list = []
    for y in y_stiff_list:
        if y > 0:
            more_y_stiff_list.append(-y)
    y_stiff_list += more_y_stiff_list
    edge_items = generate_edges_from_igs(
        ref_dict, panel_dict, yrefplanes,
        input_igs=output_igs,
        output_igs=output_igs_1,
        value_list=y_stiff_list,
        value_axis="y",
        edge_axis="z",
        enable_clip=True,
        clip_value=[platform_4,17850,-17850],
        clip_axis=["z","y","y"],
        keep_side=["<","<",">"],
        center_value=bottom_list,
        tag="YStiffener"
    )

    ET.indent(ocxtree, space="  ", level=0)
    print(input_ocx)
    ocxtree.write(output_ocx, encoding="utf-8", xml_declaration=True)
    print(output_ocx)



if __name__ == "__main__":
    input_igs = "hengcangbi.igs"
    output_igs = "output_with_edges_test.igs"
    output_igs_1 = "output_with_edges_test.igs"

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
    refine_x(input_igs, output_igs, output_igs_1, "ocx_with_X.3docx", "ocx_with_X_with_stiffenerd_test.3docx")