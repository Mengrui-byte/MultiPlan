from OCC.Core.IGESControl import IGESControl_Reader, IGESControl_Writer
from OCC.Core.IFSelect import IFSelect_RetDone
from OCC.Core.TopAbs import TopAbs_FACE, TopAbs_EDGE
from OCC.Core.TopExp import TopExp_Explorer, topexp
from OCC.Core.BRep import BRep_Tool
from OCC.Core.BRepAlgoAPI import BRepAlgoAPI_Section
from OCC.Core.BRepBuilderAPI import BRepBuilderAPI_MakeFace
from OCC.Core.gp import gp_Pln, gp_Pnt, gp_Dir
from get_boundary import get_face_boundary_xyz
from collections import defaultdict
from OCC.Core.TopoDS import topods
import xml.etree.ElementTree as ET
start_id = 40000
OCX_NS = "http://data.dnvgl.com/Schemas/ocxXMLSchema"
XSI_NS = "http://www.w3.org/2001/XMLSchema-instance"
ET.register_namespace('ocx', OCX_NS)
ET.register_namespace("xsi", XSI_NS)
NS = {"ocx": OCX_NS, "xsi": XSI_NS}

def add_StiffenedBy(panel, p1, p2, ref_info):
    global start_id
    StiffenedBylist = panel.findall("ocx:StiffenedBy")

    if len(StiffenedBylist) == 0:
        StiffenedBy = ET.SubElement(panel, "ocx:StiffenedBy")
    else:
        StiffenedBy = StiffenedBylist[0]



    stiffener_id = 'nplcid'+str(start_id)

    print(ref_info)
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

    return stiffener_id

def expand3Dpoint(line, name, point):

    global start_id

    node = ET.SubElement(line, 'ocx:'+ name)

    point = [round(i, 5) for i in point]

    ET.SubElement(node, "ocx:X", attrib={"numericvalue": str(point[0]), "unit":"Um"})
    ET.SubElement(node, "ocx:Y", attrib={"numericvalue": str(point[1]), "unit":"Um"})
    ET.SubElement(node, "ocx:Z", attrib={"numericvalue": str(point[2]), "unit":"Um"})


def read_first_face_from_igs(igs_path: str):
    reader = IGESControl_Reader()
    status = reader.ReadFile(igs_path)

    if status != IFSelect_RetDone:
        raise RuntimeError(f"IGS 文件读取失败: {igs_path}")

    reader.TransferRoots()
    shape = reader.OneShape()

    exp = TopExp_Explorer(shape, TopAbs_FACE)
    if not exp.More():
        raise RuntimeError("IGS 文件中未找到 Face")

    return exp.Current()


def make_edge_on_face_at_y(face, y_value: float):
    """
    用平面 Y = y_value 切割倾斜矩形面，
    返回该 y 处位于矩形边界之间的 edge。
    """

    section_plane = gp_Pln(
        gp_Pnt(0.0, y_value, 0.0),
        gp_Dir(0.0, 1.0, 0.0)
    )

    plane_face = BRepBuilderAPI_MakeFace(section_plane).Face()

    section = BRepAlgoAPI_Section(face, plane_face)
    section.ComputePCurveOn1(True)
    section.Approximation(True)
    section.Build()

    if not section.IsDone():
        raise RuntimeError(f"y = {y_value} 截交失败")

    result = section.Shape()

    exp = TopExp_Explorer(result, TopAbs_EDGE)
    edges = []

    while exp.More():
        edges.append(exp.Current())
        exp.Next()

    if not edges:
        return None

    # 矩形平面正常情况下只会得到一条 edge
    return edges[0]


def make_edges_on_face_at_y_list(face, y_list):
    """
    输入 y_list，返回 {y_value: edge_or_None}
    """
    result = {}

    for y in y_list:
        edge = make_edge_on_face_at_y(face, float(y))
        result[float(y)] = edge

    return result

def edge_points(edge):

    curve, u1, u2 = BRep_Tool.Curve(edge)

    p1 = curve.Value(u1)
    p2 = curve.Value(u2)

    return p1, p2

def print_edge_points(edge, y_value):
    if edge is None:
        print(f"y = {y_value}: 无交线")
        return

    v1 = topexp.FirstVertex(edge)
    v2 = topexp.LastVertex(edge)

    p1 = BRep_Tool.Pnt(v1)
    p2 = BRep_Tool.Pnt(v2)

    print(f"y = {y_value}")
    print(f"  start: ({p1.X():.6f}, {p1.Y():.6f}, {p1.Z():.6f})")
    print(f"  end:   ({p2.X():.6f}, {p2.Y():.6f}, {p2.Z():.6f})")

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
    Z_value = BRep_Tool().Pnt(vertex).Z() / 1000.0



    return edges, Z_value

def write_iges(shapes, filename):

    writer = IGESControl_Writer("MM", 1)

    for s in shapes:
        if s != None:
            writer.AddShape(s)

    status = writer.Write(filename)

    if status == IFSelect_RetDone:
        print("IGES written:", filename)
    else:
        print("IGES export failed")

def refine_maindeck(igs_path, y_list, output_igs, input_ocx, output_ocx, y_max):

    face = read_first_face_from_igs(igs_path)
    min_y = y_max # 内壳面y值,后续多方案数据输入
    remove = 0
    for i in range(len(y_list)):
        remove += y_list[i]
        y_list[i] = remove + min_y
    edge_map = make_edges_on_face_at_y_list(face, y_list)
    shape = []
    shape.append(face)
    for y, edge in edge_map.items():
        print_edge_points(edge, y)
        shape.append(edge)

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
    
    # 找到每个face对应的OCX panel
    panels = vessel.findall("ocx:Panel", NS)
    

    newy = float(min_y) / 1000.0
    refname = 'Y' + str(newy)

    if refname in ref_dict:
        Yrefid = ref_dict[refname]
    else:
        Yrefid = 'nplcid'+str(start_id)
        start_id += 1
        plane = ET.SubElement(yrefplanes, "ocx:RefPlane", 
                            attrib={"id": Yrefid, "name": refname})
        ref_dict[refname] = Yrefid
        ET.SubElement(plane, "ocx:ReferenceLocation", attrib={"numericvalue": str(newy),"unit":"Um"})
    for panel in panels:
        if panel.find("Description").text == 'DeckPanel':
            for y, edge in edge_map.items():

                start_p, end_p = edge_points(edge)
                ref_info = [[Yrefid, start_p.Y() - min_y]]
                if panel:
                    add_StiffenedBy(panel, 
                                [start_p.X() / 1000.0, start_p.Y() / 1000.0, 30200 / 1000.0], 
                                [end_p.X() / 1000.0, end_p.Y() / 1000.0, 30200 / 1000.0],
                                ref_info)


    write_iges(shape, output_igs)
    ET.indent(ocxtree, space="  ", level=0)
    ocxtree.write(output_ocx, encoding="utf-8", xml_declaration=True)


if __name__ == "__main__":

    pass
    # igs_path = "8_refined_z_faces.igs"

    # y_list = [
    #     23990,
    #     24830,
    # ]

    # face = read_first_face_from_igs(igs_path)

    # edge_map = make_edges_on_face_at_y_list(face, y_list)
    # shape = []
    # shape.append(face)
    # for y, edge in edge_map.items():
    #     print_edge_points(edge, y)
    #     shape.append(edge)
    # write_iges(shape, "finez_maindeck.igs")
    
