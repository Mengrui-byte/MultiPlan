# pip install pythonocc-core
from OCC.Core.IGESControl import IGESControl_Reader, IGESControl_Writer
from OCC.Core.IFSelect import IFSelect_RetDone
from OCC.Core.gp import gp_Pln, gp_Pnt, gp_Dir
from OCC.Core.BRepAlgoAPI import BRepAlgoAPI_Section
from OCC.Core.BRepAdaptor import BRepAdaptor_Curve
from OCC.Core.TopExp import TopExp_Explorer
from OCC.Core.TopAbs import TopAbs_EDGE
from OCC.Core.BRepBuilderAPI import BRepBuilderAPI_MakePolygon, BRepBuilderAPI_MakeFace
from OCC.Core.TopoDS import TopoDS_Compound
from OCC.Core.BRep import BRep_Builder
import xml.etree.ElementTree as ET
from OCC.Core.GeomAbs import GeomAbs_Line, GeomAbs_Circle
from OCC.Core.BRepAdaptor import BRepAdaptor_Curve
from nurbs_ocxv9 import extract_section_curves, SectionParams
import os
OCX_NS = "http://data.dnvgl.com/Schemas/ocxXMLSchema"
XSI_NS = "http://www.w3.org/2001/XMLSchema-instance"
ET.register_namespace('ocx', OCX_NS)
ET.register_namespace("xsi", XSI_NS)
NS = {"ocx": OCX_NS, "xsi": XSI_NS}

def read_iges(path):
    reader = IGESControl_Reader()
    if reader.ReadFile(path) != IFSelect_RetDone:
        raise RuntimeError(f"Cannot read IGES: {path}")
    reader.TransferRoots()
    return reader.OneShape()


def section_points_at_x(shape, x, y0, n_per_edge=80, tol=1e-6):
    pln = gp_Pln(gp_Pnt(x, 0, 0), gp_Dir(1, 0, 0))
    sec = BRepAlgoAPI_Section(shape, pln)
    sec.ComputePCurveOn1(True)
    sec.Approximation(True)
    sec.Build()

    if not sec.IsDone():
        raise RuntimeError(f"Section failed at x={x}")

    pts = []
    exp = TopExp_Explorer(sec.Shape(), TopAbs_EDGE)

    while exp.More():
        edge = exp.Current()
        curve = BRepAdaptor_Curve(edge)
        u1, u2 = curve.FirstParameter(), curve.LastParameter()

        for i in range(n_per_edge + 1):
            u = u1 + (u2 - u1) * i / n_per_edge
            p = curve.Value(u)
            y, z = p.Y(), p.Z()
            if -tol <= y <= y0 + tol:
                pts.append((max(0.0, min(y0, y)), z))

        exp.Next()

    if len(pts) < 2:
        raise RuntimeError(f"No valid lower curve found at x={x}")

    # 按 y 排序，并对接近相同 y 的点取最低 z，避免多条截线重叠时选错上方曲线
    pts.sort(key=lambda t: t[0])
    filtered = []
    i = 0
    while i < len(pts):
        y_ref = pts[i][0]
        group = [pts[i]]
        i += 1
        while i < len(pts) and abs(pts[i][0] - y_ref) < tol * 10:
            group.append(pts[i])
            i += 1
        y_avg = sum(p[0] for p in group) / len(group)
        z_min = min(p[1] for p in group)
        filtered.append((y_avg, z_min))

    return filtered


def make_quad_like_face(x, lower_yz, y0, z0):
    poly = BRepBuilderAPI_MakePolygon()

    # 左上角
    poly.Add(gp_Pnt(x, 0, z0))

    # 左边界下到下边界起点
    y_first, z_first = lower_yz[0]
    if abs(y_first) > 1e-6:
        poly.Add(gp_Pnt(x, 0, z_first))

    # 下边界：y 从 0 到 y0
    for y, z in lower_yz:
        poly.Add(gp_Pnt(x, y, z))

    # 右边界上到右上角
    y_last, z_last = lower_yz[-1]
    if abs(y_last - y0) > 1e-6:
        poly.Add(gp_Pnt(x, y0, z_last))

    poly.Add(gp_Pnt(x, y0, z0))

    # 上边界回到左上角
    poly.Close()

    wire = poly.Wire()
    face = BRepBuilderAPI_MakeFace(wire).Face()
    return face


def generate_sections(x_list, y0, z0, in_igs, out_igs, input_ocx, output_ocx):
    shape = read_iges(in_igs)

    builder = BRep_Builder()
    compound = TopoDS_Compound()
    builder.MakeCompound(compound)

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
    
    start_id = 20000

    for x in x_list:
        lower = section_points_at_x(shape, x, y0)
        face = make_quad_like_face(x, lower, y0, z0)
        builder.Add(compound, face)
        panel = ET.SubElement(vessel, "ocx:Panel", 
                              attrib={"id": 'nplcid'+str(start_id), 
                                        "name":'X'+str(int(x)),
                                        "ocx:functiontype": 'FrameWeb',#todo1
                                        "ocx:tightness": 'NonTight'})
        start_id += 1
        ET.SubElement(panel, "Description").text = "FrameWeb"
        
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

        newY = float(y0) / 1000.0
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

        newY1 = float(0) / 1000.0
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

        newZ = float(z0) / 1000.0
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
        ET.SubElement(limited, "ocx:GridRef", 
                    attrib={"refid": Yrefid,
                    "ocx:refType": "ocx:GridRef"
                    })
        ET.SubElement(limited, "ocx:GridRef", 
                    attrib={"refid": Y1refid,
                    "ocx:refType": "ocx:GridRef"
                    })
        ET.SubElement(limited, "ocx:GridRef", 
                    attrib={"refid": Zrefid,
                    "ocx:refType": "ocx:GridRef"
                    })
        
        
        
        # FreeEdge = ET.SubElement(limited, "ocx:FreeEdgeCurve3D", 
        #                 attrib={"refid": 'nplcid'+str(start_id),
        #                 "name": "X"
        #                 })
        # print(newX)
        params = SectionParams(
            # TODO
            input_geometry=os.path.join('data',"shape_2.igs"),
            axis="x",
            value=x,
            ymin=0,
            ymax=y0,
            zmin=None,
            zmax=z0,
            input_unit="mm",
            output_unit="Um",
            export_iges_path="section_curves.igs"
        )
        extract_section_curves(params, outercontour)
        start_id += 1

    ET.indent(ocxtree, space="  ", level=0)
    ocxtree.write(output_ocx, encoding="utf-8", xml_declaration=True)
    writer = IGESControl_Writer("MM", 0)  # 0 = Faces
    writer.AddShape(compound)
    writer.Write(out_igs)

    return out_igs


if __name__ == "__main__":
    x_list = [297000]
    y0 = 2730
    z0 = 2300

    generate_sections(
        x_list=x_list,
        y0=y0,
        z0=z0,
        in_igs="shape_2.igs",
        out_igs="quad_sections.igs",
    )