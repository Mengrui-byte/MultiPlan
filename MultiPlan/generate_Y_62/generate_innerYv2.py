

from collections import defaultdict
import json
import os

from OCC.Core.gp import gp_Pnt, gp_Pln, gp_Dir
from OCC.Core.BRepBuilderAPI import BRepBuilderAPI_MakeEdge, BRepBuilderAPI_MakeWire, BRepBuilderAPI_MakeFace
from OCC.Core.IGESControl import IGESControl_Writer
import xml.etree.ElementTree as ET
try:
    from .longitudinal_rules_export import (
        export_innerY_longitudinal_z_rules,
        make_panel_z_rule,
        merge_innerY_z_rules_into_longitudinal,
    )
except ImportError:
    from longitudinal_rules_export import (
        export_innerY_longitudinal_z_rules,
        make_panel_z_rule,
        merge_innerY_z_rules_into_longitudinal,
    )


start_id = 70000
ref_dict = {}



OCX_NS = "http://data.dnvgl.com/Schemas/ocxXMLSchema"
XSI_NS = "http://www.w3.org/2001/XMLSchema-instance"
ET.register_namespace('ocx', OCX_NS)
ET.register_namespace("xsi", XSI_NS)
NS = {"ocx": OCX_NS, "xsi": XSI_NS}



def get_max_y(json_path):
    # data_root = 'data/stepinfo'
    # step_json = os.path.join(data_root, 'steps_result.json')


    with open(json_path, 'r', encoding='utf-8') as f:
        step_results = json.load(f)

    max_y = float('-inf')

    for id, compartment in step_results.items():
        steps = compartment['steps']

        for step in steps:
            if step['Y2'] > max_y:
                max_y = step['Y2']

    return max_y

def create_panel(vessel, frametables, x_min, x_max, y,  z_bottom, z_top, type = 'LongitudinalBulkhead', keep_zbottom = True, bottom_chain = None):

    xrefplanes = frametables.findall("ocx:XRefPlanes", NS)[0]
    yrefplanes = frametables.findall("ocx:YRefPlanes", NS)[0]
    zrefplanes = frametables.findall("ocx:ZRefPlanes", NS)[0]

    newy = float(y) / 1000.0
    refname = 'Y' + str(newy)

    global start_id
    panel = ET.SubElement(vessel, "ocx:Panel", 
                                attrib={"id": 'nplcid'+str(start_id), 
                                "name":'Y' + str(int(y)),
                                "ocx:functiontype": type,
                                "ocx:tightness": 'watertight'})
    start_id += 1

    ET.SubElement(panel, "Description").text = 'Y'



    out_idlist = []

    if refname in ref_dict:
        Yrefid = ref_dict[refname]
    else:
        Yrefid = 'nplcid'+str(start_id)
        start_id += 1
        plane = ET.SubElement(yrefplanes, "ocx:RefPlane", 
                              attrib={"id": Yrefid, "name": refname})
        ref_dict[refname] = Yrefid
        ET.SubElement(plane, "ocx:ReferenceLocation", attrib={"numericvalue": str(newy),"unit":"Um"})

    # Y所在无限面
    UG = ET.SubElement(panel, "ocx:UnboundedGeometry")
    ET.SubElement(UG, "ocx:GridRef", 
                    attrib={"refid": Yrefid,
                    "ocx:refType": "ocx:GridRef"
                    })
    
    # 容器--->panel--->limitedby
    limited = ET.SubElement(panel, "ocx:LimitedBy")
    # 登记 X/Z 边界参考面（供 ref_dict/out_idlist 使用），不写入 LimitedBy
    for x in [x_min, x_max]:
        newx = float(x) / 1000.0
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
        # LimitedBy 仅保留 FreeEdgeCurve3D：不再写入 X 边界 GridRef（2026-11-12）
        out_idlist.append(Xrefid)

    out_idlist.append(Yrefid)

    zcands = [z_bottom, z_top] if keep_zbottom else [z_top]
    for z in zcands:
        newz = float(z) / 1000.0
        refname = 'Z' + str(newz)
        if refname in ref_dict:
            Zrefid = ref_dict[refname]
        else:
            Zrefid = 'nplcid'+str(start_id)
            start_id += 1
            plane = ET.SubElement(zrefplanes, "ocx:RefPlane", 
                                attrib={"id": Zrefid, "name": refname})
            ref_dict[refname] = Zrefid
            ET.SubElement(plane, "ocx:ReferenceLocation", attrib={"numericvalue": str(newz),"unit":"Um"})
        # LimitedBy 仅保留 FreeEdgeCurve3D：不再写入 Z 边界 GridRef（2026-11-12）
        out_idlist.append(Zrefid)

    if keep_zbottom == False and bottom_chain is not None:
        edges = ET.SubElement(limited, "ocx:FreeEdgeCurve3D", attrib={'id': "nplcid" + str(start_id), 'name': "Y"})
        start_id += 1
        CompositeCurve3D = ET.SubElement(edges, "ocx:CompositeCurve3D", attrib={'id': "nplcid" + str(start_id)})
        start_id += 1
        for seg in bottom_chain:
            if seg[0][0] == seg[1][0]:
                newx = float(seg[0][0]) / 1000.0
                refname = 'X' + str(newx)
                print(refname)
                if refname in ref_dict:
                    refid = ref_dict[refname]
                else:
                    refid = 'nplcid'+str(start_id)
                    start_id += 1
                    plane = ET.SubElement(xrefplanes, "ocx:RefPlane", 
                                        attrib={"id": refid, "name": refname})
                    ref_dict[refname] = refid
                    ET.SubElement(plane, "ocx:ReferenceLocation", attrib={"numericvalue": str(newx),"unit":"Um"})
            else:
                newz = float(seg[0][1]) / 1000.0
                refname = 'Z' + str(newz)
                print(refname)
                if refname in ref_dict:
                    refid = ref_dict[refname]
                else:
                    refid = 'nplcid'+str(start_id)
                    start_id += 1
                    plane = ET.SubElement(zrefplanes, "ocx:RefPlane", 
                                        attrib={"id": refid, "name": refname})
                    ref_dict[refname] = refid
                    ET.SubElement(plane, "ocx:ReferenceLocation", attrib={"numericvalue": str(newz),"unit":"Um"})

            line = ET.SubElement(CompositeCurve3D, "ocx:Line3D", attrib={"id": 'nplcid'+str(start_id), "refid": refid, 'parameter': '0'})
            
            expand3Dpoint(line, 'StartPoint', [seg[0][0] / 1000.0, y / 1000.0, seg[0][1] / 1000.0])
            expand3Dpoint(line, 'EndPoint', [seg[1][0] / 1000.0, y / 1000.0, seg[1][1] / 1000.0]) 
    return panel, out_idlist

def expand3Dpoint(line, name, point, ref = None, last_stiffener_id = None):

    global start_id
    if ref is not None:
        if ref['type'] == 'stiffener':
            ref_id = last_stiffener_id
            node = ET.SubElement(line, 'ocx:'+ name, attrib={'refid': ref_id, 'parameter': str(ref['parameter'] / 1000.0)})
        elif ref['type'] == 'stiffener2panel':

            node = ET.SubElement(line, 'ocx:'+ name, attrib={'refid': ref['refid'], 'parameter': str(ref['parameter'] / 1000.0),
                                                             'refid1': ref['refid1'], 'parameter1': str(ref['parameter1'] / 1000.0)})
        else:
            ref_name = ref['type'] + str(ref['value'] / 1000.0)
            ref_id = ref_dict[ref_name]
            node = ET.SubElement(line, 'ocx:'+ name, attrib={'refid': ref_id, 'parameter': str(ref['parameter'] / 1000.0)})
        
    else:
        node = ET.SubElement(line, 'ocx:'+ name)

    point = [round(i, 5) for i in point]

    ET.SubElement(node, "ocx:X", attrib={"numericvalue": str(point[0]), "unit":"Um"})
    ET.SubElement(node, "ocx:Y", attrib={"numericvalue": str(point[1]), "unit":"Um"})
    ET.SubElement(node, "ocx:Z", attrib={"numericvalue": str(point[2]), "unit":"Um"})

def add_StiffenedBy(panel, p1, p2, ref_info):
    global start_id
    StiffenedBylist = panel.findall("ocx:StiffenedBy")

    if len(StiffenedBylist) == 0:
        StiffenedBy = ET.SubElement(panel, "ocx:StiffenedBy")
    else:
        StiffenedBy = StiffenedBylist[0]



    stiffener_id = 'nplcid'+str(start_id)


    if len(ref_info) == 1:
        Stiffener = ET.SubElement(StiffenedBy, "ocx:Stiffener",
                            attrib={"id": stiffener_id, 
                                    "name":'PlatFormLongStiffener'})
            
        start_id += 1

        TraceLine = ET.SubElement(Stiffener, "ocx:TraceLine")

        lineid = 'nplcid'+str(start_id)
        line = ET.SubElement(TraceLine, "ocx:Line3D", attrib={"id": lineid,
                                                              "refid": ref_info[0][0],
                                                                "parameter": str(ref_info[0][1]  / 1000.0 )})
        start_id += 1


        expand3Dpoint(line, 'StartPoint', p1)
        expand3Dpoint(line, 'EndPoint', p2)
    else:
        Stiffener = ET.SubElement(StiffenedBy, "ocx:Stiffener",
                            attrib={"id": stiffener_id, 
                                    "name":'PlatFormLongStiffener'})
            
        start_id += 1

        TraceLine = ET.SubElement(Stiffener, "ocx:TraceLine")

        lineid = 'nplcid'+str(start_id)
        line = ET.SubElement(TraceLine, "ocx:Line3D", attrib={"id": lineid})
        start_id += 1

        ref = {
                'type':'stiffener2panel',
                'refid': ref_info[0][0],
                'parameter': ref_info[0][1],
                'refid1': ref_info[0][2],
                'parameter1': ref_info[0][3]
        }
        expand3Dpoint(line, 'StartPoint', p1, ref)

        ref = {
                'type':'stiffener2panel',
                'refid': ref_info[1][0],
                'parameter': ref_info[1][1],
                'refid1': ref_info[1][2],
                'parameter1': ref_info[1][3]
        }
        expand3Dpoint(line, 'EndPoint', p2, ref)

    return lineid

def generate_innerY(
    # 主甲板高度
    maindeck_z,
    # 四平台高度
    pf4_z,
    # 三平台高度
    pf3_z,
    # 二平台高度
    pf2_z,

    # 二平台以下布筋
    lt2_3_4_list =  [
        965,
        965,
        965
    ],

    # 二平台以上布筋
    lt2_4_3_list =  [
        965,
        965,
        965
    ],
    lt21_4_3_list = [
        1447,
        1447
    ],
    lt22_4_3 = 1845,

    bottom_xlist = None,
    top_xlist = None
):
    global start_id


    data_root = 'data'



    ocx_path = os.path.join(data_root, 'tmp.3docx')
    ocxtree = ET.parse(ocx_path)  # 替换为你的文件名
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
    # ref_dict = {}

    # 遍历 X、Y、Z 三个 RefPlanes 容器
    for container in [xrefplanes, yrefplanes, zrefplanes]:
        # 找出所有的 <ocx:RefPlane> 子节点
        for refplane in container.findall("ocx:RefPlane", NS):
            name = refplane.get('name')
            id_ = refplane.get('id')
            if name and id_:
                ref_dict[name] = id_




    x_list_json = os.path.join(data_root, 'x_list.json')
    with open(x_list_json, 'r', encoding='utf-8') as f:
        x_list = json.load(f)

    x_min = x_list[0][0]
    x_max = x_list[-1][-1]

    leftx = x_min
    rightx = x_max
    print(x_min, x_max)


    json1 = os.path.join(data_root, 'stepinfo/steps_result.json')

    # TODO
    stepinfo_json = os.path.join(data_root, 'stepinfo/dk2_sections.json')
    # stepinfo_json = r'C:\Users\weichang\Desktop\多方案GUI_v7\dk2_sections.json'
    # stepinfo_json = r'C:\Users\weichang\Desktop\多方案GUI_v7\H2873\dk2_sections_2873.json'


    y_max = get_max_y(json1)

    with open(stepinfo_json, 'r', encoding='utf-8') as f:
        stepinfo = json.load(f)

    z_cands = set()
    for group in stepinfo:
        sections = group['sections']
        for sec in sections:
            if sec["z"] >= pf4_z:
                z_cands.add(sec["z"])
                
    # z_cands.add(maindeck_z - lt22_4_3)
    z_cands.add(maindeck_z)
    z_cands = list(z_cands)
    z_cands.sort()
    z_cands.reverse()

    print(z_cands)
    

    def get_bound(z):
        leftbound = None
        rightbound = None

        for group in stepinfo:
            sections = group['sections']
            for sec in sections:
                
                if sec['z'] == z: 
                    # print(sec)
                    if leftbound == None and sec['y2'] == None:
                        # print(sec)
                        leftbound = group['yz_x'][1]
                    elif rightbound == None and sec['y1'] == None:
                        rightbound = group['yz_x'][0]
                
        return [leftbound, rightbound]


    # 右侧向下
    part1_edges = []
    # 右侧向左
    part2_edges = []
    # 左侧向上(逆序)
    part3_edges = []
    # 左侧向左（逆序）
    part4_edges = []


    top_edge = None
    bottom_edge = None


    pf2_idx = z_cands.index(pf2_z)
    pf3_idx = z_cands.index(pf3_z)
    pf4_idx = z_cands.index(pf4_z)


    writer = IGESControl_Writer()


    all_stiffs = []
    innerY_panel_rules = []


    for i, z in enumerate(z_cands):

        if i == len(z_cands) - 1:

            break

        curz = z_cands[i]
        nextz = z_cands[i+1]
        
        bounds = get_bound(curz)

        print(curz, nextz, bounds)

        if i == 0:
            top_edge = [(x_min, curz),(x_max, curz)]
        if i == len(z_cands) - 2:
            bottom_edge = [(bounds[1], nextz),(bounds[0], nextz)]



        part1_edges.append([(bounds[1], curz),(bounds[1], nextz)] if bounds[1] != None and bounds[1] != x_max else [(x_max, curz),(x_max, nextz)])
        part2_edges.append([(x_max, curz),(bounds[1], curz)] if bounds[1] != None and bounds[1] != x_max else None)

        part3_edges.append([(bounds[0], nextz),(bounds[0], curz)] if bounds[0] != None and bounds[0] != x_min else [(x_min, nextz),(x_min, curz)])
        part4_edges.append([(bounds[0], curz),(x_min, curz)] if bounds[0] != None and bounds[0] != x_min else None)


        if bounds[0] != None:
            x_min = bounds[0]
        if bounds[1] != None:
            x_max = bounds[1]
        innerY_panel_rules.append(
            make_panel_z_rule(curz, nextz, bounds, x_min, x_max, index=i + 1)
        )


        data_root = 'data'

        # # TODO
        # with open(os.path.join(data_root, "FR_info.json"), 'r', encoding='utf-8') as f:
        #     bottom_fr = json.load(f)
        # print(f"📌 Loaded {len(bottom_fr)} bottom_fr")
        # with open(os.path.join(data_root, "FR_info_top.json"), 'r', encoding='utf-8') as f:
        #     top_fr = json.load(f)
        # print(f"📌 Loaded {len(top_fr)} top_fr")

        # with open(r"C:\Users\weichang\Desktop\多方案GUI_v7\H2873\FR_info.json", 'r', encoding='utf-8') as f:
        #     bottom_fr = json.load(f)
        # print(f"📌 Loaded {len(bottom_fr)} bottom_fr")
        # with open(r"C:\Users\weichang\Desktop\多方案GUI_v7\H2873\FR_info_top.json", 'r', encoding='utf-8') as f:
        #     top_fr = json.load(f)
        # print(f"📌 Loaded {len(top_fr)} top_fr")

        # bottom_list = []
        # top_list = []
        # for fr in bottom_fr:
        #     bottom_list.append(fr.get("X_sum"))
        # for fr in top_fr:
        #     top_list.append(fr.get("X_sum"))


        bottom_list = bottom_xlist
        top_list = top_xlist

        bottom_list.sort()
        top_list.sort()



        newz = float(curz) / 1000.0
        refname = 'Z' + str(newz)
        if refname in ref_dict:
            Zrefid = ref_dict[refname]
        else:
            Zrefid = 'nplcid'+str(start_id)
            start_id += 1
            plane = ET.SubElement(zrefplanes, "ocx:RefPlane", 
                                attrib={"id": Zrefid, "name": refname})
            ref_dict[refname] = Zrefid
            ET.SubElement(plane, "ocx:ReferenceLocation", attrib={"numericvalue": str(newz),"unit":"Um"})

        # 绘制Z平面所在位置的    筋
        if i not in [0, pf2_idx, pf3_idx, pf4_idx]:
            if i < pf2_idx:
                x_list = top_list
            else:
                x_list = bottom_list

            leftend = x_min
            if bounds[0] != None:
                for j in range(len(x_list)):
                    if x_list[j] > leftend:
                        leftend = x_list[j]
                        break

            rightend = x_max
            if bounds[1] != None:
                for j in range(len(x_list)-1, -1, -1):
                    if x_list[j] < rightend:
                        rightend = x_list[j]
                        break

            tmpstiff = [[leftend, curz],[rightend, curz], [Zrefid, 0]]
            all_stiffs.append(tmpstiff)
            


            e = BRepBuilderAPI_MakeEdge(
                gp_Pnt(leftend, y_max, curz),
                gp_Pnt(rightend, y_max, curz),
            ).Edge()
            writer.AddShape(e)

            

        # 绘制Z平面之间的    筋
        print(z, i, pf2_idx)
        if i != 0:
            if pf2_idx - i == 2:
                space_list = lt21_4_3_list
            elif pf2_idx - i == 1:
                space_list = lt2_4_3_list
            else:
                space_list = lt2_3_4_list

            print(i, space_list)
            base_z = curz
            z_list = []
            for spacing in space_list[:-1]:
                curz -= spacing
                z_list.append(curz)


            for z in z_list:

                tmpstiff = [[x_min, z],[x_max, z], [Zrefid, abs(z - base_z)]]
                all_stiffs.append(tmpstiff)

                e = BRepBuilderAPI_MakeEdge(
                    gp_Pnt(x_min, y_max, z),
                    gp_Pnt(x_max, y_max, z),
                ).Edge()
                writer.AddShape(e)


    part3_edges.reverse()
    part4_edges.reverse()

    

    # # 右侧向下
    # part1_edges = []
    # # 右侧向左
    # part2_edges = []
    # # 左侧向上(逆序)
    # part3_edges = []
    # # 左侧向左（逆序）
    # part4_edges = []


    bottom_chain = []

    
    bottom_edges = []
    all_edges = [top_edge]
    for edge1, edge2 in zip(part2_edges, part1_edges):
        if edge1 is not None:
            all_edges.append(edge1)
            bottom_edges.append(edge1)
        if edge2 is not None:
            all_edges.append(edge2)
            # all_edges.append(edge2)
            print(edge2, edge2[0][0],rightx)
            if edge2[0][0] != rightx:
                # print(edge2)
                bottom_edges.append(edge2)

    bottom_edges.append(bottom_edge)
    all_edges.append(bottom_edge)


    for edge1, edge2 in zip(part3_edges, part4_edges):
        if edge1 is not None:
            all_edges.append(edge1)
            print(edge1, edge1[0][0],leftx)
            if edge1[0][0] != leftx:
                # print(edge1)
                bottom_edges.append(edge1)
        if edge2 is not None:
            all_edges.append(edge2)
            bottom_edges.append(edge2)


    bottom_chain = [
            [list(bottom_edges[i][0]), list(bottom_edges[i][1])]
            for i in range(len(bottom_edges))
        ]
    print(bottom_chain)

    print(part1_edges)
    print(part2_edges)
    print(part3_edges)
    print(part4_edges)
    print(top_edge)
    print(bottom_edge)
    print(all_edges)
    print(bottom_edges)
    # print(all_stiffs)

    export_innerY_longitudinal_z_rules(innerY_panel_rules, all_stiffs, y_max)
    merge_innerY_z_rules_into_longitudinal()

    panel, _ = create_panel(vessel, frametables, leftx, rightx, y_max, None, maindeck_z, keep_zbottom=False, bottom_chain=bottom_chain)


    for stiff in all_stiffs:

        start_p = stiff[0]
        end_p = stiff[1]
        ref_info = [stiff[2]]


        stiffener_id =  add_StiffenedBy(panel,
                                        [start_p[0] / 1000.0, y_max / 1000.0, start_p[1] / 1000.0],
                                        [end_p[0] / 1000.0, y_max / 1000.0, end_p[1] / 1000.0],
                                        ref_info) 


    w = BRepBuilderAPI_MakeWire()
    for (x1, z1), (x2, z2) in all_edges:
        print((x1, z1), (x2, z2))
        e = BRepBuilderAPI_MakeEdge(
            gp_Pnt(x1, y_max, z1),
            gp_Pnt(x2, y_max, z2),
        ).Edge()
        w.Add(e)


    wire = w.Wire()

    plane = gp_Pln(gp_Pnt(0, y_max, 0), gp_Dir(0, 1, 0))
    face = BRepBuilderAPI_MakeFace(plane, wire, True).Face()







    
    writer.AddShape(face)
    writer.Write(os.path.join(data_root, 'newneicangbi.igs'))


    ET.indent(ocxtree, space="  ", level=0)
    output_path = os.path.join(data_root, 'ocx_with_neicangbi.3docx')
    ocxtree.write(output_path, encoding="utf-8", xml_declaration=True)







if __name__ == '__main__':
    generate_innerY(
        # 主甲板高度
        30200,
        # 四平台高度
        5195,
        # 三平台高度
        13880,
        # 二平台高度
        22565,
        bottom_xlist=[77700.0, 81900.0, 86100.0, 90300.0, 92250.0, 96450.0, 100650.0, 104850.0, 106800.0, 111000.0, 115200.0, 119400.0, 121350.0, 125550.0, 129750.0, 133950.0, 135900.0, 140100.0, 144300.0, 148500.0, 150450.0, 154650.0, 158850.0, 163050.0, 165000.0, 169200.0, 173400.0, 177600.0, 179550.0, 183750.0, 187950.0, 192150.0, 194100.0, 198300.0, 202500.0, 206700.0, 208650.0, 212850.0, 217050.0, 221250.0, 223600.0, 227800.0, 232000.0, 236200.0, 238300.0, 241366.0, 244432.0, 247500.0, 249450.0, 253650.0, 257850.0, 262050.0, 264000.0, 268200.0, 272400.0, 276600.0, 278550.0, 282750.0, 286950.0, 291150.0, 293100.0, 297300.0, 301500.0, 305700.0, 307650.0, 311850.0, 316050.0, 320250.0, 322200.0, 326400.0, 330600.0, 334800.0],
        top_xlist=[84000.0, 92250.0, 98550.0, 106800.0, 113100.0, 121350.0, 127650.0, 135900.0, 142200.0, 150450.0, 156750.0, 165000.0, 171300.0, 179550.0, 185850.0, 194100.0, 200400.0, 208650.0, 214950.0, 223600.0, 229900.0, 238300.0, 242900.0, 249450.0, 255750.0, 264000.0, 270300.0, 278550.0, 284850.0, 293100.0, 299400.0, 307650.0, 313950.0, 322200.0, 328500.0]
    )

