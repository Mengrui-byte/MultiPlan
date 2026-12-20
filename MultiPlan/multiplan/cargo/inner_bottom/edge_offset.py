from OCC.Core.IGESControl import IGESControl_Reader, IGESControl_Writer
from OCC.Core.BRepExtrema import BRepExtrema_DistShapeShape
from OCC.Core.gp import gp_Pnt
from OCC.Core.BRepBuilderAPI import (
    BRepBuilderAPI_MakeVertex,
    BRepBuilderAPI_MakeEdge
)
from OCC.Core.BRep import BRep_Builder
from OCC.Core.IFSelect import IFSelect_RetDone
from OCC.Core.TopExp import TopExp_Explorer
from OCC.Core.TopAbs import TopAbs_EDGE
from OCC.Core.TopoDS import topods, TopoDS_Compound
from OCC.Core.Interface import Interface_Static
from multiplan.cargo.inner_bottom.templates.dk6 import make_dk6
from multiplan.cargo.inner_bottom.fore_end import make_IBE
import time
import xml.etree.ElementTree as ET
from OCC.Core.Interface import Interface_Static
from OCC.Core.BRep import BRep_Builder, BRep_Tool
from multiplan.cargo.geometry.ocx_section import extract_section_curves, SectionParams
import json
import os
start_id = 90000
OCX_NS = "http://data.dnvgl.com/Schemas/ocxXMLSchema"
XSI_NS = "http://www.w3.org/2001/XMLSchema-instance"
ET.register_namespace('ocx', OCX_NS)
ET.register_namespace("xsi", XSI_NS)
NS = {"ocx": OCX_NS, "xsi": XSI_NS}

TOL = 1e-9

# =========================================================
# 内底板轮廓参数
# =========================================================
# 船艏收尾台阶（dk6）的 X / Y 不再写死，从方案数据 dk2_sections.json 读取，
# 见 resolve_fore_step()。原写死 x1=305700、y1=2730。

# dk6 模板尺寸（模板几何，非方案数据）
DK6_R1 = 800.0
DK6_D1 = 6000.0
DK6_D2 = 50.0
DK6_D3 = 50.0
DK6_D4 = 2724.0

# 收尾段截面相对收尾台阶回退的叠合量（原写死 305650 = 305700 - 50）
SECTION_X_OVERLAP_MM = 50.0

# IBE 模板圆弧半径与布筋相对偏移（原写死 800 / 840）
IBE_R1 = 800.0
IBE_R2 = 800.0
STIFFENER_OFFSET = 800.0
STIFFENER_INSET = 840.0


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
    # if len(ref_info) == 1:
    Stiffener = ET.SubElement(StiffenedBy, "ocx:Stiffener",
                        attrib={"id": stiffener_id, 
                                "name":'ZStiffener'})
        
    start_id += 1

    TraceLine = ET.SubElement(Stiffener, "ocx:TraceLine")
    line = ET.SubElement(TraceLine, "ocx:Line3D", 
                            attrib={"id": 'nplcid'+str(start_id)})
    start_id += 1


    expand3Dpoint(line, 'StartPoint', p1, {"refid": ref_info[0][0],"parameter": str(ref_info[0][1]/1000),"refid1": ref_info[0][2],"parameter1": str(ref_info[0][3]/1000)})
    expand3Dpoint(line, 'EndPoint', p2, {"refid": ref_info[1][0],"parameter": str(ref_info[1][1]/1000),"refid1": ref_info[1][2],"parameter1": str(ref_info[1][3]/1000)})
    

    return start_id - 1

def expand3Dpoint(line, name, point, att=None):

    if att == None:
        node = ET.SubElement(line, 'ocx:'+ name)
    else:
        node = ET.SubElement(line, 'ocx:'+ name, attrib=att)

    global start_id

    #　node = ET.SubElement(line, 'ocx:'+ name)

    point = [round(i, 5) for i in point]

    ET.SubElement(node, "ocx:X", attrib={"numericvalue": str(point[0]), "unit":"Um"})
    ET.SubElement(node, "ocx:Y", attrib={"numericvalue": str(point[1]), "unit":"Um"})
    ET.SubElement(node, "ocx:Z", attrib={"numericvalue": str(point[2]), "unit":"Um"})

def edge_points(edge):

    curve, u1, u2 = BRep_Tool.Curve(edge)

    p1 = curve.Value(u1)
    p2 = curve.Value(u2)

    return p1, p2


# =========================
# 全局缓存 + 计数
# =========================
distance_cache = {}
CALL_COUNT = 0
CACHE_HIT = 0


# =========================
# 1. 读取IGES
# =========================
def load_iges(path):
    reader = IGESControl_Reader()
    status = reader.ReadFile(path)
    if status != 1:
        raise RuntimeError("IGES file read failed")
    reader.TransferRoots()
    return reader.OneShape()


# =========================
# 2. 点到Shape最小距离（带缓存）
# =========================
def min_distance_to_shape(shape, x, y, z0):
    global CALL_COUNT, CACHE_HIT

    key = (round(x, 6), round(y, 6), round(z0, 6))

    if key in distance_cache:
        CACHE_HIT += 1
        return distance_cache[key]

    CALL_COUNT += 1
    if CALL_COUNT % 200 == 0:
        print(f"[CALL] {CALL_COUNT}, [CACHE HIT] {CACHE_HIT}")

    p = gp_Pnt(x, y, z0)
    vertex = BRepBuilderAPI_MakeVertex(p).Vertex()

    dist_calc = BRepExtrema_DistShapeShape(vertex, shape)
    dist_calc.Perform()

    if not dist_calc.IsDone():
        raise RuntimeError("Distance computation failed")

    dist = dist_calc.Value()
    distance_cache[key] = dist
    point_on_shape = dist_calc.PointOnShape2(1)
    # if dist<1000:
    #     print("point_on_shape",point_on_shape.X(),point_on_shape.Y(),point_on_shape.Z())
    #     print("point_input",p.X(),p.Y(),p.Z())
    #     print("dist",dist)
    return dist


# =========================
# 3. 是否满足安全距离
# =========================
def is_safe(shape, x, y, z0, min_dist_required):
    return min_distance_to_shape(shape, x, y, z0) > min_dist_required


# =========================
# 4. 找起始y索引（特殊情况1）
# =========================
def find_valid_start_index(shape, x_list, y_list,
                          ix_mid, z0, min_dist_required):

    for iy in reversed(range(len(y_list))):
        if is_safe(shape, x_list[ix_mid], y_list[iy], z0, min_dist_required):
            return iy

    raise RuntimeError("No valid start y found")


# =========================
# 4.5 船艏收尾台阶位置：从 dk2_sections.json 读取
# =========================
def load_dk2_sections(path):
    """读 dk2_sections.json，返回 [{'yz_x': [前, 后], 'sections': [...]}]。"""
    with open(path, 'r', encoding='utf-8') as f:
        return json.load(f)


def resolve_fore_step_x(dk2_sections, z_min):
    """从 dk2_sections 读取船艏收尾纵桁的 X（原写死 305700）。

    规则：在**内底板高度层**（``z == z_min``）里找 ``y1`` 或 ``y2`` 为
    ``None`` 的那一段，取它的 ``yz_x[0]``。

    本方案（1.json / dk2_sections.json）命中的是
    ``段15  yz_x=[305700.0, 307650.0]  z=2300  y1=0.0  y2=None``
    → X = 305700。这正是原来写死的那个值。

    找不到 Y=None 的位置时抛 ValueError，不再悄悄用 305700。
    """
    if not dk2_sections:
        raise ValueError("dk2_sections 为空，无法确定船艏收尾纵肋 X")

    z0 = float(z_min)
    for seg in dk2_sections:
        yz_x = seg.get('yz_x') or []
        if not yz_x:
            continue
        for sec in seg.get('sections') or []:
            z = sec.get('z')
            if z is None or abs(float(z) - z0) > TOL:
                continue
            if sec.get('y1') is None or sec.get('y2') is None:
                return float(yz_x[0])

    raise ValueError(
        "dk2_sections 中 z=%.1f 这一层找不到 y=None 的位置，无法确定收尾纵桁 X"
        % z0)


def resolve_fore_step_y(points):
    """轮廓点里 x 最大的那个点的 y（原写死 2730）。

    与 ``generate_and_export`` 的输出直接对应：轮廓最前端的收尾高度。
    """
    if not points:
        raise ValueError("内底板轮廓点为空，无法确定收尾台阶 Y")
    max_x_point = max(points, key=lambda p: p[0])
    return float(max_x_point[1])


# =========================
# 5. 单方向扫描（离散索引版）
# =========================
def scan_direction(shape, x_list, y_list,
                   ix_mid, iy_start,
                   direction,
                   z0, min_dist_required,
                   stop_x=None):
    """从 x_list[ix_mid] 沿 direction 扫描轮廓台阶。

    ``stop_x``：收尾纵桁的 X（由 dk2_sections 推导，见 resolve_fore_step）。
    只在向右扫描时生效；向左扫描遇 ix==0 即退出。
    """

    ix = ix_mid
    iy = iy_start
    turning_points = []

    while True:
        next_ix = ix + direction

        # ===== x边界 =====
        if next_ix < 0 or next_ix >= len(x_list):
            break

        x_next = x_list[next_ix]
        y_current = y_list[iy]

        print(f"[SCAN] dir={direction}, ix={ix}, iy={iy}")

        # ===== 判断是否安全 =====
        if is_safe(shape, x_next, y_current, z0, min_dist_required):
            ix = next_ix
        elif not is_safe(shape, x_next, y_current, z0, min_dist_required):
            # ===== 转折点 =====
            turning_points.append((x_list[ix], y_list[iy], z0))
            # print(min_distance_to_shape(shape, x_list[ix], y_list[iy], z0))
            # time.sleep(10000)
            # ===== y下降 =====
            iy -= 1
            if iy < 0:
                break

            # ===== 特殊情况2 =====
            while True:
                next_ix_check = ix + direction

                if next_ix_check < 0 or next_ix_check >= len(x_list):
                    turning_points.append((x_list[ix], y_list[iy], z0))
                    break

                x_try = x_list[next_ix_check]
                y_try = y_list[iy]

                if is_safe(shape, x_try, y_try, z0, min_dist_required):
                    break

                iy -= 1
                if iy < 0:
                    break
        if ix==0:
            # print("!!!!!!!!!!!!!")
            turning_points.append((x_list[ix], y_list[iy], z0))
            break
        # 到达收尾纵桁即收尾（原为写死 305700 的“特殊位置”，
        # 现在由 dk2_sections 推出的 stop_x 决定）
        if stop_x is not None and x_list[ix] >= stop_x:
            turning_points.append((stop_x, y_list[iy], z0))
            break

    return turning_points


# =========================
# 6. 构建台阶边
# =========================
# def build_step_edges(points):
#     edges = []

#     for i in range(len(points) - 1):
#         p1 = points[i]
#         p2 = points[i + 1]

#         if p1[1] == p2[1]:
#             edges.append((p1, p2))
#         else:
#             if p1[1] > p2[1]:
#                 high, low = p1, p2
#             else:
#                 high, low = p2, p1

#             mid = (high[0], low[1], high[2])

#             edges.append((high, mid))
#             edges.append((mid, low))

#     return edges


# =========================
# 7. edges → OCC
# =========================
# def edges_to_compound(edges):
#     builder = BRep_Builder()
#     compound = TopoDS_Compound()
#     builder.MakeCompound(compound)

#     for e in edges:
#         (x1, y1, z1), (x2, y2, z2) = e

#         if (x1, y1, z1) == (x2, y2, z2):
#             continue

#         p1 = gp_Pnt(x1, y1, z1)
#         p2 = gp_Pnt(x2, y2, z2)

#         edge = BRepBuilderAPI_MakeEdge(p1, p2).Edge()
#         builder.Add(compound, edge)

#     return compound


# =========================
# 8. 导出IGES
# =========================
def export_iges(shape, filename):
    writer = IGESControl_Writer()
    writer.AddShape(shape)

    status = writer.Write(filename)

    if status != IFSelect_RetDone:
        raise RuntimeError("IGES export failed")

    print(f"IGES exported to: {filename}")

# =========================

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

# =========================
# =========================
# 9. 主流程
# =========================
def generate_and_export(
        x_list,
        y_list,
        input_iges,
        output_iges,
        z0=2300,
        min_dist_required=1000,
        stop_x=None):
    """沿 Z 平面从船舯向两端扫描内底板轮廓台阶点。

    * ``stop_x``：向右扫描的收尾纵桁 X。为 None 时取 ``max(x_list)``，
      即扫到最后一个纵桁；要按方案收尾请传 ``resolve_fore_step()`` 得到的 X。
    """

    shape = load_iges(input_iges)

    ix_mid = len(x_list) // 2

    if stop_x is None:
        stop_x = x_list[-1] if x_list else None

    # 起始y
    iy_start = find_valid_start_index(
        shape, x_list, y_list, ix_mid, z0, min_dist_required
    )

    # 左右扫描（左扫与原代码一致：不传 stop_x，遇 ix==0 退出）
    left_points = scan_direction(
        shape, x_list, y_list,
        ix_mid, iy_start,
        -1,
        z0, min_dist_required
    )

    right_points = scan_direction(
        shape, x_list, y_list,
        ix_mid, iy_start,
        +1,
        z0, min_dist_required,
        stop_x=stop_x
    )

    # 拼接
    center = (x_list[ix_mid], y_list[iy_start], z0)

    all_points = list(reversed(left_points)) + [center] + right_points

    # edges = build_step_edges(all_points)

    # compound = edges_to_compound(edges)

    # export_iges(compound, output_iges)

    return all_points


def generate_inner_bottom_edge(points, x_list, input_ocx, output_ocx, z_min, start, end,
                               shape_iges_path=None,
                               fore_step_x=None,
                               fore_step_y=None,
                               work_dir='data'):
    """生成内底板轮廓边，并写入 OCX 布筋与船艏收尾段。

    船艏收尾台阶 dk6 的位置不再写死，由 ``resolve_fore_step_x`` /
    ``resolve_fore_step_y`` 决定：

    * ``fore_step_x``：缺省 = ``resolve_fore_step_x``（dk2_sections 中
      z=双层底高度层里 y=None 的位置），原写死 305700；
    * ``fore_step_y``：缺省 = ``resolve_fore_step_y``（轮廓点里 x 最大点的 y），
      原写死 2730。

    收尾段截面 ``xmin = step_x - SECTION_X_OVERLAP_MM``（原写死 305650），
    ``xmax = end``；触发条件 ``end >= step_x``（原 305700 / 305600）。
    中间文件写到 ``work_dir``（原写死当前目录 ``data``）。
    """
    if not points:
        raise ValueError("内底板轮廓点为空，无法确定船艏收尾台阶")

    if fore_step_x is None:
        step_x = resolve_fore_step_x(load_dk2_sections(
            os.path.join(work_dir, 'stepinfo/dk2_sections.json')), z_min)
    else:
        step_x = float(fore_step_x)

    if fore_step_y is None:
        step_y = resolve_fore_step_y(points)
    else:
        step_y = float(fore_step_y)

    work_dir = work_dir or 'data'
    if not os.path.isdir(work_dir):
        os.makedirs(work_dir)

    writer = IGESControl_Writer()
    writer_1 = IGESControl_Writer()
    Interface_Static.SetCVal("write.iges.unit", "MM")
    other_x = 0
    call_index = 0
    edge_source_map = {}

    edges = []
    Stiffeners = []
    #　将布筋信息先写入ｏｃｘ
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
    
    global start_id

    z = z_min
    x_min = start
    x_max = end
    # print(x_min,x_max)


    panel = ET.SubElement(vessel, "ocx:Panel", 
                                    attrib={"id": 'nplcid'+str(start_id), 
                                    "name":'Z'+str(int(z_min)),
                                    "ocx:functiontype": 'InnerBottom',
                                    "ocx:tightness": 'watertight'})
    start_id += 1
    ET.SubElement(panel, "Description").text = "InnerBottom"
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
        plane = ET.SubElement(yrefplanes, "ocx:RefPlane", 
                            attrib={"id": Yrefid, "name": refname})
        ref_dict[refname] = Yrefid
        ET.SubElement(plane, "ocx:ReferenceLocation", attrib={"numericvalue": str(newY),"unit":"Um"})
    newX = float(0) / 1000.0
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
    # print("1!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!")
    # outercontour = ET.SubElement(panel, "ocx:OuterContour")
    if end >= step_x:
        ET.SubElement(limited, "ocx:shellline", 
                    attrib={"refid": Zrefid,
                    "ocx:refType": "ocx:GridRef"
                    })
        outercontour = ET.SubElement(panel, "ocx:OuterContour")

        params = SectionParams(

            input_geometry=shape_iges_path or os.path.join(work_dir, "shape_3.igs"),
            axis="z",
            value=z,
            ymin=0,
            ymax=None,
            # 原写死 xmin=305650；改为收尾台阶位置回退叠合量
            xmin=step_x - SECTION_X_OVERLAP_MM,
            xmax=x_max,
            input_unit="mm",
            output_unit="Um",
            export_iges_path=os.path.join(work_dir, "section_curves.igs")
        )
        extract_section_curves(params, outercontour)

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

    # params = SectionParams(

    #         input_geometry=os.path.join('data', "shape_2.igs"),
    #         axis="z",
    #         value=z,
    #         ymin=0,
    #         ymax=None,
    #         xmin=305650,
    #         xmax=334800,
    #         input_unit="mm",
    #         output_unit="Um",
    #         export_iges_path=f"section_curves.igs"
    #     )
    # extract_section_curves(params, outercontour)
            
    
    for i in range(len(points)-1):

        if points[i][1]<points[i+1][1]:
            for index ,x in enumerate(x_list):

                if x >= points[i+1][0]:
                    other_x = x_list[index-1]
                    break
          
            wire = make_IBE(
                z0=z_min, y1=points[i][1], y2=points[i+1][1], x1=other_x, x2=points[i+1][0], 
                r1=IBE_R1, r2=IBE_R2,
                filename=os.path.join(work_dir, f"IBE_fore{i}.igs")
            )
            call_index += 1
            refid = 0
            if start<=points[i][0] and points[i+1][0]<=end:
                stiffener = BRepBuilderAPI_MakeEdge(gp_Pnt(other_x+STIFFENER_OFFSET, min(points[i][1],points[i+1][1]), z_min), gp_Pnt(points[i+1][0], max(points[i][1],points[i+1][1])-STIFFENER_INSET, z_min)).Edge()
                Stiffeners.append(stiffener)
                ref_info = [[ref_dict["X0.0"], (other_x+STIFFENER_OFFSET), ref_dict["Y0.0"], (min(points[i][1],points[i+1][1]))],
                            [ref_dict["X0.0"], points[i+1][0], ref_dict["Y0.0"], (max(points[i][1],points[i+1][1])-STIFFENER_INSET)]]
                refid = add_StiffenedBy(panel, 
                            [(other_x+STIFFENER_OFFSET) / 1000.0, (min(points[i][1],points[i+1][1])) / 1000.0, z_min / 1000.0], 
                            [points[i+1][0] / 1000.0, (max(points[i][1],points[i+1][1])-STIFFENER_INSET) / 1000.0, z_min / 1000.0],
                            ref_info)
            for e in edges_from_wire(wire):
                edges.append(e)
                
                edge_source_map[e] = {
                    "template": "IBE",
                    "call_index": call_index,
                    "z0": z_min,
                    "y1": points[i][1],
                    "y2": points[i+1][1],
                    "x1": other_x,
                    "x2": points[i+1][0],
                    "r1": IBE_R1,
                    "r2": IBE_R2,
                    "refid": "nplcid"+str(refid)
                }
            
            writer.AddShape(wire)

        elif points[i][1]>points[i+1][1]:
 
            for index, x in enumerate(x_list):
                if x > points[i][0]:
                    other_x = x
                    break
            wire = make_IBE(
                z0=z_min, y1=points[i][1], y2=points[i+1][1], x1=points[i][0], x2=other_x, 
                r1=IBE_R1, r2=IBE_R2,tag=True,
                filename=os.path.join(work_dir, f"IBE_fore{i}.igs")
            )
            call_index += 1
            refid = 0
            if start<=points[i][0] and points[i+1][0]<=end:
                stiffener = BRepBuilderAPI_MakeEdge(gp_Pnt(points[i][0], max(points[i][1],points[i+1][1])-STIFFENER_INSET, z_min), gp_Pnt(other_x-STIFFENER_OFFSET, min(points[i][1],points[i+1][1]), z_min)).Edge()
                Stiffeners.append(stiffener)
                ref_info = [[ref_dict["X0.0"], points[i][0], ref_dict["Y0.0"], max(points[i][1],points[i+1][1])-STIFFENER_INSET],
                            [ref_dict["X0.0"], other_x-STIFFENER_OFFSET, ref_dict["Y0.0"], min(points[i][1],points[i+1][1])]]
                refid = add_StiffenedBy(panel, 
                            [points[i][0] / 1000.0, (max(points[i][1],points[i+1][1])-STIFFENER_INSET) / 1000.0, z_min / 1000.0], 
                            [(other_x-STIFFENER_OFFSET) / 1000.0, min(points[i][1],points[i+1][1]) / 1000.0, z_min / 1000.0],
                            ref_info)
            for e in edges_from_wire(wire):
                edges.append(e)

                edge_source_map[e] = {
                    "template": "IBE_fore",
                    "call_index": call_index,
                    "z0": z_min,
                    "y1": points[i][1],
                    "y2": points[i+1][1],
                    "x1": points[i][0],
                    "x2": other_x,
                    "r1": IBE_R1,
                    "r2": IBE_R2,
                    "refid": "nplcid"+str(refid)
                }
            writer.AddShape(wire)
            
        else:
            continue
    # 船艏收尾台阶 dk6：位置由参数给（缺省 = 改造前的 x1=305700 / y1=2730，
    # 触发阈值 = 改造前的 end>=305600）
    if end >= step_x:
        wire = make_dk6(
            z0=z_min, y1=step_y, x1=step_x,
            r1=DK6_R1, d1=DK6_D1, d2=DK6_D2, d3=DK6_D3, d4=DK6_D4,
            filename=os.path.join(work_dir, "dk6.igs")
        )
        call_index += 1

        for e in edges_from_wire(wire):
            edges.append(e)
            edge_source_map[e] = {
                "template": "dk6",
                "call_index": call_index,
                "z0": z_min,
                "y1": step_y,
                "x1": step_x,
                "d1": DK6_D1,
                "d2": DK6_D2,
                "d3": DK6_D3,
                "d4": DK6_D4,
                "r1": DK6_R1
            }
        writer.AddShape(wire)
    

    writer.Write(os.path.join(work_dir, "IBE_fore_all.igs"))
    for e in Stiffeners:
        writer_1.AddShape(e)
    writer_1.Write(os.path.join(work_dir, "stiffeners.igs"))
    ET.indent(ocxtree, space="  ", level=0)
    ocxtree.write(output_ocx, encoding="utf-8", xml_declaration=True)
    return edges, edge_source_map, Stiffeners


# =============================
# 延展初始wires
# =============================




# =========================
# 10. 运行示例
# =========================
if __name__ == "__main__":

    x_list = [77700, 81900, 86100.0, 90300.0, 96450.0, 100650.0, 104850.0, 111000.0, 115200.0, 119400.0, 125550.0, 129750.0, 133950.0, 140100.0, 144300.0, 148500.0,
    154650.0, 158850.0, 163050.0, 169200.0, 173400.0, 179550.0, 183750.0, 187950.0, 194100.0, 198300.0, 202500.0, 208650.0, 212850.0, 217050.0, 223600.0, 227800.0, 232000.0, 238300.0, 241060.0, 244740.0, 249450.0, 252706.0, 255962.0, 259006.0, 264000.0, 267256.0, 270512.0, 273556.0, 278550.0, 281806.0, 285062.0, 288106.0, 293100.0, 296356.0, 299612.0, 302656.0, 305700.0, 307650.0, 310906.0, 314162.0, 317206.0, 320250.0, 322200.0, 325456.0, 328712.0, 331756.0, 334800.0]
    y_list = [2730.0,5250.0,7770.0,10290.0,12810.0,15330.0,17850.0,20370.0]

    input_iges = "shape_2.igs"
    output_iges = "result_path_1000.igs"

    min_dist_required = 1000

    points = generate_and_export(
        x_list,
        y_list,
        input_iges,
        output_iges,
        z0=2300,
        min_dist_required=min_dist_required
    )
    generate_inner_bottom_edge(points)

    # print("\n=== 转折点 ===")
    # for p in points:
    #     print(p)

    # print("\n=== 边数量 ===", len(edges))
