import math
from OCC.Core.gp import gp_Pnt, gp_Dir, gp_Ax2, gp_Circ
from OCC.Core.Geom import Geom_Circle, Geom_TrimmedCurve
from OCC.Core.BRepBuilderAPI import BRepBuilderAPI_MakeEdge, BRepBuilderAPI_MakeWire
from OCC.Core.IGESControl import IGESControl_Writer
from OCC.Core.Interface import Interface_Static
from OCC.Core.IGESControl import IGESControl_Writer
from OCC.Core.Interface import Interface_Static
from OCC.Core.BRepBuilderAPI import BRepBuilderAPI_MakeEdge
from OCC.Core.gp import gp_Pnt, gp_Dir, gp_Ax2, gp_Circ
from OCC.Core.GC import GC_MakeArcOfCircle
from OCC.Core.BRepBuilderAPI import BRepBuilderAPI_MakeEdge, BRepBuilderAPI_MakeFace

from OCC.Core.TopExp import TopExp_Explorer
from OCC.Core.TopAbs import TopAbs_EDGE
from OCC.Core.BRepAdaptor import BRepAdaptor_Curve
from OCC.Core.GeomAbs import GeomAbs_Line, GeomAbs_Circle
from OCC.Core.TopoDS import topods

# x_c, z_c = symbols('x_c z_c')


def point_to_list(pnt):
    """将 gp_Pnt 转为 [x, y, z]"""
    return [pnt.X() / 1000.0, pnt.Y() / 1000.0, pnt.Z() / 1000.0]

def extract_edge_info(edge):
    """提取一条边的信息：直线 or 圆弧"""
    curve = BRepAdaptor_Curve(edge)  # 获取几何曲线
    # curve = curve_handle.GetObject()

    start_param = curve.FirstParameter()
    end_param = curve.LastParameter()

    start_pnt = curve.Value(start_param)
    end_pnt = curve.Value(end_param)

    # 判断是否为直线
    if curve.GetType() == GeomAbs_Line:
        return {
            "type": "line",
            "start": point_to_list(start_pnt),
            "end": point_to_list(end_pnt)
        }

    # 判断是否为圆
    elif curve.GetType() == GeomAbs_Circle:


        mid_param = (start_param + end_param) / 2
        mid_pnt = curve.Value(mid_param)

        mid_pnt = curve.Value((start_param+end_param)/2)

        return {
            "type": "arc",
            "start": point_to_list(start_pnt),
            "end": point_to_list(end_pnt),
            "mid": point_to_list(mid_pnt),
        }

    else:
        # 其他类型（暂不支持）
        return {
            "type": "unknown",
            "start": point_to_list(start_pnt),
            "end": point_to_list(end_pnt)
        }


def export_edges_to_iges(edges, filename="edges.igs"):
    """
    edges: list of TopoDS_Edge（直线或弧）
    """
    writer = IGESControl_Writer()
    Interface_Static.SetCVal("write.iges.unit", "MM")

    for e in edges:
        writer.AddShape(e)

    writer.Write(filename)
    print(f"✅ 已生成 IGES 文件：{filename}")

def make_clockwise_arc_xz(center: gp_Pnt,
                           p_start: gp_Pnt,
                           p_end: gp_Pnt):
    """
    在 XZ 平面内，以 center 为圆心，
    从 p_start 出发，按顺时针方向画到 p_end 的圆弧
    """

    # 1. 半径
    radius = center.Distance(p_start)

    # 2. XZ 平面，法向量取 
    # Y → 顺时针
    axis = gp_Ax2(center, gp_Dir(0, 1, 0))

    # 3. 构造圆
    circle = gp_Circ(axis, radius)

    # 4. 构造顺时针圆弧（start → end）
    arc = GC_MakeArcOfCircle(circle, p_start, p_end, True).Value()

    # 5. 返回 Edge
    return BRepBuilderAPI_MakeEdge(arc).Edge(), radius

def make_B3_L1_ERER_new(
        y0,
        # A 与 C 
        x1, x2,
        # B TODO 支持斜线
        z1,    
        # 可变参数
        d1 = 1615,
        e1 = 400,
        e2 = 400,
        # R1 = 400,
        # R2 = 400,
        filename="B3_L1_ERER.igs"
        ):

    # 固定参数
    h1 = 15
    h2 = 15

    wire_maker = BRepBuilderAPI_MakeWire()
    edges_info = []

    z = z1 - d1

    # ===== 第一条直线 =====
    p1 = gp_Pnt(x1, y0, z)
    p2 = gp_Pnt(x2, y0, z)
   

    # ===== 第二条直线 =====
    if x1 < x2:
        p3 = gp_Pnt(x1 + e1 + h1, y0 , z)
        p4 = gp_Pnt(x2 - e2 - h2, y0 , z)
    else:
        p3 = gp_Pnt(x1 - e1 - h1, y0 , z)
        p4 = gp_Pnt(x2 + e2 + h2, y0 , z)

    

    # ===== 左圆弧与趾端 =====
    if x1 < x2:
        arc1_center = gp_Pnt(x1 + e1 + h1, y0, z - e1)
        arc1_p1 = gp_Pnt(x1 + h1, y0 , z - e1)
    else:
        arc1_center = gp_Pnt(x1 - e1 - h1, y0, z - e1)
        arc1_p1 = gp_Pnt(x1 - h1, y0 , z - e1)
    p5 = gp_Pnt(x1, y0, z - e1)
    


    # ===== 右圆弧与趾端 =====
    if x1 < x2:
        arc2_center = gp_Pnt(x2 - e2 - h2, y0, z - e2)
        arc2_p1 = gp_Pnt(x2 - h2, y0 , z - e2)
    else:
        arc2_center = gp_Pnt(x2 + e2 + h2, y0, z - e2)
        arc2_p1 = gp_Pnt(x2 + h2, y0 , z - e2)
    p6 = gp_Pnt(x2, y0, z - e2)

    edges = []
    # 添加直线和弧
    edges.append(BRepBuilderAPI_MakeEdge(p5, arc1_p1).Edge())
    arc1, r1 = make_clockwise_arc_xz(arc1_center, arc1_p1, p3)
    edges.append(arc1)
    edges.append(BRepBuilderAPI_MakeEdge(p3, p4).Edge())
    arc2, r2 = make_clockwise_arc_xz(arc2_center, p4, arc2_p1)
    edges.append(arc2)
    edges.append(BRepBuilderAPI_MakeEdge(arc2_p1, p6).Edge())

    tmp_edge = BRepBuilderAPI_MakeEdge(p5, arc1_p1).Edge()
    info = extract_edge_info(tmp_edge)
    info['ref'] = {
                    'start':{
                        'type': 'Z',
                        'value': z1,
                        'parameter': d1 + e1
                    },
                    'end':{
                        'type': 'X',
                        'value': x1,
                        'parameter': h1
                    },
                }
    edges_info.append(info)

    tmp_edge, r1 = make_clockwise_arc_xz(arc1_center, arc1_p1, p3)
    info = extract_edge_info(tmp_edge)
    info['ref'] = {
                    'parameter': r1
                    }
    edges_info.append(info)

    tmp_edge = BRepBuilderAPI_MakeEdge(p3, p4).Edge()
    info = extract_edge_info(tmp_edge)
    info['ref'] = {
                    'line':{
                        'type': 'Z',
                        'value': z1,
                        'parameter': d1
                    }
                }
    edges_info.append(info)

    tmp_edge, r2 = make_clockwise_arc_xz(arc2_center, p4, arc2_p1)
    info = extract_edge_info(tmp_edge)
    info['ref'] = {
                    'parameter': r2
                    }
    edges_info.append(info)

    tmp_edge = BRepBuilderAPI_MakeEdge(arc2_p1, p6).Edge()
    info = extract_edge_info(tmp_edge)
    info['ref'] = {
                    'start':{
                        'type': 'X',
                        'value': x2,
                        'parameter': h2
                    },
                    'end':{
                        'type': 'Z',
                        'value': z1,
                        'parameter': d1 + e2
                    },
                }
    edges_info.append(info)



    # ===== 闭合 Face (右、上、左) =====
    z_top = z1
    p_top_right = gp_Pnt(x2, y0, z_top)
    p_top_left = gp_Pnt(x1, y0, z_top)

    e_close_right = BRepBuilderAPI_MakeEdge(p6, p_top_right).Edge()
    e_close_top = BRepBuilderAPI_MakeEdge(p_top_right, p_top_left).Edge()
    e_close_left = BRepBuilderAPI_MakeEdge(p_top_left, p5).Edge()

    face_wire_maker = BRepBuilderAPI_MakeWire()
    for e in edges:
        face_wire_maker.Add(e)




    wire = face_wire_maker.Wire()
    

    
    # print(edges_info)

    # print(f"✅ 已生成参数化 Face IGES：{filename}")


    # 其余边界
    face_wire_maker.Add(e_close_right)
    face_wire_maker.Add(e_close_top)
    face_wire_maker.Add(e_close_left)
    wire = face_wire_maker.Wire()

    if not face_wire_maker.IsDone():
        raise RuntimeError("Face Wire 构建失败")

    final_face = BRepBuilderAPI_MakeFace(face_wire_maker.Wire()).Face()

    # ===== 导出 IGES =====
    writer = IGESControl_Writer()
    Interface_Static.SetCVal("write.iges.unit", "MM")
    writer.AddShape(final_face)
    writer.Write(filename)

    return final_face, edges_info

def make_B3_L1_ERES(
        y0,
        # A 与 C 
        x1, x2,
        # B TODO 支持斜线
        z1,    
        # 可变参数
        d1 = 150,
        d2 = 400,
        r1 = 400,
        gap1 = 35,
        angle1 = 30,
        filename="B3_L1_ERER.igs"
        ):

    # 固定参数
    h1 = 25
    h2 = 25

    wire_maker = BRepBuilderAPI_MakeWire()

    z = z1 - d1

    # ===== 左趾端 =====
    LToe_start = gp_Pnt(x1 + gap1, y0, z1)
    LToe_end = gp_Pnt(x1 + gap1, y0, z1 - h1)
   

    # ===== 左斜线 =====
    gap_end = gp_Pnt(x1 + gap1 + (d1 - h1) / math.tan(math.radians(angle1)), y0, z)

    

    # ===== 长直线 =====
    line_end = gp_Pnt(x2 - h2 - r1, y0, z)
    


    # ===== 右圆弧 =====  TODO r1和d2到底一不一样
    arc_center = gp_Pnt(x2 - h2 - r1, y0, z - r1)
    arc_end = gp_Pnt(x2 - h2, y0, z - r1)

    # ===== 右趾端 =====
    RToe_end = gp_Pnt(x2 , y0, z - r1)


    edges = []
    # 添加直线和弧
    edges.append(BRepBuilderAPI_MakeEdge(LToe_start, LToe_end).Edge())
    edges.append(BRepBuilderAPI_MakeEdge(LToe_end, gap_end).Edge())
    edges.append(BRepBuilderAPI_MakeEdge(gap_end, line_end).Edge())
    edges.append(make_clockwise_arc_xz(arc_center, line_end, arc_end))
    edges.append(BRepBuilderAPI_MakeEdge(arc_end, RToe_end).Edge())
    # 输出 IGES，不连 Wire
    export_edges_to_iges(edges, "../test_results/B3_L1_ERES_edges.igs")

    # ===== 导出 IGES =====
    wire_maker.Add(BRepBuilderAPI_MakeEdge(LToe_start, LToe_end).Edge())
    wire_maker.Add(BRepBuilderAPI_MakeEdge(LToe_end, gap_end).Edge())
    wire_maker.Add(BRepBuilderAPI_MakeEdge(gap_end, line_end).Edge())
    wire_maker.Add(make_clockwise_arc_xz(arc_center, line_end, arc_end))
    wire_maker.Add(BRepBuilderAPI_MakeEdge(arc_end, RToe_end).Edge())
    if not wire_maker.IsDone():
        raise RuntimeError("Wire 构建失败")

    wire = wire_maker.Wire()

    writer = IGESControl_Writer()
    Interface_Static.SetCVal("write.iges.unit", "MM")
    writer.AddShape(wire)
    out_path = "../test_results/" + filename
    # writer.Write(out_path)

    print("✅ 已生成参数化 IGES：", filename)
    return wire

if __name__ == "__main__":
    make_B3_L1_ERER_new(
        y0 = 0,
        x1 = -2000,
        x2 = 2000,
        z1 = 0,
        d1 = 1615,
        e1 = 400,
        e2 = 400,
        filename="B3_L1_ERER.igs"
    )

    # make_B3_L1_ERES(
    #     y0 = 0,
    #     x1 = -2000,
    #     x2 = 2000,
    #     z1 = 0,
    #     filename="B3_L1_ERES.igs"
    # )
