import math
from OCC.Core.gp import gp_Pnt, gp_Dir, gp_Ax2, gp_Circ
from OCC.Core.Geom import Geom_Circle, Geom_TrimmedCurve
from OCC.Core.BRepBuilderAPI import BRepBuilderAPI_MakeEdge, BRepBuilderAPI_MakeWire
from OCC.Core.IGESControl import IGESControl_Writer
from OCC.Core.Interface import Interface_Static
from OCC.Core.GC import GC_MakeArcOfCircle
# 绘制DK2线条
def make_minor_arc_by_center(center, p1, p2):
    """用圆心+两点，生成劣弧（小于180°）"""
    r = center.Distance(p1)
    circ = gp_Circ(gp_Ax2(center, gp_Dir(0, 0, 1)), r)
    geom_circle = Geom_Circle(circ)

    def angle(p):
        return math.atan2(p.Y() - center.Y(), p.X() - center.X())

    u1 = angle(p1)
    u2 = angle(p2)

    if u1 < 0: u1 += 2 * math.pi
    if u2 < 0: u2 += 2 * math.pi

    du = u2 - u1
    if du < 0: du += 2 * math.pi

    if du > math.pi:
        u1, u2 = u2, u1  # 交换 → 劣弧

    arc = Geom_TrimmedCurve(geom_circle, u1, u2, True)
    return BRepBuilderAPI_MakeEdge(arc).Edge()


def make_dk2(
    z0,
    y1, y2,
    x1, x2,
    d1=1000, d2=50, d3=50, d4=600, d5=1950, d6=50, d7=50, d8=1000,
    r1=470, r2=470,
    filename="dk4.igs"
):
    wire_maker = BRepBuilderAPI_MakeWire()
    '''if x1 - d1 > 175865:
        p1 = gp_Pnt(175865, y1 - d2, z0)
    else:'''
    p1 = gp_Pnt(x1 - d1, y1 - d2, z0)
    if y1 > y2 :
        # ===== 截断线 ===== 
        '''if x1 - d1 > 175865:
            p0 = gp_Pnt(175865, y1, z0)
        else:'''
        p0 = gp_Pnt(x1 - d1, y1, z0)
        wire_maker.Add(BRepBuilderAPI_MakeEdge(p0, p1).Edge())
    
    # ===== 第一条直线 =====
    # p1 = gp_Pnt(x1 - d1, y1 - d2, z0)
    p2 = gp_Pnt(x1 - d3 - r1, y1 - d2, z0)
    wire_maker.Add(BRepBuilderAPI_MakeEdge(p1, p2).Edge())

    # ===== 第一段劣弧 =====
    arc1_center = gp_Pnt(x1 - d3 - r1, y1 - d2 - r1, z0)
    circle = gp_Circ(gp_Ax2(arc1_center, gp_Dir(0, 0, -1)), r1)
    arc1_p2 = gp_Pnt(x1 - d3, y1 - d2 - r1, z0)
    arc = GC_MakeArcOfCircle(circle, p2, arc1_p2, True).Value()
    edge_arc = BRepBuilderAPI_MakeEdge(arc).Edge()
    # wire_maker.Add(make_minor_arc_by_center(arc1_center, p2, arc1_p2))
    wire_maker.Add(edge_arc)

    if y1 < y2 :

        # ===== 第二条直线 =====
        p3 = gp_Pnt(x1 - d3, y1 - d2 - r1, z0)
        p4 = gp_Pnt(x1 - d3, y1 - d4, z0)
        wire_maker.Add(BRepBuilderAPI_MakeEdge(p3, p4).Edge())

        # ===== 第三条直线 =====
        p5 = gp_Pnt(x1 - d3, y1 - d4, z0)
        p6 = gp_Pnt(x2 + d6, y1 - d4, z0)
        wire_maker.Add(BRepBuilderAPI_MakeEdge(p5, p6).Edge())

        # ===== 第四条直线 =====
        p7 = gp_Pnt(x2 + d6, y1 - d4, z0)
        p8 = gp_Pnt(x2 + d6, y2 - d7 - r2, z0)
        wire_maker.Add(BRepBuilderAPI_MakeEdge(p7, p8).Edge())

    else:

        # ===== 第二条直线 =====
        p3 = gp_Pnt(x1 - d3, y1 - d2 - r1, z0)
        p4 = gp_Pnt(x1 - d3, y2 - d4, z0)
        wire_maker.Add(BRepBuilderAPI_MakeEdge(p3, p4).Edge())

        # ===== 第三条直线 =====
        p5 = gp_Pnt(x1 - d3, y2 - d4, z0)
        p6 = gp_Pnt(x2 + d6, y2 - d4, z0)
        wire_maker.Add(BRepBuilderAPI_MakeEdge(p5, p6).Edge())

        # ===== 第四条直线 =====
        p7 = gp_Pnt(x2 + d6, y2 - d4, z0)
        p8 = gp_Pnt(x2 + d6, y2 - d7 - r2, z0)
        wire_maker.Add(BRepBuilderAPI_MakeEdge(p7, p8).Edge())

    # ===== 第二段劣弧 =====
    arc2_center = gp_Pnt(x2 + d6 + r2, y2 - d7 - r2, z0)
    arc2_p2 = gp_Pnt(x2 + d6 + r2, y2 - d7, z0)
    circle = gp_Circ(gp_Ax2(arc2_center, gp_Dir(0, 0, -1)), r1)
    arc = GC_MakeArcOfCircle(circle, p8, arc2_p2, True).Value()
    edge_arc = BRepBuilderAPI_MakeEdge(arc).Edge()
    wire_maker.Add(edge_arc)
    
    # ===== 第五条直线 =====
    p9 = gp_Pnt(x2 + d6 + r2, y2 - d7, z0)
    '''if x2 + d8 < 175865:
        p10 = gp_Pnt(175865, y2 - d7, z0)
    else:'''
    p10 = gp_Pnt(x2 + d8, y2 - d7, z0)
    wire_maker.Add(BRepBuilderAPI_MakeEdge(p9, p10).Edge())

    if y1 < y2 :
        # ===== 截断线 ===== 
        '''if x2 + d8 < 175865:
            p0 = gp_Pnt(175865, y2, z0)
        else:'''
        p0 = gp_Pnt(x2 + d8, y2, z0)
        wire_maker.Add(BRepBuilderAPI_MakeEdge(p10, p0).Edge())

    if not wire_maker.IsDone():
        raise RuntimeError("Wire 构建失败")

    wire = wire_maker.Wire()

    # ===== 导出 IGES =====
    '''writer = IGESControl_Writer()
    Interface_Static.SetCVal("write.iges.unit", "MM")
    writer.AddShape(wire)
    writer.Write(filename)'''
    # print("dk2 wire edge count =", wire_maker.Wire().NbEdges())

    # print("✅ 已生成参数化 IGES：", filename)
    return wire