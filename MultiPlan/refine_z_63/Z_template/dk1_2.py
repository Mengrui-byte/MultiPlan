import math
from OCC.Core.gp import gp_Pnt, gp_Dir, gp_Ax2, gp_Circ
from OCC.Core.Geom import Geom_Circle, Geom_TrimmedCurve
from OCC.Core.BRepBuilderAPI import BRepBuilderAPI_MakeEdge, BRepBuilderAPI_MakeWire
from OCC.Core.IGESControl import IGESControl_Writer
from OCC.Core.Interface import Interface_Static
from OCC.Core.TopExp import TopExp_Explorer
from OCC.Core.TopAbs import TopAbs_EDGE
from OCC.Core.BRepAdaptor import BRepAdaptor_Curve
from OCC.Core.GeomAbs import GeomAbs_Line, GeomAbs_Circle
from OCC.Core.TopoDS import topods
from OCC.Core.GC import GC_MakeArcOfCircle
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
    d1=2300, d2=50, d3=50, d4=600, d5=1950, d6=50, d7=50, d8=2300,
    r1=470, r2=470,
    filename="dk2.igs"
):
    wire_maker = BRepBuilderAPI_MakeWire()

    # ===== 第一条直线 =====
    p1 = gp_Pnt(x1 - d1, y1 - d2, z0)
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
        # print("!!!!!!!!!!!!!!!!!!!!!!!")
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
    # wire_maker.Add(make_minor_arc_by_center(arc2_center, p8, arc2_p2))


    # ===== 第五条直线 =====
    p9 = gp_Pnt(x2 + d6 + r2, y2 - d7, z0)
    p10 = gp_Pnt(x2 + d8, y2 - d7, z0)
    wire_maker.Add(BRepBuilderAPI_MakeEdge(p9, p10).Edge())

    if not wire_maker.IsDone():
        raise RuntimeError("Wire 构建失败")

    wire = wire_maker.Wire()
    edges_info = []
    exp = TopExp_Explorer(wire, TopAbs_EDGE)
    while exp.More():
        edge = topods.Edge(exp.Current())
        info = extract_edge_info(edge)
        edges_info.append(info)
        exp.Next()
    
    # print(edges_info)
    # ===== 导出 IGES =====
    # writer = IGESControl_Writer()
    # Interface_Static.SetCVal("write.iges.unit", "MM")
    # writer.AddShape(wire)
    # writer.Write(filename)
    # print("dk2 wire edge count =", wire_maker.Wire().NbEdges())

    # print("✅ 已生成参数化 IGES：", filename)
    return wire



# # ===========================
# # 示例：调用
# # ===========================
if __name__ == "__main__":
    make_dk2(
        z0=19670.0,
        y1=10290.0, y2=2730.0,
        x1=320250.0, x2=322200.0,
        d1=6300, d2=50, d3=50, d4=600, d5=1950, d6=50, d7=50, d8=6700,
        r1=470, r2=470,
        filename="parametric_minor_arc.igs"
    )
