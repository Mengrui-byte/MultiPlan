import math
from OCC.Core.gp import gp_Pnt, gp_Ax2, gp_Dir
from OCC.Core.Geom import Geom_Ellipse, Geom_TrimmedCurve
from OCC.Core.BRepBuilderAPI import BRepBuilderAPI_MakeEdge
from OCC.Core.IGESControl import IGESControl_Writer
from OCC.Core.Interface import Interface_Static
from OCC.Core.TopoDS import TopoDS_Edge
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
from OCC.Core.gp import gp_Ax2, gp_Dir
from OCC.Core.Geom import Geom_Ellipse, Geom_TrimmedCurve
from OCC.Core.BRepBuilderAPI import BRepBuilderAPI_MakeEdge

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

def make_elliptical_arc(center, p1, p2, a, b, tolerance=1e-6):
    """构造椭圆弧，给定中心、两点、长轴、短轴"""

    axis = gp_Ax2(center, gp_Dir(0, 0, 1))  # 假设Z轴为法向
    ellipse = Geom_Ellipse(axis, a, b)

    def point_to_u(center, point, a, b):
        dx = point.X() - center.X()
        dy = point.Y() - center.Y()
        cos_u = dx / a
        sin_u = dy / b
        if abs(cos_u**2 + sin_u**2 - 1.0) > tolerance:
            raise ValueError(f"Point not on ellipse: {point}")
        u = math.atan2(sin_u, cos_u)
        if u < 0:
            u += 2 * math.pi
        return u

    u1 = point_to_u(center, p1, a, b)
    u2 = point_to_u(center, p2, a, b)
    # print(u1,u2)

    trimmed_curve = Geom_TrimmedCurve(ellipse, u2, u1, True)
    edge = BRepBuilderAPI_MakeEdge(trimmed_curve).Edge()
    return edge

def make_dk2(
    z0,
    y1, y2,
    x1, x2,
    d1=2300, d2=0, d3=20, d4=600, d5=1950, d6=20, d7=0, d8=2300,
    r11=900, r12=550,r21=900, r22=550,
    filename="dk2.igs"
):
    wire_maker = BRepBuilderAPI_MakeWire()

    # ===== 第一条直线 =====
    p1 = gp_Pnt(x1 - d1, y1 - d2, z0)
    p2 = gp_Pnt(x1 - d3 - r11, y1 - d2, z0)
    wire_maker.Add(BRepBuilderAPI_MakeEdge(p1, p2).Edge())

    # ===== 第一段劣弧 =====
    arc1_center = gp_Pnt(x1 - d3 - r11, y1 - d2 - r12, z0)
    p2 = p2
    p3 = gp_Pnt(x1 - d3, y1 - d2 - r12, z0)
    edge_arc = make_elliptical_arc(arc1_center, p2, p3, r11, r12)
    wire_maker.Add(edge_arc)
    
    if y1 < y2 :

        # ===== 第二条直线 =====
        p3 = p3
        p4 = gp_Pnt(x1 - d3, y1 - d4, z0)
        if p3.IsEqual(p4, 1e-6):
            print("⚠️ 跳过第二条直线：p3 与 p4 重合")
        else:
            wire_maker.Add(BRepBuilderAPI_MakeEdge(p3, p4).Edge())

        # ===== 第三条直线 =====
        p5 = p4
        p6 = gp_Pnt(x2 + d6, y1 - d4, z0)
        wire_maker.Add(BRepBuilderAPI_MakeEdge(p5, p6).Edge())

        # ===== 第四条直线 =====
        p7 = p6
        p8 = gp_Pnt(x2 + d6, y2 - d7 - r22, z0)
        if p7.IsEqual(p8, 1e-6):
            print("⚠️ 跳过第四条直线：p7 与 p8 重合")
        else:
            wire_maker.Add(BRepBuilderAPI_MakeEdge(p7, p8).Edge())

    else:
        # ===== 第二条直线 =====
        p3 = p3
        p4 = gp_Pnt(x1 - d3, y2 - d4, z0)
        if p3.IsEqual(p4, 1e-6):
            print("⚠️ 跳过第二条直线：p3 与 p4 重合")
        else:
            wire_maker.Add(BRepBuilderAPI_MakeEdge(p3, p4).Edge())

        # ===== 第三条直线 =====
        p5 = p4
        p6 = gp_Pnt(x2 + d6, y2 - d4, z0)
        wire_maker.Add(BRepBuilderAPI_MakeEdge(p5, p6).Edge())

        # ===== 第四条直线 =====
        p7 = p6
        p8 = gp_Pnt(x2 + d6, y2 - d7 - r22, z0)
        if p7.IsEqual(p8, 1e-6):
            print("⚠️ 跳过第四条直线：p7 与 p8 重合")
        else:
            wire_maker.Add(BRepBuilderAPI_MakeEdge(p7, p8).Edge())
       
    # ===== 第二段劣弧 =====
    arc2_center = gp_Pnt(x2 + d6 + r21, y2 - d7 - r22, z0)
    p8 = p8
    p9 = gp_Pnt(x2 + d6 + r21, y2 - d7, z0)
    edge_arc = make_elliptical_arc(arc2_center, p8, p9, r21, r22)
    wire_maker.Add(edge_arc)


    # ===== 第五条直线 =====
    p9 = p9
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

    # writer = IGESControl_Writer()
    # Interface_Static.SetCVal("write.iges.unit", "MM")
    # writer.AddShape(wire)
    # writer.Write(filename)
    # print("✅ 已成功导出")
    return wire

if __name__ == "__main__":
    make_dk2(
        z0= 32050,
        y1=23080, y2=23080,
        x1=300000.0, x2=302200.0,
        r11=900, r12=550,r21=900, r22=550,
        filename="dk2.igs"
    )


