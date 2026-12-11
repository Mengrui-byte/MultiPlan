import math
from OCC.Core.gp import gp_Pnt, gp_Dir, gp_Ax2, gp_Circ
from OCC.Core.BRepBuilderAPI import BRepBuilderAPI_MakeEdge, BRepBuilderAPI_MakeWire
from OCC.Core.IGESControl import IGESControl_Writer
from OCC.Core.Interface import Interface_Static
from OCC.Core.GC import GC_MakeArcOfCircle
from OCC.Core.gp import gp_Pnt, gp_Vec, gp_Dir
from OCC.Core.GC import GC_MakeArcOfCircle
from OCC.Core.BRepBuilderAPI import BRepBuilderAPI_MakeEdge, BRepBuilderAPI_MakeWire

def offset_line(k_start, k_end, offset, tag=False):
    """偏移线段，tag=False 时向左偏移，tag=True 时向右偏移"""
    v_dir = gp_Vec(k_start, k_end)
    dx, dy = v_dir.X(), v_dir.Y()
    
    # 计算垂直向量：(-dy, dx) 是左侧法向量
    perp_vec = gp_Vec(-dy, dx, 0)
    len_perp = perp_vec.Magnitude()
    
    if len_perp < 1e-10:
        return k_start, k_end
    
    unit_perp = perp_vec.Normalized()
    
    if tag:
        unit_perp = unit_perp.Multiplied(-1.0)  # 右偏：反向法向量
    
    offset_vec = unit_perp.Multiplied(offset)
    
    return (
        gp_Pnt(k_start.X() + offset_vec.X(), k_start.Y() + offset_vec.Y(), k_start.Z()),
        gp_Pnt(k_end.X() + offset_vec.X(), k_end.Y() + offset_vec.Y(), k_end.Z())
    )


def project_point_to_line(E2: gp_Pnt, G2: gp_Pnt, C: gp_Pnt):
    """
    求点 C 在直线 E2G2 上的投影点
    """

    x1, y1 = E2.X(), E2.Y()
    x2, y2 = G2.X(), G2.Y()

    xc, yc = C.X(), C.Y()

    dx = x2 - x1
    dy = y2 - y1

    t = ((xc - x1)*dx + (yc - y1)*dy) / (dx*dx + dy*dy)

    xp = x1 + t*dx
    yp = y1 + t*dy

    return gp_Pnt(xp, yp, C.Z())

def line_circle_intersection(E3: gp_Pnt, G3: gp_Pnt, center: gp_Pnt, r: float, segment=True):

    x1, y1 = E3.X(), E3.Y()
    x2, y2 = G3.X(), G3.Y()

    cx, cy = center.X(), center.Y()

    dx = x2 - x1
    dy = y2 - y1

    # 二次方程参数
    A = dx*dx + dy*dy
    B = 2 * (dx*(x1 - cx) + dy*(y1 - cy))
    C = (x1 - cx)**2 + (y1 - cy)**2 - r*r

    disc = B*B - 4*A*C

    if disc < 0:
        return []

    sqrt_disc = math.sqrt(disc)

    t1 = (-B - sqrt_disc) / (2*A)
    t2 = (-B + sqrt_disc) / (2*A)

    points = []

    for t in [t1, t2]:

        if segment and not (0 <= t <= 1):
            continue

        x = x1 + t*dx
        y = y1 + t*dy

        points.append(gp_Pnt(x, y, E3.Z()))

    return points

def make_IBE(
    z0,
    y1, y2,
    x1, x2,
    d1=125, d2=125, d3=50, a=840,b=800,offset=25,
    r1=1500, r2=1000,tag=False,
    filename="IBE.igs"
):
    
    y_top = max(y1, y2)
    y_bot = min(y1, y2)

    if tag:
        p1 = gp_Pnt(x2 + d2, y_bot + d3, z0)
        E = gp_Pnt(x2 - b, y_bot, z0)
        G = gp_Pnt(x1, y_top-a, z0)
        T_end = gp_Pnt(x1 + d1, y_top, z0)
    else:
        p1 = gp_Pnt(x1 - d2, y_bot + d3, z0)
        E = gp_Pnt(x1 + b, y_bot, z0)
        G = gp_Pnt(x2, y_top-a, z0)
        T_end = gp_Pnt(x2 - d1, y_top, z0)

    # 1.偏移直线
    E2, G2 = offset_line(E, G, offset, tag)

    # 2.左侧圆弧
    # E2G2 直线
    k1 = (G2.Y() - E2.Y()) / (G2.X() - E2.X())
    b = E2.Y() - k1 * E2.X()
    # 圆心 x
    y_c = y_bot + d3 + r2
    # 直线偏移量
    offs = r2 * math.sqrt(k1**2 + 1)
    # 选择正确方向111111111111111111111111111
    x_c = (y_c - offs - b)/k1
    C = gp_Pnt(x_c, y_c, z0)   
    T_v = gp_Pnt(x_c,  y_bot + d3, z0)  #切点1
    a = k1
    b_line = -1
    c = b
    x0 = C.X()
    y0 = C.Y()
    den = a*a + b_line*b_line
    x_t = (b_line*(b_line*x0 - a*y0) - a*c) / den
    y_t = (a*(-b_line*x0 + a*y0) - b_line*c) / den
    T_s = gp_Pnt(x_t, y_t, z0)  #切点2

    # 3.右侧圆弧
    # 圆心 x
    if tag:
        x_c2 = x1 + d1 + r1
        # 直线偏移量
        offs2 = r1 * math.sqrt(k1**2 + 1)
        # 选择正确方向
        y_c2 = k1 * x_c2 + b + offs2

        C2 = gp_Pnt(x_c2, y_c2, z0)   #圆心，
        T_v2 = gp_Pnt(x1 + d1,  y_c2, z0)  #切点1
    else:
        x_c2 = x2 - d1 - r1
        # 直线偏移量
        offs2 = r1 * math.sqrt(k1**2 + 1)
        # 选择正确方向
        y_c2 = k1 * x_c2 + b + offs2

        C2 = gp_Pnt(x_c2, y_c2, z0)   #圆心，
        T_v2 = gp_Pnt(x2 - d1,  y_c2, z0)  #切点1

    x1 = C2.X()
    y1 = C2.Y()
    x_t1 = (b_line*(b_line*x1 - a*y1) - a*c) / den
    y_t1 = (a*(-b_line*x1 + a*y1) - b_line*c) / den
    T_s2 = gp_Pnt(x_t1, y_t1, z0)  #切点2

    # 4.围线圈
    wire_maker = BRepBuilderAPI_MakeWire()
    if tag:
        # ===== 第一条直线 =====
        wire_maker.Add(BRepBuilderAPI_MakeEdge(T_end, T_v2).Edge())
        # ===== 第一段劣弧 =====
        circle1 = gp_Circ(gp_Ax2(C2 , gp_Dir(0, 0, 1)), r1)
        arc1 = GC_MakeArcOfCircle(circle1, T_v2, T_s2, True).Value()
        edge_arc1 = BRepBuilderAPI_MakeEdge(arc1).Edge()
        wire_maker.Add(edge_arc1)
        # ===== 第二条直线 =====
        wire_maker.Add(BRepBuilderAPI_MakeEdge(T_s2, T_s).Edge())
        # ===== 第二段劣弧 =====
        circle = gp_Circ(gp_Ax2(C, gp_Dir(0, 0, 1)), r2)
        arc = GC_MakeArcOfCircle(circle,T_s, T_v, True).Value()
        edge_arc = BRepBuilderAPI_MakeEdge(arc).Edge()
        wire_maker.Add(edge_arc)
        # ===== 第三条直线 =====
        wire_maker.Add(BRepBuilderAPI_MakeEdge(T_v, p1).Edge())
    else:
        # ===== 第一条直线 =====
        wire_maker.Add(BRepBuilderAPI_MakeEdge(p1, T_v).Edge())
        # ===== 第一段劣弧 =====
        circle = gp_Circ(gp_Ax2(C, gp_Dir(0, 0, 1)), r2)
        # arc = GC_MakeArcOfCircle(circle, T_v,T_s, False).Value()
        arc = GC_MakeArcOfCircle(circle, T_v,T_s, True).Value()
        edge_arc = BRepBuilderAPI_MakeEdge(arc).Edge()
        wire_maker.Add(edge_arc)
        # ===== 第二条直线 =====
        wire_maker.Add(BRepBuilderAPI_MakeEdge(T_s, T_s2).Edge())
        # ===== 第二段劣弧 =====
        circle1 = gp_Circ(gp_Ax2(C2 , gp_Dir(0, 0, 1)), r1)
        # arc1 = GC_MakeArcOfCircle(circle1, T_s2, T_v2,False).Value()
        arc1 = GC_MakeArcOfCircle(circle1, T_s2, T_v2,True).Value()
        edge_arc1 = BRepBuilderAPI_MakeEdge(arc1).Edge()
        wire_maker.Add(edge_arc1)
        # ===== 第三条直线 =====
        wire_maker.Add(BRepBuilderAPI_MakeEdge(T_v2, T_end).Edge())
    # iges_writer = IGESControl_Writer()
    # Interface_Static.SetCVal("write.iges.unit", "MM")
    # iges_writer.AddShape(BRepBuilderAPI_MakeEdge(T_end, T_v2).Edge())
    # iges_writer.AddShape(edge_arc)
    # iges_writer.AddShape(BRepBuilderAPI_MakeEdge(T_s2, T_s).Edge())
    # iges_writer.AddShape(edge_arc1)
    # iges_writer.AddShape(BRepBuilderAPI_MakeEdge(T_v, p1).Edge())
    # iges_writer.AddShape(BRepBuilderAPI_MakeEdge(E,G).Edge())
    # iges_writer.Write("11111.igs")

    wire = wire_maker.Wire()

    if wire_maker.IsDone():
        # final_face = BRepBuilderAPI_MakeFace(wire_maker.Wire()).Face()
        writer = IGESControl_Writer()
        Interface_Static.SetCVal("write.iges.unit", "MM")
        writer.AddShape(wire)
        # writer.AddShape(BRepBuilderAPI_MakeEdge(E, G).Edge())
        # writer.Write(filename)
        print(f"✅ 已成功生成 Face 并导出：{filename}")
        return wire
    return None

# # ===========================
# # 示例：调用
# # ===========================
if __name__ == "__main__":
    from dk6 import make_dk6
    writer = IGESControl_Writer()
    Interface_Static.SetCVal("write.iges.unit", "MM")
    wire = make_IBE(
        z0=2300, y1=7770, y2=10290, x1=81900, x2=86100, 
        r1=800, r2=800,
        filename="IBE_fore.igs"
    )
    writer.AddShape(wire)
    wire = make_IBE(
        z0=2300, y1=10290, y2=12810, x1=92250, x2=96450, 
        r1=800, r2=800,
        filename="IBE_fore_9.igs"
    )
    writer.AddShape(wire)
    wire = make_IBE(
        z0=2300, y1=12810, y2=15330, x1=96450, x2=100650, 
        r1=800, r2=800,
        filename="IBE_fore_1.igs"
    )
    writer.AddShape(wire)
    wire = make_IBE(
        z0=2300, y1=15330, y2=17850, x1=106800, x2=111000, 
        r1=800, r2=800,
        filename="IBE_fore_2.igs"
    )
    writer.AddShape(wire)
    wire = make_IBE(
        z0=2300, y1=15330, y2=17850, x1=232000, x2=236200, 
        r1=800, r2=800,tag=True,
        filename="IBE_fore_3.igs"
    )
    writer.AddShape(wire)
    wire = make_IBE(
        z0=2300, y1=12810, y2=15330, x1=244740, x2=247500, 
        r1=800, r2=800,tag=True,
        filename="IBE_fore_4.igs"
    )
    writer.AddShape(wire)
    wire = make_IBE(
        z0=2300, y1=10290, y2=12810, x1=255962, x2=259006, 
        r1=800, r2=800,tag=True,
        filename="IBE_fore_5.igs"
    )
    writer.AddShape(wire)
    wire = make_IBE(
        z0=2300, y1=7770, y2=10290, x1=267256, x2=270512, 
        r1=800, r2=800,tag=True,
        filename="IBE_fore_6.igs"
    )
    writer.AddShape(wire)
    wire = make_IBE(
        z0=2300, y1=5250, y2=7770, x1=281806, x2=285062, 
        r1=800, r2=800,tag=True,
        filename="IBE_fore_7.igs"
    )
    writer.AddShape(wire)
    wire = make_IBE(
        z0=2300, y1=2730, y2=5250, x1=296356, x2=299612, 
        r1=800, r2=800,tag=True,
        filename="IBE_fore_8.igs"
    )
    writer.AddShape(wire)
    wire = make_dk6(
        z0=2300, y1=2730, x1=305700, r1=800
    )
    writer.AddShape(wire)
    writer.Write("IBE_fore_all.igs")

 