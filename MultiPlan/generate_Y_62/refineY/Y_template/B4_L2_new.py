import math
from OCC.Core.gp import gp_Pnt, gp_Dir, gp_Ax2, gp_Circ
from OCC.Core.Geom import Geom_Circle, Geom_TrimmedCurve
from OCC.Core.BRepBuilderAPI import BRepBuilderAPI_MakeEdge, BRepBuilderAPI_MakeWire, BRepBuilderAPI_MakeFace
from OCC.Core.IGESControl import IGESControl_Writer
from OCC.Core.Interface import Interface_Static
from OCC.Core.GC import GC_MakeArcOfCircle

def export_edges_to_iges(edges, filename="edges.igs"):
    writer = IGESControl_Writer()
    Interface_Static.SetCVal("write.iges.unit", "MM")
    for e in edges:
        writer.AddShape(e)
    writer.Write(filename)
    print(f"✅ 已生成 IGES 文件：{filename}")

def make_clockwise_arc_xz(center: gp_Pnt, p_start: gp_Pnt, p_end: gp_Pnt):
    dist = p_start.Distance(p_end)
    if dist < 1e-4:
        return BRepBuilderAPI_MakeEdge(p_start, p_end).Edge()
    radius = center.Distance(p_start)
    axis = gp_Ax2(center, gp_Dir(0, 1, 0))
    circle = gp_Circ(axis, radius)
    try:
        arc_builder = GC_MakeArcOfCircle(circle, p_start, p_end, True)
        if arc_builder.IsDone():
            return BRepBuilderAPI_MakeEdge(arc_builder.Value()).Edge()
    except:
        pass
    return BRepBuilderAPI_MakeEdge(p_start, p_end).Edge()

def make_B4_L2_ERES_new(
        y0, x1, x2, z1, z2,   
        d1 = 50.0, d2 = 150.0, e1 = 1600.0,
        angle1 = 30.0, gap1 = 35.0, l1 = 600.0, l2 = 300.0,
        filename="B4_L2_ERES.igs"
        ):
    h1, h2 = 15, 15

    # 1. 计算斜线 B 的参数 (z = k*x + b_B)
    k = (l1 - l2) / (x2 - x1) if x2 != x1 else 0
    b_ref = z1 - l1 - k * x1
    b_B = b_ref - d1 * math.sqrt(1 + k**2)

    edges = []

    # ===== A趾端 (水平) =====
    AToe_start = gp_Pnt(x1, y0, z1 - e1)
    AToe_end = gp_Pnt(x1 + h1, y0, z1 - e1)
    edges.append(BRepBuilderAPI_MakeEdge(AToe_start, AToe_end).Edge())

    # ===== 自动计算 AB弧半径 r1 (起始切线垂直向上) =====
    X0, Z0 = x1 + h1, z1 - e1
    # 距离公式解得 r1 = (k*X0 - Z0 + b_B) / (sqrt(k^2+1) - k)
    C0 = k * X0 - Z0 + b_B
    denom = math.sqrt(k**2 + 1) - k
    r1_auto = abs(C0) / denom if abs(denom) > 1e-6 else abs(C0)
    
    # 圆心在 AToe_end 水平右侧
    ABarc_center = gp_Pnt(X0 + r1_auto, y0, Z0)
    # 切点计算
    ABarc_end = gp_Pnt(ABarc_center.X() - k * r1_auto / math.sqrt(k**2 + 1), 
                       y0, 
                       ABarc_center.Z() + r1_auto / math.sqrt(k**2 + 1))
    
    edges.append(make_clockwise_arc_xz(ABarc_center, AToe_end, ABarc_end))
    
    # ===== BC弧 (保持之前的安全计算) =====
    r2_auto = 400.0
    xc2 = x2 - d2 - r2_auto
    zc2 = k * xc2 + b_B - r2_auto * math.sqrt(1 + k**2)
    BCarc_center = gp_Pnt(xc2, y0, zc2)
    LineEnd_closeTo_B = gp_Pnt(xc2 - k * r2_auto / math.sqrt(1 + k**2), 
                               y0, 
                               zc2 + r2_auto / math.sqrt(1 + k**2))
    BCarc_end = gp_Pnt(x2 - d2, y0, zc2)
    
    # ===== 贴B线 (连接两个弧) =====
    edges.append(BRepBuilderAPI_MakeEdge(ABarc_end, LineEnd_closeTo_B).Edge())

    # ===== BC弧构建 =====
    edges.append(make_clockwise_arc_xz(BCarc_center, LineEnd_closeTo_B, BCarc_end))
    
    # ===== 贴C线、斜线与趾端 =====
    CToe_start = gp_Pnt(x2 - h2, y0, z2 + gap1)
    CToe_end = gp_Pnt(x2, y0, z2 + gap1)
    LineEnd_closeTo_C = gp_Pnt(x2 - d2, y0, z2 + gap1 + (d2 - h2) / math.tan(math.radians(angle1)))
    
    edges.append(BRepBuilderAPI_MakeEdge(BCarc_end, LineEnd_closeTo_C).Edge())
    edges.append(BRepBuilderAPI_MakeEdge(LineEnd_closeTo_C, CToe_start).Edge())
    edges.append(BRepBuilderAPI_MakeEdge(CToe_start, CToe_end).Edge())

    # ===== 闭合 Face (右、上、左) =====
    all_zs = [p.Z() for p in [AToe_start, AToe_end, ABarc_end, LineEnd_closeTo_B, BCarc_end, CToe_end]]
    z_top = z1
    p_top_right = gp_Pnt(x2, y0, z_top)
    p_top_left = gp_Pnt(x1, y0, z_top)
    
    e_close_right = BRepBuilderAPI_MakeEdge(CToe_end, p_top_right).Edge()
    e_close_top = BRepBuilderAPI_MakeEdge(p_top_right, p_top_left).Edge()
    e_close_left = BRepBuilderAPI_MakeEdge(p_top_left, AToe_start).Edge()
    
    wire_maker = BRepBuilderAPI_MakeWire()
    for e in edges: wire_maker.Add(e)
    wire_maker.Add(e_close_right)
    wire_maker.Add(e_close_top)
    wire_maker.Add(e_close_left)
    
    if wire_maker.IsDone():
        final_face = BRepBuilderAPI_MakeFace(wire_maker.Wire()).Face()
        writer = IGESControl_Writer()
        Interface_Static.SetCVal("write.iges.unit", "MM")
        writer.AddShape(final_face)
        writer.Write(filename)
        print(f"✅ 已成功生成 Face 并导出：{filename} (r1_auto={r1_auto:.2f})")
        return final_face
    return None

def make_B4_L2_ESES(y0, x1, x2, z1, z2, d1=150.0, d2=150.0, r1=400.0, gap1=35.0, gap2=35.0, angle1=30.0, angle2=30.0, filename="B4_L2_ESES.igs"):
    h1, h2 = 15, 15
    wire_maker = BRepBuilderAPI_MakeWire()
    BToe_start = gp_Pnt(x1 + gap1, y0, z1)
    BToe_end = gp_Pnt(x1 + gap1, y0, z1 - h1)
    LineStart_closeTo_B = gp_Pnt(x1 + gap1 + (d1 - h1) / math.tan(math.radians(angle1)), y0, z1 - d1)
    LineEnd_closeTo_B = gp_Pnt(x2 - d2 - r1, y0, z1 - d1)
    wire_maker.Add(BRepBuilderAPI_MakeEdge(BToe_start, BToe_end).Edge())
    wire_maker.Add(BRepBuilderAPI_MakeEdge(BToe_end, LineStart_closeTo_B).Edge())
    wire_maker.Add(BRepBuilderAPI_MakeEdge(LineStart_closeTo_B, LineEnd_closeTo_B).Edge())
    BCarc_center = gp_Pnt(x2 - d2 - r1, y0, z1 - d1 - r1)
    BCarc_end = gp_Pnt(x2 - d2, y0, z1 - d1 - r1)
    wire_maker.Add(make_clockwise_arc_xz(BCarc_center, LineEnd_closeTo_B, BCarc_end))
    CToe_start = gp_Pnt(x2 - h2, y0, z2 + gap1)
    CToe_end = gp_Pnt(x2, y0, z2 + gap1)
    LineEnd_closeTo_C = gp_Pnt(x2 - d2, y0, z2 + gap1 + (d2 - h2) / math.tan(math.radians(angle1)))
    wire_maker.Add(BRepBuilderAPI_MakeEdge(BCarc_end, LineEnd_closeTo_C).Edge())
    wire_maker.Add(BRepBuilderAPI_MakeEdge(LineEnd_closeTo_C, CToe_start).Edge())
    wire_maker.Add(BRepBuilderAPI_MakeEdge(CToe_start, CToe_end).Edge())
    if wire_maker.IsDone():
        wire = wire_maker.Wire()
        writer = IGESControl_Writer()
        Interface_Static.SetCVal("write.iges.unit", "MM")
        writer.AddShape(wire)
        writer.Write(filename)
        return wire
    return None

if __name__ == "__main__":
    make_B4_L2_ERES(y0=0, x1=0, x2=4000, z1=3000, z2=0, e1=1600.0, l1=1000.0, l2=300.0, filename="B4_L2_ERES.igs")
    make_B4_L2_ESES(y0=0, x1=0, x2=4000, z1=3000, z2=0, filename="B4_L2_ESES.igs")
