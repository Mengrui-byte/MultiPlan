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
from OCC.Core.BRepBuilderAPI import BRepBuilderAPI_MakeEdge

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
    return BRepBuilderAPI_MakeEdge(arc).Edge()

def make_B4_L3_ERER(
        y0,
        # A 与 C 
        x1, x2,
        # B 与 D
        z1, z2,   
        # 可变参数
        d1 = 310.0, d2 = 320.0, d3 = 320.0,
        e1 = 210.0, e2 = 210.0,
        r1 = 410.0, r2 = 420.0, r3 = 430.0, r4 = 440.0,
        filename="B4_L3_ERER.igs"
        ):

    # 固定参数
    h1 = 15
    h2 = 15

    wire_maker = BRepBuilderAPI_MakeWire()

    # ===== D左趾端 与 AD圆弧 =====
    DLToe_start = gp_Pnt(x1 + d1 + e1, y0, z2)
    DLToe_end = gp_Pnt(x1 + d1 + e1, y0, z2 + h1)

    tmp_rad1 = math.asin((r1 - e1) / r1)      # 弧度
    delta_z1 = r1 * math.cos(tmp_rad1)
    ADarc_center = gp_Pnt(x1 + d1 + r1, y0, z2 + h1 + delta_z1)
    ADarc_end = gp_Pnt(x1 + d1, y0, z2 + h1 +delta_z1)

    wire_maker.Add(BRepBuilderAPI_MakeEdge(DLToe_start, DLToe_end).Edge())
    wire_maker.Add(make_clockwise_arc_xz(ADarc_center, DLToe_end, ADarc_end))

    # ===== 贴A线 =====
    LineEnd_closeTo_A = gp_Pnt(x1 + d1, y0, z1 - d2 - r2)
    wire_maker.Add(BRepBuilderAPI_MakeEdge(ADarc_end, LineEnd_closeTo_A).Edge())

    # ===== AB弧 =====
    ABarc_center = gp_Pnt(x1 + d1 + r2, y0, z1 - d2 - r2)
    ABarc_end = gp_Pnt(x1 + d1 + r2, y0, z1 - d2)
    wire_maker.Add(make_clockwise_arc_xz(ABarc_center, LineEnd_closeTo_A, ABarc_end))
 
    # ===== 贴B线 =====
    LineEnd_closeTo_B = gp_Pnt(x2 - d3 - r3, y0, z1 - d2)
    wire_maker.Add(BRepBuilderAPI_MakeEdge(ABarc_end, LineEnd_closeTo_B).Edge())

    # ===== BC弧 =====
    BCarc_center = gp_Pnt(x2 - d3 - r3, y0, z1 - d2 - r3)
    BCarc_end = gp_Pnt(x2 - d3 , y0, z1 - d2 - r3)
    wire_maker.Add(make_clockwise_arc_xz(BCarc_center, LineEnd_closeTo_B, BCarc_end))
    
    # ===== D右趾端 与 CD圆弧 与 贴C线 =====
    DRToe_end = gp_Pnt(x2 - d3 - e2, y0, z2)
    DRToe_start = gp_Pnt(x2 - d3 - e2, y0, z2 + h2)

    tmp_rad2 = math.asin((r4 - e2) / r4)      # 弧度
    delta_z2 = r4 * math.cos(tmp_rad2)
    CDarc_center = gp_Pnt(x2 - d3 - r4, y0, z2 + h2 + delta_z2)
    CDarc_start = gp_Pnt(x2 - d3, y0, z2 + h2 + delta_z2)
    
    wire_maker.Add(BRepBuilderAPI_MakeEdge(BCarc_end, CDarc_start).Edge())
    wire_maker.Add(make_clockwise_arc_xz(CDarc_center, CDarc_start, DRToe_start))
    wire_maker.Add(BRepBuilderAPI_MakeEdge(DRToe_start, DRToe_end).Edge())


    edges = []
    # 添加直线和弧
    edges.append(BRepBuilderAPI_MakeEdge(DLToe_start, DLToe_end).Edge())
    edges.append(make_clockwise_arc_xz(ADarc_center, DLToe_end, ADarc_end))
    edges.append(BRepBuilderAPI_MakeEdge(ADarc_end, LineEnd_closeTo_A).Edge())
    edges.append(make_clockwise_arc_xz(ABarc_center, LineEnd_closeTo_A, ABarc_end))
    edges.append(BRepBuilderAPI_MakeEdge(ABarc_end, LineEnd_closeTo_B).Edge())
    edges.append(make_clockwise_arc_xz(BCarc_center, LineEnd_closeTo_B, BCarc_end))
    edges.append(BRepBuilderAPI_MakeEdge(BCarc_end, CDarc_start).Edge())
    edges.append(make_clockwise_arc_xz(CDarc_center, CDarc_start, DRToe_start))
    edges.append(BRepBuilderAPI_MakeEdge(DRToe_start, DRToe_end).Edge())


    # 输出 IGES，不连 Wire
    export_edges_to_iges(edges, "../test_results/B4_L3_ERER_edges.igs")


    if not wire_maker.IsDone():
        raise RuntimeError("Wire 构建失败")

    wire = wire_maker.Wire()

    # ===== 导出 IGES =====
    writer = IGESControl_Writer()
    Interface_Static.SetCVal("write.iges.unit", "MM")
    writer.AddShape(wire)
    out_path = "../test_results/" + filename
    writer.Write(out_path)

    print("✅ 已生成参数化 IGES：", filename)
    return wire

def make_B4_L3_ERES(
        y0,
        # A 与 C 
        x1, x2,
        # B TODO 支持斜线
        z1,
        # D
        z2,   
        # 可变参数
        d1 = 310.0, d2 = 320.0, d3 = 320.0,
        e1 = 210.0, e2 = 210.0,
        r1 = 410.0, r2 = 420.0, r3 = 430.0,
        gap1 = 35.0,
        angle1 = 30,
        filename="B4_L3_ERES.igs"
        ):

    # 固定参数
    h1 = 15
    h2 = 15

    wire_maker = BRepBuilderAPI_MakeWire()

    # ===== D左趾端 与 AD圆弧 =====
    DLToe_start = gp_Pnt(x1 + d1 + e1, y0, z2)
    DLToe_end = gp_Pnt(x1 + d1 + e1, y0, z2 + h1)

    tmp_rad1 = math.asin((r1 - e1) / r1)      # 弧度
    delta_z1 = r1 * math.cos(tmp_rad1)
    ADarc_center = gp_Pnt(x1 + d1 + r1, y0, z2 + h1 + delta_z1)
    ADarc_end = gp_Pnt(x1 + d1, y0, z2 + h1 +delta_z1)

    wire_maker.Add(BRepBuilderAPI_MakeEdge(DLToe_start, DLToe_end).Edge())
    wire_maker.Add(make_clockwise_arc_xz(ADarc_center, DLToe_end, ADarc_end))

    # ===== 贴A线 =====
    LineEnd_closeTo_A = gp_Pnt(x1 + d1, y0, z1 - d2 - r2)
    wire_maker.Add(BRepBuilderAPI_MakeEdge(ADarc_end, LineEnd_closeTo_A).Edge())

    # ===== AB弧 =====
    ABarc_center = gp_Pnt(x1 + d1 + r2, y0, z1 - d2 - r2)
    ABarc_end = gp_Pnt(x1 + d1 + r2, y0, z1 - d2)
    wire_maker.Add(make_clockwise_arc_xz(ABarc_center, LineEnd_closeTo_A, ABarc_end))
 
    # ===== 贴B线 =====
    LineEnd_closeTo_B = gp_Pnt(x2 - d3 - r3, y0, z1 - d2)
    wire_maker.Add(BRepBuilderAPI_MakeEdge(ABarc_end, LineEnd_closeTo_B).Edge())

    # ===== BC弧 =====
    BCarc_center = gp_Pnt(x2 - d3 - r3, y0, z1 - d2 - r3)
    BCarc_end = gp_Pnt(x2 - d3 , y0, z1 - d2 - r3)
    wire_maker.Add(make_clockwise_arc_xz(BCarc_center, LineEnd_closeTo_B, BCarc_end))
    
    # ===== C趾端 与 斜线 与 贴C线 =====
    CToe_start = gp_Pnt(x2 - h2, y0, z2 + gap1)
    CToe_end = gp_Pnt(x2, y0, z2 + gap1)

    LineEnd_closeTo_C = gp_Pnt(x2 - d3, y0, z2 + gap1 + (d3 - h2) / math.tan(math.radians(angle1)))
    
    wire_maker.Add(BRepBuilderAPI_MakeEdge(BCarc_end, LineEnd_closeTo_C).Edge())
    wire_maker.Add(BRepBuilderAPI_MakeEdge(LineEnd_closeTo_C, CToe_start).Edge())
    wire_maker.Add(BRepBuilderAPI_MakeEdge(CToe_start, CToe_end).Edge())


    if not wire_maker.IsDone():
        raise RuntimeError("Wire 构建失败")

    wire = wire_maker.Wire()

    # ===== 导出 IGES =====
    writer = IGESControl_Writer()
    Interface_Static.SetCVal("write.iges.unit", "MM")
    writer.AddShape(wire)
    out_path = filename
    writer.Write(out_path)

    print("✅ 已生成参数化 IGES：", filename)
    return wire

def make_B4_L3_ESES(
        y0,
        # A 与 C 
        x1, x2,
        # B TODO 支持斜线
        z1,
        # D
        z2,   
        # 可变参数
        d1 = 310.0, d2 = 0.0, d3 = 320.0,
        e1 = 210.0, e2 = 210.0,
        r1 = 410.0, r2 = 420.0,
        gap1 = 35.0, gap2 = 35.0,
        angle1 = 30, angle2 = 30,
        filename="B4_L3_ESES.igs"
        ):

    # 固定参数
    h1 = 15
    h2 = 15

    wire_maker = BRepBuilderAPI_MakeWire()

    # ===== A趾端 与 斜线 与 贴A线 =====
    AToe_end = gp_Pnt(x1 + h1, y0, z2 + gap1)
    AToe_start = gp_Pnt(x1, y0, z2 + gap1)

    LineStart_closeTo_A = gp_Pnt(x1 + d1, y0, z2 + gap1 + (d1 - h1) / math.tan(math.radians(angle1)))
    LineEnd_closeTo_A = gp_Pnt(x1 + d1, y0, z1 - d2 - r2)


    wire_maker.Add(BRepBuilderAPI_MakeEdge(AToe_start, AToe_end).Edge())
    wire_maker.Add(BRepBuilderAPI_MakeEdge(AToe_end, LineStart_closeTo_A).Edge())
    wire_maker.Add(BRepBuilderAPI_MakeEdge(LineStart_closeTo_A, LineEnd_closeTo_A).Edge())


    # ===== AB弧 =====
    ABarc_center = gp_Pnt(x1 + d1 + r2, y0, z1 - d2 - r2)
    ABarc_end = gp_Pnt(x1 + d1 + r2, y0, z1 - d2)
    wire_maker.Add(make_clockwise_arc_xz(ABarc_center, LineEnd_closeTo_A, ABarc_end))
 
    # ===== 贴B线 =====
    LineEnd_closeTo_B = gp_Pnt(x2 - d3 - r2, y0, z1 - d2)
    wire_maker.Add(BRepBuilderAPI_MakeEdge(ABarc_end, LineEnd_closeTo_B).Edge())

    # ===== BC弧 =====
    BCarc_center = gp_Pnt(x2 - d3 - r2, y0, z1 - d2 - r2)
    BCarc_end = gp_Pnt(x2 - d3 , y0, z1 - d2 - r2)
    wire_maker.Add(make_clockwise_arc_xz(BCarc_center, LineEnd_closeTo_B, BCarc_end))
    
    # ===== C趾端 与 斜线 与 贴C线 =====
    CToe_start = gp_Pnt(x2 - h2, y0, z2 + gap2)
    CToe_end = gp_Pnt(x2, y0, z2 + gap2)

    LineEnd_closeTo_C = gp_Pnt(x2 - d3, y0, z2 + gap2 + (d3 - h2) / math.tan(math.radians(angle2)))
    
    wire_maker.Add(BRepBuilderAPI_MakeEdge(BCarc_end, LineEnd_closeTo_C).Edge())
    wire_maker.Add(BRepBuilderAPI_MakeEdge(LineEnd_closeTo_C, CToe_start).Edge())
    wire_maker.Add(BRepBuilderAPI_MakeEdge(CToe_start, CToe_end).Edge())


    if not wire_maker.IsDone():
        raise RuntimeError("Wire 构建失败")

    wire = wire_maker.Wire()

    # ===== 导出 IGES =====
    writer = IGESControl_Writer()
    Interface_Static.SetCVal("write.iges.unit", "MM")
    writer.AddShape(wire)
    out_path = filename
    writer.Write(out_path)

    print("✅ 已生成参数化 IGES：", filename)
    return wire



if __name__ == "__main__":
    make_B4_L3_ERER(
        y0=0,
        x1=0,
        x2=4000,
        z1=3000,
        z2=0,   
        filename=r"C:\Users\jsqdc\Desktop\S0\S0\test_results\B4_L3_ERER.igs"
    )

    make_B4_L3_ERES(
        y0=0,
        x1=0,
        x2=4000,
        z1=3000,
        z2=0,   
        filename=r"C:\Users\jsqdc\Desktop\S0\S0\test_results\B4_L3_ERES.igs"
    )


    make_B4_L3_ESES(
        y0=0,
        x1=0,
        x2=4000,
        z1=3000,
        z2=0,   
        filename=r"C:\Users\jsqdc\Desktop\S0\S0\test_results\B4_L3_ESES.igs"
    )
