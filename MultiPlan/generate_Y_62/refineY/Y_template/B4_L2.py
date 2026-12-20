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

def make_B4_L2_ERES(
        y0,
        # A 与 C 
        x1, x2,
        # B 与 D
        z1, z2,   
        # 可变参数
        d1 = 50.0,
        d2 = 150.0,
        r1 = 1000.0,
        r2 = 400.0,
        e1 = 600.0,
        angle1 = 30.0,
        gap1 = 35.0,
        filename="B4_L2_ERES.igs"
        ):

    # 固定参数
    h1 = 15
    h2 = 15

    wire_maker = BRepBuilderAPI_MakeWire()

    # ===== A趾端 =====
    AToe_start = gp_Pnt(x1, y0, z1 - e1)
    AToe_end = gp_Pnt(x1 + h1, y0, z1 - e1)
    wire_maker.Add(BRepBuilderAPI_MakeEdge(AToe_start, AToe_end).Edge())


    # ===== AB弧 =====
    tmp_rad1 = math.asin((r1 + d1 - e1) / r1)      # 弧度
    delta_x1 = r1 * math.cos(tmp_rad1)
    print(delta_x1)
    ABarc_center = gp_Pnt(x1 + h1 + delta_x1, y0, z1 - d1 - r1)
    ABarc_end = gp_Pnt(x1 + h1 + delta_x1, y0, z1 - d1)
    wire_maker.Add(make_clockwise_arc_xz(ABarc_center, AToe_end, ABarc_end))
    
    # ===== 贴B线 =====
    LineEnd_closeTo_B = gp_Pnt(x2 - d2 - r2, y0, z1 - d1)
    wire_maker.Add(BRepBuilderAPI_MakeEdge(ABarc_end, LineEnd_closeTo_B).Edge())

    # ===== BC弧 =====
    BCarc_center = gp_Pnt(x2 - d2 - r2, y0, z1 - d1 - r2)
    BCarc_end = gp_Pnt(x2 - d2, y0, z1 - d1 - r2)
    wire_maker.Add(make_clockwise_arc_xz(BCarc_center, LineEnd_closeTo_B, BCarc_end))
    
    # ===== 贴C线、 斜线与C趾端 =====
    CToe_start = gp_Pnt(x2 - h2, y0, z2 + gap1)
    CToe_end = gp_Pnt(x2, y0, z2 + gap1)

    LineEnd_closeTo_C = gp_Pnt(x2 - d2, y0, z2 + gap1 + (d2 - h2) / math.tan(math.radians(angle1)))
    wire_maker.Add(BRepBuilderAPI_MakeEdge(BCarc_end, LineEnd_closeTo_C).Edge())
    wire_maker.Add(BRepBuilderAPI_MakeEdge(LineEnd_closeTo_C, CToe_start).Edge())
    wire_maker.Add(BRepBuilderAPI_MakeEdge(CToe_start, CToe_end).Edge())

    edges = []
    # 添加直线和弧
    edges.append(BRepBuilderAPI_MakeEdge(AToe_start, AToe_end).Edge())
    edges.append(make_clockwise_arc_xz(ABarc_center, AToe_end, ABarc_end))
    edges.append(BRepBuilderAPI_MakeEdge(ABarc_end, LineEnd_closeTo_B).Edge())  
    edges.append(make_clockwise_arc_xz(BCarc_center, LineEnd_closeTo_B, BCarc_end))
    edges.append(BRepBuilderAPI_MakeEdge(BCarc_end, LineEnd_closeTo_C).Edge())
    edges.append(BRepBuilderAPI_MakeEdge(LineEnd_closeTo_C, CToe_start).Edge())
    edges.append(BRepBuilderAPI_MakeEdge(CToe_start, CToe_end).Edge())

    # 输出 IGES，不连 Wire
    export_edges_to_iges(edges, "../test_results/B4_L2_ERES_edges.igs")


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

def make_B4_L2_ESES(
        y0,
        # A 与 C 
        x1, x2,
        # B 与 D
        z1, z2,   
        # 可变参数
        d1 = 150.0,
        d2 = 150.0,
        r1 = 400.0,
        gap1 = 35.0,
        gap2 = 35.0,
        angle1 = 30.0,
        angle2 = 30.0,
        filename="B4_L2_ESES.igs"
        ):

    # 固定参数
    h1 = 15
    h2 = 15

    wire_maker = BRepBuilderAPI_MakeWire()

 
    # ===== B趾端、斜线与贴B线 =====
    BToe_start = gp_Pnt(x1 + gap1, y0, z1)
    BToe_end = gp_Pnt(x1 + gap1, y0, z1 - h1)

    LineStart_closeTo_B = gp_Pnt(x1 + gap1 + (d1 - h1) / math.tan(math.radians(angle1)), y0, z1 - d1)
    LineEnd_closeTo_B = gp_Pnt(x2 - d2 - r1, y0, z1 - d1)
    wire_maker.Add(BRepBuilderAPI_MakeEdge(BToe_start, BToe_end).Edge())
    wire_maker.Add(BRepBuilderAPI_MakeEdge(BToe_end, LineStart_closeTo_B).Edge())
    wire_maker.Add(BRepBuilderAPI_MakeEdge(LineStart_closeTo_B, LineEnd_closeTo_B).Edge())

    # ===== BC弧 =====
    BCarc_center = gp_Pnt(x2 - d2 - r1, y0, z1 - d1 - r1)
    BCarc_end = gp_Pnt(x2 - d2, y0, z1 - d1 - r1)
    wire_maker.Add(make_clockwise_arc_xz(BCarc_center, LineEnd_closeTo_B, BCarc_end))
    
    # ===== 贴C线、 斜线与C趾端 =====
    CToe_start = gp_Pnt(x2 - h2, y0, z2 + gap1)
    CToe_end = gp_Pnt(x2, y0, z2 + gap1)

    LineEnd_closeTo_C = gp_Pnt(x2 - d2, y0, z2 + gap1 + (d2 - h2) / math.tan(math.radians(angle1)))
    wire_maker.Add(BRepBuilderAPI_MakeEdge(BCarc_end, LineEnd_closeTo_C).Edge())
    wire_maker.Add(BRepBuilderAPI_MakeEdge(LineEnd_closeTo_C, CToe_start).Edge())
    wire_maker.Add(BRepBuilderAPI_MakeEdge(CToe_start, CToe_end).Edge())

    edges = []
    # 添加直线和弧
    edges.append(BRepBuilderAPI_MakeEdge(BToe_start, BToe_end).Edge())
    edges.append(BRepBuilderAPI_MakeEdge(BToe_end, LineStart_closeTo_B).Edge())
    edges.append(BRepBuilderAPI_MakeEdge(LineStart_closeTo_B, LineEnd_closeTo_B).Edge())
    edges.append(make_clockwise_arc_xz(BCarc_center, LineEnd_closeTo_B, BCarc_end))
    edges.append(BRepBuilderAPI_MakeEdge(BCarc_end, LineEnd_closeTo_C).Edge())
    edges.append(BRepBuilderAPI_MakeEdge(LineEnd_closeTo_C, CToe_start).Edge())
    edges.append(BRepBuilderAPI_MakeEdge(CToe_start, CToe_end).Edge())

    # 输出 IGES，不连 Wire
    export_edges_to_iges(edges, "../test_results/B4_L2_ESES_edges.igs")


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


if __name__ == "__main__":
    make_B4_L2_ERES(
        y0=0,
        x1=0,
        x2=4000,
        z1=3000,
        z2=0,   
        filename="B4_L2_ERES.igs"
    )

    make_B4_L2_ESES(
        y0=0,
        x1=0,
        x2=4000,
        z1=3000,
        z2=0,   
        filename="B4_L2_ESES.igs"
    )