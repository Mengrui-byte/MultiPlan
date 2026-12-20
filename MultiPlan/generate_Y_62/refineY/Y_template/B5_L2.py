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
import math
from OCC.Core.gp import gp_Pnt

def line_to_point_dir(line):
    """
    统一把线转换为 (点, 单位方向向量)
    line: dict, 类型:
      {"type":"hv", "dir":"h"|"v", "point":gp_Pnt}
      {"type":"2pt", "p1":gp_Pnt, "p2":gp_Pnt}
      {"type":"pt_angle", "point":gp_Pnt, "angle":float(deg)}
    返回: (gp_Pnt, (dx,dz))
    """
    if line["type"] == "hv":
        p0 = line["point"]
        if line["dir"] == "h":
            return p0, (1.0,0.0)
        else:
            return p0, (0.0,1.0)
    elif line["type"] == "2pt":
        p0, p1 = line["p1"], line["p2"]
        dx = p1.X() - p0.X()
        dz = p1.Z() - p0.Z()
        l = math.hypot(dx,dz)
        return p0, (dx/l, dz/l)
    elif line["type"] == "pt_angle":
        p0 = line["point"]
        rad = math.radians(line["angle"])
        # angle 与竖直夹角，顺时针为正
        return p0, (math.sin(rad), math.cos(rad))
    else:
        raise ValueError("Unknown line type")


def tangent_circle_2lines_general(line1, line2, R):
    """
    输入两条线 (任意形式)，半径R
    返回候选圆心 + 两个切点列表
    所有点都是三维 gp_Pnt，圆只在 XZ 平面计算，Y 保持原值
    """
    p1, d1 = line_to_point_dir(line1)
    p2, d2 = line_to_point_dir(line2)

    # 单位向量
    def normalize(v):
        dx,dz = v
        l = math.hypot(dx,dz)
        return dx/l, dz/l
    d1 = normalize(d1)
    d2 = normalize(d2)

    # 法向量 (XZ 平面)
    n1 = -d1[1], d1[0]
    n2 = -d2[1], d2[0]

    candidates = []
    for s1 in [1,-1]:
        for s2 in [1,-1]:
            # 求平移线交点 (XZ 平面)
            a = [[d1[0], -d2[0]], [d1[1], -d2[1]]]
            b = [p2.X() + s2*R*n2[0] - (p1.X() + s1*R*n1[0]),
                 p2.Z() + s2*R*n2[1] - (p1.Z() + s1*R*n1[1])]
            det = a[0][0]*a[1][1] - a[0][1]*a[1][0]
            if abs(det) < 1e-8:
                continue
            t = (b[0]*a[1][1] - b[1]*a[0][1])/det

            # 圆心 (XZ 平面计算，Y 保持原点 Y)
            cx = p1.X() + t*d1[0] + s1*R*n1[0]
            cz = p1.Z() + t*d1[1] + s1*R*n1[1]
            center = gp_Pnt(cx, p1.Y(), cz)

            # 切点1: 投影到直线
            t1 = d1[0]*(cx - p1.X()) + d1[1]*(cz - p1.Z())
            tangent1 = gp_Pnt(p1.X() + t1*d1[0], p1.Y(), p1.Z() + t1*d1[1])

            # 切点2: 投影到直线
            t2 = d2[0]*(cx - p2.X()) + d2[1]*(cz - p2.Z())
            tangent2 = gp_Pnt(p2.X() + t2*d2[0], p2.Y(), p2.Z() + t2*d2[1])

            candidates.append((center, tangent1, tangent2))

    return candidates


def make_B5_L2_EREK1(
        y0,
        # B 与 D 
        x1, x2,
        # C  A  E
        z1, z2, z3,  
        # 可变参数
        d1 = 1930.0, d2 = 400.0, 
        e1 = 200.0,
        angle1 = 15.0,
        gap1 = 35.0,
        r1 = 400.0, r2 = 400.0, r3 = 400.0,
        filename="B5_L2_EREK1.igs"
        ):


    # 固定参数
    h1 = 15
    h2 = 15

    wire_maker = BRepBuilderAPI_MakeWire()

    # ===== B趾端 =====
    BToe_start = gp_Pnt(x1, y0, z2 + gap1)
    BToe_end = gp_Pnt(x1 + h1, y0, z2 + gap1)
    wire_maker.Add(BRepBuilderAPI_MakeEdge(BToe_start, BToe_end).Edge())


    # ===== 斜线 与 BC圆弧 贴C线 =====
    LineEnd_closeTo_C = gp_Pnt(x2 - d2 - r2, y0, z1 - d1)

    tmp_line1 = {"type":"pt_angle",
                 "point":BToe_end,
                 "angle":angle1}
    tmp_line2 = {"type":"hv",
                 "dir":"h",
                 "point":LineEnd_closeTo_C}
    
    candidates = tangent_circle_2lines_general(
        tmp_line1, tmp_line2, r1)

    for center, tangent1, tangent2 in candidates:
        print(center.X(), center.Z())
        if center.X() > tangent1.X() and center.Z() < tangent2.Z():
            # 找到合适的圆心
            BCarc_center = center
            BCarc_start = tangent1
            BCarc_end = tangent2
            wire_maker.Add(BRepBuilderAPI_MakeEdge(BToe_end, BCarc_start).Edge())
            wire_maker.Add(make_clockwise_arc_xz(BCarc_center, BCarc_start, BCarc_end))
            wire_maker.Add(BRepBuilderAPI_MakeEdge(BCarc_end, LineEnd_closeTo_C).Edge())

    # ===== CD弧 =====
    CDarc_center = gp_Pnt(x2 - d2 - r2, y0, z1 - d1 - r2)
    CDarc_end = gp_Pnt(x2 - d2, y0, z1 - d1 - r2)
    wire_maker.Add(make_clockwise_arc_xz(CDarc_center, LineEnd_closeTo_C, CDarc_end))
    
    # ===== 贴D线、 DE圆弧与E趾端 =====
    EToe_start = gp_Pnt(x2 - d2 - e1, y0, z3 + h2)
    EToe_end = gp_Pnt(x2 - d2 - e1, y0, z3)

    tmp_rad1 = math.asin((r3 - e1) / r3)      # 弧度
    delta_z1 = r3 * math.cos(tmp_rad1)
    DEarc_center = gp_Pnt(x2 - d2 - r3, y0, z3 + h2 + delta_z1)
    DEarc_start = gp_Pnt(x2 - d2, y0, z3 + h2 + delta_z1)
    
    wire_maker.Add(BRepBuilderAPI_MakeEdge(CDarc_end, DEarc_start).Edge())
    wire_maker.Add(make_clockwise_arc_xz(DEarc_center, DEarc_start, EToe_start))
    wire_maker.Add(BRepBuilderAPI_MakeEdge(EToe_start, EToe_end).Edge())

    if not wire_maker.IsDone():
        raise RuntimeError("Wire 构建失败")

    wire = wire_maker.Wire()

    # ===== 导出 IGES =====
    writer = IGESControl_Writer()
    Interface_Static.SetCVal("write.iges.unit", "MM")
    writer.AddShape(wire)
    writer.Write(filename)

    print("✅ 已生成参数化 IGES：", filename)
    return wire

def make_B5_L4_ESES(
        y0,
        # A 与 C 
        x1, x2,
        # B E D
        z1, z2, z3, 
        # 可变参数
        d1 = 50.0, d2 = 50.0, d3 = 150.0,
        r1 = 900.0, r2 = 800.0, r3 = 700.0,
        l1 = 900.0, l2 = 1200.0,
        gap1 = 35.0, gap2 = 35.0,
        angle1 = 30, angle2 = 30,
        filename="B5_L4_ESES.igs"
        ):

    # 固定参数
    h1 = 15
    h2 = 15

    wire_maker = BRepBuilderAPI_MakeWire()

    d2 = z1 - z2

    # ===== A趾端 与 斜线 与 贴A线 =====
    AToe_start = gp_Pnt(x1 + h1, y0, z3 + gap1)
    AToe_end = gp_Pnt(x1, y0, z3 + gap1)

    LineStart_closeTo_A = gp_Pnt(x1 + d1, y0, z3 + gap1 + (d1 - h1) / math.tan(math.radians(angle1)))
    LineEnd_closeTo_A = gp_Pnt(x1 + d1, y0, z1 - d2 - r2)


    wire_maker.Add(BRepBuilderAPI_MakeEdge(AToe_start, AToe_end).Edge())
    wire_maker.Add(BRepBuilderAPI_MakeEdge(AToe_end, LineStart_closeTo_A).Edge())
    wire_maker.Add(BRepBuilderAPI_MakeEdge(LineStart_closeTo_A, LineEnd_closeTo_A).Edge())


    # ===== AB弧 =====
    ABarc_center = gp_Pnt(x1 + d1 + r2, y0, z1 - d2 - r2)
    ABarc_end = gp_Pnt(x1 + d1 + r2, y0, z1 - d2)
    wire_maker.Add(make_clockwise_arc_xz(ABarc_center, LineEnd_closeTo_A, ABarc_end))
 

    # ===== 贴B线 + BC双弧 + 斜线 ===== TODO l1, l2参数是否需要人工给，可从粗平面 + 多余的d 算出否
    tmp_line1 = {"type":"hv",
                 "dir":"h",
                 "point":ABarc_end}
    tmp_line2 = {"type":"2pt",
                 "p1":gp_Pnt(x2 - l1, y0, z1),
                 "p2":gp_Pnt(x2, y0, z1 - l2)}
    
    candidates = tangent_circle_2lines_general(
        tmp_line1, tmp_line2, r2)

    for center, tangent1, tangent2 in candidates:
        print(center.X(), center.Z())
        if center.X() < tangent2.X() and center.Z() < tangent1.Z():
            # 找到合适的圆心
            BCarc1_center = center
            BCarc1_start = tangent1
            BCarc1_end = tangent2

    tmp_line1 = {"type":"2pt",
                 "p1":gp_Pnt(x2 - l1, y0, z1),
                 "p2":gp_Pnt(x2, y0, z1 - l2)}
    tmp_line2 = {"type":"hv",
                 "dir":"v",
                 "point":gp_Pnt(x2 - d3, y0, 0)}
    
    candidates = tangent_circle_2lines_general(
        tmp_line1, tmp_line2, r3)

    for center, tangent1, tangent2 in candidates:
        print(center.X(), center.Z())
        if center.X() < tangent2.X() and center.Z() < tangent1.Z():
            # 找到合适的圆心
            BCarc2_center = center
            BCarc2_start = tangent1
            BCarc2_end = tangent2

    wire_maker.Add(BRepBuilderAPI_MakeEdge(ABarc_end, BCarc1_start).Edge())
    wire_maker.Add(make_clockwise_arc_xz(BCarc1_center, BCarc1_start, BCarc1_end))
    wire_maker.Add(BRepBuilderAPI_MakeEdge(BCarc1_end, BCarc2_start).Edge())
    wire_maker.Add(make_clockwise_arc_xz(BCarc2_center, BCarc2_start, BCarc2_end))


    
    # ===== C趾端 与 斜线 与 贴C线 =====
    CToe_start = gp_Pnt(x2 - h2, y0, z3 + gap2)
    CToe_end = gp_Pnt(x2, y0, z3 + gap2)

    LineEnd_closeTo_C = gp_Pnt(x2 - d3, y0, z3 + gap2 + (d3 - h2) / math.tan(math.radians(angle2)))
    
    wire_maker.Add(BRepBuilderAPI_MakeEdge(BCarc2_end, LineEnd_closeTo_C).Edge())
    wire_maker.Add(BRepBuilderAPI_MakeEdge(LineEnd_closeTo_C, CToe_start).Edge())
    wire_maker.Add(BRepBuilderAPI_MakeEdge(CToe_start, CToe_end).Edge())


    if not wire_maker.IsDone():
        raise RuntimeError("Wire 构建失败")

    wire = wire_maker.Wire()

    # ===== 导出 IGES =====
    writer = IGESControl_Writer()
    Interface_Static.SetCVal("write.iges.unit", "MM")
    writer.AddShape(wire)
    writer.Write(filename)

    print("✅ 已生成参数化 IGES：", filename)
    return wire

if __name__ == "__main__":
    make_B5_L2_EREK1(
        y0=0,
        x1=0,
        x2=4000,
        z1=6000,
        z2=2000,
        z3=0,   
        filename=r"C:\Users\jsqdc\Desktop\S0\S0\test_results"
    )


    make_B5_L4_ESES(
        y0=0,
        x1=0,
        x2=4000,
        z1=4000,
        z2=3900,
        z3=0,   
        filename="B5_L4_ESES.igs"
    )

