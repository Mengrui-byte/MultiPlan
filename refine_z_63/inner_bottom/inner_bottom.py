# 完整示例：点重建距离计算
from OCC.Core.IGESControl import IGESControl_Reader
from OCC.Core.gp import gp_Pln, gp_Pnt, gp_Dir
from OCC.Core.BRepAlgoAPI import BRepAlgoAPI_Section
from OCC.Core.BRepBuilderAPI import BRepBuilderAPI_MakeVertex
from OCC.Core.BRepExtrema import BRepExtrema_DistShapeShape
from OCC.Core.TopExp import TopExp_Explorer
from OCC.Core.TopAbs import TopAbs_EDGE
import os
from OCC.Core.BRepTools import breptools_UVBounds
from OCC.Core.TopAbs import TopAbs_VERTEX
from OCC.Core.TopExp import TopExp_Explorer
from OCC.Core.BRep import BRep_Tool
from OCC.Core.gp import gp_Pnt

def get_edge_points(edge):
    curve, first, last = BRep_Tool.Curve(edge)
    p1 = curve.Value(first)
    p2 = curve.Value(last)
    return p1, p2

def max_y_at_z(edges, z0, tol=1e-6):
    """
    计算截线在 z=z0 处的大致 y 值
    """
    max_y = None
    for e in edges:
        p1, p2 = get_edge_points(e)
        if max(p1.Z(),p2.Z())>z0 and min(p1.Z(),p2.Z())<=z0:
            print(p1.X(),p1.Y(),p1.Z())
            print(p2.X(),p2.Y(),p2.Z())
            max_y = max(abs(p1.Y()),abs(p2.Y()))
            print(max_y)
            print("################################")
    if max_y==None:
        print("!!!!!!!!!!!!!")
        import time
        time.sleep(1000)
    return max_y

def load_iges(file_path):
    """读取 IGES 文件"""
    reader = IGESControl_Reader()
    status = reader.ReadFile(file_path)
    if status != 1:
        raise RuntimeError(f"IGES read failed, status={status}")
    reader.TransferRoots()
    return reader.OneShape()

def count_edges(shape):
    """计算形状中边的数量"""
    exp = TopExp_Explorer(shape, TopAbs_EDGE)
    n = 0
    while exp.More():
        n += 1
        exp.Next()
    return n

def build_section(shape, x):
    """构建 x=const 截面"""
    plane = gp_Pln(gp_Pnt(x, 0, 0), gp_Dir(1, 0, 0))
    # section = BRepAlgoAPI_Section(shape, plane)
    # section.Approximation(False)
    # section.Build()
    # if not section.IsDone():
    #     return None
    # section_shape = section.Shape()
    # if count_edges(section_shape) == 0:
    #     return None
    # return section_shape
    section = BRepAlgoAPI_Section(shape, plane, False)
    section.ComputePCurveOn1(True)
    section.Approximation(False)
    section.Build()
    if not section.IsDone():
        raise RuntimeError("BRepAlgoAPI_Section failed.")
    return section.Shape()

def point_to_section_distance(x, y, z, section_shape):
    """计算点到截线的最小距离"""
    if section_shape is None:
        return float('inf')
    vertex = BRepBuilderAPI_MakeVertex(gp_Pnt(x, y, z)).Vertex()
    dist_tool = BRepExtrema_DistShapeShape(vertex, section_shape)
    dist_tool.Perform()
    if not dist_tool.IsDone():
        return float('inf')
    return dist_tool.Value()

def find_points(shape, x_list, y_list, z0, min_distance=1.0):
    """主函数：寻找满足条件的点"""
    point_list = []
    y_candidates = sorted(y_list, reverse=True)  # 从大到小
    for x in x_list:
        section_shape = build_section(shape, x)
        edges = []
        exp = TopExp_Explorer(section_shape, TopAbs_EDGE)
        while exp.More():
            edges.append(exp.Current())
            exp.Next()
        if not edges:
            print(f"Warning: no edges at X={x}")
            print(section_shape is None)
            continue
        # from OCC.Core.IGESControl import IGESControl_Writer
        # from OCC.Core.Interface import Interface_Static
        # writer = IGESControl_Writer()
        # Interface_Static.SetCVal("write.iges.unit", "MM")
        # for e in edges:
        #     writer.AddShape(e)

        # writer.Write("debug.igs")
        # import time 
        # time.sleep(1000)
        if section_shape is None:
            print(f"x={x}: 没有截线")
            continue
        found = False
        # 获取该 x 截线在 z0 处的最大 y
        y_max_allowed = max_y_at_z(edges, z0)
        # print(y_max_allowed, x)
        if y_max_allowed is None:
            print(f"x={x}: 截线在 z={z0} 处没有点")
            continue
        for y in y_candidates:
            if y > y_max_allowed:
                continue
            d = point_to_section_distance(x, y, z0, section_shape)
            if d >= min_distance:
                point_list.append((x, y, z0))
                found = True
                break
        # if not found:
        #     print(f"x={x}: 未找到满足条件的点")
    return point_list

if __name__ == "__main__":
    # 示例输入
    igs_file = "shape_2.igs"  # 替换为实际路径
    if not os.path.exists(igs_file):
        raise FileNotFoundError(f"{igs_file} not found!")

    z0 = 2300.0
    x_list = [77700, 81900, 86100.0, 90300.0, 96450.0, 100650.0, 104850.0, 111000.0, 115200.0, 119400.0, 125550.0, 129750.0, 133950.0, 140100.0, 144300.0, 148500.0,
    154650.0, 158850.0, 163050.0, 169200.0, 173400.0, 179550.0, 183750.0, 187950.0, 194100.0, 198300.0, 202500.0, 208650.0, 212850.0, 217050.0, 223600.0, 227800.0, 232000.0, 238300.0, 241060.0, 244740.0, 249450.0, 252706.0, 255962.0, 259006.0, 264000.0, 267256.0, 270512.0, 273556.0, 278550.0, 281806.0, 285062.0, 288106.0, 293100.0, 296356.0, 299612.0, 302656.0, 305700.0, 307650.0, 310906.0, 314162.0, 317206.0, 320250.0, 322200.0, 325456.0, 328712.0, 331756.0, 334800.0]          # 示例 x 列表
    y_list = [2730.0,5250.0,7770.0,10290.0,12810.0,15330.0,17850.0,20370.0]      # 示例 y 列表

    # 加载模型
    shape = load_iges(igs_file)

    # 搜索点
    points = find_points(shape, x_list, y_list, z0, min_distance=930.0)
    print("满足条件的点：")
    for pt in points:
        print(pt)

# if __name__ == "__main__":
#     z0 = 2300.0
#     x_list = [77700, 81900, 86100.0, 90300.0, 96450.0, 100650.0, 104850.0, 111000.0, 115200.0, 119400.0, 125550.0, 129750.0, 133950.0, 140100.0, 144300.0, 148500.0,
#     154650.0, 158850.0, 163050.0, 169200.0, 173400.0, 179550.0, 183750.0, 187950.0, 194100.0, 198300.0, 202500.0, 208650.0, 212850.0, 217050.0, 223600.0, 227800.0, 232000.0, 238300.0, 241060.0, 244740.0, 249450.0, 252706.0, 255962.0, 259006.0, 264000.0, 267256.0, 270512.0, 273556.0, 278550.0, 281806.0, 285062.0, 288106.0, 293100.0, 296356.0, 299612.0, 302656.0, 305700.0, 307650.0, 310906.0, 314162.0, 317206.0, 320250.0, 322200.0, 325456.0, 328712.0, 331756.0, 334800.0]
#     y_list = [2730.0,5250.0,7770.0,10290.0,12810.0,15330.0,17850.0,20370.0]

#     input_iges = "shape_2.igs"

#     points = find_points(z0, x_list, y_list, input_iges)
#     print(points)