from OCC.Core.gp import gp_Pnt
from OCC.Core.Interface import Interface_Static
from OCC.Core.BRepBuilderAPI import BRepBuilderAPI_MakeEdge, BRepBuilderAPI_MakeWire, BRepBuilderAPI_MakeFace
from OCC.Core.BRep import BRep_Builder
from OCC.Core.TopoDS import TopoDS_Compound
from OCC.Core.IGESControl import IGESControl_Writer
import pandas as pd
import os

def read_parameters_from_excel(filename, sheet_name=0):

    df = pd.read_excel(filename, sheet_name=sheet_name)

    if '名称' not in df.columns or '数值(mm)' not in df.columns:
        raise ValueError("Excel 文件必须包含 '名称' 和 '数值' 列")

    params = {}
    for _, row in df.iterrows():
        key = str(row['名称']).strip()
        value = row['数值(mm)']

        if isinstance(value, str):
            value = value.strip()
        try:
            if '.' in str(value):
                value = float(value)
            else:
                value = int(value)
        except:
            pass 
        params[key] = value

    return params

def interpolate_point(p1, p2, y_cut):
    "插值出 y=y_cut 的点"
    t = (y_cut - p1.Y()) / (p2.Y() - p1.Y())
    x = p1.X() + t * (p2.X() - p1.X())
    y = p1.Y() + t * (p2.Y() - p1.Y())  # == y_cut
    z = p1.Z() + t * (p2.Z() - p1.Z())
    return gp_Pnt(x, y, z)

def same_point(p1, p2, tol=1e-6):

    return (abs(p1.X() - p2.X()) < tol and 
            abs(p1.Y() - p2.Y()) < tol and 
            abs(p1.Z() - p2.Z()) < tol)

def clip_polygon_by_y(points, y_cut, tolerance=1e-6):
   
    n = len(points)
    clipped_points = []
    intersections = []

    for i in range(n):
        p1 = points[i]
        p2 = points[(i + 1) % n]

        y1, y2 = p1.Y(), p2.Y()
        above1 = y1 > y_cut or abs(y1 - y_cut) < tolerance
        above2 = y2 > y_cut or abs(y2 - y_cut) < tolerance
        on_line = abs(y1 - y_cut) < tolerance and abs(y2 - y_cut) < tolerance

        if on_line:
            if not clipped_points or not same_point(clipped_points[-1], p1, tolerance):
                clipped_points.append(p1)
            continue

        if above1:
            if not clipped_points or not same_point(clipped_points[-1], p1, tolerance):
                clipped_points.append(p1)

        crosses = (y1 > y_cut) != (y2 > y_cut)
        if crosses and abs(y2 - y1) > tolerance:
            ipt = interpolate_point(p1, p2, y_cut)
            # 去重：避免重复添加交点
            if not intersections or not same_point(ipt, intersections[-1], tolerance):
                intersections.append(ipt)
            if not clipped_points or not same_point(clipped_points[-1], ipt, tolerance):
                clipped_points.append(ipt)

    # 去重最终点列
    final_points = []
    for p in clipped_points:
        if not final_points or not same_point(p, final_points[-1], tolerance):
            final_points.append(p)

    # 检查是否至少有 3 个点（可构面）
    if len(final_points) < 3:
        return []

    # 闭合：首尾相连
    if not same_point(final_points[0], final_points[-1], tolerance):
        final_points.append(final_points[0])

    return final_points, intersections


def points_to_clipped(pnts, y_cut):
    
    if len(pnts) != 4:
        raise ValueError("必须提供 exactly 4 个点")

    # 裁剪多边形
    new_points, z_clip = clip_polygon_by_y(pnts, y_cut)

    if len(new_points) < 4: 
        print(f"⚠️ 裁剪后点太少（{len(new_points)}），无法构面")
        return None

    return new_points  ,z_clip

def generate_facepoints(X_1, X_2, Y_1, Y_2, Z_1, Z_2):
 
    p0 = (X_1, Y_1, Z_2)
    p1 = (X_1, Y_2, Z_1)
    p2 = (X_2, Y_2, Z_1)
    p3 = (X_2, Y_1, Z_2)

    points = [p0, p1, p2, p3]
    points = [gp_Pnt(*p) for p in points]
    return points

def print_points(points, label="坐标点"):

    print(f"\n{label}（共 {len(points)} 个）:")
    print("-" * 60)
    for i, p in enumerate(points):
        print(f"   ├── [{i:2d}] ({p.X():.1f}, {p.Y():.1f}, {p.Z():.1f})")

def points_to_face(points):
    # 闭合：首尾相连
    if not same_point(points[0], points[-1]):
        points.append(points[0])

   # 创建新 wire
    wire_builder = BRepBuilderAPI_MakeWire()
    for i in range(len(points) - 1):
        edge = BRepBuilderAPI_MakeEdge(points[i], points[i+1]).Edge()
        wire_builder.Add(edge)

    if not wire_builder.IsDone():
        return None

    wire = wire_builder.Wire()
    face = BRepBuilderAPI_MakeFace(wire).Face()
    return face

def points_to_line(point1, point2):
   
    p1 = gp_Pnt(*point1)
    p2 = gp_Pnt(*point2)
    edge = BRepBuilderAPI_MakeEdge(p1, p2).Edge()
    return edge

# =================== 主程序 ===================
def hc(data_root, D, Camber_Y, Camber_Z, W, T, start, end, B, Hatch_Y, E, St_Y):

    # try:
    #     params = read_parameters_from_excel(pafilename)
    #     print("✅ 成功读取参数：")
    #     for k, v in params.items():
    #         print(f"   {k} = {v}")

    #     B = params['B']
    #     D = params['D']
    #     T = params['T']
    #     Camber_Z = params['Camber Z']
    #     Camber_Y = params['Camber Y']
    #     W = params['W']
    #     F_E = params['F.E.']
    #     Xstart = params['Xstart']
    #     Xend = params['Xend']
    #     Hatch_Y = params['Hatch Y']
    #     E = params['E']
    #     St_Y = params['St Y']

    #     print(f"\n🎯 已加载变量")
    # except FileNotFoundError:
    #     print(f"❌ 文件未找到: {pafilename}")
    # except ValueError as e:
    #     print(f"❌ 数据格式错误: {e}")
    # except Exception as e:
    #     print(f"❌ 其他错误: {e}")
    Xstart = start
    Xend = end
    # B = 51000
    # Hatch_Y = 950
    # E = 20
    # St_Y = 20
    
    Y_C = B/2-W #23100

    mdeck_points = generate_facepoints(Xstart, Xend, B/2, Camber_Y, D+Camber_Z, D) #quads
    print_points(mdeck_points, "quads")
    result,z_clip = points_to_clipped(mdeck_points, Y_C)
    z_clip = z_clip[0].Z()

    coaming_points = generate_facepoints(Xstart, Xend, Y_C, Y_C, z_clip, T)
    hatch_points = generate_facepoints(Xstart, Xend, Y_C-E, Y_C+Hatch_Y-E, T, T)
    line = points_to_line((Xstart, Y_C+Hatch_Y-E-St_Y, T), (Xend, Y_C+Hatch_Y-E-St_Y, T) )
    print_points(coaming_points, "围板坐标")
    print_points(hatch_points, "盖板坐标")

    coamingface = points_to_face(coaming_points)
    hatchface = points_to_face(hatch_points)

    # 生成并导出
    iges_writer = IGESControl_Writer()
    Interface_Static.SetCVal("write.iges.unit", "MM")
    iges_writer.AddShape(hatchface)
    iges_writer.Write(os.path.join(data_root, "hatchface.igs"))
    iges_writer = IGESControl_Writer()
    iges_writer.AddShape(line)
    iges_writer.Write(os.path.join(data_root, "hatchline.igs"))
    iges_writer = IGESControl_Writer()
    iges_writer.AddShape(coamingface)
    iges_writer.Write(os.path.join(data_root, "coaming.igs"))
    print(f"✅ 成功生成舱口围")

    return None
if __name__ == "__main__":
    hc(pafilename = "hatchcoaming_mdeck_parameter.xlsx")
    #     # 生成并导出
    # builder = BRep_Builder()
    # compound = TopoDS_Compound()
    # builder.MakeCompound(compound)

    # iges_writer = IGESControl_Writer()
    # Interface_Static.SetCVal("write.iges.unit", "MM")
    # builder.Add(compound, hatchface)
    # builder.Add(compound, line)
    # iges_writer.AddShape(compound)
    # iges_writer.Write("hatchface.igs")
    # builder.Add(compound, coamingface)

    # iges_writer = IGESControl_Writer()
    # Interface_Static.SetCVal("write.iges.unit", "MM")
    # iges_writer.AddShape(compound)
    # iges_writer.Write(filename)
    # print(f"✅ 成功生成 {filename}")
