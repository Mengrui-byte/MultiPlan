from OCC.Core.gp import gp_Pnt
from OCC.Core.BRepBuilderAPI import BRepBuilderAPI_MakeEdge, BRepBuilderAPI_MakeWire, BRepBuilderAPI_MakeFace
from OCC.Core.IGESControl import IGESControl_Writer
from OCC.Core.Interface import Interface_Static
import pandas as pd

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

def generate_facepoints(X_1, X_2, Y_1, Y_2, Z_1, Z_2):
    # print(X_1, X_2, Y_1, Y_2, Z_1, Z_2)
    p0 = (X_1, Y_1, Z_2)
    p1 = (X_1, Y_2, Z_1)
    p2 = (X_2, Y_2, Z_1)
    p3 = (X_2, Y_1, Z_2)

    points = [p0, p1, p2, p3]
    points = [gp_Pnt(*p) for p in points]
    return points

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

    if len(final_points) < 3:
        return []

    # 闭合：首尾相连
    if not same_point(final_points[0], final_points[-1], tolerance):
        final_points.append(final_points[0])

    return final_points

def print_points(points, label="坐标点"):
    print(f"\n{label}（共 {len(points)} 个）:")
    print("-" * 60)
    for i, p in enumerate(points):
        if same_point(p, points[-1]) and i == len(points) - 1:
            print(f"   └── [{i:2d}] ({p.X():.1f}, {p.Y():.1f}, {p.Z():.1f}) [闭合]")
        else:
            print(f"   ├── [{i:2d}] ({p.X():.1f}, {p.Y():.1f}, {p.Z():.1f})")

def points_to_face_clipped(pnts, y_cut):
    
    if len(pnts) != 4:
        raise ValueError("必须提供 exactly 4 个点")

    print("\n原始四边形顶点:")
    print("-" * 60)
    for i, p in enumerate(pnts):
        print(f"   ├── [{i:2d}] ({p.X():.1f}, {p.Y():.1f}, {p.Z():.1f})")

    # 裁剪多边形
    new_points = clip_polygon_by_y(pnts, y_cut)

    if len(new_points) < 4: 
        print(f"⚠️ 裁剪后点太少（{len(new_points)}），无法构面")
        return None

    # 打印新坐标点
    print_points(new_points, "裁剪后的新线框顶点（y ≥ 23080）")

    # 创建新 wire
    wire_builder = BRepBuilderAPI_MakeWire()
    for i in range(len(new_points) - 1):
        edge = BRepBuilderAPI_MakeEdge(new_points[i], new_points[i+1]).Edge()
        wire_builder.Add(edge)

    if not wire_builder.IsDone():
        return None

    wire = wire_builder.Wire()
    face = BRepBuilderAPI_MakeFace(wire).Face()
    return face, new_points  # 返回面和点，便于后续使用

# =================== 主程序 ===================
if __name__ == "__main__":

    # 读取参数
    filename = "hatchcoaming_mdeck_parameter.xlsx"
    try:
        params = read_parameters_from_excel(filename)
        print("✅ 成功读取参数：")
        for k, v in params.items():
            print(f"   {k} = {v}")

        B = params['B']
        D = params['D']
        T = params['T']
        Camber_Z = params['Camber Z']
        Camber_Y = params['Camber Y']
        W = params['W']
        F_E = params['F.E.']
        Xstart = params['Xstart']
        Xend = params['Xend']
        Hatch_Y = params['Hatch Y']
        E = params['E']
        St_Y = params['St Y']

        print(f"\n🎯 已加载变量")
    except FileNotFoundError:
        print(f"❌ 文件未找到: {filename}")
    except ValueError as e:
        print(f"❌ 数据格式错误: {e}")
    except Exception as e:
        print(f"❌ 其他错误: {e}")

    y_cut = B/2-W-F_E #23080

    mdeck_points = generate_facepoints(Xstart, Xend, B/2, Camber_Y, D+Camber_Z, D) #quads
    result = points_to_face_clipped(mdeck_points, y_cut=23080.0)
    
    if result is None:
        print("❌ 裁剪后面生成失败")
    else:
        face, new_points = result
        # 导出 IGES
        iges_writer = IGESControl_Writer()
        Interface_Static.SetCVal("write.iges.unit", "MM")
        iges_writer.AddShape(face)
        iges_writer.Write("maindeck_clipped.igs")
        print(f"\n✅ 成功生成")