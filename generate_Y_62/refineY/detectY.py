from OCC.Core.IGESControl import IGESControl_Reader
from OCC.Core.TopExp import TopExp_Explorer
from OCC.Core.TopAbs import TopAbs_FACE
from OCC.Core.BRepAdaptor import BRepAdaptor_Surface
from OCC.Core.GeomAbs import GeomAbs_Plane
from OCC.Core.BRepTools import breptools_UVBounds
from OCC.Core.gp import gp_Pnt
from OCC.Core.IGESControl import IGESControl_Writer
from OCC.Core.Interface import Interface_Static_SetCVal
from OCC.Core.BRepBuilderAPI import BRepBuilderAPI_MakeFace
from OCC.Core.BRepAlgoAPI import BRepAlgoAPI_Common
from OCC.Core.BRepPrimAPI import BRepPrimAPI_MakeHalfSpace
from OCC.Core.BRep import BRep_Builder
from OCC.Core.TopoDS import TopoDS_Compound
from OCC.Core.gp import gp_Pnt, gp_Pln, gp_Dir

import sys
from pathlib import Path


parent_dir = Path(__file__).resolve().parent
print(parent_dir)
sys.path.insert(0, str(parent_dir))

from Y_template.B3_L1 import make_B3_L1_ERES, make_B3_L1_ERER
from Y_template.B4_L2 import make_B4_L2_ERES, make_B4_L2_ESES
from Y_template.B4_L3 import make_B4_L3_ERES, make_B4_L3_ERER, make_B4_L3_ESES
from Y_template.B5_L2 import make_B5_L2_EREK1, make_B5_L4_ESES 


import random
import inspect

TEMPLATES = [
    make_B3_L1_ERES,
    make_B3_L1_ERER,
    make_B4_L2_ERES,
    make_B4_L2_ESES,
    make_B4_L3_ERES,
    make_B4_L3_ERER,
    make_B4_L3_ESES,
]


# 根据check_yz输出信息绘制连续的粗平面模型
REFERENCE_CENTER = (178800.0, 0.0, 23340.75)
X_SPLIT = 175865  # 中心分界线

def is_valid_face(shape):
    if shape is None:
        return False
    if shape.IsNull():
        return False
    if shape.ShapeType() != TopAbs_FACE:
        return False
    return True

def center_from_reference(axis, value):
    x, y, z = REFERENCE_CENTER
    if axis == "x":
        return (value, y, z)
    if axis == "y":
        return (x, value, z)
    if axis == "z":
        return (x, y, value)

def make_axis_plane(axis, value, center, size=200000):
    cx, cy, cz = center
    if axis == "z":
        plane = gp_Pln(gp_Pnt(cx, cy, value), gp_Dir(0, 0, 1))
    elif axis == "y":
        plane = gp_Pln(gp_Pnt(cx, value, cz), gp_Dir(0, 1, 0))
    elif axis == "x":
        plane = gp_Pln(gp_Pnt(value, cy, cz), gp_Dir(1, 0, 0))
    return BRepBuilderAPI_MakeFace(plane, -size, size, -size, size).Face()

def make_halfspace(axis, limit, direction_positive=True):
    if axis == "x":
        plane = gp_Pln(gp_Pnt(limit, 0, 0), gp_Dir(1, 0, 0))
        ref = gp_Pnt(limit + (1 if direction_positive else -1), 0, 0)
    elif axis == "y":
        plane = gp_Pln(gp_Pnt(0, limit, 0), gp_Dir(0, 1, 0))
        ref = gp_Pnt(0, limit + (1 if direction_positive else -1), 0)
    elif axis == "z":
        plane = gp_Pln(gp_Pnt(0, 0, limit), gp_Dir(0, 0, 1))
        ref = gp_Pnt(0, 0, limit + (1 if direction_positive else -1))
    face = BRepBuilderAPI_MakeFace(plane, -1e6, 1e6, -1e6, 1e6).Face()
    return BRepPrimAPI_MakeHalfSpace(face, ref).Solid()

def clip(shape, solid):
    op = BRepAlgoAPI_Common(shape, solid)
    op.Build()
    if not op.IsDone():
        raise RuntimeError("裁剪失败")
    return op.Shape()

def is_y_face(face, tol=1e-6):
    surf = BRepAdaptor_Surface(face)
    if surf.GetType() != GeomAbs_Plane:
        return False, None

    plane = surf.Plane()
    n = plane.Axis().Direction()
    if abs(abs(n.Y()) - 1.0) < tol:
        return True, plane.Location().Y()
    return False, None

def get_xz_bounds(face, plane):
    umin, umax, vmin, vmax = breptools_UVBounds(face)
    surf = BRepAdaptor_Surface(face)

    pts = []
    for u, v in [(umin, vmin), (umin, vmax), (umax, vmin), (umax, vmax)]:
        p = surf.Value(u, v)
        pts.append((p.X(), p.Z()))

    xs = [p[0] for p in pts]
    zs = [p[1] for p in pts]
    return min(xs), max(xs), min(zs), max(zs)

def in_x_range(xmin, xmax, x0, x1, tol=1e-3):
    return x0 >= xmin - tol and x1 <= xmax + tol

def make_y_face_below(y, x_range, z_range, box_h):
    """
    在已有 y_face 正下方生成一个新的 y_face
    """
    z_top = z_range[0]          # 原 y_face 的下边界
    z_bottom = z_top - box_h    # 向下 box_h

    face = make_axis_plane("y", y, center_from_reference("y", y))

    # X 裁剪
    face = clip(face, make_halfspace("x", x_range[0], True))
    face = clip(face, make_halfspace("x", x_range[1], False))

    # Z 裁剪（下面）
    face = clip(face, make_halfspace("z", z_bottom, True))
    face = clip(face, make_halfspace("z", z_top, False))

    return face,(y, x_range[0], x_range[1], z_top, z_bottom)

def split_y_face_by_ribs(face, x_min, x_max, rib_positions):
    """
    沿 X 方向用 rib_positions 切分 y_face
    返回多个 TopoDS_Face
    """
    xs = sorted([x for x in rib_positions if x_min < x < x_max])
    xs = [x_min] + xs + [x_max]
    # print(xs)

    results = []

    for i in range(len(xs) - 1):
        xa, xb = xs[i], xs[i + 1]

        f = face
        f = clip(f, make_halfspace("x", xa, True))
        f = clip(f, make_halfspace("x", xb, False))

        results.append([f,(xa, xb)])

    return results


# 检测所有y平面（水密

# 输入第一步截取的粗平面与延长过后的config
# 还要输入肋位的config

if __name__ == "__main__":

    reader = IGESControl_Reader()
    reader.ReadFile(r"C:\Users\jsqdc\Desktop\S0\S0\multi_structures.igs")
    reader.TransferRoots()
    shape = reader.OneShape()

    faces = []
    exp = TopExp_Explorer(shape, TopAbs_FACE)
    while exp.More():
        faces.append(exp.Current())
        exp.Next()

    # 集装箱高度，假设一致
    box_h = 2895

    # 肋位信息
    rib_config = {
        'x_start': 307650.0,
        'rib_num_list': [9, 9, 3, 9, 9],
        'rib_interval_list': [814, 761, 975, 814, 761]
    }

    rib_position_list = [rib_config['x_start']]

    for idx, rib_num in enumerate(rib_config['rib_num_list']):
        # # 解析所有肋位
        # rib_interval = rib_config['rib_interval_list'][idx]
        # for i in range(1, rib_num):
        #     rib_position_list.append(rib_position_list[-1] + rib_interval)

        # 解析需要划分的肋位
        # TODO 需要标出横舱壁，不要根据数量判断
        rib_interval = rib_config['rib_interval_list'][idx]
        if rib_num == 3:
            rib_position_list.append(rib_position_list[-1] + rib_interval * (rib_num - 1))
        else:
            group_num = (rib_num - 1) / 2
            for i in range(1, int((rib_num - 1) / group_num) + 1):
                rib_position_list.append(rib_position_list[-1] + rib_interval * (group_num))

    print(rib_position_list)


    # 先按照x_range分别取出所有Y的水密边界，不一定需要
    import json 
    config_path = r'C:\Users\jsqdc\Desktop\S0\S0\configs2.json'
    with open(config_path, 'r') as f:
        configs = json.load(f)

    y_faces_by_segment = {i: [] for i in range(len(configs))}


    for face in faces:
        ok, y_val = is_y_face(face)
        if not ok:
            continue

        surf = BRepAdaptor_Surface(face)
        plane = surf.Plane()
        x0, x1, z0, z1 = get_xz_bounds(face, plane)

        for idx, cfg in enumerate(configs):
            xmin, xmax = cfg["x_range"]
            x_minus = cfg["x_extend_minus"]
            x_plus = cfg["x_extend_plus"]

            if in_x_range(xmin - x_minus, xmax + x_plus, x0, x1):
                y_faces_by_segment[idx].append({
                    "face": face,
                    "y": y_val,
                    "x_range": (x0, x1),
                    "z_range": (z0, z1),
                })
                # 此处添加非水密边界
                # TODO
                break
    

    # 此处添加非水密边界
    builder = BRep_Builder()
    new_compound = TopoDS_Compound()
    builder.MakeCompound(new_compound)
    for seg_id, y_faces in y_faces_by_segment.items():
        for info in y_faces:
            new_face, (y, x_min, x_max, z_top, z_bottom) = make_y_face_below(
                y=info["y"],
                x_range=info["x_range"],
                z_range=info["z_range"],
                box_h=box_h
            )

            rib_position_inrange = [rib_position for rib_position in rib_position_list if rib_position > x_min and rib_position < x_max]

            faces_split = split_y_face_by_ribs(new_face, x_min, x_max, rib_position_inrange)
            print(len(faces_split))
 
            for f in faces_split:
                builder.Add(new_compound, f[0])

            # 调用模板
            face_to_refine = faces_split[-1]
            y0 = info['y']
            x_min, x_max = face_to_refine[1]
            param_pool = {
                "y0": y0,
                "x1": x_min,
                "x2": x_max,
                "z1": z_top,
                "z2": z_bottom
            }
            def call_template_auto(func, param_pool):
                sig = inspect.signature(func)

                kwargs = {}
                for name, param in sig.parameters.items():
                    if name in param_pool:
                        kwargs[name] = param_pool[name]
                    elif param.default is inspect.Parameter.empty:
                        raise ValueError(
                            f"模板 {func.__name__} 缺少必需参数: {name}"
                        )

                return func(**kwargs)
            tmpl = random.choice(TEMPLATES)
            print("🎲 使用模板:", tmpl.__name__)
            wire = call_template_auto(tmpl, param_pool)

            builder.Add(new_compound, wire)






    final_builder = BRep_Builder()
    final_compound = TopoDS_Compound()
    final_builder.MakeCompound(final_compound)
    final_builder.Add(final_compound, shape)
    final_builder.Add(final_compound, new_compound)

    Interface_Static_SetCVal("write.iges.unit", "MM")

    writer = IGESControl_Writer()
    writer.AddShape(final_compound)
    writer.Write("multi_structures_with_morey.igs")




# print(y_faces_by_segment)
