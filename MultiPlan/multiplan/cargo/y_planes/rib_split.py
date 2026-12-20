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



from multiplan.cargo.y_planes.templates.b3_l1 import make_B3_L1_ERES, make_B3_L1_ERER
from multiplan.cargo.y_planes.templates.b4_l2 import make_B4_L2_ERES, make_B4_L2_ESES
from multiplan.cargo.y_planes.templates.b4_l3 import make_B4_L3_ERES, make_B4_L3_ERER, make_B4_L3_ESES
from multiplan.cargo.y_planes.templates.b5_l2 import make_B5_L2_EREK1, make_B5_L4_ESES 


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





# print(y_faces_by_segment)
