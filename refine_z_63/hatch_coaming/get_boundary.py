import math

from OCC.Core.IGESControl import IGESControl_Reader
from OCC.Core.TopExp import TopExp_Explorer
from OCC.Core.TopAbs import TopAbs_FACE, TopAbs_EDGE
from OCC.Core.BRepAdaptor import BRepAdaptor_Surface, BRepAdaptor_Curve
from OCC.Core.GeomAbs import GeomAbs_Plane, GeomAbs_Line


def get_face_boundary_xyz(igs_path):

    reader = IGESControl_Reader()
    reader.ReadFile(igs_path)
    reader.TransferRoots()

    shape = reader.OneShape()

    # -----------------------
    # 找平面face
    # -----------------------
    face = None

    exp = TopExp_Explorer(shape, TopAbs_FACE)

    while exp.More():

        f = exp.Current()

        surf = BRepAdaptor_Surface(f)

        if surf.GetType() == GeomAbs_Plane:
            face = f
            break

        exp.Next()

    if face is None:
        raise RuntimeError("未找到平面face")

    # -----------------------
    # 提取边界点
    # -----------------------
    edge_exp = TopExp_Explorer(face, TopAbs_EDGE)

    points = []

    while edge_exp.More():

        edge = edge_exp.Current()

        curve = BRepAdaptor_Curve(edge)

        if curve.GetType() == GeomAbs_Line:

            p1 = curve.Value(curve.FirstParameter())
            p2 = curve.Value(curve.LastParameter())

            points.append((p1.X(), p1.Y(), p1.Z()))
            points.append((p2.X(), p2.Y(), p2.Z()))

        edge_exp.Next()

    # -----------------------
    # 去重
    # -----------------------
    unique_points = []

    tol = 1e-6

    for p in points:

        exists = False

        for q in unique_points:

            if (abs(p[0]-q[0]) < tol and
                abs(p[1]-q[1]) < tol and
                abs(p[2]-q[2]) < tol):
                exists = True
                break

        if not exists:
            unique_points.append(p)

    # -----------------------
    # 输出
    # -----------------------
    print("平面边界顶点 XYZ:")

    for i, p in enumerate(unique_points):

        print(f"Point {i+1}: X={p[0]:.6f}, Y={p[1]:.6f}, Z={p[2]:.6f}")

    return unique_points

if __name__ == "__main__":
    get_face_boundary_xyz("maindeck_rotated.igs")