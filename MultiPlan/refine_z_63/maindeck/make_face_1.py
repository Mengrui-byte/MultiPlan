import math

from OCC.Core.IGESControl import IGESControl_Reader, IGESControl_Writer
from OCC.Core.TopExp import TopExp_Explorer
from OCC.Core.TopAbs import TopAbs_FACE, TopAbs_EDGE
from OCC.Core.BRepAdaptor import BRepAdaptor_Surface, BRepAdaptor_Curve
from OCC.Core.GeomAbs import GeomAbs_Plane, GeomAbs_Line
from OCC.Core.gp import gp_Ax1, gp_Dir, gp_Trsf
from OCC.Core.BRepBuilderAPI import BRepBuilderAPI_Transform


def tilt_xy_plane_from_igs(input_igs, output_igs, angle_deg):
    """
    将Z平行面绕 y值较大的 x方向边 旋转 angle_deg
    """

    # -------------------------
    # 1 读取IGES
    # -------------------------
    reader = IGESControl_Reader()
    reader.ReadFile(input_igs)
    reader.TransferRoots()

    shape = reader.OneShape()

    # -------------------------
    # 2 找到平面face
    # -------------------------
    face = None

    face_exp = TopExp_Explorer(shape, TopAbs_FACE)

    while face_exp.More():

        f = face_exp.Current()

        surf = BRepAdaptor_Surface(f)

        if surf.GetType() == GeomAbs_Plane:
            face = f
            break

        face_exp.Next()

    if face is None:
        raise RuntimeError("未找到平面face")

    # -------------------------
    # 3 找 y 最大的 x方向边
    # -------------------------
    edge_exp = TopExp_Explorer(face, TopAbs_EDGE)

    best_edge = None
    best_y = -1e18

    while edge_exp.More():

        edge = edge_exp.Current()

        curve = BRepAdaptor_Curve(edge)

        if curve.GetType() == GeomAbs_Line:

            p1 = curve.Value(curve.FirstParameter())
            p2 = curve.Value(curve.LastParameter())

            dx = p2.X() - p1.X()
            dy = p2.Y() - p1.Y()
            dz = p2.Z() - p1.Z()

            # 判断x方向边
            if abs(dx) > abs(dy) and abs(dx) > abs(dz):

                avg_y = (p1.Y() + p2.Y()) * 0.5

                if avg_y > best_y:
                    best_y = avg_y
                    best_edge = (p1, p2)

        edge_exp.Next()

    if best_edge is None:
        raise RuntimeError("未找到x方向边")

    p1, p2 = best_edge

    # -------------------------
    # 4 构造旋转轴
    # -------------------------
    axis_dir = gp_Dir(
        p2.X() - p1.X(),
        p2.Y() - p1.Y(),
        p2.Z() - p1.Z()
    )

    axis = gp_Ax1(p1, axis_dir)

    # -------------------------
    # 5 旋转变换
    # -------------------------
    angle_rad = math.radians(angle_deg)

    trsf = gp_Trsf()
    trsf.SetRotation(axis, angle_rad)

    transformer = BRepBuilderAPI_Transform(shape, trsf, True)

    new_shape = transformer.Shape()

    # -------------------------
    # 6 输出IGES
    # -------------------------
    writer = IGESControl_Writer()

    writer.AddShape(new_shape)

    writer.Write(output_igs)

    print("旋转完成 ->", output_igs)

if __name__ == "__main__":
    tilt_xy_plane_from_igs(
        "8_refined_z_faces.igs",
        "maindeck.igs",
        1.789911
    )