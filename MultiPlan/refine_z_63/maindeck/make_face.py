import math
import numpy as np

from OCC.Core.IGESControl import IGESControl_Reader, IGESControl_Writer
from OCC.Core.TopExp import TopExp_Explorer
from OCC.Core.TopAbs import TopAbs_FACE, TopAbs_EDGE
from OCC.Core.BRepAdaptor import BRepAdaptor_Surface, BRepAdaptor_Curve
from OCC.Core.GeomAbs import GeomAbs_Plane, GeomAbs_Line
from OCC.Core.gp import gp_Ax1, gp_Dir, gp_Trsf
from OCC.Core.BRepBuilderAPI import BRepBuilderAPI_Transform
from OCC.Core.Interface import Interface_Static

def rotate_face_to_xy_plane(input_igs, output_igs):

    # -----------------------------
    # 1 读取IGES
    # -----------------------------
    reader = IGESControl_Reader()
    reader.ReadFile(input_igs)
    reader.TransferRoots()

    shape = reader.OneShape()

    # -----------------------------
    # 2 找到平面face
    # -----------------------------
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

    plane = BRepAdaptor_Surface(face).Plane()

    normal = plane.Axis().Direction()

    nx = normal.X()
    ny = normal.Y()
    nz = normal.Z()

    # -----------------------------
    # 3 找x方向边
    # -----------------------------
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

            # 判断是否x方向
            if abs(dx) > abs(dy) and abs(dx) > abs(dz):

                avg_y = (p1.Y() + p2.Y()) * 0.5

                if avg_y > best_y:
                    best_y = avg_y
                    best_edge = (p1, p2)

        edge_exp.Next()

    if best_edge is None:
        raise RuntimeError("未找到x方向边")

    p1, p2 = best_edge

    # -----------------------------
    # 4 旋转角计算
    # -----------------------------
    # 绕x轴旋转消除 ny

    angle = math.atan2(ny, nz)

    # -----------------------------
    # 5 构造旋转轴
    # -----------------------------
    axis_dir = gp_Dir(
        p2.X() - p1.X(),
        p2.Y() - p1.Y(),
        p2.Z() - p1.Z()
    )

    axis = gp_Ax1(p1, axis_dir)

    trsf = gp_Trsf()

    trsf.SetRotation(axis, -angle)

    transformer = BRepBuilderAPI_Transform(shape, trsf, True)

    new_shape = transformer.Shape()

    # -----------------------------
    # 6 输出IGES
    # -----------------------------
    writer = IGESControl_Writer()

    writer.AddShape(new_shape)

    writer.Write(output_igs)

    print("完成旋转 ->", output_igs)

if __name__ == "__main__":

    rotate_face_to_xy_plane(
    "maindeck_clipped.igs",
    "maindeck_rotated.igs"
)
    # angle = get_theta.find_and_compute_plane_angle("maindeck_clipped.igs")
    # writer = IGESControl_Writer()
    # Interface_Static.SetCVal("write.iges.unit", "MM")
    # wire = dk1_tilt.make_dk2(30200, 23078.818650, 23078.818650, 90300.0, 92250.0, 25500, -angle)
    # writer.AddShape(wire)
    # wire = dk1_tilt.make_dk2(30200, 23078.818650, 23078.818650, 104850.0, 106800.0, 25500, -angle)
    # writer.AddShape(wire)
    # wire = dk1_tilt.make_dk2(30200, 23078.818650, 23078.818650, 119400.0, 121350.0, 25500, -angle)
    # writer.AddShape(wire)
    # wire = dk1_tilt.make_dk2(30200, 23078.818650, 23078.818650, 133950.0, 135900.0, 25500, -angle)
    # writer.AddShape(wire)
    # wire = dk1_tilt.make_dk2(30200, 23078.818650, 23078.818650, 148500.0, 150450.0, 25500, -angle)
    # writer.AddShape(wire)
    # wire = dk1_tilt.make_dk2(30200, 23078.818650, 23078.818650, 163050.0, 165000.0, 25500, -angle)
    # writer.AddShape(wire)
    # wire = dk1_tilt.make_dk2(30200, 23078.818650, 23078.818650, 177600.0, 179550.0, 25500, -angle)
    # writer.AddShape(wire)
    # wire = dk1_tilt.make_dk2(30200, 23078.818650, 23078.818650, 192150.0, 194100.0, 25500, -angle)
    # writer.AddShape(wire)
    # wire = dk1_tilt.make_dk2(30200, 23078.818650, 23078.818650, 206700.0, 208650.0, 25500, -angle)
    # writer.AddShape(wire)
    # wire = dk1_tilt.make_dk2(30200, 23078.818650, 23078.818650, 221250.0, 223600.0, 25500, -angle)
    # writer.AddShape(wire)
    # wire = dk1_tilt.make_dk2(30200, 23078.818650, 23078.818650, 236200.0, 238300.0, 25500, -angle)
    # writer.AddShape(wire)
    # wire = dk1_tilt.make_dk2(30200, 23078.818650, 23078.818650, 247500.0, 249450.0, 25500, -angle)
    # writer.AddShape(wire)
    # wire = dk1_tilt.make_dk2(30200, 23078.818650, 23078.818650, 262050.0, 264000.0, 25500, -angle)
    # writer.AddShape(wire)
    # wire = dk1_tilt.make_dk2(30200, 23078.818650, 23078.818650, 276600.0, 278550.0, 25500, -angle)
    # writer.AddShape(wire)
    # wire = dk1_tilt.make_dk2(30200, 23078.818650, 23078.818650, 291150.0, 293100.0, 25500, -angle)
    # writer.AddShape(wire)
    # wire = dk1_tilt.make_dk2(30200, 23078.818650, 23078.818650, 305700.0, 307650.0, 25500, -angle)
    # writer.AddShape(wire)
    # wire = dk1_tilt.make_dk2(30200, 23078.818650, 23078.818650, 320250.0, 322200.0, 25500, -angle)
    # writer.AddShape(wire)
    # writer.Write("z_maindeck.igs")