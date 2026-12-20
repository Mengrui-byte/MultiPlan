from OCC.Core.gp import gp_Pnt
from OCC.Core.BRepBuilderAPI import (
    BRepBuilderAPI_MakeEdge,
    BRepBuilderAPI_MakeWire,
    BRepBuilderAPI_MakeFace
)
from OCC.Core.IGESControl import IGESControl_Writer


def create_rect_face(
    axis,
    value,
    x_min,
    x_max,
    y_min,
    y_max,
    z_min,
    z_max
):
    """
    根据指定方向和位置生成矩形Face

    axis:
        "x" -> X=value平面
        "y" -> Y=value平面
        "z" -> Z=value平面
    """

    axis = axis.lower()

    if axis == "x":

        p1 = gp_Pnt(value, y_min, z_min)
        p2 = gp_Pnt(value, y_max, z_min)
        p3 = gp_Pnt(value, y_max, z_max)
        p4 = gp_Pnt(value, y_min, z_max)

    elif axis == "y":

        p1 = gp_Pnt(x_min, value, z_min)
        p2 = gp_Pnt(x_max, value, z_min)
        p3 = gp_Pnt(x_max, value, z_max)
        p4 = gp_Pnt(x_min, value, z_max)

    elif axis == "z":

        p1 = gp_Pnt(x_min, y_min, value)
        p2 = gp_Pnt(x_max, y_min, value)
        p3 = gp_Pnt(x_max, y_max, value)
        p4 = gp_Pnt(x_min, y_max, value)

    else:
        raise ValueError("axis必须为 x/y/z")

    e1 = BRepBuilderAPI_MakeEdge(p1, p2).Edge()
    e2 = BRepBuilderAPI_MakeEdge(p2, p3).Edge()
    e3 = BRepBuilderAPI_MakeEdge(p3, p4).Edge()
    e4 = BRepBuilderAPI_MakeEdge(p4, p1).Edge()

    wire_builder = BRepBuilderAPI_MakeWire()
    wire_builder.Add(e1)
    wire_builder.Add(e2)
    wire_builder.Add(e3)
    wire_builder.Add(e4)

    wire = wire_builder.Wire()

    face = BRepBuilderAPI_MakeFace(wire).Face()

    return face


def export_face_to_igs(face, output_igs):
    writer = IGESControl_Writer()

    writer.AddShape(face)

    ok = writer.Write(output_igs)

    if not ok:
        raise RuntimeError("IGES导出失败")

    print(f"IGES导出成功: {output_igs}")


if __name__ == "__main__":

    # 示例：
    # 构造 Y=23100 处矩形面
    pass

    # face = create_rect_face(
    #     axis="y",
    #     value=23100,

    #     x_min=77700,
    #     x_max=334800,

    #     y_min=0,      # y方向参数不会被使用
    #     y_max=0,

    #     z_min=0,
    #     z_max=32050
    # )


    # export_face_to_igs(
    #     face,
    #     "hatch_coaming_y23100.igs"
    # )
    # from cut_faces_by_section import cut_face, get_faces_from_compound

    # result = cut_face("hatch_coaming_y23100.igs", "refined_maindeck.igs", "hatch_coaming_y.igs", True)

    # #　faces = get_faces_from_compound(result)
    # from get_boundary import get_face_boundary_xyz

    # get_face_boundary_xyz("hatch_coaming_y.igs")