import os
import sys
from pathlib import Path

parent_dir = Path(__file__).resolve().parent
sys.path.insert(0, str(parent_dir))
from OCC.Core.IGESControl import (
    IGESControl_Reader,
    IGESControl_Writer
)

from OCC.Core.TopExp import TopExp_Explorer
from OCC.Core.TopAbs import (
    TopAbs_FACE,
    TopAbs_EDGE
)

from OCC.Core.TopoDS import (
    topods,
    TopoDS_Compound
)

from OCC.Core.BRep import BRep_Tool
from OCC.Core.BRepBuilderAPI import BRepBuilderAPI_Copy
from OCC.Core.BRepAdaptor import BRepAdaptor_Surface
from OCC.Core.GeomAbs import GeomAbs_Plane

from OCC.Core.gp import gp_Pln
from OCC.Core.BRepBuilderAPI import BRepBuilderAPI_MakeVertex
from OCC.Core.BRepBuilderAPI import BRepBuilderAPI_Sewing

from OCC.Core.BRepBuilderAPI import BRepBuilderAPI_MakeFace
from OCC.Core.BRepBuilderAPI import BRepBuilderAPI_Copy

from OCC.Core.BRepBuilderAPI import BRepBuilderAPI_Transform
from OCC.Core.BRepBuilderAPI import BRepBuilderAPI_MakeEdge

from OCC.Core.BRepBuilderAPI import BRepBuilderAPI_MakeWire

from OCC.Core.BRepBuilderAPI import BRepBuilderAPI_MakeSolid

from OCC.Core.BRepBuilderAPI import BRepBuilderAPI_MakeShell

from OCC.Core.BRepBuilderAPI import BRepBuilderAPI_MakePolygon

from OCC.Core.BRepBuilderAPI import BRepBuilderAPI_MakeVertex

from OCC.Core.BRepBuilderAPI import BRepBuilderAPI_Copy

from OCC.Core.BRepBuilderAPI import BRepBuilderAPI_Sewing

from OCC.Core.BRepBuilderAPI import BRepBuilderAPI_MakeFace

from OCC.Core.BRepBuilderAPI import BRepBuilderAPI_Transform

from OCC.Core.BRep import BRep_Builder


def load_iges(filename):
    """
    读取IGES文件
    """
    reader = IGESControl_Reader()

    status = reader.ReadFile(filename)

    if status != 1:
        raise RuntimeError("IGES文件读取失败")

    reader.TransferRoots()

    return reader.OneShape()


def get_plane_z(face):
    """
    判断是否为XY平面
    返回:
        z值
    若不是XY平面返回None
    """

    surf = BRepAdaptor_Surface(face)

    if surf.GetType() != GeomAbs_Plane:
        return None

    plane = surf.Plane()

    normal = plane.Axis().Direction()

    nx = abs(normal.X())
    ny = abs(normal.Y())
    nz = abs(normal.Z())

    tol = 1e-6

    if nx < tol and ny < tol and abs(nz - 1.0) < tol:
        location = plane.Location()
        return location.Z()

    return None


def find_lowest_xy_face(shape):
    """
    找Z最小的XY平面Face
    """

    explorer = TopExp_Explorer(shape, TopAbs_FACE)

    min_z = None
    min_face = None

    while explorer.More():

        face = topods.Face(explorer.Current())

        z = get_plane_z(face)

        if z is not None:

            if min_z is None or z < min_z:
                min_z = z
                min_face = face

        explorer.Next()

    return min_face, min_z


def save_single_face(face, filename):
    """
    单独保存Face
    """

    writer = IGESControl_Writer()
    writer.AddShape(face)
    writer.Write(filename)


def make_compound_without_face(shape, target_face):
    """
    构建除目标Face外的新Compound
    """

    builder = BRep_Builder()

    compound = TopoDS_Compound()
    builder.MakeCompound(compound)

    explorer = TopExp_Explorer(shape, TopAbs_FACE)

    while explorer.More():

        face = topods.Face(explorer.Current())

        if not face.IsSame(target_face):
            builder.Add(compound, face)

        explorer.Next()

    return compound


def export_remain(shape, target_face, filename):
    """
    输出剩余内容
    """

    remain_compound = make_compound_without_face(
        shape,
        target_face
    )

    writer = IGESControl_Writer()
    writer.AddShape(remain_compound)
    writer.Write(filename)


def split(input_igs, face_output, remain_output):

    # input_igs = "input.igs"

    # face_output = "bottom_face.igs"

    # remain_output = "remain_faces.igs"

    shape = load_iges(input_igs)

    lowest_face, z = find_lowest_xy_face(shape)

    if lowest_face is None:
        raise RuntimeError(
            "未找到与XY平行的Face"
        )

    print(f"最低XY平面Z值 = {z}")

    save_single_face(
        lowest_face,
        face_output
    )

    export_remain(
        shape,
        lowest_face,
        remain_output
    )

    print("输出完成")
    # print(face_output)
    # print(remain_output)


if __name__ == "__main__":
    main()