import math

from OCC.Core.IGESControl import IGESControl_Reader, IGESControl_Writer
from OCC.Core.TopExp import TopExp_Explorer
from OCC.Core.TopAbs import TopAbs_FACE
from OCC.Core.BRepAdaptor import BRepAdaptor_Surface
from OCC.Core.GeomAbs import GeomAbs_Plane
from OCC.Core.BRepBuilderAPI import BRepBuilderAPI_MakeFace
from OCC.Core.BRepAlgoAPI import BRepAlgoAPI_Cut
from OCC.Core.BRep import BRep_Tool
from OCC.Core.BRepBuilderAPI import BRepBuilderAPI_Sewing
from OCC.Core.gp import gp_Pnt, gp_Dir, gp_Pln
from OCC.Core.BRepBuilderAPI import BRepBuilderAPI_MakePolygon
import os
TOL = 1e-6


def read_iges(filename):
    reader = IGESControl_Reader()
    status = reader.ReadFile(filename)
    if status != 1:
        raise RuntimeError("Cannot read IGES")

    reader.TransferRoots()
    return reader.OneShape()


def write_iges(shape, filename):
    writer = IGESControl_Writer()
    writer.AddShape(shape)
    writer.Write(filename)


def rectangle_face(x, z1, z2, y1, y2):
    """
    在 x=const 平面建立矩形Face
    """

    poly = BRepBuilderAPI_MakePolygon()

    poly.Add(gp_Pnt(x, y1, z1))
    poly.Add(gp_Pnt(x, y2, z1))
    poly.Add(gp_Pnt(x, y2, z2))
    poly.Add(gp_Pnt(x, y1, z2))
    poly.Close()

    wire = poly.Wire()

    plane = gp_Pln(gp_Pnt(x,0,0), gp_Dir(1,0,0))

    return BRepBuilderAPI_MakeFace(plane, wire).Face()


def face_x(face):
    surf = BRepAdaptor_Surface(face)

    if surf.GetType() != GeomAbs_Plane:
        return None

    plane = surf.Plane()

    loc = plane.Location()

    return loc.X()


def cut_faces(shape, x_list, z1, z2, y1, y2):

    sew = BRepBuilderAPI_Sewing()

    explorer = TopExp_Explorer(shape, TopAbs_FACE)

    while explorer.More():

        face = explorer.Current()

        x = face_x(face)

        if x is None:

            sew.Add(face)

            explorer.Next()

            continue

        matched = False

        for xx in x_list:

            if abs(x-xx) < TOL:

                # rect = rectangle_face(xx,z1,z2,y1,y2)

                # new_face = BRepAlgoAPI_Cut(face,rect).Shape()

                sew.Add(face)

                matched=True

                break

        if not matched:


            rect = rectangle_face(x,z1,z2,y1,y2)

            new_face = BRepAlgoAPI_Cut(face,rect).Shape()

            sew.Add(new_face)

            # sew.Add(rect)

        explorer.Next()

    sew.Perform()

    return sew.SewedShape()


if __name__ == "__main__":

    x_list=[90300]

    z1=22565
    z2=30200

    y1=-7770
    y2=7770

    shape=read_iges(os.path.join("data", "refined_hengcangbi.igs"))

    result=cut_faces(shape,x_list,z1,z2,y1,y2)

    write_iges(result,os.path.join("data", "faces_cut.igs"))

    print("Done.")