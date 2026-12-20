# pip install pythonocc-core
from OCC.Core.IGESControl import IGESControl_Reader, IGESControl_Writer
from OCC.Core.IFSelect import IFSelect_RetDone
from OCC.Core.gp import gp_Pln, gp_Pnt, gp_Dir
from OCC.Core.BRepAlgoAPI import BRepAlgoAPI_Section
from OCC.Core.BRepAdaptor import BRepAdaptor_Curve
from OCC.Core.TopExp import TopExp_Explorer
from OCC.Core.TopAbs import TopAbs_EDGE
from OCC.Core.BRepBuilderAPI import BRepBuilderAPI_MakePolygon, BRepBuilderAPI_MakeFace
from OCC.Core.TopoDS import TopoDS_Compound
from OCC.Core.BRep import BRep_Builder


def read_iges(path):
    reader = IGESControl_Reader()
    if reader.ReadFile(path) != IFSelect_RetDone:
        raise RuntimeError(f"Cannot read IGES: {path}")
    reader.TransferRoots()
    return reader.OneShape()


def section_points_at_x(shape, x, y0, n_per_edge=80, tol=1e-6):
    pln = gp_Pln(gp_Pnt(x, 0, 0), gp_Dir(1, 0, 0))
    sec = BRepAlgoAPI_Section(shape, pln)
    sec.ComputePCurveOn1(True)
    sec.Approximation(True)
    sec.Build()

    if not sec.IsDone():
        raise RuntimeError(f"Section failed at x={x}")

    pts = []
    exp = TopExp_Explorer(sec.Shape(), TopAbs_EDGE)

    while exp.More():
        edge = exp.Current()
        curve = BRepAdaptor_Curve(edge)
        u1, u2 = curve.FirstParameter(), curve.LastParameter()

        for i in range(n_per_edge + 1):
            u = u1 + (u2 - u1) * i / n_per_edge
            p = curve.Value(u)
            y, z = p.Y(), p.Z()
            if -tol <= y <= y0 + tol:
                pts.append((max(0.0, min(y0, y)), z))

        exp.Next()

    if len(pts) < 2:
        raise RuntimeError(f"No valid lower curve found at x={x}")

    # 按 y 排序，并对接近相同 y 的点取最低 z，避免多条截线重叠时选错上方曲线
    pts.sort(key=lambda t: t[0])
    filtered = []
    i = 0
    while i < len(pts):
        y_ref = pts[i][0]
        group = [pts[i]]
        i += 1
        while i < len(pts) and abs(pts[i][0] - y_ref) < tol * 10:
            group.append(pts[i])
            i += 1
        y_avg = sum(p[0] for p in group) / len(group)
        z_min = min(p[1] for p in group)
        filtered.append((y_avg, z_min))

    return filtered


def make_quad_like_face(x, lower_yz, y0, z0):
    poly = BRepBuilderAPI_MakePolygon()

    # 左上角
    poly.Add(gp_Pnt(x, 0, z0))

    # 左边界下到下边界起点
    y_first, z_first = lower_yz[0]
    if abs(y_first) > 1e-6:
        poly.Add(gp_Pnt(x, 0, z_first))

    # 下边界：y 从 0 到 y0
    for y, z in lower_yz:
        poly.Add(gp_Pnt(x, y, z))

    # 右边界上到右上角
    y_last, z_last = lower_yz[-1]
    if abs(y_last - y0) > 1e-6:
        poly.Add(gp_Pnt(x, y0, z_last))

    poly.Add(gp_Pnt(x, y0, z0))

    # 上边界回到左上角
    poly.Close()

    wire = poly.Wire()
    face = BRepBuilderAPI_MakeFace(wire).Face()
    return face


def generate_sections(x_list, y0, z0, in_igs="shape.igs", out_igs="sections.igs"):
    shape = read_iges(in_igs)

    builder = BRep_Builder()
    compound = TopoDS_Compound()
    builder.MakeCompound(compound)

    for x in x_list:
        lower = section_points_at_x(shape, x, y0)
        face = make_quad_like_face(x, lower, y0, z0)
        builder.Add(compound, face)

    writer = IGESControl_Writer("MM", 0)  # 0 = Faces
    writer.AddShape(compound)
    writer.Write(out_igs)

    return out_igs


if __name__ == "__main__":
    x_list = [297000]
    y0 = 2730
    z0 = 2300

    generate_sections(
        x_list=x_list,
        y0=y0,
        z0=z0,
        in_igs="shape_2.igs",
        out_igs="quad_sections.igs",
    )