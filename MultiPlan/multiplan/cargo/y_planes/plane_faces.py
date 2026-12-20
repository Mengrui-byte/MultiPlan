from typing import Any, Iterable, List, Optional, Tuple

from multiplan.cargo.geometry.iges_z_values import get_bbox, read_iges_shape, require_occ as require_base_occ

try:
    from OCC.Core.BRep import BRep_Builder  # type: ignore[reportMissingImports]

    try:
        from OCC.Core.BRep import BRep_Tool  # type: ignore[reportMissingImports]
    except ImportError:
        BRep_Tool = None
    try:
        from OCC.Core.BRep import BRep_Tool_Pnt  # type: ignore[reportMissingImports]
    except ImportError:
        BRep_Tool_Pnt = None

    from OCC.Core.BRepAlgoAPI import (  # type: ignore[reportMissingImports]
        BRepAlgoAPI_Common,
        BRepAlgoAPI_Cut,
        BRepAlgoAPI_Section,
    )
    from OCC.Core.BRepBuilderAPI import (  # type: ignore[reportMissingImports]
        BRepBuilderAPI_MakeEdge,
        BRepBuilderAPI_MakeFace,
        BRepBuilderAPI_MakeWire,
    )
    from OCC.Core.GC import GC_MakeArcOfCircle  # type: ignore[reportMissingImports]
    from OCC.Core.gp import gp_Dir, gp_Pln, gp_Pnt  # type: ignore[reportMissingImports]
    from OCC.Core.IGESControl import IGESControl_Writer  # type: ignore[reportMissingImports]
    from OCC.Core.Interface import Interface_Static  # type: ignore[reportMissingImports]
    from OCC.Core.TopAbs import TopAbs_EDGE, TopAbs_VERTEX  # type: ignore[reportMissingImports]
    from OCC.Core.TopExp import TopExp_Explorer  # type: ignore[reportMissingImports]
    from OCC.Core.TopoDS import TopoDS_Compound  # type: ignore[reportMissingImports]

    try:
        from OCC.Core.TopoDS import topods  # type: ignore[reportMissingImports]

        def _edge(shape):
            return topods.Edge(shape)

        def _vertex(shape):
            return topods.Vertex(shape)

    except ImportError:
        from OCC.Core.TopoDS import topods_Edge, topods_Vertex  # type: ignore[reportMissingImports]

        def _edge(shape):
            return topods_Edge(shape)

        def _vertex(shape):
            return topods_Vertex(shape)

    OCC_IMPORT_ERROR = None
except ImportError as exc:
    OCC_IMPORT_ERROR = exc


Point = Tuple[float, float, float]
Section = Tuple[float, float, float]


def require_occ() -> None:
    if OCC_IMPORT_ERROR is not None:
        raise RuntimeError(
            "pythonocc-core is not installed in the current Python environment. "
            "Install it first, for example: conda install -c conda-forge pythonocc-core"
        ) from OCC_IMPORT_ERROR
    require_base_occ()


def export_iges(shape: Any, path: str) -> None:
    require_occ()
    writer = IGESControl_Writer()
    Interface_Static.SetCVal("write.iges.unit", "MM")
    writer.AddShape(shape)
    if writer.Write(path) in (False, 0):
        raise RuntimeError("Failed to write IGES file: {}".format(path))


def make_y_plane_faces_from_igs(
    igs_path: str,
    sections: Iterable[Section],
    z_max: float,
    output_path: Optional[str] = None,
    tol: float = 1,
) -> Tuple[Any, List[dict]]:
    require_occ()
    shape = read_iges_shape(igs_path)
    _xmin, _ymin, zmin, _xmax, _ymax, zmax = get_bbox(shape)
    z_low = min(zmin, z_max) - max(zmax - zmin, 1.0) - 10.0
          
    print('z_low:' + str(z_low))

    builder = BRep_Builder()
    compound = TopoDS_Compound()
    builder.MakeCompound(compound)

    results = []
    for y, xmin, xmax in sections:
        result = {
            "y": y,
            "xmin": xmin,
            "xmax": xmax,
            "z_max": z_max,
            "face": None,
            "bottom_wire": None,
            "bottom_edges": None,
            "boundary_wire": None,
            "boundary_points": None,
            "error": None,
        }
        results.append(result)
        try:
            face, bottom_wire, boundary_wire, points, bottom_edges = _make_face(shape, y, xmin, xmax, z_low, z_max, tol)
            result.update(face=face, bottom_wire=bottom_wire, boundary_wire=boundary_wire, boundary_points=points, bottom_edges=bottom_edges)
            builder.Add(compound, face)
        except Exception as exc:
            result["error"] = str(exc)

    if output_path and any(result["face"] is not None for result in results):
        export_iges(compound, output_path)
    return compound, results


def add_z_lines_to_y_plane_result(result: dict, z_list: Iterable[float], compound: Any, tol: float = 1e-7) -> List[dict]:
    require_occ()
    face = result.get("face")
    if face is None:
        raise ValueError("result has no face")

    y = result["y"]
    xmin = result["xmin"]
    xmax = result["xmax"]
    builder = BRep_Builder()
    line_results = []

    for z in z_list:
        try:
            candidate = _line((xmin, y, z), (xmax, y, z))
            edges = _edges(_common(candidate, face))
            if not edges:
                raise ValueError("no line segment inside face")

            for edge in edges:
                start, end = _end_points(edge)
                record = {"z": z, "edge": edge, "start": start, "end": end, "error": None}
                line_results.append(record)
                builder.Add(compound, edge)
        except Exception as exc:
            line_results.append({"z": z, "edge": None, "start": None, "end": None, "error": str(exc)})

    result["z_lines"] = line_results
    return line_results


def add_capsule_holes_to_y_plane_result(
    result: dict,
    centers: Iterable[Tuple[float, float]],
    capsule_length: float,
    capsule_radius: float,
) -> List[dict]:
    require_occ()
    if result.get("face") is None or result.get("boundary_wire") is None:
        raise ValueError("result has no face boundary")
    if capsule_length <= capsule_radius * 2.0:
        raise ValueError("capsule_length must be greater than 2 * capsule_radius")

    holes = []
    wires = []
    for center_x, center_z in centers:
        record = {
            "center": (center_x, center_z),
            "length": capsule_length,
            "radius": capsule_radius,
            "wire": None,
            "error": None,
        }
        holes.append(record)
        try:
            if center_x - capsule_length / 2.0 < result["xmin"] or center_x + capsule_length / 2.0 > result["xmax"]:
                raise ValueError("capsule hole exceeds x bounds")
            if center_z - capsule_radius < 0.0 or center_z + capsule_radius > result["z_max"]:
                raise ValueError("capsule hole exceeds z bounds")
            wire = _capsule_wire(center_x, result["y"], center_z, capsule_length, capsule_radius)
            record["wire"] = wire
            wires.append(wire)
        except Exception as exc:
            record["error"] = str(exc)

    if not any(hole["error"] for hole in holes):
        face = result["face"]
        for hole in holes:
            try:
                hole_face = _face_from_wire(hole["wire"], result["y"], "failed to build capsule face")
                face = _cut(face, hole_face)
            except Exception as exc:
                hole["error"] = str(exc)
                break
        if not any(hole["error"] for hole in holes):
            result["face"] = face

    result["capsule_holes"] = holes
    return holes

def export_iges(shape, path):
    writer = IGESControl_Writer()
    Interface_Static.SetCVal("write.iges.unit", "MM")

    writer.AddShape(shape)
    if writer.Write(path) in (False, 0):
        raise RuntimeError("igs fail")

def _make_face(shape, y, xmin, xmax, z_low, z_max, tol):
    if xmin >= xmax:
        raise ValueError("xmin must be less than xmax")
    if z_low >= z_max:
        raise ValueError("z_low must be less than z_max")

    clipping_face = _face(
        [
            _line((xmin, y, z_low), (xmax, y, z_low)),
            _line((xmax, y, z_low), (xmax, y, z_max)),
            _line((xmax, y, z_max), (xmin, y, z_max)),
            _line((xmin, y, z_max), (xmin, y, z_low)),
        ],
        y,
        "failed to build clipping face",
    )
    section_shape = _section(shape, clipping_face)
    
    # export_iges(section_shape,f'debug{y}.igs')
    print(type(section_shape))

    bottom_edges = _edges(section_shape)
    bottom_edges = _dedupe_edges(bottom_edges, 1)
    if not bottom_edges:
        raise ValueError("no section curve found")
    # print('before order')
    # for i, edge in enumerate(bottom_edges):
    #     start, end = _end_points(edge)
    #     print(i, "start:", start, "end:", end)
    # print(xmin,xmax)


    # print(len(bottom_edges))
    # bottom_edges, bottom_points, left, right = _order(bottom_edges, xmin, xmax, max(tol * 1000.0, 1))#todo
    bottom_edges, bottom_points, left, right = _order(bottom_edges, xmin, xmax, 1)
    



    builder = BRep_Builder()
    compound = TopoDS_Compound()
    builder.MakeCompound(compound)
    for edge in bottom_edges:
        builder.Add(compound, edge)
    # export_iges(compound, f'debug2{y}.igs')

    # print('after order')
    # for i, edge in enumerate(bottom_edges):
    #     start, end = _end_points(edge)
    #     print(i, "start:", start, "end:", end)
    # print(bottom_points)


    bottom_edges = [
        _line(bottom_points[i], bottom_points[i+1])
        for i in range(len(bottom_points) - 1)
    ]




    print('bottom_wire')
    bottom_wire = _wire(bottom_edges, "failed to build bottom wire")
    if get_bbox(bottom_wire)[5] > z_max + max(tol * 1000.0, 1e-5):
        raise ValueError("bottom curve is above z_max")

    left_top = (left[0], y, z_max)
    right_top = (right[0], y, z_max)
    boundary_edges = bottom_edges + [_line(right, right_top), _line(right_top, left_top), _line(left_top, left)]
    boundary_wire = _wire(boundary_edges, "failed to build closed y-plane wire")
    face = _face_from_wire(boundary_wire, y, "failed to build closed y-plane face")
    return face, bottom_wire, boundary_wire, [left, right, right_top, left_top], bottom_edges


def _common(a, b):
    common = BRepAlgoAPI_Common(a, b)
    common.Build()
    if hasattr(common, "IsDone") and not common.IsDone():
        raise ValueError("common operation failed")
    return common.Shape()


def _cut(a, b):
    cut = BRepAlgoAPI_Cut(a, b)
    cut.Build()
    if hasattr(cut, "IsDone") and not cut.IsDone():
        raise ValueError("cut operation failed")
    return cut.Shape()


def _capsule_wire(center_x, y, center_z, length, radius):
    half_straight = length / 2.0 - radius
    left_x = center_x - half_straight
    right_x = center_x + half_straight
    top_left = (left_x, y, center_z + radius)
    top_right = (right_x, y, center_z + radius)
    bottom_right = (right_x, y, center_z - radius)
    bottom_left = (left_x, y, center_z - radius)
    return _wire(
        [
            _line(top_left, top_right),
            _arc(top_right, (right_x + radius, y, center_z), bottom_right),
            _line(bottom_right, bottom_left),
            _arc(bottom_left, (left_x - radius, y, center_z), top_left),
        ],
        "failed to build capsule wire",
    )


def _section(shape, clipping_face):
    try:
        section = BRepAlgoAPI_Section(shape, clipping_face, False)
    except TypeError:
        section = BRepAlgoAPI_Section(shape, clipping_face)
    for name, value in (("ComputePCurveOn1", False), ("ComputePCurveOn2", False), ("Approximation", True)):
        if hasattr(section, name):
            getattr(section, name)(value)
    section.Build()
    if hasattr(section, "IsDone") and not section.IsDone():
        raise ValueError("section operation failed")
    return section.Shape()

def _dedupe_edges(edges, tol):
    result = []
    seen = set()

    for edge in edges:
        a, b = _end_points(edge)

        key_a = (
            round(a[0] / tol),
            round(a[1] / tol),
            round(a[2] / tol),
        )

        key_b = (
            round(b[0] / tol),
            round(b[1] / tol),
            round(b[2] / tol),
        )

        key = tuple(sorted([key_a, key_b]))

        if key in seen:
            continue

        seen.add(key)
        result.append(edge)

    return result


def _order(edges, xmin, xmax, tol):
    groups = []
    segments = []
    for edge in edges:
        start, end = _end_points(edge)
        print("start",start,"end",end)
        if _distance(start, end) <= tol:
            print("_distance",_distance(start, end), tol)
            continue
        start_group = _group(groups, start, tol)
        end_group = _group(groups, end, tol)
        if start_group == end_group:
            raise ValueError("section curve contains a closed or degenerate edge")
        index = len(segments)
        groups[start_group]["edges"].append(index)
        groups[end_group]["edges"].append(index)
        segments.append((edge, start_group, end_group))
    print("groups",groups)
    open_groups = [index for index, group in enumerate(groups) if len(group["edges"]) == 1]
    if not segments or len(open_groups) != 2 or any(len(group["edges"]) > 2 for group in groups):
        raise ValueError("section result is not one continuous bottom curve")

    left = [index for index in open_groups if abs(groups[index]["point"][0] - xmin) <= tol]
    right = [index for index in open_groups if abs(groups[index]["point"][0] - xmax) <= tol]
    print("left",left,"right",right)
    if len(left) != 1 or len(right) != 1 or left == right:
        raise ValueError("bottom curve endpoints do not reach xmin and xmax")
    
    ordered_edges, ordered_points = _walk(segments, groups, left[0], right[0])
    return ordered_edges, ordered_points, groups[left[0]]["point"], groups[right[0]]["point"]


def _walk(segments, groups, start, end):
    ordered = []
    points = [groups[start]["point"]]
    used = set()
    current = start
    while current != end:
        candidates = [index for index in groups[current]["edges"] if index not in used]
        if len(candidates) != 1:
            raise ValueError("section result is not a single ordered curve")
        index = candidates[0]
        edge, a, b = segments[index]
        ordered.append(edge if a == current else _edge(edge.Reversed()))
        current = b if a == current else a

        points.append(groups[current]["point"])
        used.add(index)
    if len(used) != len(segments):
        raise ValueError("section result contains disconnected curves")
    return ordered, points


def _edges(shape):
    result = []
    explorer = TopExp_Explorer(shape, TopAbs_EDGE)
    while explorer.More():
        result.append(_edge(explorer.Current()))
        # result.append(explorer.Current())
        explorer.Next()
    return result


def _face(edges, y, error):
    wire = _wire(edges, error)
    return _face_from_wire(wire, y, error)


def _face_from_wire(wire, y, error):
    try:
        maker = BRepBuilderAPI_MakeFace(_plane(y), wire, True)
    except TypeError:
        maker = BRepBuilderAPI_MakeFace(wire)
    if hasattr(maker, "IsDone") and not maker.IsDone():
        raise ValueError(error)
    face = maker.Face()
    if hasattr(face, "IsNull") and face.IsNull():
        raise ValueError(error)
    return face


def _wire(edges, error):
    maker = BRepBuilderAPI_MakeWire()
    for i, edge in enumerate(edges):
        maker.Add(edge)
        # print(i, maker.IsDone(), maker.Error())



    if hasattr(maker, "IsDone") and not maker.IsDone():
        raise ValueError(error)
    return maker.Wire()


def _line(a: Point, b: Point):
    return BRepBuilderAPI_MakeEdge(_point(a), _point(b)).Edge()


def _arc(a: Point, b: Point, c: Point):
    return BRepBuilderAPI_MakeEdge(GC_MakeArcOfCircle(_point(a), _point(b), _point(c)).Value()).Edge()


def _end_points(edge):
    vertices = []
    explorer = TopExp_Explorer(edge, TopAbs_VERTEX)
    while explorer.More():
        vertices.append(_vertex(explorer.Current()))
        explorer.Next()
    if len(vertices) < 2:
        raise ValueError("section edge has fewer than two vertices")
    return _coords(_vertex_point(vertices[0])), _coords(_vertex_point(vertices[-1]))


def _vertex_point(vertex):
    if BRep_Tool is not None and hasattr(BRep_Tool, "Pnt"):
        return BRep_Tool.Pnt(vertex)
    if BRep_Tool_Pnt is not None:
        return BRep_Tool_Pnt(vertex)
    raise RuntimeError("Cannot read OCC vertex point with this pythonocc-core version")


def _group(groups, point, tol):
    for index, group in enumerate(groups):
        if _distance(group["point"], point) <= tol:
            return index
    groups.append({"point": point, "edges": []})
    return len(groups) - 1


def _point(point: Point):
    return gp_Pnt(point[0], point[1], point[2])


def _plane(y):
    return gp_Pln(gp_Pnt(0.0, y, 0.0), gp_Dir(0.0, 1.0, 0.0))


def _coords(point):
    return (point.X(), point.Y(), point.Z())


def _distance(a, b):
    return ((a[0] - b[0]) ** 2 + (a[1] - b[1]) ** 2 + (a[2] - b[2]) ** 2) ** 0.5


def main(shape_iges_path: str) -> None:
    _compound, results = make_y_plane_faces_from_igs(
        shape_iges_path,
        [(0, 77700.0, 334800.0)],
        z_max=2380.0,
    )

    if results[0]["error"]:
        raise RuntimeError(results[0]["error"])

    holes = add_capsule_holes_to_y_plane_result(
        results[0],
        centers=[(196000.0, 1200.0), (202000.0, 1200.0)],
        capsule_length=3000.0,
        capsule_radius=250.0,
    )
    errors = [hole["error"] for hole in holes if hole["error"]]
    if errors:
        raise RuntimeError("; ".join(errors))

    builder = BRep_Builder()
    compound = TopoDS_Compound()
    builder.MakeCompound(compound)
    builder.Add(compound, results[0]["face"])

    lines = add_z_lines_to_y_plane_result(
        results[0],
        [800.0, 1200.0, 1600.0],
        compound,
    )

    errors = [line["error"] for line in lines if line["error"]]
    if errors:
        raise RuntimeError("; ".join(errors))

    output_path = "panel_with_z_lines_and_capsule_holes.igs"
    export_iges(compound, output_path)
    print("IGES written to {}".format(output_path))


if __name__ == "__main__":
    import argparse

    parser = argparse.ArgumentParser()
    parser.add_argument("shape_iges_path", help="船壳 IGES 文件路径")
    main(parser.parse_args().shape_iges_path)


# 0 start: (77700.0, -1.3289697818631651e-10, 3.2929326804830474e-05) end: (297900.0, -5.063157005e-09, 3.534565618e-05)
# 1 start: (333000.0, 0.0, 0.0) end: (334800.0, -2.2869730796998966e-05, 0.0002686543422141898)
# 2 start: (327516.0, 0.0, 2380.0000000000127) end: (329908.0, 0.0, 2380.0000000000127)
# 3 start: (323012.0, 0.0, 2380.0000000000127) end: (325404.0, 0.0, 2380.0000000000127)
# 4 start: (301500.0, 0.0, 2.1348309085000002e-05) end: (297900.0, -2.5315785025e-09, -6.4265531399999994e-06)
# 5 start: (309243.591, 0.0, 0.0) end: (301500.0, 0.0, 2.1348309085000002e-05)
# 6 start: (333000.0, 0.0, 0.0) end: (326250.0, 0.0, 0.0)
# 7 start: (326250.0, 0.0, 0.0) end: (316728.699, 0.0, 0.0)
# 8 start: (316728.699, 0.0, 0.0) end: (309243.591, 0.0, 0.0)
