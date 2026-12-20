import math

from OCC.Core.IGESControl import IGESControl_Reader, IGESControl_Writer
from OCC.Core.TopExp import TopExp_Explorer, topexp
from OCC.Core.TopAbs import (
    TopAbs_EDGE,
    TopAbs_FACE,
    TopAbs_WIRE,
    TopAbs_FORWARD,
    TopAbs_REVERSED,
)
from OCC.Core.BRep import BRep_Tool
from OCC.Core.BRepTools import breptools, BRepTools_WireExplorer
from OCC.Core.BRepBuilderAPI import (
    BRepBuilderAPI_MakeEdge,
    BRepBuilderAPI_MakeVertex,
    BRepBuilderAPI_MakeWire,
    BRepBuilderAPI_MakeFace,
)
from OCC.Core.BRepCheck import BRepCheck_Analyzer
from OCC.Core.BRepAdaptor import BRepAdaptor_Curve, BRepAdaptor_Surface
from OCC.Core.BRepGProp import brepgprop
from OCC.Core.GProp import GProp_GProps
from OCC.Core.GeomAbs import GeomAbs_Plane
from OCC.Core.GeomAPI import GeomAPI_ProjectPointOnCurve
from OCC.Core.TopoDS import topods
from OCC.Core.BOPAlgo import BOPAlgo_Splitter
from OCC.Core.TopTools import TopTools_ListOfShape, TopTools_ListIteratorOfListOfShape
from collections import defaultdict

TOL = 1e-6
BOUNDARY_TOL = 1e-3


# =========================================================
# 基础工具
# =========================================================

def pnt_equal(p1, p2, tol=TOL):
    return p1.Distance(p2) <= tol


def pnt_key(p):
    return (round(p.X(), 6), round(p.Y(), 6), round(p.Z(), 6))


def edge_endpoint_vertices(edge):
    """Return traversal-aware TopoDS endpoint vertices."""
    edge = topods.Edge(edge)
    v1 = topexp.FirstVertex(edge, True)
    v2 = topexp.LastVertex(edge, True)
    if v1.IsNull() or v2.IsNull():
        raise RuntimeError("Edge has a null endpoint vertex")
    return v1, v2


def edge_vertices(edge):
    # CumOri=True makes Reversed() swap the traversal endpoints as expected.
    v1, v2 = edge_endpoint_vertices(edge)
    p1 = BRep_Tool.Pnt(v1)
    p2 = BRep_Tool.Pnt(v2)
    return p1, p2


def vertex_tolerance(vertex):
    tolerance = BRep_Tool.Tolerance(vertex)
    if not math.isfinite(tolerance) or tolerance < 0.0:
        raise RuntimeError("Vertex has an invalid geometric tolerance")
    return max(TOL, tolerance)


def point_matches_vertex(point, vertex):
    return point.Distance(BRep_Tool.Pnt(vertex)) <= vertex_tolerance(vertex)


def vertices_compatible(vertex1, vertex2):
    if vertex1.IsSame(vertex2):
        return True
    tolerance = max(vertex_tolerance(vertex1), vertex_tolerance(vertex2))
    return BRep_Tool.Pnt(vertex1).Distance(BRep_Tool.Pnt(vertex2)) <= tolerance


def print_point(p):
    return f"({p.X():.6f},{p.Y():.6f},{p.Z():.6f})"


def debug_edge(e, name):
    p1, p2 = edge_vertices(e)
    print(name)
    print(" start:", print_point(p1))
    print(" end  :", print_point(p2))

def _shape_list_to_edges(shapes):
    edges = []
    iterator = TopTools_ListIteratorOfListOfShape(shapes)
    while iterator.More():
        shape = iterator.Value()
        if shape.ShapeType() == TopAbs_EDGE:
            edges.append(topods.Edge(shape))
        iterator.Next()
    return edges


def _unique_edges(edges):
    result = []
    for edge in edges:
        edge = topods.Edge(edge)
        if not any(edge.IsSame(existing) for existing in result):
            result.append(edge)
    return result


def _splitter_images(splitter, source_edge):
    images_map = splitter.Images()
    if images_map.IsBound(source_edge):
        images = _shape_list_to_edges(images_map.Find(source_edge))
        if images:
            return images
    modified = _shape_list_to_edges(splitter.Modified(source_edge))
    if modified:
        return modified
    if not splitter.IsDeleted(source_edge):
        return [topods.Edge(source_edge)]
    return []


def _splitter_origins(splitter, result_edge):
    origins_map = splitter.Origins()
    if not origins_map.IsBound(result_edge):
        return []
    return _shape_list_to_edges(origins_map.Find(result_edge))


def remove_overlap_with_splitter(edge_list1, edge_list2):
    """Split both groups and remove only cross-group same-domain fragments."""
    group1 = [topods.Edge(edge) for edge in edge_list1]
    group2 = [topods.Edge(edge) for edge in edge_list2]
    if not group1 or not group2:
        raise RuntimeError("Cannot build a candidate from an empty edge group")

    splitter = BOPAlgo_Splitter()
    shapes = TopTools_ListOfShape()
    for edge in group1 + group2:
        shapes.Append(edge)

    splitter.SetArguments(shapes)
    splitter.SetNonDestructive(True)
    splitter.SetToFillHistory(True)
    splitter.SetFuzzyValue(TOL)
    splitter.Perform()
    if splitter.HasErrors():
        raise RuntimeError("BOPAlgo_Splitter failed while rebuilding a face")

    explorer = TopExp_Explorer(splitter.Shape(), TopAbs_EDGE)
    split_edges = []
    while explorer.More():
        split_edges.append(topods.Edge(explorer.Current()))
        explorer.Next()
    split_edges = _unique_edges(split_edges)
    if not split_edges:
        raise RuntimeError("Splitter produced no candidate edges")

    group1_sources = [
        (source, _splitter_images(splitter, source)) for source in group1
    ]
    group2_sources = [
        (source, _splitter_images(splitter, source)) for source in group2
    ]
    atom_origins = [
        (edge, _splitter_origins(splitter, edge)) for edge in split_edges
    ]

    def source_is_covered(source, images):
        return any(
            any(edge.IsSame(image) for image in images)
            or any(origin.IsSame(source) for origin in origins)
            for edge, origins in atom_origins
        )

    for source, images in group1_sources + group2_sources:
        if not source_is_covered(source, images):
            raise RuntimeError("Splitter history did not cover every source edge")

    final_edges = []
    for edge, origins in atom_origins:
        in_group1 = any(
            edge.IsSame(image)
            for _, images in group1_sources
            for image in images
        ) or any(
            origin.IsSame(source) for origin in origins for source in group1
        )
        in_group2 = any(
            edge.IsSame(image)
            for _, images in group2_sources
            for image in images
        ) or any(
            origin.IsSame(source) for origin in origins for source in group2
        )
        if not in_group1 and not in_group2:
            raise RuntimeError("Splitter history lost a candidate edge source")
        if in_group1 != in_group2:
            final_edges.append(edge)

    final_edges = _unique_edges(final_edges)
    # if not final_edges:
    #     raise RuntimeError("Chain/boundary normalization removed the full contour")
    return final_edges
# =========================================================
# Face面积
# =========================================================

def face_area(face):
    props = GProp_GProps()
    brepgprop.SurfaceProperties(face, props)
    return abs(props.Mass())


# =========================================================
# 读取IGES
# =========================================================

def read_all_faces(file):

    reader = IGESControl_Reader()

    if reader.ReadFile(file) != 1:
        raise RuntimeError("Failed to read IGES")

    reader.TransferRoots()

    shape = reader.OneShape()

    faces = []

    exp = TopExp_Explorer(shape, TopAbs_FACE)

    while exp.More():
        faces.append(topods.Face(exp.Current()))
        exp.Next()
    # 提取所有 Edges
    edges = []
    exp_edge = TopExp_Explorer(shape, TopAbs_EDGE)
    while exp_edge.More():
        edges.append(topods.Edge(exp_edge.Current()))
        exp_edge.Next()

    print("Faces loaded:", len(faces))
    print("Edges loaded:", len(edges))

    return faces, edges

def read_edges(file):

    reader = IGESControl_Reader()

    if reader.ReadFile(file) != 1:
        raise RuntimeError("Failed to read IGES")

    reader.TransferRoots()

    shape = reader.OneShape()

    edges = []

    exp = TopExp_Explorer(shape, TopAbs_EDGE)

    while exp.More():
        edges.append(topods.Edge(exp.Current()))
        exp.Next()

    print("Edges loaded:", len(edges))

    return edges


# =========================================================
# edges → chains
# =========================================================

def split_edges_to_chains(edges):

    # vertex -> edges adjacency
    vertex_edges = defaultdict(list)

    for e in edges:

        p1,p2 = edge_vertices(e)

        k1 = pnt_key(p1)
        k2 = pnt_key(p2)

        vertex_edges[k1].append(e)
        vertex_edges[k2].append(e)

    # 计算 degree
    degree = {k:len(v) for k,v in vertex_edges.items()}

    # 找端点
    endpoints = [k for k,d in degree.items() if d==1]

    chains = []

    used_edges = set()

    for ep in endpoints:

        current_vertex = ep
        chain = []

        while True:

            next_edge = None

            for e in vertex_edges[current_vertex]:

                if e not in used_edges:
                    next_edge = e
                    break

            if next_edge is None:
                break

            used_edges.add(next_edge)

            p1,p2 = edge_vertices(next_edge)

            k1 = pnt_key(p1)
            k2 = pnt_key(p2)

            if current_vertex == k1:
                chain.append(next_edge)
                current_vertex = k2
            else:
                chain.append(next_edge.Reversed())
                current_vertex = k1

        if chain:
            chains.append(chain)

    # 检查未使用 edge（可能是闭环）
    for e in edges:

        if e not in used_edges:

            chain=[e]
            used_edges.add(e)

            p1,p2 = edge_vertices(e)

            start = pnt_key(p1)
            current = pnt_key(p2)

            while current != start:

                found=False

                for ne in vertex_edges[current]:

                    if ne not in used_edges:

                        used_edges.add(ne)

                        p1,p2 = edge_vertices(ne)

                        k1 = pnt_key(p1)
                        k2 = pnt_key(p2)

                        if current==k1:
                            chain.append(ne)
                            current=k2
                        else:
                            chain.append(ne.Reversed())
                            current=k1

                        found=True
                        break

                if not found:
                    raise RuntimeError("Closed chain broken")

            chains.append(chain)

    print("Chains detected:",len(chains))

    return chains


# =========================================================
# chain匹配face
# =========================================================
def detect_chain_endpoints(chain):
    degree = defaultdict(int)
    pmap = {}
    for e in chain:
        p1,p2 = edge_vertices(e)
        k1 = pnt_key(p1)
        k2 = pnt_key(p2)
        degree[k1] += 1
        degree[k2] += 1
        pmap[k1] = p1
        pmap[k2] = p2
    endpoints = []
    for k,d in degree.items():
        if d == 1:
            endpoints.append(pmap[k])
    if len(endpoints) != 2:
        raise RuntimeError(
            "Template chain must have exactly two open endpoints; got {}".format(
                len(endpoints)
            )
        )
    
    return endpoints[0], endpoints[1]


def _ordered_outer_boundary(face, require_single_wire=True):
    """Return the outer-wire edges in traversal order and orientation."""
    face = topods.Face(face)
    if face.IsNull() or not BRepCheck_Analyzer(face).IsValid():
        raise RuntimeError("Cannot inspect an invalid input face")

    wire_count = 0
    wire_explorer = TopExp_Explorer(face, TopAbs_WIRE)
    while wire_explorer.More():
        wire_count += 1
        wire_explorer.Next()
    if wire_count == 0:
        raise RuntimeError("Face has no boundary wire")
    if require_single_wire and wire_count != 1:
        raise RuntimeError("Only faces with one outer wire and no holes are supported")

    outer = breptools.OuterWire(face)
    if outer.IsNull():
        raise RuntimeError("Face has no outer wire")

    expected_edge_count = 0
    edge_explorer = TopExp_Explorer(outer, TopAbs_EDGE)
    while edge_explorer.More():
        expected_edge_count += 1
        edge_explorer.Next()

    boundary = []
    explorer = BRepTools_WireExplorer(outer, face)
    while explorer.More():
        edge = topods.Edge(explorer.Current())
        current_vertex = explorer.CurrentVertex()
        if current_vertex.IsNull():
            raise RuntimeError("Outer-wire edge has no traversal vertex")

        first_vertex, last_vertex = edge_endpoint_vertices(edge)
        if current_vertex.IsSame(first_vertex):
            boundary.append(edge)
        elif current_vertex.IsSame(last_vertex):
            boundary.append(topods.Edge(edge.Reversed()))
        elif vertices_compatible(current_vertex, first_vertex) and not vertices_compatible(
            current_vertex, last_vertex
        ):
            boundary.append(edge)
        elif vertices_compatible(current_vertex, last_vertex) and not vertices_compatible(
            current_vertex, first_vertex
        ):
            boundary.append(topods.Edge(edge.Reversed()))
        else:
            raise RuntimeError("Cannot orient an outer-wire edge")
        explorer.Next()

    if not boundary:
        raise RuntimeError("Face outer wire is empty")
    if len(boundary) != expected_edge_count:
        raise RuntimeError(
            "WireExplorer returned {} of {} outer-boundary edges".format(
                len(boundary), expected_edge_count
            )
        )
    if len(_unique_edges(boundary)) != len(boundary):
        raise RuntimeError("Face outer wire contains a duplicate TopoDS edge")

    for index, edge in enumerate(boundary):
        _, edge_end = edge_endpoint_vertices(edge)
        next_start, _ = edge_endpoint_vertices(
            boundary[(index + 1) % len(boundary)]
        )
        if not vertices_compatible(edge_end, next_start):
            raise RuntimeError("Face outer wire is not a continuous closed cycle")
    return boundary


def _project_point_to_edge(point, edge):
    curve, first, last = BRep_Tool.Curve(topods.Edge(edge))
    if curve is None or not (math.isfinite(first) and math.isfinite(last)):
        return None
    if first >= last:
        return None

    first_point = curve.Value(first)
    last_point = curve.Value(last)
    candidates = [
        (first, first_point, point.Distance(first_point)),
        (last, last_point, point.Distance(last_point)),
    ]

    projector = GeomAPI_ProjectPointOnCurve(point, curve, first, last)
    if projector.NbPoints() > 0:
        parameter = projector.LowerDistanceParameter()
        if math.isfinite(parameter):
            projected_point = curve.Value(parameter)
            candidates.append(
                (parameter, projected_point, point.Distance(projected_point))
            )
    return min(candidates, key=lambda candidate: candidate[2])


def _locate_boundary_point(boundary, point, label):
    """Return edge/parameter/point/distance/vertex-kind/allowed-gap data."""
    candidates = []
    for index, edge in enumerate(boundary):
        projection = _project_point_to_edge(point, edge)
        if projection is None:
            continue
        parameter, projected_point, distance = projection
        if distance <= BOUNDARY_TOL:
            candidates.append((index, parameter, projected_point, distance))

    if not candidates:
        return None

    best_distance = min(candidate[3] for candidate in candidates)
    nearest = [
        candidate
        for candidate in candidates
        if candidate[3] <= best_distance + TOL
    ]

    normalized = []
    for candidate in nearest:
        vertex_matches = []
        for index, edge in enumerate(boundary):
            edge_start_vertex, _ = edge_endpoint_vertices(edge)
            if point_matches_vertex(candidate[2], edge_start_vertex):
                vertex_matches.append((index, edge_start_vertex))
        if len(vertex_matches) > 1:
            raise RuntimeError("{} matches multiple boundary vertices".format(label))
        if vertex_matches:
            vertex_index, vertex = vertex_matches[0]
            normalized.append(
                (
                    ("vertex", vertex_index),
                    (
                        vertex_index,
                        None,
                        BRep_Tool.Pnt(vertex),
                        candidate[3],
                        True,
                        BOUNDARY_TOL + vertex_tolerance(vertex),
                    ),
                )
            )
        else:
            normalized.append(
                (
                    ("edge", candidate[0]),
                    (
                        candidate[0],
                        candidate[1],
                        candidate[2],
                        candidate[3],
                        False,
                        BOUNDARY_TOL + TOL,
                    ),
                )
            )

    representatives = []
    for key, location in normalized:
        duplicate = False
        for existing_key, existing_location in representatives:
            if key == existing_key and (
                key[0] == "vertex"
                or location[2].Distance(existing_location[2]) <= TOL
            ):
                duplicate = True
                break
        if not duplicate:
            representatives.append((key, location))

    if len(representatives) != 1:
        raise RuntimeError(
            "{} has multiple equally near outer-boundary locations".format(label)
        )
    location = list(representatives[0][1])
    location[3] = best_distance
    return tuple(location)


def _chain_lies_on_face_plane(chain, face):
    surface = BRepAdaptor_Surface(face, True)
    if surface.GetType() != GeomAbs_Plane:
        return False

    plane = surface.Plane()
    for edge in chain:
        curve = BRepAdaptor_Curve(topods.Edge(edge))
        first = curve.FirstParameter()
        last = curve.LastParameter()
        if not (math.isfinite(first) and math.isfinite(last)):
            return False
        for parameter in (first, (first + last) * 0.5, last):
            if plane.Distance(curve.Value(parameter)) > BOUNDARY_TOL:
                return False
    return True


def _face_endpoint_locations(face, start, end, strict=True):
    try:
        boundary = _ordered_outer_boundary(
            face, require_single_wire=strict
        )
    except RuntimeError:
        if strict:
            raise
        return None
    start_error = None
    end_error = None
    try:
        start_location = _locate_boundary_point(boundary, start, "chain start")
    except RuntimeError as error:
        start_location = None
        start_error = error
    try:
        end_location = _locate_boundary_point(boundary, end, "chain end")
    except RuntimeError as error:
        end_location = None
        end_error = error

    # An ambiguity on one endpoint is irrelevant if the other endpoint misses
    # this face completely. It must remain an error for a possible candidate.
    if (
        (start_location is None and start_error is None)
        or (end_location is None and end_error is None)
    ):
        return None
    if start_error is not None or end_error is not None:
        messages = [
            str(error) for error in (start_error, end_error) if error is not None
        ]
        raise RuntimeError("; ".join(messages))
    if pnt_equal(start_location[2], end_location[2], BOUNDARY_TOL):
        raise RuntimeError("Chain endpoints collapse to one boundary location")
    return boundary, start_location, end_location


def chain_match_face(chain, faces):
    start, end = detect_chain_endpoints(chain)
    matches = []
    ambiguous_faces = []

    for face_index, face in enumerate(faces):
        if not _chain_lies_on_face_plane(chain, face):
            continue
        try:
            locations = _face_endpoint_locations(face, start, end, strict=False)
        except RuntimeError as error:
            ambiguous_faces.append((face_index, str(error)))
            continue
        if locations is not None:
            _, start_location, end_location = locations
            matches.append(
                (
                    max(start_location[3], end_location[3]),
                    start_location[3] + end_location[3],
                    face_index,
                    face,
                )
            )

    if ambiguous_faces:
        raise RuntimeError(
            "Chain has ambiguous face candidates: {}".format(ambiguous_faces)
        )
    if not matches:
        return None
    matches.sort(key=lambda match: (match[0], match[1], match[2]))
    best = matches[0]
    tied = [
        match
        for match in matches
        if match[0] <= best[0] + TOL and match[1] <= best[1] + 2.0 * TOL
    ]
    if len(tied) > 1:
        raise RuntimeError(
            "Chain matches multiple faces: {}".format(
                [match[2] for match in tied]
            )
        )
    return best[3]


# =========================================================
# face重建
# =========================================================
# ------------------------------------------------
# Shoelace polygon area
# ------------------------------------------------
def polygon_area_xy(points):

    n = len(points)

    area = 0.0

    for i in range(n):

        x1 = points[i].X()
        y1 = points[i].Y()

        x2 = points[(i+1) % n].X()
        y2 = points[(i+1) % n].Y()

        area += x1 * y2 - x2 * y1

    return abs(area) * 0.5


# ------------------------------------------------
# face面积近似计算
# ------------------------------------------------
def face_area_approx(edges):

    pts = []

    for e in edges:

        p1, p2 = edge_vertices(e)

        if len(pts) == 0:
            pts.append(p1)

        pts.append(p2)

    # 打印调试信息
    '''print("polygon vertex count:", len(pts))

    for i,p in enumerate(pts):
        print(f"p{i}: ({p.X():.6f}, {p.Y():.6f}, {p.Z():.6f})")'''

    area = polygon_area_xy(pts)

    print("approx face area:", area)

    return area

from OCC.Core.Bnd import Bnd_Box
from OCC.Core.BRepBndLib import brepbndlib_Add

def get_bounding_box_area(face):
    box = Bnd_Box()
    brepbndlib_Add(face, box)
    if box.IsVoid() or box.IsOpen():
        raise RuntimeError("Cannot compare a void or open face bounding box")
    xmin, ymin, _, xmax, ymax, _ = box.Get()
    values = (xmin, ymin, xmax, ymax)
    if not all(math.isfinite(value) for value in values):
        raise RuntimeError("Cannot compare a non-finite face bounding box")
    area = (xmax - xmin) * (ymax - ymin)
    if not math.isfinite(area) or area <= 0.0:
        raise RuntimeError("Face has an invalid XY bounding-box area")
    return area


def _split_oriented_boundary_edge(edge, locations):
    """Split one boundary edge at all interior locations, preserving traversal."""
    if not locations:
        return [edge]

    curve, first, last = BRep_Tool.Curve(topods.Edge(edge))
    if curve is None or not (math.isfinite(first) and math.isfinite(last)):
        raise RuntimeError("Cannot split a boundary edge without a finite curve range")
    if first >= last:
        raise RuntimeError("Boundary edge has an invalid curve parameter range")

    curve_first = curve.Value(first)
    curve_last = curve.Value(last)
    traversal_start, traversal_end = edge_vertices(edge)
    orientation = topods.Edge(edge).Orientation()
    if orientation == TopAbs_FORWARD:
        follows_curve_parameters = True
    elif orientation == TopAbs_REVERSED:
        follows_curve_parameters = False
    else:
        if (
            pnt_equal(traversal_start, curve_first, TOL)
            and pnt_equal(traversal_end, curve_last, TOL)
        ):
            follows_curve_parameters = True
        elif (
            pnt_equal(traversal_start, curve_last, TOL)
            and pnt_equal(traversal_end, curve_first, TOL)
        ):
            follows_curve_parameters = False
        else:
            raise RuntimeError("Boundary edge orientation does not match its curve range")

    split_parameters = []
    for location in locations:
        parameter = location[1]
        projected_point = location[2]
        if parameter is None:
            continue
        if (
            projected_point.Distance(curve_first) <= TOL
            or projected_point.Distance(curve_last) <= TOL
        ):
            continue
        if any(
            projected_point.Distance(curve.Value(existing)) <= TOL
            for existing in split_parameters
        ):
            continue
        split_parameters.append(parameter)

    if not split_parameters:
        return [edge]

    split_parameters.sort()
    parameters = [first] + split_parameters + [last]
    original_first_vertex = topexp.FirstVertex(topods.Edge(edge), False)
    original_last_vertex = topexp.LastVertex(topods.Edge(edge), False)
    if original_first_vertex.IsNull() or original_last_vertex.IsNull():
        raise RuntimeError("Boundary edge has a null curve-end vertex")
    split_vertices = []
    for parameter in split_parameters:
        vertex_builder = BRepBuilderAPI_MakeVertex(curve.Value(parameter))
        if not vertex_builder.IsDone():
            raise RuntimeError("Cannot build a shared boundary split vertex")
        split_vertices.append(vertex_builder.Vertex())
    vertices = [original_first_vertex] + split_vertices + [original_last_vertex]

    pieces = []
    for index in range(len(parameters) - 1):
        range_first = parameters[index]
        range_last = parameters[index + 1]
        edge_builder = BRepBuilderAPI_MakeEdge(
            curve,
            vertices[index],
            vertices[index + 1],
            range_first,
            range_last,
        )
        if not edge_builder.IsDone():
            raise RuntimeError("Failed to split an outer-boundary edge")
        piece = topods.Edge(edge_builder.Edge())
        if piece.IsNull():
            raise RuntimeError("Boundary split produced a null edge")
        properties = GProp_GProps()
        brepgprop.LinearProperties(piece, properties)
        length = abs(properties.Mass())
        if not math.isfinite(length) or length <= TOL:
            raise RuntimeError("Boundary split produced a degenerate segment")
        pieces.append(piece)

    if len(pieces) != len(split_parameters) + 1:
        raise RuntimeError("Boundary split produced a degenerate segment")
    if follows_curve_parameters:
        return pieces
    return [topods.Edge(piece.Reversed()) for piece in reversed(pieces)]


def _split_boundary_at_locations(boundary, start_location, end_location):
    grouped_locations = defaultdict(list)
    for location in (start_location, end_location):
        if not location[4]:
            grouped_locations[location[0]].append(location)

    split_boundary = []
    for index, edge in enumerate(boundary):
        split_boundary.extend(
            _split_oriented_boundary_edge(edge, grouped_locations.get(index, []))
        )

    for index, edge in enumerate(split_boundary):
        _, edge_end = edge_endpoint_vertices(edge)
        next_start, _ = edge_endpoint_vertices(
            split_boundary[(index + 1) % len(split_boundary)]
        )
        if not vertices_compatible(edge_end, next_start):
            raise RuntimeError("Split outer boundary is not a closed cycle")
    return split_boundary


def _boundary_index_for_point(boundary, point, label):
    matches = []
    for index, edge in enumerate(boundary):
        edge_start, _ = edge_endpoint_vertices(edge)
        if point_matches_vertex(point, edge_start):
            matches.append(index)
    if len(matches) != 1:
        raise RuntimeError(
            "{} must match exactly one split-boundary vertex; got {}".format(
                label, len(matches)
            )
        )
    return matches[0]


def _cycle_slice(edges, start_index, end_index):
    if start_index == end_index:
        raise RuntimeError("Boundary paths cannot have identical endpoints")
    result = []
    index = start_index
    while index != end_index:
        result.append(edges[index])
        index = (index + 1) % len(edges)
        if len(result) > len(edges):
            raise RuntimeError("Boundary path traversal did not terminate")
    return result


def _extend_chain_to_boundary(chain, start, end, start_location, end_location):
    """Close sub-tolerance upstream gaps without changing existing chain edges."""
    extended = [topods.Edge(edge) for edge in chain]
    for label, endpoint, location in (
        ("start", start, start_location),
        ("end", end, end_location),
    ):
        boundary_point = location[2]
        allowed_gap = location[5]
        gap = endpoint.Distance(boundary_point)
        if gap <= TOL:
            continue
        if gap > allowed_gap:
            raise RuntimeError("Chain {} is too far from the face boundary".format(label))
        edge_builder = BRepBuilderAPI_MakeEdge(endpoint, boundary_point)
        if not edge_builder.IsDone():
            raise RuntimeError("Cannot close the chain {} boundary gap".format(label))
        extended.append(topods.Edge(edge_builder.Edge()))
    return extended


def _order_closed_edges(edges, label):
    remaining = [topods.Edge(edge) for edge in edges]
    if not remaining:
        raise RuntimeError("{} is empty".format(label))
    if len(_unique_edges(remaining)) != len(remaining):
        raise RuntimeError("{} contains a duplicate TopoDS edge".format(label))

    first_edge = remaining.pop(0)
    ordered = [first_edge]
    loop_start_vertex, current_vertex = edge_endpoint_vertices(first_edge)

    while remaining:
        topological_candidates = []
        tolerance_candidates = []
        for index, edge in enumerate(remaining):
            v1, v2 = edge_endpoint_vertices(edge)
            if current_vertex.IsSame(v1):
                topological_candidates.append((index, edge))
            elif current_vertex.IsSame(v2):
                topological_candidates.append(
                    (index, topods.Edge(edge.Reversed()))
                )
            elif vertices_compatible(current_vertex, v1):
                tolerance_candidates.append((index, edge))
            elif vertices_compatible(current_vertex, v2):
                tolerance_candidates.append(
                    (index, topods.Edge(edge.Reversed()))
                )

        candidates = topological_candidates or tolerance_candidates

        if len(candidates) != 1:
            raise RuntimeError(
                "{} is disconnected or branches at a vertex ({} choices)".format(
                    label, len(candidates)
                )
            )
        index, oriented_edge = candidates[0]
        remaining.pop(index)
        ordered.append(oriented_edge)
        _, current_vertex = edge_endpoint_vertices(oriented_edge)

    if not vertices_compatible(current_vertex, loop_start_vertex):
        raise RuntimeError("{} is not closed".format(label))
    return ordered


def _build_face_from_edges(edges, source_face, label):
    if BRepAdaptor_Surface(source_face, True).GetType() != GeomAbs_Plane:
        raise RuntimeError("{} source face is not planar".format(label))

    ordered_edges = _order_closed_edges(edges, label)
    wire_builder = BRepBuilderAPI_MakeWire()
    for edge in ordered_edges:
        wire_builder.Add(edge)
        if not wire_builder.IsDone():
            raise RuntimeError("{} rejected an edge while building its wire".format(label))

    wire = wire_builder.Wire()
    if wire.IsNull() or not BRepCheck_Analyzer(wire).IsValid():
        raise RuntimeError("{} produced an invalid wire".format(label))
    edge_count = 0
    explorer = TopExp_Explorer(wire, TopAbs_EDGE)
    while explorer.More():
        edge_count += 1
        explorer.Next()
    if edge_count != len(ordered_edges):
        raise RuntimeError("{} dropped one or more input edges".format(label))

    face_builder = BRepBuilderAPI_MakeFace(
        BRep_Tool.Surface(source_face), wire, True
    )
    if not face_builder.IsDone():
        raise RuntimeError("{} failed to build a face".format(label))
    result = face_builder.Face()
    if result.IsNull() or not BRepCheck_Analyzer(result).IsValid():
        raise RuntimeError("{} produced an invalid face".format(label))
    area = face_area(result)
    if not math.isfinite(area) or area <= 0.0:
        raise RuntimeError("{} produced a zero or non-finite area".format(label))
    return result


def _preserve_face_orientation(candidate, source_face):
    if candidate.Orientation() == source_face.Orientation():
        return candidate
    candidate = topods.Face(candidate.Reversed())
    if candidate.Orientation() != source_face.Orientation():
        raise RuntimeError("Cannot preserve the source face orientation")
    return candidate


def rebuild_face(face, chain):
    start, end = detect_chain_endpoints(chain)
    locations = _face_endpoint_locations(face, start, end)
    if locations is None:
        raise RuntimeError("Chain endpoints are not on the matched face outer boundary")

    boundary, start_location, end_location = locations
    start_on_boundary = start_location[2]
    end_on_boundary = end_location[2]
    boundary = _split_boundary_at_locations(
        boundary, start_location, end_location
    )
    chain = _extend_chain_to_boundary(
        chain, start, end, start_location, end_location
    )

    i_start = _boundary_index_for_point(
        boundary, start_on_boundary, "chain start"
    )
    i_end = _boundary_index_for_point(boundary, end_on_boundary, "chain end")
    if i_start == i_end:
        raise RuntimeError("Chain endpoints collapse to one split-boundary vertex")

    print("boundary edge count:", len(boundary))
    print("start edge:", i_start)
    print("end edge:", i_end)

    path1 = _cycle_slice(boundary, i_start, i_end)
    path2 = _cycle_slice(boundary, i_end, i_start)
    if not path1 or not path2:
        raise RuntimeError("The outer boundary did not split into two paths")

    candidate1_edges = remove_overlap_with_splitter(chain, path1)
    candidate2_edges = remove_overlap_with_splitter(chain, path2)
    # face1 = _build_face_from_edges(candidate1_edges, face, "candidate face 1")
    # face2 = _build_face_from_edges(candidate2_edges, face, "candidate face 2")

    # area1=face_area(face1)
    # area2=face_area(face2)
    # area1 = face_area_approx(remove(chain,path1))
    # area2 = face_area_approx(remove(chain,path2))
    # area1 = get_bounding_box_area(face1)
    # area2 = get_bounding_box_area(face2)
    # print("face1 area:",area1)
    # print("face2 area:",area2)
    # print(start.Z())
    # return face1,face2,boundary
    face1 = None
    area1 = 0.0
    if candidate1_edges:
        face1 = _build_face_from_edges(
            candidate1_edges, face, "candidate face 1"
        )
        area1 = get_bounding_box_area(face1)

    face2 = None
    area2 = 0.0
    if candidate2_edges:
        face2 = _build_face_from_edges(
            candidate2_edges, face, "candidate face 2"
        )
        area2 = get_bounding_box_area(face2)

    if face1 is None and face2 is None:
        raise RuntimeError("Both candidate contours have zero logical area")
    if face1 is None:
        print("select face2")
        return _preserve_face_orientation(face2, face), boundary
    if face2 is None:
        print("select face1")
        return _preserve_face_orientation(face1, face), boundary

    area_tolerance = max(TOL * TOL, 1e-12 * max(area1, area2, 1.0))
    if abs(area1 - area2) <= area_tolerance:
        raise RuntimeError("The two candidate faces cannot be distinguished by XY bounds")

    if area1>area2:

        print("select face1")

        return _preserve_face_orientation(face1, face), boundary

    else:

        print("select face2")

        return _preserve_face_orientation(face2, face), boundary




# =========================================================
# 主流程
# =========================================================

def rebuild_all(step_file, edge_file, out_file):

    faces, edges_1 = read_all_faces(step_file)
    edges = read_edges(edge_file)

    chains = split_edges_to_chains(edges)

    face_used = set()

    result_faces = []

    for chain_index, chain in enumerate(chains):

        face = chain_match_face(chain, faces)

        if face is None:
            raise RuntimeError(
                "Chain {} cannot match a planar face: both endpoints must lie "
                "on the same outer boundary".format(chain_index)
            )

        if face in face_used:
            raise RuntimeError(
                "Chain {} matches a face already rebuilt by another chain; "
                "multi-chain splitting of one face is not supported".format(
                    chain_index
                )
            )

        print("Chain {} matched to face".format(chain_index))
        # rebuild_face(face,chain)

        new_face_1, boundary = rebuild_face(face,chain)
        # edges_1 = remove(edges_1, boundary)
        result_faces.append(new_face_1)
        # result_faces.append(new_face_2)

        face_used.add(face)

    for f in faces:

        if f not in face_used:
            result_faces.append(f)

    writer = IGESControl_Writer()

    for face_index, f in enumerate(result_faces):
        if not writer.AddShape(f):
            raise RuntimeError(
                "Failed to add result face {} to the IGES writer".format(
                    face_index
                )
            )
    # for e in edges_1:
    #     writer.AddShape(e)

    if not writer.Write(out_file):
        raise RuntimeError("Failed to write output IGES: {}".format(out_file))

    print("Output written:",out_file)


# =========================================================
# main
# =========================================================

if __name__ == "__main__":

    rebuild_all(
        "2_clean_faces.igs",
        "4_z_plane.igs",
        "5_refined_z_faces.igs"
    )
    '''rebuild_all(
        "maindeck_clipped.igs",
        "z_maindeck_fix_2.igs",
        "maindeck_withztemplate.igs"
    )'''
