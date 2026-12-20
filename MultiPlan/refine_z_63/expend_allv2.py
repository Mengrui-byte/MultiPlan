import math

from OCC.Core.IGESControl import IGESControl_Reader, IGESControl_Writer
from OCC.Core.TopExp import TopExp_Explorer, topexp
from OCC.Core.TopAbs import TopAbs_EDGE, TopAbs_FACE, TopAbs_WIRE
from OCC.Core.BRep import BRep_Tool
from OCC.Core.BRepTools import breptools, BRepTools_WireExplorer
from OCC.Core.BRepBuilderAPI import BRepBuilderAPI_MakeWire, BRepBuilderAPI_MakeFace
from OCC.Core.BRepCheck import BRepCheck_Analyzer
from OCC.Core.BRepAdaptor import BRepAdaptor_Curve, BRepAdaptor_Surface
from OCC.Core.BRepGProp import brepgprop
from OCC.Core.GProp import GProp_GProps
from OCC.Core.GeomAbs import GeomAbs_Plane
from OCC.Core.Bnd import Bnd_Box
from OCC.Core.BRepBndLib import brepbndlib_Add
from OCC.Core.TopoDS import topods
from OCC.Core.BOPAlgo import BOPAlgo_Splitter
from OCC.Core.TopTools import TopTools_ListOfShape, TopTools_ListIteratorOfListOfShape
from collections import defaultdict

TOL = 1e-3
AREA_REL_TOL = 1e-12


# =========================================================
# 基础工具
# =========================================================

def pnt_equal(p1, p2):
    return p1.Distance(p2) <= TOL


def edge_vertices(edge):
    edge = topods.Edge(edge)
    v1 = topexp.FirstVertex(edge, True)
    v2 = topexp.LastVertex(edge, True)
    p1 = BRep_Tool.Pnt(v1)
    p2 = BRep_Tool.Pnt(v2)
    return p1, p2


def print_point(p):
    return f"({p.X():.6f},{p.Y():.6f},{p.Z():.6f})"


def debug_edge(e, name):
    p1, p2 = edge_vertices(e)
    print(name)
    print(" start:", print_point(p1))
    print(" end  :", print_point(p2))

def reverse_edge(edge):
    return topods.Edge(edge.Reversed())


def reverse_edges(edges):
    return [reverse_edge(edge) for edge in reversed(edges)]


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
    images = _shape_list_to_edges(splitter.Modified(source_edge))
    if images:
        return images
    if not splitter.IsDeleted(source_edge):
        return [topods.Edge(source_edge)]
    return []


def _splitter_origins(splitter, result_edge):
    origins_map = splitter.Origins()
    if not origins_map.IsBound(result_edge):
        return []
    return _shape_list_to_edges(origins_map.Find(result_edge))


def remove_overlap_with_splitter(edge_list1, edge_list2):
    """拆分两组边，仅删除同时属于 chain 和 boundary 的片段。"""
    group1 = [topods.Edge(edge) for edge in edge_list1]
    group2 = [topods.Edge(edge) for edge in edge_list2]
    all_edges = group1 + group2
    if not group1 or not group2:
        raise RuntimeError("Cannot build a candidate from an empty chain or boundary path")

    splitter = BOPAlgo_Splitter()
    shapes = TopTools_ListOfShape()
    for e in all_edges:
        shapes.Append(e)

    splitter.SetNonDestructive(True)
    splitter.SetToFillHistory(True)
    splitter.SetFuzzyValue(TOL)
    splitter.SetArguments(shapes)
    splitter.Perform()
    if splitter.HasErrors():
        raise RuntimeError("BOPAlgo_Splitter failed while normalizing a candidate contour")
    if splitter.HasWarnings():
        raise RuntimeError("BOPAlgo_Splitter reported warnings for a candidate contour")

    result_shape = splitter.Shape()
    exp = TopExp_Explorer(result_shape, TopAbs_EDGE)
    split_edges = []
    while exp.More():
        split_edges.append(topods.Edge(exp.Current()))
        exp.Next()
    unique_split_edges = _unique_edges(split_edges)
    if len(unique_split_edges) != len(split_edges):
        raise RuntimeError("Splitter returned the same result edge more than once")
    split_edges = unique_split_edges
    if not split_edges:
        raise RuntimeError("Splitter produced no contour edges")

    group1_sources = []
    for source in group1:
        group1_sources.append((source, _splitter_images(splitter, source)))
    group2_sources = []
    for source in group2:
        group2_sources.append((source, _splitter_images(splitter, source)))

    # Merge forward and reverse history so exact same-domain edges keep both source labels.
    atom_origins = [(edge, _splitter_origins(splitter, edge)) for edge in split_edges]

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
            edge.IsSame(image) for _, images in group1_sources for image in images
        ) or any(origin.IsSame(source) for origin in origins for source in group1)
        in_group2 = any(
            edge.IsSame(image) for _, images in group2_sources for image in images
        ) or any(origin.IsSame(source) for origin in origins for source in group2)
        if not in_group1 and not in_group2:
            raise RuntimeError("Splitter history lost the source of a contour fragment")
        if in_group1 != in_group2:
            final_edges.append(edge)

    final_edges = _unique_edges(final_edges)
    if not final_edges:
        raise RuntimeError("Chain/path normalization removed the complete contour")
    return final_edges


def _edge_graph(edges, tol=TOL):
    """Build a tolerance-aware endpoint graph without relying on TopoDS hashing."""
    typed_edges = [topods.Edge(edge) for edge in edges]
    if not typed_edges:
        raise RuntimeError("Cannot build a graph from an empty edge list")
    if len(_unique_edges(typed_edges)) != len(typed_edges):
        raise RuntimeError("An edge occurs more than once in the same contour")

    points = []
    raw_pairs = []
    for edge in typed_edges:
        p1, p2 = edge_vertices(edge)
        if p1.Distance(p2) <= tol:
            raise RuntimeError("A zero-length edge cannot be part of a contour")
        raw_pairs.append((len(points), len(points) + 1))
        points.extend((p1, p2))

    parent = list(range(len(points)))

    def find(index):
        while parent[index] != index:
            parent[index] = parent[parent[index]]
            index = parent[index]
        return index

    def union(left, right):
        root_left = find(left)
        root_right = find(right)
        if root_left != root_right:
            parent[root_right] = root_left

    for left in range(len(points)):
        for right in range(left + 1, len(points)):
            if points[left].Distance(points[right]) <= tol:
                union(left, right)

    node_ids = {}
    nodes = []
    point_nodes = []
    for index, point in enumerate(points):
        root = find(index)
        if root not in node_ids:
            node_ids[root] = len(nodes)
            nodes.append(point)
        point_nodes.append(node_ids[root])

    edge_nodes = []
    adjacency = defaultdict(list)
    for edge_index, (left, right) in enumerate(raw_pairs):
        node_left = point_nodes[left]
        node_right = point_nodes[right]
        if node_left == node_right:
            raise RuntimeError("An edge collapses to one endpoint within tolerance")
        edge_nodes.append((node_left, node_right))
        adjacency[node_left].append(edge_index)
        adjacency[node_right].append(edge_index)

    return typed_edges, nodes, edge_nodes, adjacency


def _edge_components(adjacency, edge_nodes, edge_count):
    """Return connected components as lists of edge indices."""
    components = []
    seen = set()
    for seed in range(edge_count):
        if seed in seen:
            continue
        component = []
        stack = [seed]
        seen.add(seed)
        while stack:
            edge_index = stack.pop()
            component.append(edge_index)
            node_left, node_right = edge_nodes[edge_index]
            for node in (node_left, node_right):
                for adjacent in adjacency[node]:
                    if adjacent not in seen:
                        seen.add(adjacent)
                        stack.append(adjacent)
        components.append(sorted(component))
    return components


def _orient_graph_edge(edge, edge_nodes, edge_index, current_node):
    node_left, node_right = edge_nodes[edge_index]
    if node_left == current_node:
        return edge, node_right
    if node_right == current_node:
        return reverse_edge(edge), node_left
    raise RuntimeError("Graph edge is not incident to the current vertex")


def _node_sort_key(point):
    return (point.X(), point.Y(), point.Z())


def _validate_ordered_edges(edges, closed, label):
    if not edges:
        raise RuntimeError("{} is empty".format(label))
    for index in range(len(edges) - 1):
        _, end = edge_vertices(edges[index])
        start, _ = edge_vertices(edges[index + 1])
        if not pnt_equal(end, start):
            raise RuntimeError("{} is not continuous at edge {}".format(label, index))
    if closed:
        _, end = edge_vertices(edges[-1])
        start, _ = edge_vertices(edges[0])
        if not pnt_equal(end, start):
            raise RuntimeError("{} is not closed".format(label))


def _validate_graph_shape(edges, closed, label):
    typed_edges, nodes, edge_nodes, adjacency = _edge_graph(edges)
    degrees = {node: len(incident) for node, incident in adjacency.items()}
    components = _edge_components(adjacency, edge_nodes, len(typed_edges))
    if len(components) != 1:
        raise RuntimeError("{} contains {} disconnected components".format(label, len(components)))
    if closed:
        if any(degree != 2 for degree in degrees.values()):
            raise RuntimeError("{} is not a simple cycle (every vertex must have degree 2)".format(label))
    else:
        endpoints = [node for node, degree in degrees.items() if degree == 1]
        if len(endpoints) != 2 or any(degree not in (1, 2) for degree in degrees.values()):
            raise RuntimeError("{} is not a simple open chain".format(label))
    return typed_edges, nodes, edge_nodes, adjacency


def _order_open_edges(edges, label):
    typed_edges, nodes, edge_nodes, adjacency = _validate_graph_shape(edges, False, label)
    endpoints = [node for node, incident in adjacency.items() if len(incident) == 1]
    start_node = min(endpoints, key=lambda node: _node_sort_key(nodes[node]))
    end_node = endpoints[1] if endpoints[0] == start_node else endpoints[0]

    ordered = []
    used = set()
    current_node = start_node
    while True:
        candidates = [index for index in adjacency[current_node] if index not in used]
        if not candidates:
            break
        if len(candidates) != 1:
            raise RuntimeError("{} branches at a vertex".format(label))
        edge_index = candidates[0]
        oriented, next_node = _orient_graph_edge(
            typed_edges[edge_index], edge_nodes, edge_index, current_node
        )
        ordered.append(oriented)
        used.add(edge_index)
        current_node = next_node
        if current_node == end_node:
            break

    if len(used) != len(typed_edges) or current_node != end_node:
        raise RuntimeError("{} is disconnected or contains an unconsumed branch".format(label))
    _validate_ordered_edges(ordered, False, label)
    return ordered, nodes[start_node], nodes[end_node]


def _order_closed_edges(edges, label):
    typed_edges, nodes, edge_nodes, adjacency = _validate_graph_shape(edges, True, label)
    start_node = min(adjacency, key=lambda node: _node_sort_key(nodes[node]))
    first_index = min(
        adjacency[start_node],
        key=lambda index: _node_sort_key(
            nodes[edge_nodes[index][1] if edge_nodes[index][0] == start_node else edge_nodes[index][0]]
        ),
    )

    ordered = []
    used = set()
    current_node = start_node
    edge_index = first_index
    while True:
        if edge_index in used:
            break
        oriented, next_node = _orient_graph_edge(
            typed_edges[edge_index], edge_nodes, edge_index, current_node
        )
        ordered.append(oriented)
        used.add(edge_index)
        current_node = next_node
        if current_node == start_node:
            break
        candidates = [index for index in adjacency[current_node] if index not in used]
        if len(candidates) != 1:
            raise RuntimeError("{} does not form one simple closed cycle".format(label))
        edge_index = candidates[0]

    if current_node != start_node or len(used) != len(typed_edges):
        raise RuntimeError("{} contains more than one cycle or is not closed".format(label))
    _validate_ordered_edges(ordered, True, label)
    return ordered


def _count_edges(shape):
    explorer = TopExp_Explorer(shape, TopAbs_EDGE)
    count = 0
    while explorer.More():
        count += 1
        explorer.Next()
    return count


def _ordered_outer_boundary(face):
    face = topods.Face(face)
    if face.IsNull() or not BRepCheck_Analyzer(face).IsValid():
        raise RuntimeError("Cannot rebuild an invalid input face")
    wire_explorer = TopExp_Explorer(face, TopAbs_WIRE)
    wire_count = 0
    while wire_explorer.More():
        wire_count += 1
        wire_explorer.Next()
    if wire_count != 1:
        raise RuntimeError("Only a face with one outer wire and no holes is supported")

    outer = breptools.OuterWire(face)
    if outer.IsNull():
        raise RuntimeError("Face has no outer wire")
    expected_count = _count_edges(outer)
    if expected_count == 0:
        raise RuntimeError("Face outer wire is empty")

    boundary = []
    explorer = BRepTools_WireExplorer(outer, face)
    while explorer.More():
        edge = topods.Edge(explorer.Current())
        current_vertex = explorer.CurrentVertex()
        if current_vertex.IsNull():
            raise RuntimeError("WireExplorer returned an edge without a current vertex")
        current_point = BRep_Tool.Pnt(current_vertex)
        p1, p2 = edge_vertices(edge)
        if pnt_equal(current_point, p1):
            boundary.append(edge)
        elif pnt_equal(current_point, p2):
            boundary.append(reverse_edge(edge))
        else:
            raise RuntimeError("WireExplorer current vertex is not an edge endpoint")
        explorer.Next()

    if len(boundary) != expected_count:
        raise RuntimeError(
            "WireExplorer returned {} of {} outer-wire edges".format(len(boundary), expected_count)
        )
    _validate_ordered_edges(boundary, True, "face outer wire")
    _validate_graph_shape(boundary, True, "face outer wire")
    return boundary


def _boundary_index_for_point(boundary, point, label):
    start_matches = []
    end_matches = []
    for index, edge in enumerate(boundary):
        p1, p2 = edge_vertices(edge)
        if pnt_equal(point, p1):
            start_matches.append(index)
        if pnt_equal(point, p2):
            end_matches.append(index)
    if len(start_matches) == 1 and len(end_matches) == 1:
        if (end_matches[0] + 1) % len(boundary) == start_matches[0]:
            return start_matches[0]
        raise RuntimeError("{} occurs at two unrelated boundary locations".format(label))
    if not start_matches and not end_matches:
        raise RuntimeError("{} does not coincide with a boundary vertex".format(label))
    raise RuntimeError(
        "{} must uniquely match both sides of one boundary vertex".format(label)
    )


def _cycle_slice(edges, start_index, end_index):
    if start_index == end_index:
        raise RuntimeError("A contour path cannot have identical endpoints")
    result = []
    index = start_index
    while index != end_index:
        result.append(edges[index])
        index = (index + 1) % len(edges)
        if len(result) > len(edges):
            raise RuntimeError("Boundary path traversal did not terminate")
    return result


def _point_signature(point):
    return (
        int(round(point.X() / TOL)),
        int(round(point.Y() / TOL)),
        int(round(point.Z() / TOL)),
    )


def _edge_geometry_signature(edge):
    edge = topods.Edge(edge)
    p1, p2 = edge_vertices(edge)
    adaptor = BRepAdaptor_Curve(edge)
    first = adaptor.FirstParameter()
    last = adaptor.LastParameter()
    if not (math.isfinite(first) and math.isfinite(last)):
        raise RuntimeError("Contour edge has non-finite curve parameters")
    midpoint = adaptor.Value((first + last) * 0.5)
    properties = GProp_GProps()
    brepgprop.LinearProperties(edge, properties)
    length = abs(properties.Mass())
    if not math.isfinite(length) or length <= 0.0:
        raise RuntimeError("Contour edge has a zero or non-finite length")
    forward = (_point_signature(p1), _point_signature(midpoint), _point_signature(p2))
    reverse = (_point_signature(p2), _point_signature(midpoint), _point_signature(p1))
    return (str(adaptor.GetType()), int(round(length / TOL)), min(forward, reverse))


def _contour_signature(edges):
    ordered = _order_closed_edges(edges, "candidate contour")
    return tuple(sorted(_edge_geometry_signature(edge) for edge in ordered))


def _build_face_from_edges(edges, source_face, label):
    ordered = _order_closed_edges(edges, label)
    wire_builder = BRepBuilderAPI_MakeWire()
    for edge in ordered:
        wire_builder.Add(edge)
        if not wire_builder.IsDone():
            raise RuntimeError("{} MakeWire failed: {}".format(label, wire_builder.Error()))
    if _count_edges(wire_builder.Wire()) != len(ordered):
        raise RuntimeError("{} MakeWire dropped one or more edges".format(label))
    wire = wire_builder.Wire()
    if wire.IsNull() or not BRepCheck_Analyzer(wire).IsValid():
        raise RuntimeError("{} produced an invalid wire".format(label))

    if BRepAdaptor_Surface(source_face, True).GetType() != GeomAbs_Plane:
        raise RuntimeError("{} source face is not planar".format(label))
    source_surface = BRep_Tool.Surface(source_face)
    face_builder = BRepBuilderAPI_MakeFace(source_surface, wire, True)
    if not face_builder.IsDone():
        raise RuntimeError("{} MakeFace failed: {}".format(label, face_builder.Error()))
    face = face_builder.Face()
    if face.IsNull() or not BRepCheck_Analyzer(face).IsValid():
        raise RuntimeError("{} produced an invalid face".format(label))
    area = face_area(face)
    if not math.isfinite(area) or area <= 0.0:
        raise RuntimeError("{} produced a zero or non-finite area".format(label))
    return face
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
    typed_edges, _, edge_nodes, adjacency = _edge_graph(edges)
    components = _edge_components(adjacency, edge_nodes, len(typed_edges))
    chains = []
    consumed = 0
    for component_index, component in enumerate(components):
        component_edges = [typed_edges[index] for index in component]
        ordered, _, _ = _order_open_edges(
            component_edges, "input chain component {}".format(component_index)
        )
        chains.append(ordered)
        consumed += len(ordered)

    if consumed != len(typed_edges):
        raise RuntimeError("Not every input edge was assigned to exactly one chain")
    print("Chains detected:", len(chains))
    return chains


# =========================================================
# chain匹配face
# =========================================================
def detect_chain_endpoints(chain):
    _, start, end = _order_open_edges(chain, "chain")
    return start, end
    

def _face_has_boundary_endpoints(face, start, end):
    outer = breptools.OuterWire(face)
    if outer.IsNull():
        return False
    hit_start = False
    hit_end = False
    explorer = TopExp_Explorer(outer, TopAbs_EDGE)
    while explorer.More():
        p1, p2 = edge_vertices(topods.Edge(explorer.Current()))
        hit_start = hit_start or pnt_equal(start, p1) or pnt_equal(start, p2)
        hit_end = hit_end or pnt_equal(end, p1) or pnt_equal(end, p2)
        explorer.Next()
    return hit_start and hit_end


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
            if plane.Distance(curve.Value(parameter)) > TOL:
                return False
    return True


def chain_match_face(chain, faces, return_index=False):
    _, start, end = _order_open_edges(chain, "chain")
    matches = []
    for face_index, face in enumerate(faces):
        if not _face_has_boundary_endpoints(face, start, end):
            continue
        if not _chain_lies_on_face_plane(chain, face):
            continue
        boundary = _ordered_outer_boundary(face)
        start_index = _boundary_index_for_point(boundary, start, "chain start")
        end_index = _boundary_index_for_point(boundary, end, "chain end")
        if start_index == end_index:
            raise RuntimeError(
                "Chain endpoints collapse to one boundary vertex on face {}".format(face_index)
            )
        matches.append((face_index, face))

    if not matches:
        return None
    if len(matches) != 1:
        indices = [index for index, _ in matches]
        raise RuntimeError("Chain matches multiple faces: {}".format(indices))
    return matches[0] if return_index else matches[0][1]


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

def _bounding_box_values(face):
    box = Bnd_Box()
    brepbndlib_Add(face, box)
    if box.IsVoid() or box.IsOpen():
        raise RuntimeError("Cannot compare a face with a void or open bounding box")
    values = box.Get()
    if not all(math.isfinite(value) for value in values):
        raise RuntimeError("Cannot compare a face with a non-finite bounding box")
    return values


def get_bounding_box_area(face):
    xmin, ymin, _, xmax, ymax, _ = _bounding_box_values(face)
    width = xmax - xmin
    height = ymax - ymin
    area = width * height
    if width <= 0.0 or height <= 0.0 or not math.isfinite(area):
        raise RuntimeError("Face has an invalid XY bounding box")
    return area


def _same_xy_bounding_box(face1, face2):
    box1 = _bounding_box_values(face1)
    box2 = _bounding_box_values(face2)
    indices = (0, 1, 3, 4)
    return all(
        math.isclose(box1[index], box2[index], rel_tol=AREA_REL_TOL, abs_tol=TOL)
        for index in indices
    )


def _xy_bounding_box_contains(outer_face, inner_face):
    outer = _bounding_box_values(outer_face)
    inner = _bounding_box_values(inner_face)
    return (
        outer[0] <= inner[0] + TOL
        and outer[1] <= inner[1] + TOL
        and outer[3] + TOL >= inner[3]
        and outer[4] + TOL >= inner[4]
    )


def _preserve_face_orientation(candidate, source):
    if candidate.Orientation() == source.Orientation():
        return candidate
    candidate = topods.Face(candidate.Reversed())
    if candidate.Orientation() != source.Orientation():
        raise RuntimeError("Cannot preserve the source face orientation")
    return candidate


def rebuild_face(face, chain):
    ordered_chain, start, end = _order_open_edges(chain, "chain")
    boundary = _ordered_outer_boundary(face)
    start_index = _boundary_index_for_point(boundary, start, "chain start")
    end_index = _boundary_index_for_point(boundary, end, "chain end")
    if start_index == end_index:
        raise RuntimeError("Chain endpoints collapse to the same boundary vertex")

    path_start_to_end = _cycle_slice(boundary, start_index, end_index)
    path_end_to_start = _cycle_slice(boundary, end_index, start_index)
    if not path_start_to_end or not path_end_to_start:
        raise RuntimeError("The face boundary was not split into two non-empty paths")

    reversed_start_to_end = reverse_edges(path_start_to_end)
    _validate_ordered_edges(
        ordered_chain + path_end_to_start, True, "raw candidate contour 1"
    )
    _validate_ordered_edges(
        ordered_chain + reversed_start_to_end, True, "raw candidate contour 2"
    )

    candidate1_edges = remove_overlap_with_splitter(ordered_chain, path_end_to_start)
    candidate2_edges = remove_overlap_with_splitter(
        ordered_chain, reversed_start_to_end
    )

    signature1 = _contour_signature(candidate1_edges)
    signature2 = _contour_signature(candidate2_edges)
    if signature1 == signature2:
        raise RuntimeError("The two candidate contours are geometrically identical")

    face1 = _build_face_from_edges(candidate1_edges, face, "candidate face 1")
    face2 = _build_face_from_edges(candidate2_edges, face, "candidate face 2")
    if _same_xy_bounding_box(face1, face2):
        raise RuntimeError("The two candidate faces have the same XY bounding box")

    area1 = get_bounding_box_area(face1)
    area2 = get_bounding_box_area(face2)
    area_tolerance = max(TOL * TOL, AREA_REL_TOL * max(area1, area2, 1.0))
    if abs(area1 - area2) <= area_tolerance:
        raise RuntimeError("The two candidate bounding-box areas cannot be distinguished")

    print("candidate bounding-box areas:", area1, area2)
    if area1 > area2:
        if not _xy_bounding_box_contains(face1, face2):
            raise RuntimeError("The larger candidate bounding box does not contain the smaller one")
        print("select face1")
        return _preserve_face_orientation(face1, face), boundary
    if not _xy_bounding_box_contains(face2, face1):
        raise RuntimeError("The larger candidate bounding box does not contain the smaller one")
    print("select face2")
    return _preserve_face_orientation(face2, face), boundary




# =========================================================
# 主流程
# =========================================================

def rebuild_all(step_file, edge_file, out_file):
    faces, _ = read_all_faces(step_file)
    edges = read_edges(edge_file)
    chains = split_edges_to_chains(edges)

    matches = []
    matched_face_indices = {}
    for chain_index, chain in enumerate(chains):
        match = chain_match_face(chain, faces, return_index=True)
        if match is None:
            raise RuntimeError(
                "Chain {} cannot match exactly one face; both endpoints must be unique "
                "outer-boundary vertices".format(chain_index)
            )
        face_index, face = match
        if face_index in matched_face_indices:
            raise RuntimeError(
                "Chains {} and {} both match face {}; multi-chain splitting is not "
                "supported".format(matched_face_indices[face_index], chain_index, face_index)
            )
        matched_face_indices[face_index] = chain_index
        matches.append((chain_index, chain, face_index, face))

    replacements = {}
    for chain_index, chain, face_index, face in matches:
        print("Chain {} matched to face {}".format(chain_index, face_index))
        new_face, _ = rebuild_face(face, chain)
        replacements[face_index] = new_face

    result_faces = [replacements.get(index, face) for index, face in enumerate(faces)]

    writer = IGESControl_Writer()
    for face_index, result_face in enumerate(result_faces):
        if not writer.AddShape(result_face):
            raise RuntimeError("Failed to add result face {} to IGES writer".format(face_index))
    if not writer.Write(out_file):
        raise RuntimeError("Failed to write output IGES: {}".format(out_file))
    print("Output written:", out_file)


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
