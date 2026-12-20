import json
from bisect import bisect_left, bisect_right
from OCC.Core.gp import gp_Pnt, gp_Pln, gp_Dir
from OCC.Core.BRepBuilderAPI import (
    BRepBuilderAPI_MakeEdge,
    BRepBuilderAPI_MakeWire,
    BRepBuilderAPI_MakeFace,
)
from OCC.Core.BRepAlgoAPI import BRepAlgoAPI_Section
from OCC.Core.BRepCheck import BRepCheck_Analyzer
from OCC.Core.IGESControl import IGESControl_Writer, IGESControl_Reader
from OCC.Core.IFSelect import IFSelect_RetDone
from OCC.Core.Interface import Interface_Static
from OCC.Core.TopoDS import TopoDS_Compound, topods
from OCC.Core.BRep import BRep_Builder, BRep_Tool
from OCC.Core.TopExp import TopExp_Explorer, topexp
from OCC.Core.TopAbs import TopAbs_EDGE
from OCC.Core.Geom import Geom_Plane
from OCC.Core.GeomAPI import GeomAPI_IntCS, GeomAPI_ProjectPointOnCurve
from OCC.Core.BRepAdaptor import BRepAdaptor_Curve

# ========= 参数 =========
x0 = 175865

x_start = 77700
x_end = 334800
'''json_path = "dk2_sections.json"
shape_iges_path = "shape.igs"'''
TOL = 1e-6
DOWNSTREAM_TOL = 1e-1
SECTION_STITCH_TOL = DOWNSTREAM_TOL
ENDPOINT_IDENTITY_TOL = 1e-9
KEY_DIGITS = 6
# ========================


def almost_equal(a, b, tol=TOL):
    return abs(a - b) < tol


def group_split_x(group):
    x_min, x_max = group["yz_x"]
    if x_max < x0:
        return x_max
    if x_min > x0:
        return x_min
    raise RuntimeError(
        f"Group interval [{x_min}, {x_max}] crosses or touches x0={x0}; "
        "its split position is ambiguous"
    )


def next_list_value(values, value, label):
    index = bisect_right(values, value)
    if index >= len(values):
        raise RuntimeError(
            f"{label} has no value greater than x={value}"
        )
    return values[index]


def previous_list_value(values, value, label):
    if bisect_right(values, value) >= len(values):
        raise RuntimeError(
            f"{label} has no value greater than x={value} to bracket it"
        )
    index = bisect_left(values, value) - 1
    if index < 0:
        raise RuntimeError(
            f"{label} has no value smaller than x={value}"
        )
    return values[index]


def validate_x_values(values, label):
    result = list(values)
    if not result:
        raise RuntimeError(f"{label} is empty")
    for index in range(len(result) - 1):
        if result[index] > result[index + 1]:
            raise RuntimeError(
                f"{label} must be sorted in ascending order"
            )
    unique = []
    for value in result:
        if not unique or value != unique[-1]:
            unique.append(value)
    return unique


def safe_edge(p1, p2):
    if p1.Distance(p2) < TOL:
        return None
    mk = BRepBuilderAPI_MakeEdge(p1, p2)
    return mk.Edge() if mk.IsDone() else None


# ================= 台阶底边生成逻辑 =================

def add_x_line(edges, x1, x2, y, z):
    if almost_equal(x1, x2): return
    e = safe_edge(gp_Pnt(x1, y, z), gp_Pnt(x2, y, z))
    if e: edges.append(e)


def add_y_line(edges, x, y1, y2, z):
    if almost_equal(y1, y2): return
    e = safe_edge(gp_Pnt(x, y1, z), gp_Pnt(x, y2, z))
    if e: edges.append(e)


def build_x_chain(groups):
    chain = [x_start]
    for group in groups:
        chain.append(group_split_x(group))
    chain.append(x_end)
    return chain


def get_section_at_z(group, z):
    return next((s for s in group["sections"] if s["z"] == z), None)


def has_double_y(sec):
    # return sec and "y1" in sec and "y2" in sec
    if sec:
        if sec["y1"]!=None and sec["y2"]!=None:
            return True
        else:
            return False
    else:
        return False


def process_z_section(z, groups, edges, result_value, bottom_list, top_list, y0, pt_2, pt_3):
    print(f"----------------------------z={z}-----------------------------------")
    x_chain = build_x_chain(groups)

    current_y = None
    x_is_end = False
    for i, group in enumerate(groups):
        x_min, x_max = group["yz_x"]
        sec = get_section_at_z(group, z)
        if not sec: continue

        has_y1 = sec["y1"]!=None
        has_y2 = sec["y2"]!=None
        left_side = x_max < x0
        x_split = group_split_x(group)

        if has_y1 and has_y2:
            y1, y2 = sec["y1"], sec["y2"]
            print(f"[Group {i}] 双Y  x={x_split}  y1={y1} → y2={y2}")

            if current_y is None:
                add_x_line(edges, x_chain[i], x_split, y1, z)
            else:
                add_x_line(edges, x_chain[i], x_split, current_y, z)

            add_y_line(edges, x_split, y1, y2, z)
            current_y = y2

        elif has_y1 or has_y2:
            if has_y1:
                y = sec["y1"]
            else:
                y= sec["y2"]
            prev_sec = get_section_at_z(groups[i - 1], z) if i > 0 else None
            next_sec = get_section_at_z(groups[i + 1], z) if i < len(groups) - 1 else None

            prev_double = has_double_y(prev_sec)
            next_double = has_double_y(next_sec)

            # 单Y靠左
            if prev_double:
                print(f"[Group {i}] 单Y(靠左) x={x_split} y1={y}")

                if current_y is None:  # 不可能存在的情况
                    add_x_line(edges, x_chain[i], x_split, y, z)
                    current_y = y
                else:     # 存在不确定的规律
                    add_x_line(edges, x_chain[i], x_split, current_y, z)
                    current_y = y
                if x_split < x0:
                    add_y_line(edges, x_split, y, y0, z)
                    if z==pt_2 or z==pt_3: # 这里是二、四平台高度需要确定规则后根据方案自主解析传入
                        add_x_line(edges, x_split, x_end, y0, z)
                    elif z < pt_2: #
                        x = next_list_value(bottom_list, x_split, "bottom_list")
                        add_x_line(edges, x_split, x, y0, z)
                    else:
                        x = next_list_value(top_list, x_split, "top_list")
                        add_x_line(edges, x_split, x, y0, z)
                    current_y = y0
                else:
                    add_y_line(edges, x_split, y, 0, z)
                    current_y = 0
                    print(f"Z={z} 最终右延伸 X线: y={current_y} → x_end")
                    add_x_line(edges, x_split, x_chain[-1], current_y, z)
                    x_is_end = True

            # 单Y靠右
            elif next_double:
                print(f"[Group {i}] 单Y(靠右) x={x_split} y1={y}")
                if z==pt_2 or z==pt_3:
                    add_x_line(edges, x_start, x_split, y0, z)
                elif z<pt_2:
                    x = previous_list_value(bottom_list, x_split, "bottom_list")
                    add_x_line(edges, x, x_split, y0, z)
                else:
                    x = previous_list_value(top_list, x_split, "top_list")
                    add_x_line(edges, x, x_split, y0, z)
                add_y_line(edges, x_split, y0, y, z)
                if not almost_equal(x_chain[i + 1], x_split):
                    raise RuntimeError(
                        f"x_chain/group mismatch at group {i}: "
                        f"{x_chain[i + 1]} != {x_split}"
                    )
                add_x_line(edges, x_split, x_chain[i + 1], y, z)
                current_y = y

            # 单Y孤立（∩形）
            else: # 带特判
                print(f"[Group {i}] 单Y(孤立∩形) x={x_split} y1={y}")
                if x_split < x0:
                    add_x_line(edges, x_start, x_split, y, z)
                    add_y_line(edges, x_split, y, y0, z)
                    if z == pt_2 or z == pt_3:
                        add_x_line(edges, x_split, x_end, y0, z)
                    elif z < pt_2: #这里抄make_z_template_copy2.py的代码逻辑改一下
                        x = next_list_value(bottom_list, x_split, "bottom_list")
                        add_x_line(edges, x_split, x, y0, z)
                    else:
                        x = next_list_value(top_list, x_split, "top_list")
                        add_x_line(edges, x_split, x, y0, z)
                    current_y = y0
                else:
                    if z == pt_2 or z == pt_3:
                        add_x_line(edges, x_start, x_split, y0, z)
                    elif z<pt_2:
                        x = previous_list_value(bottom_list, x_split, "bottom_list")
                        add_x_line(edges, x, x_split, y0, z)
                    else:
                        x = previous_list_value(top_list, x_split, "top_list")
                        add_x_line(edges, x, x_split, y0, z)
                    add_y_line(edges, x_split, y0, y, z)
                    add_x_line(edges, x_split, x_end, y, z)
                    current_y = y
                    x_is_end = True

    if current_y is not None and x_is_end == False:
        add_x_line(edges, x_chain[-2], x_chain[-1], current_y, z)


# ================= 壳体截面 =================

def read_shape(path):
    reader = IGESControl_Reader()
    if reader.ReadFile(path) != IFSelect_RetDone:
        raise RuntimeError(f"Cannot read IGES shape: {path}")
    if reader.TransferRoots() == 0:
        raise RuntimeError(f"IGES shape has no transferable roots: {path}")
    shape = reader.OneShape()
    if shape.IsNull():
        raise RuntimeError(f"IGES shape is null after transfer: {path}")
    return shape


def make_z_plane(z):
    return gp_Pln(gp_Pnt(0, 0, z), gp_Dir(0, 0, 1))


def section_at_z(shape, z):
    section = BRepAlgoAPI_Section(shape, make_z_plane(z), False)
    section.ComputePCurveOn1(True)
    section.Approximation(True)
    section.Build()
    if not section.IsDone():
        return []

    edges = []
    exp = TopExp_Explorer(section.Shape(), TopAbs_EDGE)
    while exp.More():
        edges.append(topods.Edge(exp.Current()))
        exp.Next()
    return unique_sorted_edges(edges)


def edge_midpoint(e):
    c = BRepAdaptor_Curve(e)
    return c.Value((c.FirstParameter() + c.LastParameter()) * 0.5)


def point_sort_key(point, digits=KEY_DIGITS):
    return (
        round(point.X(), digits),
        round(point.Y(), digits),
        round(point.Z(), digits),
        point.X(),
        point.Y(),
        point.Z(),
    )


def edge_endpoints(edge):
    first = topexp.FirstVertex(edge, True)
    last = topexp.LastVertex(edge, True)
    if first.IsNull() or last.IsNull():
        raise RuntimeError("Open or vertex-less edge cannot be used in a contour")
    return BRep_Tool.Pnt(first), BRep_Tool.Pnt(last)


def curve_endpoints(edge):
    curve, first, last = BRep_Tool.Curve(edge)
    if curve is None:
        raise RuntimeError("Contour edge has no 3D curve")
    return curve.Value(first), curve.Value(last)


def edge_geometry_key(edge):
    curve = BRepAdaptor_Curve(edge)
    first = curve.FirstParameter()
    last = curve.LastParameter()
    samples = tuple(
        point_sort_key(curve.Value(first + (last - first) * index / 8.0))
        for index in range(9)
    )
    reverse_samples = tuple(reversed(samples))
    return min(samples, reverse_samples)


def unique_sorted_edges(edges):
    by_geometry = {}
    for edge in edges:
        edge = topods.Edge(edge)
        key = edge_geometry_key(edge)
        if key not in by_geometry:
            by_geometry[key] = edge
            continue
        if not edge.IsSame(by_geometry[key]):
            raise RuntimeError(
                "Distinct edges have the same deterministic geometry signature"
            )
    return [by_geometry[key] for key in sorted(by_geometry)]


def unique_sorted_bottom_edges(edges):
    by_endpoints = {}
    for edge in edges:
        p1, p2 = edge_endpoints(edge)
        endpoints = tuple(sorted((point_sort_key(p1), point_sort_key(p2))))
        if endpoints not in by_endpoints:
            by_endpoints[endpoints] = topods.Edge(edge)
    return [by_endpoints[key] for key in sorted(by_endpoints)]


def get_endpoints(edges):
    pts = []
    for e in edges:
        p1, p2 = edge_endpoints(e)
        pts.append(p1)
        pts.append(p2)
    return pts


def count_edges(shape):
    count = 0
    explorer = TopExp_Explorer(shape, TopAbs_EDGE)
    while explorer.More():
        count += 1
        explorer.Next()
    return count


def build_edge_graph(
    edges,
    tol=TOL,
    endpoint_getter=None,
    cluster_consistency_tol=None,
):
    typed_edges = unique_sorted_edges(edges)
    if not typed_edges:
        return [], [], [], {}, []

    if endpoint_getter is None:
        endpoint_getter = edge_endpoints
    edge_points = [endpoint_getter(edge) for edge in typed_edges]
    points = [point for pair in edge_points for point in pair]
    parent = list(range(len(points)))

    def find(index):
        while parent[index] != index:
            parent[index] = parent[parent[index]]
            index = parent[index]
        return index

    def union(left, right):
        root_left = find(left)
        root_right = find(right)
        if root_left == root_right:
            return
        if root_left < root_right:
            parent[root_right] = root_left
        else:
            parent[root_left] = root_right

    for left in range(len(points)):
        for right in range(left + 1, len(points)):
            if points[left].Distance(points[right]) < tol:
                union(left, right)

    members = {}
    for index, point in enumerate(points):
        root = find(index)
        members.setdefault(root, []).append(point)

    consistency_tol = (
        tol if cluster_consistency_tol is None else cluster_consistency_tol
    )
    for cluster in members.values():
        for left in range(len(cluster)):
            for right in range(left + 1, len(cluster)):
                if cluster[left].Distance(cluster[right]) >= consistency_tol:
                    raise RuntimeError(
                        "Endpoint tolerance clustering is order-dependent"
                    )

    roots = sorted(
        members,
        key=lambda root: min(point_sort_key(point) for point in members[root]),
    )
    root_to_node = {root: index for index, root in enumerate(roots)}
    nodes = [
        min(members[root], key=point_sort_key)
        for root in roots
    ]

    edge_nodes = []
    adjacency = {index: [] for index in range(len(nodes))}
    for edge_index in range(len(typed_edges)):
        left_node = root_to_node[find(2 * edge_index)]
        right_node = root_to_node[find(2 * edge_index + 1)]
        if left_node == right_node:
            raise RuntimeError("An edge collapses within the contour tolerance")
        edge_nodes.append((left_node, right_node))
        adjacency[left_node].append(edge_index)
        adjacency[right_node].append(edge_index)

    for incident in adjacency.values():
        incident.sort(key=lambda index: edge_geometry_key(typed_edges[index]))

    return typed_edges, nodes, edge_nodes, adjacency, edge_points


def graph_components(edge_nodes, adjacency, edge_count):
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
            left_node, right_node = edge_nodes[edge_index]
            neighbours = []
            for node in (left_node, right_node):
                neighbours.extend(adjacency[node])
            for neighbour in sorted(set(neighbours), reverse=True):
                if neighbour not in seen:
                    seen.add(neighbour)
                    stack.append(neighbour)
        components.append(sorted(component))
    return components


def split_edge_components(edges):
    typed_edges, _, edge_nodes, adjacency, _ = build_edge_graph(edges)
    components = graph_components(edge_nodes, adjacency, len(typed_edges))
    result = [
        [typed_edges[index] for index in component]
        for component in components
    ]
    return sorted(
        result,
        key=lambda component: tuple(edge_geometry_key(edge) for edge in component),
    )


def order_open_edges(edges, label):
    typed_edges, nodes, edge_nodes, adjacency, edge_points = build_edge_graph(edges)
    if not typed_edges:
        raise RuntimeError(f"{label} is empty")

    components = graph_components(edge_nodes, adjacency, len(typed_edges))
    if len(components) != 1:
        raise RuntimeError(f"{label} contains {len(components)} disconnected components")

    endpoints = [node for node, incident in adjacency.items() if len(incident) == 1]
    if len(endpoints) != 2 or any(len(incident) not in (1, 2) for incident in adjacency.values()):
        raise RuntimeError(f"{label} is not a simple open chain")

    start_node = min(endpoints, key=lambda node: point_sort_key(nodes[node]))
    end_node = endpoints[1] if endpoints[0] == start_node else endpoints[0]
    ordered = []
    used = set()
    current_node = start_node
    start_point = None
    end_point = None

    while current_node != end_node:
        candidates = [
            index for index in adjacency[current_node]
            if index not in used
        ]
        if len(candidates) != 1:
            raise RuntimeError(f"{label} branches while being ordered")

        edge_index = candidates[0]
        left_node, right_node = edge_nodes[edge_index]
        p1, p2 = edge_points[edge_index]
        edge = typed_edges[edge_index]
        if current_node == left_node:
            oriented = edge
            next_node = right_node
            edge_start, edge_end = p1, p2
        else:
            oriented = topods.Edge(edge.Reversed())
            next_node = left_node
            edge_start, edge_end = p2, p1

        if start_point is None:
            start_point = edge_start
        ordered.append(oriented)
        used.add(edge_index)
        current_node = next_node
        end_point = edge_end

    if len(used) != len(typed_edges):
        raise RuntimeError(f"{label} contains an unconsumed edge")

    return ordered, start_point, end_point


def reverse_ordered_edges(edges):
    return [topods.Edge(edge.Reversed()) for edge in reversed(edges)]


def order_edges_left_to_right(edges, label):
    ordered, start, end = order_open_edges(edges, label)
    if point_sort_key(end) < point_sort_key(start):
        return reverse_ordered_edges(ordered), end, start
    return ordered, start, end


def open_section_fragments(edges, label):
    fragments = []
    closed_count = 0

    for component_index, component in enumerate(split_edge_components(edges)):
        typed_edges, _, edge_nodes, adjacency, _ = build_edge_graph(component)
        endpoints = [
            node for node, incident in adjacency.items()
            if len(incident) == 1
        ]
        degrees = [len(incident) for incident in adjacency.values()]

        if not endpoints and all(degree == 2 for degree in degrees):
            closed_count += 1
            continue
        if len(endpoints) != 2 or any(degree not in (1, 2) for degree in degrees):
            raise RuntimeError(
                f"{label} component {component_index} is branched or malformed"
            )

        ordered, start, end = order_open_edges(
            typed_edges,
            f"{label} component {component_index}",
        )
        fragments.append({
            "component_index": component_index,
            "ordered": ordered,
            "start": start,
            "end": end,
            "key": tuple(edge_geometry_key(edge) for edge in ordered),
        })

    return fragments, closed_count


def oriented_fragment(fragment, reverse):
    if reverse:
        return (
            reverse_ordered_edges(fragment["ordered"]),
            fragment["end"],
            fragment["start"],
        )
    return fragment["ordered"], fragment["start"], fragment["end"]


def find_spanning_section_paths(edges, x_min, x_max, label):
    fragments, closed_count = open_section_fragments(edges, label)
    paths = {}

    # Two distinct complete paths are enough to prove geometric ambiguity.
    def add_path(path):
        signature = tuple(path)
        paths.setdefault(signature, list(path))

    def walk(path, used, current_end):
        if abs(current_end.X() - x_max) <= SECTION_STITCH_TOL:
            add_path(path)
            return
        if len(paths) >= 2:
            return

        connections = []
        for fragment_index, fragment in enumerate(fragments):
            if fragment_index in used:
                continue
            for reverse in (False, True):
                _, start, end = oriented_fragment(fragment, reverse)
                gap = current_end.Distance(start)
                if gap <= SECTION_STITCH_TOL:
                    connections.append((
                        gap,
                        point_sort_key(start),
                        point_sort_key(end),
                        fragment["key"],
                        int(reverse),
                        fragment_index,
                    ))

        for _, _, _, _, reverse_flag, fragment_index in sorted(connections):
            reverse = bool(reverse_flag)
            _, _, end = oriented_fragment(fragments[fragment_index], reverse)
            walk(
                path + [(fragment_index, reverse)],
                used | {fragment_index},
                end,
            )
            if len(paths) >= 2:
                return

    starts = []
    for fragment_index, fragment in enumerate(fragments):
        for reverse in (False, True):
            _, start, end = oriented_fragment(fragment, reverse)
            if abs(start.X() - x_min) <= SECTION_STITCH_TOL:
                starts.append((
                    point_sort_key(start),
                    point_sort_key(end),
                    fragment["key"],
                    int(reverse),
                    fragment_index,
                ))

    for _, _, _, reverse_flag, fragment_index in sorted(starts):
        reverse = bool(reverse_flag)
        _, _, end = oriented_fragment(fragments[fragment_index], reverse)
        walk(
            [(fragment_index, reverse)],
            {fragment_index},
            end,
        )
        if len(paths) >= 2:
            break

    return list(paths.values()), fragments, closed_count


def stitch_section_path(path, fragments, label):
    raw_edges = []
    for fragment_index, reverse in path:
        ordered, _, _ = oriented_fragment(fragments[fragment_index], reverse)
        raw_edges.extend(ordered)

    if not raw_edges:
        raise RuntimeError(f"{label} is empty")

    stitched = [raw_edges[0]]
    bridges = []
    seam_pairs = []
    first, previous_end = edge_endpoints(raw_edges[0])

    for edge_index, edge in enumerate(raw_edges[1:], start=1):
        current_start, current_end = edge_endpoints(edge)
        gap = previous_end.Distance(current_start)
        if gap > SECTION_STITCH_TOL:
            raise RuntimeError(
                f"{label} gap before edge {edge_index} is {gap}, exceeding "
                f"the stitch tolerance {SECTION_STITCH_TOL}"
            )

        if gap >= ENDPOINT_IDENTITY_TOL:
            seam_pairs.append((previous_end, current_start))

        if gap >= TOL:
            bridge_builder = BRepBuilderAPI_MakeEdge(
                previous_end,
                current_start,
            )
            if not bridge_builder.IsDone():
                raise RuntimeError(
                    f"{label} could not bridge gap before edge {edge_index}"
                )
            bridge = bridge_builder.Edge()
            stitched.append(bridge)
            bridges.append(bridge)

        stitched.append(edge)
        previous_end = current_end

    return stitched, first, previous_end, bridges, seam_pairs


# ================= 底边分链 =================

def edges_at_z(edges, z):
    return unique_sorted_bottom_edges(
        [e for e in edges if abs(edge_midpoint(e).Z() - z) < TOL]
    )


def sort_edges_into_chains(edges):
    return split_edge_components(edges)


def sort_chain_by_x(chain):
    ordered, _, _ = order_edges_left_to_right(chain, "bottom chain")
    return ordered


# ================= ⭐ 精确裁剪壳体截线 =================

def inside_halfspaces(p, x_min, x_max):
    return (x_min - TOL <= p.X() <= x_max + TOL) and (p.Y() >= -TOL)


def unique_sorted_params(params):
    params = sorted(params)
    out = []
    for u in params:
        if not out or abs(u - out[-1]) > TOL:
            out.append(u)
    return out


def intersect_curve_with_plane_params(curve, u1, u2, plane_gp):
    geom_plane = Geom_Plane(plane_gp)
    inter = GeomAPI_IntCS(curve, geom_plane)
    params = []
    if not inter.IsDone():
        return params

    for i in range(1, inter.NbPoints() + 1):
        p = inter.Point(i)

        proj = GeomAPI_ProjectPointOnCurve(p, curve)
        if proj.NbPoints() == 0:
            continue
        u = proj.LowerDistanceParameter()
        if u1 - TOL <= u <= u2 + TOL:
            # clamp 到区间内，减少后续 build edge 的异常
            if u < u1:
                u = u1
            elif u > u2:
                u = u2
            params.append(u)
    return params


def split_edge_by_planes(edge, x_min, x_max):
    curve, u1, u2 = BRep_Tool.Curve(edge)
    if curve is None:
        return []

    plane_xmin = gp_Pln(gp_Pnt(x_min, 0, 0), gp_Dir(1, 0, 0))
    plane_xmax = gp_Pln(gp_Pnt(x_max, 0, 0), gp_Dir(1, 0, 0))
    plane_y0 = gp_Pln(gp_Pnt(0, 0, 0), gp_Dir(0, 1, 0))

    params = [u1, u2]
    params += intersect_curve_with_plane_params(curve, u1, u2, plane_xmin)
    params += intersect_curve_with_plane_params(curve, u1, u2, plane_xmax)
    params += intersect_curve_with_plane_params(curve, u1, u2, plane_y0)

    params = unique_sorted_params(params)

    sub_edges = []
    for a, b in zip(params[:-1], params[1:]):
        if b - a <= TOL:
            continue
        mk = BRepBuilderAPI_MakeEdge(curve, a, b)
        if mk.IsDone():
            sub_edges.append(mk.Edge())
    return unique_sorted_edges(sub_edges)


def clip_section_edges_precise(section_edges, x_min, x_max):
    clipped = []
    for e in unique_sorted_edges(section_edges):
        for se in split_edge_by_planes(e, x_min, x_max):
            if inside_halfspaces(edge_midpoint(se), x_min, x_max):
                clipped.append(se)
    return unique_sorted_edges(clipped)


# ================= 构面 =================

def validate_simple_contour(edges, label, tol=TOL):
    unique = unique_sorted_edges(edges)
    if len(unique) != len(edges):
        raise RuntimeError(f"{label} contains duplicate geometry")

    typed_edges, _, edge_nodes, adjacency, _ = build_edge_graph(edges, tol)
    components = graph_components(edge_nodes, adjacency, len(typed_edges))
    if len(components) != 1:
        raise RuntimeError(f"{label} contains {len(components)} components")
    if any(len(incident) != 2 for incident in adjacency.values()):
        raise RuntimeError(f"{label} is not a simple closed contour")

    for index, edge in enumerate(edges):
        _, current_end = edge_endpoints(edge)
        next_start, _ = edge_endpoints(edges[(index + 1) % len(edges)])
        if current_end.Distance(next_start) >= tol:
            raise RuntimeError(
                f"{label} is not sequentially connected at edge {index}"
            )


def validate_contour_collection(
    contours,
    z,
    tol,
    endpoint_getter=None,
    cluster_consistency_tol=None,
):
    all_edges = [edge for contour in contours for edge in contour]
    unique = unique_sorted_edges(all_edges)
    if len(unique) != len(all_edges):
        raise RuntimeError(f"Z={z} contains duplicate or shared contour edges")

    typed_edges, _, edge_nodes, adjacency, _ = build_edge_graph(
        all_edges,
        tol,
        endpoint_getter,
        cluster_consistency_tol,
    )
    components = graph_components(edge_nodes, adjacency, len(typed_edges))
    if len(components) != len(contours):
        raise RuntimeError(
            f"Z={z} has {len(contours)} contours but {len(components)} "
            f"components at tolerance {tol}"
        )
    if any(len(incident) != 2 for incident in adjacency.values()):
        raise RuntimeError(
            f"Z={z} contours touch or branch at tolerance {tol}"
        )


def contracted_endpoint_getter(seam_pairs):
    if not seam_pairs:
        return curve_endpoints

    points = [point for pair in seam_pairs for point in pair]
    parent = list(range(len(points)))

    def find(index):
        while parent[index] != index:
            parent[index] = parent[parent[index]]
            index = parent[index]
        return index

    def union(left, right):
        root_left = find(left)
        root_right = find(right)
        if root_left == root_right:
            return
        if root_left < root_right:
            parent[root_right] = root_left
        else:
            parent[root_left] = root_right

    for pair_index in range(len(seam_pairs)):
        union(2 * pair_index, 2 * pair_index + 1)

    for left in range(len(points)):
        for right in range(left + 1, len(points)):
            if points[left].Distance(points[right]) < TOL:
                union(left, right)

    members = {}
    for index, point in enumerate(points):
        members.setdefault(find(index), []).append(point)
    canonical = {
        root: min(cluster, key=point_sort_key)
        for root, cluster in members.items()
    }

    def map_point(point):
        matching_roots = {
            find(index)
            for index, seam_point in enumerate(points)
            if point.Distance(seam_point) < TOL
        }
        if not matching_roots:
            return point
        if len(matching_roots) != 1:
            raise RuntimeError(
                "A contour endpoint belongs to multiple stitch clusters"
            )
        return canonical[next(iter(matching_roots))]

    def get_contracted_endpoints(edge):
        first, last = curve_endpoints(edge)
        return map_point(first), map_point(last)

    return get_contracted_endpoints


def validate_downstream_contours(
    contours,
    bridge_edges,
    seam_pairs,
    z,
):
    # Downstream snapping contracts approved stitch gaps; validate that exact
    # contracted topology while retaining ambiguity checks for every other gap.
    contracted_contours = []
    for contour in contours:
        contracted = [
            edge for edge in contour
            if not any(edge.IsSame(bridge) for bridge in bridge_edges)
        ]
        if not contracted:
            raise RuntimeError(
                f"Z={z} contour contains only section stitch edges"
            )
        contracted_contours.append(contracted)

    validate_contour_collection(
        contracted_contours,
        z,
        DOWNSTREAM_TOL,
        contracted_endpoint_getter(seam_pairs),
        ENDPOINT_IDENTITY_TOL,
    )


def build_wire_edges_from_chain(chain, section_edges, z):
    bottom_ordered, bot_left, bot_right = order_edges_left_to_right(
        chain,
        f"Z={z} bottom chain",
    )
    if almost_equal(bot_left.X(), bot_right.X()):
        raise RuntimeError(f"Z={z} bottom chain has no X extent")
    bottom_points = get_endpoints(bottom_ordered)
    bottom_min_x = min(point.X() for point in bottom_points)
    bottom_max_x = max(point.X() for point in bottom_points)
    if not almost_equal(bot_left.X(), bottom_min_x) or not almost_equal(
        bot_right.X(),
        bottom_max_x,
    ):
        raise RuntimeError(
            f"Z={z} bottom chain folds past one of its open endpoints"
        )

    top_edges = clip_section_edges_precise(
        section_edges,
        bot_left.X(),
        bot_right.X(),
    )
    if not top_edges:
        raise RuntimeError(f"Z={z} top section is missing")

    top_paths, top_fragments, closed_count = find_spanning_section_paths(
        top_edges,
        bot_left.X(),
        bot_right.X(),
        f"Z={z} top section",
    )
    if not top_paths:
        raise RuntimeError(
            f"Z={z} has no stitchable top-section path spanning "
            f"X=[{bot_left.X()}, {bot_right.X()}]; "
            f"open fragments={len(top_fragments)}, "
            f"ignored closed components={closed_count}, "
            f"stitch tolerance={SECTION_STITCH_TOL}"
        )
    if len(top_paths) != 1:
        raise RuntimeError(
            f"Z={z} has at least {len(top_paths)} stitchable spanning "
            "top-section paths; "
            "the correct contour is ambiguous"
        )

    (
        top_ordered,
        top_left,
        top_right,
        stitch_bridges,
        seam_pairs,
    ) = stitch_section_path(
        top_paths[0],
        top_fragments,
        f"Z={z} top section",
    )
    if abs(top_left.X() - bot_left.X()) > SECTION_STITCH_TOL or abs(
        top_right.X() - bot_right.X()
    ) > SECTION_STITCH_TOL:
        raise RuntimeError(
            f"Z={z} stitched top path endpoints do not lie on both clip planes"
        )
    if almost_equal(top_left.X(), top_right.X()):
        raise RuntimeError(f"Z={z} top section has no X extent")

    right_wall = safe_edge(top_right, bot_right)
    left_wall = safe_edge(bot_left, top_left)

    contour = list(top_ordered)
    if right_wall:
        contour.append(right_wall)
    contour.extend(reverse_ordered_edges(bottom_ordered))
    if left_wall:
        contour.append(left_wall)

    if len(contour) < 3:
        raise RuntimeError(
            f"Z={z} contour has fewer than three edges and is unsupported downstream"
        )
    validate_simple_contour(contour, f"Z={z} contour")

    wire_builder = BRepBuilderAPI_MakeWire()
    for edge_index, edge in enumerate(contour):
        wire_builder.Add(edge)
        if not wire_builder.IsDone():
            raise RuntimeError(
                f"Z={z} wire rejected contour edge {edge_index}"
            )

    wire = wire_builder.Wire()
    if count_edges(wire) != len(contour):
        raise RuntimeError(f"Z={z} wire did not consume every contour edge")
    if not wire.Closed():
        raise RuntimeError(f"Z={z} wire is not topologically closed")
    face_builder = BRepBuilderAPI_MakeFace(wire)
    if not face_builder.IsDone():
        raise RuntimeError(f"Z={z} contour does not define a planar face")
    if not BRepCheck_Analyzer(face_builder.Face()).IsValid():
        raise RuntimeError(f"Z={z} contour defines an invalid or self-intersecting face")

    return wire, contour, stitch_bridges, seam_pairs


def make_faces_at_z(z, shape, bottom_edges, builder, compound):
    section_edges = section_at_z(shape, z)
    bottom_z = edges_at_z(bottom_edges, z)
    chains = sort_edges_into_chains(bottom_z)
    print(f"Z={z} 底边链数: {len(chains)}")
    if not chains:
        raise RuntimeError(f"Z={z} has no bottom contour chain")

    results = [
        build_wire_edges_from_chain(chain, section_edges, z)
        for chain in chains
    ]
    results.sort(
        key=lambda item: tuple(edge_geometry_key(edge) for edge in item[1])
    )
    contours = [contour for _, contour, _, _ in results]
    bridge_edges = [
        edge
        for _, _, bridges, _ in results
        for edge in bridges
    ]
    seam_pairs = [
        pair
        for _, _, _, seams in results
        for pair in seams
    ]
    validate_contour_collection(contours, z, TOL)
    validate_downstream_contours(
        contours,
        bridge_edges,
        seam_pairs,
        z,
    )

    for wire, _, _, _ in results:
        builder.Add(compound, wire)


# ================= 主程序 =================

def make_z_shape(json_path, shape_iges_path, output_path, bottom_list, top_list, y_max, pt_2, pt_3):
    with open(json_path, "r", encoding="utf-8") as f:
        groups = json.load(f)

    if not groups:
        raise RuntimeError("The section JSON contains no groups")
    bottom_list = validate_x_values(bottom_list, "bottom_list")
    top_list = validate_x_values(top_list, "top_list")
    groups.sort(key=lambda group: group["yz_x"][0])
    first_z = [sec['z'] for sec in groups[0]['sections']]
    last_z = [sec['z'] for sec in groups[-1]['sections']]
    if not first_z or not last_z:
        raise RuntimeError("The first or last section group has no Z values")
    max_first = max(first_z)
    max_last = max(last_z)
    if max_first < max_last:
        result_value = max_first
    elif max_last < max_first:
        result_value = max_last
    else:
        result_value = max_first
    bottom_edges = []
    all_z = sorted({sec["z"] for g in groups for sec in g["sections"]})
    rounded_z = {}
    for z in all_z:
        key = round(z, 3)
        if key in rounded_z and rounded_z[key] != z:
            raise RuntimeError(
                f"Z values {rounded_z[key]} and {z} collapse to the same "
                "downstream Z group"
            )
        rounded_z[key] = z

    for z in all_z:
        process_z_section(z, groups, bottom_edges, result_value, bottom_list, top_list, y_max, pt_2, pt_3)

    shape = read_shape(shape_iges_path)

    builder = BRep_Builder()
    compound = TopoDS_Compound()
    builder.MakeCompound(compound)

    for z in all_z:
        make_faces_at_z(z, shape, bottom_edges, builder, compound)

    Interface_Static.SetCVal("write.iges.unit", "MM")
    writer = IGESControl_Writer()
    if not writer.AddShape(compound):
        raise RuntimeError("Cannot transfer the contour compound to IGES")
    if not writer.Write(output_path):
        raise RuntimeError(f"Cannot write IGES output: {output_path}")

    print("\n🎉 所有Z截面封闭面已生成 → z_section_faces.igs")


if __name__ == "__main__":
    raise RuntimeError(
        "Call make_z_shape() with y_max, pt_2, and pt_3 explicitly"
    )
