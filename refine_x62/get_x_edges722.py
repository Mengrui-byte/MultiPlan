from OCC.Core.IGESControl import IGESControl_Reader, IGESControl_Writer
from OCC.Core.Interface import Interface_Static
from OCC.Core.BRepAlgoAPI import BRepAlgoAPI_Section
from OCC.Core.BRep import BRep_Tool, BRep_Builder
from OCC.Core.BRepBuilderAPI import BRepBuilderAPI_MakeEdge
from OCC.Core.TopExp import TopExp_Explorer
from OCC.Core.TopAbs import TopAbs_EDGE, TopAbs_VERTEX
from OCC.Core.TopoDS import TopoDS_Compound
from OCC.Core.gp import gp_Pln, gp_Pnt, gp_Dir
from OCC.Core.BRepAdaptor import BRepAdaptor_Curve
from OCC.Core.GCPnts import GCPnts_UniformAbscissa
import math
import os
from collections import OrderedDict, defaultdict, deque
from threading import RLock

TOL = 1e-3

_SHAPE_CACHE = OrderedDict()
_SHAPE_CACHE_LOCK = RLock()
_SHAPE_CACHE_READ_ATTEMPTS = 2
_SHAPE_CACHE_MAX_ENTRIES = 4


def _normalize_geometry_path(path):
    """Return one stable cache key for equivalent filesystem paths."""

    value = os.path.expanduser(os.fspath(path))
    value = os.path.abspath(value)
    value = os.path.realpath(value)
    return os.path.normcase(value)


def _geometry_file_signature(path):
    """Return the metadata used to invalidate a cached geometry file."""

    stat_result = os.stat(path)
    return (
        stat_result.st_dev,
        stat_result.st_ino,
        stat_result.st_size,
        stat_result.st_mtime_ns,
        stat_result.st_ctime_ns,
    )


def read_iges_shape(path):
    reader = IGESControl_Reader()
    status = reader.ReadFile(path)
    if status != 1:
        raise RuntimeError(f"IGES read failed: {path} (status={status})")
    reader.TransferRoots()
    shape = reader.OneShape()
    if shape.IsNull():
        raise RuntimeError(f"IGES did not produce a valid shape: {path}")
    return shape


def get_cached_iges_shape(path, *, force_reload=False):
    """Load an IGES shape once and reuse it while the file is unchanged."""

    normalized_path = _normalize_geometry_path(path)

    with _SHAPE_CACHE_LOCK:
        try:
            signature = _geometry_file_signature(normalized_path)
        except OSError:
            _SHAPE_CACHE.pop(normalized_path, None)
            raise

        cached = _SHAPE_CACHE.get(normalized_path)
        if (
            not force_reload
            and cached is not None
            and cached[0] == signature
        ):
            _SHAPE_CACHE.move_to_end(normalized_path)
            return cached[1]

        # Never leave a stale entry available if reloading fails.
        _SHAPE_CACHE.pop(normalized_path, None)

        for _ in range(_SHAPE_CACHE_READ_ATTEMPTS):
            signature_before = _geometry_file_signature(normalized_path)
            shape = read_iges_shape(normalized_path)
            signature_after = _geometry_file_signature(normalized_path)

            if signature_before == signature_after:
                _SHAPE_CACHE[normalized_path] = (signature_after, shape)
                _SHAPE_CACHE.move_to_end(normalized_path)

                while len(_SHAPE_CACHE) > _SHAPE_CACHE_MAX_ENTRIES:
                    _SHAPE_CACHE.popitem(last=False)

                return shape

        raise RuntimeError(
            "IGES source changed repeatedly while it was being loaded: "
            f"{normalized_path}"
        )


def preload_iges_shape(path, *, force_reload=False):
    """Preload one IGES file and return its shared cached shape."""

    return get_cached_iges_shape(path, force_reload=force_reload)


def clear_shape_cache(path=None):
    """Clear one cached IGES shape, or all shapes when path is omitted."""

    with _SHAPE_CACHE_LOCK:
        if path is None:
            removed = len(_SHAPE_CACHE)
            _SHAPE_CACHE.clear()
            return removed

        normalized_path = _normalize_geometry_path(path)
        return int(_SHAPE_CACHE.pop(normalized_path, None) is not None)


def write_iges(shape, out_path):
    writer = IGESControl_Writer()
    Interface_Static.SetCVal("write.iges.unit", "MM")
    writer.AddShape(shape)
    writer.Write(out_path)

def section_shape_by_x(shape, x):
    plane = gp_Pln(gp_Pnt(x,0,0), gp_Dir(1,0,0))
    section = BRepAlgoAPI_Section(shape, plane, False)
    section.ComputePCurveOn1(True)
    section.Approximation(False)
    section.Build()
    if not section.IsDone():
        raise RuntimeError("BRepAlgoAPI_Section failed.")
    return section.Shape()

def edge_endpoints(edge):
    exp_v = TopExp_Explorer(edge, TopAbs_VERTEX)
    vertices = []
    while exp_v.More():
        v = exp_v.Current()
        p = BRep_Tool.Pnt(v)
        vertices.append(p)
        exp_v.Next()
    return vertices[0], vertices[1]

def dist(p1, p2):
    return math.sqrt((p1.Y()-p2.Y())**2 + (p1.Z()-p2.Z())**2)

def edge_length(edge):
    p1, p2 = edge_endpoints(edge)
    return p1.Distance(p2)

def point_key(p, tol=1.0):
    return (
        round(p.X() / tol),
        round(p.Y() / tol),
        round(p.Z() / tol),
    )

def unify_edge_endpoints(edges, tol=TOL):
    points = []
    new_edges = []
    for e in edges:
        p1, p2 = edge_endpoints(e)
        def snap(p):
            for q in points:
                if p.Distance(q) < tol:
                    return gp_Pnt(q.X(), q.Y(), q.Z())
            points.append(p)
            return p
        sp1 = snap(p1)
        sp2 = snap(p2)
        if sp1.Distance(sp2) > tol:
            new_edges.append(BRepBuilderAPI_MakeEdge(sp1, sp2).Edge())
    return new_edges

def estimate_curve_length(curve, samples=16):
    first = curve.FirstParameter()
    last = curve.LastParameter()
    if abs(last - first) < 1e-12:
        return 0.0

    prev = curve.Value(first)
    length = 0.0
    for i in range(1, samples + 1):
        u = first + (last - first) * i / samples
        cur = curve.Value(u)
        length += prev.Distance(cur)
        prev = cur
    return length

# ==== 新增：折线化 edges ====
def discretize_edge_by_length(edge, max_seg_len=50.0):
    curve = BRepAdaptor_Curve(edge)
    first = curve.FirstParameter()
    last = curve.LastParameter()

    approx_len = estimate_curve_length(curve)
    n = max(2, int(approx_len / max_seg_len) + 2)
    sampler = GCPnts_UniformAbscissa(curve, n)
    if not sampler.IsDone():
        return [edge]
    pts = []
    for i in range(1, sampler.NbPoints() + 1):
        u = sampler.Parameter(i)
        p = curve.Value(u)
        pts.append(p)
    new_edges = []
    for p1, p2 in zip(pts[:-1], pts[1:]):
        if p1.Distance(p2) > 1e-6:
            new_edges.append(BRepBuilderAPI_MakeEdge(p1, p2).Edge())
    return new_edges

def discretize_edges(edges, max_seg_len=50.0):
    result = []
    for e in edges:
        result.extend(discretize_edge_by_length(e, max_seg_len))
    return result

def filter_half_side(edges, side, y_tol=1.0):
    filtered = []
    for edge in edges:
        p1, p2 = edge_endpoints(edge)
        if side >= 0 and max(p1.Y(), p2.Y()) >= -y_tol:
            filtered.append(edge)
        elif side < 0 and min(p1.Y(), p2.Y()) <= y_tol:
            filtered.append(edge)

    return filtered

def connected_components(edges, tol=1.0):
    if not edges:
        return []

    point_to_edges = defaultdict(list)
    for idx, edge in enumerate(edges):
        p1, p2 = edge_endpoints(edge)
        point_to_edges[point_key(p1, tol)].append(idx)
        point_to_edges[point_key(p2, tol)].append(idx)

    visited = set()
    components = []

    for start_idx in range(len(edges)):
        if start_idx in visited:
            continue

        queue = deque([start_idx])
        visited.add(start_idx)
        component = []

        while queue:
            idx = queue.popleft()
            edge = edges[idx]
            component.append(edge)

            p1, p2 = edge_endpoints(edge)
            for key in (point_key(p1, tol), point_key(p2, tol)):
                for next_idx in point_to_edges[key]:
                    if next_idx in visited:
                        continue
                    visited.add(next_idx)
                    queue.append(next_idx)

        components.append(component)

    return components

def component_stats(component):
    points = []
    length = 0.0
    for edge in component:
        p1, p2 = edge_endpoints(edge)
        points.extend([p1, p2])
        length += edge_length(edge)

    y_values = [p.Y() for p in points]
    z_values = [p.Z() for p in points]
    return {
        "count": len(component),
        "length": length,
        "y_min": min(y_values),
        "y_max": max(y_values),
        "z_min": min(z_values),
        "z_max": max(z_values),
        "y_span": max(y_values) - min(y_values),
        "z_span": max(z_values) - min(z_values),
    }

def component_score(component):
    stats = component_stats(component)
    return (
        stats["length"],
        stats["z_span"],
        stats["y_span"],
    )

def select_outer_component(components):
    if not components:
        return []

    ranked = sorted(
        ((component_stats(component), component) for component in components),
        key=lambda item: component_score(item[1]),
        reverse=True,
    )
    return ranked[0][1]

def normalize_side(side):
    if side is None:
        return "positive"

    text = str(side).strip().lower()
    if text in {"positive", "+y", "plus", "right"}:
        return "positive"
    if text in {"negative", "-y", "minus", "left"}:
        return "negative"
    if text in {"auto", "best"}:
        return "auto"
    if text in {"all", "both", "none"}:
        return "all"

    raise ValueError(f"Unknown section side: {side}")

def _select_for_side(edges, side_value, side_name, snap_tol=1.0):
    side_edges = filter_half_side(edges, side_value)
    if not side_edges:
        return None
    components = connected_components(side_edges, snap_tol)
    selected = select_outer_component(components)
    if not selected:
        return None
    return component_score(selected), side_name, components, selected

def select_outer_component_by_side(edges, side="positive", snap_tol=1.0):
    side = normalize_side(side)

    if side == "positive":
        result = _select_for_side(edges, 1, "+Y", snap_tol)
        if result:
            _, side_name, components, selected = result
            return side_name, components, selected
    elif side == "negative":
        result = _select_for_side(edges, -1, "-Y", snap_tol)
        if result:
            _, side_name, components, selected = result
            return side_name, components, selected
    elif side == "auto":
        candidates = []
        for side_value, side_name in ((1, "+Y"), (-1, "-Y")):
            result = _select_for_side(edges, side_value, side_name, snap_tol)
            if result:
                candidates.append(result)

        if candidates:
            candidates.sort(key=lambda item: item[0], reverse=True)
            _, side_name, components, selected = candidates[0]
            return side_name, components, selected

    if side != "all":
        print(f"Warning: no usable {side} half section, falling back to all section edges")

    components = connected_components(edges, snap_tol)
    return "all", components, select_outer_component(components)

def build_longest_face_from_edges(edges, x_val=None, side="positive", snap_tol=1.0, max_seg_len=100.0):
    # 先折线化
    raw_count = len(edges)
    edges = discretize_edges(edges, max_seg_len=max_seg_len)
    discretized_count = len(edges)
    # 再统一端点
    edges = unify_edge_endpoints(edges, snap_tol)

    side_name, components, selected = select_outer_component_by_side(edges, side, snap_tol)

    label = f"X={x_val}" if x_val is not None else "section"
    if components:
        stats_text = []
        for component in components:
            stats = component_stats(component)
            stats_text.append(
                f"{stats['count']}e L={stats['length']:.1f} "
                f"Y=[{stats['y_min']:.1f},{stats['y_max']:.1f}] "
                f"Z=[{stats['z_min']:.1f},{stats['z_max']:.1f}]"
            )
        selected_stats = component_stats(selected)
        print(
            f"{label}: raw={raw_count}, poly={discretized_count}, "
            f"side={side_name}, components={len(components)}, "
            f"selected={selected_stats['count']} edges"
        )
        print("  components:", " | ".join(stats_text))
    else:
        print(f"{label}: raw={raw_count}, poly={discretized_count}, components=0")

    edges = selected
    return edges

def add_section_edges(shape, x_values, all_edges, builder, label, side="positive"):
    for x_val in x_values:
        section_shape = section_shape_by_x(shape, x_val)
        edges = []
        exp = TopExp_Explorer(section_shape, TopAbs_EDGE)
        while exp.More():
            edges.append(exp.Current())
            exp.Next()
        if not edges:
            print(f"Warning: no edges at X={x_val} ({label})")
            continue
        edges = build_longest_face_from_edges(edges, x_val, side)
        for e in edges:
            builder.Add(all_edges, e)

def get_edge(
    shape_path,
    bottom_list,
    top_list,
    out_file_list,
    side="positive",
    *,
    source_shape=None,
    use_cache=True,
    force_reload=False,
):
    if source_shape is not None:
        if force_reload:
            raise ValueError(
                "force_reload cannot be used together with source_shape"
            )
        if source_shape.IsNull():
            raise ValueError("source_shape must not be null")
        shape = source_shape
    elif use_cache:
        shape = get_cached_iges_shape(
            shape_path,
            force_reload=force_reload,
        )
    else:
        shape = read_iges_shape(os.fspath(shape_path))
    # for index, json_path in enumerate(json_path_list):
    #     with open(json_path, 'r', encoding='utf-8') as f:
    #         data = json.load(f)
    #     builder = BRep_Builder()
    #     all_edges = TopoDS_Compound()
    #     builder.MakeCompound(all_edges)
    #     for fr in data:
    #         x_val = fr.get("X_sum")
    #         section_shape = section_shape_by_x(shape, x_val)
    #         edges = []
    #         exp = TopExp_Explorer(section_shape, TopAbs_EDGE)
    #         while exp.More():
    #             edges.append(exp.Current())
    #             exp.Next()
    #         if not edges:
    #             print(f"Warning: no edges at X={x_val}")
    #             continue
    #         edges = build_longest_face_from_edges(edges)
    #         for e in edges:
    #             builder.Add(all_edges, e)
    #     write_iges(all_edges, out_file_list[index])
    #     print("Edges written to", out_file_list[index])
    builder = BRep_Builder()
    all_edges = TopoDS_Compound()
    builder.MakeCompound(all_edges)
    add_section_edges(shape, bottom_list, all_edges, builder, "bottom", side)
    write_iges(all_edges, out_file_list[0])
    print("Edges written to", out_file_list[0])

    builder_1 = BRep_Builder()
    all_edges_1 = TopoDS_Compound()
    builder_1.MakeCompound(all_edges_1)
    add_section_edges(shape, top_list, all_edges_1, builder_1, "top", side)
    write_iges(all_edges_1, out_file_list[1])
    print("Edges written to", out_file_list[1])




if __name__ == "__main__":
    print("Use get_edge(shape_path, bottom_list, top_list, out_file_list) from the pipeline.")
