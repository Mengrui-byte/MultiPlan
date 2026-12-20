"""Cut a profile at finite strong-structure traces on its host face."""

from dataclasses import replace
from math import isfinite

from OCC.Core.BRep import BRep_Tool
from OCC.Core.BRepAdaptor import BRepAdaptor_Curve
from OCC.Core.BRepAlgoAPI import BRepAlgoAPI_Section
from OCC.Core.BRepBuilderAPI import BRepBuilderAPI_MakeEdge
from OCC.Core.BRepCheck import BRepCheck_Analyzer
from OCC.Core.GCPnts import GCPnts_AbscissaPoint
from OCC.Core.GeomAPI import GeomAPI_ProjectPointOnCurve
from OCC.Core.Precision import precision
from OCC.Core.TopAbs import TopAbs_EDGE, TopAbs_REVERSED, TopAbs_VERTEX
from OCC.Core.TopExp import TopExp_Explorer, topexp
from OCC.Core.TopoDS import topods

from jicang.fine1010 import get_edge_points
from jicang.platform_compartment_linesV2 import bounding_box, edge_length, unique_subshapes


def _curve_path(edge, edge_id):
    curve, first, last = BRep_Tool.Curve(edge)
    if curve is None or not (isfinite(first) and isfinite(last) and first < last):
        raise RuntimeError(f"{edge_id} 缺少可用于截断的有限曲线。")
    return curve, first, last


def _project_parameter(point, path):
    curve, first, last = path
    projection = GeomAPI_ProjectPointOnCurve(point, curve, first, last)
    candidates = [(curve.Value(parameter).Distance(point), parameter) for parameter in (first, last)]
    if projection.NbPoints():
        candidates.append((projection.LowerDistance(), projection.LowerDistanceParameter()))
    return min(candidates)


def _verified_overlap(edge, path, support_path, precision_mm, line_id):
    if edge_length(edge) <= precision_mm:
        return None
    common_curve = BRepAdaptor_Curve(edge)
    first, last = common_curve.FirstParameter(), common_curve.LastParameter()
    points = [common_curve.Value(first + (last - first) * fraction)
              for fraction in (0.0, 0.25, 0.5, 0.75, 1.0)]
    projections = [_project_parameter(point, path) for point in points]
    if any(gap > precision_mm for gap, _ in projections):
        return None
    if any(_project_parameter(point, support_path)[0] > precision_mm for point in points):
        return None
    low, high = sorted((projections[0][1], projections[-1][1]))
    if low >= high or any(not low <= parameter <= high for _, parameter in projections[1:-1]):
        raise RuntimeError(f"{line_id} 的重合段在原曲线上的参数范围不明确。")
    return low, high


def _intersections(edge, path, support, support_path, tolerance, precision_mm, line_id, support_id):
    section = BRepAlgoAPI_Section(edge, support, False)
    section.SetNonDestructive(True)
    section.SetFuzzyValue(tolerance)
    section.Build()
    if not section.IsDone() or section.HasErrors():
        raise RuntimeError(f"{line_id} 与强结构 {support_id} 求交失败。")
    shape = section.Shape()
    if shape.IsNull():
        return [], []

    intervals = []
    for shared in unique_subshapes(shape, TopAbs_EDGE):
        interval = _verified_overlap(shared, path, support_path, precision_mm, line_id)
        if interval is not None:
            intervals.append(interval)

    # Section also yields isolated vertices. Endpoints of shared edges are
    # handled by the overlap intervals, rather than as extra point cuts.
    curve, first, last = path
    ends = (curve.Value(first), curve.Value(last))
    cuts = []
    vertices = TopExp_Explorer(shape, TopAbs_VERTEX, TopAbs_EDGE)
    while vertices.More():
        point = BRep_Tool.Pnt(topods.Vertex(vertices.Current()))
        vertices.Next()
        gap, parameter = _project_parameter(point, path)
        if gap > precision_mm or not first < parameter < last:
            continue
        projected = curve.Value(parameter)
        if any(projected.Distance(end) <= precision_mm for end in ends):
            continue
        if _project_parameter(projected, support_path)[0] <= precision_mm:
            cuts.append(parameter)
    return cuts, intervals


def _merge_overlaps(overlaps):
    merged = []
    for low, high, source in sorted(overlaps):
        if merged and low <= merged[-1][1]:
            start, stop, sources = merged[-1]
            merged[-1] = (start, max(stop, high), sources | {source})
        else:
            merged.append((low, high, {source}))
    return merged


def _merge_cuts(cuts, overlaps, curve, precision_mm):
    merged = []
    for parameter, source in sorted(cuts):
        point = curve.Value(parameter)
        if any(low <= parameter <= high
               or min(point.Distance(curve.Value(end)) for end in (low, high)) <= precision_mm
               for low, high, _ in overlaps):
            continue
        if merged and point.Distance(curve.Value(merged[-1][0])) <= precision_mm:
            merged[-1][1].add(source)
        else:
            merged.append((parameter, {source}))
    return merged


def _edge_piece(edge, curve, start, end, line_id):
    maker = BRepBuilderAPI_MakeEdge(curve, start, end)
    if not maker.IsDone() or not BRepCheck_Analyzer(maker.Edge()).IsValid():
        raise RuntimeError(f"{line_id} 截断后未能保留有效原曲线。")
    part = maker.Edge()
    if edge.Orientation() == TopAbs_REVERSED:
        part.Reverse()
    return part


def trim_overlay_overrun(edge, tolerance):
    """Trim a section curve that runs past a merged vertex when written as an IGES edge."""
    vertices = (topexp.FirstVertex(edge), topexp.LastVertex(edge))
    if all(BRep_Tool.Tolerance(v) <= tolerance for v in vertices):
        return edge
    path = _curve_path(edge, "舱室交线")
    curve, first, last = path
    bounds = [first, last]
    for i, vertex in enumerate(vertices):
        point = BRep_Tool.Pnt(vertex)
        if curve.Value(bounds[i]).Distance(point) <= tolerance:
            continue
        gap, parameter = _project_parameter(point, path)
        if gap > tolerance:
            return edge
        # A projection on a distant branch must never shorten the curve.
        start, end = sorted((bounds[i], parameter))
        if GCPnts_AbscissaPoint.Length(BRepAdaptor_Curve(edge), start, end) > BRep_Tool.Tolerance(vertex):
            return edge
        bounds[i] = parameter
    if bounds == [first, last] or bounds[0] >= bounds[1]:
        return edge
    return _edge_piece(edge, curve, *bounds, "舱室交线")


def _edge_record(edge):
    return {
        "endpoints_mm": sorted(point.Coord() for point in get_edge_points(edge)),
        "length_mm": edge_length(edge),
    }


def _support_record(sources):
    return {
        "support_ids": sorted({support_id for support_id, _ in sources}),
        "support_kinds": sorted({kind for _, kind in sources}),
    }


def segment_profile(line, supports, tolerance, *, host_face_id, split_crossings=True):
    """Remove finite shared intervals and optionally split at interior point contacts.

    Each support supplies its identifier, kind, finite edge and bounding box.
    The caller provides only actual higher-priority traces on the line's host.
    """
    edge = line.edge
    box = bounding_box(edge, tolerance)
    nearby = [(support_id, kind, support, support_box)
              for support_id, kind, support, support_box in supports
              if support_id != line.id and not box.IsOut(support_box)]
    if not nearby:
        return (line,), None

    path = _curve_path(edge, line.id)
    curve, first, last = path
    # Fuzzy Boolean candidates are useful, but nearby geometry is not contact.
    precision_mm = min(tolerance, precision.Confusion())
    cuts, overlaps, support_paths = [], [], []
    for support_id, kind, support, support_box in nearby:
        support_path = _curve_path(support, support_id)
        support_paths.append((support_id, support, support_box, support_path))
        points, intervals = _intersections(edge, path, support, support_path, tolerance,
                                          precision_mm, line.id, support_id)
        source = (support_id, kind)
        if split_crossings:
            cuts.extend((parameter, source) for parameter in points)
        overlaps.extend((low, high, source) for low, high in intervals)

    removed_intervals = _merge_overlaps(overlaps)
    cut_points = _merge_cuts(cuts, removed_intervals, curve, precision_mm)
    if not removed_intervals and not cut_points:
        return (line,), None

    removed, retained_edges, numerical_residuals = [], [], []
    retained_start = first
    boundaries = removed_intervals + [(parameter, parameter, sources) for parameter, sources in cut_points]
    boundaries.sort(key=lambda boundary: boundary[0])
    original_adaptor = BRepAdaptor_Curve(edge)
    for low, high, sources in (*boundaries, (last, last, set())):
        if retained_start < low:
            start_point, end_point = curve.Value(retained_start), curve.Value(low)
            # Independent section and source parameters can differ by rounding
            # at a shared endpoint. A short chord alone can also bound a real arc.
            residual_length = (GCPnts_AbscissaPoint.Length(original_adaptor, retained_start, low)
                               if start_point.Distance(end_point) <= precision_mm else None)
            if residual_length is not None and residual_length <= precision_mm:
                numerical_residuals.append({
                    "endpoints_mm": sorted((start_point.Coord(), end_point.Coord())),
                    "length_mm": residual_length,
                })
            else:
                retained_edges.append(_edge_piece(edge, curve, retained_start, low, line.id))
        if low < high:
            part = _edge_piece(edge, curve, low, high, line.id)
            removed.append({**_edge_record(part), **_support_record(sources)})
        retained_start = high

    retained_edges.sort(key=lambda item: sorted(point.Coord() for point in get_edge_points(item)))
    retained = tuple(replace(line, id=f"{line.id}-R1-{index:02d}", edge=part)
                     for index, part in enumerate(retained_edges, 1))
    remaining = [{"line_id": part.id, **_edge_record(part.edge)} for part in retained]
    original = _edge_record(edge)
    removed_length = sum(record["length_mm"] for record in removed)
    remaining_length = sum(record["length_mm"] for record in remaining)
    residual_length = sum(record["length_mm"] for record in numerical_residuals)
    if abs(original["length_mm"] - removed_length - remaining_length - residual_length) > tolerance:
        raise RuntimeError(f"{line.id} 截断后的保留段和扣除段未覆盖原曲线总长度。")

    for part in retained:
        part_box = bounding_box(part.edge, tolerance)
        part_path = _curve_path(part.edge, part.id)
        for support_id, support, support_box, support_path in support_paths:
            if part_box.IsOut(support_box):
                continue
            hits, shared = _intersections(part.edge, part_path, support, support_path, tolerance,
                                          precision_mm, part.id, support_id)
            if shared or (split_crossings and hits):
                raise RuntimeError(f"{part.id} 截断后仍穿过或重合于强结构 {support_id}。")

    action = "split_and_trim_overlap" if cut_points and removed else "split_crossing" if cut_points else "trim_overlap"
    sources = {source for _, _, items in boundaries for source in items}
    event = {
        "rule": 1, "status": "applied", "action": action,
        "line_id": line.id, "original_line_id": line.id, "host_face_id": host_face_id,
        **_support_record(sources),
        "original": original,
        "cut_points": [{"point_mm": curve.Value(parameter).Coord(), **_support_record(items)}
                       for parameter, items in cut_points],
        "removed_intervals": removed,
        "remaining_segments": remaining,
        "removed_length_mm": removed_length,
        "remaining_length_mm": remaining_length,
        "numerical_residuals": numerical_residuals,
        "numerical_residual_length_mm": residual_length,
    }
    return retained, event
