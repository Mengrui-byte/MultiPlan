"""Finish transverse and vertical stiffeners against the actual hull and their supports."""

from collections import defaultdict
from dataclasses import replace

from OCC.Core.BRep import BRep_Tool
from OCC.Core.BRepAdaptor import BRepAdaptor_Curve
from OCC.Core.BRepAlgoAPI import BRepAlgoAPI_Section
from OCC.Core.BRepBuilderAPI import BRepBuilderAPI_MakeEdge, BRepBuilderAPI_MakeVertex
from OCC.Core.BRepExtrema import BRepExtrema_DistShapeShape
from OCC.Core.GeomAbs import GeomAbs_Line
from OCC.Core.gp import gp_Pnt
from OCC.Core.TopAbs import TopAbs_EDGE, TopAbs_REVERSED, TopAbs_VERTEX
from OCC.Core.TopExp import TopExp_Explorer
from OCC.Core.TopoDS import topods

from jicang.platform_compartment_linesV2 import bounding_box

from .edge_trim import MIN_END_HULL_CLEARANCE_MM, _ends
from .profile_supports import ProfileSupports


PROFILE_KINDS = {"compartment_stiffener", "deck_longitudinal", "longitudinal_beam", "transverse_reinforcement"}
STRUCTURAL_KINDS = {
    "transverse_frame", "longitudinal_beam_web", "watertight_bulkhead", "longitudinal_bulkhead", "deck_panel",
}


def _orthogonal_axis(edge, tolerance):
    if BRepAdaptor_Curve(edge).GetType() != GeomAbs_Line:
        return None
    first, last = (p.Coord() for p in _ends(edge))
    axes = [i for i, (a, b) in enumerate(zip(first, last)) if abs(a - b) > tolerance]
    return axes[0] if axes in ([1], [2]) else None


def _crossing_coordinates(edge, axis, finisher):
    hull = finisher._candidate_hull(edge)
    if hull is None:
        return ()
    section = BRepAlgoAPI_Section(edge, hull, False)
    section.SetFuzzyValue(finisher.tolerance)
    section.SetNonDestructive(True)
    section.Build()
    if not section.IsDone() or section.HasErrors():
        return None
    shape = section.Shape()
    if TopExp_Explorer(shape, TopAbs_EDGE).More():
        return None
    vertices = TopExp_Explorer(shape, TopAbs_VERTEX)
    coordinates = []
    while vertices.More():
        coordinates.append(BRep_Tool.Pnt(topods.Vertex(vertices.Current())).Coord()[axis])
        vertices.Next()
    return tuple(sorted(coordinates))


def _inboard_interval(crossings, point_at, low, high, finisher):
    tolerance = finisher.tolerance
    boundaries = [low]
    for coordinate in crossings:
        if boundaries[-1] + tolerance < coordinate < high - tolerance:
            boundaries.append(coordinate)
    boundaries.append(high)
    inside = [finisher._inside_hull(point_at((a + b) / 2))
              for a, b in zip(boundaries, boundaries[1:])]
    indices = [i for i, result in enumerate(inside) if result is True]
    if None in inside or (indices and indices[-1] - indices[0] + 1 != len(indices)):
        return None
    if not indices:
        return ()
    return boundaries[indices[0]], boundaries[indices[-1] + 1]


def _crosses_axis(trace, axis, tolerance):
    first, last = (p.Coord() for p in _ends(trace[2]))
    return any(abs(a - b) > tolerance for i, (a, b) in enumerate(zip(first, last)) if i != axis)


def _support_distances(vertex, traces, finisher, label):
    near = bounding_box(vertex, MIN_END_HULL_CLEARANCE_MM)
    distances = []
    for ident, kind, edge, box in traces:
        if not near.IsOut(box):
            distance = finisher._distance(vertex, edge, label)
            distances.append((ident, kind, distance))
    return distances


def _close_structures(distances, tolerance):
    return [{"support_id": ident, "support_kind": kind, "distance_mm": gap} for ident, kind, gap in distances
            if tolerance < gap < MIN_END_HULL_CLEARANCE_MM]


def _stops(edge, axis, traces, tolerance):
    bounds = bounding_box(edge, tolerance)
    stops = []
    for ident, kind, support, box in traces:
        if bounds.IsOut(box):
            continue
        measure = BRepExtrema_DistShapeShape(edge, support)
        if not measure.IsDone() or measure.Value() > tolerance:
            continue
        stops.extend((measure.PointOnShape1(i).Coord()[axis], ident, kind)
                     for i in range(1, measure.NbSolution() + 1))
    return sorted(stops)


def _finish(line, axis, traces, finisher, events):
    tolerance = finisher.tolerance
    minimum = MIN_END_HULL_CLEARANCE_MM
    oriented = tuple(p.Coord() for p in _ends(line.edge))
    first, last = sorted(oriented, key=lambda point: point[axis])
    low, high = first[axis], last[axis]

    def point_at(value):
        fraction = (value - low) / (high - low)
        return gp_Pnt(*(a + (b - a) * fraction for a, b in zip(first, last)))

    vertices = tuple(BRepBuilderAPI_MakeVertex(point_at(value)).Vertex() for value in (low, high))
    near = [finisher._near_hull_distance(vertex, line.id) for vertex in vertices]
    side_traces = tuple(trace for trace in traces if _crosses_axis(trace, axis, tolerance))
    structures = [_close_structures(_support_distances(vertex, side_traces, finisher, line.id), tolerance)
                  for vertex in vertices]
    crossings = _crossing_coordinates(line.edge, axis, finisher)
    close_shell = [gap is not None and gap < minimum for gap in near]
    if not any(close_shell) and not any(structures) and crossings == ():
        return line

    context = {"line_id": line.id, "host_face_id": line.host_face_id, "direction": "xyz"[axis],
               "original_endpoints_mm": (first, last), "original_shell_clearance_mm": near,
               "original_near_structures": structures}

    def record(action, reason, **details):
        events.append({**context, "action": action, "reason": reason, **details})

    if crossings is None:
        record("review", "ambiguous_shell_contact")
        return line
    inboard = _inboard_interval(crossings, point_at, low, high, finisher) if crossings or any(close_shell) else (low, high)
    if inboard is None:
        record("review", "unverified_shell_side")
        return line
    if not inboard:
        record("drop", "outside_shell")
        return None
    retreated = [any((close_shell[0], structures[0], inboard[0] > low + tolerance)),
                 any((close_shell[1], structures[1], inboard[1] < high - tolerance))]
    if not any(retreated):
        return line

    bounds = list(inboard)
    cuts = []
    candidates = tuple(stop for stop in _stops(line.edge, axis, side_traces, tolerance)
                       if inboard[0] + tolerance < stop[0] < inboard[1] - tolerance)
    for index, needed in enumerate(retreated):
        if not needed:
            continue
        ordered = candidates if index == 0 else reversed(candidates)
        for coordinate, ident, kind in ordered:
            point = point_at(coordinate)
            vertex = BRepBuilderAPI_MakeVertex(point).Vertex()
            hull_gap = finisher._near_hull_distance(vertex, line.id)
            if hull_gap is not None and hull_gap < minimum:
                continue
            if _close_structures(_support_distances(vertex, side_traces, finisher, line.id), tolerance):
                continue
            shell_known = not finisher._in_forward_region(point) or finisher._inside_hull(point) is True
            bounds[index] = coordinate
            cuts.append({"end_index": index, "support_id": ident, "support_kind": kind,
                         "new_endpoint_mm": point.Coord(),
                         "end_hull_clearance_mm": (
                             finisher._distance(vertex, finisher._shell_surface, line.id) if shell_known else None
                         )})
            break
        else:
            record("drop", "no_internal_support_with_clearance", inboard_endpoints_mm=tuple(
                point_at(value).Coord() for value in inboard))
            return None
    if bounds[1] - bounds[0] <= tolerance:
        record("drop", "empty_after_trim", cuts=cuts)
        return None
    ordered = bounds if oriented[0][axis] <= oriented[1][axis] else reversed(bounds)
    maker = BRepBuilderAPI_MakeEdge(*(point_at(value) for value in ordered))
    if not maker.IsDone():
        raise RuntimeError(f"{line.id} 的端部收边失败。")
    result = maker.Edge()
    if line.edge.Orientation() == TopAbs_REVERSED:
        result.Reverse()
    record("trim", "endpoint_clearance", cuts=cuts)
    return replace(line, edge=result)


def apply_transverse_end_clearance(decks, rooms, supports_by_host, finisher, events):
    """Check retained Y/Z stiffeners after the last reinforcement pass."""
    if finisher.rule is None:
        return decks, rooms
    tolerance = finisher.tolerance
    deck_supports = ProfileSupports((), ((d.case.panel_id, "deck_panel", d.face) for d in decks), tolerance)

    def adjust(lines, hosts):
        by_host = defaultdict(list)
        for line in lines:
            by_host[line.host_face_id].append(line)
        revised = {}
        for host_id, profiles in by_host.items():
            if host_id not in hosts:
                continue
            axes = {line.id: axis for line in profiles if line.kind in PROFILE_KINDS
                    and (axis := _orthogonal_axis(line.edge, tolerance)) is not None}
            if not axes:
                continue
            structures = tuple(trace for trace in supports_by_host.get(host_id, ()) if trace[1] in STRUCTURAL_KINDS)
            horizontal = tuple((line.id, "longitudinal_beam", line.edge, bounding_box(line.edge, tolerance))
                               for line in profiles if line.kind == "longitudinal_beam"
                               or (line.candidate and line.candidate.id.startswith("Y_MAIN_X-")))
            vertical = deck_supports.structural_traces(hosts[host_id], host_id) if 2 in axes.values() else ()
            for line in profiles:
                axis = axes.get(line.id)
                if axis is not None:
                    revised[line.id] = _finish(line, axis, structures + (horizontal if axis == 1 else vertical),
                                               finisher, events)
        return tuple(result for line in lines if (result := revised.get(line.id, line)) is not None)

    decks = tuple(replace(deck, lines=adjust(deck.lines, {deck.case.panel_id: deck.face})) for deck in decks)
    rooms = tuple(replace(room, lines=adjust(room.lines, {piece.id: piece.face for piece in room.faces})) for room in rooms)
    return decks, rooms
