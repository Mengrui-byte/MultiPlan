"""Adjust the narrow end of a straight profile in a finite sloped board bay."""

from dataclasses import dataclass, replace
from math import isfinite

from OCC.Core.Bnd import Bnd_Box
from OCC.Core.BRepAdaptor import BRepAdaptor_Curve
from OCC.Core.BRepBuilderAPI import BRepBuilderAPI_MakeEdge
from OCC.Core.BRepExtrema import BRepExtrema_DistShapeShape
from OCC.Core.TopoDS import TopoDS_Edge
from OCC.Core.gp import gp_Pnt, gp_Vec

from jicang.platform_compartment_linesV2 import bounding_box, planar_surface

from .edge_trim import EdgeFinisher
from .model import LAYOUT_STIFFENER_KINDS, LineSegment


MAX_NEAR_GAP_MM = 300.0


@dataclass(frozen=True)
class _Trace:
    id: str
    edge: TopoDS_Edge
    endpoints: tuple[gp_Pnt, gp_Pnt]
    box: Bnd_Box | None = None


def _straight_endpoints(edge, plane, tolerance):
    curve = BRepAdaptor_Curve(edge)
    first, last = curve.FirstParameter(), curve.LastParameter()
    if not (isfinite(first) and isfinite(last) and first < last):
        return None
    start, end = curve.Value(first), curve.Value(last)
    chord = gp_Vec(start, end)
    length = chord.Magnitude()
    if not isfinite(length) or length <= tolerance:
        return None
    along = chord.Normalized()
    previous = 0.0
    for fraction in (0.0, 0.25, 0.5, 0.75, 1.0):
        point = curve.Value(first + fraction * (last - first))
        delta = gp_Vec(start, point)
        station = delta.Dot(along)
        if (plane.Distance(point) > tolerance or delta.Crossed(along).Magnitude() > tolerance
                or not previous - tolerance <= station <= length + tolerance):
            return None
        previous = station
    return start, end


def _horizontal_axis(endpoints, tolerance):
    start, end = (point.Coord() for point in endpoints)
    dx, dy = abs(end[0] - start[0]), abs(end[1] - start[1])
    if dx > tolerance >= dy:
        return 0
    if dy > tolerance >= dx:
        return 1
    return None


def _project_track(trace, origin, along, lateral, tolerance):
    offsets = []
    for point in trace.endpoints:
        delta = gp_Vec(origin, point)
        offsets.append((delta.Dot(along), delta.Dot(lateral)))
    (u0, v0), (u1, v1) = sorted(offsets)
    return (u0, v0, u1, v1) if u1 - u0 > tolerance else None


def _offsets_at(track, low, high):
    u0, v0, u1, v1 = track
    slope = (v1 - v0) / (u1 - u0)
    return v0 + (low - u0) * slope, v0 + (high - u0) * slope


def _same_offsets(first, second, tolerance):
    return max(abs(a - b) for a, b in zip(first, second)) <= tolerance


def _opposing_boundary(candidates, sign, narrow_index, tolerance):
    opposite = [(trace, offsets) for trace, offsets in candidates
                if max(sign * offset for offset in offsets) < -tolerance]
    if not opposite:
        return None
    selected = min(opposite, key=lambda item: (abs(item[1][narrow_index]), item[0].id))
    if any(any(abs(a) > abs(b) + tolerance for a, b in zip(selected[1], offsets))
           or (abs(abs(selected[1][narrow_index]) - abs(offsets[narrow_index])) <= tolerance
               and not _same_offsets(selected[1], offsets, tolerance))
           for _, offsets in opposite):
        return None
    return selected


def _adjust_profile(line, source, traces, grid, plane, host_face, host_id, finisher, tolerance, events):
    start, end = source.endpoints
    chord = gp_Vec(start, end)
    length = chord.Magnitude()
    along = chord.Normalized()
    lateral = gp_Vec(plane.Axis().Direction()).Crossed(along).Normalized()
    nearby = bounding_box(line.edge, MAX_NEAR_GAP_MM)
    complete, sloped, incomplete = [], [], []
    for trace in traces:
        if trace.id == line.id or trace.edge.IsSame(line.edge):
            continue
        track = _project_track(trace, start, along, lateral, tolerance)
        if track is None:
            continue
        low, high = max(0.0, track[0]), min(length, track[2])
        if high - low <= tolerance:
            continue
        covers = track[0] <= tolerance and track[2] >= length - tolerance
        offsets = _offsets_at(track, 0.0, length) if covers else _offsets_at(track, low, high)
        if covers:
            complete.append((trace, offsets))
        if (abs(offsets[0] - offsets[1]) <= tolerance
                or (max(offsets) > tolerance and min(offsets) < -tolerance)
                or nearby.IsOut(trace.box)):
            continue
        distance = BRepExtrema_DistShapeShape(line.edge, trace.edge)
        if not distance.IsDone() or not isfinite(distance.Value()):
            incomplete.append(trace.id)
        elif distance.Value() < MAX_NEAR_GAP_MM:
            if covers:
                sloped.append((trace, offsets, distance.Value()))
            else:
                incomplete.append(trace.id)
    if not (sloped or incomplete):
        return line

    event = {"rule": 3, "related_rules": [3, 5], "action": "slope_midpoint",
             "host_face_id": host_id, "line_id": line.id, "status": "pending", "result_ids": []}
    events.append(event)
    if not sloped:
        event.update(reason="incomplete_oblique_boundary", candidate_support_ids=sorted(set(incomplete)))
        return line
    sloped.sort(key=lambda entry: (entry[2], entry[0].id))
    guide, offsets, gap = sloped[0]
    if incomplete or any(not _same_offsets(offsets, other, tolerance) for _, other, _ in sloped[1:]):
        event.update(reason="ambiguous_oblique_boundary",
                     candidate_support_ids=sorted(set(incomplete) | {item[0].id for item in sloped}))
        return line

    sign = 1 if sum(offsets) > 0 else -1
    narrow = min(range(2), key=lambda index: abs(offsets[index]))
    for trace in grid:
        if trace.id == line.id or trace.edge.IsSame(line.edge):
            continue
        track = _project_track(trace, start, along, lateral, tolerance)
        if track is not None and track[0] <= tolerance and track[2] >= length - tolerance:
            grid_offsets = _offsets_at(track, 0.0, length)
            if abs(grid_offsets[0] - grid_offsets[1]) <= tolerance:
                complete.append((trace, grid_offsets))
    event.update(oblique_support_id=guide.id, minimum_axis_gap_mm=gap,
                 original_endpoint_gap_mm=[abs(value) for value in offsets],
                 original_endpoints_mm=[start.Coord(), end.Coord()], narrow_endpoint_index=narrow)
    opposing = _opposing_boundary(complete, sign, narrow, tolerance)
    if opposing is None:
        event["reason"] = "missing_or_ambiguous_opposite_boundary"
        return line
    boundary, other_offsets = opposing
    event["opposite_support_id"] = boundary.id
    adjustment = (offsets[narrow] + other_offsets[narrow]) / 2
    if abs(adjustment) <= tolerance:
        event.update(status="not_triggered", reason="narrow_endpoint_already_centred")
        return line

    points = [start, end]
    points[narrow] = points[narrow].Translated(lateral.Multiplied(adjustment))
    maker = BRepBuilderAPI_MakeEdge(*points)
    if not maker.IsDone():
        event["reason"] = "replacement_edge_invalid"
        return line
    edge = maker.Edge()
    pieces = finisher.finish(edge, host_face, edge_direction="x", line_id=line.id)
    if len(pieces) != 1 or not pieces[0].IsSame(edge):
        event["reason"] = "replacement_leaves_host_or_crosses_opening"
        return line
    event.update(status="applied", result_ids=[line.id], result_endpoints_mm=[point.Coord() for point in points],
                 narrow_shift_mm=adjustment)
    return replace(line, edge=edge)


def adjust_sloped_profiles(lines, host_face, host_id, supports, tolerance, events) -> tuple[LineSegment, ...]:
    """Keep the wide end and centre the narrow end of confirmed finite bays."""
    lines = tuple(lines)
    plane = planar_surface(host_face, tolerance)
    if plane is None or not supports:
        return lines
    traces = tuple(_Trace(support_id, edge, endpoints, box) for support_id, _, edge, box in supports
                   if (endpoints := _straight_endpoints(edge, plane, tolerance)) is not None)
    if not traces:
        return lines
    profiles = {}
    for line in lines:
        if line.kind not in LAYOUT_STIFFENER_KINDS:
            continue
        endpoints = _straight_endpoints(line.edge, plane, tolerance)
        if endpoints is None:
            continue
        direction = _horizontal_axis(endpoints, tolerance)
        if direction is not None:
            ordered = tuple(sorted(endpoints, key=lambda point: point.Coord()[direction]))
            profiles[line.id] = _Trace(line.id, line.edge, ordered)
    grid = tuple(profiles.values())
    finisher = EdgeFinisher(None, tolerance)
    return tuple(_adjust_profile(line, profiles[line.id], traces, grid, plane, host_face, host_id,
                                 finisher, tolerance, events) if line.id in profiles else line for line in lines)
