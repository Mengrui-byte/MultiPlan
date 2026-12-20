"""Delete profiles too close to a real parallel support, then fill wide gaps."""

from collections import defaultdict
from dataclasses import dataclass, replace

from OCC.Core.BRepAdaptor import BRepAdaptor_Curve
from OCC.Core.BRepAlgoAPI import BRepAlgoAPI_Common
from OCC.Core.BRepBuilderAPI import (
    BRepBuilderAPI_MakeEdge, BRepBuilderAPI_MakeFace, BRepBuilderAPI_MakePolygon,
)
from OCC.Core.GeomAbs import GeomAbs_Line
from OCC.Core.gp import gp_Vec

from jicang.apply_openings import area
from jicang.platform_compartment_linesV2 import planar_surface

from .edge_trim import EdgeFinisher
from .model import LAYOUT_STIFFENER_KINDS, LineSegment


NEAR_MM = 300.0
WIDE_MM = 1000.0
DISTANCE_ROUNDOFF_MM = 1e-8
SUPPORT_KINDS = frozenset((
    "compartment_boundary", "transverse_frame", "longitudinal_beam_web", "watertight_bulkhead",
    "longitudinal_bulkhead",
))


@dataclass(frozen=True)
class _Straight:
    first: object
    last: object
    direction: gp_Vec
    length: float

    def point(self, station, side, offset):
        return self.first.Translated(self.direction.Multiplied(station).Added(side.Multiplied(offset)))


@dataclass(frozen=True)
class _Parallel:
    offset: float
    start: float
    stop: float

    @property
    def gap(self):
        return abs(self.offset)


def _straight(edge, tolerance):
    curve = BRepAdaptor_Curve(edge)
    if curve.GetType() != GeomAbs_Line:
        return None
    first = curve.Value(curve.FirstParameter())
    last = curve.Value(curve.LastParameter())
    direction = gp_Vec(first, last)
    length = direction.Magnitude()
    return _Straight(first, last, direction.Normalized(), length) if length > tolerance else None


def _compare(trace, side, line):
    if trace.direction.Crossed(line.direction).Magnitude() > 1e-8:
        return None
    left, right = gp_Vec(trace.first, line.first), gp_Vec(trace.first, line.last)
    start, stop = sorted((trace.direction.Dot(left), trace.direction.Dot(right)))
    return _Parallel((side.Dot(left) + side.Dot(right)) / 2, start, stop)


def _separator(trace, side, offsets, span, blockers, tolerance):
    low, high = sorted(offsets)
    for blocker in blockers:
        pair = _compare(trace, side, blocker)
        if pair is not None and low + tolerance < pair.offset < high - tolerance:
            if min(span[1], pair.stop) - max(span[0], pair.start) > tolerance:
                return True
    return False


def _covered_strip(host, trace, side, start, stop, offset, tolerance):
    """Check that the corridor connecting the compared finite lines stays on the plate."""
    if abs(offset) <= tolerance:
        return True
    polygon = BRepBuilderAPI_MakePolygon(
        trace.point(start, side, 0), trace.point(stop, side, 0),
        trace.point(stop, side, offset), trace.point(start, side, offset), True,
    )
    if not polygon.IsDone():
        return False
    carrier = BRepBuilderAPI_MakeFace(polygon.Wire())
    if not carrier.IsDone():
        return False
    common = BRepAlgoAPI_Common(carrier.Face(), host)
    common.SetFuzzyValue(tolerance)
    common.SetNonDestructive(True)
    common.Build()
    if not common.IsDone() or common.HasErrors() or common.Shape().IsNull():
        return False
    expected = (stop - start) * abs(offset)
    return abs(area(common.Shape()) - expected) <= 2 * tolerance * (stop - start + abs(offset))


def _same_axis_overlap(first, second, tolerance):
    if first.direction.Crossed(second.direction).Magnitude() > 1e-8:
        return False
    start = gp_Vec(first.first, second.first)
    if start.Crossed(first.direction).Magnitude() > tolerance:
        return False
    stop = gp_Vec(first.first, second.last)
    low, high = sorted((start.Dot(first.direction), stop.Dot(first.direction)))
    return min(first.length, high) - max(0.0, low) > tolerance


def _merged_span(pairs, tolerance):
    spans = sorted(pairs)
    start, stop = spans[0]
    for low, high in spans[1:]:
        if low > stop + tolerance:
            return None
        stop = max(stop, high)
    return start, stop


def _new_profile(host_id, line_id, removed, edge, first, last, tolerance):
    candidate = removed.candidate
    if candidate is not None:
        axis = {"x": 0, "y": 1, "z": 2}[candidate.axis]
        if abs(first[axis] - last[axis]) <= tolerance:
            value = (first[axis] + last[axis]) / 2
            if removed.kind == "compartment_stiffener":
                rule = candidate.id.removesuffix(f"-{candidate.position_mm:+g}")
                candidate_id = f"{rule}-{value:+g}"
            else:
                candidate_id = line_id
            candidate = replace(candidate, id=candidate_id, position_mm=value)
        else:
            candidate = None
    return LineSegment(line_id, removed.kind, edge, candidate, host_id)


def adjust_parallel_profiles(lines, host_face, host_id, supports, tolerance, events, *, deferred=()):
    """Apply the confirmed 300 / 1,000 mm rule on one finite planar host."""
    lines = tuple(lines)
    supports = tuple(
        (support_id, kind, edge, path) for support_id, kind, edge, _ in supports
        if kind in SUPPORT_KINDS and (path := _straight(edge, tolerance)) is not None
    )
    if not supports or not any(line.kind in LAYOUT_STIFFENER_KINDS for line in lines):
        return lines

    def record(action, status, **details):
        events.append({"rule": 10, "action": action, "status": status,
                       "host_face_id": host_id, **details})

    plane = planar_surface(host_face, tolerance)
    if plane is None:
        record("parallel_review", "pending", reason="宿主没有可确认的平面板格。")
        return lines
    normal = gp_Vec(plane.Axis().Direction())
    profiles = {
        line.id: path for line in lines if line.host_face_id in (None, host_id)
        and (path := _straight(line.edge, tolerance)) is not None
    }
    candidates_on_host = tuple(line for line in lines
                               if line.id in profiles and line.kind in LAYOUT_STIFFENER_KINDS)
    blockers = [path for _, _, _, path in supports]
    blockers.extend(profiles[line.id] for line in lines
                    if line.id in profiles and line.kind not in LAYOUT_STIFFENER_KINDS)
    candidates = defaultdict(list)
    nearby = {}
    for index, (support_id, kind, support_edge, trace) in enumerate(supports):
        side = normal.Crossed(trace.direction).Normalized()
        matches = [(line, pair) for line in candidates_on_host
                   if line.id != support_id and not line.edge.IsSame(support_edge)
                   and (pair := _compare(trace, side, profiles[line.id])) is not None
                   and min(trace.length, pair.stop) - max(0, pair.start) > tolerance]
        nearby[index] = side, matches
        for line, pair in matches:
            if line.id in deferred or pair.gap >= NEAR_MM - DISTANCE_ROUNDOFF_MM:
                continue
            start, stop = max(0.0, pair.start), min(trace.length, pair.stop)
            if pair.start < -tolerance or pair.stop > trace.length + tolerance:
                record("parallel_review", "pending", line_id=line.id, support_id=support_id,
                       gap_mm=pair.gap, overlap_mm=stop - start,
                       reason="受影响筋段超出支撑交线覆盖范围。")
                continue
            if (_separator(trace, side, (0, pair.offset), (start, stop), blockers, tolerance)
                    or not _covered_strip(host_face, trace, side, start, stop, pair.offset, tolerance)):
                record("parallel_review", "pending", line_id=line.id, support_id=support_id,
                       gap_mm=pair.gap, reason="交线与原筋之间没有确认连续的同一板格。")
                continue
            candidates[line.id].append((pair.gap, support_id, index, pair, start, stop))

    deleted = {}
    refill = defaultdict(list)
    for line in candidates_on_host:
        choices = candidates.get(line.id)
        if not choices:
            continue
        gap, support_id, index, pair, start, stop = min(choices, key=lambda option: option[:3])
        path = profiles[line.id]
        _, kind, _, trace = supports[index]
        deleted[line.id] = line
        record("parallel_delete", "applied", line_id=line.id, support_id=support_id, support_kind=kind,
               gap_mm=gap, overlap_mm=stop - start,
               support_endpoints_mm=(trace.first.Coord(), trace.last.Coord()),
               original_endpoints_mm=(path.first.Coord(), path.last.Coord()))
        if gap <= tolerance:
            record("parallel_review", "pending", line_id=line.id, support_id=support_id,
                   reason="重合段已去除，筋线所在侧无法确定。")
            continue
        competing = [
            other for other in choices if other[2] != index and abs(other[0] - gap) <= tolerance
            and not _same_axis_overlap(supports[index][3], supports[other[2]][3], tolerance)
        ]
        if competing:
            record("parallel_review", "pending", line_id=line.id, support_id=support_id,
                   reason="删除明确，等距支撑对应不同板格，补筋方向待确认。")
            continue
        refill[index, 1 if pair.offset > 0 else -1].append((line, start, stop))

    result = [line for line in lines if line.id not in deleted]
    result_ids = {line.id for line in result}
    occupied = [profiles[line.id] for line in result if line.id in profiles]
    finisher = EdgeFinisher(None, tolerance)
    for (index, sign), removed in refill.items():
        support_id, kind, _, trace = supports[index]
        side, matches = nearby[index]
        removed_ids = [line.id for line, _, _ in removed]
        details = {"support_id": support_id, "support_kind": kind, "removed_ids": removed_ids,
                   "support_endpoints_mm": (trace.first.Coord(), trace.last.Coord()), "side": sign}
        span = _merged_span([(start, stop) for _, start, stop in removed], tolerance)
        if span is None:
            record("parallel_review", "pending", **details, reason="删除范围有多个不连续板格。")
            continue
        eligible = [
            (pair.gap, line.id, pair)
            for line, pair in matches if line.id not in deleted and sign * pair.offset > tolerance
            and min(span[1], pair.stop) - max(span[0], pair.start) > tolerance
        ]
        if not eligible:
            record("parallel_review", "pending", **details, reason="没有同侧且有效重叠的保留筋。")
            continue
        gap, neighbor_id, pair = min(eligible, key=lambda item: item[:2])
        details.update(neighbor_id=neighbor_id, gap_mm=gap)
        if gap <= WIDE_MM + DISTANCE_ROUNDOFF_MM:
            record("parallel_review", "not_triggered", **details)
            continue
        start, stop = max(span[0], pair.start), min(span[1], pair.stop)
        if any(other_id != neighbor_id and abs(other_gap - gap) <= tolerance
               for other_gap, other_id, _ in eligible):
            record("parallel_review", "pending", **details, reason="同侧最近的保留筋有等距候选。")
            continue
        if (_separator(trace, side, (0, pair.offset), (start, stop), blockers, tolerance)
                or not _covered_strip(host_face, trace, side, start, stop, pair.offset, tolerance)):
            record("parallel_review", "pending", **details, reason="补筋跨过另一道支撑或超出有效板格。")
            continue
        first = trace.point(start, side, pair.offset / 2)
        last = trace.point(stop, side, pair.offset / 2)
        line_id = f"{host_id}-PARALLEL-{index + 1:03d}-{'P' if sign > 0 else 'N'}"
        edge = BRepBuilderAPI_MakeEdge(first, last).Edge()
        try:
            parts = finisher.finish(edge, host_face, edge_direction="", line_id=line_id)
        except RuntimeError:
            parts = ()
        if len(parts) != 1 or not parts[0].IsSame(edge):
            record("parallel_review", "pending", **details, reason="有限板面上无法保留完整的一根补筋。")
            continue
        path = _straight(edge, tolerance)
        if line_id in result_ids or any(_same_axis_overlap(path, other, tolerance) for other in occupied):
            record("parallel_review", "not_triggered", **details, reason="对应位置已有同向重合筋。")
            continue
        endpoints = (first.Coord(), last.Coord())
        new = _new_profile(host_id, line_id, removed[0][0], edge, *endpoints, tolerance)
        result.append(new)
        result_ids.add(new.id)
        occupied.append(path)
        record("parallel_add", "applied", **details, result_ids=[new.id], result_endpoints_mm=endpoints)
    return tuple(result)
