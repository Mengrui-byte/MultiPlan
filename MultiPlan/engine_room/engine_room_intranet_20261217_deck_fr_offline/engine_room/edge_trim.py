"""Keep generated edges on their host and stop shell-bound longitudinal edges."""

from __future__ import annotations

from collections import Counter
from math import isfinite
from typing import TYPE_CHECKING

from OCC.Core.BRep import BRep_Builder, BRep_Tool
from OCC.Core.BRepAdaptor import BRepAdaptor_Curve
from OCC.Core.BRepAlgoAPI import BRepAlgoAPI_Common, BRepAlgoAPI_Section
from OCC.Core.BRepBuilderAPI import BRepBuilderAPI_MakeEdge, BRepBuilderAPI_MakeVertex
from OCC.Core.BRepCheck import BRepCheck_Analyzer
from OCC.Core.BRepClass3d import BRepClass3d_SolidClassifier
from OCC.Core.BRepExtrema import BRepExtrema_DistShapeShape
from OCC.Core.Geom import Geom_Plane, Geom_TrimmedCurve
from OCC.Core.GeomAPI import GeomAPI_IntCS
from OCC.Core.GeomAbs import GeomAbs_Line
from OCC.Core.gp import gp_Dir, gp_Pln, gp_Pnt
from OCC.Core.TopAbs import (
    TopAbs_EDGE, TopAbs_FACE, TopAbs_IN, TopAbs_OUT, TopAbs_REVERSED, TopAbs_SOLID, TopAbs_VERTEX,
)
from OCC.Core.TopExp import TopExp_Explorer
from OCC.Core.TopTools import TopTools_ListOfShape
from OCC.Core.TopoDS import TopoDS_Compound, topods

from jicang.platform_compartment_linesV2 import bounding_box, edge_length, unique_subshapes

if TYPE_CHECKING:
    from OCC.Core.TopoDS import TopoDS_Edge

    from .model import HullEdgeTerminationCase


MIN_END_HULL_CLEARANCE_MM = 300.0


def _ends(edge):
    curve = BRepAdaptor_Curve(edge)
    return curve.Value(curve.FirstParameter()), curve.Value(curve.LastParameter())


def _station_parameter(curve, first, last, x):
    plane = Geom_Plane(gp_Pln(gp_Pnt(x, 0, 0), gp_Dir(1, 0, 0)))
    result = GeomAPI_IntCS(Geom_TrimmedCurve(curve, first, last), plane)
    if not result.IsDone() or result.NbSegments():
        return None
    hits = [result.Parameters(i)[2] for i in range(1, result.NbPoints() + 1)]
    hits = [parameter for parameter in hits if first < parameter < last]
    return hits[0] if len(hits) == 1 else None


def _distinct_points(points, tolerance):
    result = []
    for point in points:
        if all(point.Distance(existing) > tolerance for existing in result):
            result.append(point)
    return result


def _face_compound(faces):
    builder, compound = BRep_Builder(), TopoDS_Compound()
    builder.MakeCompound(compound)
    for face in faces:
        builder.Add(compound, face)
    return compound


class EdgeFinisher:
    def __init__(self, hull, tolerance, rule: HullEdgeTerminationCase | None = None, *, bulkheads=(),
                 forward_reference_x=None):
        self.tolerance = tolerance
        self.rule = rule
        self.forward_reference_x = forward_reference_x
        self.events: list[dict] = []
        self._bulkheads = tuple((wall.attributes["station_id"], wall.attributes["x_mm"], wall.shape)
                                for wall in bulkheads)
        self._bulkhead_boxes = tuple(
            (station_id, face, bounding_box(face, tolerance)) for station_id, _, face in self._bulkheads
        )
        # Cache bounds on original hull faces, rather than using the host's outer
        # boundary. The latter also contains openings and artificial case cuts.
        self._shell = tuple(
            (face, bounding_box(face, tolerance))
            for face in unique_subshapes(hull, TopAbs_FACE)
        ) if rule is not None else ()
        if rule is not None and not self._shell:
            raise ValueError("船壳收边缺少有效船壳面。")
        # Measure clearance to the original skin, including for a solid hull:
        # distance to the whole solid would be zero for an interior point.
        self._shell_surface = _face_compound(face for face, _ in self._shell) if self._shell else None
        self._hull_y_bounds = None
        self._hull_x_bounds = None
        self._solid_classifier = None
        if rule is not None:
            x_min, y_min, _, x_max, y_max, _ = bounding_box(hull, tolerance).Get()
            self._hull_x_bounds = x_min, x_max
            self._hull_y_bounds = y_min, y_max
            solids = TopExp_Explorer(hull, TopAbs_SOLID)
            if solids.More():
                solid = topods.Solid(solids.Current())
                solids.Next()
                if not solids.More() and BRepCheck_Analyzer(solid).IsValid():
                    classifier = BRepClass3d_SolidClassifier(solid)
                    classifier.PerformInfinitePoint(tolerance)
                    if classifier.State() == TopAbs_IN:
                        classifier = BRepClass3d_SolidClassifier(topods.Solid(solid.Reversed()))
                        classifier.PerformInfinitePoint(tolerance)
                    if classifier.State() == TopAbs_OUT:
                        self._solid_classifier = classifier

    def finish(self, edge, host_face, *, edge_direction: str, line_id: str) -> tuple[TopoDS_Edge, ...]:
        edges = self._clip_to_host(edge, host_face, line_id)
        if self.rule is None or edge_direction != "x":
            return edges
        result = []
        for index, part in enumerate(edges, 1):
            finished = self._stop_at_frame(part, line_id, index)
            if finished is not None:
                result.append(finished)
        return tuple(result)

    def _clip_to_host(self, edge, host, line_id):
        if edge.IsNull() or BRep_Tool.Degenerated(edge):
            self.events.append({
                "kind": "host_edge_dropped",
                "line_id": line_id,
                "reason": "degenerate_edge",
                "retained_segments": 0,
            })
            return ()
        original_length = edge_length(edge)
        if not isfinite(original_length):
            raise RuntimeError(f"{line_id} 的原始线段长度无效。")
        arguments, tools = TopTools_ListOfShape(), TopTools_ListOfShape()
        arguments.Append(edge)
        tools.Append(host)
        common = BRepAlgoAPI_Common()
        common.SetArguments(arguments)
        common.SetTools(tools)
        common.SetNonDestructive(True)
        common.SetFuzzyValue(self.tolerance)
        common.Build()
        if not common.IsDone() or common.HasErrors():
            raise RuntimeError(f"{line_id} 与宿主面求交失败。")
        shared = common.Shape()
        parts = tuple(
            part for part in unique_subshapes(shared, TopAbs_EDGE)
            if not BRep_Tool.Degenerated(part) and edge_length(part) > self.tolerance
        ) if not shared.IsNull() else ()
        retained_length = sum(map(edge_length, parts))
        if len(parts) == 1 and abs(retained_length - original_length) <= self.tolerance:
            return (edge,)
        if retained_length > original_length + self.tolerance:
            raise RuntimeError(f"{line_id} 与宿主面求交后所得线段异常。")
        self.events.append({
            "kind": "host_edge_clipped" if parts else "host_edge_dropped",
            "line_id": line_id,
            "original_endpoints_mm": [point.Coord() for point in _ends(edge)],
            "original_length_mm": original_length,
            "retained_length_mm": retained_length,
            "retained_segments": len(parts),
        })
        return tuple(sorted(parts, key=lambda part: min(point.Coord() for point in _ends(part))))

    def _candidate_hull(self, shape, *, padding=None):
        box = bounding_box(shape, self.tolerance if padding is None else padding)
        faces = [face for face, bounds in self._shell if not box.IsOut(bounds)]
        if not faces:
            return None
        if len(faces) == 1:
            return faces[0]
        return _face_compound(faces)

    @staticmethod
    def _distance(vertex, shape, label):
        result = BRepExtrema_DistShapeShape(vertex, shape)
        if not result.IsDone() or not isfinite(result.Value()):
            raise RuntimeError(f"{label} 无法核对筋端净距。")
        return result.Value()

    def _near_hull_distance(self, vertex, label):
        if self._hull_x_bounds is not None:
            low, high = self._hull_x_bounds
            if not low <= BRep_Tool.Pnt(vertex).X() <= high:
                return None
        hull = self._candidate_hull(vertex, padding=MIN_END_HULL_CLEARANCE_MM)
        return None if hull is None else self._distance(vertex, hull, label)

    def _in_forward_region(self, point):
        return self.forward_reference_x is not None and point.X() < self.forward_reference_x - self.tolerance

    def forward_endpoint_report(self, lines):
        """Track the shell evidence available on the ends of the forward inputs."""
        counts = Counter()
        endpoints = []
        if self.rule is None or self.forward_reference_x is None:
            return {"reference_x_mm": self.forward_reference_x, "counts": {}, "endpoints": []}
        for line in lines:
            for index, point in enumerate(_ends(line.edge)):
                if not self._in_forward_region(point):
                    continue
                state = self._inside_hull(point)
                if state is None:
                    gap = self._near_hull_distance(BRepBuilderAPI_MakeVertex(point).Vertex(), line.id)
                    status = "on_shell" if gap is not None and gap <= self.tolerance else "missing_hull_section"
                else:
                    status = "inside_hull" if state else "outside_hull"
                counts[status] += 1
                endpoints.append({"line_id": line.id, "end_index": index, "endpoint_mm": point.Coord(),
                                  "status": status})
        return {"reference_x_mm": self.forward_reference_x, "counts": dict(counts), "endpoints": endpoints}

    def _near_bulkheads(self, vertex, label):
        box = bounding_box(vertex, MIN_END_HULL_CLEARANCE_MM)
        nearby = {}
        for station_id, face, bounds in self._bulkhead_boxes:
            if not box.IsOut(bounds):
                distance = self._distance(vertex, face, label)
                # A point on the finite support is an intentional connection.
                if self.tolerance < distance < MIN_END_HULL_CLEARANCE_MM:
                    nearby[station_id] = distance
        return nearby

    def _inside_hull(self, point):
        if self._hull_x_bounds is not None:
            low, high = self._hull_x_bounds
            if not low <= point.X() <= high:
                return None
        if self._solid_classifier is not None:
            self._solid_classifier.Perform(point, self.tolerance)
            state = self._solid_classifier.State()
            return {TopAbs_IN: True, TopAbs_OUT: False}.get(state)

        # An imported hull may be an open collection of faces. A transverse
        # ray supplies inside/outside evidence only with two side crossings.
        y_min, y_max = self._hull_y_bounds
        if y_max - y_min <= self.tolerance:
            return None
        ray = BRepBuilderAPI_MakeEdge(gp_Pnt(point.X(), y_min, point.Z()),
                                     gp_Pnt(point.X(), y_max, point.Z())).Edge()
        hull = self._candidate_hull(ray)
        if hull is None:
            return None
        section = BRepAlgoAPI_Section(ray, hull, False)
        section.SetFuzzyValue(self.tolerance)
        section.SetNonDestructive(True)
        section.Build()
        if not section.IsDone() or section.HasErrors():
            return None
        shape = section.Shape()
        if TopExp_Explorer(shape, TopAbs_EDGE).More():
            return None
        vertices = TopExp_Explorer(shape, TopAbs_VERTEX)
        points = []
        while vertices.More():
            points.append(BRep_Tool.Pnt(topods.Vertex(vertices.Current())))
            vertices.Next()
        points = _distinct_points(points, self.tolerance)
        if len(points) != 2:
            return None
        port, starboard = sorted(root.Y() for root in points)
        y = point.Y()
        if port >= -self.tolerance or starboard <= self.tolerance:
            return None
        if min(abs(y - port), abs(y - starboard)) <= self.tolerance:
            return None
        return port < y < starboard

    def _outside_end_at_crossing(self, edge, crossing, *, sloped):
        curve, first, last = BRep_Tool.Curve(edge)
        if curve is None or not (isfinite(first) and isfinite(last) and first < last):
            return None
        parameter = _station_parameter(curve, first, last, crossing.X())
        if parameter is None or curve.Value(parameter).Distance(crossing) > self.tolerance:
            return None
        witnesses = [curve.Value((boundary + parameter) / 2) for boundary in (first, last)]
        if any(witness.Distance(crossing) <= self.tolerance
               or abs(witness.Y() - crossing.Y()) > self.tolerance
               or (not sloped and abs(witness.Z() - crossing.Z()) > self.tolerance)
               for witness in witnesses):
            return None
        inside = [self._inside_hull(witness) for witness in witnesses]
        if inside.count(True) == inside.count(False) == 1:
            return inside.index(False)
        return None

    def _stop_at_frame(self, edge, line_id, index):
        endpoints = _ends(edge)
        start, end = endpoints
        sloped = abs(end.Z() - start.Z()) > self.tolerance
        # A longitudinal on a sloping plate follows X at a fixed breadth.
        # Only straight slopes have a unique place at each station.
        if (abs(end.X() - start.X()) <= self.tolerance or abs(end.Y() - start.Y()) > self.tolerance
                or (sloped and BRepAdaptor_Curve(edge).GetType() != GeomAbs_Line)):
            return edge
        hull = self._candidate_hull(edge)
        context = {
            "line_id": line_id,
            "segment": index,
            "original_endpoints_mm": [point.Coord() for point in endpoints],
        }
        hit_points = []
        touches = [False, False]
        interior_hit = False
        if hull is not None:
            section = BRepAlgoAPI_Section(edge, hull, False)
            section.SetFuzzyValue(self.tolerance)
            section.SetNonDestructive(True)
            section.Build()
            if not section.IsDone() or section.HasErrors():
                raise RuntimeError(f"{line_id} 与船壳求交失败。")
            shape = section.Shape()
            vertices = TopExp_Explorer(shape, TopAbs_VERTEX)
            while vertices.More():
                point = BRep_Tool.Pnt(topods.Vertex(vertices.Current()))
                hit_points.append(point)
                near_ends = [point.Distance(endpoint) <= self.tolerance for endpoint in endpoints]
                interior_hit |= not any(near_ends)
                touches = [old or near for old, near in zip(touches, near_ends)]
                vertices.Next()
            if TopExp_Explorer(shape, TopAbs_EDGE).More():
                return self._unresolved(edge, context, "edge_on_shell",
                                        shell_intersections_mm=[point.Coord() for point in hit_points])

        shell_endpoints = list(endpoints)
        outside_end = None
        if interior_hit:
            hits = [point.Coord() for point in hit_points]
            crossings = _distinct_points(hit_points, self.tolerance)
            if len(crossings) == 1 and not any(touches):
                crossing = crossings[0]
                outside_end = self._outside_end_at_crossing(edge, crossing, sloped=sloped)
            if outside_end is None:
                return self._unresolved(edge, context, "interior_shell_contact", shell_intersections_mm=hits)
            shell_endpoints[outside_end] = crossing
            touches[outside_end] = True
            context["shell_intersections_mm"] = hits
            context["outside_end_index"] = outside_end

        triggers = [None, None]
        for end_index, point in enumerate(endpoints):
            vertex = BRepBuilderAPI_MakeVertex(point).Vertex()
            gap = self._near_hull_distance(vertex, line_id)
            touches[end_index] |= gap is not None and gap <= self.tolerance
            structures = self._near_bulkheads(vertex, line_id)
            kind = None
            if end_index == outside_end:
                kind = "shell_crossing"
            elif touches[end_index]:
                kind = "shell_contact"
            elif gap is not None and gap < MIN_END_HULL_CLEARANCE_MM:
                kind = "near_hull"
            elif structures:
                kind = "near_strong_structure"
            if kind is not None:
                triggers[end_index] = {"kind": kind, "hull_clearance_mm": gap,
                                       "strong_structure_clearances_mm": structures}
        if not any(triggers):
            return edge
        context["end_triggers"] = triggers
        for point, trigger in zip(endpoints, triggers):
            if (trigger is not None and trigger["kind"] == "near_hull" and outside_end is None
                    and self._inside_hull(point) is False):
                return self._unresolved(edge, context, "outside_hull_without_crossing")

        curve, first, last = BRep_Tool.Curve(edge)
        if curve is None or not (isfinite(first) and isfinite(last) and first < last):
            raise RuntimeError(f"{line_id} 缺少可裁剪的有限三维曲线。")
        low, high = sorted(point.X() for point in shell_endpoints)
        supports = [
            (station_id, x, "transverse_frame", None) for station_id, x in self.rule.stations
            if low + self.tolerance < x < high - self.tolerance
        ]
        supports.extend((station_id, x, "watertight_bulkhead", face)
                        for station_id, x, face in self._bulkheads
                        if low + self.tolerance < x < high - self.tolerance)
        if not supports:
            return self._drop(context, "no_internal_frame", shell_endpoints, touches)
        bounds = [first, last]
        cuts = []
        for end_index, (point, trigger) in enumerate(zip(shell_endpoints, triggers)):
            if trigger is None:
                continue
            rejected_clearances = []
            unverified_stations = []
            for station_id, x, kind, face in sorted(supports, key=lambda item: abs(item[1] - point.X())):
                parameter = _station_parameter(curve, first, last, x)
                if parameter is None:
                    return self._unresolved(edge, context, "ambiguous_frame_intersection",
                                            station_id=station_id, station_x_mm=x, touched_ends=touches)
                hit = curve.Value(parameter)
                vertex = BRepBuilderAPI_MakeVertex(hit).Vertex()
                if face is not None:
                    if self._distance(vertex, face, f"{line_id} 与 {station_id}") > self.tolerance:
                        continue
                if self._in_forward_region(hit):
                    inboard = self._inside_hull(hit)
                    if inboard is not True:
                        if inboard is None:
                            unverified_stations.append(station_id)
                        continue
                clearance = self._distance(vertex, self._shell_surface, f"{line_id} 在 {station_id}")
                structures = self._near_bulkheads(vertex, line_id)
                if clearance < MIN_END_HULL_CLEARANCE_MM or structures:
                    rejected_clearances.append({"station_id": station_id, "station_x_mm": x,
                                                "end_hull_clearance_mm": clearance,
                                                "strong_structure_clearances_mm": structures})
                    continue
                bounds[end_index] = parameter
                cuts.append({"end_index": end_index, "station_id": station_id, "station_x_mm": x,
                             "new_endpoint_mm": hit.Coord(), "support_kind": kind,
                             "end_hull_clearance_mm": clearance})
                if rejected_clearances:
                    cuts[-1]["skipped_for_hull_clearance"] = rejected_clearances
                if end_index == outside_end:
                    cuts[-1]["shell_endpoint_mm"] = point.Coord()
                break
            else:
                if unverified_stations:
                    return self._unresolved(edge, context, "unverified_forward_support",
                                            station_ids=unverified_stations, end_index=end_index)
                if rejected_clearances:
                    return self._drop(context, "insufficient_hull_clearance", shell_endpoints, touches,
                                      end_index=end_index, skipped_for_hull_clearance=rejected_clearances)
                return self._drop(context, "no_internal_support_contact", shell_endpoints, touches,
                                  end_index=end_index)
        if bounds[0] >= bounds[1]:
            return self._drop(context, "empty_after_trim", shell_endpoints, touches, cuts=cuts)
        maker = BRepBuilderAPI_MakeEdge(curve, *bounds)
        if not maker.IsDone():
            raise RuntimeError(f"{line_id} 在强框处裁边失败。")
        trimmed = maker.Edge()
        if edge_length(trimmed) <= self.tolerance:
            return self._drop(context, "empty_after_trim", shell_endpoints, touches, cuts=cuts)
        if edge.Orientation() == TopAbs_REVERSED:
            trimmed.Reverse()
        self.events.append({"kind": "hull_edge_trimmed", **context, "cuts": cuts})
        return trimmed

    def _drop(self, context, reason, shell_endpoints, touches, **details):
        self.events.append({
            "kind": "hull_edge_dropped", **context,
            "reason": reason, "action": "drop", "touched_ends": touches,
            "required_hull_clearance_mm": MIN_END_HULL_CLEARANCE_MM,
            "removed_inboard_endpoints_mm": [point.Coord() for point in shell_endpoints],
            **details,
        })
        return None

    def _unresolved(self, edge, context, reason, **details):
        action = self.rule.missing_frame
        self.events.append({
            "kind": "hull_edge_unresolved", **context, "needs_review": True,
            "reason": reason, "action": action, **details,
        })
        if action == "error":
            raise RuntimeError(f"{context['line_id']} 无法确定强框收边位置（{reason}）。")
        return edge if action == "keep" else None
