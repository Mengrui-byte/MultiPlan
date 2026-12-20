"""Trim horizontal deck outlines using the verified center-out rounded boundary."""

from dataclasses import replace
from math import isfinite, sqrt

from OCC.Core.Bnd import Bnd_Box
from OCC.Core.BRepAdaptor import BRepAdaptor_Curve
from OCC.Core.BRepAlgoAPI import BRepAlgoAPI_Common, BRepAlgoAPI_Cut, BRepAlgoAPI_Section
from OCC.Core.BRepBndLib import brepbndlib
from OCC.Core.BRepBuilderAPI import (
    BRepBuilderAPI_MakeEdge,
    BRepBuilderAPI_MakeFace,
    BRepBuilderAPI_MakeVertex,
    BRepBuilderAPI_MakeWire,
)
from OCC.Core.BRepCheck import BRepCheck_Analyzer
from OCC.Core.BRepClass import BRepClass_FaceClassifier
from OCC.Core.BRepExtrema import BRepExtrema_DistShapeShape
from OCC.Core.BRepTools import breptools
from OCC.Core.GC import GC_MakeArcOfCircle
from OCC.Core.TopAbs import TopAbs_EDGE, TopAbs_FACE, TopAbs_IN, TopAbs_ON
from OCC.Core.TopoDS import topods
from OCC.Core.TopTools import TopTools_ListOfShape
from OCC.Core.gp import gp_Dir, gp_Pln, gp_Pnt

from jicang.apply_openings import boolean_result
from jicang.hull_plane_facesV2 import face_area, make_clipping_face
from jicang.platform_compartment_linesV2 import edge_length, unique_subshapes

from .geometry import compound


class _InvalidTrim(RuntimeError):
    pass


def _bounds(shape):
    result = Bnd_Box()
    brepbndlib.AddOptimal(shape, result, False, False)
    return result.Get()


def _distance(point, shape):
    query = BRepExtrema_DistShapeShape(BRepBuilderAPI_MakeVertex(point).Vertex(), shape)
    return query.Value() if query.IsDone() and isfinite(query.Value()) else None


def _point_on_panel(panel, point, tolerance):
    return BRepClass_FaceClassifier(panel, point, tolerance).State() in (TopAbs_IN, TopAbs_ON)


def _line(start, end):
    maker = BRepBuilderAPI_MakeEdge(start, end)
    if not maker.IsDone():
        raise _InvalidTrim("invalid_boundary_edge")
    return maker.Edge()


def _rounded_link(start, end, maximum_radius, tolerance):
    dx, dy = end.X() - start.X(), end.Y() - start.Y()
    if abs(dx) <= tolerance:
        return [_line(start, end)], None
    radius = min(maximum_radius, abs(dx) / 10, abs(dy) / 10)
    sx = 1 if dx > 0 else -1
    sy = 1 if dy > 0 else -1
    diagonal = radius / sqrt(2)
    x, y, z = end.X(), start.Y(), start.Z()
    arc_start = gp_Pnt(x - sx * radius, y, z)
    arc_middle = gp_Pnt(x + sx * (diagonal - radius), y + sy * (radius - diagonal), z)
    arc_end = gp_Pnt(x, y + sy * radius, z)
    arc = GC_MakeArcOfCircle(arc_start, arc_middle, arc_end)
    if not arc.IsDone():
        raise _InvalidTrim("invalid_rounded_corner")
    arc_edge = BRepBuilderAPI_MakeEdge(arc.Value())
    if not arc_edge.IsDone():
        raise _InvalidTrim("invalid_rounded_corner")
    return [_line(start, arc_start), arc_edge.Edge(), _line(arc_end, end)], radius


def _closed_region(points, baseline, radius, tolerance):
    ordered = [picked[2] for picked in points]
    # The center index need not be the median of the selected probes.
    start = next(index for index, picked in enumerate(points) if picked[3])
    # Two X-first departures along Y=0 would overlap in opposite directions.
    diagonal_center = all(abs(ordered[start + direction].X() - ordered[start].X()) > tolerance
                          for direction in (-1, 1))
    branches = []
    radii = []
    for direction in (1, -1):
        branch = []
        for index in range(start, (len(ordered) - 1) if direction > 0 else 0, direction):
            if index == start and diagonal_center:
                branch.append(_line(ordered[index], ordered[index + direction]))
                continue
            edges, effective = _rounded_link(ordered[index], ordered[index + direction], radius, tolerance)
            branch.extend(edges)
            if effective is not None:
                radii.append(effective)
        branches.append(branch)
    positive, negative = branches
    a, b = ordered[0], ordered[-1]
    foot_a, foot_b = gp_Pnt(baseline, a.Y(), a.Z()), gp_Pnt(baseline, b.Y(), b.Z())
    edges = [_line(foot_a, a)]
    edges.extend(topods.Edge(edge.Reversed()) for edge in reversed(negative))
    edges.extend(positive)
    edges.append(_line(b, foot_b))
    wire = BRepBuilderAPI_MakeWire()
    for edge in (*edges, _line(foot_b, foot_a)):
        wire.Add(edge)
        if not wire.IsDone():
            raise _InvalidTrim("disconnected_boundary")
    face = BRepBuilderAPI_MakeFace(wire.Wire(), True)
    if not face.IsDone() or not BRepCheck_Analyzer(face.Face()).IsValid():
        raise _InvalidTrim("invalid_boundary_region")
    return face.Face(), (foot_a, foot_b), radii, diagonal_center


def _not_valid(report, reason):
    return {"status": "no_valid_trim", "reason": reason, **report}


def _retained_face(original, region, tolerance):
    outside = BRepAlgoAPI_Cut()
    common = BRepAlgoAPI_Common()
    # Keep the established geometric tolerance and use the same pre-openings
    # panel in both operations so a clipped hole is never mistaken for material.
    for operation, a, b in ((outside, region, original), (common, original, region)):
        arguments, tools = TopTools_ListOfShape(), TopTools_ListOfShape()
        arguments.Append(a)
        tools.Append(b)
        operation.SetArguments(arguments)
        operation.SetTools(tools)
        operation.SetNonDestructive(True)
        operation.SetFuzzyValue(tolerance)
        operation.Build()
        if not operation.IsDone() or operation.HasErrors() or operation.Shape().IsNull():
            raise _InvalidTrim("boundary_boolean_failed")
    outside_area = sum(face_area(face) for face in unique_subshapes(outside.Shape(), TopAbs_FACE))
    area_tolerance = max(tolerance**2, face_area(region) * 1e-9)
    if outside_area > area_tolerance:
        raise _InvalidTrim("boundary_outside_plate")
    candidates = unique_subshapes(common.Shape(), TopAbs_FACE)
    if len(candidates) != 1 or not BRepCheck_Analyzer(candidates[0]).IsValid():
        raise _InvalidTrim("no_single_valid_deck_face")
    return candidates[0], area_tolerance


def _fr_window(deck, x_bounds_mm):
    return make_clipping_face("z", (0, 0, deck.z_mm), {"x": x_bounds_mm, "y": deck.y_bounds_mm})


def boundary_geometry_in_range(deck, trimmed_face, x_bounds_mm, tolerance):
    """Clip the original template for the separate IGS, without the new hull-side steps."""
    window = _fr_window(deck, x_bounds_mm)
    outline = boolean_result(BRepAlgoAPI_Common(), breptools.OuterWire(trimmed_face),
                             window, tolerance, f"{deck.panel_id} 截取边界")
    plate = boolean_result(BRepAlgoAPI_Common(), trimmed_face, window, tolerance, f"{deck.panel_id} 截取板面")
    edges = [edge for edge in unique_subshapes(outline, TopAbs_EDGE) if edge_length(edge) > tolerance]
    faces = unique_subshapes(plate, TopAbs_FACE)
    if any(not BRepCheck_Analyzer(face).IsValid() for face in faces):
        raise ValueError(f"{deck.panel_id} 的 FR 区间截取结果包含无效板面。")
    return edges, faces


def _single_fr_face(shape):
    panels = unique_subshapes(shape, TopAbs_FACE)
    if len(panels) != 1 or not BRepCheck_Analyzer(panels[0]).IsValid():
        raise _InvalidTrim("no_single_valid_fr_deck_face")
    return panels[0]


def _apply_fr_trim(deck, original_face, trimmed_face, x_bounds_mm, tolerance):
    # Keep the original plate outside the window. Subtracting the offcuts in
    # one operation avoids a seam through openings that cross an FR limit.
    window = _fr_window(deck, x_bounds_mm)
    offcuts = boolean_result(BRepAlgoAPI_Cut(), window, trimmed_face, tolerance, f"{deck.panel_id} 计算区间余料")
    if not unique_subshapes(offcuts, TopAbs_FACE):
        return original_face
    result = boolean_result(BRepAlgoAPI_Cut(), original_face, offcuts, tolerance, f"{deck.panel_id} 局部裁剪")
    return _single_fr_face(result)


class DeckBoundaryTrimmer:
    """Derive a plate boundary from finite hull sections and valid deck points."""

    def __init__(self, hull, tolerance):
        self.hull = hull
        self.tolerance = tolerance
        self._sections = {}

    def _clearance(self, x, point):
        if x not in self._sections:
            plane = gp_Pln(gp_Pnt(x, 0, 0), gp_Dir(1, 0, 0))
            section = BRepAlgoAPI_Section(self.hull, plane, False)
            section.SetNonDestructive(True)
            section.ComputePCurveOn1(True)
            section.Approximation(False)
            section.Build()
            edges = ()
            if section.IsDone() and not section.HasErrors() and not section.Shape().IsNull():
                edges = tuple(edge for edge in unique_subshapes(section.Shape(), TopAbs_EDGE)
                              if edge_length(edge) > self.tolerance)
            self._sections[x] = compound(edges) if edges else None
        cross = self._sections[x]
        return None if cross is None else _distance(point, cross)

    def _select(self, deck, face, candidates, y_values, minimum):
        def candidate_at(y, start, middle=False):
            for index in range(start, len(candidates)):
                station, x = candidates[index]
                point = gp_Pnt(x, y, deck.z_mm)
                if _point_on_panel(face, point, self.tolerance):
                    distance = self._clearance(x, point)
                    if distance is not None and distance >= minimum:
                        return index, (station, distance, point, middle)
            return None

        middle = y_values.index(0)
        seed = candidate_at(y_values[middle], 0, middle=True)
        if seed is None:
            return []
        start, picked = seed
        result = [picked]
        for direction in (-1, 1):
            cursor = start
            stop = len(y_values) if direction > 0 else -1
            for index in range(middle + direction, stop, direction):
                found = candidate_at(y_values[index], cursor)
                if found is not None:
                    cursor, picked = found
                    result.append(picked)
        return sorted(result, key=lambda item: item[2].Y())

    def _trim_template(self, deck, original, stations, settings):
        tolerance = self.tolerance
        low, baseline = deck.x_bounds_mm
        original_bounds = _bounds(original.face)
        original_x = [original_bounds[0], original_bounds[3]]
        y_values = sorted(settings.y_stations_mm)
        report = {
            "panel_id": deck.panel_id,
            "z_mm": deck.z_mm,
            "baseline_x_mm": baseline,
            "original_x_mm": original_x,
            "trimmed_x_mm": original_x,
            "original_y_mm": [original_bounds[1], original_bounds[4]],
            "trimmed_y_mm": [original_bounds[1], original_bounds[4]],
            "original_area_mm2": original.area,
            "trimmed_area_mm2": original.area,
            "removed_area_mm2": 0.0,
            "template": "right_bottom",
            "min_dist_required_mm": settings.min_dist_required_mm,
            "template_radius_mm": settings.template_radius_mm,
            "template_segments": 0,
            "effective_radii_mm": [],
            "selected_points_mm": [],
            "selected_stations": [],
            "skipped_y_stations_mm": y_values,
        }
        if not settings.applies_to(deck, tolerance):
            return original, _not_valid(report, "not_eligible_horizontal_deck")
        if abs(original_x[1] - baseline) > tolerance:
            return original, _not_valid(report, "missing_baseline")
        available = {x: station for station, x in stations if low - tolerance <= x < baseline - tolerance}
        candidates = [(available[x], x) for x in sorted(available)]
        report.update(x_candidates_mm=[x for _, x in candidates], y_stations_mm=y_values)
        selected = self._select(deck, original.face, candidates, y_values, settings.min_dist_required_mm)
        selected_y = {point.Y() for _, _, point, _ in selected}
        report.update(
            selected_points_mm=[list(point.Coord()) for _, _, point, _ in selected],
            selected_stations=[{"station_id": station, "point_mm": list(point.Coord()), "clearance_mm": distance}
                               for station, distance, point, _ in selected],
            skipped_y_stations_mm=[y for y in y_values if y not in selected_y],
        )
        if not selected:
            return original, _not_valid(report, "no_valid_center_station")
        report["min_selected_clearance_mm"] = min(distance for _, distance, _, _ in selected)
        if not min(selected_y) < 0 < max(selected_y):
            return original, _not_valid(report, "insufficient_left_or_right_stations")

        try:
            region, feet, radii, diagonal_center = _closed_region(
                selected, baseline, settings.template_radius_mm, tolerance,
            )
            report["center_transition"] = "diagonal" if diagonal_center else "right_bottom"
            outline = breptools.OuterWire(original.face)
            if any((distance := _distance(point, outline)) is None or distance > tolerance for point in feet):
                raise _InvalidTrim("baseline_connectors_outside_outline")
            report.update(baseline_endpoints_mm=[list(point.Coord()) for point in feet])
            trimmed, area_tolerance = _retained_face(original.face, region, tolerance)
        except _InvalidTrim as exc:
            return original, _not_valid(report, str(exc))

        bounds = _bounds(trimmed)
        if abs(bounds[3] - baseline) > tolerance:
            return original, _not_valid(report, "retained_face_missing_baseline")
        area = face_area(trimmed)
        removed = original.area - area
        if removed <= area_tolerance:
            return original, _not_valid(report, "no_measurable_trim")
        if abs(face_area(region) - area) > area_tolerance:
            return original, _not_valid(report, "retained_face_loses_boundary_region")

        report.update(status="applied", trimmed_x_mm=[bounds[0], bounds[3]], trimmed_y_mm=[bounds[1], bounds[4]],
                      trimmed_area_mm2=area, removed_area_mm2=removed, effective_radii_mm=radii,
                      template_segments=len(radii))
        return replace(original, face=trimmed, area=area), report

    def trim(self, deck, original, stations, settings, *, fr_shapes=None):
        # Always select candidates on the full hull plate, even before the start FR.
        template, report = self._trim_template(deck, original, stations, settings)
        pair = settings.fr_ranges.get(deck.parent_panel_id or deck.panel_id)
        tolerance = self.tolerance
        if not pair or not settings.applies_to(deck, tolerance):
            return template, report

        station_x = dict(stations)
        limits = tuple(station_x[fr] for fr in pair)
        low, high = report["original_x_mm"]
        start = max(deck.x_bounds_mm[0], low, limits[0])
        end = min(deck.x_bounds_mm[1], high, limits[1])
        fr = report["fr_boundary"] = {
            "stations": pair, "x_mm": limits, "active_x_mm": None,
            "edge_count": 0, "face_count": 0, "area_mm2": 0.0,
        }
        if end - start <= tolerance:
            report.update(status="no_valid_trim", reason="outside_fr_range", trimmed_x_mm=[low, high],
                          trimmed_y_mm=report["original_y_mm"], trimmed_area_mm2=original.area, removed_area_mm2=0.0)
            return original, report
        fr["active_x_mm"] = [start, end]

        # The start FR is a physical end of the plate. Keep this limit even
        # when the template fails and the hull outline must be retained.
        plate = original.face
        if start > low + tolerance:
            keep = _fr_window(deck, (start, deck.x_bounds_mm[1]))
            clipped = boolean_result(BRepAlgoAPI_Common(), plate, keep, tolerance, f"{deck.panel_id} 起始肋位截断")
            plate = _single_fr_face(clipped)

        result = plate
        if report["status"] == "applied":
            try:
                if start <= low + tolerance and end >= high - tolerance:
                    result = template.face
                else:
                    result = _apply_fr_trim(deck, plate, template.face, (start, end), tolerance)
            except _InvalidTrim as exc:
                report.update(status="no_valid_trim", reason=str(exc))
            else:
                edges, faces = boundary_geometry_in_range(deck, template.face, limits, tolerance)
                fr.update(edge_count=len(edges), face_count=len(faces), area_mm2=sum(face_area(f) for f in faces))
                if fr_shapes is not None:
                    fr_shapes.extend(edges)
                    fr_shapes.extend(faces)

        bounds = _bounds(result)
        area = face_area(result)
        removed = original.area - area
        if removed <= max(tolerance**2, original.area * 1e-9):
            report.update(status="no_valid_trim", reason=report.get("reason", "no_measurable_fr_trim"),
                          trimmed_x_mm=[low, high], trimmed_y_mm=report["original_y_mm"],
                          trimmed_area_mm2=original.area, removed_area_mm2=0.0)
            return original, report
        if report["status"] != "applied":
            fr["template_skip_reason"] = report.pop("reason")
        report.update(status="applied", trimmed_x_mm=[bounds[0], bounds[3]], trimmed_y_mm=[bounds[1], bounds[4]],
                      trimmed_area_mm2=area, removed_area_mm2=removed)
        return replace(original, face=result, area=area), report
