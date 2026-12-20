"""Build fixed-Y bulkheads over station spans backed by the input shell."""

from collections import defaultdict
from dataclasses import replace
from pathlib import Path

from OCC.Core.Bnd import Bnd_Box
from OCC.Core.BRep import BRep_Tool
from OCC.Core.BRepAlgoAPI import BRepAlgoAPI_Common, BRepAlgoAPI_Section
from OCC.Core.BRepBndLib import brepbndlib
from OCC.Core.BRepBuilderAPI import BRepBuilderAPI_MakeEdge, BRepBuilderAPI_Sewing
from OCC.Core.TopAbs import TopAbs_EDGE, TopAbs_VERTEX
from OCC.Core.TopExp import TopExp_Explorer
from OCC.Core.TopoDS import topods
from OCC.Core.gp import gp_Dir, gp_Pln, gp_Pnt

from jicang.apply_openings import boolean_result
from jicang.fine1010 import get_face_boundary_edges
from jicang.hull_plane_facesV2 import HullPlaneError, build_hull_faces, make_clipping_face
from jicang.platform_compartment_linesV2 import bounding_box, edge_length, unique_subshapes

from .compartment_faces import CompartmentFace
from .compartments import build_compartment_stiffeners
from .geometry import measure_edge_contact
from .model import Component, LineRequest, LineSegment
from .profile_segmentation import segment_profile
from .wall_top import top_z, upper_profile


FORWARD_SEAM_Y_MM = 23100.0


def _bounds(shape):
    box = Bnd_Box()
    brepbndlib.AddOptimal(shape, box, False, False)
    box.SetGap(0.0)
    return box.Get()


def _section(shape, tool, tolerance, label):
    section = BRepAlgoAPI_Section(shape, tool, False)
    section.SetNonDestructive(True)
    section.SetFuzzyValue(tolerance)
    section.Build()
    if not section.IsDone() or section.HasErrors():
        raise HullPlaneError(f"{label} 的船壳截线求交失败。")
    return section.Shape()


def _merge_intervals(intervals, tolerance):
    merged = []
    for low, high in sorted(intervals):
        if high - low <= tolerance:
            continue
        if merged and low <= merged[-1][1] + tolerance:
            merged[-1] = (merged[-1][0], max(merged[-1][1], high))
        else:
            merged.append((low, high))
    return merged


def _missing_ranges(target, actual, tolerance):
    missing = []
    start, end = target
    for low, high in _merge_intervals(actual, tolerance):
        if low - start > tolerance:
            missing.append([start, low])
        start = max(start, high)
    if end - start > tolerance:
        missing.append([start, end])
    return missing


def _shell_spans(shell_section, y, target, floor, upper, tolerance, label):
    if not unique_subshapes(shell_section, TopAbs_EDGE):
        return ()
    low, high = target
    carrier = make_clipping_face(
        "y", ((low + high) / 2, y, (floor + upper) / 2),
        {"x": target, "z": (floor, upper)},
    )
    clipped = boolean_result(BRepAlgoAPI_Common(), shell_section, carrier, tolerance, label)
    intervals = []
    for edge in unique_subshapes(clipped, TopAbs_EDGE):
        x0, _, z0, x1, _, _ = _bounds(edge)
        if z0 < upper - tolerance:
            intervals.append((max(low, x0), min(high, x1)))
    return _merge_intervals(intervals, tolerance)


def _shell_height(shell_section, x, y, floor, upper, tolerance, label):
    probe = BRepBuilderAPI_MakeEdge(gp_Pnt(x, y, floor), gp_Pnt(x, y, upper)).Edge()
    section = _section(shell_section, probe, tolerance, label)
    explorer = TopExp_Explorer(section, TopAbs_VERTEX)
    heights = []
    while explorer.More():
        height = BRep_Tool.Pnt(topods.Vertex(explorer.Current())).Z()
        if height < upper - tolerance and all(abs(height - old) > tolerance for old in heights):
            heights.append(height)
        explorer.Next()
    if len(heights) != 1:
        return None
    return heights[0]


def _verify_wall(face, shell_section, span, upper, tolerance, label):
    low, high = span
    x0, _, _, x1, _, z1 = _bounds(face)
    if max(abs(x0 - low), abs(x1 - high), abs(z1 - upper)) > tolerance:
        raise HullPlaneError(f"{label} 的实测壁面范围不完整。")
    bottom = []
    top = []
    for edge in unique_subshapes(face, TopAbs_EDGE):
        a, _, z0, b, _, z1 = _bounds(edge)
        if min(z0, z1) >= upper - tolerance:
            top.append((a, b))
        elif max(abs(a - low), abs(b - low)) > tolerance and max(abs(a - high), abs(b - high)) > tolerance:
            overlap = boolean_result(BRepAlgoAPI_Common(), edge, shell_section, tolerance, label)
            contact = sum(edge_length(part) for part in unique_subshapes(overlap, TopAbs_EDGE))
            if abs(edge_length(edge) - contact) > tolerance:
                raise HullPlaneError(f"{label} 的下沿包含未贴合原始船壳的边。")
            bottom.append((a, b))
    if _missing_ranges(span, top, tolerance) or _missing_ranges(span, bottom, tolerance):
        raise HullPlaneError(f"{label} 的上沿或船壳接合线覆盖不完整。")


def _make_wall(hull, shell_section, y, span, floor, upper, tolerance, label):
    low, high = span
    midpoint = (low + high) / 2
    base = _shell_height(shell_section, midpoint, y, floor, upper, tolerance, label)
    if base is None:
        raise HullPlaneError(f"{label} 的船壳下沿位置不明确。")
    centers = [(midpoint, y, (base + upper) / 2)]
    bounds = {"x": span, "z": (floor, upper)}
    try:
        result, = build_hull_faces(hull, "y", centers, bounds, tolerance=tolerance, method="split")
    except HullPlaneError as original:
        sewing = BRepBuilderAPI_Sewing(tolerance)
        sewing.Add(hull)
        sewing.Perform()
        try:
            result, = build_hull_faces(sewing.SewedShape(), "y", centers, bounds,
                                       tolerance=tolerance, method="split")
        except HullPlaneError as error:
            raise error from original
    _verify_wall(result.face, shell_section, span, upper, tolerance, label)
    return result


def build_longitudinal_bulkheads(hull, deck_faces, overview, stations, tolerance, *,
                                 original_support_faces=None):
    """Return each hull-supported longitudinal wall piece and its range audit."""
    station_positions = dict(stations)
    positions = sorted(station_positions.values())
    forward_start = station_positions.get("FR12")
    forward_end = station_positions.get("FR46")
    floor = _bounds(hull)[2] - max(100 * tolerance, 1.0)
    components, reports = [], []
    for wall in overview.longitudinal_bulkheads:
        y = wall.y_mm
        profile = upper_profile(overview, wall)
        support = next(((deck, face) for deck, face in deck_faces
                        if (deck.parent_panel_id or deck.panel_id) == wall.upper_panel_id
                        and deck.y_bounds_mm[0] - tolerance <= y <= deck.y_bounds_mm[1] + tolerance), None)
        if support is None:
            raise HullPlaneError(f"{wall.id} 找不到对应的支撑甲板。")
        upper_deck, upper_face = support
        upper = top_z(profile, y, tolerance) if profile else upper_deck.z_mm
        original_upper = (original_support_faces or {}).get(upper_deck.panel_id, upper_face)
        target = wall.x_bounds_mm
        label = wall.id
        plane = gp_Pln(gp_Pnt(0.0, y, 0.0), gp_Dir(0.0, 1.0, 0.0))
        shell_section = _section(hull, plane, tolerance, label)
        spans = _shell_spans(shell_section, y, target, floor, upper, tolerance, label)
        built, rejected = [], []
        for start, end in spans:
            usable = [x for x in positions if start - tolerance <= x <= end + tolerance]
            if len(usable) < 2:
                continue
            full = (usable[0], usable[-1])
            try:
                result = _make_wall(hull, shell_section, y, full, floor, upper, tolerance, label)
            except (HullPlaneError, RuntimeError) as error:
                # A bad seam in one bay should leave other verified bays available.
                rejected.append({"x_mm": list(full), "reason": str(error)})
                for low, high in zip(usable, usable[1:]):
                    piece = (low, high)
                    try:
                        result = _make_wall(hull, shell_section, y, piece, floor, upper, tolerance, label)
                    except (HullPlaneError, RuntimeError) as error:
                        rejected.append({"x_mm": list(piece), "reason": str(error)})
                        continue
                    built.append((piece, result))
            else:
                built.append((full, result))
        piece_reports = []
        for index, (span, result) in enumerate(built, 1):
            piece_id = label if len(built) == 1 else f"{label}-P{index:02d}"
            attributes = {
                "id": piece_id, "owner_id": label, "y_mm": y,
                "x_bounds_mm": list(span), "upper_panel_id": wall.upper_panel_id,
                "upper_z_mm": upper, "area_mm2": result.area,
                "lower_boundary": "raw_hull_longitudinal_section",
            }
            if (len(built) > 1 and abs(abs(y) - FORWARD_SEAM_Y_MM) <= tolerance
                    and forward_start is not None and forward_end is not None):
                attributes["forward_vertical_span_mm"] = (forward_start, forward_end)
            boundary, after = measure_edge_contact(result.face, upper_face, "z", upper, tolerance)
            before = after
            if original_upper is not upper_face:
                _, before = measure_edge_contact(result.face, original_upper, "z", upper, tolerance)
            attributes["upper_contact"] = {
                "panel_id": upper_deck.panel_id, "boundary_mm": boundary, "contact_mm": after,
                "before_deck_boundary_trim_mm": before, "lost_contact_mm": max(0.0, before - after),
                "unmatched_mm": abs(boundary - after),
                "status": "full_contact" if abs(boundary - after) <= tolerance else "needs_review",
            }
            components.append(Component(piece_id, "longitudinal_bulkhead", result.face, attributes))
            piece_reports.append(attributes.copy())
        actual = [item[0] for item in built]
        missing = _missing_ranges(target, actual, tolerance)
        reports.append({
            "id": label, "y_mm": y, "start_station_id": wall.start_station_id,
            "end_station_id": wall.end_station_id, "target_x_mm": list(target),
            "actual_x_ranges_mm": [list(span) for span in _merge_intervals(actual, tolerance)],
            "not_generated_x_mm": missing, "upper_panel_id": wall.upper_panel_id,
            "status": "partial" if built and missing else "built" if built else "no_shell_coverage",
            "pieces": piece_reports, "failed_sections": rejected,
        })
    return tuple(components), reports


def _vertical_boundary_intervals(wall, station_x, tolerance):
    intervals = []
    for edge in get_face_boundary_edges(wall.shape):
        if BRep_Tool.Degenerated(edge):
            continue
        x0, y0, z0, x1, y1, z1 = _bounds(edge)
        if (max(abs(x0 - station_x), abs(x1 - station_x)) <= tolerance
                and max(abs(y0 - wall.attributes["y_mm"]), abs(y1 - wall.attributes["y_mm"])) <= tolerance):
            intervals.append((z0, z1))
    return _merge_intervals(intervals, tolerance)


def _forward_vertical_seam_ribs(walls, rule, tolerance):
    """Restore one vertical rib where two pieces share an internal station edge."""
    pieces_by_wall = defaultdict(list)
    ribs = defaultdict(list)
    replaced_candidates = defaultdict(set)
    for wall in walls:
        if ("forward_vertical_span_mm" in wall.attributes
                and abs(abs(wall.attributes["y_mm"]) - FORWARD_SEAM_Y_MM) <= tolerance):
            pieces_by_wall[wall.attributes["owner_id"]].append(wall)
    for pieces in pieces_by_wall.values():
        pieces.sort(key=lambda wall: wall.attributes["x_bounds_mm"])
        for left, right in zip(pieces, pieces[1:]):
            seam_x = left.attributes["x_bounds_mm"][1]
            forward_start, forward_end = left.attributes["forward_vertical_span_mm"]
            if (abs(seam_x - right.attributes["x_bounds_mm"][0]) > tolerance
                    or seam_x < forward_start - tolerance or seam_x > forward_end + tolerance):
                continue
            station_x = next((value for value in rule.values_mm if abs(value - seam_x) <= tolerance), None)
            if station_x is None:
                continue
            left_intervals = _vertical_boundary_intervals(left, station_x, tolerance)
            right_intervals = _vertical_boundary_intervals(right, station_x, tolerance)
            shared = _merge_intervals(
                ((max(left_low, right_low), min(left_high, right_high))
                 for left_low, left_high in left_intervals for right_low, right_high in right_intervals),
                tolerance,
            )
            if not shared:
                continue
            candidate_id = f"{rule.id}-{station_x:+g}"
            candidate = LineRequest(candidate_id, "compartment_stiffener", rule.value_axis, station_x)
            for wall in (left, right):
                replaced_candidates[wall.id].add(candidate_id)
            y = left.attributes["y_mm"]
            for index, (low, high) in enumerate(shared, 1):
                edge = BRepBuilderAPI_MakeEdge(gp_Pnt(station_x, y, low), gp_Pnt(station_x, y, high)).Edge()
                line_id = f"{left.id}-{candidate_id}-SEAM-{index:02d}"
                ribs[left.id].append(LineSegment(line_id, "compartment_stiffener", edge, candidate, left.id))
    return ribs, replaced_candidates


def build_longitudinal_bulkhead_stiffeners(walls, rules, finisher, tolerance):
    """Lay out X and Z profiles with the existing shell and panel finishers."""
    walls = tuple(walls)
    selected = tuple(rule for rule in rules if rule.id in {"Z_LEVEL_X", "X_FRAME_Z"})
    vertical_rule = next((rule for rule in selected if rule.id == "X_FRAME_Z"), None)
    seam_ribs, replaced_candidates = (
        _forward_vertical_seam_ribs(walls, vertical_rule, tolerance) if vertical_rule else ({}, {})
    )
    builds = []
    for wall in walls:
        face = CompartmentFace(wall.id, wall.id, 0, wall.shape)
        build = build_compartment_stiffeners(
            Path(f"{wall.id}.igs"), wall.shape, selected, tolerance,
            edge_finisher=finisher, face_pieces=(face,),
        )
        boundary = tuple(
            (f"{wall.id}-EDGE-{index:03d}", "bulkhead_boundary", edge, bounding_box(edge, tolerance))
            for index, edge in enumerate(get_face_boundary_edges(wall.shape), 1)
            if not BRep_Tool.Degenerated(edge)
        )
        remaining = []
        replaced = replaced_candidates.get(wall.id, ())
        for line in build.lines:
            if line.candidate is not None and line.candidate.id in replaced:
                continue
            pieces, _ = segment_profile(line, boundary, tolerance, host_face_id=wall.id, split_crossings=False)
            remaining.extend(pieces)
        builds.append(replace(build, lines=tuple(remaining) + tuple(seam_ribs.get(wall.id, ()))))
    return tuple(builds)
