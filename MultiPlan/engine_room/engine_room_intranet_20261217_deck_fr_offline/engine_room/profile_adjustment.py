"""Apply and audit profile adjustments against finite geometry in the case."""

from collections import Counter
from dataclasses import replace
from math import dist

from OCC.Core.BRepAdaptor import BRepAdaptor_Curve
from OCC.Core.BRepAlgoAPI import BRepAlgoAPI_Common
from OCC.Core.BRepBuilderAPI import BRepBuilderAPI_MakeEdge, BRepBuilderAPI_MakeFace, BRepBuilderAPI_MakeVertex
from OCC.Core.BRepClass import BRepClass_FaceClassifier
from OCC.Core.BRepExtrema import BRepExtrema_DistShapeShape
from OCC.Core.GeomAbs import GeomAbs_Line
from OCC.Core.TopAbs import TopAbs_EDGE, TopAbs_IN
from OCC.Core.TopTools import TopTools_ListOfShape
from OCC.Core.gp import gp_Pnt

from jicang.fine1010 import get_edge_points
from jicang.platform_compartment_linesV2 import bounding_box, edge_length, unique_subshapes

from .model import Component
from .profile_segmentation import segment_profile
from .profile_supports import ProfileSupports


RULE_NAMES = {
    1: "型材扣除与舱室边界重合的区间",
    2: "在开孔边缘筋梁处截止",
    3: "与强结构过近时偏折",
    4: "连续型材绕人孔",
    5: "斜向型材间距过宽时增横筋",
    6: "近外板偏折并校核端头净距",
    7: "近外板退一档并补横筋或肘板",
    8: "纵桁与邻近纵骨之间补筋",
    9: "与外壳相交时退至强框或舱壁",
}
NEAR_EXAMPLE_MM = 300.0
WIDE_EXAMPLE_MM = 1000.0
BEND_START_MM = 75.0
HULL_END_CLEARANCE_MM = (600.0, 800.0)
MARKER_HEIGHT_MM = 200.0
RULE_1_DECK_LINE_KINDS = {
    "deck_longitudinal",
    "longitudinal_beam",
    "transverse_station",
    "debug_rib",
}


def _ordinary_profile(line):
    if line.kind in ("deck_longitudinal", "debug_rib"):
        return True
    return (line.kind == "compartment_stiffener" and line.candidate is not None
            and not line.candidate.id.startswith(("Y_MAIN_", "X_FRAME_")))


def _trim_at_compartments(line, host_id, traces, tolerance, report):
    parts, event = segment_profile(line, traces, tolerance, host_face_id=host_id, split_crossings=False)
    if event is not None:
        event["line_kind"] = line.kind
        report["events"].append(event)
    return parts


def _common_edges(first, second, tolerance):
    arguments, tools = TopTools_ListOfShape(), TopTools_ListOfShape()
    arguments.Append(first)
    tools.Append(second)
    op = BRepAlgoAPI_Common()
    op.SetArguments(arguments)
    op.SetTools(tools)
    op.SetNonDestructive(True)
    op.SetFuzzyValue(tolerance)
    op.Build()
    if not op.IsDone() or op.HasErrors():
        raise RuntimeError("型材检查的有限几何重合计算失败。")
    return unique_subshapes(op.Shape(), TopAbs_EDGE) if not op.Shape().IsNull() else ()


def _parallel_gap(first, second, tolerance):
    """Compare finite straight paths only when their along-line ranges overlap."""
    a, b = BRepAdaptor_Curve(first), BRepAdaptor_Curve(second)
    if a.GetType() != GeomAbs_Line or b.GetType() != GeomAbs_Line:
        return None
    p, q = sorted(point.Coord() for point in get_edge_points(first))
    r, s = sorted(point.Coord() for point in get_edge_points(second))
    if not a.Line().Direction().IsParallel(b.Line().Direction(), 1e-8):
        return None
    length = dist(p, q)
    if length <= tolerance:
        return None
    unit = tuple((v - u) / length for u, v in zip(p, q))
    start, end = sorted(sum((v - u) * d for u, v, d in zip(p, point, unit)) for point in (r, s))
    overlap = min(length, end) - max(0.0, start)
    if overlap <= tolerance:
        return None
    return a.Line().Distance(b.Line().Location()), overlap


def _add_event(report, rule, status, **details):
    report["events"].append({"rule": rule, "status": status, **details})


def _point_marker(id_prefix, point, rule, details):
    end = gp_Pnt(point.X(), point.Y(), point.Z() + MARKER_HEIGHT_MM)
    marker = BRepBuilderAPI_MakeEdge(point, end).Edge()
    return Component(id_prefix, "profile_adjustment_marker", marker, {
        "rule": rule, "preview_only": True, "point_mm": point.Coord(), **details,
    })


def _check_opening(deck, opening, lines, tolerance, report, markers, skip_marker_ids=()):
    maker = BRepBuilderAPI_MakeFace(opening.boundary, True)
    if not maker.IsDone():
        raise RuntimeError(f"{opening.id} 无法用于筋线截止检查。")
    hole = maker.Face()
    hole_box = bounding_box(hole, tolerance)
    endpoints = []
    for line in lines:
        if not _ordinary_profile(line) or bounding_box(line.edge, tolerance).IsOut(hole_box):
            continue
        for overlap in _common_edges(line.edge, hole, tolerance):
            if edge_length(overlap) <= tolerance:
                continue
            curve = BRepAdaptor_Curve(overlap)
            point = curve.Value((curve.FirstParameter() + curve.LastParameter()) / 2)
            if BRepClass_FaceClassifier(hole, point, tolerance).State() == TopAbs_IN:
                raise RuntimeError(f"{line.id} 穿越 {opening.id} 的内部。")
        for point in get_edge_points(line.edge):
            vertex = BRepBuilderAPI_MakeVertex(point).Vertex()
            gap = BRepExtrema_DistShapeShape(vertex, opening.boundary)
            if not gap.IsDone():
                raise RuntimeError(f"{line.id} 无法核对已开孔边界。")
            if gap.Value() <= tolerance:
                endpoints.append((line.id, point))
    _add_event(report, 2, "checked" if endpoints else "not_triggered",
               panel_id=deck.case.panel_id, opening_id=opening.id,
               geometric_stop_count=len(endpoints),
               stops=[{"line_id": line_id, "point_mm": point.Coord()} for line_id, point in endpoints])
    _add_event(report, 2, "pending", opening_id=opening.id, reason="缺少开孔边缘筋梁的构件及贴板接边。")
    _add_event(report, 4, "pending", opening_id=opening.id,
               reason="孔轮廓缺少人孔分类、连续型材要求及舾装确认的净距 A。")
    # 不画代表性截止点的开孔由 case 的 overview.skip_opening_marker_ids 给出（见 孟睿修改.md 第 3 条）。
    if endpoints and opening.id not in skip_marker_ids:
        line_id, point = endpoints[0]
        markers.append(_point_marker(f"PROFILE-R2-{opening.id}", point, 2, {
            "line_id": line_id, "opening_id": opening.id, "meaning": "代表性几何孔边截止点",
        }))


def _check_close_profiles(lines, host_id, traces, tolerance, report):
    parallel = {}
    for line in lines:
        if not _ordinary_profile(line):
            continue
        for support_id, kind, edge, _ in traces:
            if kind not in ("transverse_frame", "longitudinal_beam_web", "watertight_bulkhead"):
                continue
            gap = _parallel_gap(line.edge, edge, tolerance)
            if gap is not None and gap[0] > tolerance:
                parallel.setdefault(support_id, []).append((line, edge, *gap))
    for support_id, pairs in parallel.items():
        close = [(line, gap, overlap) for line, _, gap, overlap in pairs
                 if gap < NEAR_EXAMPLE_MM]
        for line, gap, overlap in close:
            _add_event(report, 3, "pending", host_face_id=host_id, line_id=line.id, support_id=support_id,
                       line_gap_mm=gap, parallel_overlap_mm=overlap,
                       reason="需确认示例阈值、型材宽度、偏折端点及连续性。")
    return parallel


def _check_wide_spacing(deck, parallel, beam_ids, tolerance, report):
    for support_id in sorted(beam_ids & parallel.keys()):
        nearest = {}
        for line, support_edge, gap, overlap in parallel[support_id]:
            a, b = get_edge_points(support_edge)
            c, d = get_edge_points(line.edge)
            # Rule 8 concerns a longitudinal layout gap, rather than transverse
            # frame spacing or a local closest-point distance at a line end.
            if max(abs(a.Y() - b.Y()), abs(a.Z() - b.Z())) > tolerance:
                continue
            side = "Y_POS" if (c.Y() + d.Y()) > (a.Y() + b.Y()) else "Y_NEG"
            if side not in nearest or gap < nearest[side][1]:
                nearest[side] = (line.id, gap, overlap)
        for side, (line_id, gap, overlap) in nearest.items():
            _add_event(report, 8, "pending" if gap > WIDE_EXAMPLE_MM else "not_triggered",
                       panel_id=deck.case.panel_id, support_id=support_id, side=side, line_id=line_id,
                       line_gap_mm=gap, parallel_overlap_mm=overlap,
                       reason="超出示例间距，需确认补筋范围和实际截面。" if gap > WIDE_EXAMPLE_MM else None)


def _summarize(report):
    for number, name in RULE_NAMES.items():
        events = [event for event in report["events"] if event["rule"] == number]
        counts = {status: sum(event["status"] == status for event in events)
                  for status in ("applied", "checked", "pending", "not_triggered")}
        status = ("pending" if counts["pending"] else "applied" if counts["applied"]
                  else "checked" if counts["checked"] else "not_triggered")
        report["rules"].append({"rule": number, "name": name, "status": status, "counts": counts})


def adjust_profiles(decks, compartments, frame_sides, beam_webs, tolerance, *,
                    watertight_bulkheads=(), longitudinal_bulkheads=(), compartment_sources=(),
                    trim_events=None, source=None, stations=None, confirmed_rules=None,
                    strong_frame_station_ids=(), wall_bay_ids=(), panel_traces=None,
                    skip_opening_marker_ids=()):
    """Remove profile intervals shared with compartment boundaries before registration."""
    report = {
        "source": str(source) if source is not None else None,
        "scope": "第 1 条对各类筋线只扣除与舱室边界重合的区间，保留点交。间距检查记录轴线几何距离。",
        "parameters_mm": {"near_example": NEAR_EXAMPLE_MM, "wide_example": WIDE_EXAMPLE_MM,
                          "bend_start": BEND_START_MM, "hull_end_clearance": HULL_END_CLEARANCE_MM},
        "rules": [], "events": [],
    }
    structural_faces = [(side.id, "transverse_frame", side.face) for side in frame_sides]
    structural_faces += [(web.case.id, "longitudinal_beam_web", web.face) for web in beam_webs]
    structural_faces += [(item.id, "watertight_bulkhead", item.shape) for item in watertight_bulkheads]
    structural_faces += [(item.id, "longitudinal_bulkhead", item.shape) for item in longitudinal_bulkheads]
    face_supports = ProfileSupports(compartment_sources, structural_faces, tolerance)
    beam_ids = {web.case.id for web in beam_webs}
    support_traces = {}
    markers, updated_decks, updated_rooms = [], [], []
    checked_support_ids = set()
    trace_count = 0
    for deck in decks:
        panel_id = deck.case.panel_id
        traces = face_supports.compartment_traces(deck.face, panel_id)
        checked_support_ids.update(ident for ident, _, _, _ in traces)
        trace_count += len(traces)
        lines = []
        for line in deck.lines:
            if line.kind in RULE_1_DECK_LINE_KINDS:
                lines.extend(_trim_at_compartments(line, panel_id, traces, tolerance, report))
            else:
                lines.append(line)
        structural_traces = face_supports.structural_traces(deck.face, panel_id)
        support_traces[panel_id] = traces + structural_traces
        parallel = _check_close_profiles(deck.lines, panel_id, structural_traces, tolerance, report)
        _check_wide_spacing(deck, parallel, beam_ids, tolerance, report)
        updated_decks.append(replace(deck, lines=tuple(lines)))
        for opening in deck.openings:
            _check_opening(deck, opening, deck.lines, tolerance, report, markers,
                           skip_marker_ids=skip_opening_marker_ids)
        z_end_mm = getattr(deck.case, "z_end_mm", None)
        if z_end_mm is not None and abs(z_end_mm - deck.case.z_mm) > tolerance:
            _add_event(report, 5, "pending", panel_id=panel_id,
                       reason="已生成斜板，仍需确认其斜向纵桁与纵骨对应档位、各整肋位补筋范围。")
    for room in compartments:
        lines_by_host = {}
        for line in room.lines:
            if line.kind == "compartment_stiffener":
                lines_by_host.setdefault(line.host_face_id, []).append(line)
        parts_by_id = {}
        for piece in room.faces:
            host_id = piece.id
            if host_lines := lines_by_host.get(host_id):
                traces = face_supports.compartment_traces(piece.face, piece.source_id)
                checked_support_ids.update(ident for ident, _, _, _ in traces)
                trace_count += len(traces)
                for line in host_lines:
                    parts_by_id[line.id] = _trim_at_compartments(line, host_id, traces, tolerance, report)
                structural_traces = face_supports.structural_traces(piece.face, host_id)
                support_traces[host_id] = traces + structural_traces
                ordinary_lines = [line for line in host_lines if _ordinary_profile(line)]
                if ordinary_lines:
                    _check_close_profiles(ordinary_lines, host_id, structural_traces, tolerance, report)
        lines = tuple(part for line in room.lines for part in parts_by_id.get(line.id, (line,)))
        counts, values = Counter(), {}
        for line in lines:
            if line.candidate is not None:
                value = line.candidate.position_mm
                rule_id = line.candidate.id.removesuffix(f"-{value:+g}")
                counts[rule_id] += 1
                values.setdefault(rule_id, set()).add(value)
        statistics = tuple({**record, "segments": counts[record["rule_id"]],
                            "active_values_mm": sorted(values.get(record["rule_id"], ()))}
                           for record in room.rule_statistics)
        updated_rooms.append(replace(room, lines=lines, rule_statistics=statistics))
    report["checked_support_ids"] = sorted(checked_support_ids)
    report["checked_support_trace_count"] = trace_count
    segmentation = [event for event in report["events"] if event["rule"] == 1 and event["status"] == "applied"]
    report["rule_1_segmentation"] = {
        "changed_parent_count": len(segmentation),
        "changed_by_kind": dict(Counter(event["line_kind"] for event in segmentation)),
        "cut_point_count": sum(len(event["cut_points"]) for event in segmentation),
        "removed_interval_count": sum(len(event["removed_intervals"]) for event in segmentation),
        "retained_segment_count": sum(len(event["remaining_segments"]) for event in segmentation),
    }
    if not compartment_sources:
        _add_event(report, 1, "not_triggered", reason="案例未提供舱室几何。")
    if not structural_faces:
        _add_event(report, 3, "pending", reason="缺少经确认可用于量测净距的强结构面。")
    if not beam_ids:
        _add_event(report, 8, "pending", reason="缺少可确认邻近纵骨的实体纵桁或孔缘梁。")
    if trim_events is None:
        for rule in (6, 7, 9):
            _add_event(report, rule, "pending", reason="本案例缺少启用的船壳端点收边检查。")
    shell_events = [event for event in (trim_events or ())
                    if event["kind"] in ("hull_edge_trimmed", "hull_edge_dropped", "hull_edge_unresolved")]
    for event in shell_events:
        cuts = event.get("cuts", ())
        confirmed = event["kind"] == "hull_edge_dropped" or (event["kind"] == "hull_edge_trimmed" and cuts and all(
            cut.get("support_kind") in ("watertight_bulkhead", "transverse_frame")
            for cut in cuts
        ))
        _add_event(report, 9, "applied" if confirmed else "pending",
                   line_id=event["line_id"], geometry_event=event)
    if shell_events:
        _add_event(report, 6, "pending", shell_contact_count=len(shell_events),
                   reason="已有触壳记录。偏折需确认可用强档、型材外缘和端头净距。")
        _add_event(report, 7, "pending", shell_contact_count=len(shell_events),
                   reason="若采用提前一档的替代方案，需确认前一强档以及横筋或肘板布置。")
    report["marker_ids"] = [marker.id for marker in markers]
    _summarize(report)
    if stations is not None:
        from .confirmed_profile_rules import apply_confirmed_adjustments

        selected_walls = {w.id: w for w in longitudinal_bulkheads
                          if w.attributes["owner_id"] in wall_bay_ids}
        updated_decks, updated_rooms, confirmed = apply_confirmed_adjustments(
            updated_decks, updated_rooms, support_traces, trim_events or (), stations, tolerance,
            enabled=confirmed_rules, strong_frame_station_ids=strong_frame_station_ids,
            bay_hosts=selected_walls,
        )
        report["confirmed_adjustments"] = confirmed
        if selected_walls:
            from .wall_bays import adjust_walls
            updated_rooms, report["wall_bay_adjustment"] = adjust_walls(
                updated_rooms, selected_walls, updated_decks, support_traces, stations,
                strong_frame_station_ids, tolerance,
            )
    if panel_traces is not None:
        from .all_spacing import collect_panel_traces

        panel_traces.update(collect_panel_traces(
            updated_decks, updated_rooms, watertight_bulkheads,
            face_supports, support_traces, tolerance,
        ))
    return tuple(updated_decks), tuple(updated_rooms), report, tuple(markers)
