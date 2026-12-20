"""Lay out transverse bulkhead stiffener axes on the generated wall faces."""

from OCC.Core.BRep import BRep_Tool

from jicang.fine1010 import filter_edge_by_axis, get_face_boundary_edges, section_face_by_axis_value
from jicang.platform_compartment_linesV2 import bounding_box, edge_length

from .export import edge_endpoints
from .model import LineRequest, LineSegment
from .profile_segmentation import segment_profile
from .scene import line_component


BULKHEAD_STIFFENER_RULES = (
    ("Y_MAIN_Z", "y", "z", "main"),
    ("Y_ORDINARY_Z", "y", "z", "ordinary"),
)
BULKHEAD_STIFFENER_STATIONS = {"FR46", "FR75", "FR93"}
BULKHEAD_STIFFENER_KIND = "watertight_bulkhead_stiffener"


def build_bulkhead_stiffeners(bulkheads, rules, finisher, tolerance):
    rules_by_id = {rule.id: rule for rule in rules}
    components, reports = [], []
    for wall in bulkheads:
        station = wall.attributes["station_id"]
        if station not in BULKHEAD_STIFFENER_STATIONS:
            continue
        boundary = tuple(
            (f"{wall.id}-BOUNDARY-{index:03d}", "bulkhead_boundary", edge, bounding_box(edge, tolerance))
            for index, edge in enumerate(get_face_boundary_edges(wall.shape), 1)
            if not BRep_Tool.Degenerated(edge)
        )
        used_values = set()
        report = {"host_face_id": wall.id, "station_id": station, "rules": [], "lines": []}
        for rule_id, value_axis, direction, stiffener_class in BULKHEAD_STIFFENER_RULES:
            rule = rules_by_id.get(rule_id)
            if rule is None:
                continue
            if rule.value_axis != value_axis:
                raise ValueError(f"{wall.id} 的 {rule_id} 需要 {value_axis.upper()} 向定位坐标。")
            requested = sorted(rule.values_mm)
            active, suppressed = [], []
            line_count = 0
            boundary_clips = []
            for value in requested:
                if value in used_values:
                    suppressed.append(value)
                    continue
                used_values.add(value)
                candidate_id = f"{rule_id}-{value_axis.upper()}{value:+.17g}"
                request = LineRequest(candidate_id, BULKHEAD_STIFFENER_KIND, value_axis, value)
                segments = section_face_by_axis_value(wall.shape, value_axis, value, tol=tolerance)
                sections = sorted(
                    (edge for edge in segments
                     if filter_edge_by_axis(edge, direction) and edge_length(edge) > tolerance),
                    key=edge_endpoints,
                )
                finished = []
                for index, edge in enumerate(sections, 1):
                    line_id = f"{wall.id}-{candidate_id}-S{index:02d}"
                    line = LineSegment(line_id, BULKHEAD_STIFFENER_KIND, edge, request, wall.id)
                    parts, boundary_clip = segment_profile(
                        line, boundary, tolerance, host_face_id=wall.id, split_crossings=False,
                    )
                    if boundary_clip is not None:
                        boundary_clips.append({
                            "value_mm": value,
                            "removed_intervals": boundary_clip["removed_intervals"],
                        })
                    for part in parts:
                        finished.extend(finisher.finish(
                            part.edge, wall.shape, edge_direction=direction, line_id=part.id,
                        ))
                if finished:
                    active.append(value)
                for index, edge in enumerate(sorted(finished, key=edge_endpoints), 1):
                    line_id = f"{wall.id}-{candidate_id}-S{index:02d}"
                    line = LineSegment(line_id, BULKHEAD_STIFFENER_KIND, edge, request, wall.id)
                    component = line_component(line, wall.id, wall.id)
                    component.attributes.update(
                        station_id=station, rule_id=rule_id, direction_axis=direction,
                        stiffener_class=stiffener_class,
                    )
                    components.append(component)
                    report["lines"].append({
                        "id": component.id, "kind": component.kind, **component.attributes,
                    })
                    line_count += 1
            report["rules"].append({
                "rule_id": rule_id, "direction_axis": direction, "stiffener_class": stiffener_class,
                "requested_values_mm": requested, "active_values_mm": active,
                "duplicate_values_mm": suppressed, "segments": line_count, "boundary_clips": boundary_clips,
            })
        reports.append(report)
    return tuple(components), reports
