"""Add transverse reinforcement in the removed span of a shell-trimmed longitudinal."""

from collections import defaultdict
from dataclasses import replace
from math import hypot

from OCC.Core.BRepAdaptor import BRepAdaptor_Curve
from OCC.Core.BRepBuilderAPI import BRepBuilderAPI_MakeEdge
from OCC.Core.BRepTools import breptools
from OCC.Core.GeomAbs import GeomAbs_Line
from OCC.Core.gp import gp_Pnt

from jicang.fine1010 import (
    get_edge_points,
    get_face_boundary_edges,
    point_on_any_boundary_edge,
    section_face_by_axis_value,
)
from jicang.platform_compartment_linesV2 import bounding_box, edge_length, planar_surface

from .edge_trim import EdgeFinisher
from .model import LineRequest, LineSegment
from .profile_segmentation import segment_profile


REINFORCEMENT_KIND = "transverse_reinforcement"
LONGITUDINAL_KINDS = ("deck_longitudinal", "longitudinal_beam")
REINFORCED_REMOVAL_KINDS = ("hull_edge_trimmed", "hull_edge_dropped")


def _rib_positions(stations, strong_frame_station_ids=()):
    anchors = {}
    for station_id, x in stations.items():
        number = station_id[2:]
        if station_id.startswith("FR") and number.isdecimal():
            anchors[int(number)] = (station_id, x)
    all_ribs = {number: (*station, "configured") for number, station in anchors.items()}
    anchor_numbers = sorted(anchors)
    for first, last in zip(anchor_numbers, anchor_numbers[1:]):
        low, high = anchors[first][1], anchors[last][1]
        if low >= high:
            continue
        pitch = (high - low) / (last - first)
        for number in range(first + 1, last):
            all_ribs[number] = (f"FR{number}", low + pitch * (number - first), "interpolated")
    strong_frames = set(strong_frame_station_ids)
    return tuple(rib for _, rib in sorted(all_ribs.items()) if rib[0] not in strong_frames)


def _longitudinal_runs(lines, kinds, traces, tolerance, *, allow_axial_slope):
    edges = [(line.id, line.edge) for line in lines if line.kind in kinds]
    edges.extend((support_id, edge) for support_id, kind, edge, _ in traces if kind == "longitudinal_beam_web")
    runs = []
    for ident, edge in edges:
        if BRepAdaptor_Curve(edge).GetType() != GeomAbs_Line:
            continue
        start, end = sorted(point.Coord() for point in get_edge_points(edge))
        if (end[0] - start[0] > tolerance and abs(start[1] - end[1]) <= tolerance
                and (allow_axial_slope or abs(start[2] - end[2]) <= tolerance)):
            runs.append((ident, start, end))
    return tuple(runs)


def _section_coordinates(y, z, direction):
    side_y, side_z = direction
    return side_y * y + side_z * z, side_y * z - side_z * y


def _section_point(x, coordinate, normal, direction):
    side_y, side_z = direction
    return gp_Pnt(x, side_y * coordinate - side_z * normal, side_z * coordinate + side_y * normal)


def _axis_section_coordinates(first, last, x, direction, tolerance):
    height = first[2]
    if abs(last[2] - height) > tolerance:
        height += (last[2] - height) * ((x - first[0]) / (last[0] - first[0]))
    return _section_coordinates(first[1], height, direction)


def _section_intervals(face, x, direction, tolerance):
    ranges = sorted(tuple(sorted(_section_coordinates(point.Y(), point.Z(), direction)[0]
                                 for point in get_edge_points(edge)))
                    for edge in section_face_by_axis_value(face, "x", x, tol=tolerance))
    connected = []
    for low, high in ranges:
        if high - low <= tolerance:
            continue
        if connected and low <= connected[-1][1] + tolerance:
            first, last = connected[-1]
            connected[-1] = (first, max(last, high))
        else:
            connected.append((low, high))
    return tuple(connected)


def _adjacent_axes(runs, x, coordinate, normal, interval, direction, tolerance):
    start, end = interval
    at_station = []
    for line_id, first, last in runs:
        if first[0] - tolerance <= x <= last[0] + tolerance:
            position, offset = _axis_section_coordinates(first, last, x, direction, tolerance)
            if abs(offset - normal) <= tolerance and start - tolerance <= position <= end + tolerance:
                at_station.append((position, line_id))
    left = max((axis for axis in at_station if axis[0] < coordinate - tolerance), default=None)
    right = min((axis for axis in at_station if axis[0] > coordinate + tolerance), default=None)
    return left, right


def _reinforcement_line(line_id, kind, host, host_id, start, end, width, x, finisher, tolerance):
    maker = BRepBuilderAPI_MakeEdge(start, end)
    if not maker.IsDone():
        raise RuntimeError(f"{line_id} 无法生成有效的横向补筋线。")
    parts = finisher.finish(maker.Edge(), host, edge_direction="", line_id=line_id)
    if len(parts) != 1 or abs(edge_length(parts[0]) - width) > tolerance:
        return None
    request = LineRequest(line_id, REINFORCEMENT_KIND, "x", x)
    return LineSegment(line_id, kind, parts[0], request, host_id)


def _room_section_direction(face, tolerance):
    plane = planar_surface(face, tolerance)
    if plane is None:
        return None
    normal = plane.Axis().Direction()
    if abs(normal.X()) > 1e-10:
        return None
    scale = hypot(normal.Y(), normal.Z())
    side_y, side_z = normal.Z() / scale, -normal.Y() / scale
    if max((side_y, side_z), key=abs) < 0:
        return -side_y, -side_z
    return side_y, side_z


def _reinforcement_intervals(removal):
    if removal["kind"] == "hull_edge_dropped":
        start, end = sorted(removal["removed_inboard_endpoints_mm"])
        yield start, end, f'DROP-S{removal["segment"]}', {
            "source_action": "drop",
            "source_segment": removal["segment"],
            "original_endpoints_mm": removal["original_endpoints_mm"],
        }
        return

    for cut in removal["cuts"]:
        end_index = cut["end_index"]
        original = removal["original_endpoints_mm"][end_index]
        shell_endpoint = cut.get("shell_endpoint_mm", original)
        retained = cut["new_endpoint_mm"]
        details = {
            "end_index": end_index, "original_endpoint_mm": original,
            "trimmed_endpoint_mm": retained, "trim_station_id": cut["station_id"],
        }
        if "shell_endpoint_mm" in cut:
            details["shell_endpoint_mm"] = shell_endpoint
        yield shell_endpoint, retained, f"E{end_index + 1}", details


def _reinforce_host(host, host_id, lines, longitudinal_kinds, removals, ribs, supports,
                    direction, finisher, tolerance, events, *, kind=REINFORCEMENT_KIND):
    occupied = list(supports.traces(host, host_id)) if direction is not None else []
    runs = _longitudinal_runs(lines, longitudinal_kinds, occupied, tolerance,
                              allow_axial_slope=kind == REINFORCEMENT_KIND) if direction is not None else ()
    outer_edges = get_face_boundary_edges(breptools.OuterWire(host)) if direction is not None else []
    sections = {}
    existing_ribs = {
        line.id: line for line in lines
        if line.kind == REINFORCEMENT_KIND
        or (line.kind == kind == "compartment_stiffener" and line.candidate and line.candidate.axis == "x")
    }
    occupied.extend((line.id, line.kind, line.edge, bounding_box(line.edge, tolerance))
                    for line in existing_ribs.values())
    additions = []
    for removal in removals:
        source_id = removal["line_id"]
        for first, last, interval_id, details in _reinforcement_intervals(removal):
            low, high = sorted((first[0], last[0]))
            event = {
                "rule": 7, "status": "not_triggered", "line_id": source_id,
                "source_line_id": source_id, "host_face_id": host_id, **details,
                "removed_x_interval_mm": [low, high],
                "transverse_sites": [], "result_ids": [],
            }
            for station_id, x, basis in ribs:
                if not low + tolerance < x < high - tolerance:
                    continue
                site = {"station_id": station_id, "x_mm": x, "coordinate_source": basis}
                event["transverse_sites"].append(site)
                if direction is None:
                    site["status"] = "ambiguous_room_section_direction"
                    continue
                coordinate, normal = _axis_section_coordinates(first, last, x, direction, tolerance)
                if x not in sections:
                    sections[x] = _section_intervals(host, x, direction, tolerance)
                interval = next((bounds for bounds in sections[x]
                                 if bounds[0] + tolerance < coordinate < bounds[1] - tolerance), None)
                if interval is None:
                    site["status"] = "outside_host_or_crosses_opening"
                    continue
                left, right = _adjacent_axes(runs, x, coordinate, normal, interval, direction, tolerance)
                if left is None and right is None:
                    site["status"] = "missing_adjacent_longitudinal"
                    continue
                if left is None or right is None:
                    outer = interval[0] if left is None else interval[1]
                    point = _section_point(x, outer, normal, direction)
                    if not point_on_any_boundary_edge(point, outer_edges, tolerance):
                        site["status"] = "missing_adjacent_longitudinal"
                        continue
                    site["outer_boundary_point_mm"] = point.Coord()
                    left = left or (outer, None)
                    right = right or (outer, None)
                site["boundary_line_ids"] = [axis[1] for axis in (left, right) if axis[1] is not None]
                line_id = f"{source_id}-R7-{interval_id}-{station_id}"
                if line_id in existing_ribs:
                    site.update(status="occupied", overlap_support_ids=[line_id], pieces=[])
                    continue
                start = _section_point(x, left[0], normal, direction)
                end = _section_point(x, right[0], normal, direction)
                line = _reinforcement_line(line_id, kind, host, host_id, start, end, right[0] - left[0], x,
                                           finisher, tolerance)
                if line is None:
                    site["status"] = "outside_host_or_crosses_opening"
                    continue
                parts, shared = segment_profile(
                    line, occupied, tolerance, host_face_id=host_id, split_crossings=False,
                )
                site["status"] = "added" if parts else "occupied"
                site["overlap_support_ids"] = shared["support_ids"] if shared else []
                site["pieces"] = [
                    {"id": part.id, "endpoints_mm": sorted(point.Coord() for point in get_edge_points(part.edge))}
                    for part in parts
                ]
                additions.extend(parts)
                event["result_ids"].extend(part.id for part in parts)
                occupied.extend((part.id, part.kind, part.edge, bounding_box(part.edge, tolerance))
                                for part in parts)
            if event["result_ids"]:
                event["status"] = "applied"
            elif any(site["status"] != "occupied" for site in event["transverse_sites"]):
                event["status"] = "pending"
            elif not event["transverse_sites"]:
                event["reason"] = "no_ordinary_rib_in_removed_span"
            events.append(event)
    return tuple(additions)


def apply_reinforcements(decks, trim_events, stations, supports, tolerance, events, *, strong_frame_station_ids=()):
    """Keep the original trim and reinforce complete adjacent bays at intermediate ribs."""
    ribs = _rib_positions(stations, strong_frame_station_ids)
    trims = tuple(event for event in trim_events if event["kind"] in REINFORCED_REMOVAL_KINDS)
    finisher = EdgeFinisher(None, tolerance)
    results = []
    for deck in decks:
        panel_id = deck.case.panel_id
        sources = {f"{panel_id}-{req.id}" for req in deck.case.lines if req.kind in LONGITUDINAL_KINDS}
        removals = [trim for trim in trims if trim["line_id"].rsplit("-S", 1)[0] in sources]
        if not removals:
            results.append(deck)
            continue
        direction = _room_section_direction(deck.face, tolerance) if deck.case.camber_yz_mm else (1.0, 0.0)
        additions = _reinforce_host(deck.face, panel_id, deck.lines, LONGITUDINAL_KINDS, removals, ribs, supports,
                                    direction, finisher, tolerance, events)
        results.append(replace(deck, lines=(*deck.lines, *additions)) if additions else deck)
    return tuple(results)


def apply_room_reinforcements(rooms, trim_events, stations, supports, tolerance, events, *, strong_frame_station_ids=()):
    """Apply the shell-trim reinforcement to each current finite compartment host."""
    ribs = _rib_positions(stations, strong_frame_station_ids)
    trims = tuple(event for event in trim_events if event["kind"] in REINFORCED_REMOVAL_KINDS)
    finisher = EdgeFinisher(None, tolerance)
    results = []
    for room in rooms:
        faces = {piece.id: piece for piece in room.faces}
        lines_by_face = defaultdict(list)
        for line in room.lines:
            if line.host_face_id in faces:
                lines_by_face[line.host_face_id].append(line)
        removals_by_face = defaultdict(list)
        for trim in trims:
            source_id = trim["line_id"]
            matched = {line.host_face_id for line in room.lines
                       if line.kind == "compartment_stiffener" and line.host_face_id in faces
                       and (line.id == source_id or line.id.startswith(f"{source_id}-"))}
            if not matched:
                matched = {host_id for host_id in faces if source_id.startswith(f"{host_id}-")}
            if len(matched) == 1:
                removals_by_face[matched.pop()].append(trim)
        additions = []
        for host_id, removals in removals_by_face.items():
            face = faces[host_id].face
            additions.extend(_reinforce_host(
                face, host_id, lines_by_face[host_id], ("compartment_stiffener",), removals, ribs, supports,
                _room_section_direction(face, tolerance), finisher, tolerance, events, kind="compartment_stiffener",
            ))
        results.append(replace(room, lines=(*room.lines, *additions)) if additions else room)
    return tuple(results)
