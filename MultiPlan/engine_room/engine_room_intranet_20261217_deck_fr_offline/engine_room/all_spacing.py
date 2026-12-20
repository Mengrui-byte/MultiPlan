"""Apply the final plate spacing check to the layout, before building the registry."""

from collections import defaultdict
from dataclasses import replace

from .bulkhead_stiffeners import BULKHEAD_STIFFENER_KIND
from .confirmed_parallel import NEAR_MM, WIDE_MM
from .confirmed_profile_rules import _room_rules
from .confirmed_rule7 import REINFORCEMENT_KIND
from .model import LineRequest, LineSegment
from .profile_supports import ProfileSupports
from .scene import line_component


def collect_panel_traces(decks, rooms, bulkheads, supports, cached, tol):
    """Reuse the finite intersections of the initial pass, including compartment edges."""
    from .panel_plane import basis_for
    deck_supports = ProfileSupports((), [(d.case.panel_id, "deck", d.face) for d in decks], tol)
    traces = {}

    def add(host_id, face, source_id):
        # Some pieces have no lines in the first pass. They still have real neighbours.
        existing = cached.get(host_id)
        if existing is None:
            if basis_for(face, tol) is None:
                traces[host_id] = ()
                return
            existing = (supports.compartment_traces(face, source_id)
                        + supports.structural_traces(face, host_id))
        traces[host_id] = existing + deck_supports.structural_traces(face, host_id)

    for deck in decks:
        add(deck.case.panel_id, deck.face, deck.case.panel_id)
    for room in rooms:
        for piece in room.faces:
            add(piece.id, piece.face, piece.source_id)
    for wall in bulkheads:
        add(wall.id, wall.shape, wall.id)
    return traces


def _wall_components(lines, record, z_levels):
    """Restore the WT-specific metadata after cuts and orthogonal reinforcement."""
    host_id = record["host_face_id"]
    station = record["station_id"]
    original = {row["candidate"]["id"]: row for row in record["lines"]}
    pieces = []
    by_rule = defaultdict(list)
    for line in lines:
        candidate = replace(line.candidate, kind=BULKHEAD_STIFFENER_KIND)
        part = line_component(replace(line, kind=BULKHEAD_STIFFENER_KIND, candidate=candidate), host_id, host_id)
        attrs = part.attributes
        old = original.get(candidate.id)
        if old is not None:
            rule_id, direction, role = old["rule_id"], old["direction_axis"], old["stiffener_class"]
        elif candidate.axis == "z" and candidate.id.startswith("Z_LEVEL_Y-"):
            rule_id, direction, role = "Z_LEVEL_Y", "y", "ordinary"
        else:
            raise ValueError(f"{line.id} 的横舱壁布筋方向无法识别。")
        attrs.update(station_id=station, rule_id=rule_id, direction_axis=direction, stiffener_class=role)
        by_rule[rule_id].append(candidate.position_mm)
        pieces.append(part)
    if "Z_LEVEL_Y" in by_rule:
        record["rules"].append(dict(rule_id="Z_LEVEL_Y", direction_axis="y", stiffener_class="ordinary",
                                    requested_values_mm=list(z_levels), duplicate_values_mm=[], boundary_clips=[]))
    for rule in record["rules"]:
        values = by_rule[rule["rule_id"]]
        rule.update(segments=len(values), active_values_mm=sorted(set(values)))
    record["lines"] = [dict(id=part.id, kind=part.kind, **part.attributes) for part in pieces]
    return pieces


def _room_statistics(room, lines):
    """Retain configured rules and count fills which have no input rule row."""
    base = _room_rules(room, lines)
    extras = defaultdict(list)
    for line in lines:
        request = line.candidate
        if request is None:
            continue
        if request.id.startswith("Z_LEVEL_Y-"):
            extras["Z_LEVEL_Y"].append(request.position_mm)
        elif request.kind == REINFORCEMENT_KIND:
            extras[REINFORCEMENT_KIND].append(request.position_mm)
    known = {row["rule_id"] for row in base}
    return base + tuple(dict(rule_id=rule_id, segments=len(values), active_values_mm=sorted(set(values)))
                        for rule_id, values in extras.items() if rule_id not in known)


def apply_panel_spacing(case, decks, rooms, bulkheads, longitudinal, wt_lines, wt_records, traces, previous):
    """Return final physical profiles, keeping annotations out of spacing decisions."""
    from .panel_spacing import adjust_panel

    stations = dict(case.profile_stations)
    levels = sorted({z for rule in case.compartment_rules if rule.id == "Z_LEVEL_X"
                     for z in rule.values_mm})
    tol = case.tolerance_mm
    old_walls = {row["id"]: row for row in previous}
    audit = dict(threshold_mm=NEAR_MM, fill_threshold_mm=WIDE_MM, panels=[])

    def adjust(host_id, kind, face, lines):
        try:
            updated, panel = adjust_panel(host_id, kind, face, tuple(lines), traces[host_id], stations,
                                          case.strong_frame_station_ids, levels, tol, old_walls.get(host_id))
        except Exception as exc:
            raise RuntimeError(f"{host_id} 板格调整失败：{exc}") from exc
        audit["panels"].append(panel)
        if kind != "room" or len(audit["panels"]) % 25 == 0:
            print(f"板格复检 {len(audit['panels'])} · {host_id}，"
                  f"删 {len(panel['removed'])}，补 {len(panel['added'])}，"
                  f"复检取消 {len(panel['rejected'])}。", flush=True)
        return tuple(updated),panel

    final_decks = []
    for deck in decks:
        if not case.deck_stiffeners:
            final_decks.append(deck)
            continue
        host_id = deck.case.panel_id
        kind = "bottom" if (deck.case.parent_panel_id or host_id) == case.overview.bottom_panel_id else "deck"
        # Compartment traces are already present as physical supports. Transverse
        # station guides mark coordinates and must never subdivide a plate cell.
        physical, guides = [], []
        for line in deck.lines:
            if line.kind in ("transverse_station", "compartment_boundary"):
                guides.append(line)
            else:
                physical.append(line)
        lines,_ = adjust(host_id, kind, deck.face, physical)
        final_decks.append(replace(deck, lines=(*lines, *guides)))

    if not case.compartment_rules:
        return tuple(final_decks), tuple(rooms), tuple(wt_lines), audit

    longitudinal_ids = {wall.id for wall in longitudinal}
    final_rooms = []
    for room in rooms:
        by_host = defaultdict(list)
        for line in room.lines:
            by_host[line.host_face_id].append(line)
        revised = {}
        for piece in room.faces:
            kind = "longitudinal" if piece.id in longitudinal_ids else "room"
            changed,_ = adjust(piece.id, kind, piece.face, by_host.pop(piece.id, ()))
            for line in changed:
                if line.id in revised or line.host_face_id != piece.id:
                    raise ValueError(f"{line.id} 布筋 ID 重复或归属板面不符。")
                revised[line.id] = line
        if by_host:
            raise ValueError(f"{room.id} 的布筋找不到对应板面 {list(by_host)}。")
        # Keep the source ordering of all unchanged compartment lines.
        ordered = [revised.pop(line.id) for line in room.lines if line.id in revised]
        lines = (*ordered, *revised.values())
        final_rooms.append(replace(room, lines=lines, rule_statistics=_room_statistics(room, lines)))

    wt_by_host = defaultdict(list)
    for component in wt_lines:
        attrs = component.attributes
        host_id = attrs["host_face_id"]
        wt_by_host[host_id].append(LineSegment(component.id, component.kind, component.shape,
                                              LineRequest(**attrs["candidate"]), host_id))
    faces = {wall.id: wall.shape for wall in bulkheads}
    final_wt = []
    for record in wt_records:
        host_id = record["host_face_id"]
        lines,panel = adjust(host_id, "watertight", faces[host_id], wt_by_host.pop(host_id, ()))
        final_wt.extend(_wall_components(lines, record, panel.get("fill_levels_mm",levels)))
    if wt_by_host:
        raise ValueError(f"水密舱壁布筋缺少登记信息 {list(wt_by_host)}。")
    print(f"板格检查完成，共 {len(audit['panels'])} 个板面，水密横舱壁最终 {len(final_wt)} 段筋线。", flush=True)
    return tuple(final_decks), tuple(final_rooms), tuple(final_wt), audit
