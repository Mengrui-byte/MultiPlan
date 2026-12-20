"""Apply the confirmed changes after ordinary layout and hull termination."""

from collections import Counter, defaultdict
from dataclasses import replace

from OCC.Core.BRep import BRep_Tool
from OCC.Core.BRepTools import breptools
from OCC.Core.TopAbs import TopAbs_EDGE

from jicang.platform_compartment_linesV2 import bounding_box, edge_length, unique_subshapes


CONFIRMED_RULES = ("slope", "parallel", "rule7")


class _LayoutSupports:
    def __init__(self, recorded, tolerance):
        self.recorded = recorded
        self.tolerance = tolerance

    def trace(self, source_id, kind, edge):
        return source_id, kind, edge, bounding_box(edge, self.tolerance)

    def traces(self, host_face, host_id):
        return self.recorded.get(host_id, ())

    def room_boundaries(self, host, host_id):
        outer = breptools.OuterWire(host)
        if outer.IsNull():
            return ()
        return tuple(
            self.trace(f"{host_id}-BOUNDARY-{index:03d}", "host_boundary", edge)
            for index, edge in enumerate(unique_subshapes(outer, TopAbs_EDGE), 1)
            if not BRep_Tool.Degenerated(edge) and edge_length(edge) > self.tolerance
        )


def _room_rules(room, lines):
    counts, values = Counter(), defaultdict(set)
    for line in lines:
        if line.candidate is not None:
            value = line.candidate.position_mm
            rule_id = line.candidate.id.removesuffix(f"-{value:+g}")
            counts[rule_id] += 1
            values[rule_id].add(value)
    return tuple({**record, "segments": counts[record["rule_id"]],
                  "active_values_mm": sorted(values[record["rule_id"]])}
                 for record in room.rule_statistics)


def apply_confirmed_adjustments(decks, rooms, supports_by_host, trim_events, stations, tolerance,
                                *, enabled=None, strong_frame_station_ids=(), bay_hosts=()):
    chosen = set(CONFIRMED_RULES if enabled is None else enabled)
    if chosen.difference(CONFIRMED_RULES):
        raise ValueError(f"未知型材调整场景 {sorted(chosen.difference(CONFIRMED_RULES))}。")
    enabled = tuple(rule for rule in CONFIRMED_RULES if rule in chosen)
    events = {rule: [] for rule in enabled}
    supports = _LayoutSupports(supports_by_host, tolerance)
    passes = []
    if "slope" in chosen:
        from .confirmed_slope import adjust_sloped_profiles

        passes.append(("slope", adjust_sloped_profiles))
    if "parallel" in chosen:
        from .confirmed_parallel import adjust_parallel_profiles

        passes.append(("parallel", adjust_parallel_profiles))

    def adjust(lines, host, host_id, *, compartment=False):
        # Preserve horizontal candidates for the later, local bay decision.
        # Vertical profiles still undergo the existing support checks.
        deferred = {line.id for line in lines if host_id in bay_hosts and
                    line.candidate is not None and line.candidate.axis == "z"
                    and line.candidate.id.startswith("Z_LEVEL_X-")}
        traces = supports.traces(host, host_id)
        if compartment and "slope" in chosen:
            traces += supports.room_boundaries(host, host_id)
        for rule, apply in passes:
            if deferred and rule == "slope":
                continue
            kwargs = {"deferred": deferred} if deferred else {}
            lines = apply(lines, host, host_id, traces, tolerance, events[rule], **kwargs)
        return lines

    if passes:
        decks = tuple(replace(deck, lines=adjust(deck.lines, deck.face, deck.case.panel_id))
                      for deck in decks)
        updated_rooms = []
        for room in rooms:
            grouped = defaultdict(list)
            for line in room.lines:
                grouped[line.host_face_id].append(line)
            by_id = {}
            for piece in room.faces:
                lines = tuple(grouped.get(piece.id, ()))
                if lines:
                    revised = adjust(lines, piece.face, piece.id, compartment=True)
                    by_id.update((line.id, line) for line in revised)
            ordered = [by_id.pop(line.id) for line in room.lines if line.id in by_id]
            ordered.extend(by_id.values())
            lines = tuple(ordered)
            updated_rooms.append(replace(room, lines=lines, rule_statistics=_room_rules(room, lines)))
        rooms = tuple(updated_rooms)
    if "rule7" in chosen:
        from .confirmed_rule7 import apply_reinforcements, apply_room_reinforcements

        decks = apply_reinforcements(decks, trim_events, stations, supports, tolerance, events["rule7"],
                                    strong_frame_station_ids=strong_frame_station_ids)
        rooms = apply_room_reinforcements(rooms, trim_events, stations, supports, tolerance, events["rule7"],
                                         strong_frame_station_ids=strong_frame_station_ids)
        rooms = tuple(replace(room, rule_statistics=_room_rules(room, room.lines)) for room in rooms)
    summary = {rule: dict(Counter(event.get("status", event.get("action")) for event in rows))
               for rule, rows in events.items()}
    return decks, rooms, {"enabled": enabled, "counts": summary, "events": events}
