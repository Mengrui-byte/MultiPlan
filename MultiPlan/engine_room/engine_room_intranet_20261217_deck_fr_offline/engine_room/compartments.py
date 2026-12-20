"""Generate source-linked compartment stiffeners using the existing section algorithm."""

from collections import Counter
from contextlib import redirect_stdout
from io import StringIO
from pathlib import Path

from OCC.Core.BRepCheck import BRepCheck_Analyzer
from OCC.Core.TopAbs import TopAbs_FACE

from jicang.fine1010 import generate_edges_from_faces
from jicang.platform_compartment_linesV2 import unique_subshapes

from .compartment_faces import CompartmentFace
from .edge_trim import EdgeFinisher
from .model import CompartmentBuild, CompartmentRule, LineRequest, LineSegment


def build_compartment_stiffeners(source: Path, shape, rules: tuple[CompartmentRule, ...], tolerance,
                                 *, edge_finisher: EdgeFinisher | None = None,
                                 face_pieces: tuple[CompartmentFace, ...] | None = None):
    room_id = source.stem
    if face_pieces is None:
        source_faces = tuple(unique_subshapes(shape, TopAbs_FACE))
        if not source_faces:
            raise ValueError(f"舱室 {source.name} 需要有效面。")
        pieces = tuple(CompartmentFace(id=f"{room_id}-FACE-{index + 1:03d}",
                                       source_id=f"{room_id}-FACE-{index + 1:03d}",
                                       source_index=index, face=face)
                       for index, face in enumerate(source_faces))
    else:
        pieces = face_pieces
    faces = tuple(piece.face for piece in pieces)
    if any(not BRepCheck_Analyzer(face).IsValid() for face in faces):
        raise ValueError(f"舱室 {source.name} 需要有效面。")
    if not faces or not rules:
        return CompartmentBuild(room_id, source, pieces, (), tuple(
            {"rule_id": rule.id, "segments": 0, "active_values_mm": []} for rule in rules
        ))
    finisher = edge_finisher if edge_finisher is not None else EdgeFinisher(None, tolerance)
    lines, statistics = [], []
    for rule in rules:
        with redirect_stdout(StringIO()):
            items = generate_edges_from_faces(
                faces, rule.values_mm, rule.value_axis, rule.edge_axis, enable_clip=False,
            )
        before = len(lines)
        active_values = set()
        occurrences = Counter()
        for index, item in enumerate(items, 1):
            host = pieces[item["face_index"]]
            value = item["value"]
            if face_pieces is None:
                line_id = f"{room_id}-{rule.id}-S{index:03d}"
            else:
                key = (host.id, value)
                occurrences[key] += 1
                line_id = f"{host.id}-{rule.id}-{value:+.17g}-S{occurrences[key]:02d}"
            parts = finisher.finish(item["edge"], host.face, edge_direction=rule.edge_axis, line_id=line_id)
            if parts:
                active_values.add(value)
            request = LineRequest(
                f"{rule.id}-{value:+g}", "compartment_stiffener", rule.value_axis, value,
            )
            for part_index, part in enumerate(parts, 1):
                part_id = line_id if len(parts) == 1 else f"{line_id}-P{part_index:02d}"
                lines.append(LineSegment(part_id, "compartment_stiffener", part, request, host.id))
        statistics.append({
            "rule_id": rule.id, "segments": len(lines) - before,
            "active_values_mm": sorted(active_values),
        })
    return CompartmentBuild(room_id, source, pieces, tuple(lines), tuple(statistics))
