"""Build deck faces, apply openings and section the remaining material."""

from OCC.Core.BRep import BRep_Builder
from OCC.Core.BRepAdaptor import BRepAdaptor_Curve
from OCC.Core.BRepAlgoAPI import BRepAlgoAPI_Section
from OCC.Core.BRepCheck import BRepCheck_Analyzer
from OCC.Core.BRepExtrema import BRepExtrema_DistShapeShape
from OCC.Core.BRepTools import breptools
from OCC.Core.TopAbs import TopAbs_EDGE, TopAbs_FACE, TopAbs_WIRE
from OCC.Core.TopoDS import TopoDS_Compound, topods

from jicang.apply_openings import (
    cut_panel_openings, load_openings, load_panels, match_openings, plane_of, area,
)
from jicang.fine1010 import filter_edge_by_axis, get_edge_points, section_face_by_axis_value
from jicang.hull_plane_facesV2 import build_hull_faces, face_area, make_clipping_face
from jicang.platform_compartment_linesV2 import edge_length
from jicang.split_iges_face_by_edges import explore

from .edge_trim import EdgeFinisher
from .model import BeamWeb, BeamWebCase, DeckBuild, DeckCase, DeckOpening, FrameSide, LineSegment


def build_base_deck(hull, case: DeckCase, tolerance):
    seed_x, seed_y = case.seed_xy_mm
    return build_hull_faces(
        hull, "z", [(seed_x, seed_y, case.z_mm)],
        {"x": case.x_bounds_mm, "y": case.y_bounds_mm},
        tolerance=tolerance, method="split", allow_unsplit=False,
    )[0]


def inner_wires(face):
    outer = breptools.OuterWire(face)
    return [topods.Wire(wire) for wire in explore(face, TopAbs_WIRE) if not wire.IsSame(outer)]


def opening_cutters(opening_shape, tolerance=0.001):
    return [
        (opening["id"] - 1, opening["plane"].Location().Z(),
         opening["face"], breptools.OuterWire(opening["face"]))
        for opening in load_openings(opening_shape, tolerance)
    ]


def cut_deck_panels(deck_faces, cutters, tolerance):
    """Apply shared plane/spatial matching to all deck hosts in one batch."""
    panels = load_panels(compound(face for _, face in deck_faces), tolerance)
    if len(panels) != len(deck_faces):
        raise ValueError("甲板配置引用了重复的宿主面。")
    openings = [
        {"id": index, "face": cutter, "plane": plane_of(cutter, tolerance), "area_mm2": area(cutter)}
        for index, (_, _, cutter, _) in enumerate(cutters, 1)
    ]
    match_openings(panels, openings, tolerance)
    results = []
    for (case, _), panel in zip(deck_faces, panels):
        cut_panel_openings(panel, openings, tolerance)
        created = []
        for index in panel["opening_indices"]:
            if index in panel["already_empty_indices"]:
                continue
            source_index, _, cutter, wire = cutters[index - 1]
            created.append(DeckOpening(f"{case.panel_id}-OPENING-{len(created) + 1:02d}",
                                       source_index, wire, area(cutter)))
        if case.expected_openings is not None and len(created) != case.expected_openings:
            raise ValueError(f"{case.panel_id} 预期 {case.expected_openings} 个孔，实际扣除 {len(created)} 个。")
        results.append((panel["face"], tuple(created)))
    return tuple(results)


def cut_deck_openings(face, cutters, case: DeckCase, tolerance):
    return cut_deck_panels(((case, face),), cutters, tolerance)[0]


def build_lines(face, case: DeckCase, tolerance,
                *, edge_finisher: EdgeFinisher | None = None) -> tuple[LineSegment, ...]:
    finisher = edge_finisher if edge_finisher is not None else EdgeFinisher(None, tolerance)
    segments = []
    for line in case.lines:
        edges = section_face_by_axis_value(face, line.axis, line.position_mm, tol=tolerance)
        direction = "x" if line.axis == "y" else "y"
        coordinate_index = 1 if direction == "x" else 2
        edges = [edge for edge in edges if filter_edge_by_axis(edge, direction)]
        if not edges and line.kind == "debug_rib":
            raise RuntimeError(f"{line.id} 在 Y={line.position_mm:g} mm 处没有生成纵向筋线。")
        edges.sort(key=lambda edge: min(point.Coord(coordinate_index) for point in get_edge_points(edge)))
        for index, edge in enumerate(edges, 1):
            line_id = f"{case.panel_id}-{line.id}-S{index:02d}"
            parts = finisher.finish(edge, face, edge_direction=direction, line_id=line_id)
            for part_index, part in enumerate(parts, 1):
                part_id = line_id if len(parts) == 1 else f"{line_id}-P{part_index:02d}"
                segments.append(LineSegment(part_id, line.kind, part, line, case.panel_id))
    return tuple(segments)


def measure_edge_contact(face, adjoining_face, axis, position_mm, tolerance):
    coordinate = {"x": 1, "y": 2, "z": 3}[axis]
    boundary_length = 0.0
    for item in explore(face, TopAbs_EDGE):
        edge = topods.Edge(item)
        curve = BRepAdaptor_Curve(edge)
        start, stop = curve.FirstParameter(), curve.LastParameter()
        if all(abs(curve.Value(u).Coord(coordinate) - position_mm) <= tolerance
               for u in (start, (start + stop) / 2, stop)):
            boundary_length += edge_length(edge)

    section = BRepAlgoAPI_Section(face, adjoining_face, False)
    section.SetFuzzyValue(tolerance)
    section.SetNonDestructive(True)
    section.Build()
    label = f"{axis.upper()}={position_mm:g}"
    if not section.IsDone() or section.HasErrors() or section.Shape().IsNull():
        raise RuntimeError(f"无法计算 {label} 处的构件交线。")
    length = sum(edge_length(topods.Edge(item)) for item in explore(section.Shape(), TopAbs_EDGE))
    return boundary_length, length


def edge_contact_length(face, adjoining_face, axis, position_mm, tolerance):
    boundary_length, length = measure_edge_contact(face, adjoining_face, axis, position_mm, tolerance)
    if boundary_length <= tolerance or length <= tolerance or abs(length - boundary_length) > tolerance:
        raise RuntimeError(f"{axis.upper()}={position_mm:g} 处的端边没有完整落在相邻构件上。")
    return length


def build_beam_web(hull, case: BeamWebCase, deck: DeckBuild, frame: FrameSide, tolerance):
    deck_z = deck.case.z_mm
    outer_z = deck_z + case.height_mm if case.placement == "above" else deck_z - case.height_mm
    face = make_clipping_face("y", (0.0, case.y_mm, deck_z), {
        "x": tuple(sorted((case.start_x_mm, frame.case.x_mm))),
        "z": tuple(sorted((deck_z, outer_z))),
    })
    if not BRepCheck_Analyzer(face).IsValid():
        raise RuntimeError(f"{case.id} 腹板面无效。")
    deck_contact = edge_contact_length(face, deck.face, "z", deck_z, tolerance)
    frame_contact = edge_contact_length(face, frame.face, "x", frame.case.x_mm, tolerance)
    clearance = BRepExtrema_DistShapeShape(face, hull)
    if not clearance.IsDone() or clearance.Value() <= tolerance:
        raise RuntimeError(f"{case.id} 腹板接触船壳或无法核对与船壳的净距。")
    return BeamWeb(case, face, frame, deck_contact, frame_contact)


def compound(parts):
    builder = BRep_Builder()
    shape = TopoDS_Compound()
    builder.MakeCompound(shape)
    for part in parts:
        builder.Add(shape, part)
    return shape
